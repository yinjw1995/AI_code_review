
#include "mlog_define.h"
#include "mjson/mjson.hpp"
#include "mff_ce_node.h"
#include "mtime_core/mtime.h"
#include "yaml-cpp/yaml.h"
//#include "someip_wrapper/someip_main.h"

#include <chrono>
#include <thread>
#include <fstream>  // std::ifstream
#include <cstdlib>  // std::getenv
#include <cstring>  // std::strlen & std::strcat
#include <regex>

#include <fstream>    // std::ifstream
#include <string>     // std::string
#include <algorithm>  // std::remove_if


#define THIS_CLASS MFFCENode
#define OBJECT_CLASS MFFCENode
#define OBJECT_INSTANCE (*this)

namespace mff {
namespace ep33l {
namespace ce {

inline mjson::Json readJsonFile(const std::string& file_name) {
  std::string error;
  return mjson::Json::parse(readFile(file_name.c_str()), error);
}

bool MFFCENode::on_init(mfr::MFRNodeHandle *nh) {
    nh_ = nh;
    std::string param_string(nh->node_param_json().c_str());

    // Replace the environment variable in the param config
    // ${MFF_RESOURCE_PATH} to the value set in system env
	char *s_resource_path = std::getenv("MFF_RESOURCE_PATH");
    if (!s_resource_path || strlen(s_resource_path) == 0) {
        MLOG_ERROR("MFF: can't get the MFF_RESOURCE_PATH env variable!");
        return false;
    }
    std::string resource_path{s_resource_path};
    // if the path is not endding with /, add one
    if(resource_path.back() != '/'){
        resource_path.push_back('/');
    }
    std::regex reg_target("\\$\\{MFF_RESOURCE_PATH\\}/");
    param_string = std::regex_replace(param_string, reg_target, resource_path);

    // Init Mlog
    auto param_reader = mjson::Reader(param_string);
    std::string mlog_config_file = param_reader.get<std::string>(
        "mlog_config_file", false, "/app/m/modules/MFF/resource/mlog_config_ce.json");
    mlog_init(mlog_config_file);

    // calib_file_path_ =
    //     param_reader.get<std::string>("calib_file", false, "/opt/m/calib/this_car/CALIB_STATUS");

    int sub_queue_size = param_reader.get<int>("sub_queue_size", false, 50);
    int pub_queue_size = param_reader.get<int>("pub_queue_size", false, 10);

   
    REG_SUB(MAF_HNPPlanningInfo, "mff_ce_sub", sub_queue_size);
    REG_SUB(MAF_EgoMotion, "mff_ce_sub", sub_queue_size);
    REG_SUB(MAF_FusionSmoothObjectResult, "mff_ce_sub", sub_queue_size);
    REG_SUB(MFF_CE_Request, "mff_ce_sub", sub_queue_size);

    REG_SHM_SUB(MAF_MSDPlanningPlan, "mff_ce_sub", sub_queue_size);

    REG_PUB(MFF_CE_Result, pub_queue_size, 10240);



    nh_->trigger_manager().set_time_trigger(10, "mff_soa_10hz_trigger");

    // Init CE Analyzer
    std::string ce_config = param_reader.get<std::string>(
        "ce_config", false, "/app/m/modules/MFF/resource/config_ce.json");
    //  const std::string ce_config
    //  = "/app/m/modules/mff/resource/config_ce.json";
     mjson::Json config = readJsonFile(ce_config);

    status_analyzer_.init(config);

    MFF_LOG_INFO("MFF CENode on_init done..\n");
    return true;
}

void MFFCENode::on_running(const mfr::MFRNodeRunningInfo &info) {
    if (info.trigger != mfr::MFRNodeTrigger::MFR_NODE_TRIGGER_TIME) return;

    uint64_t now =  MTIME()->timestamp().us();
    MFF_LOG_INFO("%s, current time is (%lu)", __FUNCTION__,now);
    
    //创建数据副本，避免多线程问题影响
    std::shared_ptr<maf_std::Header> planning_info_data_copy_;
    std::shared_ptr<maf_mla_localization::MLALocalization> ego_pose_data_copy_;
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> fusion_data_copy_;
    std::shared_ptr<maf_planning::Planning> msd_planning_data_copy_;
    std::shared_ptr<maf_mff_ce::CE_Result> mff_main_ce_request_data_copy_;
    {
      const std::lock_guard<std::mutex> lock(mtx_running_);
      planning_info_data_copy_ = planning_info_data_;
      ego_pose_data_copy_ = ego_pose_data_;
      fusion_data_copy_ = fusion_data_;
      msd_planning_data_copy_ = msd_planning_data_;
      mff_main_ce_request_data_copy_ = mff_main_ce_request_data_;
    }

    status_analyzer_.clearResults();
    if(!checkInput()) return;
    if(!checkMffRequest(mff_main_ce_request_data_copy_)) return;
    status_analyzer_.processVehicleData(ego_pose_data_copy_);
    status_analyzer_.processPlanningInfo(planning_info_data_copy_);
    //场景分析
    status_analyzer_.processLTunnel(ego_pose_data_copy_);
    status_analyzer_.processCutInAvoidence(ego_pose_data_copy_);
    status_analyzer_.processEgopose(ego_pose_data_copy_);
    status_analyzer_.processMerge(planning_info_data_copy_);
    status_analyzer_.processRamp(planning_info_data_copy_);
    status_analyzer_.processChangeLaneF(planning_info_data_copy_);
    status_analyzer_.processAvoid();
    
    //status_analyzer_.processCone(msd_planning_data_,fusion_data_);
    //仲裁判断
    maf_mff_ce::CE_Result result = status_analyzer_.analyzeResult();
    MFF_LOG_INFO("%s, current scene is (%d), current alarm level is (%d)", __FUNCTION__,
                 result.scene, result.alarm_level);
    // CE结果发布
    PUBLISH(MFF_CE_Result, result);
    MFF_LOG_DEBUG("MFFCENode sent done...\n");
}

bool MFFCENode::checkInput() {
    uint64_t now =  MTIME()->timestamp().us();
    if(now - np_planning_info_callback_time_us_ >= 500000 ){
        MFF_LOG_INFO("%s, check input fail,np_planning time gap is (%lu)", __FUNCTION__,now - np_planning_info_callback_time_us_);
        maf_mff_ce::CE_Result result;
        result.scene = maf_mff_ce::CE_Result::NORMAL;
        result.alarm_level = maf_mff_ce::CE_Result::DATA_ERROR;
        PUBLISH(MFF_CE_Result, result);
        status_analyzer_.reSetCE(result);
        status_analyzer_.updateLastResultTriggerTime();
        return false;
    }
    return true;
}

bool MFFCENode::checkMffRequest( std::shared_ptr<maf_mff_ce::CE_Result> &data) {
    if(data == nullptr || data->reset_flag == 1){  
        maf_mff_ce::CE_Result result;
        result.scene = maf_mff_ce::CE_Result::NORMAL;
        result.alarm_level = maf_mff_ce::CE_Result::NORMAL_DRIVING;
        PUBLISH(MFF_CE_Result, result);
        status_analyzer_.reSetCE(result);
        status_analyzer_.updateLastResultTriggerTime();
        return false;
    }
    return true;
}

MFR_REGISTER_NODE(MFFCENode, "mff_ce_node_type");

}  // namespace ce
}  // namespace ep33l
}  // namespace mff
