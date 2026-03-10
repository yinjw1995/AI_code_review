#pragma once

#include "mfr/mfr.h"

// RTE & SOA Message
#include "mff_mfrmsgs_rte/mfr_cpp_struct_convert.hpp"
#include "mff_mfrmsgs_soa/mfr_cpp_struct_convert.hpp"
#include "mff_mfrmsgs_ce/mfr_cpp_struct_convert.hpp"
// MAF Message
#include "std_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "calib_interface_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "endpoint_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "framework_status_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "hdmap_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "mla_localization_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "momenta_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "planning_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "system_manager_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "worldmodel_mfrmsgs/mfr_cpp_struct_convert.hpp"
// maf_interface_beta message
#include "maf_interface_lite_convert/maf_adas.hpp"

#include "ep33l_definition.h"
#include "common_macro.h"

#include <memory>
#include <mutex>

#include "status_analyzer.h"
#include "utils.h"

namespace mff {
namespace ep33l {
namespace ce {

class MFFCENode : public mfr::MFRNode {
   public:
    MFFCENode(){};

    virtual ~MFFCENode(){};

    bool on_init(mfr::MFRNodeHandle *nh) override;
    void on_finish() override{};
    void on_running(const mfr::MFRNodeRunningInfo &info) override;

   private:
    bool checkInput();
    bool checkMffRequest(std::shared_ptr<maf_mff_ce::CE_Result> &data);
    mfr::MFRNodeHandle *nh_;
    std::mutex mtx_running_;

    StatusAnalyzer status_analyzer_;

    std::shared_ptr<maf_std::Header> planning_info_data_;
    std::shared_ptr<maf_mla_localization::MLALocalization> ego_pose_data_;
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> fusion_data_;
    std::shared_ptr<maf_planning::Planning> msd_planning_data_;
    std::shared_ptr<maf_mff_ce::CE_Result> mff_main_ce_request_data_;
    uint64_t np_planning_info_callback_time_us_ = 0.0;

   private:
    DECLARE_SUB(MAF_HNPPlanningInfo);
    DECLARE_SUB(MAF_EgoMotion);
    DECLARE_SUB(MAF_FusionSmoothObjectResult);
    DECLARE_SUB(MAF_MSDPlanningPlan);
    DECLARE_SUB(MFF_CE_Request);

    DECLARE_SUB_CALLBACK(MAF_HNPPlanningInfo) {
        const std::lock_guard<std::mutex> lock(mtx_running_);
        planning_info_data_ = data;
        np_planning_info_callback_time_us_ = MTIME()->timestamp().us();
    };

    DECLARE_SUB_CALLBACK(MAF_EgoMotion) {
        const std::lock_guard<std::mutex> lock(mtx_running_);
        ego_pose_data_ = data;
    };

    DECLARE_SUB_CALLBACK(MAF_FusionSmoothObjectResult) {
        const std::lock_guard<std::mutex> lock(mtx_running_);
        fusion_data_ = data;
    };
 	
	DECLARE_SUB_CALLBACK(MAF_MSDPlanningPlan) {
        const std::lock_guard<std::mutex> lock(mtx_running_);
        msd_planning_data_ = data;
    };

    DECLARE_SUB_CALLBACK(MFF_CE_Request) {
        const std::lock_guard<std::mutex> lock(mtx_running_);
        mff_main_ce_request_data_ = data;
    };

    DECLARE_PUB(MFF_CE_Result);
    DECLARE_PUB_CALLBACK(MFF_CE_Result);


};

}  // namespace ce
}  // namespace ep33l
}  // namespace mff
