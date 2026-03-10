
// #include "mlog_macro.h"
// #include "utils/common_api.h"
// #include "utils/common_registry.h"
// #include "utils/common_condition.h"
// #include "state/state_root.h"

// #include "mtime_core/mtime.h"
// #include "rapidjson_helper.h"
#include "mjson/mjson.hpp"
#include "core_mlog_macro.h"
#include "utils_common.h"

#include "mtime_core/mtime.h"
#include "core_mjson_helper.h"
#include "const_define.h"
#include "utils/core_common_api.h"
#include "yaml-cpp/yaml.h"

#include <fstream>    // std::ifstream
#include <string>     // std::string
#include <algorithm>  // std::remove_if  std::fill
#include <atomic>
#include <regex>
#include <unistd.h>

#include <chrono>
#include <thread>

namespace mff {
namespace ep33l {
namespace main {

#define SET_CAMERA_STATUS(SIGNAL, CAMERA_NAME)                                                    \
    do {                                                                                          \
        const auto camera_status =                                                                \
            MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_NAME]; \
        if (!camera_status.IsReady()) {                                                           \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 5);                      \
        } else if (camera_status.ToExternalCode() == 1) {                                         \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 1);                      \
        } else if (camera_status.ToExternalCode() == 2) {                                         \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 2);                      \
        } else if (camera_status.ToExternalCode() == 3) {                                         \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 3);                      \
        } else if (camera_status.ToExternalCode() == 4) {                                         \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 4);                      \
        } else {                                                                                  \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 0);                      \
        }                                                                                         \
    } while (false)

#define SET_CAMERA_CALIB_STATUS(SIGNAL, CAMERA_NAME)                                              \
    do {                                                                                          \
        const auto camera_status =                                                                \
            MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_NAME]; \
        if (camera_status.calib_status != CameraCalibStatusType::OK) {                            \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 0);                      \
        } else {                                                                                  \
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, camera_info.SIGNAL, 1);                      \
        }                                                                                         \
    } while (false)

#define SET_DID_ERROR(CAMERA_NUM, DID_NAME, CAMERA_BIT_STATUS, CAMERA_ID)                         \
    do {                                                                                          \
        auto& all_camera_errors = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);                            \
        if (CAMERA_BIT_STATUS == 0) {                                                             \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_OB_integrated_testing =  \
                0;                                                                                \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Communication_test = 0;  \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Data_link_Check = 0;     \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_ABIST = 0;               \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_WatchDog = 0;            \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Register_detection = 0;  \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.Reserved = 0;                         \
        } else {                                                                                  \
            all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.Reserved = 1;                         \
            if ((CAMERA_BIT_STATUS & 0x0020) == 0x0020) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME                                   \
                    .CAMERA_NUM##_OB_integrated_testing = 1;                                      \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0010) == 0x0010) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Communication_test = \
                    1;                                                                            \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0001) == 0x0001) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Data_link_Check = 1; \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0002) == 0x0002) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_ABIST = 1;           \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0100) == 0x0100) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_WatchDog = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0004) == 0x0004) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Control_flow_monitoring = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0040) == 0x0040) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Register_detection = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0080) == 0x0080) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_RAM_ROM_ECC = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0008) == 0x0008) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_WatchDog = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0100) == 0x0100) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_temperature_detection = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0200) == 0x0200) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Serializer_logic_circuit_detection = 1;        \
            }                                                                                     \
            if ((CAMERA_BIT_STATUS & 0x0400) == 0x0400) {                                         \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_serdes_lock = 1;        \
            }                                                                                     \
        }                                                                                         \
                                                                                                  \
        if (CAMERA_BIT_STATUS != 0) {                                                             \
            MFF_LOG_DEBUG(                                                                         \
                "DID:camera_id:%d,bit0:%d,bit1:%d,bit2:%d,bit3:%d,bit4:%d.bit3:%d", CAMERA_ID,           \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME                                   \
                    .CAMERA_NUM##_OB_integrated_testing,                                          \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Communication_test,  \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Data_link_Check,     \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_ABIST,               \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_WatchDog,            \
                all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.CAMERA_NUM##_Control_flow_monitoring);           \
        }                                                                                         \
        MFF_LOG_DEBUG("%s, Reserved is %d",#DID_NAME, all_camera_errors.CAMERA_NUM##_Error_##DID_NAME.Reserved);   \
    } while (0)

#define RECORD_LIDAR_ERROR(LIDAR_ID, LIDAR_ERROR)                                                                            \
    MFF_LOG_IF(ERROR, MREG_VAL_GET(MSF_LidarStatusReport)->status[LIDAR_ID].error.LIDAR_ERROR,                               \
                "%s lidar "#LIDAR_ERROR" occur, Please fix lidar hardware!", LIDAR_ID==0 ? "Left" : "Right");

#define SEND_LIDAR_ERROR_CFDI(LIDAR_ID, LIDAR_ERROR, ERROR_BIT)                                                                                 \
    {                                                                                                                                           \
        const int bitIndex = ERROR_BIT + 16 * LIDAR_ID;                                                                                         \
        if((error.LidarSomeipSub_Err & 0x2) != 0x2 && error.LIDAR_ERROR){                                                                       \
            setBitToOne<uint32_t>(lidar_error_check, bitIndex);                                                                                 \
        }                                                                                                                                       \
    }

const std::map<uint8_t, uint8_t> kCameraIndexMap{
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR, 0},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE, 1},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT, 2},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT, 3},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID, 4},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR, 5},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR, 6},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE, 7},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE, 8},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE, 9},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE, 10}};

// leave 0 as an invalid command id just
static std::atomic<uint32_t> cmd_id{1};

bool IsEqualTrackId(maf_landmark::TrackId id_1, maf_landmark::TrackId id_2) {
    return (id_1.count == id_2.count)
        && (id_1.id == id_2.id)
        && (id_1.linked_id == id_2.linked_id)
        && (id_1.area_id == id_2.area_id)
        && (id_1.map_id == id_2.map_id);
}

bool IsEqualRoadId(maf_landmark::TrackId id_1, maf_landmark::TrackId id_2) {
    return (id_1.id == id_2.id)
        && (id_1.linked_id == id_2.linked_id)
        && (id_1.area_id == id_2.area_id)
        && (id_1.map_id == id_2.map_id);
}

// lidar DID
void SetDIDLidarStatus(TMAS::msf_define::MeasuredValue_Lida_EOL_calibration_status_0xb007& all_lidars, uint8_t lidar_id, uint8_t error) {
    if (lidar_id == 1 || lidar_id == UINT8_MAX) all_lidars.left_Lida_EOL_calibration_status = error;
    if (lidar_id == 2 || lidar_id == UINT8_MAX)
        all_lidars.right_Lida_EOL_calibration_status = error;
    MFF_LOG_IF(DEBUG, error, "%s triggered for Lidar(%d) with error(%d).", __FUNCTION__, lidar_id, error);
}


void SetDIDACELidarSts(TMAS::msf_define::MeasuredValue_Lida_online_calibration_status_0xb008& all_lidars, uint8_t lidar_id, uint8_t error) {
    if (error == msf_lidar::LidarStatus::None || error == msf_lidar::LidarStatus::On_Calibration) return;
    uint8_t code = 0;
    if(error == msf_lidar::LidarStatus::No_Calibration) code = 1;


    if (lidar_id == 1 || lidar_id == UINT8_MAX) {
       all_lidars.right_Lida_online_calibration_status &= 0xFEFFFFFF;    // reset bit24
       all_lidars.right_Lida_online_calibration_status |= code << 24;
    }
    if (lidar_id == 2 || lidar_id == UINT8_MAX){
        all_lidars.right_Lida_online_calibration_status &= 0xFDFFFFFF;   // reset bit25
        all_lidars.right_Lida_online_calibration_status |= code << 25;
    }

    MFF_LOG_IF(DEBUG, error, "%s triggered for Lidar(%d) with right_Lida_online_calibration_status(%d).", __FUNCTION__, lidar_id, all_lidars.right_Lida_online_calibration_status);
}

void SetDIDACELidarRep(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response& response){
    auto& did_ace_lidar = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).Lida_online_calibration_status_0xb008;
    // reset
    did_ace_lidar.left_Lida_online_calibration_status &= 0x0;
    did_ace_lidar.right_Lida_online_calibration_status &= 0x3000000;

    did_ace_lidar.left_Lida_online_calibration_status |= response.Online_Calibration_result1;
    did_ace_lidar.left_Lida_online_calibration_status |= response.Online_Calibration_result2 << 8;
    did_ace_lidar.left_Lida_online_calibration_status |= response.Online_Calibration_result3 << 16;
    did_ace_lidar.left_Lida_online_calibration_status |= response.Online_Calibration_result4 << 24;
    did_ace_lidar.right_Lida_online_calibration_status |= response.Online_Calibration_result5;
    did_ace_lidar.right_Lida_online_calibration_status |= response.Online_Calibration_result6 << 8;
    did_ace_lidar.right_Lida_online_calibration_status |= response.Online_Calibration_result7 << 16;

    MFF_LOG_INFO("%s triggered with left_Lida_online_calibration_status(%d) and right_Lida_online_calibration_status(%d).", __FUNCTION__,
                did_ace_lidar.left_Lida_online_calibration_status,
                did_ace_lidar.right_Lida_online_calibration_status);

}

/// @brief 兼容性代码，取新的状态节点
/// @return
static SMStatePtrT getNewState(const std::string& stateName) {
    static std::unordered_map<std::string, SMStatePtrT> mNameState;
    auto it = mNameState.find(stateName);
    SMStatePtrT pNewState = nullptr;
    if (it == mNameState.end()) {
        pNewState = MREG_VAL_GET(mff_root)->substate_get(stateName);
        mNameState[stateName] = pNewState;
    } else {
        pNewState = it->second;
    }
    return pNewState;
}

/// @brief 兼容性代码，取新的状态节点
/// @return  若有新节点则返回是否激活，否则返回 旧的计算方法
static bool IsStateActive(const SMStateCstPtrT state, const std::string& stateName, bool ret) {
    auto* pNewState = getNewState(stateName);
    if (nullptr == pNewState) {
        return ret;
    }
    return state == pNewState;
}

bool IsMrmActive(const SMStatePtrT& state) {
    return IsStateActive(state, MFF_MCORE::NAME_STATE_MRM, false);
}
bool IsForbiddenActive(const SMStatePtrT& state) {
    return IsStateActive(state, MFF_MCORE::NAME_STATE_FORBIDDEN, false);
}

bool IsEPAStandby(const SMStatePtrT& state) {
    return IsStateActive(state, "StateEPAStandby", false);
}

bool IsFollowCPActive(const SMStatePtrT& state) {
    return IsStateActive(state, "StateFollowCP", false);
}
std::string ReadCalibrationFlag() {
    auto calib_file_path = CFG_GET(calib.calib_file);
    std::ifstream calib_file(calib_file_path);
    if (!calib_file.is_open() || calib_file.fail() || calib_file.bad()) {
        MFF_LOG_WARN("Failed to open %s.", calib_file_path.data());
        return "";
    }
    calib_file.sync();
    std::string content((std::istreambuf_iterator<char>(calib_file)),
                        (std::istreambuf_iterator<char>()));
    // remove whitespace to make it a bit more robust
    content.erase(std::remove_if(content.begin(), content.end(), ::isspace), content.end());
    return content;
}

CalibrationStatus GetCalibrationStatus() {
    std::string result = ReadCalibrationFlag();
    if (result == "1") {
        return CalibrationStatus::CALIBRATED;
    } else if (result == "2") {
        return CalibrationStatus::AFTERSALES_AC;
    } else {
        // no file, or empty, or "0" go to PLAC
        return CalibrationStatus::PLAC;
    }
}

bool RewriteCalibrationResult(CalibrationStatus mode) {
    auto calib_file_path = CFG_GET(calib.calib_file);
    std::ofstream calib_file(calib_file_path);
    // MFF_LOG_INFO("Received request to rewrite calib file.");
    if (calib_file.is_open() && calib_file.good()) {
        if (mode == CalibrationStatus::PLAC) {
            calib_file << "0";
        } else if (mode == CalibrationStatus::AFTERSALES_AC) {
            calib_file << "2";
        } else {
            calib_file << "1";
        }
        calib_file.flush();
        sync();
    }
    if (!calib_file.is_open() || calib_file.bad() || calib_file.fail()) {
        MFF_LOG_ERROR("Failed to write result to %s, needs to recalibrate.",
                      calib_file_path.c_str());
        return false;
    }
    return true;
}

std::string ReadResetFlag() {
    auto reset_flag_file = MREG_VALMEM_GET(mff_config, reset_flag_file);
    std::ifstream reset_file(reset_flag_file);
    if (!reset_file.is_open() || reset_file.fail() || reset_file.bad()) {
        MFF_LOG_WARN("Failed to open %s.", reset_flag_file.data());
        return "";
    }
    reset_file.sync();
    std::string content((std::istreambuf_iterator<char>(reset_file)),
                        (std::istreambuf_iterator<char>()));
    // remove whitespace to make it a bit more robust
    content.erase(std::remove_if(content.begin(), content.end(), ::isspace), content.end());
    return content;
}

uint8_t GetResetStatus() {
    std::string result = ReadResetFlag();
    if (result == "1") {
        return 1;
    } else {
        return 0;
    }
}

std::string ReadSaveEnvFlag(){
    MFF_LOG_INFO("enter ReadSaveEnvFlag");
    auto saveEnv_flag_path = CFG_GET(saveEnv_flag_file);
    std::ifstream saveEnv_file(saveEnv_flag_path);
    if (!saveEnv_file.is_open() || saveEnv_file.fail() || saveEnv_file.bad()) {
        MFF_LOG_WARN("Failed to open %s.", saveEnv_flag_path.data());
        return "";
    }
    std::string content((std::istreambuf_iterator<char>(saveEnv_file)),
                        (std::istreambuf_iterator<char>()));
    // remove whitespace to make it a bit more robust
    content.erase(std::remove_if(content.begin(), content.end(), ::isspace), content.end());
    saveEnv_file.close();
    MFF_LOG_INFO("leave ReadSaveEnvFlag");
    return content;
}

uint8_t GetSaveEnvStatus(){
    std::string result = ReadSaveEnvFlag();
    if (result == "1") {
        return 1;
    } else {
        return 0;
    }
}

uint64_t TrackIdToHMIId(maf_landmark::TrackId track_id){
    return track_id.linked_id * 10000000 + track_id.id *100 + track_id.count;
}

bool RewriteSaveEnvFlag(uint8_t mode){
    MFF_LOG_INFO("enter rewrite SaveEnv, mode :%d", mode);
    auto saveEnv_flag_path = CFG_GET(saveEnv_flag_file);
    std::ofstream saveEnv_file(saveEnv_flag_path, std::ios::trunc);
    if (saveEnv_file.is_open()) {
        saveEnv_file << static_cast<int>(mode) << std::endl;
        if(saveEnv_file.fail()){
            MFF_LOG_ERROR("Failed to write result to %s.",
                      saveEnv_flag_path.c_str());
            saveEnv_file.clear();
            return false;
        }
        saveEnv_file.close();
        MFF_LOG_INFO(" rewrite saveEnv flag susccess, flag:%d", mode);
        MREG_VAL_SET(current_save_env_status, mode);
        return true;
    }
    else{
        MFF_LOG_ERROR("Failed to open file: %s.",
                      saveEnv_flag_path.c_str());
        return false;
    }
}


bool RewriteResetFlag(uint8_t mode) {
    auto reset_flag_path = MREG_VALMEM_GET(mff_config, reset_flag_file);
    std::ofstream reset_file(reset_flag_path);
    // MFF_LOG_INFO("Received request to rewrite calib file.");
    if (reset_file.is_open() && reset_file.good()) {
        if (mode == 0) {
            reset_file << "0";
        } else {
            reset_file << "1";
        }
        reset_file.flush();
        sync();
    }
    if (!reset_file.is_open() || reset_file.bad() || reset_file.fail()) {
        MFF_LOG_ERROR("Failed to write result to %s, needs to recalibrate.",
                      reset_flag_path.c_str());
        return false;
    }
    return true;
}

std::string ExtractCameraStatusFromLog(const std::string& log_file_path,
                                       const std::string& match_regex, uint8_t group_id) {
    std::ifstream log(log_file_path);
    if (log.fail()) return "";
    std::string line;
    std::regex rgx(match_regex);
    std::smatch matches;
    while (std::getline(log, line)) {
        if (std::regex_search(line, matches, rgx)) {
            // if matched, return the specific group value unless there is no such group
            return (matches.size() > group_id) ? matches.str(group_id) : matches.str(0);
        }
    }
    return "";
}

void CalculateCruiseSpeed(bool Increase, bool long_press) {
    int16_t& cur_speed = MREG_VAL_GET(cruise_speed);
    if (cur_speed == -1) {
        cur_speed = MREG_VAL_GET(target_speed_last);
    }
    int8_t step = long_press ? 1 : 3;
    step *= (Increase ? 1 : -1);
    cur_speed += step;
    if (!long_press) {
        cur_speed = std::round((double)cur_speed / 5.0) * 5;
    }
    auto& highway_config = CFG_GET(pilot);
    if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(target_state)) || CM(IsCurrentInUNPActiveState)()){
        if(CM(IsCurrentDrivingOnHighway)()){
            cur_speed = clamp(cur_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        }else{
            cur_speed = clamp(cur_speed, highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
        }
    }else{
        cur_speed = clamp(cur_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }
    MFF_LOG_INFO("CalculateCruiseSpeed active set cruise_speed: %d", cur_speed);
    // // for short press, round up to 5N;
    // if (!long_press && (cur_speed % 5 != 0)) {
    //     cur_speed = (Increase ? cur_speed : cur_speed + 4) / 5 * 5;
    // }
    // set the value that we will send back to CAN
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI, cur_speed);
}

void CalculateCruiseTimeDistance(bool Increase) {
    // AGGRESIVE = 0,
    // MODERATE_AGGRESIVE = 1,
    // NORMAL = 2,
    // MODERATE_CONSERVATIVE = 3,
    // CONSERVATIVE = 4,
    uint8_t& cur_distance = MREG_VAL_GET(cruise_time_distance);
    if (Increase && cur_distance < 4) cur_distance += 1;
    if (!Increase && cur_distance > 0) {
        cur_distance -= 1;
        if(MREG_VAL_GET(HNPSaftyNvaiMode) == 2){
            MREG_VAL_GET(is_decrease_CruiseTimeDistance) = 1;
        }
    }
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
                    cur_distance + 1);
    TriggerEvent("WriteTimeDistance");
    // MFF_LOG_INFO("CAN request time distance: %d", timeDistance);
}

uint32_t SetRunningMode(RunningMode mode) {

    return MFF_MCORE::SetRunningMode(mode);
}

uint32_t SetFunctionMode(FunctionMode mode) {
    return MFF_MCORE::SetFunctionMode(mode);
}

uint32_t SwitchPlanningMode(FunctionMode mode) {
    return MFF_MCORE::SwitchPlanningMode(mode);
}

uint32_t EnableAutoDrive(bool enable) {
    return MFF_MCORE::EnableAutoDrive(enable);
}

// 清除自车后方的导航限速信息，只保留自车后方最近一条限速与自车前方的限速信息
void ClearOldSDLimits(){
    auto& sdmap_limits = MREG_VAL_GET(sdmap_speed_limits);
    auto& sdmap_camera_limits = MREG_VAL_GET(sdmap_camera_speed_limits);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    // 找到 sdmap_limits[index-1].start_position <= cur_odo < sdmap_limits[index].start_position
    size_t index = 0;
    MFF_FOR_START (index = 0; index < sdmap_limits.size(); ++index) {
        if (sdmap_limits[index].start_position > cur_odo) break;
        MFF_FOR_END
    }
    // 把 0..index-2 的元素都删除
    if (index > 1) {
        sdmap_limits.erase(sdmap_limits.begin(), sdmap_limits.begin() + index - 1);
    }

    // 找到 start_position 在后方300m的电子眼限速
    size_t camera_index = 0;
    MFF_FOR_START (camera_index = 0; camera_index < sdmap_camera_limits.size(); ++camera_index) {
        if (sdmap_camera_limits[camera_index].start_position + 300 > cur_odo) break;
        MFF_FOR_END
    }
    // 把 后方300m外 的元素都删除
    if (camera_index > 1) {
        sdmap_camera_limits.erase(sdmap_camera_limits.begin(), sdmap_camera_limits.begin() + camera_index - 1);
    }
}

FusionSpeedLimit GetHQSpeedLimit(){
    FusionSpeedLimit hq_speed_limit = {};

    double hdmap_start_position = MREG_VALMEM_GET(ddld_landmark_navi_report, start_position);

    const auto &speed_limit_ddld = MREG_VAL_GET(speed_limit_info_ddld);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    auto hdmap_limit = MREG_VALMEM_GET(ddld_landmark_navi_report, speed_limit);
    if(CM(IsCurrentDrivingOnHighway)()){
        // if(MREG_VAL_GET(road_class) == 0x0 && MREG_VAL_GET(ddld_hq_report).speed_limit < 80){
        //     hq_speed_limit.speed = std::max<uint8_t>(80, (uint8_t)(hdmap_limit));
        // }else{
            hq_speed_limit.speed = std::max<uint8_t>(60, MREG_VAL_GET(ddld_hq_report).speed_limit);
        // }
    }else{
        hq_speed_limit.speed = std::max<uint8_t>(40, MREG_VAL_GET(ddld_hq_report).speed_limit);

        // 如果 urban HQ速度不大于40，则MAF限速与HQ限速修改速度
        if(hq_speed_limit.speed <= 40){
            hq_speed_limit.speed = std::max<uint8_t>({40, (uint8_t)(MREG_VAL_GET(ddld_hq_report).speed_limit), (uint8_t)(hdmap_limit)});
        }
    }

    // if(hq_speed_limit.speed > 0){
    //     PersonalizedRegulaSpeed(hq_speed_limit.speed);
    // }
    MFF_LOG_DEBUG("HQ speed! speed(%d),start_position(%f)!", hq_speed_limit.speed, hq_speed_limit.start_position);

    return  hq_speed_limit;
}

FusionSpeedLimit GetRampSpeedLimit(bool is_ddld){
    FusionSpeedLimit ramp_speed_limit = {};
    ramp_speed_limit.speed = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, speed_limit) : MREG_VALMEM_GET(hdmap_landmark_navi_report, speed_limit);
    ramp_speed_limit.start_position = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, start_position) : MREG_VALMEM_GET(hdmap_landmark_navi_report, start_position);
    // static uint8_t last_hdmap_limit = ramp_speed_limit.speed;
    // static double last_start_position = ramp_speed_limit.start_position;
    /*
    uint8_t drive_style_speed = 60;
    // 3-70;  1-50;  0/2-60  
    switch(MREG_VAL_GET(drive_style_val)){
        case 0x3: drive_style_speed = 70;
                  break;
        case 0x1: drive_style_speed = 60;
                  break;
        default:
            drive_style_speed = 60;
            break;
    }
    */

    /*
    // 检查HQ限速
    if (MREG_VAL_GET(ddld_hq_report).speed_limit != 0) {
        //有HQ限速:max(60,HQ)
        ramp_speed_limit.speed = std::max<uint8_t>(MREG_VAL_GET(ddld_hq_report).speed_limit, 60);
        MFF_LOG_INFO("[SetSpeed] HNP using HQ speed limit: %d", MREG_VAL_GET(ddld_hq_report).speed_limit);
        return ramp_speed_limit;
    } else {
        //无HQ限速:60
        ramp_speed_limit.speed = 60;
        MFF_LOG_INFO("[SetSpeed] Has not HQ speed limit. using 60.");
    }
    */
    if (MREG_VAL_GET(ddld_hq_report).speed_limit != 0) {
        MFF_LOG_DEBUG("Has HQ speed limit");
        if(MREG_VAL_GET(ddld_hq_report).speed_limit > 60) {
            ramp_speed_limit.speed  = MREG_VAL_GET(ddld_hq_report).speed_limit;
            PersonalizedRegulaSpeed(ramp_speed_limit.speed);
            MFF_LOG_INFO("HQ > 60, Using hq personalized speed limit: %d.", ramp_speed_limit.speed);
        } else {
            ramp_speed_limit.speed = 60;
            MFF_LOG_INFO("HQ < 60, hq speed limit: %d. using 60.", MREG_VAL_GET(ddld_hq_report).speed_limit);
        }

    } else {
        ramp_speed_limit.speed = 60;
        MFF_LOG_INFO("NO HQ speed limit, using 60.")
    }
    

    // if(ramp_speed_limit.speed > 0){
    //     PersonalizedRegulaSpeed(ramp_speed_limit.speed);
    // }

    // ramp_speed_limit.speed = std::max<uint8_t>(ramp_speed_limit.speed,drive_style_speed);
    // ramp_speed_limit.speed = ramp_speed_limit.speed < 50 ? 50 : ramp_speed_limit.speed;
    // ramp_speed_limit.speed = drive_style_speed;
    MFF_LOG_INFO("Enter the ramp!ramp speed limit(%d),start_position(%f)!",
                ramp_speed_limit.speed, ramp_speed_limit.start_position);

    return  ramp_speed_limit;
}

FusionSpeedLimit GetUNPHighWaySpeedLimit(bool is_ddld, bool is_fake, bool is_preactive){
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.set_speed);
    auto& sdmap_limits = MREG_VAL_GET(sdmap_speed_limits);
    auto& sdmap_camera_limits = MREG_VAL_GET(sdmap_camera_speed_limits);
    double hdmap_start_position = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, start_position) : MREG_VALMEM_GET(hdmap_landmark_navi_report, start_position);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    auto hdmap_limit = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, speed_limit): MREG_VALMEM_GET(hdmap_landmark_navi_report, speed_limit);
    int cruise_spd_source = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, cruise_speed_source): MREG_VALMEM_GET(hdmap_landmark_navi_report, cruise_speed_source);

    uint8_t sdmap_camera_limit = 0;
    uint8_t sdmap_boardsign_limit = 0;
    FusionSpeedLimit fusion_speed_limit = {};

    // 找到后方第一个限速牌限速并赋值
    MFF_FOR_START (size_t index = 0; index < sdmap_limits.size() && !is_fake; ++index) {
        MFF_LOG_DEBUG("[SetSpeed] boardsign speed limit:%d, start_position:%f", sdmap_limits[index].speed_limit,sdmap_limits[index].start_position - cur_odo);
            if (sdmap_limits[index].start_position > cur_odo) break;
            sdmap_boardsign_limit = sdmap_limits[index].speed_limit;
        MFF_FOR_END
    }

    if(2 == cruise_spd_source){
        fusion_speed_limit.speed = hdmap_limit;
        MFF_LOG_INFO("[SetSpeed] Get cruise_spd_source speed: %d", fusion_speed_limit.speed);
        return fusion_speed_limit;
    }

    // 检查HQ限速
    if (MREG_VAL_GET(ddld_hq_report).speed_limit != 0) {
        FusionSpeedLimit fusion_speed_limit = GetHQSpeedLimit();
        PersonalizedRegulaSpeed(fusion_speed_limit.speed);
        MFF_LOG_DEBUG("[0703SetSpeed] UNP using HQ speed limit: %d", fusion_speed_limit.speed);
        return fusion_speed_limit;
    }

    //电子眼限速
    MFF_LOG_DEBUG("电子眼数量: %ld.", sdmap_camera_limits.size());


    MFF_FOR_START (size_t index = 0; index < sdmap_camera_limits.size(); ++index) {
        MFF_LOG_DEBUG("[SetSpeed] Get sdmap_camera_limits, start_position: %f, cur_odo: %f, speed_limit: %d, unp highway",
                     sdmap_camera_limits[index].start_position - cur_odo, cur_odo, sdmap_camera_limits[index].speed_limit);
        if (sdmap_camera_limits[index].start_position > cur_odo &&
            sdmap_camera_limits[index].start_position < cur_odo + 100){
            fusion_speed_limit.start_position = 0;
            
            if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) < sdmap_camera_limits[index].speed_limit) {
                //当前setspeed<电子眼限速，维持当前限速
                fusion_speed_limit.using_last_speedlimit = true;
                MFF_LOG_DEBUG("[SetSpeed]当前setspeed<电子眼限速,维持当前限速! 当前表显限速: %f ,电子眼限速: %d",
                            MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),sdmap_camera_limits[index].speed_limit);
            } else {
                //当前setspeed>电子眼限速，使用max(40,电子眼)
                fusion_speed_limit.using_last_speedlimit = false;
                fusion_speed_limit.speed = std::max<uint8_t>(40, sdmap_camera_limits[index].speed_limit);
                MFF_LOG_DEBUG("[SetSpeed]当前setspeed > 电子眼限速.生效电子眼限速! 当前表显限速: %f ,电子眼限速: %d",
                            MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),sdmap_camera_limits[index].speed_limit);
            }
            MFF_LOG_DEBUG("[SetSpeed] UNP Get eye limit: %d, start position: %f, raw speed limit: %d, is_preactive %d",
            sdmap_camera_limits[index].speed_limit,sdmap_camera_limits[index].start_position,MREG_VAL_GET(raw_speed_last), (int)is_preactive);
            break;
        }
        MFF_FOR_END
    }
    MFF_LOG_DEBUG("%s, fake state is %d", __FUNCTION__, (int)is_fake);

    if(fusion_speed_limit.speed != 0){
        PersonalizedRegulaSpeed(fusion_speed_limit.speed);
        MFF_LOG_INFO("[SetSpeed] Get fusion_speed_limit speed: %d", fusion_speed_limit.speed);
        return fusion_speed_limit;
    }

    //不在电子眼限速范围内，生效max(MAF限速，限速牌)

    fusion_speed_limit.speed = std::max<uint8_t>({40, (uint8_t)hdmap_limit, sdmap_boardsign_limit});
    MFF_LOG_DEBUG("[SetSpeed] UNP Get NO Camera Speed fusion_speed_limit speed: %d", fusion_speed_limit.speed);

    // ddld
    // 根据道路类型限制UNP速度
    // if (is_ddld){
    //     const auto &speed_limit_ddld = MREG_VAL_GET(speed_limit_info_ddld);
    //     uint8_t max_road_speed = 60;
    //     //  高速路&国道&城市快速路&省道
    //     if(MREG_VAL_GET(road_class) == 0x0 || MREG_VAL_GET(road_class) == 0x1 ||
    //         MREG_VAL_GET(road_class) == 0x6 || MREG_VAL_GET(road_class) == 0x2){
    //         if(speed_limit_ddld.lane_count >= 2){
    //             max_road_speed = 80;
    //         }
    //         else{
    //             max_road_speed = 60;
    //         }
    //     }
    //     //  主路&县级道路&郊区道路&次干路&乡村道路&支路&非导航道路
    //     else if(MREG_VAL_GET(road_class) == 0x3 || MREG_VAL_GET(road_class) == 0x7
    //     || MREG_VAL_GET(road_class) == 0x8 || MREG_VAL_GET(road_class) == 0x5
    //     || MREG_VAL_GET(road_class) == 0x4 || MREG_VAL_GET(road_class) == 0x9 || MREG_VAL_GET(road_class) == 0xA){
    //         if(speed_limit_ddld.lane_count >= 3){
    //             max_road_speed = 80;
    //         }
    //         else if(speed_limit_ddld.lane_count == 2){
    //             max_road_speed = 60;
    //         }
    //         else{
    //             max_road_speed = 40;
    //         }
    //     }
    //     fusion_speed_limit.speed = std::min<uint8_t>(std::max<uint8_t>({(uint8_t)hdmap_limit, sdmap_boardsign_limit, 40}),max_road_speed);
    // }
    // else{
    //     fusion_speed_limit.speed = std::max<uint8_t>({(uint8_t)hdmap_limit, sdmap_boardsign_limit, 40});
    // }

    static uint8_t speedFlag = 0;
    if(speedFlag != fusion_speed_limit.speed){
        MFF_LOG_INFO("[SetSpeed] Get fusion_speed_limit speed: %d,sdmap speed(%d),hdmap(%d)", fusion_speed_limit.speed,sdmap_boardsign_limit,hdmap_limit);
    }
    speedFlag = fusion_speed_limit.speed;

    // UNP状态下 hdmap&&sdmap无效，则使用如下原则
    if(sdmap_camera_limit <= 0 && sdmap_boardsign_limit <= 0 && hdmap_limit <= 0){
        const auto& lane_center_reports = MREG_VAL_GET(lane_center_report).size();
        if(lane_center_reports > 0 && lane_center_reports <= 1){
            fusion_speed_limit.speed = 40;
        }else if(lane_center_reports >= 2 && lane_center_reports <= 3){
            fusion_speed_limit.speed = 60;
        }else if(lane_center_reports >= 4){
            fusion_speed_limit.speed = 80;
        }else{
            fusion_speed_limit.speed = 40;
        }
        // MFF_LOG_INFO("[SetSpeed] Get lane count speed: %d.", fusion_speed_limit.speed);
    }else{
        // PersonalizedRegulaSpeed(fusion_speed_limit.speed);
    }

    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    // sanity check just in case
    if (fusion_speed_limit.speed < highway_config.unp.unp_min_cruise_speed_kph)
        fusion_speed_limit.speed = highway_config.unp.unp_min_cruise_speed_kph;
    if (fusion_speed_limit.speed > highway_config.unp.unp_max_cruise_speed_kph)
        fusion_speed_limit.speed = highway_config.unp.unp_max_cruise_speed_kph;

    PersonalizedRegulaSpeed(fusion_speed_limit.speed);
    return fusion_speed_limit;

}

FusionSpeedLimit GetHNPHighWaySpeedLimit(bool is_ddld, bool is_fake, bool is_preactive){
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.set_speed);
    auto& sdmap_limits = MREG_VAL_GET(sdmap_speed_limits);
    auto& sdmap_camera_limits = MREG_VAL_GET(sdmap_camera_speed_limits);
    double hdmap_start_position = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, start_position) : MREG_VALMEM_GET(hdmap_landmark_navi_report, start_position);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    auto hdmap_limit = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, speed_limit): MREG_VALMEM_GET(hdmap_landmark_navi_report, speed_limit);
    int road_spd_limit = is_ddld ?
    MREG_VALMEM_GET(ddld_landmark_navi_report, road_speed_limit): MREG_VALMEM_GET(hdmap_landmark_navi_report, road_speed_limit);

    uint8_t sdmap_camera_limit = 0;
    uint8_t sdmap_boardsign_limit = 0;
    FusionSpeedLimit fusion_speed_limit = {};

    // 找到后方第一个限速牌限速并赋值
    MFF_FOR_START (size_t index = 0; index < sdmap_limits.size() && !is_fake; ++index) {
        MFF_LOG_DEBUG("[SetSpeed] boardsign speed limit:%d, start_position:%f", sdmap_limits[index].speed_limit,sdmap_limits[index].start_position - cur_odo);
            if (sdmap_limits[index].start_position > cur_odo) break;
            sdmap_boardsign_limit = sdmap_limits[index].speed_limit;
        MFF_FOR_END
    }


    if(6 == road_spd_limit){
        if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) <= 80) {
            //当前setspeed<=80，维持当前限速
            fusion_speed_limit.using_last_speedlimit = true;
            fusion_speed_limit.speed = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI);
            MFF_LOG_INFO("[SetSpeed][单车道施工路段] 当前限速AIPilotDrvrSelTrgtSpd_HMI: %f", 
                        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI));
        } else {
            fusion_speed_limit.using_last_speedlimit = false;
            fusion_speed_limit.speed = 80;
        }
        MFF_LOG_INFO("[SetSpeed] Get road_spd_limit speed: %d", fusion_speed_limit.speed);
        return fusion_speed_limit;
        
    }

    // 检查HQ限速
    if (MREG_VAL_GET(ddld_hq_report).speed_limit != 0) {
        FusionSpeedLimit fusion_speed_limit = GetHQSpeedLimit();
        MFF_LOG_DEBUG("[SetSpeed] HNP using HQ speed limit: %d", fusion_speed_limit.speed);
        PersonalizedRegulaSpeed(fusion_speed_limit.speed);
        return fusion_speed_limit;
    }


    //电子眼限速
    MFF_LOG_DEBUG("电子眼数量: %ld.", sdmap_camera_limits.size());
    MFF_FOR_START (size_t index = 0; index < sdmap_camera_limits.size(); ++index) {
        MFF_LOG_DEBUG("[SetSpeed] Get sdmap_camera_limits, start_position: %f, cur_odo: %f, speed_limit: %d, hnp highway ",
                     sdmap_camera_limits[index].start_position - cur_odo, cur_odo, sdmap_camera_limits[index].speed_limit);
        if (sdmap_camera_limits[index].start_position > cur_odo &&
            sdmap_camera_limits[index].start_position < cur_odo + 200){
            fusion_speed_limit.start_position = 0;
            
            if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) < sdmap_camera_limits[index].speed_limit) {
                //当前setspeed<电子眼限速，维持当前限速
                fusion_speed_limit.using_last_speedlimit = true;
                MFF_LOG_DEBUG("[SetSpeed]当前setspeed < 电子眼限速,维持当前限速! 当前表显限速: %f ,电子眼限速: %d",
                            MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),sdmap_camera_limits[index].speed_limit);
            } else {
                //当前setspeed>电子眼限速，使用max(60,电子眼)
                fusion_speed_limit.using_last_speedlimit = false;
                fusion_speed_limit.speed = std::max<uint8_t>(60, sdmap_camera_limits[index].speed_limit);
                MFF_LOG_DEBUG("[SetSpeed]当前setspeed > 电子眼限速,生效电子眼限速! 当前表显限速: %f ,电子眼限速: %d",
                            MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),sdmap_camera_limits[index].speed_limit);
            }
            MFF_LOG_DEBUG("[SetSpeed] HNP Get eye limit: %d, start position: %f, raw speed limit: %d is_preactive %d,fusion_speed_limit.speed : %d.",
            sdmap_camera_limits[index].speed_limit,sdmap_camera_limits[index].start_position,MREG_VAL_GET(raw_speed_last), (int)is_preactive,fusion_speed_limit.speed );
            break;
        }
        MFF_FOR_END
    }
    MFF_LOG_DEBUG("%s, fake state is %d", __FUNCTION__, (int)is_fake);

    if(fusion_speed_limit.speed != 0){
        PersonalizedRegulaSpeed(fusion_speed_limit.speed);
        MFF_LOG_INFO("[SetSpeed] Get fusion_speed_limit speed: %d", fusion_speed_limit.speed);
        return fusion_speed_limit;
    }
    
    //不在电子眼限速范围内，生效max(MAF限速，限速牌)    
    fusion_speed_limit.speed = std::max<uint8_t>((uint8_t)hdmap_limit, sdmap_boardsign_limit);
    MFF_LOG_DEBUG("[SetSpeed] HNP Get NO Camera Speed fusion_speed_limit speed: %d", fusion_speed_limit.speed);

    // fusion_speed_limit.speed = std::max<uint8_t>({(uint8_t)hdmap_limit, sdmap_boardsign_limit, 60});

    static uint8_t speedFlag = 0;
    if(speedFlag != fusion_speed_limit.speed){
        MFF_LOG_INFO("[SetSpeed] Get fusion_speed_limit speed: %d,sdmap speed(%d),hdmap(%d)", fusion_speed_limit.speed,sdmap_boardsign_limit,hdmap_limit);
    }
    speedFlag = fusion_speed_limit.speed;

    // PersonalizedRegulaSpeed(fusion_speed_limit.speed);

    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    // sanity check just in case
    if (fusion_speed_limit.speed < highway_config.min_cruise_speed_kph)
        fusion_speed_limit.speed = highway_config.min_cruise_speed_kph;
    if (fusion_speed_limit.speed > highway_config.max_cruise_speed_kph)
        fusion_speed_limit.speed = highway_config.max_cruise_speed_kph;

    PersonalizedRegulaSpeed(fusion_speed_limit.speed);
    
    return fusion_speed_limit;
}

// hdmap_limit: 高精地图限速，hdmap模式下通过mapkit接口从localmap获取
// sdmap_limit: 导航事件中的限速牌、电子眼和区间测速的限速信息
FusionSpeedLimit GetSpeedLimit(bool is_ddld,bool is_hnp, bool is_fake, bool is_preactive){
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.set_speed);
    FusionSpeedLimit speed_limit{};
    static auto last_map_speed = speed_limit.speed;
    // bool  is_in_ramp_speed = false;

    if (((MREG_VALMEM_GET(ddld_landmark_navi_report, is_in_ramp) && is_ddld) ||
        (MREG_VALMEM_GET(hdmap_landmark_navi_report, is_in_ramp) && !is_ddld)) && (CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)() || is_preactive) && CM(IsCurrentDrivingOnHighway)()) {
        speed_limit = GetRampSpeedLimit(is_ddld);
        // is_in_ramp_speed = true;
        MFF_LOG_DEBUG("%s, ramp speed effect!", __FUNCTION__);
    }
    else{
        if(is_hnp){
            speed_limit = GetHNPHighWaySpeedLimit(is_ddld, is_fake, is_preactive);
            MFF_LOG_DEBUG("%s, hnp speed effect!", __FUNCTION__);
        }else{
            if(CM(IsCurrentDrivingOnHighway)()){
                speed_limit = GetHNPHighWaySpeedLimit(is_ddld, is_fake, is_preactive);
                MFF_LOG_DEBUG("%s, sdnp highway speed effect!", __FUNCTION__);
            }else{
                speed_limit = GetUNPHighWaySpeedLimit(is_ddld, is_fake, is_preactive);
                MFF_LOG_DEBUG("%s, sdnp urban speed effect!", __FUNCTION__);
            }

        }
    }
   
    // if(!is_in_ramp_speed){
        // PersonalizedRegulaSpeed(last_map_speed);
        // PersonalizedRegulaSpeed(speed_limit.speed);
    // }
    // if(is_hnp){
    //     if(!MFF_MCORE::IsNewSpeedInHNPActiveValid(speed_limit.speed,speed_limit.start_position) && speed_limit.speed != last_map_speed){
    //         MFF_LOG_INFO("[SetSpeed] Get speed limit: %d,abandon speed limit: %d",last_map_speed,speed_limit.speed);
    //         speed_limit.speed = last_map_speed;
    //     }
    // }

    if(speed_limit.speed != last_map_speed){
        MFF_LOG_INFO("[SetSpeed] Get new speed limit: %d, start_position: %f", speed_limit.speed, speed_limit.start_position - cur_odo);
    }
    if(speed_limit.speed > last_map_speed &&
       MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(exit_unpactive_timestamp_ms) + 5 * SEC_TO_MS &&
       MFF_MCORE::IsStateHnpActive(MREG_VAL_GET(previous_state)) &&
       (MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state)) || MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(target_state)))){
        speed_limit.speed = last_map_speed;
        speed_limit.start_position = cur_odo;
        MFF_LOG_INFO("[hnp to unp]Current inhibit setspeed increse, use previous speed: %d, cur_odo: %f",last_map_speed, cur_odo);
    }
    //根据using_last_speedlimit标志位决定是否生效新的限速
    if(speed_limit.using_last_speedlimit) {
        speed_limit.speed = last_map_speed;
        MFF_LOG_INFO("[GetSpeedLimit]维持当前限速,不生效限速! use previous speed: %d.",last_map_speed);
    }

    last_map_speed = speed_limit.speed;
    // if(!is_in_ramp_speed){
        // PersonalizedRegulaSpeed(last_map_speed,true);
    // }
    return speed_limit;
}


uint32_t SetHdmapHNPCruiseSpeedAndTimeDistance(bool is_active, bool is_resume) {
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& last_map_speed = MREG_VAL_GET(last_hdmap_map_speed);
    const auto& map_speed = GetSpeedLimit(false,true, is_resume);
    uint8_t target_speed = map_speed.speed;
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    if (is_active && current_cruise_speed != -1) {
        target_speed = current_cruise_speed;
    } else if (is_resume && MREG_VAL_GET(target_speed_last) > 0) {
        target_speed = MREG_VAL_GET(target_speed_last);
    } else if (0 == target_speed) {
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
        MFF_LOG_WARN("No speed limit from HD map or SD map!");
    } else {
        last_map_speed = target_speed;
    }

    auto& highway_config = CFG_GET(pilot);
    // sanity check just in case
    if (target_speed < highway_config.min_cruise_speed_kph){
        target_speed = highway_config.min_cruise_speed_kph;
    }
    if (target_speed > highway_config.max_cruise_speed_kph){
        target_speed = highway_config.max_cruise_speed_kph;
    }


    // 当接近HNP UNP交界处时 400m内  控制巡航速度小于85
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    const auto distance_threshold = MREG_VAL_GET(mff_config).pilot.unp_hnp_switch.hnp_to_unp_speed_control_distance_m;
    MFF_FOR_START (const auto &odd : odd_info.odd_events) {
        if(odd.type.value == maf_hdmap::ODDType::URBAN && odd.distance <= distance_threshold && odd.distance >= 0){
            if (target_speed > highway_config.unp.unp_max_cruise_speed_kph){
                target_speed = highway_config.unp.unp_max_cruise_speed_kph;
            }
            break;
        }
        MFF_FOR_END
    }
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

}

uint32_t SetDdldHNPCruiseSpeedAndTimeDistance(bool is_active, bool is_resume) {
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& last_map_speed = MREG_VAL_GET(last_ddld_map_speed);
    const auto& map_speed = GetSpeedLimit(true,true, is_resume);
    uint8_t target_speed = map_speed.speed;
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    if (is_active && current_cruise_speed != -1) {
        target_speed = current_cruise_speed;
    } else if (is_resume && MREG_VAL_GET(target_speed_last) > 0) {
        target_speed = MREG_VAL_GET(target_speed_last);
    } else if (0 == target_speed) {
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
        MFF_LOG_WARN("No speed limit from HD map or SD map!");
    } else {
        last_map_speed = target_speed;
    }


    auto& highway_config = CFG_GET(pilot);
    // sanity check just in case
    if (target_speed < highway_config.min_cruise_speed_kph){
        target_speed = highway_config.min_cruise_speed_kph;
    }
    if (target_speed > highway_config.max_cruise_speed_kph){
        target_speed = highway_config.max_cruise_speed_kph;
    }


    // 当接近HNP UNP交界处时 400m内  控制巡航速度小于85
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    const auto distance_threshold = MREG_VAL_GET(mff_config).pilot.unp_hnp_switch.hnp_to_unp_speed_control_distance_m;
    MFF_FOR_START (const auto &odd : odd_info.odd_events) {
        if(odd.type.value == maf_hdmap::ODDType::URBAN && odd.distance <= distance_threshold && odd.distance >= 0){
            if (target_speed > highway_config.unp.unp_max_cruise_speed_kph){
                target_speed = highway_config.unp.unp_max_cruise_speed_kph;
            }
            break;
        }
        MFF_FOR_END
    }
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

}

uint32_t SetHdmapUNPCruiseSpeedAndTimeDistance(bool is_active, bool is_resume) {
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    const auto min_map_speed_limit = MREG_VALMEM_GET(mff_config, pilot.unp.unp_min_map_speed_limit);
    auto& last_map_speed = MREG_VAL_GET(last_hdmap_map_speed);

    // 设置目标速度
    const auto& map_speed = GetSpeedLimit(false,false, is_resume);
    uint8_t target_speed = map_speed.speed;
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    if (is_active && current_cruise_speed != -1) {
        target_speed = current_cruise_speed;
    } else if (is_resume && MREG_VAL_GET(target_speed_last) > 0) {
        target_speed = MREG_VAL_GET(target_speed_last);
    } else if (0 == target_speed) {
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
        MFF_LOG_WARN("No speed limit from HD map or SD map!");
    } else {
        last_map_speed = target_speed;
    }

    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    // sanity check just in case
    if(CM(IsCurrentDrivingOnHighway)()){
        target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }else{
        target_speed = clamp(target_speed, highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
    }

    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}



uint32_t SetDdldUNPCruiseSpeedAndTimeDistance(bool is_active, bool is_resume) {
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    const auto min_map_speed_limit_kph = MREG_VALMEM_GET(mff_config, pilot.unp.unp_min_map_speed_limit);
    auto& last_map_speed = MREG_VAL_GET(last_ddld_map_speed);

    // 设置目标速度
    const auto& map_speed = GetSpeedLimit(true,false, is_resume, true);
    uint8_t target_speed = map_speed.speed;
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    if (is_active && current_cruise_speed != -1) {
        target_speed = current_cruise_speed;
    } else if (is_resume && MREG_VAL_GET(target_speed_last) > 0) {
        target_speed = MREG_VAL_GET(target_speed_last);
    } else if (0 == target_speed) {
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
        MFF_LOG_WARN("No speed limit from HD map or SD map!");
    } else {
        last_map_speed = target_speed;
    }

    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    // sanity check just in case
    if(CM(IsCurrentDrivingOnHighway)()){
        target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }else{
        target_speed = clamp(target_speed, highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
    }
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}


uint32_t SetCPCruiseSpeedAndTimeDistance(bool is_cp_active, bool is_resume,
                                         bool is_up_or_down_grade) {
    // first check the value if it is reasonable
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);

    uint8_t target_speed = 0;
    do {
        // if not resuming from last setting, then we use current speed and default time distance
        if (is_resume) {
            MREG_VAL_GET(target_speed_last) > 0 ? target_speed = MREG_VAL_GET(target_speed_last)
                                                : target_speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
            break;
        }

        // upgrade from acc or downgrade from hnp
        if (is_up_or_down_grade) {
            if (current_cruise_speed == -1) {
                target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
                MFF_LOG_INFO("HNP downgrade to CP or ACC and reset cruise speed");
            } else {
                if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x2) {
                    target_speed = std::max(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd,
                                            (uint8_t)current_cruise_speed);
                } else {
                    target_speed = static_cast<uint8_t>(current_cruise_speed);
                    MFF_LOG_INFO("ACC automatically upgrade to CP!");
                }
            }
            break;
        }

        // in cp active
        if (is_cp_active && current_cruise_speed >= 0) {
            target_speed = current_cruise_speed;
            break;
        }

        // enter from stanby or reset
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
    } while (false);
    auto& highway_config = CFG_GET(pilot);
    // sanity check just in case
    target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    current_cruise_speed = target_speed;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}

uint32_t SetCPCruiseSpeedAndTimeDistancebyFollowcar() {
    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    // 默认can上为1档
    uint8_t current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    uint8_t target_speed = 0;
    // 速度设定为跟车目标车速
    double cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio;
    auto thisCar = MREG_VAL_GET(current_car_type);
    if(thisCar == static_cast<uint8_t>(CarType::S12L)){
        cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_c;
    }else if(thisCar == static_cast<uint8_t>(CarType::P12L)){
        cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_d;
    }
    if(MREG_VAL_GET(follow_object).RelativeVelocity.x_f >= 0){
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd + 5 +
        static_cast<uint8_t>(sqrt(MREG_VAL_GET(follow_object).RelativeVelocity.x_f * MREG_VAL_GET(follow_object).RelativeVelocity.x_f +
        MREG_VAL_GET(follow_object).RelativeVelocity.y_f * MREG_VAL_GET(follow_object).RelativeVelocity.y_f) * 3.6 * cruise_speed_send_ratio);
    } else{
        target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd + 5 -
        static_cast<uint8_t>(sqrt(MREG_VAL_GET(follow_object).RelativeVelocity.x_f * MREG_VAL_GET(follow_object).RelativeVelocity.x_f +
        MREG_VAL_GET(follow_object).RelativeVelocity.y_f * MREG_VAL_GET(follow_object).RelativeVelocity.y_f) * 3.6 * cruise_speed_send_ratio);
    }


    // 向上对5取整
    target_speed = static_cast<uint8_t>(std::ceil((float)target_speed / 5.0) * 5);
    MFF_LOG_INFO("%s, target_speed:%d.", __FUNCTION__, target_speed);
    // sanity check just in case
    target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    if(target_speed > current_cruise_speed){
        current_cruise_speed = target_speed;
    }
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(current_cruise_speed, current_cruise_time_distance);
}

uint32_t SetCPCruiseSpeedAndTimeDistancebyThrottle() {

    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);

    uint8_t target_speed = 0;

    if (current_cruise_speed == -1) {
        current_cruise_speed = MREG_VAL_GET(target_speed_last);
    }

    if(current_cruise_speed >= static_cast<uint8_t>(highway_config.throtle_override_min_speed_kph)){
        return 0;
    }else{
        target_speed = std::max(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd, (uint8_t)current_cruise_speed);
    }
    target_speed = static_cast<uint8_t>(std::ceil((float)target_speed / 5.0) * 5);
    MFF_LOG_INFO("%s, target_speed:%d.", __FUNCTION__, target_speed);

    // sanity check just in case
    if (target_speed < highway_config.min_cruise_speed_kph)
        target_speed = highway_config.min_cruise_speed_kph;
    if (target_speed > highway_config.throtle_override_min_speed_kph)
        target_speed = highway_config.throtle_override_min_speed_kph;
    current_cruise_speed = target_speed;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}

uint32_t SetCruiseSpeedAndTimeDistancefromHNPFake() {

    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);

    uint8_t target_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
    MFF_LOG_INFO("%s, target_speed:%d.", __FUNCTION__, target_speed);

    // sanity check just in case
    if (target_speed < highway_config.min_cruise_speed_kph)
        target_speed = highway_config.min_cruise_speed_kph;
    if (target_speed > highway_config.max_cruise_speed_kph)
        target_speed = highway_config.max_cruise_speed_kph;
    current_cruise_speed = target_speed;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}


uint32_t SetTargetSLIFSpeed(uint8_t target_speed) {
    // first check the value if it is reasonable
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    // sanity check just in case
    if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(target_state)) || CM(IsCurrentInUNPActiveState)()){
        if(CM(IsCurrentDrivingOnHighway)()){
            target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        }else{
            target_speed = clamp(target_speed, highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
        }
    }else{
        target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }

    current_cruise_speed = target_speed;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}

uint32_t SetTargetManualSLIFSpeed(){
    auto target_speed = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info.SpdAstSysTrgtSpd;
    // first check the value if it is reasonable
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& highway_config = CFG_GET(pilot);
    // sanity check just in case
    target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    current_cruise_speed = target_speed;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                    current_cruise_speed);
    return SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}


uint32_t SetTargetAutoSLIFSpeed(){
    return 0;
}

void SetCruiseSpeedByVoice(uint8_t voice_speed_value) {
    if (voice_speed_value == 255) {
        MFF_LOG_WARN("Invalid Cruise Speed From Voice : 255!!");
        return;
    }
    auto& highway_config = CFG_GET(pilot);
    auto& target_speed = MREG_VAL_GET(cruise_speed);
    if (target_speed == -1) {
        target_speed = MREG_VAL_GET(target_speed_last);
    }
    if (voice_speed_value < highway_config.min_cruise_speed_kph) {
        target_speed = highway_config.min_cruise_speed_kph;
        MFF_LOG_WARN("Cruise Speed From Voice : %d!! Used as %d.", (int)voice_speed_value,
                     (int)highway_config.min_cruise_speed_kph);
    } else if (voice_speed_value > highway_config.max_cruise_speed_kph) {
        target_speed = highway_config.max_cruise_speed_kph;
        MFF_LOG_WARN("Cruise Speed From Voice : %d!! Used as %d.", (int)voice_speed_value,
                     (int)highway_config.max_cruise_speed_kph)
    } else {
        target_speed = voice_speed_value;
        MFF_LOG_INFO("Set Cruise Speed From Voice : %d!!", (int)voice_speed_value);
    }
    // set the value that we will send back to CAN
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI, target_speed);
}

void SetCruiseDistanceByVoice(uint8_t voice_distance_level) {
    if (voice_distance_level == 0 || voice_distance_level > 7) {
        MFF_LOG_WARN("Invalid Cruise Distance From Voice : %d!!", (int)voice_distance_level);
        return;
    }
    // target_distance  发送给planning  0-4档
    // AIPilotDrvrSeldTrgtDistLvl_HMI 发送到can上 1-5档
    auto target_distance = MREG_VAL_GET(cruise_time_distance_widget)->GetCruiseTimeDistanceForPlanning();
    //这部分目前可以删除。但是还是修改一下。具体需求需要适配。10/18/2023
    if (voice_distance_level > 5) {
        target_distance = 4;
        MREG_VAL_GET(cruise_time_distance_widget)->SetCruiseTimeDistanceByPlanningLevel(target_distance);
        MFF_LOG_WARN("Cruise Distance From Voice : %d!! Set as 5", (int)voice_distance_level);
    } else {
        target_distance = voice_distance_level - 1;
        MREG_VAL_GET(cruise_time_distance_widget)->SetCruiseTimeDistanceByPlanningLevel(target_distance);
        MFF_LOG_INFO("Set Cruise Distance From Voice : %d!!", (int)voice_distance_level);
    }
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
                    MREG_VAL_GET(cruise_time_distance_widget)->GetCruiseTimeDistanceForHmi());
}

uint32_t SendCruiseSpeedAndTimeDistance(uint8_t target_speed,
                                        uint8_t current_cruise_time_distance) {

                                       
    auto& highway_config = CFG_GET(pilot);
    auto& vehicle_param_config = MREG_VAL_GET(vehicle_param);
    auto& wheel_param_config = MREG_VAL_GET(wheel_param);

    const auto min_cruise_speed_kph = CM(IsUNPDrivingOnUrban)() ? CFG_GET(pilot.unp.unp_min_cruise_speed_kph) : CFG_GET(pilot.min_cruise_speed_kph);
    const auto max_cruise_speed_kph = CM(IsUNPDrivingOnUrban)() ? CFG_GET(pilot.unp.unp_max_cruise_speed_kph) : CFG_GET(pilot.max_cruise_speed_kph);
    // sanity check just in case
    target_speed = clamp(target_speed, min_cruise_speed_kph, max_cruise_speed_kph);
    if (MREG_VAL_GET(target_speed_last) != target_speed) {
        MREG_VAL_SET(target_speed_last_change_time, MREG_VAL_GET(current_timestamp_s));
    }
    MREG_VAL_SET(target_speed_last, target_speed);
    auto& raw_limits = MREG_VAL_GET(raw_speed_last);
    raw_limits = target_speed;

    if (MREG_VAL_GET(cruise_speed) == -1)
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                        target_speed);
    //由于表显车速是实际车速的1.05倍，故需要除以1.05
    //又
    //由于算法使用的轮胎半径与表显车速显示时使用的轮胎半径有偏差，amce在1.05的基础上加上改偏差 1.05/(1+0.8798%)
    //= 1.041 又 由于实测仍偏低，故加上0.99

    double cruise_speed_ratio_multiply = 0;
    double cruise_speed_ratio_divide = 0;
    double curise_speed_offset = 0;
    double cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio;
    auto thisCar = MREG_VAL_GET(current_car_type);
    if(thisCar == static_cast<uint8_t>(CarType::P11L)){
        if(MREG_VAL_GET(current_ce_14) == 0x03 || MREG_VAL_GET(current_ce_14) ==0x09){
            cruise_speed_ratio_multiply = highway_config.cruise_speed_ratio_multiply;
            cruise_speed_ratio_divide = highway_config.cruise_speed_ratio_divide;
            curise_speed_offset = highway_config.cruise_speed_send_offset;
        }
        else{
            cruise_speed_ratio_multiply = 0.5 * (wheel_param_config.wheel_radius_rear_left + wheel_param_config.wheel_radius_rear_right);
            cruise_speed_ratio_divide = 0.5 * (vehicle_param_config.wheel_radius_rear_left + vehicle_param_config.wheel_radius_rear_right);
            curise_speed_offset = highway_config.cruise_speed_send_offset_am2;
        }
    }else if(thisCar == static_cast<uint8_t>(CarType::S11L)){
        if(MREG_VAL_GET(current_ce_14) == 0x13){
            cruise_speed_ratio_multiply = 0.5 * (wheel_param_config.wheel_radius_rear_left + wheel_param_config.wheel_radius_rear_right);
            cruise_speed_ratio_divide = 0.5 * (vehicle_param_config.wheel_radius_rear_left + vehicle_param_config.wheel_radius_rear_right);
            curise_speed_offset = highway_config.cruise_speed_send_offset_bm2;
            cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_b;
            // MFF_LOG_INFO("BM2 speed calibration !!");
        }else{
            cruise_speed_ratio_multiply = highway_config.cruise_speed_ratio_multiply_b;
            cruise_speed_ratio_divide = highway_config.cruise_speed_ratio_divide_b;
            curise_speed_offset = highway_config.cruise_speed_send_offset_b;
            // MFF_LOG_INFO("BM2 old speed calibration !!");
        }

    }else if(thisCar == static_cast<uint8_t>(CarType::S12L)){
        cruise_speed_ratio_multiply = 0.5 * (wheel_param_config.wheel_radius_rear_left + wheel_param_config.wheel_radius_rear_right);
        cruise_speed_ratio_divide = 0.5 * (vehicle_param_config.wheel_radius_rear_left + vehicle_param_config.wheel_radius_rear_right);
        curise_speed_offset = highway_config.cruise_speed_send_offset_c;
        if(MREG_VAL_GET(current_ce_14) == 0xC){
            curise_speed_offset = highway_config.cruise_speed_send_offset_cm1;
        }else if(MREG_VAL_GET(current_ce_14) == 0x15 || MREG_VAL_GET(current_ce_14) == 0x16){
            curise_speed_offset = highway_config.cruise_speed_send_offset_cm2_ct1;
            // MFF_LOG_INFO("CM2 or Ct1 speed calibration !!");
        }else {
            curise_speed_offset = highway_config.cruise_speed_send_offset_c;
        }
        cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_c;

    }else if(thisCar == static_cast<uint8_t>(CarType::P12L)){
        cruise_speed_ratio_multiply = 0.5 * (wheel_param_config.wheel_radius_rear_left + wheel_param_config.wheel_radius_rear_right);
        cruise_speed_ratio_divide = 0.5 * (vehicle_param_config.wheel_radius_rear_left + vehicle_param_config.wheel_radius_rear_right);
        if(MREG_VAL_GET(current_ce_14) == 0x14){
            curise_speed_offset = highway_config.cruise_speed_send_offset_dm1;
            cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_dm1;
            // MFF_LOG_INFO("DM1 speed calibration !!");
        }else{
            curise_speed_offset = highway_config.cruise_speed_send_offset_d;
            cruise_speed_send_ratio = highway_config.cruise_speed_send_ratio_d;
        }
                
    }else{
        cruise_speed_ratio_multiply = highway_config.cruise_speed_ratio_multiply_b;
        cruise_speed_ratio_divide = highway_config.cruise_speed_ratio_divide_b;
        curise_speed_offset = highway_config.cruise_speed_send_offset_b;
    }

    float cruise_speed_ppro =  (target_speed / cruise_speed_send_ratio) *
                                (cruise_speed_ratio_multiply /
                                 cruise_speed_ratio_divide) + curise_speed_offset;

    // send to planning to activate the new speed
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_system_manager::SysPlanningRequest cmd{};
    cmd.header.stamp = NOW_NS;
    cmd.header.seq = seq;
    cmd.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_HIGHWAY_NAVI_SETTINGS;
    cmd.highway_info.navi_settings.navi_max_speed = (float)cruise_speed_ppro;  // km/h
    cmd.highway_info.navi_settings.navi_time_distance.value = current_cruise_time_distance;
    MREG_PUBLISH(MAF_PlanningRequest, cmd);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MFF_LOG_INFO("\t %s executed, and cmd is (%d)(%f)(%d),raw_limit(%d),PersonalizedRegulaSpeed Mode:%d,Fixed:%d,Per:%d.", __FUNCTION__, seq,
                 cmd.highway_info.navi_settings.navi_max_speed,
                 cmd.highway_info.navi_settings.navi_time_distance.value,raw_limits,
                 MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode,
                 MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed,
                 MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per);
    return seq;
}

void ProcessHDMAPMapSpeed(bool is_hnp_state, bool is_fake) {
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.set_speed);
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& last_map_speed = MREG_VAL_GET(last_hdmap_map_speed);
    const auto min_map_speed_limit = MREG_VALMEM_GET(mff_config, pilot.unp.unp_min_map_speed_limit);
    const auto& map_speed = GetSpeedLimit(false,is_hnp_state,is_fake);
    uint8_t target_speed = map_speed.speed;

    // 当接近HNP UNP交界处时 400m内  控制巡航速度小于85
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    auto& highway_config = CFG_GET(pilot);
    const auto distance_threshold = highway_config.unp_hnp_switch.hnp_to_unp_speed_control_distance_m;
    const auto warning_level_1_distance_threshold = highway_config.odd.unp_odd_level_1_warning_distance_m +
                                                        highway_config.odd.unp_odd_quit_distance_m;
    const auto unp_max_cruise_speed_kph = highway_config.unp.unp_max_cruise_speed_kph;
    MFF_FOR_START (const auto &odd : odd_info.odd_events) {
        if(CM(IsCurrentInHNPActiveState)() && odd.type.value == maf_hdmap::ODDType::URBAN && odd.distance <= distance_threshold && odd.distance >= 0){
            target_speed = target_speed > unp_max_cruise_speed_kph ? unp_max_cruise_speed_kph : target_speed;
            break;
        }
        MFF_FOR_END
    }
    if (target_speed == last_map_speed || target_speed == 0) return;
    last_map_speed = target_speed;
    current_cruise_speed = -1;

    if(CM(IsCurrentInUNPActiveState)()){
        if (CM(IsCurrentDrivingOnHighway)())
        {
            target_speed = clamp(target_speed,highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        }else{
            target_speed = clamp(target_speed,highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
        }
    }else{
        target_speed = clamp(target_speed,highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }
    SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
}
void ProcessDDLDMapSpeed(bool is_hnp_state, bool is_fake) {
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.set_speed);
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& last_map_speed = MREG_VAL_GET(last_ddld_map_speed);

    const auto& map_speed = GetSpeedLimit(true,is_hnp_state, is_fake);
    uint8_t target_speed = map_speed.speed;


    if (target_speed == last_map_speed || target_speed == 0) return;
    last_map_speed = target_speed;
    current_cruise_speed = -1;
    MREG_VAL_GET(np_set_speed_flag) = false;
    MREG_VAL_GET(new_speed_limit_flag) = false;
    // 当接近HNP UNP交界处时 400m内  控制巡航速度小于85
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    auto& highway_config = CFG_GET(pilot);
    const auto distance_threshold = highway_config.unp_hnp_switch.hnp_to_unp_speed_control_distance_m;
    const auto warning_level_1_distance_threshold = highway_config.odd.unp_odd_level_1_warning_distance_m +
                                                        highway_config.odd.unp_odd_quit_distance_m;
    const auto unp_max_cruise_speed_kph = highway_config.unp.unp_max_cruise_speed_kph;
    MFF_FOR_START (const auto &odd : odd_info.odd_events) {
        if(CM(IsCurrentInHNPActiveState)() && odd.type.value == maf_hdmap::ODDType::URBAN && odd.distance <= distance_threshold && odd.distance >= 0){
            target_speed = target_speed > unp_max_cruise_speed_kph ? unp_max_cruise_speed_kph : target_speed;
            break;
        }
        MFF_FOR_END
    }

    if(CM(IsCurrentInUNPActiveState)()){
        if (CM(IsCurrentDrivingOnHighway)())
        {
            target_speed = clamp(target_speed,highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        }else{
            target_speed = clamp(target_speed,highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
        }
    }else{
        target_speed = clamp(target_speed,highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    }
    SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

}

// uint32_t SendRBData(std::map<uint32_t, std::vector<std::tuple<float, float, float>>> data){
//     uint32_t seq = MFF_MCORE::GenSequenceId();
//     maf_std::Header info{};
//     info.stamp = NOW_NS;
//     info.seq = seq;
//     mjson::Json::object root{};
//     mjson::Json::array rb_arry{};
//     MFF_FOR_START (auto item : data){
//         mjson::Json::object rb_info{};
//         mjson::Json::array point3d_info{};
//         rb_info["tarck_id"] = item.first;

//         for(auto iter : item.second){
//             point3d_info.push_back((mjson::Json)std::get<0>(iter));
//             point3d_info.push_back((mjson::Json)std::get<1>(iter));
//             point3d_info.push_back((mjson::Json)std::get<2>(iter));
//         }
//         rb_info["point3d"] = point3d_info;
//         rb_arry.push_back((mjson::Json)rb_info);

//     }
//     root["power_on"]=rb_arry;
//     info.frame_id = ((mjson::Json)root).dump();
//     MFF_LOG_INFO("RoadEdge Json:%s",info.frame_id.c_str());
//     MREG_PUBLISH(MAF_ParkingSystemManagerInfo, info);
//     return seq;
// }

uint32_t SetStandstillCmd(StartStop flag) {
    return MFF_MCORE::SetStandstillCmd(flag);
}

uint32_t SetLaneChangeCmd(LaneChangeDirection direction, LaneChangeType type) {
    return MFF_MCORE::SetLaneChangeCmd(type,direction);
}
uint32_t SetDrivingStyle(DrivingStyle type) {
    return MFF_MCORE::SetDrivingStyle(type);
}

void SetNaviModeCmd(uint8_t navimodevalue) {
    maf_system_manager::SysPlanningRequest planning_request{};
    planning_request.header.stamp = NOW_NS;
    planning_request.cmd.value =
        maf_system_manager::SystemCmdTypeEnum::PLANNING_SWITCH_SETTING;
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    root.Set("navi_mode",navimodevalue);
    planning_request.switch_info = root.Dump();
    MREG_PUBLISH(MAF_PlanningRequest, planning_request);
    MFF_LOG_INFO("SetNaviModeCmd ");
}

uint32_t SendMRCCmd(MRCType type) {
    return MFF_MCORE::SendMRCCmd(type);
}

uint32_t SendSystemManagerInfoParking(const std::string& status, uint32_t parking_slot_id) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_std::Header info{};
    info.stamp = NOW_NS;
    info.seq = seq;
    mjson::Json::object root{};
    mjson::Json::object parking_info{};
    mjson::Json::object vehicle_info{};
    parking_info["status"] = status;
    MFF_LOG_DEBUG("%s start",__FUNCTION__);

    if(((int)parking_slot_id) < 0){
        parking_slot_id = 0;
    }

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj highway_info{doc};
    ignore_unused(
        highway_info
            .Set("PilotFucStsRpt", MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt))
            .Set("PilotFucReq", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq)
            .Set("PilotFucChoose", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucChoose)
            .Set("current_function_level", MREG_VAL_GET(current_func_level))
            .Set("highest_function_level", MREG_VAL_GET(l2_highest_func_level))
            .Set("LCA_left_warning", 2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LBSDAndLCAWrnng)
            .Set("LCA_right_warning", 2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RBSDAndLCAWrnng));

    if(MREG_VAL_GET(enter_apa_preactive_flag) == true){
        parking_info["park_select_id"] = MREG_VAL_GET(send_to_planning_slot_id);
    }else{
        parking_info["park_select_id"] = (int)parking_slot_id;
    }

    parking_info["PrkingFucStsRpt"] =
        (int)MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PrkingFucStsRpt);
    parking_info["AIParkngWarningMsg"] =
        (int)MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, parking_info.AIParkngDsp);
    parking_info["PrkingFucReq"] = (int)MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq;
    parking_info["APKCtlMode"] = (int)MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode;
    parking_info["PrkingFucChoose"] = (int)MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose;
    parking_info["airbag_deployed"] =
        (int)(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDpl &&
              (!MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDplInvsn));
    parking_info["epa_state"] = MREG_VALMEM_GET(epa_info, park_phase);
    parking_info["machanica_slot_enable"] = MREG_VAL_GET(mechanica_slot);
    root["parking_info"] = parking_info;

    mjson::Json::object highway_info2{};
    highway_info2["PilotFucStsRpt"] =
        (int)MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt);
    highway_info2["PilotFucReq"] = (int)MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq;
    highway_info2["PilotFucChoose"] = (int)MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucChoose;
    highway_info2["current_function_level"] = (int)MREG_VAL_GET(current_func_level);
    highway_info2["highest_function_level"] = (int)MREG_VAL_GET(l2_highest_func_level);
    highway_info2["LCA_left_warning"] =
        (bool)(2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LBSDAndLCAWrnng);
    highway_info2["LCA_right_warning"] =
        (bool)(2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RBSDAndLCAWrnng);
    root["highway_info"] = highway_info2;

    if (MREG_VAL_GET(vin).empty()) {
        vehicle_info["vin"] = "UNKNOWN";
    } else {
        vehicle_info["vin"] = MREG_VAL_GET(vin).c_str();
    }
    root["vehicle_info"] = vehicle_info;

    root["error_id"] = (int)MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[7];

    root["mff_state"] = MREG_VAL_GET(current_state)->name_get();

    mjson::Json::array camera_status_array{};
    camera_status_array.resize(11);
    const auto& all_status = MREG_VAL_GET(camera_status);
    MFF_FOR_START (const auto& camera : all_status) {
        if (kCameraIndexMap.find(camera.first) != kCameraIndexMap.end()) {
            camera_status_array[kCameraIndexMap.at(camera.first)] = camera.second.ToInt();
        }
        MFF_FOR_END
    }
    root["camera_status"] = camera_status_array;
    //drive style status 0:No request, 1:SafeDrivingModel, 2:SteadyDrivingModel, 3:RadicalDrivingModel,4:SelfLearningModel
    root["drive_style"] = MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[3] & 0x07;
    auto &drive_style = MREG_VAL_GET(drive_style_val);
    drive_style= MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[3] & 0x07;
    // new for dmz
    mjson::Json::object debug_info{};
    mjson::Json::object veh_info{};

    mjson::Json::array dm_debug_array{};
    mjson::Json::array aeb_debug_array{};
    mjson::Json::array ca_debug_array{};
    mjson::Json::array sysm_debug_array{};
    mjson::Json::array vms_debug_array{};
    mjson::Json::array vmssafe_debug_array{};
    mjson::Json::array reserve_debug_array{};
    mjson::Json::array ldw_array{};
    auto debuginfo_to_mff = MREG_VAL_GET(MFF_RTE_DebugInfo_Internal);
    MFF_FOR_START (auto& item : debuginfo_to_mff->DiagManager) {
        dm_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }
    MFF_FOR_START (auto& item : debuginfo_to_mff->AEBControl) {
        aeb_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->CanAdapter) {
        ca_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->reserved) {
        reserve_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->SysManager) {
        sysm_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->VMS) {
        vms_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->VMSSafe) {
        vmssafe_debug_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : debuginfo_to_mff->LDP) {
        ldw_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    debug_info["dm_debug_info"] = dm_debug_array;
    debug_info["ca_debug_info"] = ca_debug_array;
    debug_info["sysm_debug_info"] = sysm_debug_array;
    debug_info["vms_debug_info"] = vms_debug_array;
    debug_info["vmssafe_debug_info"] = vmssafe_debug_array;
    debug_info["reserve_debug_info"] = reserve_debug_array;
    debug_info["ldp_debug_info"] = ldw_array;

    mjson::Json::array mcu_version_array{};
    mjson::Json::array switch_version_array{};
    mjson::Json::array vin_info_array{};
    mjson::Json::array config_info_array{};
    mjson::Json::array reserve_veh_array{};

    auto vehinfo_to_mff = MREG_VAL_GET(MFF_RTE_VehInfo_Internal);
    MFF_FOR_START (auto& item : vehinfo_to_mff->MCUVersion) {
        mcu_version_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : vehinfo_to_mff->SwitchVersion) {
        switch_version_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : vehinfo_to_mff->VINInfo) {
        vin_info_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : vehinfo_to_mff->ConfigInfo) {
        config_info_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    MFF_FOR_START (auto& item : vehinfo_to_mff->Reserved) {
        reserve_veh_array.push_back(mjson::Json(item));
        MFF_FOR_END
    }

    veh_info["mcu_version_array"] = mcu_version_array;
    veh_info["switch_version_array"] = switch_version_array;
    veh_info["vin_info_array"] = vin_info_array;
    veh_info["config_info_array"] = config_info_array;
    veh_info["reserved_array"] = reserve_veh_array;

    root["debug_info"] = debug_info;
    root["veh_info"] = veh_info;

    mjson::Json::object wiper_info{};
    wiper_info["FrtWiperMdSts"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts;
    wiper_info["FrtWiperParkPosA"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperParkPosA;
    wiper_info["FrtWiperSwSts"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperSwSts;
    wiper_info["FrtWshrPumpA"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWshrPumpA;
    root["wiper_info"] = wiper_info;

    mjson::Json::object light_info{};
    light_info["LghtSwPosSts"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LghtSwPosSts;
    light_info["DipdBeamLghtOn"] = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn;
    root["light_info"] = light_info;

    if(MREG_VALMEM_GET(vehvarconfig,CE_14) == 4 ){
        mjson::Json::object accleration_cfdi{};
        accleration_cfdi["CrashInfo_reserved5_0"] = MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved5[0];
        accleration_cfdi["ACCAccReqSts_CH"] = MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.ACCAccReqSts_CH;
        accleration_cfdi["ACCAccReqVal"] = MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.ACCAccReqVal;
        accleration_cfdi["AEBSysSts"] = MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved1[9];
        accleration_cfdi["AEBDclReqVal"] = MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved1[5];
        accleration_cfdi["AEBDclReqResp"] = MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved1[15];
        accleration_cfdi["AIPilotSysSts"] = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts);
        root["accleration_cfdi"] = accleration_cfdi;
    }
    mjson::Json::object epa_info{};
    epa_info["front_wheel_horizontally_dis"] = MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis);
    epa_info["rear_wheel_horizontally_dis"] = MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis);
    epa_info["center_distance"] = MREG_VALMEM_GET(epa_info,center_distance);
    bool obstacle_need_timecount = false;
    if(MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)){
        obstacle_need_timecount = true;
    }
    epa_info["obstacle_need_timecount"] = obstacle_need_timecount;
    epa_info["left_edge_type"] = MREG_VALMEM_GET(epa_info,left_edge_type);
    epa_info["right_edge_type"] = MREG_VALMEM_GET(epa_info,right_edge_type);
    int rws_config = 0;
    if(MREG_VAL_GET(current_car_type) == static_cast<uint8_t>(CarType::P12L) &&
       MREG_VAL_GET(vehvarconfig).CE_17 == 0x1){
        rws_config = 1;
    }else if(MREG_VAL_GET(vehvarconfig).CE_17 == 0x2){
        rws_config = 2;
    }
    epa_info["rear_wheel_steering"] = rws_config;
    root["epa_info"] = epa_info;
    if(MREG_VAL_GET(mff_config).hmo_switch_turn_on){
        mjson::Json::object hmo_info{};
        hmo_info["EPS_010ms_Group00_Reserve03"] = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPS_010ms_Group00_Reserve03;
        root["hmo"] = hmo_info;
    }

    if (MREG_VAL_GET(im_filter).empty()) {
        root["im_filter"] = "NONE";
    } else {
        root["im_filter"] = MREG_VAL_GET(im_filter).c_str();
        MREG_VAL_GET(im_filter).clear();
    }


    // landmarks_info
    if(MREG_VALMEM_GET(mff_config, lpnp_hmi_debug)){
        const mjson::Json::object &landmarks_info = MREG_VAL_GET(landmarks_info_object);
        root["landmarks_info"] = landmarks_info;
        MREG_VAL_GET(landmarks_info_object).clear();
    }

    {
        mjson::Json::object pilot_hmi_info{};
        pilot_hmi_info["AIPilotMsgIndcr"] = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr);
        pilot_hmi_info["CAMsgIndcr"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr);
        pilot_hmi_info["AIPilotWrnng"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI);
        pilot_hmi_info["AIPiloTIntervQuit"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI);
        pilot_hmi_info["AIPilotDrvrSeldTrgtDistLvl"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI);
        pilot_hmi_info["AIPilotDrvrSelTrgtSpd"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI);
        pilot_hmi_info["CCSwStsSpdIncSwA"] =  MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsSpdIncSwA;
        pilot_hmi_info["CCSwStsSpdDecSwA"] =  MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsSpdDecSwA;
        pilot_hmi_info["AIPilotSysSts"] =  MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts);
        pilot_hmi_info["HODDetnSts"] =  MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->HODDetnSts;
        pilot_hmi_info["HODSysSts"] =  MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->HODSysSts;
        pilot_hmi_info["EPTAccelActuPos"] =  MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPTAccelActuPos;
        

        root["lumen_value"] =  MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl;
        root["pilot_hmi_info"] = pilot_hmi_info;
    }

    info.frame_id = ((mjson::Json)root).dump();
    // auto& instance = StateRoot::instance();
    MREG_PUBLISH(MAF_ParkingSystemManagerInfo, info);
    MFF_LOG_DEBUG("SendSystemManagerInfoParking:%s.",info.frame_id.data());
    return seq;
}

// PLAC dosen't need this process for now, so do this only for ACE
uint32_t EnableCalibrationModule(RunningMode mode, ControlCmd command) {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_system_manager::ModuleControlCmdRequest control_command{};
    control_command.header.stamp = NOW_NS;
    control_command.header.seq = seq;
    control_command.running_mode.value = maf_system_manager::RunningModeEnum::MANUAL_DRIVING;
    control_command.module_control_cmd.value =
        (command == ControlCmd::START) ? maf_system_manager::ModuleControlCmdEnum::RESUME
                                       : maf_system_manager::ModuleControlCmdEnum::PAUSE;
    if (mode == RunningMode::ACE) {
        MREG_PUBLISH(MAF_ACEControlRequest, control_command);
        MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
        MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::ACE] = false;

        if(command == ControlCmd::STOP){
            RequestCameraService(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_ONLINE_CALIBRATION_STOP);
        }
    }
    
    MFF_LOG_INFO("%s triggered(cmd = %d),ControlCmd(%d) ..", __FUNCTION__, seq,
                 static_cast<int>(command));
    return seq;
}

uint32_t RequestACE(uint32_t cmd, uint32_t camera_id) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysAceRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;
    request.cmd_type.value = cmd;
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    auto vehicle_type = vehicle_variant_config.CE_14;
    bool is_stream = (0x2 == (vehicle_variant_config.CE_12 & 0x3));
    bool is_tg2 = (0 == (vehicle_variant_config.CE_12 & 0xC));
    bool is_orin_N = (0x40 == (vehicle_variant_config.CE_12 & 0x40));
    std::string vehicle_type_str = (vehicle_type == 0x1 ? "Lacar" :
                                    vehicle_type == 0x2 ? "Lbcar-M0":
                                    vehicle_type == 0x3 ? "Lamce-M1":
                                    vehicle_type == 0x4 ? (is_tg2 ? "Lccar-M0_tg2" : is_orin_N ? "Lccar-M0_9v" : "Lccar-M0"):
                                    vehicle_type == 0x5 ? (is_orin_N ? "Ldcar-M0_9v" : "Ldcar-M0"):
                                    vehicle_type == 0x6 ? "Lbcar-X1":
                                    vehicle_type == 0x7 ? "Lbcar-M1":
                                    vehicle_type == 0x13 ? "Lbcar-M2":
                                    vehicle_type == 0x14 ? "Ldcar-M1":
                                    vehicle_type == 0x15 ? "Lccar-M2":
                                    vehicle_type == 0x16 ? "Lccar-T1":
                                    vehicle_type == 0x17 ? "LBfcar-M0":
                                    vehicle_type == 0x8 ? "Lamce-M2":
                                    vehicle_type == 0xb ? "Lamce-M3":
                                    vehicle_type == 0xc ? (is_orin_N ? "Lccar-M1_9v" : "Lccar-M1"):
                                    vehicle_type == 0x40 ? "BNB":
                                    vehicle_type == 0x41 ? "CSUV-L2":
                                    vehicle_type == 0x42 ? "CNB-L2":
                                    "Lbcar-M0");
    bool is_rws = (vehicle_variant_config.CE_17 == 0x1);
    bool is_suspension = (vehicle_variant_config.CE_11 == 0x1);


    mjson::Json::object root{};
    root["project"] = "tianmashan";
    root["vehicle_type"] = vehicle_type_str;
    root["is_stream"] = is_stream;
    root["is_left_hand_drive"] = true;
    root["is_rws"] = is_rws;
    root["is_suspension"] = is_suspension;
    request.header.frame_id = ((mjson::Json)root).dump();

    if(cmd == maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_CALIBRATION_START){
        request.info.id = camera_id;
    }

    MREG_PUBLISH(MAF_ACERequest, request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::ACE] = false;
    MFF_LOG_INFO("%s triggered(cmd = %d), AceRequest(%d),and camera id is (%d) ..", __FUNCTION__,
                 seq, request.cmd_type.value, camera_id);
    return seq;
}

uint32_t RequestPLAC(bool start) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlacRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    auto vehicle_type = vehicle_variant_config.CE_14;
    bool is_stream = (0x2 == (vehicle_variant_config.CE_12 & 0x3));
    bool is_tg2 = (0 == (vehicle_variant_config.CE_12 & 0xC));
    bool is_orin_N = (0x40 == (vehicle_variant_config.CE_12 & 0x40));
    std::string vehicle_type_str = (vehicle_type == 0x1 ? "Lacar" :
                                    vehicle_type == 0x2 ? "Lbcar-M0":
                                    vehicle_type == 0x3 ? "Lamce-M1":
                                    vehicle_type == 0x4 ? (is_tg2 ? "Lccar-M0_tg2" : is_orin_N ? "Lccar-M0_9v" : "Lccar-M0"):
                                    vehicle_type == 0x5 ? (is_orin_N ? "Ldcar-M0_9v" : "Ldcar-M0"):
                                    vehicle_type == 0x6 ? "Lbcar-X1":
                                    vehicle_type == 0x7 ? "Lbcar-M1":
                                    vehicle_type == 0x13 ? "Lbcar-M2":
                                    vehicle_type == 0x14 ? "Ldcar-M1":
                                    vehicle_type == 0x15 ? "Lccar-M2":
                                    vehicle_type == 0x16 ? "Lccar-T1":
                                    vehicle_type == 0x17 ? "LBfcar-M0":
                                    vehicle_type == 0x8 ? "Lamce-M2":
                                    vehicle_type == 0xb ? "Lamce-M3":
                                    vehicle_type == 0xc ? (is_orin_N ? "Lccar-M1_9v" : "Lccar-M1"): 
                                    vehicle_type == 0x40 ? "BNB":
                                    vehicle_type == 0x41 ? "CSUV-L2":
                                    vehicle_type == 0x42 ? "CNB-L2":
                                    "Lbcr-M0");

    mjson::Json::object root{};
    root["project"] = "tianmashan";

    if(MREG_VAL_GET(camera_plac_site) == 0x1){
        root["site"] = "anchiroad";
    }else if(MREG_VAL_GET(camera_plac_site) == 0x2){
        root["site"] = "changjiroad";
        root["project"] = "dajinshan";    
    }else{
        root["site"] = "lingang";
    }
   // root["site"] = (MREG_VAL_GET(camera_plac_site) == 0x1) ? "anchiroad" : "lingang";

    root["vehicle_type"] = vehicle_type_str;
    root["is_stream"] = is_stream;
    root["is_left_hand_drive"] = true;
    request.header.frame_id = ((mjson::Json)root).dump();

    request.cmd_type.value = start ? maf_system_manager::SystemCmdTypeEnum::PLAC_CAMERA_START
                                   : maf_system_manager::SystemCmdTypeEnum::PLAC_CAMERA_STOP;
    request.info.path = CFG_GET(calib.plac_image_path);

    MREG_PUBLISH(MAF_PLACRequest, request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLAC] = false;
    MFF_LOG_INFO("%s triggered(cmd = %d) ..", __FUNCTION__, seq);
    return seq;
}

void SetDMLidarStatus() {
    // left
    auto& dm_msg = MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal);
    std::fill(std::begin(dm_msg.lidar_status), std::end(dm_msg.lidar_status), 0);
    static uint64_t left_lidar_result = 0;
    static uint64_t right_lidar_result = 0;

    MFF_FOR_START (int i = 0; i < 2; i++) {

        // shiq: TBD

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].calib_mode & 0x3) << 28);
        // 检查雷达点云是否输出
        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarSomeipSub_Err & 0x3) << 30);

        if((MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarSomeipSub_Err & 0x2) == 0x2){
            continue;
        }

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.MemsIntialization_Err &
                      0x3));

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.MemsOperating_Err & 0x3)
             << 2);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarTransmitting_Err &
                      0x3)
             << 4);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarReceiving_Err & 0x3)
             << 6);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Fusa_Err & 0x3)
             << 8);

        dm_msg.lidar_status[i] |= ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)
                                                        ->status[i]
                                                        .error.WindowContamination_Err == 0
                                                ? 0x0
                                                : 0x1)
                                   << 10);  // WindowContamination_Err:five bit for five windows

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.SunBlind_Err & 0x3)
             << 12);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.WindowHeating_Err & 0x3)
             << 14);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarInternal_Err & 0x3)
             << 16);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarExternal_Err & 0x3)
             << 18);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarInternal_Volt_Err &
                      0x3)
             << 20);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Temp_Err & 0x3)
             << 22);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Clock_Err & 0x3) << 24);

        dm_msg.lidar_status[i] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Sync_Err & 0x3) << 26);

        // FL2 FL3 ERROR
        dm_msg.lidar_status[i+2] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.FL1_Warn & 0x3F) << 8);

        dm_msg.lidar_status[i+2] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Fusa_Fl2_Err & 0x7) << 16);

        dm_msg.lidar_status[i+2] |=
            ((uint32_t)(MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Fusa_Fl3_Err & 0x1F) << 24);
        MFF_FOR_END
    }

    if(CM(IsUnpRestrainLeftLidarErrorFromMD)()){
        MFF_LOG_INFO("DTC IsUnpRestrainLeftLidarErrorFromMD");
        dm_msg.lidar_status[0] |= (1ULL<< 28);
    }
    if(CM(IsUnpRestrainRightLidarErrorFromMD)()){
        MFF_LOG_INFO("DTC IsUnpRestrainRightLidarErrorFromMD");
        dm_msg.lidar_status[1] |= (1ULL<< 28);
    }

    dm_msg.lidar_status[2] |= (MREG_VAL_GET(MSF_LidarStatusReport)->lidar_service_mode.value & 0xFF);
    uint64_t left_lidar_check = ((uint64_t)dm_msg.lidar_status[0] << 32 | dm_msg.lidar_status[2]);
    uint64_t right_lidar_check = ((uint64_t)dm_msg.lidar_status[1] << 32 | dm_msg.lidar_status[3]);
    if(left_lidar_check != left_lidar_result || right_lidar_check != right_lidar_result){
        left_lidar_result = left_lidar_check;
        right_lidar_result = right_lidar_check;

        MFF_LOG_ERROR("MFF recieve left lidar status0 = %u, right lidar status1 =%u, left lidar status2 = %u, right lidar status3 =%u",
                dm_msg.lidar_status[0], dm_msg.lidar_status[1], dm_msg.lidar_status[2], dm_msg.lidar_status[3]);
        MFF_FOR_START (int i = 0; i < 2; ++i){
            RECORD_LIDAR_ERROR(i, LidarSomeipSub_Err);
            if((MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.LidarSomeipSub_Err & 0x2) == 0x2){
                continue;
            }
            RECORD_LIDAR_ERROR(i, MemsIntialization_Err);
            RECORD_LIDAR_ERROR(i, MemsOperating_Err);
            RECORD_LIDAR_ERROR(i, LidarTransmitting_Err);
            RECORD_LIDAR_ERROR(i, LidarReceiving_Err);
            RECORD_LIDAR_ERROR(i, Lidar_Fusa_Err);
            RECORD_LIDAR_ERROR(i, WindowContamination_Err);
            RECORD_LIDAR_ERROR(i, SunBlind_Err);
            RECORD_LIDAR_ERROR(i, WindowHeating_Err);
            RECORD_LIDAR_ERROR(i, LidarInternal_Err);
            RECORD_LIDAR_ERROR(i, LidarExternal_Err);
            RECORD_LIDAR_ERROR(i, LidarInternal_Volt_Err);
            RECORD_LIDAR_ERROR(i, Lidar_Temp_Err);
            RECORD_LIDAR_ERROR(i, Clock_Err);
            RECORD_LIDAR_ERROR(i, Sync_Err);
            RECORD_LIDAR_ERROR(i, FL1_Warn);
            RECORD_LIDAR_ERROR(i, Lidar_Fusa_Fl2_Err);
            RECORD_LIDAR_ERROR(i, Lidar_Fusa_Fl3_Err);

            MFF_LOG_DEBUG("ID %d, FL1_Warn %d  Lidar_Fusa_Fl2_Err %d  Lidar_Fusa_Fl3_Err %d",
                    i, MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.FL1_Warn, MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Fusa_Fl2_Err,
                    MREG_VAL_GET(MSF_LidarStatusReport)->status[i].error.Lidar_Fusa_Fl3_Err);
            MFF_FOR_END
        }


    }

}

void SendLidarErrorCFDI() {
    // 上电5分钟内不报激光雷达故障
    if(MREG_VAL_GET(current_timestamp_s) < MREG_VAL_GET(timestamp_mffstart) + 5 * 60) return;

    const auto& lidarErrorStatus = MREG_VAL_GET(MSF_LidarStatusReport)->status;
    bool sendFlag = false;
    uint8_t lidarSize = lidarErrorStatus.size();
    // 0-15 left lidar ; 16-21 right lidar: every bit indicate one error
    static uint32_t lidar_error_result = 0;
    uint32_t lidar_error_check = lidar_error_result;
    MFF_FOR_START (auto i = 0; i < lidarSize; ++i) {
        const auto& error = lidarErrorStatus[i].error;
        // if(((error.LidarSomeipSub_Err & 0x2) != 0x2 &&
        //     (error.MemsIntialization_Err || error.MemsOperating_Err || error.LidarTransmitting_Err || error.LidarReceiving_Err ||
        //     error.Lidar_Fusa_Err || error.WindowContamination_Err ||
        //     error.LidarInternal_Err || error.LidarExternal_Err || error.LidarInternal_Volt_Err ||
        //     error.Lidar_Temp_Err || error.Clock_Err || error.Lidar_Fusa_Fl2_Err ||error.Lidar_Fusa_Fl3_Err)) || (error.LidarSomeipSub_Err)){
        //     sendFlag = true;
        // }

        SEND_LIDAR_ERROR_CFDI(i, MemsIntialization_Err, 0)
        SEND_LIDAR_ERROR_CFDI(i, MemsOperating_Err, 1)
        SEND_LIDAR_ERROR_CFDI(i, LidarTransmitting_Err, 2)
        SEND_LIDAR_ERROR_CFDI(i, LidarReceiving_Err, 3)
        SEND_LIDAR_ERROR_CFDI(i, Lidar_Fusa_Err, 4)
        SEND_LIDAR_ERROR_CFDI(i, WindowContamination_Err, 5)
        SEND_LIDAR_ERROR_CFDI(i, LidarInternal_Err, 6)
        SEND_LIDAR_ERROR_CFDI(i, LidarExternal_Err, 7)
        SEND_LIDAR_ERROR_CFDI(i, LidarInternal_Volt_Err, 8)
        SEND_LIDAR_ERROR_CFDI(i, Lidar_Temp_Err, 9)
        SEND_LIDAR_ERROR_CFDI(i, Clock_Err, 10)
        SEND_LIDAR_ERROR_CFDI(i, Lidar_Fusa_Fl2_Err, 11)
        SEND_LIDAR_ERROR_CFDI(i, Lidar_Fusa_Fl3_Err, 12)
        {
            const int bitIndex = 13 + 16 * i;
            if(error.LidarSomeipSub_Err){
                setBitToOne<uint32_t>(lidar_error_check, bitIndex);
            }
        }
        MFF_FOR_END
    }
    if(lidar_error_result != lidar_error_check){
        lidar_error_result = lidar_error_check;
        if(lidar_error_check != 0){
            SetInfoForCFDI("LidarError", 1);
        }

        MFF_LOG_INFO("%s, current lidar error is %d", __FUNCTION__, lidar_error_result);
    }


}

bool RewriteLidarCalibrationResult(CalibrationStatus mode) {
    auto calib_file_path = MREG_VALMEM_GET(mff_config, calib.calib_file);
    std::ofstream calib_file(calib_file_path);
    // MFF_LOG_INFO("Received request to rewrite calib file.");
    if (calib_file.good()) {
        if (mode == CalibrationStatus::PLAC) {
            calib_file << "0";
        } else if (mode == CalibrationStatus::AFTERSALES_AC) {
            calib_file << "2";
        } else {
            calib_file << "1";
        }
    }
    if (!calib_file) {
        MFF_LOG_ERROR("failed to write result to %s, needs to recalibrate.", calib_file_path.c_str());
        return false;
    }
    return true;
}

void SetLDWPStatus(uint8_t status, uint8_t sensitivity_level, bool ldw_only) {
    return MFF_MCORE::SetLDWPStatus(status,sensitivity_level,ldw_only);
}

void SendSuspensionReport() {
    maf_std::Header SuspensionReport{};
    SuspensionReport.stamp = NOW_NS;
    SuspensionReport.seq = 0;
    mjson::Json::object root{};
    mjson::Json::object suspension_report_data{};
    mjson::Json::array suspension_height_list{};
    mjson::Json::array suspension_hight_valid_list{};
    suspension_report_data["calibration_completed"] =
        static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlHghtSnsrCalCmpd);
    suspension_report_data["requested_target_level"] =
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlReqdTrgtLvl;
    suspension_report_data["cur_height_status"] =
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlHghtSts;
    {
        suspension_height_list.push_back(
            mjson::Json(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFL));
        suspension_height_list.push_back(
            mjson::Json(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFR));
        suspension_height_list.push_back(
            mjson::Json(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRL));
        suspension_height_list.push_back(
            mjson::Json(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRR));
    }
    suspension_report_data["suspension_height"] = suspension_height_list;
    MFF_LOG_DEBUG("suspension_height_list is FL %d FR %d RL %d RR %d", MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFL,
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFR, MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRL, MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRR);

    {
        suspension_hight_valid_list.push_back(
            mjson::Json(static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFLV)));
        suspension_hight_valid_list.push_back(
            mjson::Json(static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFRV)));
        suspension_hight_valid_list.push_back(
            mjson::Json(static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRLV)));
        suspension_hight_valid_list.push_back(
            mjson::Json(static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtRRV)));
    }
    suspension_report_data["suspension_hight_valid"] = suspension_hight_valid_list;
    suspension_report_data["failure_status"] =
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts;
    root["suspension_report_data"] = suspension_report_data;
    SuspensionReport.frame_id = ((mjson::Json)root).dump();
    // auto& instance = StateRoot::instance();
    MREG_PUBLISH(MAF_SUSPENSION_REPORT, SuspensionReport);
    MFF_LOG_DEBUG(
        "%s triggered. calibration_completed is %d, requested_target_level is %d, "
        "cur_height_status is %d, SusHghtFL is %d",
        __FUNCTION__, static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlHghtSnsrCalCmpd),
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlReqdTrgtLvl,
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlHghtSts,
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SusHghtFL);
}

void SendControllerRequest() {
    maf_std::Header request{};
    request.stamp = NOW_NS;
    request.seq = MFF_MCORE::GenSequenceId();

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj vibration_info{doc};
    vibration_info.Set("vibration_on", MREG_VAL_GET(vibration_level_request));
    JsonObj beam_light{doc};
    beam_light.Set("AutoMainBeamLghtReq", MREG_VAL_GET(AutoMainBeamLghtReq));

    JsonObj root{doc};
    root.Set("vibration_info", vibration_info);
    root.Set("beam_light", beam_light);
    root.Set("lumen_value",MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl);

    if(MREG_VAL_GET(mff_config).hmo_switch_turn_on){
        JsonObj hmo{doc};
        hmo.Set("EPS_010ms_Group00_Reserve03",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPS_010ms_Group00_Reserve03);
        root.Set("hmo", hmo);
    }

    if (MREG_VAL_GET(suppress_direction_light) != 0 && (MREG_VAL_GET(current_timestamp_ms) -
            MREG_VAL_GET(suppress_direction_light_start_timestamp_ms) >
                MREG_VAL_GET(mff_config).pilot.suppress_direction_light_debounce_sec * 1000)) {

        root.Set("suppress_direction_light", MREG_VAL_GET(suppress_direction_light));

        MFF_LOG_INFO("\t %s triggered, suppress light is (%d) ..", __FUNCTION__,
                     MREG_VAL_GET(suppress_direction_light));
        // reset the suppress_direction_light
        MREG_VAL_SET(suppress_direction_light, 0);
    }

    root.Set("IRoadProfile_Shock_Level_L", MREG_VAL_GET(IRoadProfile_Shock_Level_L));
    root.Set("Road_Profile_Shock_Detected_L", MREG_VAL_GET(road_profile_shock_detected_l));
    root.Set("Road_Profile_Shock_Detected_R", MREG_VAL_GET(road_profile_shock_detected_r));
    root.Set("R_P_Shock_Dist_L", MREG_VAL_GET(r_p_shock_dist_l));
    root.Set("R_P_Shock_Dist_R", MREG_VAL_GET(r_p_shock_dist_r));
    root.Set("Road_Profile_Shock_Confidence_L", MREG_VAL_GET(road_profile_shock_confidence_l));
    root.Set("Road_Profile_Shock_Confidence_R", MREG_VAL_GET(road_profile_shock_confidence_r));

    // MFF_LOG_INFO("\t %s triggered, sIRoadProfile_Shock_Level_L is (%d) ..", __FUNCTION__,
    //                  MREG_VAL_GET(IRoadProfile_Shock_Level_L));

    if (MREG_VAL_GET(cdc_speed_bump_confidence) > 0.0 && MREG_VAL_GET(cdc_speed_bump_distance) > 0.0 ) {
        JsonObj deceleration_zone{doc};
        deceleration_zone.Set("score", MREG_VAL_GET(cdc_speed_bump_confidence))
            .Set("stopline_depth", MREG_VAL_GET(cdc_speed_bump_distance));
        root.Set("deceleration_zone", deceleration_zone);
    }

    bool rwssts = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts & 1) != 0;
    if((MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req == 1 || MREG_VAL_GET(incredible_chassis_switch) == 1) && rwssts == false){
        root.Set("incredible_chassis_switch", 1);
    } else if ((MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req == 1 || MREG_VAL_GET(incredible_chassis_switch) == 1) && rwssts == true){
        root.Set("incredible_chassis_switch", 5);
    } else {
         root.Set("incredible_chassis_switch", 0);
    }

    //drive style 0: AGGRESIVE; 1: NORMAL; 2: CONSERVATIVE
    root.Set("drive_style", MREG_VAL_GET(converted_driving_style));
    root.Set("soft_off", MREG_VAL_GET(soft_off_to_vs));
    request.frame_id = root.Dump();

    // auto& instance = StateRoot::instance();
    MREG_PUBLISH(MAF_MFFControllerRequest, request);
    if (MREG_VAL_GET(vibration_level_request) > 0) {
        MFF_LOG_INFO("\t %s triggered, level is (%d) ..", __FUNCTION__,
                     MREG_VAL_GET(vibration_level_request));
    }
    MFF_LOG_DEBUG("Send Controller Info:%s", request.frame_id.data());
}

void SendUssRequest() {
    // uint32_t uss_searching = 0;
    // const auto& parking_config = CFG_GET(parking);
    // if (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()<
    //         (parking_config.max_uss_searching_speed_kph)) {
    //     uss_searching = 1;
    // }
}


void SendPMARequest() {
/*
    // set PSL_FunctionStatus, PSL_FunctionStatus_3_Guidance reserved
    auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    switch (ai_parking_state) {
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PSL_FunctionStatus,
                            static_cast<uint8_t>(PSL_FunctionStatus::PSL_FunctionStatus_0_None));
            break;
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PSL_FunctionStatus,
                            static_cast<uint8_t>(PSL_FunctionStatus::PSL_FunctionStatus_1_Standby));
            break;

        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING):
        case static_cast<uint8_t>(
            AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM):
        case static_cast<uint8_t>(
            AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_17_REMEMBER_PARK_OUT_PAUSING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_19_PARKING_IN_SCANNING_APP):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_20_PARKING_IN_SCAN_PAUSING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_21_PARKING_IN_SPACE_CONFIRMING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_26_PARKING_OUT_PARKING_APP):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_28_PARKING_OUT_PARKING_KEY):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_29_PARKING_IN_PARKING_KEY):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING):
        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PSL_FunctionStatus,
                            static_cast<uint8_t>(PSL_FunctionStatus::PSL_FunctionStatus_2_Search));
            break;

        case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PSL_FunctionStatus,
                            static_cast<uint8_t>(PSL_FunctionStatus::PSL_FunctionStatus_4_Failure));
            break;

        default:
            break;
    }

*/
    // set PSL_ParkingSlotID_Selected, current set 0x0
    MREG_VALMEM_SET(
        MFF_RTE_FunctionResult_Internal, pma_info.PSL_ParkingSlotID_Selected,
        static_cast<uint8_t>(PSL_ParkingSlotID_Selected::PSL_ParkingSlotID_Selected_0_No_Space));

    // set PAS_FunctionRequest
    auto ai_pilot_state = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts);
    switch (ai_pilot_state) {
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_3_ACCControl):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_4_PilotActive):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_5_PilotDegradation):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_6_PilotOverride):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_7_NOAActive):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_8_NOAOverride):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_9_MRC):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_12_SPActiveNOA):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_13_SPActive):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_14_SPOverrideNOA):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_15_SPOverride):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PAS_FunctionRequest,
                            static_cast<uint8_t>(PAS_FunctionRequest::PAS_FunctionRequest_0_Off));
            break;

        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_0_Off):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_1_ACCStandBy):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_2_PilotReady):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_10_Forbidden):
        case static_cast<uint8_t>(AIPilotSysStsCoding::AIPilotSysSts_11_SPReady):
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pma_info.PAS_FunctionRequest,
                            static_cast<uint8_t>(PAS_FunctionRequest::PAS_FunctionRequest_1_On));
            break;

        default:
            break;
    }
}

void SendResetEnvRequest(){
    if(MREG_VAL_GET(send_reset_flag)    &&
            (MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_NOT_READY))  &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP) &&
            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP) &&

            MREG_VALMEM_GET(apa_report, ai_parking_state)   !=   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE) &&
            (MREG_VAL_GET(pose_info).current_odometry  -  MREG_VAL_GET(enter_reset_flag_odo) >
                    CFG_GET(max_reset_move_odometry_meter)) &&
                    (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 > 0.5)){
        MREG_VAL_GET(EPA_CacheFusionAPA) = *MREG_VAL_GET(MAF_ParkingSlotInfo);
        SendResetToParkingFusion();
        MFF_LOG_INFO("current_odometry:%f, enter_reset_flag_odo:%f", MREG_VAL_GET(pose_info).current_odometry, MREG_VAL_GET(enter_reset_flag_odo));
        MREG_VAL_SET(send_reset_flag, false);
    }
}
void SendSaveEnviromentInfoRequst() {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_std::Header request{};
    request.stamp = NOW_NS;
    request.seq = seq;
    request.frame_id = "save";
    MREG_PUBLISH(MAF_ParkingFusionSaveEnvInfoRequest, request);

    MREG_VAL_SET(save_env_info_response, false);
    MFF_LOG_INFO("%s, send save enviroment info to parking fusion.", __FUNCTION__);
}

void SendResetToParkingFusion() {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_std::Header request{};
    request.stamp = NOW_NS;
    request.seq = seq;
    request.frame_id = "reset";

    MREG_PUBLISH(MAF_ParkingFusionResetEnvInfoRequest, request);

    MREG_VAL_SET(reset_parking_fusion_response, false);
    MFF_LOG_INFO("%s: send reset request to parking fusion.", __FUNCTION__);
}

void SendParkingFusionSelfSelectedParkingSlot(){
    static uint8_t charge_propertyFlag = 0;
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_perception_interface::FusionParkingSlotResult command{};
    command.header.stamp = NOW_NS;
    command.header.seq = seq;
    command.header.frame_id = "map";
    command.meta.sensor_timestamp_us = NOW_US;

    command.parking_slot.available =
        maf_perception_interface::FusionParkingSlot::FUSION_PARKING_SLOT_AVAILABLE_DATA;
    auto& slot_data = MREG_VAL_GET(apa_self_selected_parking_slot_im);
    
    auto& diyParkingSpc = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->diy_parking_service.diy_parking_spc_struct;
    // if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning)) ||
    //     (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming)))
    if (MREG_VAL_GET(diy_parking_mode) == true)
    {
        if (std::fabs(diyParkingSpc.ParkingSpcDIYConnerPoint1LatRltvDist) > 1e-6f)
        {
            slot_data.available = 8;
            slot_data.track_id = 3001;
            slot_data.empty_votes = 0;
            if (std::fabs(MREG_VAL_GET(diy_parking_fusion) - diyParkingSpc.ParkingSpcDIYConnerPoint1LatRltvDist) > 1e-6f)
            {
                if (charge_propertyFlag == 255) {
                    charge_propertyFlag = 1;
                } else {
                    charge_propertyFlag++;
                }
                MREG_VAL_SET(diy_parking_fusion, diyParkingSpc.ParkingSpcDIYConnerPoint1LatRltvDist);
            }
            slot_data.charge_property = charge_propertyFlag;
            JsonDoc doc{JsonLib::kYYJson};
            JsonObj reserved_info{doc};
            if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->diy_parking_service.DIYParkingLotStyle ==0x2){
                reserved_info["auto_snap"] = true;
            }
            else if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->diy_parking_service.DIYParkingLotStyle ==0x1){
                reserved_info["auto_snap"] = false;
            }
            slot_data.reserved_info = reserved_info.Dump();
            slot_data.points_fusion.resize(4);
            slot_data.points_fusion[0].x = diyParkingSpc.ParkingSpcDIYConnerPoint1LatRltvDist;
            slot_data.points_fusion[0].y = diyParkingSpc.ParkingSpcDIYConnerPoint1LongtRltvDist;
            slot_data.points_fusion[0].z = 0.0;
            slot_data.points_fusion[1].x = diyParkingSpc.ParkingSpcDIYConnerPoint2LatRltvDist;
            slot_data.points_fusion[1].y = diyParkingSpc.ParkingSpcDIYConnerPoint2LongtRltvDist;
            slot_data.points_fusion[1].z = 0.0;
            slot_data.points_fusion[2].x = diyParkingSpc.ParkingSpcDIYConnerPoint3LatRltvDist;
            slot_data.points_fusion[2].y = diyParkingSpc.ParkingSpcDIYConnerPoint3LongtRltvDist;
            slot_data.points_fusion[2].z = 0.0;
            slot_data.points_fusion[3].x = diyParkingSpc.ParkingSpcDIYConnerPoint4LatRltvDist;
            slot_data.points_fusion[3].y = diyParkingSpc.ParkingSpcDIYLongtConnerPoint4RltvDist;
            slot_data.points_fusion[3].z = 0.0;
            command.parking_slot.parking_slot_data.push_back(slot_data);
            // MFF_LOG_INFO("send diy ParkingFusionSelfSelectedParkingSlot");
        }
        else{
            MREG_VAL_SET(diy_parking_fusion, 0.0f);
            slot_data.available = 8;
            slot_data.track_id = 3001;
            slot_data.charge_property = 0;
            slot_data.points_fusion.clear();
            
            command.parking_slot.parking_slot_data.push_back(slot_data);
            // MFF_LOG_INFO("send diy value 0");
        }
        
    }else{
        MREG_VAL_SET(diy_parking_fusion, 0.0f);
        slot_data.available = 0;
        slot_data.track_id = 0;
       
        slot_data.charge_property = 0;
        slot_data.points_fusion.clear();
        command.parking_slot.parking_slot_data.push_back(slot_data);
        // MFF_LOG_INFO("clear DIY points_fusion data");
    }
    
    MREG_PUBLISH(MAF_ParkingFusionSelfSelectedParkingSlot, command);
    if (slot_data.charge_property !=0){
        MFF_LOG_INFO("%s: send parking fusion self selected parking slot.x:%f,charge_property:%d", __FUNCTION__,diyParkingSpc.ParkingSpcDIYConnerPoint1LatRltvDist,slot_data.charge_property);
    }

}

void SetTargetSlotCenterPosToCAN(){
    const auto  hmi_parking_slot_list =
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.ParkingSpcList;
    auto iter = std::find_if(hmi_parking_slot_list.begin(), hmi_parking_slot_list.end(), [&](auto slot_info){
        // return slot_info.ParkngSpcCode == MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID;
        return slot_info.ParkngSpcID == (uint32_t)MREG_VAL_GET(app_confirm_chosen_slot_id);
    });

    if(iter != hmi_parking_slot_list.end()){
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.parking_slot_info[1].pos_long_distance = iter->x;
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.parking_slot_info[1].pos_lat_distance = iter->y;

        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
            if(!(iter->ParkngSpcSts == 1 || iter->ParkngSpcSts == 9) || (!CM(IsUserChooseTargetSlot)() && (MREG_VAL_GET(suggested_parking_slot_id) != MREG_VAL_GET(previous_suggested_slot_id)))){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,  0x8b);
            }
        }

        MFF_LOG_INFO("long_dis:%f, lat_dis:%f, ParkngSpcCode:%d, ParkngSpcID:%u, ParkngSpcSts:%d", iter->x, iter->y, iter->ParkngSpcCode, iter->ParkngSpcID, iter->ParkngSpcSts);
    }else{
        MFF_LOG_INFO(" can not find target slot ");
    }
}
uint32_t SendRequestToParkingFusion(ParkFusionReqType req_type){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    return seq;
    maf_std::Header request{};
    request.stamp = NOW_NS;
    request.seq = seq;
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj cmd_command{doc};
    cmd_command.Set("request_id", seq);
    switch (req_type)
    {
    case ParkFusionReqType::CLEAR_LOCK_SLOT:
        cmd_command.Set("command", 1);
        cmd_command.Set("value", MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.reserved_struct_type.ReservedSubElement_u32);
        break;
    case ParkFusionReqType::RECOVER_LOCK_SLOT:
        cmd_command.Set("command", 2);
        break;
    default:
        break;
    }

    request.frame_id = cmd_command.Dump();
    MREG_PUBLISH(MAF_ParkingFusionEventRequest, request);
    MFF_LOG_INFO("niumm SendRequestToParkingFusion, type:%d, data:%s", (int)req_type, request.frame_id.c_str());
    return seq;
}

void TriggerEvent(const std::string& event) {
    MFF_MCORE::TriggerEvent(event);
}

void Send6A01Response(const TMAS::msf_hmi::Routine_Enter_Online_EOL_mode_0x6A01_Response& response) {

    MREG_PUBLISH(MFF_RTE_6A01Response_Internal, response);
}

void Send6A02Response(const TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response& response) {

    MREG_PUBLISH(MFF_RTE_6A02Response_Internal, response);
}
// new for lidar
void Send6A03Response(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_EOL_0x6A03_Response& response) {

    MREG_PUBLISH(MFF_RTE_6A03Response_Internal, response);
}

void Send6A04Response(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response& response) {

    MREG_PUBLISH(MFF_RTE_6A04Response_Internal, response);
}
//

void Send5A01Response(const TMAS::msf_hmi::Routine_Enter_Factory_EOL_mode_0x5A01_Response& response) {

    MREG_PUBLISH(MFF_RTE_5A01Response_Internal, response);
}

void Send5A02Response(const TMAS::msf_hmi::Routine_Write_Calibration_station_info_0x5A02_Response& response) {

    MREG_PUBLISH(MFF_RTE_5A02Response_Internal, response);
}

void Send5A03Response(const TMAS::msf_hmi::Routine_Check_Factoory_calibration_environment_0x5A03_Response& response) {

    MREG_PUBLISH(MFF_RTE_5A03Response_Internal, response);
}

void Send5A04Response(const TMAS::msf_hmi::Routine_Start_Factory_Calibration_and_get_result_0x5A04_Response& response) {

    MREG_PUBLISH(MFF_RTE_5A04Response_Internal, response);
}

void SendDiagnosticData() {
    auto& dc_msg = MREG_VAL_GET(MFF_RTE_DegradeControl_Internal);
    auto& dm_msg = MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal);
    const auto& sys_msg = MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal);
    // dm_msg.camera_status[0] = 0;
    // dm_msg.camera_status[1] = 0;
    dm_msg.camera_status.clear();
    dm_msg.camera_status.resize(16);
    // memset(dm_msg.camera_status, 0, sizeof(dm_msg.camera_status));

    MFF_FOR_START (const auto& item : MREG_VAL_GET(camera_status)) {
        if (kCameraDMBitMap.find(item.first) != kCameraDMBitMap.end()) {
            uint8_t code = item.second.ToExternalCode();
            const auto& idx_map = kCameraDMBitMap.at(item.first);
            uint8_t dm_idx = std::get<0>(idx_map);
            // uint8_t bit_offset = std::get<1>(idx_map);
            uint8_t dc_idx = std::get<2>(idx_map);
            dm_msg.camera_status[dm_idx] = code;
            dc_msg.camera_status[dc_idx] = code;
            MFF_LOG_DEBUG("item first %d, code %d", item.first, code);
        }
        MFF_FOR_END
    }
    auto calib_status = MREG_VAL_GET(current_calib_status);
    if(calib_status == (uint8_t)CalibrationStatus::PLAC){
        dm_msg.camera_status[11] = 0;
    } else if (calib_status == (uint8_t)CalibrationStatus::CALIBRATED){
        dm_msg.camera_status[11] = 1;
    } else if (calib_status == (uint8_t)CalibrationStatus::AFTERSALES_AC){
        dm_msg.camera_status[11] = 2;
    }

    // Write the IMU error code to the lowest 8 digits of the reserved field
    dm_msg.reserved[0] &= uint8_t(0x00);
    dm_msg.reserved[0] |= MREG_VAL_GET(imu_status);

    if (CFG_GET(pilot.over_speed.safetymodule_enable_exit)) {
        dm_msg.reserved[1] = MREG_VAL_GET(is_safetymodule_active) ? 1 : 0;
        dm_msg.reserved[2] = MREG_VAL_GET(target_speed_last);
    }

    //write value to VMSsafe
    dc_msg.PrkingFucStsRpt = sys_msg.PrkingFucStsRpt;
    dc_msg.PilotFucStsRpt = sys_msg.PilotFucStsRpt;
    dc_msg.LDPFucRpt = sys_msg.LDPFucRpt;

    static uint8_t count_overspeed = 0;
    if(MREG_VAL_GET(safetymodule_active)){
        if(count_overspeed < 5){
            count_overspeed++;
        }else{
            count_overspeed = 0;
            MREG_VAL_SET(safetymodule_active, false);
        }
    }

    if(MREG_VAL_GET(mff_config).pilot.over_speed.safetymodule_enable_exit){
        dm_msg.reserved[1] = MREG_VAL_GET(safetymodule_active) ? 1 : 0;
        dm_msg.reserved[2] = MREG_VAL_GET(target_speed_last);
    }

    if(MREG_VAL_GET(sentry_info_report).sentry_switch_flag && !CM(IsPowerModeOn)()){
        dm_msg.reserved[3] = (CM(IsSurrCameraOK)() && !CM(IsSentryResponseOvertime)()) ? 0x1 : 0x2;
    }else{
        dm_msg.reserved[3] = 0;
    }
    MREG_VAL_GET(sentry_info_report).sentry_status = dm_msg.reserved[3];

    if(CM(IsAllCameraISPError)()){  // 借用bit4 用于透传相机故障
        dm_msg.fusion_status |= 0x10;
        MFF_LOG_INFO("%s, dm_msg.fusion_status IS %d",__FUNCTION__, dm_msg.fusion_status);
    }else{
        dm_msg.fusion_status &= 0xEF;
    }


    MREG_PUBLISH(MFF_RTE_DegradeControl_Internal, dc_msg);
    MREG_PUBLISH(MFF_RTE_DiagnosticStatus_Internal, dm_msg);

    static uint16_t camsts_result[11] = {0};
    MFF_FOR_START (int i = 0; i < 11; ++i){
        if(dm_msg.camera_status[i] != camsts_result[i]){
            camsts_result[i] = dm_msg.camera_status[i];
            MFF_LOG_WARN("To DM camera_status[%d]:%d", i, dm_msg.camera_status[i]);
        }
        MFF_FOR_END
    }

    if (dm_msg.camera_status[0] != 0 || dm_msg.camera_status[1] != 0 || dm_msg.camera_status[2] != 0 ||
        dm_msg.camera_status[3] != 0 || dm_msg.camera_status[4] != 0 || dm_msg.camera_status[5] != 0 ||
        dm_msg.camera_status[6] != 0 || dm_msg.camera_status[7] != 0 || dm_msg.camera_status[8] != 0 ||
        dm_msg.camera_status[9] != 0 || dm_msg.camera_status[10] != 0) {
        MFF_LOG_DEBUG("To DM camera_status[0]:%d, [1]:%d, [2]:%d, [3]:%d, [4]:%d, [5]:%d, [6]:%d, [7]:%d, [8]:%d, [9]:%d, [10]:%d",
            dm_msg.camera_status[0], dm_msg.camera_status[1], dm_msg.camera_status[2], dm_msg.camera_status[3], dm_msg.camera_status[4], dm_msg.camera_status[5],
            dm_msg.camera_status[6], dm_msg.camera_status[7], dm_msg.camera_status[8], dm_msg.camera_status[9], dm_msg.camera_status[10] )
    }
}

void SendDLPRes() {
    const auto& dlp_res = MREG_VAL_GET(MFF_RTE_DLPResult_Internal);
    MREG_PUBLISH(MFF_RTE_DLPResult_Internal, dlp_res);
}

void SendDIDMessage() {
    const auto& did_msg = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
    /*MFF_LOG_ERROR("================= did_msg.Camera1_Error_0xb104.Camera1_temperature_detection %d", did_msg.Camera1_Error_0xb104.Camera1_temperature_detection);
    MFF_LOG_ERROR("================= did_msg.Camera7_Error_0xb10a.Camera7_Communication_test %d", did_msg.Camera7_Error_0xb10a.Camera7_Communication_test);
    
    MFF_LOG_ERROR("================= did_msg.Camera1_Error_0xb104.Camera1_OB_integrated_testing %d", did_msg.Camera1_Error_0xb104.Camera1_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera2_Error_0xb105.Camera2_OB_integrated_testing %d", did_msg.Camera2_Error_0xb105.Camera2_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera3_Error_0xb106.Camera3_OB_integrated_testing %d", did_msg.Camera3_Error_0xb106.Camera3_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera4_Error_0xb107.Camera4_OB_integrated_testing %d", did_msg.Camera4_Error_0xb107.Camera4_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera5_Error_0xb108.Camera5_OB_integrated_testing %d", did_msg.Camera5_Error_0xb108.Camera5_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera6_Error_0xb109.Camera6_OB_integrated_testing %d", did_msg.Camera6_Error_0xb109.Camera6_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera7_Error_0xb10a.Camera7_OB_integrated_testing %d", did_msg.Camera7_Error_0xb10a.Camera7_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera8_Error_0xb10b.Camera8_OB_integrated_testing %d", did_msg.Camera8_Error_0xb10b.Camera8_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera9_Error_0xb10c.Camera9_OB_integrated_testing %d", did_msg.Camera9_Error_0xb10c.Camera9_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera10_Error_0xb10d.Camera10_OB_integrated_testing %d", did_msg.Camera10_Error_0xb10d.Camera10_OB_integrated_testing);
    MFF_LOG_ERROR("================= did_msg.Camera11_Error_0xb10e.Camera11_OB_integrated_testing %d", did_msg.Camera11_Error_0xb10e.Camera11_OB_integrated_testing);
    */
    MREG_PUBLISH(MFF_RTE_DIDMessage_Internal, did_msg);
}
// void SendLidarDIDMessage() {
//
//     const auto& did_msg = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
//     MREG_PUBLISH(MFF_RTE_DIDMessage_Internal, did_msg);
// }

void SendLidarAck(){
    if(MREG_VAL_GET(lidarnotification) && NOW_S - MREG_VAL_GET(timestamp_lidarnoti) >= 5){
        auto lidarAck = MREG_VAL_GET(MSF_LidarNotificationAck);

        MREG_PUBLISH(MSF_LidarAck, *lidarAck);

        printf("%s lidar_%d ack %d\n", __FUNCTION__, lidarAck->id.value, lidarAck->ack);
        MFF_LOG_INFO("%s lidar_%d ack %d", __FUNCTION__, lidarAck->id.value, lidarAck->ack);

        MREG_VAL_GET(lidarnotification) = false;
    }
}

void AckToLidarNotification() {
    if(!MREG_VAL_GET(lidarnotification)){
        MREG_VAL_GET(lidarnotification) = true;
        MREG_VAL_GET(timestamp_lidarnoti) = NOW_S;
    }
}

void SetDIDIMUStatus(uint8_t code) {
    MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).camera_status_0xb030.camera0s_status = code;
    MFF_LOG_INFO("%s: set DID for IMU with code(%d).", __FUNCTION__, code);
}

void SetDIDSensorError(const uint8_t& camera_id){
    using namespace maf_perception_interface;
    auto& measured_value = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE || camera_id == UINT8_MAX){
        measured_value.Camera1_Fusa_Error_0xb301.Camera1_Fusa_Error_32 = 1;
        measured_value.Camera1_Fusa_Error_0xb301.Camera1_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE || camera_id == UINT8_MAX){
        measured_value.Camera2_Fusa_Error_0xb302.Camera2_Fusa_Error_32 = 1;
        measured_value.Camera2_Fusa_Error_0xb302.Camera2_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE || camera_id == UINT8_MAX){
        measured_value.Camera3_Fusa_Error_0xb303.Camera3_Fusa_Error_32 = 1;
        measured_value.Camera3_Fusa_Error_0xb303.Camera3_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE || camera_id == UINT8_MAX){
        measured_value.Camera4_Fusa_Error_0xb304.Camera4_Fusa_Error_32 = 1;
        measured_value.Camera4_Fusa_Error_0xb304.Camera4_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT || camera_id == UINT8_MAX){
        measured_value.Camera5_Fusa_Error_0xb305.Camera5_Fusa_Error_32 = 1;
        measured_value.Camera5_Fusa_Error_0xb305.Camera5_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT || camera_id == UINT8_MAX){
        measured_value.Camera6_Fusa_Error_0xb306.Camera6_Fusa_Error_32 = 1;
        measured_value.Camera6_Fusa_Error_0xb306.Camera6_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE || camera_id == UINT8_MAX){
        measured_value.Camera7_Fusa_Error_0xb307.Camera7_Fusa_Error_32 = 1;
        measured_value.Camera7_Fusa_Error_0xb307.Camera7_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR || camera_id == UINT8_MAX){
        measured_value.Camera8_Fusa_Error_0xb308.Camera8_Fusa_Error_32 = 1;
        measured_value.Camera8_Fusa_Error_0xb308.Camera8_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR || camera_id == UINT8_MAX){
        measured_value.Camera9_Fusa_Error_0xb309.Camera9_Fusa_Error_32 = 1;
        measured_value.Camera9_Fusa_Error_0xb309.Camera9_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR || camera_id == UINT8_MAX){
        measured_value.Camera10_Fusa_Error_0xb30a.Camera10_Fusa_Error_32 = 1;
        measured_value.Camera10_Fusa_Error_0xb30a.Camera10_Fusa_Error_41 = 1;
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_REAR_MID || camera_id == UINT8_MAX){
        measured_value.Camera11_Fusa_Error_0xb30b.Camera11_Fusa_Error_32 = 1;
        measured_value.Camera11_Fusa_Error_0xb30b.Camera11_Fusa_Error_41 = 1;
    }
}
void SetDIDCameraError(const uint8_t& camera_id, const uint16_t& camera_bit_status){
    using namespace maf_perception_interface;
    auto& all_camera_errors = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal); 
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera1, 0xb104, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera2, 0xb105, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera3, 0xb106, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera4, 0xb107, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera5, 0xb108, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera6, 0xb109, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera7, 0xb10a, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera8, 0xb10b, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera9, 0xb10c, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera10, 0xb10d, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_REAR_MID || camera_id == UINT8_MAX){
        SET_DID_ERROR(Camera11, 0xb10e, camera_bit_status, camera_id);
    }
    if(camera_id == CameraSourceEnum::CAMERA_SOURCE_BEV || camera_id == UINT8_MAX){
        if (camera_bit_status == 0)
        {
            all_camera_errors.DID_0xB110_DMS_camera_signal_error = {};
        }else{
            if (all_camera_errors.DID_0xB110_DMS_camera_signal_error.size() <= 0)
            {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error.resize(2);
            }
            
            if ((camera_bit_status & 0x0010) == 0x0010) {    
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 1);                                                                 
            }
            if ((camera_bit_status & 0x0001) == 0x0001) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 2); 
            }
            if ((camera_bit_status & 0x0008) == 0x0008) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 4);
            }  
            if ((camera_bit_status & 0x0040) == 0x0040) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 6);
            }
            if ((camera_bit_status & 0x0020) == 0x0020) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 0);
            }
            if ((camera_bit_status & 0x0080) == 0x0080) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 7);
            }
            if ((camera_bit_status & 0x0004) == 0x0004) {
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[0] |= (1 << 5);
            }
            if(all_camera_errors.DID_0xB110_DMS_camera_signal_error[0]){
                all_camera_errors.DID_0xB110_DMS_camera_signal_error[1] |= 0x01;
            }
            MFF_LOG_DEBUG("%s: DID_0xB110_DMS_camera_signal_error :%d", __FUNCTION__, all_camera_errors.DID_0xB110_DMS_camera_signal_error[0]);                                       
        }
    }
}

void ResetCameraDIDAndFuncStatus(){
    //reset DID error
    SetDIDCameraError(UINT8_MAX, 0);
    //reset function_status and camera_bit_status
    MFF_FOR_START (auto& item : MREG_VAL_GET(camera_status)) {
        item.second.camera_bit_status = 0;
        item.second.function_status = CameraStatusType::OK;
        MFF_FOR_END
    }
}

void SetCameraStatusFromNodestatus(const uint16_t& camera_detail_status, const uint8_t& camera_id) {
    uint8_t detail_status = (uint8_t)(camera_detail_status & 0x00ff);
    auto& camera_status = MREG_VAL_GET(camera_status)[camera_id];


    if(detail_status == 0x90 && almost_zero(camera_status.framesync_error_timestamp_s)){
        camera_status.framesync_error_timestamp_s = MREG_VAL_GET(current_timestamp_s);
    }
    MFF_LOG_DEBUG("camera_id %d, framesync_error_timestamp_s start %f, ",
        camera_id, camera_status.framesync_error_timestamp_s);
    if(detail_status == 0x00 && camera_detail_status != 0x0e00){
        camera_status.function_status = CameraStatusType::OK;
        camera_status.camera_bit_status = 0;
    }else if(detail_status == 0x13){
        camera_status.function_status = CameraStatusType::LOCK_LOST;
        camera_status.camera_bit_status |= 0x0001;
        MFF_LOG_INFO("%s, CAMERA_%d error : LOCK_LOST", __FUNCTION__, camera_id);
    }else if(detail_status == 0x14){
        // camera_status.function_status = CameraStatusType::DRIVER_ERROR;//do not influence the function
        camera_status.camera_bit_status |= 0x0002;
    }else if(detail_status == 0x17){
        camera_status.function_status = CameraStatusType::INIT_FAIL;
        camera_status.camera_bit_status |= 0x0010;
        MFF_LOG_INFO("%s, CAMERA_%d error : INIT_FAIL", __FUNCTION__, camera_id);
    }else if(detail_status == 0x18){
        camera_status.function_status = CameraStatusType::SEDERS_LOCK;
        camera_status.camera_bit_status |= 0x0020;
        MFF_LOG_INFO("%s, CAMERA_%d error : SEDERS_LOCK", __FUNCTION__, camera_id);
    }else if(detail_status == 0x97){
        camera_status.function_status = CameraStatusType::ISP_ERROR;
        camera_status.camera_bit_status |= 0x0008;
        MFF_LOG_DEBUG("%s, CAMERA_%d error : ISP_ERROR", __FUNCTION__, camera_id);
    }else if(detail_status == 0x0b || detail_status == 0x0c){
        // camera_status.function_status = CameraStatusType::DELAY;
        // camera_status.camera_bit_status |= 0x0008;
        MFF_LOG_DEBUG("%s, CAMERA_%d error : DELAY", __FUNCTION__, camera_id);
    }else if(detail_status == 0x15 || detail_status == 0x16){
        camera_status.calib_status =
            (camera_status.calib_status ==
            CameraCalibStatusType::CALIBRATION_FAILED)
                ? CameraCalibStatusType::CALIBRATION_FAILED
                : CameraCalibStatusType::NOT_CALIBRATED;
        SetDIDB030CameraStatus(camera_id, 0x0f);
        SetDIDB031Camera45Status(camera_id, 0x1);
        //15 Hardware_Change 16 CALIB_Lost
        // SetDIDB110CameraStatus(camera_id,0x1);
        MFF_LOG_DEBUG("%s, CAMERA_%d error : CALIBRATION_FAILED/NOT_CALIBRATED", __FUNCTION__, camera_id);
    // }else if(detail_status == 0x19){
    //     // h264 encode error
    //     camera_status.camera_bit_status |= 0x0080;
    //     MFF_LOG_DEBUG("%s, CAMERA_%d error : h264 encode error", __FUNCTION__, camera_id);
    // }else if(detail_status == 0x1a){
    //     // diagnose error (camera sensor failsafe)
    //     camera_status.camera_bit_status |= 0x0100;
        // if (detail_status == 0x15){
        //     camera_status.function_status = CameraStatusType::HARDWARE_CHANGED;
        //     camera_status.camera_bit_status |= 0x0100;
        // }else{
        //     camera_status.function_status = CameraStatusType::CALIB_LOST;
        //     camera_status.camera_bit_status |= 0x0200;
        // }
    }else if(detail_status == 0x1C){
        camera_status.camera_bit_status |= 0x0004;
        MFF_LOG_DEBUG("%s, CAMERA_%d error : Deserializer_Error", __FUNCTION__, camera_id);
    }else if(detail_status == 0x90 &&
                (MREG_VAL_GET(current_timestamp_s) > camera_status.framesync_error_timestamp_s + 3.0)){
        camera_status.camera_bit_status |= 0x0040;
        MFF_LOG_INFO("%s, CAMERA_%d error : CAMERAS_TIMESYNC_ERROR", __FUNCTION__, camera_id);
    }else if (detail_status == 0x1E){
        // camera_status.function_status = CameraStatusType::CALIB_FILE_CRC_ERROR;
        // camera_status.camera_bit_status |= 0x0400;
        //CALIB_FILE_CRC_ERROR byte 1 bit 5
        // SetDIDB110CameraStatus(camera_id,0x1);
    }else if (detail_status == 0x9E){
        // camera_status.function_status = CameraStatusType::EMB_DATA_PARSE_ERROR;
        //设置第7位
        camera_status.camera_bit_status |= 0x0080;
        // EMB_DATA_PARSE_ERROR byte 0 bit 7
        // SetDIDB110CameraStatus(camera_id,0x1);
    }else if (detail_status == 0xA1){
       SetDIDSensorError(camera_id);
       MFF_LOG_INFO("%s, CAMERA_%d error : Sensor Error", __FUNCTION__, camera_id);
    }

    SetDIDCameraError(camera_id,camera_status.camera_bit_status);

    if (camera_status.function_status != CameraStatusType::OK ||
        camera_status.calib_status != CameraCalibStatusType::OK ||
        camera_status.camera_bit_status != 0) {
        MFF_LOG_DEBUG(
            "Received camera id(%d) detailsatus(%d), camera_bit_status(%d),set function status(%d) "
            "and calib status(%d).",
            camera_id, camera_detail_status, camera_status.camera_bit_status,
            static_cast<uint8_t>(camera_status.function_status),
            static_cast<uint8_t>(camera_status.calib_status));
    }
}

#define SET_CAMERA_DIFF(CAMERA_INDEX)                                                                                   \
    if(camera_diff.t_s2b_diff.size() >= 3){                                                                             \
        all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_x = (int)(camera_diff.t_s2b_diff[0] * 1000);              \
        all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_y = (int)(camera_diff.t_s2b_diff[1] * 1000);              \
        all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_z = (int)(camera_diff.t_s2b_diff[2] * 1000);              \
    }                                                                                                                   \
    if(camera_diff.r_s2b_diff.size() >= 3){                                                                             \
        all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_roll = (int)(camera_diff.r_s2b_diff[0] * 1000);        \
        all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_pitch = (int)(camera_diff.r_s2b_diff[1] * 1000);       \
        all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_yaw = (int)(camera_diff.r_s2b_diff[2] * 1000);         \
    }                                                                                                                   \
    MFF_LOG_INFO("%s: set 350 DID for camera(%d) with t_s2b_diff %d %d %d, r_s2b_diff %d %d %d.", __FUNCTION__,        \
            camera_diff.camera_name.value,                                                                              \
            all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_x,                                             \
            all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_y,                                             \
            all_camera_diff.camera##CAMERA_INDEX##_translation_deviation_z,                                             \
            all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_roll,                                             \
            all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_pitch,                                            \
            all_camera_diff.camera##CAMERA_INDEX##_rotation_deviation_yaw);

void SetDIDB350CameraDiff(const std::vector<maf_calib_interface::CameraCalibInfo>& camera_calib_data){
    auto& all_camera_diff = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).camera_calibration_diff_0xb350;
    MFF_FOR_START (const auto& camera_diff : camera_calib_data){
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR){
            SET_CAMERA_DIFF(1);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE){
            SET_CAMERA_DIFF(2);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT){
            SET_CAMERA_DIFF(3);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR){
            SET_CAMERA_DIFF(4);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_REAR_MID){
            SET_CAMERA_DIFF(5);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT){
            SET_CAMERA_DIFF(6);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR){
            SET_CAMERA_DIFF(7);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE){
            SET_CAMERA_DIFF(8);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE){
            SET_CAMERA_DIFF(9);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE){
            SET_CAMERA_DIFF(10);
        }
        if(camera_diff.camera_name.value == CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE){
            SET_CAMERA_DIFF(11);
        }
        MFF_FOR_END
    }
}


void SetDIDB030CameraStatus(uint8_t camera_name, uint8_t code) {
    using namespace maf_perception_interface;
    auto& all_cameras = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).camera_status_0xb030;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR || camera_name == UINT8_MAX)
        all_cameras.camera1s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE || camera_name == UINT8_MAX)
        all_cameras.camera2s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT || camera_name == UINT8_MAX)
        all_cameras.camera3s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR || camera_name == UINT8_MAX)
        all_cameras.camera4s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_REAR_MID || camera_name == UINT8_MAX)
        all_cameras.camera5s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT || camera_name == UINT8_MAX)
        all_cameras.camera6s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR || camera_name == UINT8_MAX)
        all_cameras.camera7s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE || camera_name == UINT8_MAX)
        all_cameras.camera8s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE || camera_name == UINT8_MAX)
        all_cameras.camera9s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE || camera_name == UINT8_MAX)
        all_cameras.camera10s_status = code;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE || camera_name == UINT8_MAX)
        all_cameras.camera11s_status = code;
    MFF_LOG_DEBUG("%s: set DID for camera(%d) with code(%d).", __FUNCTION__, camera_name, code);
}

void SetDIDB031Camera45Status(uint8_t camera_name, uint8_t code) {
    using namespace maf_perception_interface;
    auto& all_camera = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).camera_online_calibration_status_0xb031;
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 0;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 1;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 2;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 3;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_REAR_MID || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 4;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 5;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 6;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE || camera_name == UINT8_MAX){
        all_camera.camera4s_status |= code << 7;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE || camera_name == UINT8_MAX){
        all_camera.camera5s_status |= code << 0;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE || camera_name == UINT8_MAX){
        all_camera.camera5s_status |= code << 1;
    }
    if (camera_name == CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE || camera_name == UINT8_MAX){
        all_camera.camera5s_status |= code << 2;
    }
}

void SetDIDB031ACEStatus(TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response response){
    using namespace maf_perception_interface;
    auto& all_cameras = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).camera_status_0xb030;
    all_cameras.camera0s_status = response.Online_Calibration_result;
    all_cameras.camera1s_status = response.First_Group_camera_angle_result;
    all_cameras.camera2s_status = response.Second_Group_camera_angle_result;
    all_cameras.camera3s_status = response.Calibration_progress;

    MFF_LOG_INFO("SetDIDB031ACEStatus : camera0 %d, camera1 %d, camera2 %d, camera3 %d", all_cameras.camera0s_status, all_cameras.camera1s_status,
    all_cameras.camera2s_status, all_cameras.camera3s_status);

}

void SetCameraCalibStatus(uint32_t camera_id, CameraCalibStatusType status) {
    auto& all_status = MREG_VAL_GET(camera_status);
    MFF_FOR_START (const auto& item : kCameraDMBitMap) {
        uint32_t camera_mask = (1 << item.first);
        if ((camera_id & camera_mask) && all_status.find(item.first) != all_status.end()){
            all_status.at(item.first).calib_status = status;
            MFF_LOG_DEBUG("camera_id IS %d status is %d", camera_id, static_cast<uint8_t>(status));

        }
        MFF_FOR_END
    }
    MFF_LOG_IF(WARN, static_cast<uint8_t>(status), "%s: set calib status for camera id(%d): %d.",
               __FUNCTION__, camera_id, static_cast<uint8_t>(status));
}

void SetCameraFailsafeStatus(uint32_t camera_id, maf_framework_status::NodeStatus node_status) {
    CameraFailsafeType camera_failsafe_status{};
    double cooldown_time_sec = 0.0;
    if(node_status.status == maf_framework_status::ModuleStatus::RUNNING){
        camera_failsafe_status = CameraFailsafeType::OK;
    } else if (node_status.status == maf_framework_status::ModuleStatus::RUNNING_WARNING) {
        if (node_status.detail_status == 0x3000) {
            camera_failsafe_status = CameraFailsafeType::OVER_BRIGHTNESS;
        } else if (node_status.detail_status == 0x3001) {
            camera_failsafe_status = CameraFailsafeType::OVER_DARKNESS;
        } else if (node_status.detail_status == 0x3002) {
            camera_failsafe_status = CameraFailsafeType::FULL_BLOCKAGE;
        } else if (node_status.detail_status == 0x3003) {
            camera_failsafe_status = CameraFailsafeType::WATER_BLOCKAGE;
        } else if (node_status.detail_status == 0x3004) {
            camera_failsafe_status = CameraFailsafeType::DIRTY_BLOCKAGE;
        } else if (node_status.detail_status == 0x3005) {
            camera_failsafe_status = CameraFailsafeType::OUT_OF_CALIBRATION;
        } else if (node_status.detail_status == 0x3006) {
            camera_failsafe_status = CameraFailsafeType::HEAVY_BLUR;
        } else if (node_status.detail_status == 0x3007) {
            camera_failsafe_status = CameraFailsafeType::FAILSAFE_OTHERS;
        }else if (node_status.detail_status == 0x3008){
            camera_failsafe_status = CameraFailsafeType::DAZZLE_LIGHT;
        }else if (node_status.detail_status == 0xff00){
            camera_failsafe_status = CameraFailsafeType::OK;
        }else if (node_status.detail_status == 0x1A40){
            camera_failsafe_status = CameraFailsafeType::CAMERA_OBSTRUCTION;
        }else if (node_status.detail_status == 0x1A03){
            camera_failsafe_status = CameraFailsafeType::FRAME_RATE_ABNORMAL;
        }else if (node_status.detail_status == 0x1A02){
            camera_failsafe_status = CameraFailsafeType::FRAME_FREEZE;
        }else if (node_status.detail_status == 0x1A01){
            camera_failsafe_status = CameraFailsafeType::FRAME_TEARING;
        }else if (node_status.detail_status == 0x1A37){
            camera_failsafe_status = CameraFailsafeType::FRAME_OVEREXPOSURE;
        }else if (node_status.detail_status == 0x1A36){
            camera_failsafe_status = CameraFailsafeType::FRAME_UNDEREXPOSURE;
        }
    }

    cooldown_time_sec =CFG_GET(image_failsafe_cooldown_time_sec);

    auto& all_status = MREG_VAL_GET(camera_status);
    if (all_status.find(camera_id) != all_status.end()){
        if (camera_failsafe_status != CameraFailsafeType::OK) {
            all_status.at(camera_id).failsafe_status = camera_failsafe_status;
            all_status.at(camera_id).failsafe_nok_timestamp_s = MREG_VAL_GET(current_timestamp_s);
        } else if (MREG_VAL_GET(current_timestamp_s) -
                    all_status.at(camera_id).failsafe_nok_timestamp_s > cooldown_time_sec) {
            all_status.at(camera_id).failsafe_status = camera_failsafe_status;
        }
    }



    MFF_LOG_IF(ERROR, camera_failsafe_status != CameraFailsafeType::OK,
               "The camera(%d) has failsafe status: %d.", camera_id,
               static_cast<uint8_t>(camera_failsafe_status));

    if (all_status.find(camera_id) != all_status.end()){
        all_status.at(camera_id).failsafe_20_frameswarning = node_status.reserved_info;
    }
    MFF_LOG_DEBUG("SetCameraFailsafeStatus : camera_id %d, status %d, reserved_info %s",
                camera_id, static_cast<uint8_t>(camera_failsafe_status),
                node_status.reserved_info.c_str());
}

void SetCameraStatusToCan() {
    SET_CAMERA_STATUS(FrtSurndCamr1Sts, CAMERA_SOURCE_FRONT_WIDE);
    SET_CAMERA_STATUS(FrtSurndCamr2Sts, CAMERA_SOURCE_FRONT_FAR);
    SET_CAMERA_STATUS(FLSurndCamrSts, CAMERA_SOURCE_LEFT_FRONT);
    SET_CAMERA_STATUS(RLSurndCamrlSts, CAMERA_SOURCE_LEFT_REAR);
    SET_CAMERA_STATUS(RrSurndCamrSts, CAMERA_SOURCE_REAR_MID);
    SET_CAMERA_STATUS(FRSurndCamrSts, CAMERA_SOURCE_RIGHT_FRONT);
    SET_CAMERA_STATUS(RrRSurndCamrSts, CAMERA_SOURCE_RIGHT_REAR);
    SET_CAMERA_STATUS(FrtPnrmCamrSts, CAMERA_SOURCE_FRONT_FISHEYE);
    SET_CAMERA_STATUS(LPnrmCamrSts, CAMERA_SOURCE_LEFT_FISHEYE);
    SET_CAMERA_STATUS(RPnrmCamrSts, CAMERA_SOURCE_RIGHT_FISHEYE);
    SET_CAMERA_STATUS(RrPnrmCamrSts, CAMERA_SOURCE_REAR_FISHEYE);

    SET_CAMERA_CALIB_STATUS(FrtSurndCamr1CalSts, CAMERA_SOURCE_FRONT_WIDE);
    SET_CAMERA_CALIB_STATUS(FrtSurndCamr2CalSts, CAMERA_SOURCE_FRONT_FAR);
    SET_CAMERA_CALIB_STATUS(FLSurndCamrCalSts, CAMERA_SOURCE_LEFT_FRONT);
    SET_CAMERA_CALIB_STATUS(RLSurndCamrCalSts, CAMERA_SOURCE_LEFT_REAR);
    SET_CAMERA_CALIB_STATUS(RrSurndCamrCalSts, CAMERA_SOURCE_REAR_MID);
    SET_CAMERA_CALIB_STATUS(FRSurndCamrCalSts, CAMERA_SOURCE_RIGHT_FRONT);
    SET_CAMERA_CALIB_STATUS(RrRSurndCamrCalSts, CAMERA_SOURCE_RIGHT_REAR);
    SET_CAMERA_CALIB_STATUS(FrtPnrmCamrCalSts, CAMERA_SOURCE_FRONT_FISHEYE);
    SET_CAMERA_CALIB_STATUS(LPnrmCamrCalSts, CAMERA_SOURCE_LEFT_FISHEYE);
    SET_CAMERA_CALIB_STATUS(RPnrmCamrCalSts, CAMERA_SOURCE_RIGHT_FISHEYE);
    SET_CAMERA_CALIB_STATUS(RrPnrmCamrCalSts, CAMERA_SOURCE_REAR_FISHEYE);
    MFF_LOG_DEBUG("SetCameraStatusToCan : FrtSurndCamr1CalSts %d, FrtSurndCamr2CalSts %d, \
                FLSurndCamrCalSts %d, RLSurndCamrCalSts %d,RrSurndCamrCalSts %d, FRSurndCamrCalSts %d,\
                RrRSurndCamrCalSts %d, FrtPnrmCamrCalSts %d,LPnrmCamrCalSts %d, RPnrmCamrCalSts %d,\
                RrPnrmCamrCalSts %d;",
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.FrtSurndCamr1CalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.FrtSurndCamr2CalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.FLSurndCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.RLSurndCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.RrSurndCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.FRSurndCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.RrRSurndCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.FrtPnrmCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.LPnrmCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.RPnrmCamrCalSts,
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info.RrPnrmCamrCalSts);
}
void SetParkingOutSigToSysM(){
    static bool b_isParkinSuccess = false;
    static bool b_isParkingVehMoved = false;
    static bool b_isSearchingoutBtnEnable = false;
    static bool b_isParkOutBtnEnable = false;
    static bool b_isCppNodeReady = false;
    //searchingout light enable flag
    if(static_cast<bool>(CM(IsSearchingOutBtnEnabled)()) != b_isSearchingoutBtnEnable){
        b_isSearchingoutBtnEnable = static_cast<bool>(CM(IsSearchingOutBtnEnabled)());
        if(b_isSearchingoutBtnEnable){
            SetBits(1, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
        else{
            SetBits(1, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
    }

    //parking success and save env flag
    if(MREG_VAL_GET(save_env_info_response) != b_isParkinSuccess){
        b_isParkinSuccess = MREG_VAL_GET(save_env_info_response);
        if(b_isParkinSuccess){
            SetBits(0, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            MREG_VAL_SET(rewrite_case, 1);
        }
        else{
             SetBits(0, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            MREG_VAL_SET(rewrite_case, 2);
        }
    }

    //begin parkout light enable flag
    if(static_cast<bool>(CM(IsParkingOutStartAproved)()) != b_isParkOutBtnEnable){
        b_isParkOutBtnEnable = static_cast<bool>(CM(IsParkingOutStartAproved)());
        if(b_isParkOutBtnEnable){
            SetBits(2, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
        else{
            SetBits(2, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
    }
    //cppnodeready flag use od/ld is not timeout instead
    if(static_cast<bool>(CM(IsPlanningNodeReady)()) != b_isCppNodeReady){
        b_isCppNodeReady = static_cast<bool>(CM(IsPlanningNodeReady)());
        if(b_isCppNodeReady){
            SetBits(3, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
        else{
            SetBits(3, 0b00, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            SetBits(1, 0b00, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
    }
    //when vehicle is moved after save env, rewrite save file flag
    if(static_cast<bool>(CM(IsParkingVehMoved)()) != b_isParkingVehMoved){
        b_isParkingVehMoved = static_cast<bool>(CM(IsParkingVehMoved)());
        if(b_isParkingVehMoved){
            MREG_VAL_SET(save_env_info_response, false);
        }
    }
}

void CheckModulesReady(const node_status::NodeType& module, const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    auto &module_ready = MREG_VAL_GET(rpa_modules_ready)[module];
    bool module_heartbeat = false;
    MFF_FOR_START (auto& node : data->nodes_status) {
        auto node_status = static_cast<node_status::Status>(node.status);
        MFF_LOG_DEBUG("Received module(%d), status(%d), detail_status(%d), message(%s)",
                static_cast<int>(module), node.status, node.detail_status, node.message.c_str());
         if(node_status == node_status::Status::RUNNING){
            module_heartbeat = true;
        }
        MFF_FOR_END
    }
    if(!module_ready){
        module_ready = module_heartbeat;
    }
}

void SendMainFuncManagerToSysM() {
    static uint8_t suggest_id_count = 0;
    if (MREG_VAL_GET(suggested_parking_slot_id) > 0) {
        if (suggest_id_count < 3) {
            suggest_id_count++;
        }
    } else {
        suggest_id_count = 0;
    }

    static bool b_isParkinSuccess = false;
    static bool b_isParkingVehMoved = false;
    static bool b_isSearchingoutBtnEnable = false;
    static bool b_isParkOutBtnEnable = false;
    static bool b_isCppNodeReady = false;
    if(MREG_VAL_GET(init_save_env_status) == 1 &&
            (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 > 0.5)){
                MREG_VAL_GET(init_save_env_status) = 0;
                MREG_VAL_SET(rewrite_case, 2);
                MFF_LOG_INFO("reset init_save_env_status");
    }
    static bool b_send_extreme_drive_flag = false;


    if(MREG_VAL_GET(send_extreme_reset_flag) == true  &&
        MREG_VAL_GET(get_egomotion_response_flag) == true &&
        MREG_VAL_GET(get_vision_perception_response_flag) == true){
            MREG_VAL_SET(send_extreme_reset_flag, false);
            MFF_LOG_INFO("[extrem drive]: get all response");
    }

    if(b_send_extreme_drive_flag != MREG_VAL_GET(send_extreme_reset_flag)){
        if(MREG_VAL_GET(send_extreme_reset_flag)){
            SetBits(0, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
        }else{
            SetBits(0, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
        }
        b_send_extreme_drive_flag = MREG_VAL_GET(send_extreme_reset_flag);
    }

    //parking success and save env flag
    if(static_cast<bool>(CM(IsAPAParkingOutAvailable)()) != b_isParkinSuccess){
        b_isParkinSuccess = static_cast<bool>(CM(IsAPAParkingOutAvailable)());
        if(b_isParkinSuccess){
            SetBits(0, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            MREG_VAL_SET(rewrite_case, 1);
        }
        else{
             SetBits(0, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            MREG_VAL_SET(rewrite_case, 2);
        }
    }

    //begin parkout light enable flag
    if(static_cast<bool>(CM(IsParkingOutStartAproved)()) != b_isParkOutBtnEnable){
        b_isParkOutBtnEnable = static_cast<bool>(CM(IsParkingOutStartAproved)());
        if(b_isParkOutBtnEnable){
            SetBits(2, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
        else{
            SetBits(2, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
    }
    //cppnodeready flag use od/ld is not timeout instead
    if(static_cast<bool>(CM(ODStatusOK)()) != b_isCppNodeReady){
        b_isCppNodeReady = static_cast<bool>(CM(ODStatusOK)());
        if(b_isCppNodeReady){
            SetBits(3, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
        else{
            SetBits(3, 0b00, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            SetBits(1, 0b00, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        }
    }

    if(CM(IsApaModeRpaInOnly)()){
            SetBits(0, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[5]));
    }else if(CM(IsApaModeAvpIn)()){
            SetBits(0, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[5]));
    }else{
            SetBits(0, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[5]));
    }

    if(CM(IsEPASlopeOverLimit)()){
        SetBits(0, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[26]));
    }else{
        SetBits(0, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[26]));
    }

    /*
    //when vehicle is moved after save env, rewrite save file flag
    if((CM(IsParkingVehMoved)() || (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1
            && !CM(IsGearParkApplied)()) )&&  MREG_VAL_GET(save_env_info_response)){
        MREG_VAL_SET(save_env_info_response, false);
    }
    */

    auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    if (!CM(IsLpnpParkingModeNone)()){
        ai_parking_state = MREG_VALMEM_GET(lpnp_report, lpnp_parking_state);
    }

    // static const std::map<uint8_t, uint8_t> cruising_apa_state_map =
    // {{static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN), static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM)},
    //  {static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING), static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)},
    //  {static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND), static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND)},
    //  {static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE), static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)},
    //  {static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_58_LVP_COMPLETE), static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING)}};

    // if (CM(IsLpnpParkingModeCruising)()){
    //     ai_parking_state = MREG_VALMEM_GET(lpnp_report, lpnp_parking_state);
    //     if(cruising_apa_state_map.find(ai_parking_state)  != cruising_apa_state_map.end()){
    //         ai_parking_state = cruising_apa_state_map.at(ai_parking_state);
    //     }
    // }
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PrkingFucStsRpt, ai_parking_state);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, ParkingDetailSts,
                    (suggest_id_count >= 3) ? 1 : 0);
    //reserved[9]：单次D档累计行驶距离
    MREG_VALMEM_SET(
        MFF_RTE_SystemManagerResponse_Internal, reserved[9],
        (int)(MREG_VAL_GET(pose_info).current_odometry - MREG_VAL_GET(gear_d_start_odometry)));

    MREG_VALMEM_SET(
        MFF_RTE_SystemManagerResponse_Internal, reserved[17], static_cast<bool>(CM(IsInWadeMode)()));
    MREG_VALMEM_SET(
        MFF_RTE_SystemManagerResponse_Internal, reserved[18], static_cast<bool>(CM(IsInTraceMode)()));
    MFF_LOG_DEBUG("reserved[17] %d, reserved[18] %d", MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[17]), MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[18]));

    if(MREG_VALMEM_GET(mff_config, lpnp_enable) &&
        MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp) && CM(IsUnderGround)()){
        MREG_VALMEM_SET(
            MFF_RTE_SystemManagerResponse_Internal, reserved[4], 1);
    }else{
        MREG_VALMEM_SET(
            MFF_RTE_SystemManagerResponse_Internal, reserved[4], 0);
    }

    MREG_PUBLISH(MFF_RTE_SystemManagerResponse_Internal, MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal));
}

void CalculateAPAIntelligentDrivingTripReport(){
    //LPNP 
    if ((MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_15_REMEMBER_PARKING_OUT)) ||
        (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING))){
        if (MREG_VALMEM_GET(apa_trip_report, IsLpnpActived) == true){
            MREG_VALMEM_GET(apa_trip_report, num_lpnp_used)++;
        }
        MREG_VALMEM_GET(apa_trip_report, IsLpnpActived) = false;
        MREG_VALMEM_GET(apa_trip_report, IsUnderGround) = false;
    }else{
        if (!CM(IsUnderGround)()){
            MREG_VALMEM_GET(apa_trip_report, IsUnderGround) = true;
        }
        if (MREG_VALMEM_GET(apa_trip_report, IsUnderGround) == true && CM(IsUnderGround)())
        {
            MREG_VALMEM_GET(apa_trip_report, IsLpnpActived) = true;
        } 
    }
    //lpnp巡航泊出用时
    if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_15_REMEMBER_PARKING_OUT)){
        if (MREG_VALMEM_GET(apa_trip_report, IsLpnpParkingOutTime) == true){

            MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_start_time) = NOW_S;
            MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_start_odometry) = MREG_VAL_GET(pose_info).current_odometry; 
        }
        MREG_VALMEM_GET(apa_trip_report, IsLpnpParkingOutTime) = false;
        MREG_VALMEM_GET(apa_trip_report, IsParkingOut) = true;
    }else{
        MREG_VALMEM_GET(apa_trip_report, IsLpnpParkingOutTime) = true;
    }
    //lpnp代客泊车用时
    if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING)){
        if (MREG_VALMEM_GET(apa_trip_report, IsLpnpCruisingTime) == true){
            //泊出用时
            if (MREG_VALMEM_GET(apa_trip_report, IsParkingOut) == true){
                MREG_VALMEM_GET(apa_trip_report, IsParkingOut) = false;
                MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_end_time) = NOW_S;
                MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_end_odometry) = MREG_VAL_GET(pose_info).current_odometry;
                //本次泊出时长
                MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_cur_time) = MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_end_time) - MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_start_time);
                //总泊出时长
                MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time) = MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time) + MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_cur_time);
                //本次泊出距离
                MREG_VALMEM_GET(apa_trip_report, cur_prkout_odometry) = MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_end_odometry) - MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_start_odometry);
                //总泊出距离
                MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry) = MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry) + MREG_VALMEM_GET(apa_trip_report, cur_prkout_odometry);
            }
            
            MREG_VALMEM_GET(apa_trip_report, lpnp_prk_start_time) = NOW_S;
            MREG_VALMEM_GET(apa_trip_report, lpnp_start_odometry) = MREG_VAL_GET(pose_info).current_odometry; 
        }
        MREG_VALMEM_GET(apa_trip_report, IsLpnpCruisingTime) = false;
    }else{
        MREG_VALMEM_GET(apa_trip_report, IsLpnpCruisingTime) = true;
        if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING)){
            MREG_VALMEM_GET(apa_trip_report, IsRpaParkingIn) = true;
        }
        if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING) ||
            MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN)){
            MREG_VALMEM_GET(apa_trip_report, IsRpaPausedToParkingIn) = true;
        }
        if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND)){
            MREG_VALMEM_GET(apa_trip_report, IsAppPausedToParkingIn) = true;
        }
    }

    
    if (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_58_LVP_COMPLETE) ||
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE) ||
        (MREG_VALMEM_GET(apa_trip_report, IsRpaParkingIn) == true &&
         MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)) ||
        (MREG_VALMEM_GET(apa_trip_report, IsRpaPausedToParkingIn) == true &&
         MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP)) ||
        (MREG_VALMEM_GET(apa_trip_report, IsAppPausedToParkingIn) == true &&
         MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP)) ){
        
        if (MREG_VALMEM_GET(apa_trip_report, IsLpnpFinished) == true){
            MREG_VALMEM_GET(apa_trip_report, lpnp_end_odometry) = MREG_VAL_GET(pose_info).current_odometry;
            //本次巡航距离
            MREG_VALMEM_GET(apa_trip_report, cur_odometry) = MREG_VALMEM_GET(apa_trip_report, lpnp_end_odometry) - MREG_VALMEM_GET(apa_trip_report, lpnp_start_odometry);
            //总巡航距离
            MREG_VALMEM_GET(apa_trip_report, total_odometry) = MREG_VALMEM_GET(apa_trip_report, total_odometry) + MREG_VALMEM_GET(apa_trip_report, cur_odometry);

            MREG_VALMEM_GET(apa_trip_report, lpnp_prk_end_time) = NOW_S;
            //本次巡航时长
            MREG_VALMEM_GET(apa_trip_report, lpnp_prk_cur_time) = MREG_VALMEM_GET(apa_trip_report, lpnp_prk_end_time) - MREG_VALMEM_GET(apa_trip_report, lpnp_prk_start_time);
            //总时长
            MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time) = MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time) + MREG_VALMEM_GET(apa_trip_report, lpnp_prk_cur_time);
        }
        MREG_VALMEM_GET(apa_trip_report, IsLpnpFinished) = false;
        MREG_VALMEM_GET(apa_trip_report, IsRpaParkingIn) = false;
        MREG_VALMEM_GET(apa_trip_report, IsRpaPausedToParkingIn) = false;
        MREG_VALMEM_GET(apa_trip_report, IsAppPausedToParkingIn) = false;
    }else{
        MREG_VALMEM_GET(apa_trip_report, IsLpnpFinished) = true;
    }
    //泊车次数
    if (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING) && 
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) &&
        ((int)MREG_VALMEM_GET(parking_report, apa_mode) == 1 || (int)MREG_VALMEM_GET(parking_report, apa_mode) == 3 || 
            (int)MREG_VALMEM_GET(parking_report, apa_mode) == 7)){
        if (MREG_VALMEM_GET(apa_trip_report, IsAPAParkingFinish) == true){
            MREG_VALMEM_GET(apa_trip_report, apa_prk_num)++;
            MREG_VALMEM_GET(apa_trip_report, apa_prk_end_time) = NOW_S;
            MREG_VALMEM_GET(apa_trip_report, end_odometry) = MREG_VAL_GET(pose_info).current_odometry;
            //单次泊车时长
            MREG_VALMEM_GET(apa_trip_report, apa_prk_cur_time) = MREG_VALMEM_GET(apa_trip_report, apa_prk_end_time) - MREG_VALMEM_GET(apa_trip_report, apa_prk_start_time);
            //总泊车时长
            MREG_VALMEM_GET(apa_trip_report, apa_prk_total_time) = MREG_VALMEM_GET(apa_trip_report, apa_prk_total_time) + MREG_VALMEM_GET(apa_trip_report, apa_prk_cur_time);
            //平均泊车时长
            MREG_VALMEM_GET(apa_trip_report, apa_prk_time) = std::round((MREG_VALMEM_GET(apa_trip_report, apa_prk_total_time) / MREG_VALMEM_GET(apa_trip_report, apa_prk_num))*10)/10.0;
            //总揉库次数
            MREG_VALMEM_GET(apa_trip_report, gear_switch_totalTime) = MREG_VALMEM_GET(apa_trip_report, gear_switch_totalTime) + MREG_VALMEM_GET(apa_trip_report, gear_switch_time);
            //平均揉库次数
            MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime) = std::round(((static_cast<float>(MREG_VALMEM_GET(apa_trip_report, gear_switch_totalTime)))/MREG_VALMEM_GET(apa_trip_report, apa_prk_num))*10)/10.0;
            
            //单次泊车速度
            MREG_VALMEM_GET(apa_trip_report, apa_prk_speed) = (MREG_VALMEM_GET(apa_trip_report, end_odometry) - MREG_VALMEM_GET(apa_trip_report, start_odometry))/ MREG_VALMEM_GET(apa_trip_report, apa_prk_cur_time);
            //单次泊车距离
            MREG_VALMEM_GET(apa_trip_report, apa_odometry) = MREG_VALMEM_GET(apa_trip_report, end_odometry) - MREG_VALMEM_GET(apa_trip_report, start_odometry);
            //总泊车距离 total_apa_odometry
            MREG_VALMEM_GET(apa_trip_report, total_apa_odometry) = MREG_VALMEM_GET(apa_trip_report, total_apa_odometry) + MREG_VALMEM_GET(apa_trip_report, apa_odometry);
            //平均泊车速度
            MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed) = std::round((MREG_VALMEM_GET(apa_trip_report, total_apa_odometry)/MREG_VALMEM_GET(apa_trip_report, apa_prk_total_time))*10)/10.0;
            MFF_LOG_INFO("%s  ParkingSum is %hu,IGParkingTime is %f,IGParkingSpd is %f,IGParkingNums is %.1f,gear_switch_totalTime:%d", 
                __FUNCTION__,MREG_VALMEM_GET(apa_trip_report, apa_prk_num),MREG_VALMEM_GET(apa_trip_report, apa_prk_time),
                MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed)*3.6,MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime),
                MREG_VALMEM_GET(apa_trip_report, gear_switch_totalTime));
            
        }
        MREG_VALMEM_GET(apa_trip_report, IsAPAParkingFinish) = false;
    }else{
        MREG_VALMEM_GET(apa_trip_report, IsAPAParkingFinish) = true;
    }
    
    if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM)) ||
        (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP))){

        MREG_VALMEM_GET(apa_trip_report, IsAPAParkingTiming) = true;
        if (MREG_VALMEM_GET(apa_trip_report, IsAPAParking) == true){

            MREG_VALMEM_GET(apa_trip_report, apa_prk_start_time) = NOW_S;
            MREG_VALMEM_GET(apa_trip_report, start_odometry) = MREG_VAL_GET(pose_info).current_odometry; // 单位m   
        }
        MREG_VALMEM_GET(apa_trip_report, IsAPAParking) = false;
        //MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE
        
        if (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE){
            MREG_VALMEM_GET(apa_trip_report, dCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        if (MREG_VALMEM_GET(apa_trip_report, dCurrentGear) == 4 && MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE){
            MREG_VALMEM_GET(apa_trip_report, gear_switch_time)++;
            MREG_VALMEM_GET(apa_trip_report, dCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        if (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE){
            MREG_VALMEM_GET(apa_trip_report, rCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        if (MREG_VALMEM_GET(apa_trip_report, rCurrentGear) == 2 && MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE){
            MREG_VALMEM_GET(apa_trip_report, gear_switch_time)++;
            MREG_VALMEM_GET(apa_trip_report, rCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        
    }else{
        MREG_VALMEM_GET(apa_trip_report, rCurrentGear) = 0;
        MREG_VALMEM_GET(apa_trip_report, dCurrentGear) = 0;
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)) ||
            (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP)) ||
            (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP))){

            MREG_VALMEM_GET(apa_trip_report, IsAPAParking) = false;
        }else{
            MREG_VALMEM_GET(apa_trip_report, IsAPAParking) = true;
        }
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY))){
            MREG_VALMEM_GET(apa_trip_report, gear_switch_time) = 0;
        }    
    }
    // MFF_LOG_INFO("%s ParkingSum is %hu,IGParkingTime is %f,IGParkingSpd is %f,IGParkingNums is %.1f,lpnpTime is %lu,lpnpDistance is %u,lpnp_num_used is %d,parkoutTime is %lu,parkoutDistance is %u", 
    //     __FUNCTION__,MREG_VALMEM_GET(apa_trip_report, apa_prk_num),MREG_VALMEM_GET(apa_trip_report, apa_prk_time),
    //     MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed)*3.6,MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime),
    //     MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time),MREG_VALMEM_GET(apa_trip_report, total_odometry),MREG_VALMEM_GET(apa_trip_report, num_lpnp_used),
    //     MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time),MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry));
    
}

constexpr double kMathEpsilon = 1e-10;
void CalculateADIntelligentDrivingTripReport(){
    static uint64_t coolLastTimestamp = NOW_S;

    // if(NOW_S - coolLastTimestamp < 1){
    //     MFF_LOG_INFO("AD trip_report cool %f", NOW_S - coolLastTimestamp);
    //     return; // cool time 6s.
    // }
    
    const auto& curOdo = MREG_VAL_GET(pose_info).current_odometry; //m
    if( MREG_VALMEM_GET(ad_trip_report, mileage)  < kMathEpsilon) {
        MREG_VALMEM_GET(ad_trip_report, mileage) = curOdo;
    }

    double dist = curOdo - MREG_VALMEM_GET(ad_trip_report, lastOdo);
    if(dist < kMathEpsilon || dist > 5.0) {
        // 150km/h~41.5m/s   100ms:5m
        // MFF_LOG_IF(ERROR, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag, "calc mileage is error, mileage: %f, dist: %f, cur: %f, last: %f", MREG_VALMEM_GET(ad_trip_report, mileage), dist, curOdo, MREG_VALMEM_GET(ad_trip_report, lastOdo))
        return;
    }
    MREG_VALMEM_GET(ad_trip_report, lastOdo) = curOdo;

    MREG_VALMEM_GET(ad_trip_report, mileage) += dist;
    
    if(CM(IsCPStatus)()) {
        MREG_VALMEM_GET(ad_trip_report, mileageCP) += dist;
        MREG_VALMEM_GET(ad_trip_report, mileageCPAndUNP) += dist;
         
        auto& infoCP = MREG_VAL_GET(cp_apa_planning_info);

        if(infoCP.lane_change_status == 4)
        {
            if(MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherCP)) {
                MREG_VALMEM_GET(ad_trip_report, numChangeLanes)++;
                MFF_LOG_INFO("AD trip_report one cp numChangeLanes: %u, Id: %lu ",MREG_VALMEM_GET(ad_trip_report, numChangeLanes), MREG_VALMEM_GET(ad_trip_report, id));
            } 
            MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherCP) = false;
        } else {
            MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherCP) = true;
        }

        auto laneBorrowwarningT = infoCP.lane_borrow_warning_type;

        if(infoCP.barrier_id_list.size() > 0) {  
            if(MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowWarningTypeCP) != laneBorrowwarningT && 
                       (1 == laneBorrowwarningT || 2 == laneBorrowwarningT)) {
               MREG_VALMEM_GET(ad_trip_report, numAvoids)++;
               MFF_LOG_INFO("AD trip_report one cp numAvoids: %u, Id: %lu ",MREG_VALMEM_GET(ad_trip_report, numAvoids), MREG_VALMEM_GET(ad_trip_report, id));
            }

            MREG_VALMEM_GET(ad_trip_report, lastNudgeAgentListIsZeroCP) = false;

        } else {
            MREG_VALMEM_GET(ad_trip_report, lastNudgeAgentListIsZeroCP) = true;
        }
        
        MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowWarningTypeCP) = laneBorrowwarningT;

        auto curTrafficLightWaringT = infoCP.traffic_light_warning_type;
        if (8 == MREG_VALMEM_GET(ad_trip_report, lastTrafficLightInfoWarningTypeCP) && 0 == curTrafficLightWaringT) {
            MREG_VALMEM_GET(ad_trip_report, numCrossings)++;
            MFF_LOG_INFO("AD trip_report one cp numCrossings: %u, Id: %lu ",MREG_VALMEM_GET(ad_trip_report, numCrossings), MREG_VALMEM_GET(ad_trip_report, id));
        }
        MREG_VALMEM_GET(ad_trip_report, lastTrafficLightInfoWarningTypeCP) = curTrafficLightWaringT;

    }

    //  for UNP 
    if(CM(IsUNPStatus)()) {
        MREG_VALMEM_GET(ad_trip_report, mileageUNP) += dist;
        MREG_VALMEM_GET(ad_trip_report, mileageCPAndUNP) += dist;
         
        auto& infoUNP = MREG_VAL_GET(unp_planning_info);
        if(infoUNP.lane_change_status == 4)
        {
            if(MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherUNP)) {
               MREG_VALMEM_GET(ad_trip_report, numChangeLanes)++;
               MFF_LOG_INFO("AD trip_report one np numChangeLanes: %u, Id: %lu ",MREG_VALMEM_GET(ad_trip_report, numChangeLanes), MREG_VALMEM_GET(ad_trip_report, id));
            }

            MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherUNP) = false;
        } else {
            MREG_VALMEM_GET(ad_trip_report, lastLaneChangeInfoStatusIsOtherUNP) = true;
        }

        auto dirt = infoUNP.lane_borrow_direction;
        if(infoUNP.lane_borrow_object_id > 0 && dirt != MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowDirectionUNP)) {
            if(1 == dirt || 2 == dirt) {
                MREG_VALMEM_GET(ad_trip_report, numAvoids)++;
                MFF_LOG_INFO("AD trip_report one np test numAvoids: %u, Id: %lu, cooldelay:%f",MREG_VALMEM_GET(ad_trip_report, numAvoids), MREG_VALMEM_GET(ad_trip_report, id), NOW_S - coolLastTimestamp);
            }

            MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowInfoObjectIdIsZeroUNP) = false;
        } else {
            MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowInfoObjectIdIsZeroUNP) = true;
        }
 
        MREG_VALMEM_GET(ad_trip_report, lastLaneBorrowDirectionUNP) = dirt;

        // for unp numCrossings
        auto curDodgeInfoIsInIntersectionUNP = infoUNP.is_in_intersection;
        if(false == curDodgeInfoIsInIntersectionUNP && true == MREG_VALMEM_GET(ad_trip_report, lastDodgeInfoIsInIntersectionUNP)) {
        // if(MREG_VAL_GET(intersection_info)) {
            MREG_VALMEM_GET(ad_trip_report, numCrossings)++;
            MFF_LOG_INFO("AD trip_report one np numCrossings: %u, Id: %lu ",MREG_VALMEM_GET(ad_trip_report, numCrossings), MREG_VALMEM_GET(ad_trip_report, id));
        }
        MREG_VALMEM_GET(ad_trip_report, lastDodgeInfoIsInIntersectionUNP) = curDodgeInfoIsInIntersectionUNP;

        auto curCollisionRiskObjectsObjectId = 0;
        auto curCollisionRiskObjects = 0;
        static bool lastIsLargeFlag = false;
        bool isLargeFlag = false;

        for(auto i: MREG_VAL_GET(collision_risk_info)){
            if(0 == curCollisionRiskObjectsObjectId && i.object_id > 0){
                curCollisionRiskObjectsObjectId = i.object_id;
            }
            if(0 == curCollisionRiskObjects && i.collision_risk > 0){
               curCollisionRiskObjects = i.collision_risk;
            }
            
            if(curCollisionRiskObjects > 0 && curCollisionRiskObjectsObjectId > 0){
                isLargeFlag = true;
                break;
            }
        }
        
        if(isLargeFlag && false == lastIsLargeFlag && NOW_S - coolLastTimestamp > 6){
            coolLastTimestamp = NOW_S;
            MREG_VALMEM_GET(ad_trip_report, numCutin)++;
            MFF_LOG_INFO("AD trip_report one np numCutin: %u, Id: %lu, cooldelay:%f",MREG_VALMEM_GET(ad_trip_report, numCutin), MREG_VALMEM_GET(ad_trip_report, id), NOW_S - coolLastTimestamp);                 
        }

        lastIsLargeFlag = isLargeFlag;

        MREG_VALMEM_GET(ad_trip_report, lastCollisionRiskObjectsObjectId) = curCollisionRiskObjectsObjectId;
        MREG_VALMEM_GET(ad_trip_report, lastCollisionRiskObjects) = curCollisionRiskObjects;
    }
}

void FillADIntelligentDrivingTripReport(JsonObj& drivingTrip_info, int valid){
    double mileageCPAndUNPPer = 0.0;
    double mileageCPPer =  0.0;
    double mileageUNPPer =  0.0;

    drivingTrip_info.Set("DrivingValidity",valid); // 行车数据有效性 [0无效；1有效]

    drivingTrip_info.Set("Mileage", MREG_VALMEM_GET(ad_trip_report, mileage)/1000); //总计行驶里程 [km]
    drivingTrip_info.Set("ACC_Pilot_NOAMileage", MREG_VALMEM_GET(ad_trip_report, mileageCPAndUNP)/1000); // [float] s_npcp, //IMAD里程 [km]
    drivingTrip_info.Set("ACC_PilotMileage", MREG_VALMEM_GET(ad_trip_report, mileageCP)/1000);           // [float] s_cp, //驾驶辅助里程 [km]
    drivingTrip_info.Set("NOAMileage", MREG_VALMEM_GET(ad_trip_report, mileageUNP)/1000);                // [float] s_np, //领航辅助里程 [km]

    double mileage = MREG_VALMEM_GET(ad_trip_report, mileage);
    mileageCPAndUNPPer = mileage ? MREG_VALMEM_GET(ad_trip_report, mileageCPAndUNP) / mileage : 0.0;
    mileageCPPer = mileage ? MREG_VALMEM_GET(ad_trip_report, mileageCP) / mileage : 0.0;
    mileageUNPPer = mileage ? MREG_VALMEM_GET(ad_trip_report, mileageUNP) / mileage : 0.0;
    drivingTrip_info.Set("ACC_Pilot_NOAMileagePer", mileageCPAndUNPPer); // [uint8] C, //IMAD里程占比 [%]
    drivingTrip_info.Set("ACC_PilotMileagePer", mileageCPPer);           // [uint8] E, //驾驶辅助里程占比 [%]
    drivingTrip_info.Set("NOAMileagePer", mileageUNPPer);                // [uint8] G, //领航辅助里程占比 [%]

    drivingTrip_info.Set("ChangeLanes", MREG_VALMEM_GET(ad_trip_report, numChangeLanes));
    drivingTrip_info.Set("Avoids", MREG_VALMEM_GET(ad_trip_report, numAvoids));
    drivingTrip_info.Set("Crossings", MREG_VALMEM_GET(ad_trip_report, numCrossings));
    drivingTrip_info.Set("CutIns", MREG_VALMEM_GET(ad_trip_report, numCutin));
}

void SendAPAIntelligentDrivingTripReport() {
    bool flagDurTimeSend = false;
    static uint64_t count_id = 0;
    static uint64_t startTimestamp = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

    CalculateAPAIntelligentDrivingTripReport();
    CalculateADIntelligentDrivingTripReport();
    
    //发送时机
    //非人驾模式切换到人驾模式时IsManualDrivingMode
    if (!CM(IsInManualDrivingMode)()){
        MREG_VALMEM_GET(apa_trip_report, IsManualDrivingMode) = true;
    }
    if (MREG_VALMEM_GET(apa_trip_report, IsManualDrivingMode) == true && CM(IsInManualDrivingMode)()){
        MREG_VALMEM_GET(apa_trip_report, IsDrivingModeSwitch) = true;
    }
    //人驾模式下（AIParkngSts = 0x0/0x2D/0xB/0x36）非P档切到P档时
    if (CM(IsInManualDrivingMode)()){
        if (!CM(IsGearParkApplied)()){
            MREG_VALMEM_GET(apa_trip_report, ParkingCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        if (MREG_VALMEM_GET(apa_trip_report, ParkingCurrentGear) != 1 && MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::PARK){
            MREG_VALMEM_GET(apa_trip_report, IsGearSwitch) = true;
            MREG_VALMEM_GET(apa_trip_report, ParkingCurrentGear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        }
        MREG_VALMEM_GET(apa_trip_report, IsManualDrivingMode) = false;
    }
    //60s发送一次
    // if (flagDurTimeSend){
    //     MREG_VALMEM_GET(apa_trip_report, IsDurTime) = true;
    // }
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj drivingTrip_info{doc};
    if ((MREG_VAL_GET(IMADAutoDrvData_switch) == true && (MREG_VALMEM_GET(apa_trip_report, IsGearSwitch) == true ||
        MREG_VALMEM_GET(apa_trip_report, IsDrivingModeSwitch) == true ))){
        if(MREG_VALMEM_GET(apa_trip_report, sendDataCount) < 1){
            count_id++;
        }
        if(MREG_VALMEM_GET(apa_trip_report, sendDataCount) < 3){
            drivingTrip_info.Set("ParkingValidity",1);
            drivingTrip_info.Set("ParkingSum",MREG_VALMEM_GET(apa_trip_report, apa_prk_num));
            drivingTrip_info.Set("IGParkingTime",MREG_VALMEM_GET(apa_trip_report, apa_prk_time));
            drivingTrip_info.Set("IGParkingSpd",MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed)*3.6);
            drivingTrip_info.Set("IGParkingNums",MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime));
            drivingTrip_info.Set("AVPSum",MREG_VALMEM_GET(apa_trip_report, num_lpnp_used));
            drivingTrip_info.Set("AVPMileage",MREG_VALMEM_GET(apa_trip_report, total_odometry)+MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry));
            drivingTrip_info.Set("AVPTime",MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time)+ MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time));

            // for autonomous Driving Trip Report.
            drivingTrip_info.Set("start_time", startTimestamp);
            drivingTrip_info.Set("Id",count_id);

            FillADIntelligentDrivingTripReport(drivingTrip_info, 1);

            // MFF_LOG_INFO("Send APA IntelligentDrivingTripReport data to soa!");
        }
        else{
            MREG_VALMEM_GET(apa_trip_report, IsDrivingModeSwitch) = false;
            MREG_VALMEM_GET(apa_trip_report, IsGearSwitch) = false;
            MREG_VALMEM_GET(apa_trip_report, IsDurTime) = false;
            drivingTrip_info.Set("ParkingValidity",0);
            drivingTrip_info.Set("ParkingSum",MREG_VALMEM_GET(apa_trip_report, apa_prk_num));
            drivingTrip_info.Set("IGParkingTime",MREG_VALMEM_GET(apa_trip_report, apa_prk_time));
            drivingTrip_info.Set("IGParkingSpd",MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed)*3.6);
            drivingTrip_info.Set("IGParkingNums",MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime));
            drivingTrip_info.Set("AVPSum",MREG_VALMEM_GET(apa_trip_report, num_lpnp_used));
            drivingTrip_info.Set("AVPMileage",MREG_VALMEM_GET(apa_trip_report, total_odometry)+MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry));
            drivingTrip_info.Set("AVPTime",MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time)+ MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time));

            drivingTrip_info.Set("start_time", startTimestamp);
            drivingTrip_info.Set("Id",count_id);
            FillADIntelligentDrivingTripReport(drivingTrip_info, 0);
            // MFF_LOG_INFO("clean APA IntelligentDrivingTripReport data to soa!");
        }
        
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.reserved3_drive_string = drivingTrip_info.Dump();
        MREG_VALMEM_GET(apa_trip_report, sendDataCount)++;
    }else{
        drivingTrip_info.Set("ParkingValidity",0);
        drivingTrip_info.Set("ParkingSum",MREG_VALMEM_GET(apa_trip_report, apa_prk_num));
        drivingTrip_info.Set("IGParkingTime",MREG_VALMEM_GET(apa_trip_report, apa_prk_time));
        drivingTrip_info.Set("IGParkingSpd",MREG_VALMEM_GET(apa_trip_report, apa_prk_averspeed)*3.6);
        drivingTrip_info.Set("IGParkingNums",MREG_VALMEM_GET(apa_trip_report, gear_switch_avertime));
        drivingTrip_info.Set("AVPSum",MREG_VALMEM_GET(apa_trip_report, num_lpnp_used));
        drivingTrip_info.Set("AVPMileage",MREG_VALMEM_GET(apa_trip_report, total_odometry)+MREG_VALMEM_GET(apa_trip_report, total_prkout_odometry));
        drivingTrip_info.Set("AVPTime",MREG_VALMEM_GET(apa_trip_report, lpnp_prk_time)+ MREG_VALMEM_GET(apa_trip_report, lpnp_prkout_time));

        drivingTrip_info.Set("start_time", startTimestamp);
        drivingTrip_info.Set("Id",count_id);
        FillADIntelligentDrivingTripReport(drivingTrip_info, 0);
        // MFF_LOG_INFO("clena IntelligentDrivingTripReport data to soa!");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.reserved3_drive_string = drivingTrip_info.Dump();
        MREG_VALMEM_GET(apa_trip_report, sendDataCount) = 0;
    }
    
}

void SendCERequest() {

    // static uint8_t reset_flag_result = 0;
    // uint8_t reset_flag_check = MREG_VAL_GET(MFF_CE_Request).reset_flag;
    // if(reset_flag_result != reset_flag_check){
    //     reset_flag_result = reset_flag_check;
    //     MFF_LOG_INFO("%s send reset flag is %d", __FUNCTION__,
    //                  MREG_VAL_GET(MFF_CE_Request).reset_flag);
    // }
    // MREG_PUBLISH(MFF_CE_Request, MREG_VAL_GET(MFF_CE_Request));
}

void SendCalMFFToAdapter() {
    // MFF_LOG_DEBUG("SendCalMFFToAdapter, data CAL_Reserved1_Fct %f, CAL_Reserved2_Fct %f, CAL_Reserved3_Fct %f", MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved1_Fct, MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved2_Fct, MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved3_Fct);
    MREG_PUBLISH(MFF_RTE_CalMFFToAdapte_Internal, MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal));
}

void SendFuncTMToCan() {

    auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    auto ai_parking_warning = MREG_VALMEM_GET(apa_report, ai_parking_warning);

    if (!CM(IsLpnpParkingModeNone)()){
        ai_parking_state = MREG_VALMEM_GET(lpnp_report, lpnp_parking_state);
        ai_parking_warning = MREG_VALMEM_GET(lpnp_report, lpnp_parking_warning);
    }


    bool is_no_infomation =
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_3_SUMMON_DISABLE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_4_SUMMON_JUDGING) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_31_OTHER_FUNCTION_CONFLICTG) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_33_AVPMAP_LOADING) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_46_SVP_STANDBY) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_53_LVP_STANDBY) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_58_LVP_COMPLETE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_68_AVP_PARKOUT_PREACTIVE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_92_NSP_CONFIRMING) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_65_SVP_FAILURE) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning) ||
         ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming));

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, view_info.KeepPTRdyReq, is_no_infomation ? 0 : 1);

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AIParkngDsp, ai_parking_warning);

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIParkngSts, ai_parking_state);

    // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
    //                     MREG_VAL_GET(cruise_time_distance) + 1);

    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({0, 0xFF});
    if(MREG_VALMEM_GET(mpilot_report, hmi_warning) > 0){
        MREG_VALMEM_GET(mpilot_report, functioning_warning)
            .push_back({MREG_VALMEM_GET(mpilot_report, hmi_warning),
                        MSG_PRIOR.at(MREG_VALMEM_GET(mpilot_report, hmi_warning))});
    }
    std::sort(MREG_VALMEM_GET(mpilot_report, functioning_warning).begin(),
              MREG_VALMEM_GET(mpilot_report, functioning_warning).end(),
              [](const std::pair<uint8_t, uint8_t>& a, const std::pair<uint8_t, uint8_t>& b) {
                  return a.second < b.second;
              });
    
    static double AIPilotMsgIndcrTimer = 0;
    static uint8_t Cur_AIPilotMsgIndcr = 0;
    static uint8_t AIPilotMsgIndcrFlag = 0;
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr,
                    MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first);
    if(Cur_AIPilotMsgIndcr != MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first 
       && AIPilotMsgIndcrFlag == 0){
        AIPilotMsgIndcrTimer = MREG_VAL_GET(current_timestamp_ms);
        Cur_AIPilotMsgIndcr = MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first;
        AIPilotMsgIndcrFlag = 1; 
        MFF_LOG_INFO("update AIPilotMsgIndcrFlag");                                                                                                                                                                                                                                                    
    } 
    if(MREG_VAL_GET(current_timestamp_ms) - AIPilotMsgIndcrTimer < 300){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr,
                    Cur_AIPilotMsgIndcr);
        MFF_LOG_INFO("send Cur_AIPilotMsgIndcr %d",Cur_AIPilotMsgIndcr);
    } else {
        AIPilotMsgIndcrFlag = 0;
    }
    

    static double AIPiloTIntervQuit_HMI_Timer = 0;
    static uint8_t Cur_AIPiloTIntervQuit_HMI = 0;
    static uint8_t AIPiloTIntervQuit_HMI_Flag = 0;
    
    if(Cur_AIPiloTIntervQuit_HMI != MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI) 
       && AIPiloTIntervQuit_HMI_Flag == 0){
        AIPiloTIntervQuit_HMI_Timer = MREG_VAL_GET(current_timestamp_ms);
        Cur_AIPiloTIntervQuit_HMI = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI);
        AIPiloTIntervQuit_HMI_Flag = 1;
        MFF_LOG_INFO("update AIPiloTIntervQuit_HMI_Flag");                                                                                                                                                                                                                                                     
    } 
    if(MREG_VAL_GET(current_timestamp_ms) - AIPiloTIntervQuit_HMI_Timer < 300){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI,Cur_AIPiloTIntervQuit_HMI);
        MFF_LOG_INFO("send Cur_AIPiloTIntervQuit_HMI %d",MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI));
    } else {
        AIPiloTIntervQuit_HMI_Flag = 0;
    }
    

    static double CAMsgIndcr_HMI_Timer = 0;
    static uint8_t Cur_CAMsgIndcr = 0;
    static uint8_t CAMsgIndcr_Flag = 0;

    if(Cur_CAMsgIndcr != MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr) 
       && CAMsgIndcr_Flag == 0){
        CAMsgIndcr_HMI_Timer = MREG_VAL_GET(current_timestamp_ms);
        Cur_CAMsgIndcr = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr);
        CAMsgIndcr_Flag = 1;
        MFF_LOG_INFO("update CAMsgIndcr_Flag");                                                                                                                                                                                                                                                     
    } 

    if(MREG_VAL_GET(current_timestamp_ms) - CAMsgIndcr_HMI_Timer < 300){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr,Cur_CAMsgIndcr);
        MFF_LOG_INFO("send Cur_CAMsgIndcr %d",MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr));
    } else {
         CAMsgIndcr_Flag = 0;
    }
    
    
    // if lanechange fail because of no space, then send 43 for 3 cycle
    static uint8_t send_lanechangefail_count = 0;
    if (MREG_VAL_GET(lanechange_fail_nospace) == true && send_lanechangefail_count < 3 &&
        !CM(IsLaneChangeReturnWarningInhibited)()) {
        // wait for icm: change to AIPilotMsgIndcr_154
        // MFF_LOG_INFO("enter lanechange_fail !");
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr, 43);
        send_lanechangefail_count += 1;
    } else {
        send_lanechangefail_count = 0;
        MREG_VAL_SET(lanechange_fail_nospace, false);
    }
    // missing merge point
    const auto& info = MREG_VAL_GET(hnp_planning_info);
    if (CM(IsCurrentInHNPActiveState)() && (info.merge_point_need_warning_level_2 || info.lane_change_warning_in_merge_lc_flag)) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 2);
        MFF_LOG_WARN("Missing merge point, (%f)m remaining!!", info.distance_to_merge_point);
    }

    if (!CM(IsCurrentInActiveState)() && MREG_VALMEM_GET(start_msg_info, start_msg) != 0){
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr) = MREG_VALMEM_GET(start_msg_info, start_msg);
    }


    // cruise speed before first activation
    auto& highway_config = MREG_VALMEM_GET(mff_config, pilot);
    if (!CM(IsCurrentInActiveState)() && !CM(IsCurrentInPreactiveState)() &&
        !MREG_VAL_GET(has_pilot_been_activated)) {
        const auto& cur_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
        if (cur_speed < highway_config.min_cruise_speed_kph) {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI, highway_config.min_cruise_speed_kph);
        } else if (cur_speed > highway_config.max_cruise_speed_kph) {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI, highway_config.max_cruise_speed_kph);
        } else {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                            cur_speed);
        }
    }

    // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI,
    //                 MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi) > 0
    //                     ? MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi)
    //                     : MREG_VALMEM_GET(mpilot_report, functioning_warning_hmi));

    /*set hmi_warning_hmi warning_level  AIPilotWrnng_3_WarningLevel3
            last for 5s
            after leave warning level C  state
        */
    // hack for open mrc
    // if (true == MREG_VAL_GET(hands_off_leave_warningLevelC_flag)) {
    //     if (MREG_VAL_GET(current_timestamp_s) >
    //         MREG_VAL_GET(leave_warningLevelC_timestamp_s) +
    //             CFG_GET(//                             pilot.warning.hand_off.leave_warn_level_c_continue_time_sec)) {
    //         MREG_VAL_SET(hands_off_leave_warningLevelC_flag, false);
    //         MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    //     } else {
    //         MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
    //     }
    // }

    MFF_LOG_IF(INFO, MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi) != 0,
        "hmi_warning_hmi:%d, current timestamp: %f,  leave LevelC flag:%d, last  for :%f s",
        MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi), MREG_VAL_GET(current_timestamp_s),
        MREG_VAL_GET(hands_off_leave_warningLevelC_flag),
        MREG_VAL_GET(hands_off_leave_warningLevelC_flag)
            ? (MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(leave_warningLevelC_timestamp_s))
            : 0.f);

    // 0407 取消除脱手报警之外的报警音
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI,
                    MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi));

    if(MREG_VALMEM_GET(mpilot_report, hnp_sound_warning) > 0){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI,
                    MREG_VALMEM_GET(mpilot_report, hnp_sound_warning));
    }
    if(MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg)){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI, 3);
        MFF_LOG_INFO("HOD error! sent sound warning: %d.", MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI));
    }
    if(MREG_VAL_GET(current_timestamp_ms) < MREG_VALMEM_GET(abnormal_downgrade_warning, warning_msg_start_timestamp_ms) + 2 * SEC_TO_MS){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI, 2);
        MFF_LOG_INFO("Abnormal Downgrade! sent sound warning: %d.", MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI));
    }
    

    SetCameraStatusToCan();

    // static uint8_t count_overspeed = 0;
    // if (MREG_VAL_GET(is_safetymodule_active)) {
    //     if (count_overspeed < 5) {
    //         MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.RembParkngInMapngIndcr = 1;
    //         count_overspeed++;
    //     } else {
    //         count_overspeed = 0;
    //         MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.RembParkngInMapngIndcr = 0;
    //         MREG_VAL_SET(is_safetymodule_active, false);
    //     }
    // }
    // MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.RembParkngInMapngDistToEnd =
    //     MREG_VAL_GET(overspeedFlag);

    MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.RembParkngInMapngDistToEnd =
        MREG_VAL_GET(overspeedFlag);

    // Debounce CAMERA FAULT 30s
    static double camera_error_timestamp = 0.0;
    auto& camera_error = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).camera_info;
    if (camera_error.FrtPnrmCamrSts != 5 && camera_error.LPnrmCamrSts != 5 &&
        camera_error.RPnrmCamrSts != 5 && camera_error.RrPnrmCamrSts != 5) {
        camera_error_timestamp = NOW_S;
    }
    auto flag_close_debounce =
        (CM(IsCurrentInActiveState)() || CM(IsCurrentInAPAActiveState)() ||
         CM(IsCurrentInPreactiveState)() || CM(IsCurrentInRADSParkingActive)()) ||
        (camera_error.FrtPnrmCamrSts == 5 && camera_error.LPnrmCamrSts == 5 &&
         camera_error.RPnrmCamrSts == 5 && camera_error.RrPnrmCamrSts == 5) ||
        (MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_PLAC) || MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_AFTERSALESAC));

    if (!flag_close_debounce) {
        if (NOW_S <=
            camera_error_timestamp +
                CFG_GET(pilot.camera_error_debounce_time_sec_for_can)) {
            if (camera_error.FrtPnrmCamrSts == 5) camera_error.FrtPnrmCamrSts = 0;
            if (camera_error.LPnrmCamrSts == 5) camera_error.LPnrmCamrSts = 0;
            if (camera_error.RPnrmCamrSts == 5) camera_error.RPnrmCamrSts = 0;
            if (camera_error.RrPnrmCamrSts == 5) camera_error.RrPnrmCamrSts = 0;
        }
    }

    // send dlp msg
    if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, dlpres_info.AIparkngDspSlowDrvSig_HMI) == 0 &&
    (CM(IsVehicleStationary)() && MREG_VAL_GET(unp_planning_info).vru_crossing_break_stop == true) && CM(IsCurrentInUNPActiveState)())
    {
        MREG_VAL_SET(dlp_start_timestamp_ms, NOW_MS);
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, dlpres_info.AIparkngDspSlowDrvSig_HMI) = 1;
        MFF_LOG_INFO("[DLP] Vru break stop!!! DLP open.");
    }
    if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, dlpres_info.AIparkngDspSlowDrvSig_HMI) == 1 &&
        ((MREG_VAL_GET(unp_planning_info).vru_crossing_break_stop == false && MREG_VAL_GET(HMI)->vehicle_speed_kph() > 3)
        || MREG_VAL_GET(HMI)->vehicle_speed_kph() > 10 ||
        NOW_MS - MREG_VAL_GET(dlp_start_timestamp_ms) > 6000 || !CM(IsCurrentInUNPActiveState)()))  {
        MFF_LOG_INFO("[DLP] Vehicle start, DLP close. vru_crossing_break_stop is %d.",MREG_VAL_GET(unp_planning_info).vru_crossing_break_stop);
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, dlpres_info.AIparkngDspSlowDrvSig_HMI) = 0;
    }
    MFF_LOG_DEBUG("[DLPDebug] vru_crossing_break_stop is %d",MREG_VAL_GET(unp_planning_info).vru_crossing_break_stop);

    // send epa msg
    static uint8_t epa_count = 0;
    if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0]) > 0){
        epa_count++;
    }
    if(epa_count > 3){
        epa_count = 0;
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0]) = 0;
    }

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.reserved2,
                    MREG_VALMEM_GET(lpnp_report, mapping_ready_status));

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, view_info.BtmFilgDspCmd,
                    MREG_VALMEM_GET(lpnp_report, rebuild_mapping_ready_status));
    uint8_t cruising_page_control = 0;
    if(MREG_VALMEM_GET(lpnp_report, cruise_readiness_page_control)==1 || MREG_VALMEM_GET(lpnp_report, cruising_ready_status)==1){
        cruising_page_control = 1;
    }
    // MFF_LOG_INFO("cruising page control = %d",cruising_page_control);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.RembParkngInMapngResp,cruising_page_control);

    if(CM(IsInSilentParking)() &&
      ((MREG_VALMEM_GET(lpnp_report, rebuild_mapping_ready_status) == 2) ||
       (MREG_VALMEM_GET(lpnp_report, cruising_ready_status) == 1))){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.reserved1, 1);
    }else{
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.reserved1, 0);
    }

    if(MREG_VAL_GET(is_trigger_lidar_warning) && MREG_VAL_GET(lidar_block_flags)[0] && MREG_VAL_GET(lidar_block_flags)[1]){
        // 左右雷达
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts == 3 ? 3 : 1;
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts == 3 ? 3 : 1;
        MREG_VAL_GET(is_trigger_lidar_warning) = false;
        MFF_LOG_INFO("LLidarSts IS %d, is_trigger_lidar_warning %d", MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts, MREG_VAL_GET(is_trigger_lidar_warning));
        MFF_LOG_INFO("RLidarSts IS %d, is_trigger_lidar_warning %d", MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts, MREG_VAL_GET(is_trigger_lidar_warning));
    }else if(MREG_VAL_GET(is_trigger_lidar_warning) && MREG_VAL_GET(lidar_block_flags)[0]){
        // 左雷达
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts == 3 ? 3 : 1;
        MREG_VAL_GET(is_trigger_lidar_warning) = false;
        MFF_LOG_INFO("LLidarSts IS %d, is_trigger_lidar_warning %d", MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts, MREG_VAL_GET(is_trigger_lidar_warning));
    }else if(MREG_VAL_GET(is_trigger_lidar_warning) && MREG_VAL_GET(lidar_block_flags)[1]){
        // 右雷达
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts == 3 ? 3 : 1;
        MREG_VAL_GET(is_trigger_lidar_warning) = false;
        MFF_LOG_INFO("RLidarSts IS %d, is_trigger_lidar_warning %d", MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts, MREG_VAL_GET(is_trigger_lidar_warning));
    }

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    //lidar 故障降级预提醒
    if(debounce_strategy_manager["UNP_DEMOTE_LIDAR_REMIND"]){
        MFF_LOG_INFO("UNPActiveRequest MFF_RTE_FunctionResult_Internal AIPilotMsgIndcr 60");
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({60, MSG_PRIOR.at(60)});
        if(CM(IsUnpRestrainLeftLidarErrorFromMD)()){
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts = 0x3;
        }
        if(CM(IsUnpRestrainRightLidarErrorFromMD)()){
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts = 0x3;
        }
        MREG_VAL_GET(lidar_warning) = false;
    }
    
    MREG_PUBLISH(MFF_RTE_FunctionResult_Internal, MREG_VAL_GET(MFF_RTE_FunctionResult_Internal));


}

void SendODFilter(){
    if (!MREG_VAL_GET(od_filter_sent) &&
            MREG_VAL_GET(od_filter_sent_count) < MREG_VALMEM_GET(mff_config, pilot.max_od_filter_sent_count) &&
            MREG_VAL_GET(current_timestamp_s) > MREG_VAL_GET(egomotion_inhibit_od_timeout_timestamp_s) + 5.0){
        SetInfoForCFDI("ICMWarning", 3); // od_timeout
        MREG_VAL_SET(od_filter_sent, true);
        MREG_VAL_GET(od_filter_sent_count) += 1;
    }
}

void RoadMarkArrayToSOA(){
    auto& roadmark_array = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_mark_struct.RoadMarkArray_;
    roadmark_array.clear();
    roadmark_array.resize(26);
    // 0-6: stopline, 7-19: lanecenter 路面箭头
    TMAS::msf_define::RoadMarkInfoStruct roadmark_stopline;

    // For StopLine
    const auto& stop_line_reports = MREG_VAL_GET(stop_line_report);
    const auto& config = MREG_VAL_GET(mff_config);
    size_t stop_line_num_max = config.landmarknavi.stop_line_limit_max;
    MFF_FOR_START (size_t i = 0; i < stop_line_reports.size() && i <= stop_line_num_max ; ++i){
        const auto& stop_line_report = stop_line_reports[i];
        TMAS::msf_define::RoadMarkInfoStruct roadmark_stopline;
        roadmark_stopline.Roadmark_ID = TrackIdToHMIId(stop_line_report.id);
        roadmark_stopline.RoadMark_Type = 0x1;   //Type : StopLine
        roadmark_stopline.RoadMarkHeading = stop_line_report.angle;
        MFF_FOR_START (auto seg_point : stop_line_report.center_point){
            TMAS::msf_define::Point3F stop_line_point{seg_point.x,
                                        seg_point.y,
                                        seg_point.z};
            roadmark_stopline.Geometry.push_back(stop_line_point);
            MFF_LOG_DEBUG("%s, stop_line_report position x %f y %f ", __FUNCTION__,seg_point.x,seg_point.y);
            MFF_FOR_END
        }
        roadmark_stopline.Roadmarkstatus = 0x3; // StopLineStatus : Override —— default
        if(IsEqualTrackId(MREG_VAL_GET(unp_planning_info).traffic_light_info_track_id , stop_line_report.id)){
            if(!MREG_VAL_GET(unp_planning_info).stop_flag){
                roadmark_stopline.Roadmarkstatus = 0x1; // StopLineStatus : True
            }else{
                roadmark_stopline.Roadmarkstatus = 0x2; // StopLineStatus : False
            }
            if(CM(IsThrottleOverride)()){
                roadmark_stopline.Roadmarkstatus = 0x3; // StopLineStatus : Override
            }
        }
        if((CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)()) &&
           IsEqualTrackId(MREG_VAL_GET(start_stop_reminder_report).stop_line_id , stop_line_report.id)){
            if(MREG_VALMEM_GET(start_stop_reminder_report, is_stop_line_red)){
                roadmark_stopline.Roadmarkstatus = 0x2;
            }
        }
        roadmark_array[i] = roadmark_stopline;
        MFF_LOG_DEBUG("%s, target_stopline_info_track_id map_id %d, id %d, count %d",__FUNCTION__, MREG_VAL_GET(unp_planning_info).traffic_light_info_track_id.map_id, MREG_VAL_GET(unp_planning_info).traffic_light_info_track_id.id, MREG_VAL_GET(unp_planning_info).traffic_light_info_track_id.count);
        MFF_LOG_DEBUG("%s, stop_line_report map_id %d, id %d, count %d",__FUNCTION__, stop_line_report.id.map_id, stop_line_report.id.id, stop_line_report.id.count);
        MFF_LOG_DEBUG("%s, stop_line_report status %d stop_flag %d", __FUNCTION__, roadmark_stopline.Roadmarkstatus, (int)MREG_VAL_GET(unp_planning_info).stop_flag);
        MFF_FOR_END
    }

    // 7-19: lanecenter 路面箭头
    const auto& lane_center_reports = MREG_VAL_GET(lane_center_report);

    if( !lane_center_reports.empty()){
        MFF_FOR_START (uint8_t i = 0; i < lane_center_reports.size() && i < 13; i++){
            TMAS::msf_define::RoadMarkInfoStruct roadmark_lanecenter;
            roadmark_lanecenter.Roadmark_ID = TrackIdToHMIId(lane_center_reports[i].lane_center_id);
            roadmark_lanecenter.RoadMark_Type = lane_center_reports[i].type;
            roadmark_lanecenter.RoadMarkHeading = lane_center_reports[i].angle;
            TMAS::msf_define::Point3F lanecenter_point{lane_center_reports[i].position.x,
                                        lane_center_reports[i].position.y,
                                        lane_center_reports[i].position.z};
            roadmark_lanecenter.Geometry.push_back(lanecenter_point);
            roadmark_lanecenter.Roadmarkstatus = 0x14;
            if(CM(IsCurrentInUNPActiveState)()){
            const auto& info = MREG_VAL_GET(unp_planning_info);
            if(IsEqualTrackId(MREG_VAL_GET(target_roadmark_arrow), lane_center_reports[i].lane_center_id)){
                roadmark_lanecenter.Roadmarkstatus = info.intersection_passing_direction == 1 ? 0x11 : // 直行
                                                     info.intersection_passing_direction == 2 ? 0x12 : // 右转
                                                     info.intersection_passing_direction == 4 ? 0x10 : // 左转
                                                     info.intersection_passing_direction == 8 ? 0x13 : // 左掉头
                                                     0x14;
            }
            }
            size_t index = 7 + i;
            roadmark_array[index] = roadmark_lanecenter;
           // MFF_LOG_DEBUG("%s, target_lane_center map_id %d, id %d, count %d",__FUNCTION__, info.intersection_info_target_lane_track_id.map_id, info.intersection_info_target_lane_track_id.id, info.intersection_info_target_lane_track_id.count);
            MFF_LOG_DEBUG("%s, lane_center_report map_id %d, id %d, count %d",__FUNCTION__, lane_center_reports[i].lane_center_id.map_id, lane_center_reports[i].lane_center_id.id, lane_center_reports[i].lane_center_id.count);
            MFF_LOG_DEBUG("%s, lane_center_report id %ld type %d angle %f, x %f, y %f status %d",__FUNCTION__, roadmark_lanecenter.Roadmark_ID, roadmark_lanecenter.RoadMark_Type,  roadmark_lanecenter.RoadMarkHeading, roadmark_lanecenter.Geometry.front().x_f, roadmark_lanecenter.Geometry.front().y_f, roadmark_lanecenter.Roadmarkstatus);
            MFF_FOR_END
        }
    }
    MFF_LOG_DEBUG("roadmark_array size is %ld", roadmark_array.size());

    // 20 禁停网格线
    const auto& no_parking_reports = MREG_VAL_GET(no_parking_report);
    if(!no_parking_reports.empty() && no_parking_reports.front().points.size() >= 4){
        TMAS::msf_define::RoadMarkInfoStruct roadmark_noparking;
        roadmark_noparking.Roadmark_ID = TrackIdToHMIId(no_parking_reports.front().id);
        roadmark_noparking.RoadMark_Type = 0x6;
        roadmark_noparking.Geometry.resize(no_parking_reports.front().points.size());

        MFF_FOR_START (uint8_t i = 0; i < no_parking_reports.front().points.size(); i++){
            roadmark_noparking.Geometry[i].x_f = no_parking_reports.front().points[i].x;
            roadmark_noparking.Geometry[i].y_f = no_parking_reports.front().points[i].y;
            roadmark_noparking.Geometry[i].z_f = no_parking_reports.front().points[i].z;
            MFF_FOR_END
        }

        roadmark_array[20] = roadmark_noparking;
        MFF_LOG_DEBUG("%s, no_parking_report type %d point size %ld",__FUNCTION__, roadmark_noparking.RoadMark_Type, roadmark_noparking.Geometry.size());

    }
    // 21 让行标线


    // 22 斑马线
    const auto& cross_walk_reports = MREG_VAL_GET(cross_walk_report);
    if(!cross_walk_reports.empty()){
        MFF_FOR_START(auto& crosswalk: cross_walk_reports){
            TMAS::msf_define::RoadMarkInfoStruct roadmark_crosswalk;
            roadmark_crosswalk.Roadmark_ID = TrackIdToHMIId(crosswalk.id);
            roadmark_crosswalk.RoadMark_Type = 0x3;
            roadmark_crosswalk.RoadMarkHeading = crosswalk.angle;
            roadmark_crosswalk.MarkWidth = std::ceil(crosswalk.width);
            MFF_FOR_START(const auto& point : crosswalk.center_point){
                TMAS::msf_define::Point3F crosswalk_point{point.x, point.y, point.z};
                roadmark_crosswalk.Geometry.push_back(crosswalk_point);
                MFF_FOR_END
            }
            roadmark_crosswalk.Roadmarkstatus = 0x0;
            roadmark_array.push_back(roadmark_crosswalk);
            MFF_LOG_DEBUG("%s, cross_walk_reportid %ld angle deg %f,MarkWidth %f center x %f, center y %f, size %ld, status %d",__FUNCTION__, roadmark_crosswalk.Roadmark_ID, roadmark_crosswalk.RoadMarkHeading, roadmark_crosswalk.MarkWidth, roadmark_crosswalk.Geometry.front().x_f, roadmark_crosswalk.Geometry.front().y_f, roadmark_crosswalk.Geometry.size(), roadmark_crosswalk.Roadmarkstatus);
            MFF_FOR_END
        }
        MFF_LOG_DEBUG("cross_walk_reports size%ld",cross_walk_reports.size());
        MFF_LOG_DEBUG("%s, cross_walk_report map_id %d, id %d, count %d",__FUNCTION__, cross_walk_reports.front().id.map_id, cross_walk_reports.front().id.id, cross_walk_reports.front().id.count);
    }

}

void SendSOAOutput() {

    auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parkinginfo_struct.AIParkingStatus =
        ai_parking_state;
    //NSP related
    auto& nsp_info = MREG_VAL_GET(nsp_info_report);
    auto& reseved_vector = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_status16;
    reseved_vector.clear();
    TMAS::msf_define::ReservedStructType3 reseved_status{0};
    reseved_status.ReservedSubElement1 = nsp_info.entrance_left_point.x;
    reseved_status.ReservedSubElement2 = nsp_info.entrance_left_point.y;
    reseved_status.ReservedSubElement3 = 0;
    reseved_status.ReservedSubElement4 = nsp_info.entrance_right_point.x;
    reseved_status.ReservedSubElement5 = nsp_info.entrance_right_point.y;
    reseved_status.ReservedSubElement6 = 0;
    reseved_status.ReservedSubElement7 = nsp_info.entrance_heading;
    reseved_vector.push_back(reseved_status);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_dsp = static_cast<bool>(CM(IsNSPODDReady)());
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_dst.NrwroadFwdReDst = nsp_info.distance_traveled;
    //nsp入口开关
    if(!MREG_VAL_GET(nrp_switch) || !CM(IsVehicleHasLidar)()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_btn_dsp = 0x3;
    }else if(MREG_VAL_GET(nrp_switch) && CM(IsVehicleHasLidar)() ){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_btn_dsp = 0x1;
    }else if(MREG_VAL_GET(nrp_switch) && CM(IsVehicleHasLidar)() ){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_btn_dsp = 0x0;
    }

    /*
    //mff to sysmanager nsp odd
    if(nsp_info.width_mode == 1){
        SetBits(1, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
    }else{
        SetBits(1, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
    }
    */
    
    if(CM(IsDoorClosed)() && CM(IsDriverBeltOk)() &&
            (CM(IsGearParkApplied)() || CM(IsAutoHoldActive)() ||
                (!CM(IsGearParkApplied)() && CM(IsDriverBraking)() && CM(IsVehicleStationary)())) &&
                    CM(IsNSPODDReady)()){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_sw_sts  = 2;
        }
    else{
             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.nrw_road_fwd_sw_sts  = 0;
        }

    if(MREG_VAL_GET(rpa_in_switch) == true){
    //Set RPA button HMI
        switch (ai_parking_state) {
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE):
            //temp hack  ParkingOutButton
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING):
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x1;
                    break;
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming):
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x0;
                    MFF_LOG_INFO("start RPA button");
                    break;
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING):
                if(CM(IsDoorClosed)()  && CM(IsDriverPresent)()){
                    if(CM(IsRPAODDSatisfied)()){
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x2;
                    }else{
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x1;
                    }
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
                }else{
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x1;
                }
                break;
            // case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND):
            //     if(!CM(IsDoorClosed)() || !CM(IsDriverPresent)()){
            //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
            //     }else{
            //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
            //     }
            //     break;
            // case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING):
            //     if(CM(IsDriverPresent)()){
            //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
            //     }else{
            //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
            //     }
            //     break;
            default:
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x0;
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x0;
                break;
        }
    }else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x0;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x0;
    }

    if(!MREG_VAL_GET(quick_apa_report).cloud_switch ||
        (CM(IsCurrentInLPNPCrusingParkingNearby)() &&
        (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING)))){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x0;
    }

    if(CM(IsLpnpParkingModeCruising)()){
         switch (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state)) {
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING):
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN):
                if(CM(IsDriverPresent)()){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
                }else {
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
                }
                break;
            case static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING):
                if(CM(IsDoorClosed)() && MREG_VAL_GET(suggested_parking_slot_id) > 0){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
                }else{
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x1;
                }
            break;
            default:
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x0;
                break;
         }
    }

    const auto& object_arrary = MREG_VAL_GET(object_arrary).ObjectArray_;
    const auto& smooth_object_arrary = MREG_VAL_GET(smooth_object_arrary).ObjectArray_;
    auto& hmi_object_list =
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.ObjectArray_;
    hmi_object_list.clear();
    MFF_FOR_START (const auto& object : object_arrary) {
        hmi_object_list.push_back(object);
        MFF_FOR_END
    }
    MFF_FOR_START (const auto& object : smooth_object_arrary) {
        hmi_object_list.push_back(object);
        MFF_FOR_END
    }

    // ObjectArray_ list is cleared ever a new object list received, so we cannot
    // directly handle cut-in object when received the planning info
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);
    if (info.cutin_object_id != UINT32_MAX) {
        MFF_LOG_INFO("Cut-In object detected, and id is:%u.", info.cutin_object_id);
        auto& hmi_object_list =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.ObjectArray_;
        MFF_FOR_START (auto& object : hmi_object_list) {
            if (object.ID == info.cutin_object_id) {
                MFF_LOG_INFO("HMI object found, and crash risk set.");
                object.CrashRisk = 2;
                break;
            }
            if(!MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data.empty() &&
            (MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng) == 2 || MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng) == 2)){
                if (object.ID == MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data[0].track_id) {
                MFF_LOG_INFO("HMI object found, and crash risk set.");
                object.CrashRisk = 0x6;
                break;
            }
            }
            MFF_FOR_END
        }
    }

    if(!MREG_VAL_GET(collision_risk_info).empty()){
        MFF_FOR_START (const auto& info : MREG_VAL_GET(collision_risk_info)){
            MFF_FOR_START (auto& object : hmi_object_list) {
                if (object.ID == info.object_id) {
                    // object.CrashRisk = (info.collision_risk >= 3 ? 1 : 0);
                    // MFF_LOG_IF(INFO, info.collision_risk >= 3, "Collision Info object detected, Collision risk %u, and id is: %u", info.collision_risk, info.object_id);
                    break;
                }
                MFF_FOR_END
            }
            MFF_FOR_END
        }
    }

    MFF_FOR_START (auto& object : hmi_object_list) {
        if (object.ID == info.lateral_dodge_info_object_id) {
            MFF_LOG_INFO("Lateral dodge distance is %f.", info.lateral_dodge_info_distance);
            object.CrashRisk = info.lateral_dodge_info_distance < 0.6 ? 3 : object.CrashRisk;
            break;
        }
        MFF_FOR_END
    }

    // Combine Roadmark Array
    RoadMarkArrayToSOA();

    // 交通限速标志
    auto& traffic_array = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_sign_struct.TrafficSignArray_;
    traffic_array.clear();
    if(MREG_VAL_GET(traffic_sign_speed_flag)){
        TMAS::msf_define::TrafficSignInfoStruct traffic_sign_tmp;
        traffic_sign_tmp.TrafficSign_ID = 0x1;
        traffic_sign_tmp.TrfcSignType = 0x1;
        traffic_sign_tmp.TrfcSignSubtype = 0x24;
        traffic_sign_tmp.MaxSpeed = MREG_VAL_GET(hdmap_landmark_navi_report).speed_limit;
        traffic_array.push_back(traffic_sign_tmp);
    }

    MREG_VAL_GET(traffic_sign_speed_flag) = false;

    //The pedestrian orientation angle is changed to oftp - /msd/prediction/prediction_result

    const auto& timeout_ms = CFG_GET(pilot.max_odld_timeout_sec) * 1000;
    if (MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(last_od_topic_stamp_ms) + timeout_ms) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.ObjectArray_.clear();
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).corner_radar_sensor.corn_rad_obstacle_dist_struct = {};
        MFF_LOG_IF(WARN, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"OD data timeout!");
        MREG_VAL_SET(od_timeout, true);
        static bool highvoltage = false;
        if(!highvoltage){
            highvoltage = static_cast<bool>(CM(IsOnHighVoltage)());
        }

        // avoid init time
        if ((MREG_VAL_GET(init_timestamp_us) > 0) && (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 2) &&
                (NOW_US > MREG_VAL_GET(init_timestamp_us) + 75.0 * SEC_TO_US) && highvoltage){
            SendODFilter();
        }
    } else{
        MREG_VAL_SET(od_filter_sent, false);
    }

    if (MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(last_landmark_topic_stamp_ms) + timeout_ms ) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_mark_struct.RoadMarkArray_.clear();
        // MFF_LOG_INFO("landmark timeout");
    }

    const auto& speed_bumper_array = MREG_VAL_GET(speed_bumper_arrary).RoadMarkArray_;
    auto& road_mark_array =
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_mark_struct.RoadMarkArray_;
    MFF_FOR_START (const auto& speed_bumper : speed_bumper_array){
        road_mark_array.push_back(speed_bumper);
        MFF_FOR_END
    }
    if(speed_bumper_array.size() > 0){
        MFF_LOG_DEBUG("[HMI] Send speed bumper to ICM. size:%lu.", speed_bumper_array.size());
    }

    auto& lane_point_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_line_struct.LanepointStruct.LanepointList;
    lane_point_list.clear();
    if(!MREG_VAL_GET(lane_boundary_arrary).LanepointList.empty()){
        MFF_FOR_START(const auto& lane_boundary : MREG_VAL_GET(lane_boundary_arrary).LanepointList){
            lane_point_list.push_back(lane_boundary);
            MFF_FOR_END
        }
    }
    if(!MREG_VAL_GET(lane_center_arrary).LanepointList.empty()){
        MFF_FOR_START(const auto& lane_center : MREG_VAL_GET(lane_center_arrary).LanepointList){
            lane_point_list.push_back(lane_center);
            MFF_FOR_END
        }
    }

    if(!lane_point_list.empty() && MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(last_ld_topic_stamp_ms) + timeout_ms){
        lane_point_list.clear();
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_lane_line_struct.LaneLineArray_.clear();
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_line_struct.LanepointStruct.LanepointList.clear();
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList.clear();
        MFF_LOG_IF(WARN, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"LD data timeout!");
        MFF_LOG_IF(WARN, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"%s,lane_boundary_arrary.clear",__FUNCTION__);
        MREG_VAL_SET(ld_timeout, true);
    }

    if(CM(IsEPAReadyForICM)()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.IsRecommended = 2;
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.IsRecommended = 1;
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).regula_speed_status= MREG_VAL_GET(regula_speed_status);
    if (MREG_VALMEM_GET(mff_config, rollback.is_traffic_light)){
        auto trafficlight = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_traffic_light;
        MFF_FOR_START (auto &item : trafficlight.TrafficLightArray_){
            item.Pattern = 0;
            item.Status = 0;
            MFF_FOR_END
        }
    }

    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_sts16.clear();
    if(MREG_VALMEM_GET(epa_info, park_phase) != static_cast<uint8_t>(LEPAPhase::EPA_NOT_READY)){
        TMAS::msf_define::ReservedStructType3 reserved_struct{};
        reserved_struct.ReservedSubElement2 = std::abs(MREG_VALMEM_GET(epa_info,epa_angle));
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_sts16.push_back(reserved_struct);
    }

    // UNP置信度  根据ODD距离赋值置信度等级
    const auto& unp_config = MREG_VAL_GET(mff_config).pilot;
    auto unp_odd_distance_m = CM(IsCurrentInHDMAPUNPActiveState)() ? MREG_VAL_GET(hdmap_unp_odd_distance_m): MREG_VAL_GET(ddld_unp_odd_distance_m);
    int32_t odd_warning_distance_m = unp_config.odd.unp_odd_level_1_warning_distance_m +
                        unp_config.odd.unp_odd_quit_distance_m;  // 200 + 75
    int32_t odd_level_2_warning_distance_m = unp_config.odd.unp_odd_level_2_warning_distance_m +
                        unp_config.odd.unp_odd_quit_distance_m;  // 100 + 75

    if(CM(IsCurrentInUNPActiveState)() && unp_odd_distance_m <= odd_level_2_warning_distance_m && unp_odd_distance_m > unp_config.odd.unp_odd_quit_distance_m){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 30);
    }else if(CM(IsCurrentInUNPActiveState)() && unp_odd_distance_m <= odd_warning_distance_m && unp_odd_distance_m > odd_level_2_warning_distance_m){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 60);
    }
    // UNP下置信度 debounce 3s 允许高优先级打断
    static uint64_t last_ce_level_start_timestamp_ms = 0;
    static uint8_t last_ce_level = 90;
    uint8_t current_ce_level = MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat);
    if(CM(IsCurrentInUNPActiveState)()){
        if((MREG_VAL_GET(current_timestamp_ms) > last_ce_level_start_timestamp_ms + unp_config.unp.unp_ce_level_debounce_sec * SEC_TO_MS ||
                (current_ce_level < last_ce_level && 0 != current_ce_level)) &&
                MREG_VALMEM_GET(double_confirm, off_route_type) != static_cast<uint8_t>(MFF_MCORE::OffRouteType::DOWNGRADE)){ // 二次拨杆 维持二级置信度60
            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                    planning_control.pla_con_ap_confidence_struct
                                        .APConfidenceInfoStruct_.APConfiRat, current_ce_level);
            if(last_ce_level != current_ce_level){
                MFF_LOG_INFO("CE Level Changed, last_ce_level %d, current_ce_level %d", last_ce_level, current_ce_level);
            }

            last_ce_level = current_ce_level;
            last_ce_level_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);


        }else{
            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                    planning_control.pla_con_ap_confidence_struct
                                        .APConfidenceInfoStruct_.APConfiRat, last_ce_level);
        }
    }


    // UNP下置信度开关支持关闭
    if((CM(IsCurrentInUNPActiveState)() || CM(IsCurrentStateInUnpFake)()) && MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AIPilotAudSw != 1){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 0);
    }
    // FOR print
    {
        static uint8_t display_last_ce_level = 0;
        uint8_t display_cur_ce_level = MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal, planning_control.pla_con_ap_confidence_struct.APConfidenceInfoStruct_.APConfiRat);
        if(display_last_ce_level != display_cur_ce_level){
            MFF_LOG_INFO("%s, current APConfiRat is %d, hnp_last_ce_level %d, unp_last_ce_level %d", __FUNCTION__, MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat), MREG_VAL_GET(hnp_last_ce_level), MREG_VAL_GET(unp_last_ce_level));
            display_last_ce_level = display_cur_ce_level;
        }
    }
    if(CM(IsLpnpParkingModeMapping)() &&
       (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE))){
        auto &map_info = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_info;
        map_info.TimeStamp = static_cast<uint64_t>(
                                    (MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_timestamp_ms -
                                     MREG_VALMEM_GET(lpnp_data, lpnp_mapping_active_startime_ms)) / SEC_TO_MS / 60.0);
        //to do: check if lpnp_mapping_reference_point update after enter lpnp
        map_info.MapPosition.Latitude = MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global.latitude;
        map_info.MapPosition.Longitude = MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global.longitude;
    }
    //sentrymode related
    SetSOASentryResp();

    if(CM(IsLpnpParkingModeCruising)()){
        {
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj root{doc};
        JsonObj ValetParkingInfo{doc};
        float cruised_distance = MREG_VALMEM_GET(lpnp_report, cruising_total_distance) - MREG_VAL_GET(pnp_planning_info).distance_to_destination;
        float OperationPercentage = cruised_distance / MREG_VALMEM_GET(lpnp_report, cruising_total_distance);
        ValetParkingInfo.Set("OperationPercentage", OperationPercentage);
        ValetParkingInfo.Set("RemainingDist", MREG_VALMEM_GET(lpnp_report, distance_to_target_park));
        root.Set("ValetParkingInfo", ValetParkingInfo);
        MFF_LOG_INFO("Send ValetParkingInfo :[%s]",root.Dump());
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).valet_parking.reserved_status1 = root.Dump();
        }

        if(MREG_VAL_GET(pnp_planning_info).accumlation_distance - MREG_VAL_GET(pnp_planning_info).accumlation_distance_history < 0){
            MREG_VAL_GET(pnp_planning_info).accumlation_distance_history = 0;
            MREG_VAL_GET(pnp_planning_info).avoid_vru_num_history = 0;
            MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num_history = 0;
            MREG_VAL_GET(pnp_planning_info).passed_turns_num_history = 0;
            MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num_history = 0;
            MREG_VAL_GET(pnp_planning_info).passed_slopes_num_history = 0;
            MFF_LOG_INFO("reset accumlation_distance_history = 0,avoid_vru_num_history =0 ...");
        }

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_dstnc_to_des.MemPrkDstncToDes = MREG_VAL_GET(pnp_planning_info).accumlation_distance - MREG_VAL_GET(pnp_planning_info).accumlation_distance_history;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.avd_pdstrn_cnt = MREG_VAL_GET(pnp_planning_info).avoid_vru_num - MREG_VAL_GET(pnp_planning_info).avoid_vru_num_history;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.avd_vhcl_cnt  = MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num - MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num_history;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.passed_cross_cnt  = MREG_VAL_GET(pnp_planning_info).passed_turns_num - MREG_VAL_GET(pnp_planning_info).passed_turns_num_history;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.passed_spd_bmp_cnt = MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num - MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num_history;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.passed_rumpway_cnt = MREG_VAL_GET(pnp_planning_info).passed_slopes_num - MREG_VAL_GET(pnp_planning_info).passed_slopes_num_history;

    }
    if(!MREG_VAL_GET(light_state)){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display1 = 999;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display2 = 0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display3 = 0;
    }

    if(CM(IsLocalizationOnMap)() &&
        ((CM(IsAPAParkingOutAvailable)() && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 3.0) ||
        CM(IsVehicleNotMoved)())){
        if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.vhcl_in_parkng_spc_st == 0){
            MFF_LOG_INFO("Send vhcl_in_parkng_spc_st:1.");
        }
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.vhcl_in_parkng_spc_st = 1;
    }else{
        if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.vhcl_in_parkng_spc_st == 1){
            MFF_LOG_INFO("Send vhcl_in_parkng_spc_st:0.");
        }
       MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.vhcl_in_parkng_spc_st = 0;
    }
    //当前时距
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedSwitch10Resp = MREG_VAL_GET(cruise_time_distance) + 1;
    // MFF_LOG_INFO("Send ReservedSwitch10Resp time distance:%d.", MREG_VAL_GET(cruise_time_distance));
    static TMAS::msf_define::EnvfusionModel env_func = {};
    if (CM(IsVehicleStationary)()) {
        if (!env_func.env_road_mark_struct.RoadMarkArray_.empty() ){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_mark_struct = env_func.env_road_mark_struct;
        }
        if (!env_func.env_road_edge_info.RoadEdgeList.empty()) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info = env_func.env_road_edge_info;
        }
        if (!env_func.traffic_line_struct.RoadMarkStruct_.RoadMarkArray_.empty()) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_line_struct.RoadMarkStruct_ = env_func.traffic_line_struct.RoadMarkStruct_;
        }
        if (!env_func.traffic_line_struct.LanepointStruct.LanepointList.empty()) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_line_struct.LanepointStruct = env_func.traffic_line_struct.LanepointStruct;
        }
    }
    MREG_PUBLISH(MFF_RTE_SOAOutput_Internal, MREG_VAL_GET(MFF_RTE_SOAOutput_Internal));
    env_func = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model;

    if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_delete_result > 0){
        MFF_LOG_INFO("Send delete map response:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_delete_result);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_delete_result = 0;
    }

    if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.control_req > 0){
        MFF_LOG_INFO("Send collect parking spaces success response:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.control_req);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.control_req = 0;
    }

    if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedControl22Resp > 0){
        MFF_LOG_INFO("Send icm request mapinfo success response:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedControl22Resp);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedControl22Resp = 0;
    }
    if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status13.ReservedSubElement_u32 > 0){
        MFF_LOG_INFO("Default collection parking spot:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status13.ReservedSubElement_u32);
    }
    if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts > 0){
        MFF_LOG_INFO("fast_parking_sts:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts = 0;
    }

    if(!MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus31.empty()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus31 = "";
        MFF_LOG_INFO("clear mem_parking.ReservedStatus31");
    }

    MFF_LOG_DEBUG("%s, lane change cond is %d", __FUNCTION__, MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).lane_change.lan_cha_lane_change_info_struct.LaneChngCndSts);
}

void SendELKOutput(){
    const auto& L_ldp = MREG_VAL_GET(MFF_RTE_LdpMonitorToMFF);
    const uint32_t Reserved_4 = static_cast<uint32_t>(L_ldp->Reserved_4);
    uint32_t elk_active  = (Reserved_4 >> 7) & 0x7;  // 第7，8，9位
    elk_active  |= (((Reserved_4 >> 11) & 0x1)<<3);  // 第11位
    bool solid_line_enable = (elk_active & 0x4) && MREG_VAL_GET(cloud_config).ELK_SolidLine ;//判断SolidLine触发
    if(!solid_line_enable){
        elk_active &=0xB;
    }
    bool rpd_lca_oncoming_enable = elk_active & 0x1 || elk_active & 0x2 || elk_active & 0x8;//判断其他三个标志位触发
    static uint32_t pre_elk_active = 0x0;
    if((pre_elk_active == 0 && (solid_line_enable||rpd_lca_oncoming_enable))){
        SetInfoForCFDI("elk_trigger", elk_active);
    }
    pre_elk_active = elk_active;
}

void SendSOANaviResponse() {
    auto & mff_soa = MREG_VAL_GET(MFF_RTE_MFFToSOA_Internal);
    mff_soa.is_unp = static_cast<bool>(CM(IsUNPSwitchOn)());
    mff_soa.is_hnp = static_cast<bool>(CM(IsHNPSwitchOn)());
    MREG_PUBLISH(MFF_RTE_MFFToSOA_Internal, MREG_VAL_GET(MFF_RTE_MFFToSOA_Internal));
}

void SendSOARequest(std::string soa_request) {
    maf_std::Header msg = {};
    msg.stamp = NOW_NS;
    msg.frame_id = soa_request;

    MREG_PUBLISH(MFF_RTE_MFFToSOARequest_Internal, msg);
}

void SendSOADataUploadOutput() {


    // data upload
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Switch_Info.DrvrUseIDBradcst =
        (uint64_t)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DrvrUseIDBradcst;

    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Switch_Info.DrvrUseIDRoleInfo =
        (uint8_t)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DrvrUseIDRoleInfo;

    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Object_Periodic.LDircnIO =
        (uint8_t)MREG_VAL_GET(left_lamp_lit_status);
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Object_Periodic.RDircnIO =
        (uint8_t)MREG_VAL_GET(right_lamp_lit_status);

    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.AIPilotSysSts =
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt);
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.AIParkngSts =
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PrkingFucStsRpt);
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.ACCSysSts = 0;
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.SLIFSts =
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.SLIFSts);
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.CrntLoctnSpdLmt =
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.SpdAstSysTrgtSpd);
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.CrntLoctnRoadSlope = 0;
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.CrntLoctnRoadCurve = 0;
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.LaneLineMidOfst = 0;
    MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic.IMU_GNSS_Signal_Status = 0;

    MREG_PUBLISH(MFF_RTE_SOADataUpload_Internal, MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal));
}

CmResult IsTrajectoryNeeded() {
    return ((!CM(IsAPAEnterParkingWithBrake)() &&
                (CM(IsCurrentInAPAParkingIn)() ||
                 CM(IsCurrentInAPAParkingOut)() ||
                 CM(IsCurrentInAPAParkingPaused)())) ||
                 CM(IsCurrentInRADSActiveState)() ||
            CM(IsCurrentInActiveState)() ||
            CM(IsInNSPActiveState)() ||
            CM(IsLpnpParkingModeCruising)());
}

void DebounceManagerUpdate(){
    MREG_VAL_GET(debounce_strategy_manager).Update();
}

void MonitorCameraService(){
    // 开机时间 故障时间
    double wait_for_boot = MREG_VALMEM_GET(mff_config, ipdreset.wait_for_boot);
    double wait_for_camera = MREG_VALMEM_GET(mff_config, ipdreset.wait_for_camera);
    // 进程启动一分钟内
    if( MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(timestamp_mffstart) < wait_for_boot
        && MREG_VAL_GET(current_timestamp_s) > MREG_VAL_GET(timestamp_mffstart)){
        // cameraservice nodestatus连续30s无更新，触发cfdi
        if(MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(timestamp_cameraservice) > wait_for_camera
            && MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(timestamp_cameraservice) < 24*3600.0){
            SetInfoForCFDI("ICMWarning", 2);
            // MFF_LOG_ERROR("ICMWarning trigger: current_timestamp_s is %f, timestamp_cameraservice is %f",
            // MREG_VAL_GET(current_timestamp_s), MREG_VAL_GET(timestamp_cameraservice));
            // 重启倒计时开始
            if(MREG_VALMEM_GET(mff_config, ipdreset.reset_on)){
                if(MREG_VAL_GET(timestamp_resetcfdi) < 1e-2) MREG_VAL_GET(timestamp_resetcfdi) = NOW_S;
            }

        }
    }
    // // 等待文件落盘 暂定35s后,触发mcu重启
    // double wait_for_record = MREG_VALMEM_GET(mff_config, ipdreset.wait_for_record);
    // if(MREG_VAL_GET(timestamp_resetcfdi) > 1e-2 && NOW_S - MREG_VAL_GET(timestamp_resetcfdi) > wait_for_record && NOW_S - MREG_VAL_GET(timestamp_resetcfdi) < (wait_for_record+5.0)){
    //     uint8_t reset_flag = GetResetStatus();
    //     if(0 == reset_flag){
    //         RewriteResetFlag(1); // 重写文件为1
    //         auto curr_flag = GetResetStatus();
    //         if(curr_flag != 1){
    //             MFF_LOG_ERROR("%s, RewriteResetFlag error, current flag is %u", __FUNCTION__, curr_flag);
    //             RewriteResetFlag(1); // 失败后，再次重写一次文件为1
    //         }
    //         MFF_LOG_INFO("MCU REBOOT");

    //         // 重启MCU
    //         if(MREG_VALMEM_GET(mff_config, ipdreset.reset_on)){
    //             auto& reset_msg = MREG_VAL_GET(MFF_RTE_DegradeControl_Internal);
    //             reset_msg.reserved2[0] = 1;
    //         }
    //     }else{
    //         MFF_LOG_INFO("MCU REBOOT FAIL Because reboot last time");
    //     }
    // }
}

void SendFotaInfo(){
    uint32_t aiststofota = 0;
    if(MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) == 0 || MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) == 1
        || MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) == 2 || MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) == 11
        || MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) == 12){
        aiststofota &= ~0x01;
    } else {
        aiststofota |= 0x01;
    }

    if((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) || MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK)
    ||  MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) || MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE) )){
        aiststofota &= ~0x04;

    } else {
        aiststofota |= 0x04;
    }

    if(MREG_VAL_GET(cfdi_fdr_status) == 1 ||  MREG_VAL_GET(dmz_recorder_status) == 1){
        aiststofota |= 0x0100;
    } else {
        aiststofota &= ~0x0100;
    }

    if(MREG_VAL_GET(cfdi_fcl_status) == 1 ||  MREG_VAL_GET(dmz_fcl_status) == 1){
        aiststofota |= 0x0400;
    } else {
        aiststofota &= ~0x0400;
    }

    if(MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_PLAC) || MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_AFTERSALESAC)){
        aiststofota |= 0x1000;
    } else {
        aiststofota &= ~0x1000;
    }

}

void CheckSystemClockJittering() {
    // monitor the system clock whether it jumped...
    static uint64_t last_steady_clock{0}, last_system_clock{0}, last_jump_timestamp{0};
    uint64_t cur_steady_clock = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    std::chrono::steady_clock::now().time_since_epoch())
                                    .count();
    uint64_t cur_system_clock = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    std::chrono::system_clock::now().time_since_epoch())
                                    .count();
    if (last_steady_clock != 0 && last_system_clock != 0) {
        // steady clock wouldn't decrease
        uint64_t steady_gap = cur_steady_clock - last_steady_clock;
        uint64_t system_gap =
            (cur_system_clock >= last_system_clock ? cur_system_clock - last_system_clock
                                                   : last_system_clock - cur_system_clock);
        uint64_t clock_gap =
            (system_gap >= steady_gap ? system_gap - steady_gap : steady_gap - system_gap);
        // if the clock gap is bigger than 1ms, there was a jittering on system clock
        MFF_LOG_IF(WARN,
                   clock_gap >= static_cast<uint64_t>(
                                    CFG_GET(time_jittering_warning_threshhold_sec) *
                                    SEC_TO_NS),
                   "Detected a system clock jittering: last(%lu) - current(%lu) - true gap(%lu).",
                   last_system_clock, cur_system_clock, steady_gap);
        // if the clock gap is bigger than 10s, then suppress the function immediatly
        if (clock_gap >=
            static_cast<uint64_t>(CFG_GET(time_jittering_suppress_threshhold_sec) *
                                  SEC_TO_NS)) {
            last_jump_timestamp = cur_steady_clock;
            MREG_VAL_SET(system_clock_unstable, true);
            SetInfoForCFDI("SystemFailure", 16);
        } else if (MREG_VAL_GET(system_clock_unstable)) {
            // suppress the flag for at least 5s
            MREG_VAL_SET(system_clock_unstable,
                         (cur_steady_clock <
                          last_jump_timestamp +
                              static_cast<uint64_t>(
                                  CFG_GET(time_jittering_resume_threshhold_sec) *
                                  SEC_TO_NS)));
        }
    }
    last_steady_clock = cur_steady_clock;
    last_system_clock = cur_system_clock;
}

void SetInfoForCFDI(const std::string& event_info, uint32_t reason_code) {
    if (event_info.empty()) return;
    std::string event_type{event_info};
    if (event_type == "ActiveToOFF") {
        if (MFF_MCORE::IsStateAccActive(MREG_VAL_GET(previous_state))) {
            event_type = "ACCToOFF";
        } else if (MFF_MCORE::IsStateCpActive(MREG_VAL_GET(previous_state))) {
            event_type = "CPToOFF";
        }
    }
    JsonDoc doc{JsonLib::kYYJson};
    std::vector<uint16_t> reason_vec{};
    if (reason_code != 0) {
        reason_vec.push_back(reason_code);
    } else {
        if (event_type == "ACCToOFF") {
            PrintInfoForLDM();
            if (CM(IsDriverBraking)() || CM(IsVehicleServiceBrakeOverride)()) {
                reason_vec.emplace_back(6);
            } else if (!CM(IsAutoDriveReady)()) {
                if (!CM(IsControlRunningOk)()) {
                    reason_vec.emplace_back(5);
                }
                if (!CM(IsVehicleServiceRunningOk)()) {
                    reason_vec.emplace_back(15);
                }
            }
            if (CM(IsQuitCmdRecived)()) {
                reason_vec.emplace_back(7);
            }
            if (!CM(IsACCSwitchOn)()) {
                reason_vec.emplace_back(10);
            }
            if (!CM(IsFrontCameraNormal)()) {
                reason_vec.emplace_back(11);
            }
            if (!CM(IsFrontRadarNormal)()) {
                reason_vec.emplace_back(12);
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::ACC, true)) {
                reason_vec.emplace_back(13);
                PrintInfoForLDM();
            }
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x01 ||
                CM(IsDCFunctionalSafetyTriggered)()) {
                reason_vec.emplace_back(14);
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reason_vec.emplace_back(17);
            }
            if(CM(IsFTPEgoposeErrorTriggered)()){
                reason_vec.emplace_back(38);
            }
            if(CM(IsSpeedOverSetSpeed)()){
                reason_vec.emplace_back(24);
            }
            if (reason_vec.empty()) {
                reason_vec.emplace_back(100);
            }
        } else if (event_type == "CPToOFF") {
            PrintInfoForLDM();
            if (CM(IsDriverBraking)() || CM(IsVehicleServiceBrakeOverride)()) {
                reason_vec.emplace_back(6);
            } else if (!CM(IsAutoDriveReady)()) {
                if (!CM(IsControlRunningOk)()) {
                    reason_vec.emplace_back(5);
                }
                if (!CM(IsVehicleServiceRunningOk)()) {
                    reason_vec.emplace_back(15);
                }
            }
            if (CM(IsLaneBoundaryMissingWithCPActivate)()) {
                reason_vec.emplace_back(1);
            }
            if (CM(IsCrossingLane)(true)) {
                reason_vec.emplace_back(2);
            }
            if (CM(IsAbnormalLane)(true)) {
                reason_vec.emplace_back(3);
            }
            if (MREG_VALMEM_GET(cp_apa_planning_info, is_lat_offset_too_far_in_intersection)) {
                reason_vec.emplace_back(4);
            }
            if (CM(IsQuitCmdRecived)()) {
                reason_vec.emplace_back(7);
            }
            if (CM(IsMRMTriggeredByHandsOff)()) {
                reason_vec.emplace_back(8);
            }
            if (!CM(IsHODStatusOK)()) {
                reason_vec.emplace_back(9);
            }
            if (!CM(IsACCSwitchOn)()) {
                reason_vec.emplace_back(10);
            }
            if (!CM(IsFrontCameraNormal)()) {
                reason_vec.emplace_back(11);
            }
            if (!CM(IsFrontRadarNormal)()) {
                reason_vec.emplace_back(12);
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::CP, true)) {
                reason_vec.emplace_back(13);
                PrintInfoForLDM();
            }
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x01 ||
                CM(IsDCFunctionalSafetyTriggered)()) {
                reason_vec.emplace_back(14);
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reason_vec.emplace_back(17);
            }
            if(CM(IsFTPEgoposeErrorTriggered)()){
                reason_vec.emplace_back(38);
            }
            if(MREG_VAL_GET(is_safetymodule_active)){
                reason_vec.emplace_back(24);
            }
            // if no reason found then set default one
            if (reason_vec.empty()) {
                reason_vec.emplace_back(100);
            }
        } else if (event_type == "CPToACC") {
            PrintInfoForLDM();
            if (CM(IsSteeringOverride)()) {
                reason_vec.emplace_back(21);
            } else if (CM(IsExecutorShakeHandsOFF)(FunctionMode::CP)) {
                reason_vec.emplace_back(23);
            }
            if (CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)()) {
                reason_vec.emplace_back(22);
            }
            if (CM(IsLaneBoundaryMissingWithCPActivate)()) {
                reason_vec.emplace_back(1);
            }
            if (CM(IsCrossingLane)(true)) {
                reason_vec.emplace_back(2);
            }
            if (CM(IsAbnormalLane)(true)) {
                reason_vec.emplace_back(3);
            }
            if (MREG_VALMEM_GET(cp_apa_planning_info, is_lat_offset_too_far_in_intersection)) {
                reason_vec.emplace_back(4);
            }
            if (CM(IsQuitCmdRecived)()) {
                reason_vec.emplace_back(7);
            }
            if (CM(IsMRMTriggeredByHandsOff)()) {
                reason_vec.emplace_back(8);
            }
            if (CM(IsHODErrorReleased)()) {
                reason_vec.emplace_back(9);
            }
            if (!CM(IsACCSwitchOn)()) {
                reason_vec.emplace_back(10);
            }
            if (!CM(IsFrontCameraNormal)()) {
                reason_vec.emplace_back(11);
            }
            if (!CM(IsFrontRadarNormal)()) {
                reason_vec.emplace_back(12);
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::CP, true)) {
                reason_vec.emplace_back(13);
                PrintInfoForLDM();
            }
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x01 ||
                CM(IsDCFunctionalSafetyTriggered)()) {
                reason_vec.emplace_back(14);
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reason_vec.emplace_back(17);
            }
            if(CM(IsFTPEgoposeErrorTriggered)()){
                reason_vec.emplace_back(38);
            }
        } else if (event_type == "CPActivateErrorByLDM") {
            reason_vec.emplace_back(MREG_VAL_GET(dmz_diag));
        } else if (event_type == "APAActivateErrorByLDM") {
            reason_vec.emplace_back(MREG_VAL_GET(dmz_diag));
        } else if (event_type == "CPActivateErrorByM") {
            // CPActivateErrorByM 出现 则一定为M软件导致
            reason_vec.emplace_back(1);

        } else if (event_type == "APAToOFF") {
            PrintInfoForLDM();
            if (CM(IsAPAPlanningCompleteFail)()) {
                reason_vec.emplace_back(1);
            }
            if (CM(IsParkingQuitCmdFromFicm)()) {
                reason_vec.emplace_back(2);
            }
            if (CM(IsInParkingStandby)() || CM(IsInParkingOff)()) {
                reason_vec.emplace_back(3);
            }
            if (CM(IsSteeringOverride)()) {
                reason_vec.emplace_back(4);
            }
            if (CM(IsGearIntervened)()) {
                reason_vec.emplace_back(5);
            }
            if (!CM(IsAutoDriveReady)() && !CM(IsAPAEnterParkingWithBrake)()) {
                reason_vec.emplace_back(6);
            }
            if (!CM(IsExecutorShakeHandsOK)(FunctionMode::APA) && !CM(IsAPAEnterParkingWithBrake)()) {
                reason_vec.emplace_back(7);
            }
            if (CM(IsParkOvertime)()) {
                reason_vec.emplace_back(8);
            }
            if (CM(IsPauseOvertime)()) {
                reason_vec.emplace_back(9);
            }
            if (!CM(IsOnHighVoltage)()) {
                reason_vec.emplace_back(10);
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
                reason_vec.emplace_back(11);
                PrintInfoForLDM();
            }
            if (!CM(IsSurrCameraOK)()) {
                reason_vec.emplace_back(12);
            }
            if (!CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)()) {
                reason_vec.emplace_back(13);
            }
            if (CM(IsApaSpeedHigh)()) {
                reason_vec.emplace_back(14);
            }
            if (!CM(IsIPDStatusOK)() || CM(IsDCFunctionalSafetyTriggered)()) {
                reason_vec.emplace_back(15);
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reason_vec.emplace_back(17);
            }
            if(CM(IsFTPEgoposeErrorTriggered)()){
                reason_vec.emplace_back(38);
            }
            if (CM(IsAPASlopeOverLimit)() && !CM(IsAPAEnterParkingWithBrake)()) {
                reason_vec.emplace_back(18);
            }
            if (!CM(IsUSSOK)()){
                reason_vec.emplace_back(19);
            }
            if (reason_vec.empty()) {
                reason_vec.emplace_back(128);
            }
        }
    }

    JsonObj reserved{doc};
    if (event_info == "OnlineCalibResult") {
        if (0 == reason_code && reason_vec.empty()) {
                reason_vec.emplace_back(0);
        }
        ignore_unused(reserved.Set("road_type", MREG_VAL_GET(road_type))
                          .Set("road_class", MREG_VAL_GET(road_class))
                          .Set("road_form", MREG_VAL_GET(road_form))
                          .Set("weather_code", MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Code.c_str())
                          .Set("weather_name", MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Name.c_str()));

    } else if (event_info == "AftersalesCalibResult" && reason_code == 2) {
        ignore_unused(
            reserved.Set("aftersales_ac_error_code", MREG_VAL_GET(aftersales_ac_error_code)));
    }

    JsonArr reason{doc};
    MFF_FOR_START (const auto& reason_code : reason_vec) {
        reason.PushBack(reason_code);
        MFF_FOR_END
    }

    JsonObj root{doc};
    root.Set("reason", reason);
    root.Set("type", event_type.c_str());
    root.Set("reaserved", reserved.Dump());

    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_std::Header info{};
    info.stamp = NOW_NS;
    info.seq = seq;
    info.frame_id = root.Dump();
    MREG_PUBLISH(MAF_CFDIInfo, info);
    MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"Send CFDI Info:%s", info.frame_id.data());
}

void PrintInfoForLDM() {
    std::string to_l_dm{};
    to_l_dm = "To L-DM reserved[1-17]:[";

    MFF_FOR_START (int i = 1; i <= 17; i++) {
        to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[i]);
        to_l_dm += ",";
        MFF_FOR_END
    }
    to_l_dm.pop_back();
    to_l_dm += "],DetailFbdRsn:[";

    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RHAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.LHAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.HODSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DMSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPMCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RBMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.LidarSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SubPwrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ActSfSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DrvrOPSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.TPMSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.PaddingGap8_1) + ",";
    to_l_dm += "reserved[";
    MFF_FOR_START (auto it : MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.reserved) {
        to_l_dm += std::to_string(it);
        to_l_dm += ",";
        MFF_FOR_END
    }
    to_l_dm.pop_back();
    to_l_dm += "]].";
    MFF_LOG_INFO("%s", to_l_dm.c_str());
}

void SendHmiAppInfo() {
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};

    std::string sn =
        "momentahmi" + std::to_string(static_cast<uint64_t>(NOW_NS)) + std::to_string(std::rand());
    JsonObj src{doc};
    JsonObj sd_route{doc};
    src["source"] = MREG_VAL_GET(sd_route_source);
    sd_route["sd_route"] = src;

    ignore_unused(
        root.Set("id", "momenta")
            .Set("sn", sn.c_str())
            .Set("cmd",
                 "mff_hmi_info")  // changed from "hmi_info" to "mff_hmi_info",
                                  // please refer to documentation:
                                  // https://momenta.feishu.cn/wiki/V3qYws7yciCNYskV2BPciOIVnPf
                                  // for more details
            .Set("data", sd_route));

    maf_std::Header info{};
    info.stamp = NOW_NS;
    info.seq = MFF_MCORE::GenSequenceId();
    info.frame_id = root.Dump();
    MREG_PUBLISH(MAF_HmiAppInfo, info);
}

void SendImFilterInfo(const std::string& event_info, uint32_t reason_code, uint32_t cmd_id){
    if (event_info.empty()) return;
    std::string event_type{event_info};

    if(event_type == "EOLResult" || event_type == "AfterSaleResult" || event_type == "OnlineCalibResult"){
        mjson::Json::object im_root{};
        im_root[event_type] = reason_code;

        maf_std::Header im_info{};
        im_info.stamp = NOW_NS;
        uint32_t seq = MFF_MCORE::GenSequenceId();
        im_info.seq = seq;
        im_info.frame_id = ((mjson::Json)im_root).dump();
        // auto& im_instance = StateRoot::instance();
        MREG_PUBLISH(IM_MFFInfo, im_info);
        MFF_LOG_INFO("Send IM_Filter Info,event_type:%s. reasons :%s", event_type.c_str(), im_info.frame_id.data());
        return;
    }

    if (event_type == "ActiveToOFF") {
        if (MFF_MCORE::IsStateAccActive(MREG_VAL_GET(previous_state))) {
            event_type = "ACCToOFF";
        } else if (MFF_MCORE::IsStateCpActive(MREG_VAL_GET(previous_state))) {
            event_type = "CPToOFF";
        } else if (MFF_MCORE::IsStateDdldHnpState(MREG_VAL_GET(previous_state)) ||
                    MFF_MCORE::IsStateHdmapHnpState(MREG_VAL_GET(previous_state))){
            event_type = "NOAToOFF";
        } else if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(previous_state))){
            event_type = "NPToOFF";
        }
    }
    mjson::Json::array reasons{};

    if (event_type == "ACCToOFF") {
        if (CM(IsDriverBraking)() || CM(IsVehicleServiceBrakeOverride)()) {
            reasons.push_back(mjson::Json(106));
        } else if (!CM(IsAutoDriveReady)()) {
            if (!CM(IsControlRunningOk)()) {
                reasons.push_back(mjson::Json(105));
            }
            if (!CM(IsVehicleServiceRunningOk)()) {
                reasons.push_back(mjson::Json(115));
            }
        }
        if (CM(IsQuitCmdRecived)()) {
            reasons.push_back(mjson::Json(107));
        }
        if (!CM(IsACCSwitchOn)()) {
            reasons.push_back(mjson::Json(110));
        }
        if (!CM(IsFrontCameraNormal)()) {
            reasons.push_back(mjson::Json(111));
        }
        if (!CM(IsFrontRadarNormal)()) {
            reasons.push_back(mjson::Json(112));
        }
        if (!CM(IsExecutorECUOK)(FunctionMode::ACC, true)) {
            ExecutorECUReason("ACCToOFF",reasons);
        }
        if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x01 ||
            CM(IsDCFunctionalSafetyTriggered)()) {
            reasons.push_back(mjson::Json(114));
        }
        if (MREG_VAL_GET(suppress_ai_function)) {
            reasons.push_back(mjson::Json(117));
        }
        if (!CM(IsFrontWiperOK)()){
                reasons.push_back(mjson::Json(118));
        }
        if (CM(IsFTPEgoposeErrorTriggered)()) {
            reasons.push_back(mjson::Json(138));
        }
        if (CM(IsSpeedOverSetSpeed)()){
            reasons.push_back(mjson::Json(119));
        }
        if  (CM(IsNonAPFunctionActivated)()){
            reasons.push_back(mjson::Json(120));
        }
        if  (CM(IsControlFailsafeNeedQuit)()){
            reasons.push_back(mjson::Json(121));
        }
        if  (!CM(IsRetainAccSatisfiedExtension)()){
            reasons.push_back(mjson::Json(122));
        }
        if  (CM(IsHdcErrorOvertime)()){
            reasons.push_back(mjson::Json(123));
        }
        if  (!CM(IsAccMDCanRetainFunction)()){
            reasons.push_back(mjson::Json(124));
        }
        if  (CM(IsEPSFailure)()){
            reasons.push_back(mjson::Json(125));
        }
        if  (CM(IsFunctionSuppressed)()){
            reasons.push_back(mjson::Json(126));
        }
        if  (CM(IsRadarErrorOvertime)()){
            reasons.push_back(mjson::Json(127));
        }
        if  (CM(IsCameraErrorOvertime)()){
            reasons.push_back(mjson::Json(128));
        }
        if  (CM(IsTakeOverNeeded)()){
            reasons.push_back(mjson::Json(129));
        }
        if  (!CM(IsAccExecutorECUOK)()){
            reasons.push_back(mjson::Json(130));
        }
        if  (!CM(IsDoorStatusOK)()){
            reasons.push_back(mjson::Json(131));
        }
        if  (!CM(IsPilotIBSStatusOK)()){
            reasons.push_back(mjson::Json(132));
        }
        if  (!CM(IsIPDStatusOK)()){
            reasons.push_back(mjson::Json(133));
        }
        if  (!CM(IsAccActivationSpeedWithinThreshold)()){
            reasons.push_back(mjson::Json(134));
        }
        if  (CM(IsABSTCSErrorOvertime)()){
            reasons.push_back(mjson::Json(135));
        }
        if  (CM(IsEPBApplied)()){
            reasons.push_back(mjson::Json(136));
        }
        if  (CM(IsDriverBeltErrorOvertime)()){
            reasons.push_back(mjson::Json(137));
        }
        if  (!CM(IsEspSwOn)()){
            reasons.push_back(mjson::Json(139));
        }
        if  (!CM(IsGearDriveApplied)()){
            reasons.push_back(mjson::Json(140));
        }

        // if no reason found then set default one
        if (reasons.empty()) {
            reasons.push_back(mjson::Json(100));
        }
    } else if (event_type == "CPToOFF") {
            if (CM(IsDriverBraking)() || CM(IsVehicleServiceBrakeOverride)()) {
                reasons.push_back(mjson::Json(206));
            } else if (!CM(IsAutoDriveReady)()) {
                if (!CM(IsControlRunningOk)()) {
                    reasons.push_back(mjson::Json(205));
                }
                if (!CM(IsVehicleServiceRunningOk)()) {
                    reasons.push_back(mjson::Json(215));
                }
            }
            if (CM(IsLaneBoundaryMissingWithCPActivate)()) {
                reasons.push_back(mjson::Json(201));
            }
            if (CM(IsCrossingLane)(true)) {
                reasons.push_back(mjson::Json(202));
            }
            if (CM(IsAbnormalLane)(true)) {
                reasons.push_back(mjson::Json(203));
            }
            if (MREG_VALMEM_GET(cp_apa_planning_info, is_lat_offset_too_far_in_intersection)) {
                reasons.push_back(mjson::Json(204));
            }
            if (CM(IsQuitCmdRecived)()) {
                reasons.push_back(mjson::Json(207));
            }
            if (CM(IsMRMTriggeredByHandsOff)()) {
                reasons.push_back(mjson::Json(208));
            }
            if (!CM(IsHODStatusOK)()) {
                reasons.push_back(mjson::Json(209));
            }
            if (!CM(IsACCSwitchOn)()) {
                reasons.push_back(mjson::Json(210));
            }
            if (!CM(IsFrontCameraNormal)()) {
                reasons.push_back(mjson::Json(211));
            }
            if (!CM(IsFrontRadarNormal)()) {
                reasons.push_back(mjson::Json(212));
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::CP, true)) {
                ExecutorECUReason("CPToOFF",reasons);
            }
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x01 ||
                CM(IsDCFunctionalSafetyTriggered)()) {
                reasons.push_back(mjson::Json(214));
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reasons.push_back(mjson::Json(217));
            }
            if (!CM(IsFrontWiperOK)()){
                reasons.push_back(mjson::Json(218));
            }
            if (CM(IsFTPEgoposeErrorTriggered)()) {
                reasons.push_back(mjson::Json(238));
            }
            if (CM(IsSpeedOverSetSpeed)()){
                reasons.push_back(mjson::Json(219));
            }
            if  (CM(IsNonAPFunctionActivated)()){
                reasons.push_back(mjson::Json(220));
            }
            if  (CM(IsControlFailsafeNeedQuit)()){
                reasons.push_back(mjson::Json(221));
            }
            if  (CM(IsABSTCSErrorOvertime)()){
                reasons.push_back(mjson::Json(222));
            }
            if  (CM(IsHODErrorNeedQuitToACC)()){
                reasons.push_back(mjson::Json(223));
            }
            if  (!CM(IsRetainCpSatisfiedExtension)()){
                reasons.push_back(mjson::Json(224));
            }
            if  (CM(IsHdcErrorOvertime)()){
                reasons.push_back(mjson::Json(225));
            }
            if  (!CM(IsCpMDCanRetainFunction)()){
                reasons.push_back(mjson::Json(226));
            }
            if  (!CM(IsGearDriveApplied)()){
                reasons.push_back(mjson::Json(227));
            }
            if  (!CM(IsDoorStatusOK)()){
                reasons.push_back(mjson::Json(228));
            }
            if  (CM(IsDriverBeltErrorOvertime)()){
                reasons.push_back(mjson::Json(229));
            }
            if  (CM(IsEPBApplied)()){
                reasons.push_back(mjson::Json(230));
            }
            if  (CM(IsEPSFailure)()){
                reasons.push_back(mjson::Json(231));
            }
            if  (CM(IsFunctionSuppressed)()){
                reasons.push_back(mjson::Json(232));
            }
            if  (CM(IsRadarErrorOvertime)()){
                reasons.push_back(mjson::Json(233));
            }
            if  (CM(IsCameraErrorOvertime)()){
                reasons.push_back(mjson::Json(234));
            }
            if  (CM(IsPilotRetainCrossingLane)()){
                reasons.push_back(mjson::Json(235));
            }
            if  (CM(IsCpRetainAbnormalLane)()){
                reasons.push_back(mjson::Json(236));
            }
            if  (CM(IsTakeOverNeeded)()){
                reasons.push_back(mjson::Json(237));
            }
            if  (!CM(IsCpExecutorECUOK)()){
                reasons.push_back(mjson::Json(239));
            }
            if  (!CM(IsPilotIBSStatusOK)()){
                reasons.push_back(mjson::Json(240));
            }
            if  (!CM(IsIPDStatusOK)()){
                reasons.push_back(mjson::Json(241));
            }
            if  (!CM(IsCpActivationSpeedWithinThreshold)()){
                reasons.push_back(mjson::Json(242));
            }
            if  (!CM(IsEspSwOn)()){
                reasons.push_back(mjson::Json(243));
            }
            if  (CM(FmDenyCP)()){
                reasons.push_back(mjson::Json(244));
            }
            // if no reason found then set default one
            if (reasons.empty()) {
                reasons.push_back(mjson::Json(200));
            }
    } else if (event_type == "CPToACC") {
            if (CM(IsSteeringOverride)()) {
                reasons.push_back(mjson::Json(321));
            } else if (CM(IsExecutorShakeHandsOFF)(FunctionMode::CP)) {
                reasons.push_back(mjson::Json(323));
            }
            if (CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)()) {
                reasons.push_back(mjson::Json(322));
            }
            if (CM(IsLaneBoundaryMissingWithCPActivate)()) {
                reasons.push_back(mjson::Json(324));
            }
            if (CM(IsCrossingLane)(true)) {
                reasons.push_back(mjson::Json(325));
            }
            if (CM(IsAbnormalLane)(true)) {
                reasons.push_back(mjson::Json(326));
            }
            if (MREG_VALMEM_GET(cp_apa_planning_info, is_lat_offset_too_far_in_intersection)) {
                reasons.push_back(mjson::Json(327));
            }
            if (reasons.empty()) {
                reasons.push_back(mjson::Json(300));
            }
        }

    else if(event_type == "NOAToCP" || event_type == "NOAToACC" || event_type == "NOAToOFF"){
        if (CM(IsBackSlide)() ) {reasons.push_back(mjson::Json(1101));}
        if (!CM(IsGearDriveApplied)() ) {reasons.push_back(mjson::Json(1102));}
        if (CM(IsEPBApplied)() ) {reasons.push_back(mjson::Json(1103));}
        if (!CM(IsEspSwOn)() ) {reasons.push_back(mjson::Json(1104));}
        if (!CM(IsDriverBeltOk)() ) {reasons.push_back(mjson::Json(1105));}
        if (!CM(IsFrontWiperOK)() ) {reasons.push_back(mjson::Json(1106));}
        if (CM(IsNonAPFunctionActivated)() ) {reasons.push_back(mjson::Json(1107));}
        if ((CM(IsHNPCurrentInHDMAPRunningMode)() && CM(IsHdmapHnpRetainLaneChangePointMissed)()) ||
                (!CM(IsHNPCurrentInHDMAPRunningMode)() && CM(IsDdldHnpRetainLaneChangePointMissed)())){
            reasons.push_back(mjson::Json(1108));
        }
        if (!CM(IsIPDStatusOK)() ) {reasons.push_back(mjson::Json(1109));}
        if (!CM(IsPilotIBSStatusOK)() ) {reasons.push_back(mjson::Json(1110));}
        if (!CM(IsDoorStatusOK)() ) {reasons.push_back(mjson::Json(1111));}
        if (!CM(IsHnpExecutorECUOK)() ) {reasons.push_back(mjson::Json(1112));}
        if (CM(IsTakeOverNeeded)() ) {reasons.push_back(mjson::Json(1113));}
        if (CM(IsAbnormalLatAcceleration)() ) {reasons.push_back(mjson::Json(1114));}

        if (!CM(IsHnpActivationSpeedWithinThreshold)() ) {reasons.push_back(mjson::Json(1115));}
        if (!CM(IsHNPSwitchOn)() ) {reasons.push_back(mjson::Json(1116));}
        if (CM(IsMapOddNeedQuit)() && !CM(IsLaneChangingBeforeDestinationOrToll)()){
            {reasons.push_back(mjson::Json(1117));}
        }
        if (!CM(IsNavigationOn)() || CM(IsNavigationOFF)() ){reasons.push_back(mjson::Json(1118));}
        if (!CM(IsRoutingComplete)() ){reasons.push_back(mjson::Json(1119));}
        if ((CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsLocalizationOnMap)()) || (!CM(IsHNPCurrentInHDMAPRunningMode)() && CM(IsDDLDLocalizationOnMap)()) ){reasons.push_back(mjson::Json(1120));}
        if (!CM(IsHNPOnRoute)() ){reasons.push_back(mjson::Json(1121));}
        if (CM(IsHNPDiagFaultCauseDegration)() ){reasons.push_back(mjson::Json(1122));}
        if (CM(IsPilotRetainAbnormalWidth)() ){reasons.push_back(mjson::Json(1123));}
        if (!CM(IsCurrentDrivingOnHighway)() ){reasons.push_back(mjson::Json(1124));}
        if (CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsHDMapCheckOK)() ){reasons.push_back(mjson::Json(1125));}
        if (CM(IsCameraErrorOvertime)() ){reasons.push_back(mjson::Json(1126));}
        if (CM(IsRadarErrorOvertime)() ){reasons.push_back(mjson::Json(1127));}
        if (!CM(Is4V4RSensorSetOK)() ){reasons.push_back(mjson::Json(1128));}
        if (CM(IsFunctionSuppressed)() ){reasons.push_back(mjson::Json(1129));}
        if (CM(IsFTPEgoposeErrorTriggered)() ){reasons.push_back(mjson::Json(1130));}
        if (CM(IsDCFunctionalSafetyTriggered)() ){reasons.push_back(mjson::Json(1131));}
        if ((event_type != "NOAToOFF") && !CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)){reasons.push_back(mjson::Json(1132));}
        if (CM(IsHODErrorNeedQuitToACC)() ){reasons.push_back(mjson::Json(1133));}
        if (CM(IsEPSFailure)() ){reasons.push_back(mjson::Json(1134));}
        if (!CM(IsMapOddValid)() ){reasons.push_back(mjson::Json(1135));}
        if (!CM(IsHnpMDCanRetainFunction)() ){reasons.push_back(mjson::Json(1136));}
        if (CM(IsPilotRetainCrossingLane)() ){reasons.push_back(mjson::Json(1137));}
        if (!CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsHNPDDLDAvailable)() ){reasons.push_back(mjson::Json(1138));}
        if (MREG_VAL_GET(ld_timeout) || MREG_VAL_GET(od_timeout)){reasons.push_back(mjson::Json(1139));}
        if (CM(IsInWadeMode)() || CM(IsInTraceMode)() || CM(IsAirbagDeployed)()){reasons.push_back(mjson::Json(1140));}
        if (CM(IsHnpExecutorShakeHandsOFF)()){reasons.push_back(mjson::Json(1141));}
        if (reasons.empty()) { reasons.push_back(mjson::Json(1100));}
    }
    else if(event_type == "NPToCP" || event_type == "NPToACC" || event_type == "NPToOFF"){
        if (!CM(IsNavigationOn)() || CM(IsNavigationOFF)() ){reasons.push_back(mjson::Json(1301));}
        if (!CM(IsRoutingComplete)() ) {reasons.push_back(mjson::Json(1302));}
        if ((CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsLocalizationOnMap)()) || (CM(IsUNPCurrentInDDLDRunningMode)() && !CM(IsSDUNPLocalizationOnMap)()) ) {reasons.push_back(mjson::Json(1303));}
        if (CM(IsUnpPlanningDiagInfoFault)() ) {reasons.push_back(mjson::Json(1305));}
        // if (CM(IsPilotRetainAbnormalWidth)() ) {reasons.push_back(mjson::Json(1306));}
        if (CM(IsBackSlide)() ) {reasons.push_back(mjson::Json(1307));}
        if (!CM(IsGearDriveApplied)() ) {reasons.push_back(mjson::Json(1308));}
        if (CM(IsEPBApplied)() ) {reasons.push_back(mjson::Json(1315));}
        if (!CM(IsEspSwOn)() ) {reasons.push_back(mjson::Json(1309));}
        if (!CM(IsDriverBeltOk)() ) {reasons.push_back(mjson::Json(1310));}
        if (!CM(IsFrontWiperOK)() ) {reasons.push_back(mjson::Json(1311));}
        if (CM(IsNonAPFunctionActivated)() ) {reasons.push_back(mjson::Json(1312));}

        if (!CM(IsIPDStatusOK)() ) {reasons.push_back(mjson::Json(1316));}
        if (!CM(IsPilotIBSStatusOK)()) {reasons.push_back(mjson::Json(1317));}
        if (!CM(IsDoorStatusOK)() ){reasons.push_back(mjson::Json(1318));}
        if (!CM(IsUnpExecutorECUOK)() ){reasons.push_back(mjson::Json(1319));}
        // if (CM(IsTakeOverNeeded)() ){reasons.push_back(mjson::Json(1320));}
        if (!CM(IsUnpActivationSpeedWithinThreshold)()){reasons.push_back(mjson::Json(1321));}

        if (CM(IsAbnormalLatAcceleration)() ){reasons.push_back(mjson::Json(1322));}
        if (((CM(IsDdldUnpMapOddNeedQuit)()) || (CM(IsUNPCurrentInHDMAPRunningMode)() && CM(IsHdmapUnpMapOddNeedQuit)())) && !CM(IsLaneChangingBeforeDestinationOrToll)()){reasons.push_back(mjson::Json(1323));}
        if (CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsHDMapCheckOK)() ){reasons.push_back(mjson::Json(1326));}
        if (CM(IsCameraErrorOvertime)() ){reasons.push_back(mjson::Json(1327));}
        if (CM(IsRadarErrorOvertime)() ){reasons.push_back(mjson::Json(1328));}
        if (CM(IsFunctionSuppressed)() ){reasons.push_back(mjson::Json(1329));}
        if (CM(IsFTPEgoposeErrorTriggered)() ){reasons.push_back(mjson::Json(1330));}
        if (CM(IsDCFunctionalSafetyTriggered)() ){reasons.push_back(mjson::Json(1331));}
        if (CM(IsInWadeMode)() ){reasons.push_back(mjson::Json(1332));}
        if (CM(IsInTraceMode)() ){reasons.push_back(mjson::Json(1333));}
        if (!CM(IsMDCanRetainUnp)() ){reasons.push_back(mjson::Json(1335));}
        if (CM(IsAirbagDeployed)() ){reasons.push_back(mjson::Json(1336));}
        if (CM(IsPilotRetainCrossingLane)() ){reasons.push_back(mjson::Json(1349));}
        if (CM(IsCancelNaviLaneChangeSuccess)() ){reasons.push_back(mjson::Json(1355));}
        if (CM(IsChangeToOffRouteLaneSuccess)() ){reasons.push_back(mjson::Json(1356));}
        if (CM(IsCancelIntersectionTurnSuccess)() ){reasons.push_back(mjson::Json(1357));}
        if (CM(IsExecutorShakeHandsOFF)(FunctionMode::UNP) ){reasons.push_back(mjson::Json(1359));}
        if (CM(IsOddTollWithinThreshold)() ){reasons.push_back(mjson::Json(1360));}
        if (CM(IsThrottleOverrideOvertime)() ){reasons.push_back(mjson::Json(1362));}
        if (CM(IsVehicleStationaryTooLongInUNP)() ){reasons.push_back(mjson::Json(1363));}
        if (CM(IsUNPPlanningFaultDisable)() ){reasons.push_back(mjson::Json(1364));}
        if (!CM(IsAutoDriveReady)() ){reasons.push_back(mjson::Json(1365));}
        if (!CM(IsUNPSwitchOn)() ){reasons.push_back(mjson::Json(1367));}
        if (CM(IsHODErrorNeedQuitToACC)() ){reasons.push_back(mjson::Json(1368));}
        if (CM(IsHandOffWarningTimeOut)() ){reasons.push_back(mjson::Json(1369));}
        if (CM(IsHMOActiveDuringNPLaneChange)() ){reasons.push_back(mjson::Json(1370));}
        if (CM(IsHMOActiveDuringInteraction)() ){reasons.push_back(mjson::Json(1371));}
        if (CM(IsHMOActiveNearSplitMergePoint)() ){reasons.push_back(mjson::Json(1372));}
        if (MREG_VAL_GET(od_timeout)){reasons.push_back(mjson::Json(1373));}
        if(!CM(IsMapOddValid)()){reasons.push_back(mjson::Json(1374));}
        if(CM(IsDriverBeltErrorOvertime)()){reasons.push_back(mjson::Json(1376));}
        if(CM(IsHdcErrorOvertime)()){reasons.push_back(mjson::Json(1377));}
        if(CM(IsABSTCSErrorOvertime)()){reasons.push_back(mjson::Json(1378));}
        if(CM(IsErrorFuncDiagRWSStsOvertime)()){reasons.push_back(mjson::Json(1379));}
        if(CM(IsControlFailsafeNeedQuit)()){reasons.push_back(mjson::Json(1380));}
        if(!CM(IsSendRouteOverLimitTenSeconds)()){reasons.push_back(mjson::Json(1384));}


        if(CM(IsCurrentDrivingOnUrban)()){
            if (CM(IsUNPRetainLaneChangePointMissed)() ){reasons.push_back(mjson::Json(1324));}
            if (!CM(Is7V4RSensorSetOK)() ) {reasons.push_back(mjson::Json(1313));}
            if (!CM(IsLidarSensorSetOK)() ) {reasons.push_back(mjson::Json(1314));}
            if (!CM(IsLidarServiceValid)()){reasons.push_back(mjson::Json(13141));}
            if (!CM(IsLidarCalibrationOK)()){reasons.push_back(mjson::Json(13142));}
            if (!CM(IsLidarHardwareOK)()){reasons.push_back(mjson::Json(13143));}
            if (!CM(IsLidarFailsafeOK)()){reasons.push_back(mjson::Json(13144));}
            if (CM(IsUNPPlanningFaultDowngrade)() ){reasons.push_back(mjson::Json(1358));}
            if (CM(IsLatestLaneChangePointDowngradeDelayTime)()) {reasons.push_back(mjson::Json(1381));}
        }

        if(CM(IsCurrentDrivingOnHighway)()){
            if (CM(IsDdldHnpRetainLaneChangePointMissed)()){ reasons.push_back(mjson::Json(1108)); }
            if (CM(IsEPSFailure)() ){reasons.push_back(mjson::Json(1134));}
            if (!CM(Is4V4RSensorSetOK)() ){reasons.push_back(mjson::Json(1128));}
            if (!CM(IsMDCanRetainHnp)() ){reasons.push_back(mjson::Json(1375));}
            if (CM(IsMissingRampDowngradeDelayTime)() ){reasons.push_back(mjson::Json(1382));}
        }




        if ((event_type != "NPToOFF") && !CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP)){reasons.push_back(mjson::Json(1399));}
        if (reasons.empty()) { reasons.push_back(mjson::Json(1300));}
    }

    else if(event_type == "APAToOFF") {
            if (CM(IsAPAPlanningCompleteFail)()) {
                reasons.push_back(mjson::Json(401));
            }
            if (CM(IsParkingQuitCmdFromFicm)()) {
                reasons.push_back(mjson::Json(402));
            }
            if (CM(IsInParkingStandby)() || CM(IsInParkingOff)()) {
                reasons.push_back(mjson::Json(403));
            }
            if (CM(IsSteeringOverride)()) {
                reasons.push_back(mjson::Json(404));
            }
            if (CM(IsGearIntervened)() ) {
                reasons.push_back(mjson::Json(405));
            }
            if (!CM(IsAutoDriveReady)() ) {
                reasons.push_back(mjson::Json(406));
            }
            if (!CM(IsExecutorShakeHandsOK)(FunctionMode::APA)) {
                reasons.push_back(mjson::Json(407));
            }
            if (CM(IsParkOvertime)()) {
                reasons.push_back(mjson::Json(408));
            }
            if (CM(IsPauseOvertime)()) {
                reasons.push_back(mjson::Json(409));
            }
            if (!CM(IsOnHighVoltage)()) {
                reasons.push_back(mjson::Json(410));
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
                ExecutorECUReason("APAToOFF",reasons);
            }
            if(!CM(IsSurrCameraOK)()){
                reasons.push_back(mjson::Json(41201));
            }
            if(!CM(IsUSSOK)()){
                reasons.push_back(mjson::Json(41202));
            }
            if (!CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)()) {
                reasons.push_back(mjson::Json(413));
            }
            if (CM(IsApaSpeedHigh)()) {
                reasons.push_back(mjson::Json(414));
            }
            if (!CM(IsIPDStatusOK)() || CM(IsDCFunctionalSafetyTriggered)()) {
                reasons.push_back(mjson::Json(415));
            }
            if (MREG_VAL_GET(suppress_ai_function)) {
                reasons.push_back(mjson::Json(417));
            }
            if (CM(IsFTPEgoposeErrorTriggered)()) {
                reasons.push_back(mjson::Json(438));
            }
            if (CM(IsAPASlopeOverLimit)() ) {
                reasons.push_back(mjson::Json(418));
            }
            if (CM(IsAPAPlanningCompleteOk)()){
                reasons.push_back(mjson::Json(419));
            }
            if (reasons.empty()) {
                reasons.push_back(mjson::Json(400));
            }
         }
    else if(event_type == "RADSToOFF") {
            if (!CM(IsHDCAPAOFF)()) {
                reasons.push_back(mjson::Json(1501));
            }
            if (CM(IsSCMActivated)() || CM(IsInWadeMode)() || CM(IsInTraceMode)()) {
                reasons.push_back(mjson::Json(1502));
            }
            if (CM(IsAPASlopeOverLimit)()) {
                reasons.push_back(mjson::Json(1503));
            }
            if (!CM(IsOnHighVoltage)()) {
                reasons.push_back(mjson::Json(1504));
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
                ExecutorECUReason("APAToOFF",reasons);
            }
            if (!CM(IsSurrCameraOK)()) {
                reasons.push_back(mjson::Json(1506));
            }
            if (!CM(IsUSSOK)()) {
                reasons.push_back(mjson::Json(1507));
            }
            if (!CM(IsActiveSafetyFunctionsOff)()) {
                reasons.push_back(mjson::Json(1508));
            }
            if (!CM(IsIPDStatusOK)()) {
                reasons.push_back(mjson::Json(1509));
            }
            if (CM(IsDCFunctionalSafetyTriggered)()) {
                reasons.push_back(mjson::Json(1510));
            }
            if (CM(IsSCMActivated)()) {
                reasons.push_back(mjson::Json(1511));
            }
            if(!CM(IsExecutorShakeHandsOK)(FunctionMode::APA) ){
                reasons.push_back(mjson::Json(1512));
            }
            if (!CM(IsAutoDriveReady)()) {
                reasons.push_back(mjson::Json(1513));
            }
            if (CM(IsFTPEgoposeErrorTriggered)()) {
                reasons.push_back(mjson::Json(1514));
            }
            if (CM(IsControlEgoposeErrorTriggered)()) {
                reasons.push_back(mjson::Json(1515));
            }
            if (CM(IsPlanningEgoposeErrorTriggered)()) {
                reasons.push_back(mjson::Json(1517));
            }
            if (CM(IsControlPlanningMsgErrorTriggered)()) {
                reasons.push_back(mjson::Json(1518));
            }
            if (CM(IsPNPPlanningCompleteOk)()){
                reasons.push_back(mjson::Json(1519));
            }
            if (CM(IsPNPPlanningRunningError)()){
                reasons.push_back(mjson::Json(1520));
            }
            if (CM(IsVehicleStationaryTimeout)()){
                reasons.push_back(mjson::Json(1521));
            }
            if (CM(IsRADSFuncActiveTimeout)()){
                reasons.push_back(mjson::Json(1522));
            }
            if (CM(IsSteeringOverride)()){
                reasons.push_back(mjson::Json(1523));
            }
            if (CM(IsGearIntervened)()){
                reasons.push_back(mjson::Json(1524));
            }
            if (CM(IsRADSSpeedHigh)()){
                reasons.push_back(mjson::Json(1525));
            }
            if (CM(IsRADSFuncPauseTimeout)()){
                reasons.push_back(mjson::Json(1526));
            }

            if (reasons.empty()) {
                reasons.push_back(mjson::Json(1500));
            }
         }
    else if(event_type == "LPNPCruisingToOFF" || event_type == "CannotEnterLPNPCruising"){
        if(reason_code > 0){
            reasons.push_back(mjson::Json(reason_code));
        }
        if(event_type == "LPNPCruisingToOFF"){
            if(CM(IsLPNPRetainCruisingSlopeOverLimit)()){
                reasons.push_back(mjson::Json(1611));
            }
            if(CM(IsPNPPlanningCompleteFail)()){
                reasons.push_back(mjson::Json(1612));
            }
            if(CM(IsLPNPCruisingRetainOverSpeed)()){
                reasons.push_back(mjson::Json(1613));
            }
            if(CM(IsLpnpCruisingEpbPulling)()){
                reasons.push_back(mjson::Json(1614));
            }
            if(!CM(IsExecutorShakeHandsOK)(FunctionMode::APA)){
                reasons.push_back(mjson::Json(1615));
            }
        }else if(event_type == "CannotEnterLPNPCruising"){
            if(!CM(IsTheSteeringWheelAligned)()){
                reasons.push_back(mjson::Json(1605));
            }
            if(!(MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP ||
                 MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::PNP )){
                    reasons.push_back(mjson::Json(1606));
            }
            if(CM(IsLPNPEnterCruisingSlopeOverLimit)()){
                reasons.push_back(mjson::Json(1607));
            }

            if(CM(IsLPNPCruisingOverSpeed)()){
                reasons.push_back(mjson::Json(1608));
            }
            if(!CM(IsLpnpEnterCruisingGearValid)()){
                reasons.push_back(mjson::Json(1609));
            }
            if(CM(IsThrottleOverride)()){
                reasons.push_back(mjson::Json(1610));
            }
        }
        if(!CM(IsDoorClosed)()){
            reasons.push_back(mjson::Json(1616));
        }
        if(!CM(IsPNPOnRoute)()){
            reasons.push_back(mjson::Json(1617));
        }
        if(!CM(IsOnHighVoltage)()){
            reasons.push_back(mjson::Json(1618));
        }
        if(!CM(IsLPNPExecutorECUOK)()){
            reasons.push_back(mjson::Json(1619));
        }
        if(!(CM(IsDriverPresent)() && CM(IsDriverBeltOk)())){
            reasons.push_back(mjson::Json(1620));
        }
        if(!CM(IsActiveSafetyFunctionsOff)()){
            reasons.push_back(mjson::Json(1621));
        }
        if(CM(IsInWadeMode)()){
            reasons.push_back(mjson::Json(1622));
        }
        if(CM(IsRCTBActivated)()){
            reasons.push_back(mjson::Json(1623));
        }
        if(CM(IsAEBActive)()){
            reasons.push_back(mjson::Json(1624));
        }
        if(reasons.empty()){
            reasons.push_back(mjson::Json(1600));
        }
    }

    else if(event_type == "CannotEnterACC")
    {
        //frequent problem in isgernralconditionok
        if(!CM(IsGearDriveApplied)()){reasons.push_back(mjson::Json(501));}
        if(CM(IsEPBApplied)()){reasons.push_back(mjson::Json(502));}
        if(!CM(IsDriverBeltOk)()){reasons.push_back(mjson::Json(503));}
        if(!CM(IsFrontWiperOK)()){reasons.push_back(mjson::Json(504));}
        if(CM(IsNonAPFunctionActivated)()){reasons.push_back(mjson::Json(505));}
        if(!CM(IsActivationSpeedWithinThreshold)(FunctionMode::ACC)){reasons.push_back(mjson::Json(506));}
        if(CM(IsAbnormalLatAcceleration)()){reasons.push_back(mjson::Json(507));}
        if(CM(IsFTPEgoposeErrorTriggered)()){reasons.push_back(mjson::Json(508));}
        if(CM(IsDCFunctionalSafetyTriggered)()){reasons.push_back(mjson::Json(509));}

        //standbydoublecheck
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(510));}
        if(!CM(IsExecutorECUOK)(FunctionMode::ACC, true)){reasons.push_back(mjson::Json(511));}
        if(!CM(IsSteeringAngleWithinThreshold)(FunctionMode::ACC)){reasons.push_back(mjson::Json(512));}
        if(!CM(IsFrontRadarNormal)()){reasons.push_back(mjson::Json(513));}

        //accready
        if(!CM(IsDriverSteeringTorqueWithinThreshold)()){reasons.push_back(mjson::Json(515));}
        //other conditions to enter accready
        if(!CM(IsFrontCameraNormal)()){reasons.push_back(mjson::Json(517));}
        if(!CM(IsCPPNodeReady)()){reasons.push_back(mjson::Json(518));}
        if(CM(IsControlFailsafe)()){reasons.push_back(mjson::Json(519));}
        if(CM(IsTirPressError)()){reasons.push_back(mjson::Json(520));}
        if(!CM(IsHDCHighWayOFF)()){reasons.push_back(mjson::Json(521));}
        if(CM(IsErrorFuncDiagRWSSts)()){reasons.push_back(mjson::Json(522));}
        if(CM(IsEPSFailure)()){reasons.push_back(mjson::Json(523));}
        if(CM(IsAirbagDeployed)()){reasons.push_back(mjson::Json(524));}
        if(CM(IsInTraceMode)()){reasons.push_back(mjson::Json(525));}
        if(CM(IsInWadeMode)()){reasons.push_back(mjson::Json(526));}
        if(MREG_VAL_GET(od_timeout)){reasons.push_back(mjson::Json(527));}
        if(CM(NeedWait)()){reasons.push_back(mjson::Json(528));}
        if(!CM(IsNotDriverBraking)() ){reasons.push_back(mjson::Json(529));}
        if(!CM(IsPilotIBSStatusOK)() ){reasons.push_back(mjson::Json(530));}
        if(!CM(IsIPDStatusOK)()){reasons.push_back(mjson::Json(531));}
        if(CM(IsABSOrTCSError)()){reasons.push_back(mjson::Json(532));}
        if(!CM(IsEspSwOn)()){reasons.push_back(mjson::Json(533));}
        if(CM(IsBackSlide)()){reasons.push_back(mjson::Json(534));}
        if(CM(IsFunctionSuppressed)()){reasons.push_back(mjson::Json(535));}
        if(CM(IsACCSwitchOn)()){reasons.push_back(mjson::Json(536));}
        if (reasons.empty()) {reasons.push_back(mjson::Json(500));}
    }

    else if(event_type == "CannotEnterCP")
    {
        //frequent problem in isgernralconditionok
        if(!CM(IsGearDriveApplied)()){reasons.push_back(mjson::Json(601));}
        if(CM(IsEPBApplied)()){reasons.push_back(mjson::Json(602));}
        if(!CM(IsDriverBeltOk)()){reasons.push_back(mjson::Json(603));}
        if(!CM(IsFrontWiperOK)()){reasons.push_back(mjson::Json(604));}
        if(CM(IsNonAPFunctionActivated)()){reasons.push_back(mjson::Json(605));}
        if(!CM(IsActivationSpeedWithinThreshold)(FunctionMode::CP)){reasons.push_back(mjson::Json(606));}
        if(CM(IsAbnormalLatAcceleration)()){reasons.push_back(mjson::Json(607));}
        if(CM(IsFTPEgoposeErrorTriggered)()){reasons.push_back(mjson::Json(608));}
        if(CM(IsDCFunctionalSafetyTriggered)()){reasons.push_back(mjson::Json(609));}

        //standbydoublecheck
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(610));}
        if(!CM(IsExecutorECUOK)(FunctionMode::CP, true)) {reasons.push_back(mjson::Json(611));}
        if(!CM(IsSteeringAngleWithinThreshold)(FunctionMode::CP)){reasons.push_back(mjson::Json(612));}
        if(!CM(IsFrontRadarNormal)()){reasons.push_back(mjson::Json(613));}
        if(!CM(IsHODStatusOK)()){reasons.push_back(mjson::Json(614));}

        //accready
        if(!CM(IsDriverSteeringTorqueWithinThreshold)()){reasons.push_back(mjson::Json(615));}

        //other conditions to enter accready
        if(!CM(IsFrontCameraNormal)()){reasons.push_back(mjson::Json(617));}
        if(!CM(IsCPPNodeReady)()){reasons.push_back(mjson::Json(618));}

        //pilotready
        if(CM(IsAbnormalLane)(false)){reasons.push_back(mjson::Json(619));}
        if(CM(IsLaneBoundaryMissingWithCPUnactivate)()){reasons.push_back(mjson::Json(620));}
        if(CM(IsCrossingLane)(false)){reasons.push_back(mjson::Json(621));}
        if(CM(IsSteeringOverride)()) {reasons.push_back(mjson::Json(622));}
        if(CM(IsControlFailsafe)()){reasons.push_back(mjson::Json(623));}
        if(CM(IsTirPressError)()){reasons.push_back(mjson::Json(624));}
        if(CM(IsLaneBoundaryMissingWithCPActivate)()){reasons.push_back(mjson::Json(625));}
        if(!CM(IsHDCHighWayOFF)()){reasons.push_back(mjson::Json(626));}
        if(CM(IsErrorFuncDiagRWSSts)()){reasons.push_back(mjson::Json(627));}
        if(!CM(IsCpMDCanEnterFunction)()){reasons.push_back(mjson::Json(628));}
        if(CM(IsEPSFailure)()){reasons.push_back(mjson::Json(629));}
        if(!CM(IsEPSResponseStatusOK)()){reasons.push_back(mjson::Json(630));}
        if(CM(IsABSOrTCSError)()){reasons.push_back(mjson::Json(631));}
        if(CM(IsPlanningOffsetOverLimit)()){reasons.push_back(mjson::Json(632));}
        if(CM(IsPilotEnterRelativeDegreeOverLimit)()){reasons.push_back(mjson::Json(633));}
        if(CM(IsPilotEnterCrossingLane)()){reasons.push_back(mjson::Json(634));}
        if(CM(IsPilotEnterAbnormalWidth)()){reasons.push_back(mjson::Json(635));}
        if(CM(IsCpEnterAbnormalLane)()){reasons.push_back(mjson::Json(636));}
        if(CM(IsFunctionSuppressed)()){reasons.push_back(mjson::Json(637));}
        if(CM(NeedWait)()){reasons.push_back(mjson::Json(638));}
        if(!CM(IsNotDriverBraking)() ){reasons.push_back(mjson::Json(639));}
        if(!CM(IsPilotIBSStatusOK)() ){reasons.push_back(mjson::Json(640));}
        if(!CM(IsIPDStatusOK)()){reasons.push_back(mjson::Json(641));}
        if(!CM(IsEspSwOn)()){reasons.push_back(mjson::Json(642));}
        if(CM(IsBackSlide)()){reasons.push_back(mjson::Json(643));}
        if(!CM(IsCPSwitchOn)()){reasons.push_back(mjson::Json(644));}

        if (reasons.empty()) {reasons.push_back(mjson::Json(600));}
    }

    else if(event_type == "CannotEnterNOA"){
        if(!CM(Is6V5RSensorSetOKForEnterHnp)()){
            if(!CM(Is6VSensorSetOK)()){reasons.push_back(mjson::Json(1201));}
            else if(!CM(Is5RSensorSetOK)()){reasons.push_back(mjson::Json(1202));}
        }
        if(CM(IsDuringCPLaneChange)()){reasons.push_back(mjson::Json(1203));}
        if(CM(IsMergePointWithinThreshold)()){reasons.push_back(mjson::Json(1204));}
        if(!CM(IsNavigationOn)()){reasons.push_back(mjson::Json(1205));}
        if(!CM(IsRoutingComplete)()){reasons.push_back(mjson::Json(1206));}
        if((CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsLocalizationOnMap)()) || (!CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsDDLDLocalizationOnMap)())){reasons.push_back(mjson::Json(1207));}
        if(!CM(IsHNPOnRoute)()){reasons.push_back(mjson::Json(1208));}
        if(CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsHDMapCheckOK)()){reasons.push_back(mjson::Json(1209));}
        if(CM(IsPilotEnterAbnormalWidth)()){reasons.push_back(mjson::Json(1210));}
        if(CM(IsHnpEnterLaneChangePointMissed)()){reasons.push_back(mjson::Json(1211));}
        if(!CM(IsEPSResponseStatusOK)()){reasons.push_back(mjson::Json(1212));}
        if(CM(IsHnpMapOddWithinThreshold)()){reasons.push_back(mjson::Json(1213));}
        if(!CM(IsHnpExecutorECUOK)()){reasons.push_back(mjson::Json(1214));}
        if(!CM(IsCurrentDrivingOnHighway)()){reasons.push_back(mjson::Json(1215));}
        if(CM(IsNPPlanningDiagInfoFault)(FunctionMode::HNP)){reasons.push_back(mjson::Json(1216));}
        if(!CM(IsHnpActivationSpeedWithinThreshold)()){reasons.push_back(mjson::Json(1217));}

        //frequent problem in isgernralconditionok
        if(CM(IsBackSlide)() || !CM(IsGearDriveApplied)()){reasons.push_back(mjson::Json(1218));}
        if(CM(IsEPBApplied)()){reasons.push_back(mjson::Json(1219));}
        if(!CM(IsDriverBeltOk)()){reasons.push_back(mjson::Json(1220));}
        if(!CM(IsFrontWiperOK)()){reasons.push_back(mjson::Json(1221));}
        if(CM(IsNonAPFunctionActivated)()){reasons.push_back(mjson::Json(1222));}
        if(CM(IsAbnormalLatAcceleration)()){reasons.push_back(mjson::Json(1223));}
        if(CM(IsFTPEgoposeErrorTriggered)()){reasons.push_back(mjson::Json(1224));}
        if(CM(IsDCFunctionalSafetyTriggered)()){reasons.push_back(mjson::Json(1225));}
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(1226));}
        if(!CM(IsSteeringAngleWithinThreshold)(FunctionMode::HNP)){reasons.push_back(mjson::Json(1227));}
        if(!CM(IsHODStatusOK)()){reasons.push_back(mjson::Json(1228));}

        //accready pilotready
        if(!CM(IsDriverSteeringTorqueWithinThreshold)()){reasons.push_back(mjson::Json(1229));}
        if(CM(IsLaneBoundaryMissingWithCPActivate)()){reasons.push_back(mjson::Json(1230));}
        if(CM(IsPilotEnterCrossingLane)()){reasons.push_back(mjson::Json(1231));}

        if(!CM(IsPilotIBSStatusOK)()){reasons.push_back(mjson::Json(1232));}
        if(CM(NeedWait)()){reasons.push_back(mjson::Json(1233));}
        if(CM(IsHNPCurrentInHDMAPRunningMode)() && CM(IsHDMAPToDDLDBoundaryReached)()){reasons.push_back(mjson::Json(1234));}
        if(CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsCurrentDrivingInMap)()){reasons.push_back(mjson::Json(1235));}
        if(CM(IsDrivingInEmergencyLane)()){reasons.push_back(mjson::Json(1236));}
        if(CM(IsHNPModeSwitchProcessing)()){reasons.push_back(mjson::Json(1237));}
        if(CM(IsFunctionSuppressed)()){reasons.push_back(mjson::Json(1238));}
        if(CM(IsAutoHoldActive)()){reasons.push_back(mjson::Json(1239));}
        if(CM(IsInStandStillWait)()){reasons.push_back(mjson::Json(1240));}
        if(CM(IsInWadeMode)()){reasons.push_back(mjson::Json(1241));}
        if(CM(IsInTraceMode)()){reasons.push_back(mjson::Json(1242));}
        if(CM(IsAirbagDeployed)()){reasons.push_back(mjson::Json(1243));}
        if(CM(IsEPSFailure)()){reasons.push_back(mjson::Json(1244));}
        if(CM(IsCloseToSplitMergePoint)()){reasons.push_back(mjson::Json(1245));}
        if(!CM(IsCurrentOnEnoughHighway)()){reasons.push_back(mjson::Json(1246));}
        if(CM(IsLaneBoundaryMissingWithCPUnactivate)()){reasons.push_back(mjson::Json(1247));}
        if(!CM(IsEspSwOn)()){reasons.push_back(mjson::Json(1248));}
        if(!CM(IsNotDriverBraking)()){reasons.push_back(mjson::Json(1249));}
        if(!CM(IsMapOddValid)()){reasons.push_back(mjson::Json(1250));}
        if(CM(IsHNPDiagFaultInhibitActivation)()){reasons.push_back(mjson::Json(1251));}
        if(!CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsHNPDDLDAvailable)()){reasons.push_back(mjson::Json(1252));}
        if(!CM(IsHNPCurrentInHDMAPRunningMode)() && !CM(IsCurrentDrivingInDDLDArea)()){reasons.push_back(mjson::Json(1253));}
        if(!CM(IsHNPCurrentInHDMAPRunningMode)() && CM(IsDDLDHNPUmatchInhibit)()){reasons.push_back(mjson::Json(1254));}
        if(MREG_VAL_GET(ld_timeout) || MREG_VAL_GET(od_timeout)){reasons.push_back(mjson::Json(1255));}
        if(CM(IsInWadeMode)() || CM(IsInTraceMode)() || CM(IsAirbagDeployed)()){reasons.push_back(mjson::Json(1256));}

        if (reasons.empty()) {reasons.push_back(mjson::Json(1200));}

    }

    else if(event_type == "CannotEnterNP"){
        if(!CM(IsUnpSteeringAngleWithinThreshold)()){reasons.push_back(mjson::Json(1401));}
        if(!CM(IsUnpActivationSpeedWithinThreshold)()){reasons.push_back(mjson::Json(1402));}
        if(CM(IsPilotEnterCrossingLane)()){reasons.push_back(mjson::Json(1403));}
        if(CM(IsAbnormalLatAcceleration)()){reasons.push_back(mjson::Json(1404));}
        if(CM(IsDuringCPLaneChange)()){reasons.push_back(mjson::Json(1405));}
        if((CM(IsUNPCurrentInHDMAPRunningMode)() && (CM(IsHdmapUnpMapOddWithinThreshold)() || CM(IsHdmapUnpUpgradeOddThresholdReached)())) || (CM(IsDdldUnpMapOddWithinThreshold)())){reasons.push_back(mjson::Json(1406));}

        if(!CM(IsNavigationOn)()){reasons.push_back(mjson::Json(1408));}
        if(!CM(IsRoutingComplete)()){reasons.push_back(mjson::Json(1409));}
        if((CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsLocalizationOnMap)()) || (CM(IsUNPCurrentInDDLDRunningMode)() && !CM(IsSDUNPLocalizationOnMap)())){reasons.push_back(mjson::Json(1410));}

        if(CM(IsUnpPlanningDiagInfoFault)()){reasons.push_back(mjson::Json(1412));}

        if(CM(IsBackSlide)()){reasons.push_back(mjson::Json(1414));}
        if(!CM(IsGearDriveApplied)()){reasons.push_back(mjson::Json(1415));}
        if(CM(IsEPBApplied)()){reasons.push_back(mjson::Json(1416));}
        if(!CM(IsEspSwOn)()){reasons.push_back(mjson::Json(1417));}
        if(!CM(IsDriverBeltOk)()){reasons.push_back(mjson::Json(1418));}
        if(!CM(IsFrontWiperOK)()){reasons.push_back(mjson::Json(1419));}
        if(CM(IsNonAPFunctionActivated)()){reasons.push_back(mjson::Json(1420));}
        if(!CM(IsIPDStatusOK)()){reasons.push_back(mjson::Json(1421));}
        if(!CM(IsPilotIBSStatusOK)()){reasons.push_back(mjson::Json(1422));}
        if(!CM(IsNotDriverBraking)()){reasons.push_back(mjson::Json(1423));}
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(1424));}
        if(!CM(IsUnpExecutorECUOK)()){reasons.push_back(mjson::Json(1425));}
        if(CM(NeedWait)()){reasons.push_back(mjson::Json(1426));}
        if(!CM(IsHODStatusOK)()){reasons.push_back(mjson::Json(1427));}
        if(!CM(IsDriverSteeringTorqueWithinThreshold)()){reasons.push_back(mjson::Json(1428));}

        if(CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsHDMapCheckOK)()){reasons.push_back(mjson::Json(1431));}
        if(CM(IsFunctionSuppressed)()){reasons.push_back(mjson::Json(1432));}
        if(!CM(IsEPSResponseStatusOK)()){reasons.push_back(mjson::Json(1436));}

        if(CM(IsInStandStillWait)()){reasons.push_back(mjson::Json(1438));}
        if(CM(IsInWadeMode)()){reasons.push_back(mjson::Json(1439));}
        if(CM(IsInTraceMode)()){reasons.push_back(mjson::Json(1440));}
        if(CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsHdmapUnpUpgradeOddThresholdReached)()){reasons.push_back(mjson::Json(1442));}

        if(CM(IsUNPCurrentInHDMAPRunningMode)() && !CM(IsCurrentDrivingInMap)()){reasons.push_back(mjson::Json(1444));}

        if(CM(IsFTPEgoposeErrorTriggered)()){reasons.push_back(mjson::Json(1446));}
        if(CM(IsDCFunctionalSafetyTriggered)()){reasons.push_back(mjson::Json(1447));}


        if(!CM(IsEnterUnpSatisfiedExtension)()){reasons.push_back(mjson::Json(1463));}
        if(CM(IsCancelNaviLaneChangeSuccess)()){reasons.push_back(mjson::Json(1464));}
        if(CM(IsChangeToOffRouteLaneSuccess)()){reasons.push_back(mjson::Json(1465));}
        if(CM(IsCancelIntersectionTurnSuccess)()){reasons.push_back(mjson::Json(1466));}

        if(!CM(IsMapOddValid)()){reasons.push_back(mjson::Json(1470));}
        if(!CM(IsMDCanEnterUnp)()){reasons.push_back(mjson::Json(1471));}
        if(CM(IsCurrentInTidalLane)()){reasons.push_back(mjson::Json(1472));}
        if(CM(IsAirbagDeployed)()){reasons.push_back(mjson::Json(1473));}
        if(CM(IsDDLDUNPUmatchInhibit)()){reasons.push_back(mjson::Json(1474));}
        if(MREG_VAL_GET(od_timeout)){reasons.push_back(mjson::Json(1475));}
        if(CM(IsControlFailsafe)()){reasons.push_back(mjson::Json(1479));}
        if(CM(IsTirPressError)()){reasons.push_back(mjson::Json(1480));}
        if(CM(IsErrorFuncDiagRWSSts)()){reasons.push_back(mjson::Json(1481));}
        if(CM(IsABSOrTCSError)()){reasons.push_back(mjson::Json(1482));}
        if(!CM(IsHDCHighWayOFF)()){reasons.push_back(mjson::Json(1483));}
        if(CM(IsInStandStillWait)()){reasons.push_back(mjson::Json(1484));}



        if(CM(IsCurrentDrivingOnUrban)()){
            if(!CM(Is9V5RSensorSetOK)()){reasons.push_back(mjson::Json(1429));}
            if(!CM(IsLidarSensorSetOK)()){reasons.push_back(mjson::Json(1430));}
            if(!CM(IsLidarServiceValid)()){reasons.push_back(mjson::Json(14301));}
            if(!CM(IsLidarCalibrationOK)()){reasons.push_back(mjson::Json(14302));}
            if(!CM(IsLidarHardwareOK)()){reasons.push_back(mjson::Json(14303));}
            if(!CM(IsLidarFailsafeOK)()){reasons.push_back(mjson::Json(14304));}

            if(CM(IsCurrentInInteraction)()){reasons.push_back(mjson::Json(1441));}
            if(CM(IsUNPEnterLaneChangePointMissed)()){reasons.push_back(mjson::Json(1469));}
            if(CM(IsUNPPlanningFaultDowngrade)()){reasons.push_back(mjson::Json(1467));}
            if(CM(IsUNPLatJerkInhibitActive)()){reasons.push_back(mjson::Json(1476));}
            if(CM(IsUNPRouteDeparture)()){reasons.push_back(mjson::Json(1477));}
            if(CM(IsUNPNearNextGuidanceInhibitActive)()){reasons.push_back(mjson::Json(1478));}
            if(CM(IsUNPNearTurnAroundInhibitActive)()){reasons.push_back(mjson::Json(1486));}
            if(CM(IsNotFollowNavigationRouteDelayTime)()){reasons.push_back(mjson::Json(1487));}


        }

        if(CM(IsCurrentDrivingOnHighway)()){
            if(CM(IsDrivingInEmergencyLane)()){reasons.push_back(mjson::Json(1236));}
            if(!CM(Is6V5RSensorSetOKForEnterHnp)()){
                if(!CM(Is6VSensorSetOK)()){reasons.push_back(mjson::Json(1201));}
                else if(!CM(Is5RSensorSetOK)()){reasons.push_back(mjson::Json(1202));}
            }
            if(CM(IsHnpEnterLaneChangePointMissed)()){reasons.push_back(mjson::Json(1211));}
            if(CM(IsMergePointWithinThreshold)()){reasons.push_back(mjson::Json(1204));}
            if(CM(IsEPSFailure)()){reasons.push_back(mjson::Json(1244));}
            if(CM(IsCloseToSplitMergePoint)()){reasons.push_back(mjson::Json(1245));}
            if(CM(IsMDCanEnterHnp)()){reasons.push_back(mjson::Json(1257));}
            
        }



        if (reasons.empty()) {reasons.push_back(mjson::Json(1400));}
    }
    else if(event_type == "TrytoEnterAPA")
    {
        MFF_LOG_INFO("Filter,TrytoEnterAPA");
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(701));}
        if(!CM(IsDriverPresent)()) {reasons.push_back(mjson::Json(702));}
        if(CM(IsAEBActive)()){reasons.push_back(mjson::Json(703));}
        if(!CM(IsSurrCameraOK)()){reasons.push_back(mjson::Json(70401));}
        if(!CM(IsUSSOK)()){reasons.push_back(mjson::Json(70402));}
        if(CM(IsFTPEgoposeErrorTriggered)()) {reasons.push_back(mjson::Json(705));}
        if(CM(IsDCFunctionalSafetyTriggered)()) {reasons.push_back(mjson::Json(706));}
        if (reasons.empty()) {return;}
    }
    else if(event_type == "APASetfunctionModeFailed"){reasons.push_back(mjson::Json(707));}
    else if(event_type == "APASwitchPlanningModeFailed"){reasons.push_back(mjson::Json(708));}
    else if(event_type == "APASetPlanningChangeModeFailed"){reasons.push_back(mjson::Json(709));}
    else if(event_type == "APAEnableAutodriveFailed"){
        if(!CM(IsControlRunningOk)()){reasons.push_back(mjson::Json(710));}
        else if(!CM(IsVehicleServiceRunningOk)()){reasons.push_back(mjson::Json(711));}
    }

    else if(event_type == "CannotChangeLane")
    {
        //iswiperandbeam
        if(!CM(Is6V5RSensorSetOK)()){
            if(!CM(Is6VSensorSetOK)()){reasons.push_back(mjson::Json(802));}
            else if(!CM(Is5RSensorSetOK)()){reasons.push_back(mjson::Json(804));}
        }
        if(!CM(IsLaneChangeSpeedWithinThreshold)()){reasons.push_back(mjson::Json(803));}
        if (reasons.empty()) {reasons.push_back(mjson::Json(800));}
    }

    else if(event_type == "WiperandHighBeamOn"){reasons.push_back(mjson::Json(801));}

    else if(event_type == "APAParkingInToPaused")
    {
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(901));}
        if(CM(IsObstacleAheadOvertime)()){reasons.push_back(mjson::Json(902));}
        if (reasons.empty()) {return;}
    }

    else if(event_type == "TryPausetoAPA")
    {
        if(!CM(IsDoorClosed)()){reasons.push_back(mjson::Json(903));}
        if(CM(IsObstacleAhead)()){reasons.push_back(mjson::Json(904));}
        if (reasons.empty()) {return;}
    }

    //preactive check
    //set cruise speed and timedistance
    else if(event_type == "SetCruiseSpeedFailed"){reasons.push_back(mjson::Json(1001));}

    //switch planning mode
    else if(event_type == "SwitchPlanningModeFailed"){reasons.push_back(mjson::Json(1002));}

    //set function mode
    else if(event_type == "SetfunctionModeFailed" ){
        MFF_LOG_INFO("IM_Filter, SetfunctionModeFailed, cmd_id:%d.",cmd_id);
        auto &all_responses = MREG_VAL_GET(command_responses);
        if (all_responses.find(cmd_id) == all_responses.end()) {
            MFF_LOG_INFO("IM_Filter,cmd_id not found.");
            return;}
        if(MREG_VAL_GET(command_responses).at(cmd_id).response_map[ModuleType::PLANNING] == false){reasons.push_back(mjson::Json(1003));}
        if(MREG_VAL_GET(command_responses).at(cmd_id).response_map[ModuleType::CONTROLLER] == false){reasons.push_back(mjson::Json(1004));}
        if(MREG_VAL_GET(command_responses).at(cmd_id).response_map[ModuleType::LOCALIZATION] == false){reasons.push_back(mjson::Json(1005));}
        if(MREG_VAL_GET(command_responses).at(cmd_id).response_map[ModuleType::PREDICTION] == false) {reasons.push_back(mjson::Json(1006));}
        if (reasons.empty()) {reasons.push_back(mjson::Json(1000));}
    }

    //enable autodrive
    else if(event_type == "EnableAutodriveFailed"){
        if(!CM(IsControlRunningOk)()){reasons.push_back(mjson::Json(1007));  SetInfoForCFDI("ICMWarning", 3);}
        else if(!CM(IsVehicleServiceRunningOk)()){reasons.push_back(mjson::Json(1008));}
        else{reasons.push_back(mjson::Json(1009));}       //eps_pilot_resp from L_controller_info
    }
    else if(event_type == "IPDStatusError"){reasons.push_back(mjson::Json(1010));}
    mjson::Json::object im_root{};
    // im_root["type"] = event_type;
    im_root["mff_debug_info"] = reasons;
    // im_root["reaserved"] = reserved_info;

    maf_std::Header im_info{};
    im_info.stamp = NOW_NS;
    uint32_t seq = MFF_MCORE::GenSequenceId();
    im_info.seq = seq;
    im_info.frame_id = ((mjson::Json)im_root).dump();
    // auto& im_instance = StateRoot::instance();
    MREG_PUBLISH(IM_MFFInfo, im_info);
    MREG_VAL_GET(im_filter).append(im_info.frame_id);
    MFF_LOG_INFO("Send IM_Filter Info,event_type:%s. reasons :%s", event_type.c_str(), im_info.frame_id.data());
}

void ProcessHNPSaftyNvaiMode(){
    static uint8_t pre_HNPSaftyNvaiMode = 0;
    static uint64_t WiperHighLevelCnt = 0;
    static uint64_t FogLghtOpenCnt  = 0;
    static uint64_t WiperLowLevelCnt = 0;
    static uint64_t FogLghtOFFCnt  = 0;
    static auto HNPSaftyNvaiModeActivetime = 0 ;
    if(pre_HNPSaftyNvaiMode == 3 ){
        MREG_VAL_GET(HNPSaftyNvaiMode) = 3;
    }
    if(CM(IsCurrentInHNPActiveState)() && MREG_VAL_GET(drive_style_val) == 1 && MREG_VAL_GET(HNPSaftyNvaiMode) != 3 && MREG_VAL_GET(HNPSaftyNvaiMode) != 1 && MREG_VAL_GET(HNPSaftyNvaiMode) != 2){
        MREG_VAL_GET(HNPSaftyNvaiMode) = 1;
        WiperHighLevelCnt = 0;
        FogLghtOpenCnt = 0;
    } else if (MREG_VAL_GET(HNPSaftyNvaiMode) == 1 && ((WiperHighLevelCnt >= 100 || FogLghtOpenCnt >= 300) ||
    (MREG_VAL_GET(navi_info_TrafficJam_Status) == 2 || MREG_VAL_GET(navi_info_TrafficJam_Status) ==3) || MREG_VAL_GET(navi_info_DistToTrafficjam) <= 300)){
        MREG_VAL_GET(HNPSaftyNvaiMode) = 2;
        WiperLowLevelCnt = 0;
        FogLghtOFFCnt = 0;
        if((WiperHighLevelCnt >= 100 || FogLghtOpenCnt >= 300)){
            SetNaviModeCmd(1);
        }else if(MREG_VAL_GET(navi_info_TrafficJam_Status) == 2 || MREG_VAL_GET(navi_info_TrafficJam_Status) ==3 || MREG_VAL_GET(navi_info_DistToTrafficjam) <= 300){
            SetNaviModeCmd(2);
        }
    } else if (WiperLowLevelCnt > 600 && FogLghtOFFCnt > 600 && (MREG_VAL_GET(navi_info_TrafficJam_Status) !=2) &&
    (MREG_VAL_GET(navi_info_TrafficJam_Status) !=3) &&  MREG_VAL_GET(navi_info_DistToTrafficjam) > 350 && MREG_VAL_GET(HNPSaftyNvaiMode) != 3) {
        MREG_VAL_GET(HNPSaftyNvaiMode) = 1;
        SetNaviModeCmd(0);
    } else if ((!CM(IsCurrentInHNPActiveState)() || MREG_VAL_GET(drive_style_val) != 1)  && MREG_VAL_GET(HNPSaftyNvaiMode) != 3){
        MREG_VAL_GET(HNPSaftyNvaiMode) = 0;
        MREG_VAL_GET(HNPSaftyNvaiModeActiveflag) = 0;
    } else if (MREG_VAL_GET(HNPSaftyNvaiMode) == 2 && MREG_VAL_GET(is_decrease_CruiseTimeDistance) == 1 ){
        MREG_VAL_GET(HNPSaftyNvaiMode) = 3;
        SetNaviModeCmd(0);
        pre_HNPSaftyNvaiMode = 3;
        MFF_LOG_INFO("0625_HNPSaftyNvaiModeenter Forbidden");
    }

    if(MREG_VAL_GET(HNPSaftyNvaiMode) == 1){
        static auto WiperHighLevel_timer = MREG_VAL_GET(current_timestamp_s);
        if (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts == 6){
            WiperHighLevelCnt++ ;
        } else if (MREG_VAL_GET(current_timestamp_s) - WiperHighLevel_timer > 60){
            WiperHighLevelCnt = 0;
            WiperHighLevel_timer = MREG_VAL_GET(current_timestamp_s);
        }
        if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RrFogLghtOn){
            FogLghtOpenCnt++;
        } else {
            FogLghtOpenCnt = 0;
        }
    } else if (MREG_VAL_GET(HNPSaftyNvaiMode) == 2){
        MFF_LOG_INFO("HNPSaftyNvaiModeenter active");
        if(MREG_VAL_GET(HNPSaftyNvaiModeActiveflag) == 0){
            HNPSaftyNvaiModeActivetime = MREG_VAL_GET(current_timestamp_ms);
            MREG_VAL_GET(HNPSaftyNvaiModeActiveflag) = 1;
        }
        if(MREG_VAL_GET(current_timestamp_ms) - HNPSaftyNvaiModeActivetime < 300){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({41, MSG_PRIOR.at(41)});
            MFF_LOG_INFO("HNPSaftyNvaiModeenter send warning 41 ");
        }
        if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts != 6){
            WiperLowLevelCnt++;
        } else{
            WiperLowLevelCnt = 0;
        }
        if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RrFogLghtOn){
            FogLghtOFFCnt = 0;
        } else {
            FogLghtOFFCnt++;
        }
        if (MREG_VAL_GET(cruise_time_distance) < 2){
            MREG_VAL_GET(cruise_time_distance) = 2;
        }
         MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
                    MREG_VAL_GET(cruise_time_distance) + 1);
        MFF_LOG_INFO("HNPSaftyNvaiMode: %d",MREG_VAL_GET(cruise_time_distance));
    }
    if(!CM(IsCurrentInHNPActiveState)()){
        MREG_VAL_GET(HNPSaftyNvaiModeActiveflag) = 0;
    }
    //MFF_LOG_INFO("0625_HNPSaftyNvaiMode: %d, WiperLowLevelCnt %ld , WiperHighLevelCnt %ld , FogLghtOpenCnt %ld ,FogLghtOFFCnt %ld, RrFogLghtOn %d ,FrtWiperMdSts %d ,navi_info_TrafficJam_Status%d,navi_info_DistToTrafficjam%d",
    //            MREG_VAL_GET(HNPSaftyNvaiMode),WiperLowLevelCnt,WiperHighLevelCnt,FogLghtOpenCnt,FogLghtOFFCnt,MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RrFogLghtOn,MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts,
    //            MREG_VAL_GET(navi_info_TrafficJam_Status),MREG_VAL_GET(navi_info_DistToTrafficjam));
}

void ExecutorECUReason(std::string event_type, mjson::Json::array& reasons){
    if (event_type == "ACCToOFF") {
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) != 0x00 ||
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(11301));
            }

            if(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts != 0x00){
                reasons.push_back(mjson::Json(11302));
            }

            if(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts != 0x00){
                reasons.push_back(mjson::Json(11303));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) != 0x00 ||
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(11304));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) != 0x00 ||
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(11305));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) != 0x00){
                reasons.push_back(mjson::Json(11306));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) != 0x00 ){
                reasons.push_back(mjson::Json(11307));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) != 0x00 ){
                reasons.push_back(mjson::Json(11308));
            }

            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) != 0x00 ){
                reasons.push_back(mjson::Json(11309));
            }

    } else if (event_type == "CPToOFF") {
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) != 0x00 ||
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21301));
            }
            if(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts != 0x00){
                reasons.push_back(mjson::Json(21302));
            }
            if(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts != 0x00){
                reasons.push_back(mjson::Json(21303));
            }
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) != 0x00 ||
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21304));
            }
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) != 0x00 ||
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21305));
            }
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) != 0x00){
                reasons.push_back(mjson::Json(21306));
            }

            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21307));
            }
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21310));
            }
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21308));
            }
            if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(21309));
            }
    } else if (event_type == "HNPToOFF") {
        // check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00 &&
        //         MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts == 0x00 &&
        //         MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) == 0x00;
    } else if (event_type == "APAToOFF") {
        if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x02) != 0x00) {
            reasons.push_back(mjson::Json(41106));
        }

        if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) != 0x00 ||
        (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) != 0x00){
                reasons.push_back(mjson::Json(41101));
        }

        if (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts != 0x00 ){
            reasons.push_back(mjson::Json(41102));
        }

        if(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts != 0x00){
            reasons.push_back(mjson::Json(41103));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x02) != 0x00){
            reasons.push_back(mjson::Json(41104));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x02) != 0x00){
            reasons.push_back(mjson::Json(41105));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x02) != 0x00){
            reasons.push_back(mjson::Json(41107));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x02) != 0x00){
            reasons.push_back(mjson::Json(41110));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts & 0x02) != 0x00){
            reasons.push_back(mjson::Json(41111));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) != 0x00){
            reasons.push_back(mjson::Json(41112));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) != 0x00){
            reasons.push_back(mjson::Json(41108));
        }
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts & 0x01) != 0x00){
            reasons.push_back(mjson::Json(41113));
        }
    } else if (event_type == "LDWPToOFF") {
        // check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x01) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
        //         (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00;
    }
}

uint32_t RequestCameraService(const uint32_t& command_type) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysCameraServiceRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;
    request.cmd.value = command_type;
    if (command_type == maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_START ||
        command_type == maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_STOP) {
        request.info.path = CFG_GET(calib.plac_image_path);
    }


    MREG_PUBLISH(MAF_CameraServiceRequest, request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::CAMERA_SERVICE] = false;
    MFF_LOG_INFO("%s triggered(cmd = %d), command_type(%d) ..", __FUNCTION__, seq, command_type);
    return seq;
}

uint32_t RequestACECameraServiceStart(const uint32_t& command_type) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysCameraServiceRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    auto vehicle_type = vehicle_variant_config.CE_14;
    bool is_stream = (0x2 == (vehicle_variant_config.CE_12 & 0x3));
    bool is_tg2 = (0 == (vehicle_variant_config.CE_12 & 0xC));
    bool is_orin_N = (0x40 == (vehicle_variant_config.CE_12 & 0x40));
    std::string vehicle_type_str = (vehicle_type == 0x1 ? "Lacar" :
                                    vehicle_type == 0x2 ? "Lbcar-M0":
                                    vehicle_type == 0x3 ? "Lamce-M1":
                                    vehicle_type == 0x4 ? (is_tg2 ? "Lccar-M0_tg2" : is_orin_N ? "Lccar-M0_9v" : "Lccar-M0"):
                                    vehicle_type == 0x5 ? (is_orin_N ? "Ldcar-M0_9v" : "Ldcar-M0"):
                                    vehicle_type == 0x6 ? "Lbcar-X1":
                                    vehicle_type == 0x7 ? "Lbcar-M1":
                                    vehicle_type == 0x13 ? "Lbcar-M2":
                                    vehicle_type == 0x14 ? "Ldcar-M1":
                                    vehicle_type == 0x15 ? "Lccar-M2":
                                    vehicle_type == 0x16 ? "Lccar-T1":
                                    vehicle_type == 0x17 ? "LBfcar-M0":
                                    vehicle_type == 0x8 ? "Lamce-M2":
                                    vehicle_type == 0xb ? "Lamce-M3":
                                    vehicle_type == 0xc ? (is_orin_N ? "Lccar-M1_9v" : "Lccar-M1"):
                                    vehicle_type == 0x40 ? "BNB":
                                    vehicle_type == 0x41 ? "CSUV-L2":
                                    vehicle_type == 0x42 ? "CNB-L2":
                                    "Lbcar-M0");
    bool is_rws = (vehicle_variant_config.CE_17 == 0x1);
    bool is_suspension = (vehicle_variant_config.CE_11 == 0x1);


    mjson::Json::object root{};
    root["project"] = "tianmashan";
    root["vehicle_type"] = vehicle_type_str;
    root["is_stream"] = is_stream;
    root["is_left_hand_drive"] = true;
    root["is_rws"] = is_rws;
    root["is_suspension"] = is_suspension;
    request.info.path = ((mjson::Json)root).dump();

    request.cmd.value = command_type;
    if (command_type == maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_START ||
        command_type == maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_STOP) {
        request.info.path = MREG_VAL_GET(mff_config).calib.plac_image_path;
    }


    MREG_PUBLISH(MAF_CameraServiceRequest, request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::CAMERA_SERVICE] = false;
    MFF_LOG_INFO("%s triggered(cmd = %d), command_type(%d) ..", __FUNCTION__, seq, command_type);
    return seq;
}

uint32_t CheckNodesHealth() {
    static bool has_apa_error_happend = false;
    if (!CM(IsCurrentInActiveState)() && !CM(IsCurrentInAPAActiveState)() && !CM(IsCurrentInRADSParkingActive)() &&
        !has_apa_error_happend) {
        MREG_VALMEM_SET(MFF_RTE_DiagnosticStatus_Internal, general_state, 0);
        return 0;
    }
    uint32_t ret = MFF_MCORE::CheckNodesHealth();

    bool vs_error = ret & 0x01;
    //control在APA下已经增加node status保护，走正常APA退出逻辑，不触发功能安全
    bool control_error = (ret & 0x02) && static_cast<bool>(CM(IsCurrentInActiveState)());
    bool ftp_error = ret & 0x04;
    bool egomotion_wheel_pulse_error = (ret & 0x08) && static_cast<bool>(CM(IsCurrentInAPAActiveState)());

    //APA下触发轮脉冲异常，持续停发心跳，下电恢复
    if(egomotion_wheel_pulse_error){
        has_apa_error_happend = true;
    }

    // TODO:接入MD后，vs,control,ftp心跳监控可通过MD实现
    bool fatal_failure = vs_error || control_error || ftp_error || egomotion_wheel_pulse_error || static_cast<bool>(CM(IsAllCameraISPError)());

    if (fatal_failure || has_apa_error_happend) {
        MREG_VALMEM_SET(MFF_RTE_DiagnosticStatus_Internal, general_state, 1);
        MFF_LOG_INFO("Module Error: vs:(%d), control:(%d), ftp:(%d), wheel_pulse:(%d)",
             (int)vs_error,(int)control_error,(int)ftp_error,(int)egomotion_wheel_pulse_error);
    } else {
        MREG_VALMEM_SET(MFF_RTE_DiagnosticStatus_Internal, general_state, 0);
    }
    return (vs_error) + (control_error << 1) + (ftp_error << 2) + (egomotion_wheel_pulse_error << 3);
}

void ResetReportTimeCounter() { return MFF_MCORE::ResetReportTimeCounter(); }

/*********************************** mpilot active warning related stuff
 * ***********************************/

void SetACCAutoToCPTimer() { return MFF_MCORE::SetACCAutoToCPTimer(); }
void ResetACCAutoToCPTimer() { return MFF_MCORE::ResetACCAutoToCPTimer(); }

void CheckSafetyModuleStatus() {
    const auto& config = CFG_GET(pilot.over_speed);
    if (!config.safetymodule_enable) {
        MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 0);
        return;
    }
    if(!MREG_VAL_GET(is_safetymodule_active) && CM(IsSpeedOverSetSpeed)()){
        MREG_VAL_SET(is_safetymodule_active, true);
        if(CM(IsCurrentInACCActiveState)() || CM(IsCurrentInHNPActiveState)()){
            SetInfoForCFDI("ACCToOFF", 24);
        } else if (CM(IsCurrentInPilotActiveState)()) {
            SetInfoForCFDI("CPToOFF", 24);
        }
    }

    static uint8_t count_overspeed = 0;
    if(MREG_VAL_GET(is_safetymodule_active)){
        if(count_overspeed < 5){
            count_overspeed++;
        }else{
            count_overspeed = 0;
            MREG_VAL_SET(is_safetymodule_active, false);
        }
    }

    static uint8_t last_override = 0;
    static uint8_t last_lanechange = 0;

    static uint64_t finish_override_time = 0;
    static uint64_t finish_lanechange_time = 0;

    bool enable_override = false;
    bool enable_lanechange = false;

    const auto& info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MREG_VAL_GET(cp_apa_planning_info);
    if (last_lanechange != UINT8_MAX && info.lane_change_status == UINT8_MAX) {
        finish_lanechange_time = NOW_US;
        MFF_LOG_DEBUG("[OverSpeed] finish lanechange.");
    }
    if (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI) != 0) {
        enable_lanechange = false;
    } else if (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI) == 0 &&
               NOW_US >
                   finish_lanechange_time + config.max_lanechange_debounce_time_sec * SEC_TO_US) {
        enable_lanechange = true;
        MFF_LOG_DEBUG("[OverSpeed] finish lanechange over 3s.");
    }
    last_lanechange = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI);

    if (last_override == 1 && MREG_VALMEM_GET(vehicleservice_info, throttle) == 0) {
        finish_override_time = NOW_US;
        MFF_LOG_DEBUG("[OverSpeed] finish override.");
    }
    if (MREG_VALMEM_GET(vehicleservice_info, throttle) == 1) {
        enable_override = false;
    } else if (MREG_VALMEM_GET(vehicleservice_info, throttle) == 0 &&
               NOW_US > finish_override_time + config.max_override_debounce_time_sec * SEC_TO_US) {
        enable_override = true;
        MFF_LOG_DEBUG("[OverSpeed] finish override over 6s.");
    }
    last_override = MREG_VALMEM_GET(vehicleservice_info, throttle);

    if((CM(IsCurrentInACCActiveState)() || CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInHNPActiveState)())
            && enable_override && enable_lanechange){
        MREG_VAL_GET(overspeedFlag) |= 0x1;
    } else {
        MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 0);
    }
    MFF_LOG_DEBUG("[OverSpeed] Lanechangests:%d. override:%d. Flag:%d.", enable_lanechange, enable_override, MREG_VAL_GET(overspeedFlag));
}
void MonitorIPDStatusOK(){
    static bool result = true;
    bool check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x00;

    if(check != result){
        result = check;
        if(!result){
            MFF_LOG_ERROR("[IPD] IPD is abnormal.");
            SendImFilterInfo("IPDStatusError");
        }else{
            MFF_LOG_INFO("[IPD] IPD is normal.");
        }
    }

}

void CheckParkingFusionDetailStatus(){
    node_status::NodeType parking_fusion = node_status::NodeType::MODULE_PARKING_FUSION;
    const uint32_t appear_cnt = CFG_GET(parking.parking_fusion_appear_debounce_cnt);
    const uint32_t disappear_cnt = CFG_GET(parking.parking_fusion_disappear_debounce_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD0), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD1), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD2), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD3), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD4), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD5), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD6), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD7), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD8), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFD9), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFDA), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(parking_fusion, static_cast<node_status::DetailStatus>(0xDFDB), appear_cnt, disappear_cnt);
}

void CheckDDParkingFusionDetailStatus(){
    node_status::NodeType dd_parking_fusion = node_status::NodeType::MODULE_DD_PARKING_FUSION;
    const uint32_t appear_cnt = CFG_GET(parking.dd_parking_fusion_appear_debounce_cnt);
    const uint32_t disappear_cnt = CFG_GET(parking.dd_parking_fusion_disappear_debounce_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE0), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE1), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE2), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE3), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE4), appear_cnt, disappear_cnt);
    MFF_MCORE::CheckDetailStatusWithDebounce(dd_parking_fusion, static_cast<node_status::DetailStatus>(0xDDE5), appear_cnt, disappear_cnt);
}

void SendParkingInfo() {
    if (CM(IsSlientSearchingEnable)() &&
        (MREG_VAL_GET(apa_status) != "apa_wait_in") && !CM(IsCurrentInAPAState)() &&
        (MREG_VAL_GET(apa_status) != "manual_apa_parking_in") ) {
        MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    }
    // 泊入wlc车位内，出现快捷泊车按键，需通知parking fusion改变开口方向，否则垂直车位会误识别为水平车位
    if (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.AIScnEngn) == 1) {
        SendSystemManagerInfoParking("manual_parking_in",
                                     MREG_VAL_GET(ego_parking_slot_id));
        SendStatusToParkingFusion(ParkingFusionRequestStatus::MANUAL_PARKING_IN, MREG_VAL_GET(ego_parking_slot_id));
    } else if (CM(IsUserChooseTargetSlot)()) {
        SendSystemManagerInfoParking(MREG_VAL_GET(apa_status),
                                     MREG_VAL_GET(chosen_parking_slot_id));
    } else if ((MREG_VAL_GET(lpnp_map_parking_space_code) > 0) && (MREG_VAL_GET(lpnp_mapping_parking_space_id) > 0)) {
        SendSystemManagerInfoParking(MREG_VAL_GET(apa_status),
                                           MREG_VAL_GET(lpnp_mapping_parking_space_id));
    } else {
        SendSystemManagerInfoParking(MREG_VAL_GET(apa_status),
                                     MREG_VAL_GET(suggested_parking_slot_id));
    }
}


uint32_t SetEPARunningMode() {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    MREG_VAL_SET(current_running_mode, RunningMode::PARKING_APA);
    maf_system_manager::ModuleControlCmdRequest stop_command{};
    stop_command.header.stamp = NOW_NS;
    stop_command.header.seq = seq;
    stop_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::PAUSE;

    maf_system_manager::ModuleControlCmdRequest resume_command{};
    resume_command.header.stamp = NOW_NS;
    resume_command.header.seq = seq;
    resume_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::RESUME;

    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    stop_command.running_mode.value = maf_system_manager::RunningModeEnum::PARKING;
    resume_command.running_mode.value = maf_system_manager::RunningModeEnum::PARKING;
    MREG_PUBLISH(MAF_PredictionControlRequest, stop_command);
    MREG_PUBLISH(MAF_WorldModelControlRequest, stop_command);
    MREG_PUBLISH(MAF_MapManagerControlRequest, stop_command);
    MREG_PUBLISH(MAF_LocalizationControlRequest, resume_command);
    MREG_PUBLISH(MAF_VisionPerceptionControlRequest, resume_command);
    MREG_PUBLISH(MAF_IMPlanningControlRequest, resume_command);
    MREG_PUBLISH(MAF_ParkingFusionControlRequest, resume_command);
    MREG_PUBLISH(MAF_ParkingWorldModelControlRequest, resume_command);

    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PREDICTION] = false;
    MREG_VAL_GET(command_responses)
    [seq].response_map[ModuleType::LOCALIZATION] = false;
    // MREG_VAL_GET(command_responses)
    // [seq].response_map[ModuleType::LPNP_MAPPING] = false;

    MREG_VAL_GET(command_responses)
    [seq].response_map[ModuleType::VISION_PERCEPTION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MREG_VAL_GET(command_responses)
    [seq].response_map[ModuleType::PARKING_FUSION] = false;
    MREG_VAL_GET(command_responses)
    [seq].response_map[ModuleType::PARKING_WORLDMODEL] = false;
    MFF_LOG_INFO("%s executed for epa, and cmd is (%d) ..", __FUNCTION__, seq);
    return seq;
}


uint32_t SetEPAFunctionMode(){
    MREG_VAL_SET(current_function_mode, FunctionMode::EPA);
    MREG_VAL_GET(asil_checker)->SetMode(FunctionMode::EPA);
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysEgoposeManagerRequest localization_request{};
    localization_request.header.stamp = NOW_NS;
    localization_request.header.seq = seq;
    localization_request.cmd.value =
        maf_system_manager::SystemCmdTypeEnum::EGOPOSE_MANAGER_FUNCTION_MODE;

    maf_system_manager::SysVehicleServiceRequest vehicleservice_request{};
    vehicleservice_request.header.stamp = NOW_NS;
    vehicleservice_request.header.seq = seq;
    vehicleservice_request.cmd.value =
        maf_system_manager::SystemCmdTypeEnum::VEHICLE_SERVICE_HIGHWAY_FUNCTION_MODE;

    maf_system_manager::SysPlanningRequest planning_request{};
    planning_request.header.stamp = NOW_NS;
    planning_request.header.seq = seq;
    planning_request.cmd.value =
        maf_system_manager::SystemCmdTypeEnum::PLANNING_HIGHWAY_FUNCTION_MODE;

    maf_system_manager::SysPredictionRequest prediction_request{};
    prediction_request.header.stamp = NOW_NS;
    prediction_request.header.seq = seq;
    prediction_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PREDICTION_FUNCTION_MODE;

    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;

    vehicleservice_request.highway_info.function_mode.value =
        maf_system_manager::FunctionModeEnum::APA;
    if (CM(IsApaModeRpaIn)() || CM(IsApaModeRpaOut)() || CM(IsInRPAStraightInOut)()) {  /// 扩张字段告诉VS是RPA
        vehicleservice_request.parking_info.function_mode.value = maf_system_manager::FunctionModeEnum::RPA;
    }
    planning_request.highway_info.function_mode.value =
        maf_system_manager::FunctionModeEnum::APA;
    MREG_PUBLISH(MAF_PlanningRequest, planning_request);
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = true;
    MFF_LOG_INFO("In epa phase, not check m-planning response.");
    localization_request.info.function_mode.value =
        maf_system_manager::FunctionModeEnum::APA;
    prediction_request.info.function_mode.value = maf_system_manager::FunctionModeEnum::APA;

    MREG_PUBLISH(MAF_LocalizationRequest, localization_request);
    MREG_PUBLISH(MAF_PredictionRequest, prediction_request);
    MREG_PUBLISH(MAF_VehicleServiceRequest, vehicleservice_request);

    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::LOCALIZATION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PREDICTION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::VEHICLE_SERVICE] = false;

    MFF_LOG_INFO("%s executed for mode (%d), and cmd is (%d) ..", __FUNCTION__,
                    static_cast<uint8_t>(FunctionMode::EPA), seq);
    return seq;
}

uint32_t SetEPARunningModeInUnderGround() {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_system_manager::ModuleControlCmdRequest resume_command{};
    resume_command.header.stamp = NOW_NS;
    resume_command.header.seq = seq;
    resume_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::RESUME;

    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    resume_command.running_mode.value = maf_system_manager::RunningModeEnum::PARKING;
    MREG_PUBLISH(MAF_IMPlanningControlRequest, resume_command);

    MFF_LOG_INFO("%s executed for epa, and cmd is (%d) ..", __FUNCTION__, seq);
    return seq;
}


uint32_t SetIMParkingWodeMode() {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_system_manager::ModuleControlCmdRequest resume_command{};
    resume_command.header.stamp = NOW_NS;
    resume_command.header.seq = seq;
    resume_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::RESUME;
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    resume_command.running_mode.value = maf_system_manager::RunningModeEnum::PARKING;
    MREG_PUBLISH(MAF_ParkingWorldModelControlRequest, resume_command);
    MREG_VAL_GET(command_responses)
    [seq].response_map[ModuleType::PARKING_WORLDMODEL] = false;
    MFF_LOG_INFO("%s executed for epa, and cmd is (%d) ..", __FUNCTION__, seq);
    return seq;
}

void ProcessConfirmLaneChangeStatus() {
    static uint64_t confirm_lane_change_warning_start_timestamp_ns = 0;
    if (CM(IsConfirmLaneChangeActived)()) {
        const auto& info = MREG_VAL_GET(unp_planning_info);
        const auto speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();

        MFF_LOG_INFO("ProcessConfirmLaneChangeStatus, confirm_lane_change_warning_start_timestamp_ns %ld is_merge_lc %d distance_to_merge_point %f",
                confirm_lane_change_warning_start_timestamp_ns, info.is_merge_lc, info.distance_to_merge_point);
        // start timer in confirm lane change start
        if (confirm_lane_change_warning_start_timestamp_ns == 0) {
            confirm_lane_change_warning_start_timestamp_ns = MREG_VAL_GET(current_timestamp_ns);
        }
        // send warnning info if lane change status keep 3s
        if (MREG_VAL_GET(confirm_lane_change_approved)) {
            MREG_VAL_SET(confirm_lane_change_warning, 0);
        } else if (
                info.is_merge_lc &&
                ((MREG_VAL_GET(current_timestamp_ns) >
                confirm_lane_change_warning_start_timestamp_ns +
                MREG_VALMEM_GET(mff_config, pilot.confirm_lane_change_force_confirm_time_sec) * SEC_TO_NS &&
                info.distance_to_merge_point < 0.0) || 
                (MREG_VAL_GET(current_timestamp_ns) > confirm_lane_change_warning_start_timestamp_ns + 0.1 * SEC_TO_NS &&
                info.distance_to_merge_point < MREG_VALMEM_GET(mff_config, pilot.confirm_lane_change_distance_to_merge_point_ttc_sec) * speed &&
                info.distance_to_merge_point > 0.0 ))
                ) {
            if (0 == info.lane_change_direction) {
                SetLaneChangeCmd(LaneChangeType::CONFIRM_APPROVED, LaneChangeDirection::LEFT);
            } else if (1 == info.lane_change_direction) {
                SetLaneChangeCmd(LaneChangeType::CONFIRM_APPROVED, LaneChangeDirection::RIGHT);
            }
            confirm_lane_change_warning_start_timestamp_ns = 0;
            MREG_VAL_SET(confirm_lane_change_approved, true);
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({46, MSG_PRIOR.at(46)});

        } else if (MREG_VAL_GET(current_timestamp_ns) >
                   confirm_lane_change_warning_start_timestamp_ns +
                        static_cast<uint64_t>(CFG_GET(pilot.confirm_lane_change_unacknowledged_warn_time_sec) *
                        static_cast<double>(SEC_TO_NS))) {
            confirm_lane_change_warning_start_timestamp_ns = 0;
            // send refuse command to planning once warning signal last more than 5s
            SetLaneChangeCmd(LaneChangeType::CONFIRM_TIMEOUT, LaneChangeDirection::LEFT);
        } else {
            MREG_VAL_SET(confirm_lane_change_warning, 1);
        }
    } else {
        // reset timer and stop warnning
        confirm_lane_change_warning_start_timestamp_ns = 0;
        MREG_VAL_SET(confirm_lane_change_approved, false);
        MREG_VAL_SET(confirm_lane_change_warning, 0);
    }
}

void CalculateHandsOffWarning() {
    auto& report = MREG_VAL_GET(warning_report);
    static double check_timestamp_s = 0.0;
    const auto& cm = CFG_GET(pilot.warning.hand_off.cm);
    auto is_hands_off_timer_reset = CM(IsHandsOn)() ||
                       CM_ENABLE(IsResetHandsOffMinSpeed, cm)() ||
                       CM_ENABLE(IsUserPressedButton, cm)() ||
                       CM_ENABLE(IsUserChangedLever, cm)();
    if (!is_hands_off_timer_reset && CM(IsHODStatusOK)()) {
        if (report.hands_on_flag) {
            report.hands_on_flag = false;
            report.hands_off_flag = true;
            report.hands_off_time_counter = 0;
            report.hands_on_time_counter = 0.0;
        } else if (!CM(IsPauseHandsOffMinSpeed)() &&
                   CM(IsCurrentInActiveState)() &&
                   !CM(IsCurrentInACCActiveState)()) {
            // count hands off time only in active state and also car is moving
            // MFF_LOG_INFO("IsHandsOn check result is false, and the situation is under
            // monitoring.");
            report.hands_off_time_counter += (NOW_S - check_timestamp_s);
        }
    } else {
        if (report.hands_off_flag) {
            report.hands_off_flag = false;
            report.hands_on_flag = true;
            report.hands_on_time_counter = 0.0;
            report.hands_off_time_counter = 0;
        } else {
            report.hands_on_time_counter += (NOW_S - check_timestamp_s);
        }
    }
    check_timestamp_s = NOW_S;
}


uint32_t SetEPAStoppingMode(){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::ModuleControlCmdRequest stop_command{};
    stop_command.header.stamp = NOW_NS;
    stop_command.header.seq = seq;
    stop_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::PAUSE;

    maf_system_manager::ModuleControlCmdRequest resume_command{};
    resume_command.header.stamp = NOW_NS;
    resume_command.header.seq = seq;
    resume_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::RESUME;
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;

    stop_command.running_mode.value = maf_system_manager::RunningModeEnum::MANUAL_DRIVING;
    resume_command.running_mode.value = maf_system_manager::RunningModeEnum::MANUAL_DRIVING;
    MREG_PUBLISH(MAF_IMPlanningControlRequest, stop_command);
    MFF_LOG_INFO("%s executed for epa, and cmd is (%d) ..", __FUNCTION__, seq);
    return seq;
}

uint32_t SendEPARequestToPlanning(uint32_t cmd, uint32_t parking_slot_id, uint32_t parking_out_direction) {
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlanningRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;
    request.cmd.value = cmd;
    request.parking_info.id = parking_slot_id;
    request.parking_info.mode.value =
        maf_system_manager::SysPlanningModeTypeForParking::PLANNING_APA;
    request.parking_info.parking_direction.value = parking_out_direction;
    MREG_PUBLISH(MAF_IMPlanningRequest, request);
    MREG_VAL_GET(im_command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(im_command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MFF_LOG_INFO("%s executed, and cmd is (%d), slot id(%d), direction(%d)..",
        __FUNCTION__, cmd, parking_slot_id, parking_out_direction);
    return seq;
}

void ActionEnterEPA(){
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
    if(MREG_VAL_GET(current_running_mode) == RunningMode::PARKING_LPNP){
        SetEPARunningModeInUnderGround();
        MFF_LOG_INFO("current in LPNP runningmode, not send apa runningmode.");
    }else{
        SetEPARunningMode();
    }
}

void ActionExitEPA(){
    uint32_t seq = EnableIMAutoDrive(false);
    SetEPAStoppingMode();
}

void ActionEPAToRADSConfirming(){
    // EPA TO RADS
    uint32_t seq = EnableIMAutoDrive(false);
    SetEPAStoppingMode();
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE));
    MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
}

void ActionEPAToRADSScanning(){
    // EPA TO RADS
    MREG_VAL_SET(epa_enter_rads_scanning, true);
    uint32_t seq = EnableIMAutoDrive(false);
    SetEPAStoppingMode();
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
}

void SendEPAMsg(){
    if (CM(IsInWadeMode)()){
        MFF_LOG_INFO("MFF => EPA: In Wade Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1B);
    }
    if (CM(IsInTraceMode)()){
        MFF_LOG_INFO("MFF => EPA: In Trace Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1A);
    }
    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => EPA: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x19);
    }
    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => EPA: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => EPA: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1E);
    }
    
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => EPA: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsVehicleStationary)()){
        MFF_LOG_INFO("MFF => EPA: Vehicle is not Stationary!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x16);
    }
    if (CM(IsEPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => EPA: slope is over limit!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x8000);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
            CM(IsInExtremeDriveState)()) {
        MFF_LOG_INFO("MFF => EPA: executor ECU failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x17);
    }
    if (!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => EPA: Not on High Voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1D);
    }
    if (!CM(IsChargerUnplugged)()){
        MFF_LOG_INFO("MFF => EPA: Charger Unplugged!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1C);
    }
}


void SendNSPMsg(){
 
    if (!CM(IsMDCanEnterNrp)()){
        MFF_LOG_INFO("MFF => NSP: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    if(CM(IsAPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => NSP: IsAPASlopeOverLimit!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x21);
    }
    if (CM(IsInWadeMode)()){
        MFF_LOG_INFO("MFF => NSP: In Wade Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1B);
    }
    if (CM(IsInTraceMode)()){
        MFF_LOG_INFO("MFF => NSP: In Trace Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1A);
    }

    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => NSP: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x19);
    }

    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => NSP: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1E);
    }
     if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => NSP: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => NSP: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() || !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() ||
        CM(IsInCampMode)() || CM(IsRCTBActivated)() || CM(IsAEBActivated)() || MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 20 ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
        !CM(IsLidarSensorSetOK)() || CM(IsInExtremeDriveState)() || !(MREG_VAL_GET(nrp_switch) && CM(IsVehicleHasLidar)())) {
        MFF_LOG_INFO("MFF => NSP: executor NSP failure!, nrp_switch:%d", (int)MREG_VAL_GET(nrp_switch));
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x23);
    }

    if (!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => NSP: Not on High Voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1D);
    }

    if(CM(IsChargingConnect)()){
        MFF_LOG_INFO("MFF => NSP: IsChargingConnect!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1c);
    }
}

uint32_t EnableIMAutoDrive(bool enable) {
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_framework_status::ModuleControl cmd{};
    cmd.header.stamp = NOW_NS;
    cmd.header.seq = seq;

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj lpnc{doc};

    lpnc.Set("lpnc", 1);
    cmd.header.frame_id = lpnc.Dump();

    cmd.action = enable ? maf_framework_status::ModuleControl::START
                        : maf_framework_status::ModuleControl::STOP;
    cmd.module_type.value = maf_framework_status::ModuleType::CONTROLLER;
    MREG_PUBLISH(IM_MAF_AutoDriveCommand, cmd);
    cmd.module_type.value = maf_framework_status::ModuleType::ENDPOINT;
    MREG_PUBLISH(MAF_AutoDriveCommand, cmd);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    // todo: need to check if is controller correctly reporting 'module status' and then enable the
    // check MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::CONTROLLER] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::VEHICLE_SERVICE] = false;
    MFF_LOG_INFO("%s executed with enable flag (%d), and cmd is (%d) ..", __FUNCTION__,
                 static_cast<uint8_t>(enable), seq);
    return seq;
}

void CalculateEPADistance(double front_dis, double rear_dis, bool to_right){
    double move_dis = (to_right) ? -15.0 : 15.0;
    const double vehicle_width_half = (to_right) ?
                - MREG_VAL_GET(vehicle_param).vehicle_width * 100 / 2.0 : MREG_VAL_GET(vehicle_param).vehicle_width * 100 / 2.0;
    const double vehicle_axle_dis = MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle * 100;
    const double vehicle_center_to_front_axle =
            (MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_front_bumper_to_front_axle) * 100;
    const double vehicle_center_to_rear_axle =
            (MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle) * 100;
    //received distance: left(postive), right(negative)
    //recommend distance: left(negative), right(postive)
    double front_dis_result = move_dis;
    double rear_dis_result = move_dis;
    if((std::abs(rear_dis - front_dis) < 0.001) ||
        (vehicle_center_to_front_axle + vehicle_center_to_rear_axle < 0.001)){
        front_dis_result = move_dis;
        rear_dis_result = move_dis;
        MFF_LOG_INFO("CalculateEPADistance is not available, send fix distance:%f. front_axle_dis:%f. rear_axle_dis:%f.",
                        move_dis, vehicle_center_to_front_axle, vehicle_center_to_rear_axle);
    }else{
        double diff_front = (rear_dis - front_dis) / (vehicle_center_to_front_axle + vehicle_center_to_rear_axle) *  vehicle_center_to_front_axle;
        double diff_rear =  (rear_dis - front_dis) / (vehicle_center_to_front_axle + vehicle_center_to_rear_axle) *  vehicle_center_to_rear_axle;
        double angle = std::atan2(std::abs(rear_dis - front_dis),std::abs(vehicle_axle_dis));
        double center_to_wheel_dis = vehicle_width_half / cos(angle);
        front_dis_result = move_dis - vehicle_width_half - diff_front + center_to_wheel_dis;
        rear_dis_result = move_dis - vehicle_width_half + diff_rear + center_to_wheel_dis;
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = -static_cast<int>(front_dis_result);
    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = -static_cast<int>(front_dis_result);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = -static_cast<int>(rear_dis_result);
    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = -static_cast<int>(rear_dis_result);
    MREG_VALMEM_GET(epa_info,center_distance) = -static_cast<int>(move_dis);
    MFF_LOG_INFO("Send EPA distance to ICM, front_dis:%f, rear_dis:%f.", front_dis_result, rear_dis_result);
}

void CalculateEPADistance2Version(double front_dis, double rear_dis, bool to_right){
    double move_dis = (to_right) ? -15.0 : 15.0;
    const double vehicle_width_half = (to_right) ?
                - MREG_VAL_GET(vehicle_param).vehicle_width * 100 / 2.0 : MREG_VAL_GET(vehicle_param).vehicle_width * 100 / 2.0;
    const double vehicle_axle_dis = MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle * 100;
    const double vehicle_center_to_front_axle =
            (MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_front_bumper_to_front_axle) * 100;
    const double vehicle_center_to_rear_axle =
            (MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle) * 100;
    //received distance: left(postive), right(negative)
    //recommend distance: left(negative), right(postive)
    double front_dis_result = move_dis;
    double rear_dis_result = move_dis;
    if((std::abs(rear_dis - front_dis) < 0.001) ||
        (vehicle_center_to_front_axle + vehicle_center_to_rear_axle < 0.001)){
        front_dis_result = front_dis;
        rear_dis_result = front_dis;
        move_dis = front_dis;
        MFF_LOG_INFO("CalculateEPADistance is not available, send fix distance:%f. front_axle_dis:%f. rear_axle_dis:%f.",
                        move_dis, vehicle_center_to_front_axle, vehicle_center_to_rear_axle);
    }else{
        double diff_front = (rear_dis - front_dis) / (vehicle_center_to_front_axle + vehicle_center_to_rear_axle) *  vehicle_center_to_front_axle;
        double diff_rear =  (rear_dis - front_dis) / (vehicle_center_to_front_axle + vehicle_center_to_rear_axle) *  vehicle_center_to_rear_axle;
        double angle = std::atan2(std::abs(rear_dis - front_dis),std::abs(vehicle_axle_dis));
        double center_to_wheel_dis = vehicle_width_half / cos(angle);
        front_dis_result = front_dis;
        rear_dis_result = rear_dis;
        move_dis = front_dis_result + vehicle_width_half + diff_front - center_to_wheel_dis;
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = -static_cast<int>(front_dis_result / 2.0);
    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = -static_cast<int>(front_dis_result);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = -static_cast<int>(rear_dis_result / 2.0);
    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = -static_cast<int>(rear_dis_result);
    MREG_VALMEM_GET(epa_info,center_distance) = -static_cast<int>(move_dis);
    MFF_LOG_INFO("Send EPA_2nd distance to ICM, front_dis:%d, rear_dis:%d. center_dis:%d.",
                    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis), MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis), MREG_VALMEM_GET(epa_info,center_distance));
}

void SendStartMsg(){
    static uint64_t send_start_msg_timestamps_ns = 0;
    static bool is_sent_start_msg = false;
    bool calm_down_condition = (NOW_NS - send_start_msg_timestamps_ns) > 5.0 * SEC_TO_NS;
    if( MREG_VAL_GET(start_reminder_switch) && !is_sent_start_msg &&
        calm_down_condition && CM(IsNeedToSendStartMsg)() && !MREG_VALMEM_GET(start_msg_info, gear_switched)){
        MREG_VALMEM_SET(start_msg_info, start_msg, 6);
        MFF_LOG_INFO("Send Start Msg at traffic light. start_msg:%d.",
                    MREG_VALMEM_GET(start_msg_info, start_msg));
        send_start_msg_timestamps_ns = NOW_NS;
        is_sent_start_msg = true;
    }


    if(!CM(IsVehicleStationary)()){
        MREG_VALMEM_GET(start_msg_info, front_car_start) = false;
        MREG_VALMEM_GET(start_msg_info, front_car_start_timestamp_ns) = NOW_NS;
        MREG_VALMEM_GET(start_msg_info, red_to_green) = false;
        MREG_VALMEM_GET(start_msg_info, red_to_green_ddld) = false;
        MREG_VALMEM_GET(start_msg_info, gear_switched) = false;
        is_sent_start_msg = false;
        MREG_VALMEM_GET(start_msg_info, front_car_overspeed_start_timestamp_ns) = NOW_NS;
        MREG_VALMEM_SET(start_msg_info, has_car_ahead, false);
        MREG_VALMEM_SET(start_msg_info, get_stationary_object, false);
    }

    MFF_LOG_DEBUG("[StartMsg]:has_car_ahead:%d. front_car_start:%d. front_car_start_timestamp_ns:%lu."
                    "send_start_msg_timestamps_ns:%lu, is_sent_start_msg:%d. front_car_overspeed_start_timestamp_ns:%lu.",
                    MREG_VALMEM_GET(start_msg_info, has_car_ahead),
                    MREG_VALMEM_GET(start_msg_info, front_car_start),
                    MREG_VALMEM_GET(start_msg_info, front_car_start_timestamp_ns),
                    send_start_msg_timestamps_ns, is_sent_start_msg,
                    MREG_VALMEM_GET(start_msg_info, front_car_overspeed_start_timestamp_ns));

}

void SetAIPilotSysStsInHMO(FunctionMode mode){
    auto& ai_pilot_sts = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts);
    if(mode == FunctionMode::CP){
        ai_pilot_sts = 0x4;
        if(CM(IsInHMOMode)()){
            ai_pilot_sts = 0x5;
        }
        if((ai_pilot_sts == 0x5) && CM(IsNotInHMOMode)()){
            ai_pilot_sts = 0x4;
        }
    }else if(mode == FunctionMode::HNP || mode == FunctionMode::HNP_FAKE){
        ai_pilot_sts = 0x7;
        if(CM(IsInHMOMode)()){
            ai_pilot_sts = 0xF;
        }
        if((ai_pilot_sts == 0xF) && CM(IsNotInHMOMode)()){
            ai_pilot_sts = 0x7;
        }
    }else if(mode == FunctionMode::UNP || mode == FunctionMode::UNP_FAKE){
        ai_pilot_sts = CM(IsCurrentDrivingOnHighway)() ? 0x7 : 0xD;
        if(CM(IsInHMOMode)()){
            ai_pilot_sts = 0xF;
        }
        if((ai_pilot_sts == 0xF) && CM(IsNotInHMOMode)()){
            ai_pilot_sts = CM(IsCurrentDrivingOnHighway)() ? 0x7 : 0xD;
        }
    }
}

float CalculateEPAAngle(double front_wheel_horizontally_dis_, double rear_wheel_horizontally_dis_, bool move_to_right){
        double relative_yaw = std::atan2(front_wheel_horizontally_dis_ -rear_wheel_horizontally_dis_,
                                (MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle)*100.0);
        relative_yaw = relative_yaw * 180.0 / M_PI;
        return static_cast<float>(relative_yaw);
}


void DowngradeDecCruiseSpeed(){
    const auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    const auto& config = MREG_VALMEM_GET(mff_config, pilot);
    if(MREG_VAL_GET(downgrade_dec_cruise_speed_flag)){
        MREG_VAL_GET(cruise_speed) = -1;
        const int target_speed_last = MREG_VAL_GET(target_speed_last);
        int target_speed = std::min(target_speed_last, MREG_VAL_GET(HMI)->vehicle_speed_kph() - 10);
        target_speed = clamp(target_speed, config.min_cruise_speed_kph, config.max_cruise_speed_kph);
        MFF_LOG_INFO("DowngradeDecCruiseSpeed-downgrade_dec_cruise_speed_flag is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
        MREG_VAL_GET(downgrade_dec_cruise_speed_flag) = false;
    }

    if(MREG_VAL_GET(hnp_failsafe_downgrade_inhibit_flag)){
        MREG_VAL_GET(cruise_speed) = -1;
        const int target_speed_last = MREG_VAL_GET(target_speed_last);
        int target_speed = std::min(60, std::min(target_speed_last, MREG_VAL_GET(HMI)->vehicle_speed_kph() - 10));
        target_speed = clamp(target_speed, config.min_cruise_speed_kph, config.max_cruise_speed_kph);
        MFF_LOG_INFO("DowngradeDecCruiseSpeed-hnp_failsafe_downgrade_inhibit_flag is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
        MREG_VAL_GET(hnp_failsafe_downgrade_inhibit_flag) = false;
    }
}
void SendCPPlanningInfo(){
    if(MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1
        && MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0 && CM(IsVehicleStationary)()){

        if(!CM(IsTrafficlightStartStopFunctionOn)()) {
            MREG_VALMEM_SET(start_stop_reminder_report, forcestopflag, 1);
            MFF_LOG_INFO("start_stop_reminder: set forcestopflag 1 ");
        }
        if(!CM(IsTrafficlightStartStopFunctionOn)() && MREG_VAL_GET(in_standstill_wait)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
            MFF_LOG_INFO("start_stop_reminder: IsTrafficlightStartStopFunctionOn check false. Vehicle is about truning in standstill, send msg 57.");
            MREG_VALMEM_SET(start_stop_reminder_report, Trfclghtfnswsts, 100);
        }
    } else{
        if(CM(IsTrafficlightStartStopFunctionOn)()){
        MREG_VALMEM_SET(start_stop_reminder_report, Trfclghtfnswsts, 103);
        }else{
        MREG_VALMEM_SET(start_stop_reminder_report, Trfclghtfnswsts, 100);
        }
    }
    if(MREG_VALMEM_GET(start_stop_reminder_report, Trfclghtfnswsts) != MREG_VALMEM_GET(start_stop_reminder_report, pre_Trfclghtfnswsts)){
            SetTraffficFnToPlanning(MREG_VALMEM_GET(start_stop_reminder_report, Trfclghtfnswsts));
    }
    MREG_VALMEM_GET(start_stop_reminder_report, pre_Trfclghtfnswsts) = MREG_VALMEM_GET(start_stop_reminder_report, Trfclghtfnswsts);
    if(!CM(IsVehicleStationary)()){
         MREG_VALMEM_SET(start_stop_reminder_report, forcestopflag, 0);
    }
}

void SetMFFConfigSwitchToPlanning(){
    uint32_t switch_value = 0;
    if(MREG_VALMEM_GET(mff_config_switch, confluencelanechangestate) == true){
        switch_value |= (1U << 0);
    } else {
        switch_value &= ~(1U << 0);
    }
    if(MREG_VALMEM_GET(mff_config_switch, takeadvantageavoidstate) == true){
        switch_value |= (1U << 1);
    } else {
        switch_value &= ~(1U << 1);
    }
    if(MREG_VALMEM_GET(mff_config_switch, lanechangeavoidstate) == true){
        switch_value |= (1U << 2);
    } else {
        switch_value &= ~(1U << 2);
    }
    
    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){
        switch_value = 0;
    }
    

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    root.Set("mff_switch", switch_value);
    maf_std::Header info{};
    info.stamp = NOW_NS;
    info.frame_id = root.Dump();
    MREG_PUBLISH(MAF_PlanningRequest, info);
    MFF_LOG_INFO("send planning info switch %d",switch_value);
}

void SetActiveRearWheelSwitchToPlanning() {
    bool active_rear_wheel_switch = false;
    bool rwssts = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts & 1) != 0;;
    if((MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req == 1 || MREG_VAL_GET(incredible_chassis_switch) == 1) && rwssts == false){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus23.ReservedSubElement_u8 = 1;
        active_rear_wheel_switch = true;
    } else if ((MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req == 1 || MREG_VAL_GET(incredible_chassis_switch) == 1) && rwssts == true){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus23.ReservedSubElement_u8 = 5;
    } else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus23.ReservedSubElement_u8 = 0;
    }
    MFF_LOG_INFO("MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts %d",MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts);

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    root.Set("active_rear_wheel_switch", active_rear_wheel_switch);
    std::string switch_info = root.Dump();
    uint32_t seq = MFF_MCORE::SendSwitchToPlanning(switch_info);
    MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
}

void SendETCSwitchToPlanning() {
    uint8_t etc_switch = 0;
    if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 == 1){
        etc_switch = 1;
    }
    MFF_LOG_INFO("REG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 %d",MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9);

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    root.Set("toll_pass_switch", etc_switch);
    std::string switch_info = root.Dump();
    uint32_t seq = MFF_MCORE::SendSwitchToPlanning(switch_info);
    MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
}

void SendAESStatus(uint8_t state) {
    
    maf_std::Header request{};
    request.stamp = NOW_NS;
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    JsonObj aes_status{doc};
    aes_status["status"] = static_cast<uint8_t>(state);
    aes_status["aes_function_mode"] = 2;
    aes_status["function_operation_mode"] = 3;
    root["aes_status"] = aes_status;
    request.frame_id = root.Dump();
    MREG_PUBLISH(MAF_AESRequest, request);
    MFF_LOG_INFO("MAF_AESRequest %s",root.Dump());
    
}

uint32_t SetTraffficFnToPlanning(uint8_t type){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlanningRequest cmd{};
    cmd.header.stamp = NOW_NS;
    cmd.header.seq = seq;
    cmd.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_HIGHWAY_START_STOP;
    cmd.highway_info.start_stop_cmd.value = static_cast<uint8_t>(type);
    MREG_PUBLISH(MAF_PlanningRequest, cmd);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MFF_LOG_INFO("%s executed, and cmd is (%d) .. traffic_light_info:%d.", __FUNCTION__, seq, type);
    return seq;
}

void SendHMIWithDebounce(bool condition, uint8_t message_coding, uint8_t debounce_frame_count, bool& sent_msg, uint64_t& count){
    if(condition){
        bool sent_msg = true;
    }
    if(sent_msg){
        if(count < debounce_frame_count){
            count ++;
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({message_coding, MSG_PRIOR.at(message_coding)});
            MFF_LOG_INFO("Send msg: %d. frame_count: %lu.", message_coding, count);
        }else{
            sent_msg = false;
        }
    }else{
        count = 0;
    }
}

void SyncAPAMsgtoLPNP(){
    MREG_VALMEM_GET(lpnp_report, lpnp_parking_warning) = MREG_VALMEM_GET(apa_report, ai_parking_warning);
}

void CruisingFailureWarning(){

    if(!CM(IsPNPOnRoute)()){//定位丢失超过10m
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_5A_PATH_LOCATION_LOST_PLEASE_TAKE_OVER));
        MFF_LOG_INFO("Cruising,warning:0x5A, is not on route.");

    }else if(CM(IsPNPPlanningCompleteFail)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_58_UNABLE_TO_PASS_PLEASE_TAKE_OVER));
        MFF_LOG_INFO("Cruising,warning:0x58, PNPPlanningCompleteFail.");

    }else if(!CM(IsLPNPExecutorECUOK)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x91);
        MFF_LOG_INFO("Cruising,warning:0x91,ecu error.");

    }else if(MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_AND_NO_OTHER_PARKING_SPACES_AVAILABLE ||
    (MREG_VALMEM_GET(lpnp_report,is_target_parking_space) &&
    MREG_VALMEM_GET(pnp_planning_info, distance_to_destination) <= 0.5 &&
    MREG_VALMEM_GET(parking_report, parking_space_status)!= LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED &&
    MREG_VALMEM_GET(parking_report, parking_space_status)!= LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_BUT_OTHER_PARKING_SPACES_AVAILABLE)){

        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x55);
        MFF_LOG_INFO("Cruising,warning:0x55,Spcnotsts Other Spcnot Rconmd.");

    }else if(CM(IsSteeringOverride)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_22_AUTO_PARKING_CANCEL_TAKE_OVER_PLEASE));
        MFF_LOG_INFO("Cruising,warning:0x22,Is Steering Intervened.");

    }else if(!CM(IsFourDoorsClosed)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
        MFF_LOG_INFO("Cruising,warning:0x2C,Doors Open.");

    }else if (CM(IsTrunkOpen)()) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
        MFF_LOG_INFO("Cruising,warning:0x1A, Is Trunk Open.");

    }else if (CM(IsBonnetOpen)()) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
        MFF_LOG_INFO("Cruising,warning:0x1B, Is Bonnet Open.");

    }else if(CM(IsLPNPCruisingQuitCmdFromSCU)()||CM(IsGearIntervened)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x8C);
        MFF_LOG_INFO("Cruising,warning:0x8C,sheft level intervene auto parking cancel.");

    }else if(!CM(IsDriverBeltOk)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_76_BELT_RLEASE_PLEASE_TAKE_OVER));
        MFF_LOG_INFO("Cruising,warning:0x76,Driverbelt is not ok.");

    }else if(CM(IsDriverBraking)() || CM(IsCruisingBreakPedalOverlimit)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_75_BRAKE_PLEASE_TAKE_OVER));
        MFF_LOG_INFO("Cruising,warning:0x75,DriverBraking:%d,BreakPedal:%f.",MREG_VALMEM_GET(vehicleservice_info, brake),MREG_VAL_GET(chassis_report_widget)->GetBrakePedalInput());

    }else if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM)&&
        MREG_VALMEM_GET(pnp_planning_info, distance_to_destination)< 10.0){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_47_PARKING_IN_FAILED_DOUWANT_TO_CONTINUE_SEARCH_PARKING_SPACE));
        MFF_LOG_INFO("Cruising,warning:0x47,Parking In Failed Do U Want To Continue Search Parking Space.");

    }else if(CM(IsLPNPRetainCruisingSlopeOverLimit)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x74);
        MFF_LOG_INFO("Cruising,warning:0x74,slope overlimit.");

    }else if(!CM(IsChargerUnplugged)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
        MFF_LOG_INFO("Cruising,warning:0x9,IsChargerUnplugged.");

    }else if(CM(IsLPNPCruisingQuitCmdFromSCU)()|| CM(IsParkingQuitCmdFromFicm)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0xAE);
        MFF_LOG_INFO("Cruising,warning:0xAE,Is LPNP Cruising Quit Cmd From SCU.");

    }else {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_8_VEHICLE_SELF_TEST_FAILURE_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
        MFF_LOG_INFO("Cruising,warning:0x8,Vehicle Self Test Failure Auto Parking Has Exited Take Over Please.");
    }
}


void MappingFailureWarning(){

    if(CM(IsCurrentInRADSActiveState)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
        MFF_LOG_INFO("mapping fail,warning:0x96,rads failed");

    }else if(CM(IsCurrentInAPAParkingOut)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0C);
        MFF_LOG_INFO("mapping fail,warning:0x0C,Parking out failed");

    }else if(CM(IsCurrentInAPAParkingIn)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_63_AVP_FUNCTION_FAILED));
        MFF_LOG_INFO("mapping fail,warning:0x63,Parking in failed");

    }

    if (CM(IsLPNPMappingOverSpeed)()) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
        MFF_LOG_INFO("mapping fail,warning:0x18,vehicle speed high auto parking cancel");

    }else if(CM(IsGearIntervened)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
        MFF_LOG_INFO("mapping fail,warning:0x13, sheft level intervene auto parking cancel.");

    }else if(CM(IsSteeringOverride)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x11);
        MFF_LOG_INFO("mapping fail, warning:0x11, Is Steering Intervened.");

    }else if(!CM(IsChargerUnplugged)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
        MFF_LOG_INFO("mapping fail,warning:0x09,flameout failed auto parking has exited take over please.");

    }else if(CM(IsFrontCameraInFault)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_28_CAMERA_IS_BLOCKED_TAKE_OVER_PLEASE));
        MFF_LOG_INFO("mapping fail,warning:0x28, surround cameras failure.");
    }
}

void SetAiParkingState(){
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    if(MREG_VAL_GET(epa_enter_rads_scanning) == true){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
        MREG_VAL_SET(epa_enter_rads_scanning, false);
        return;
    }
    // 11/54 -> 1
    if(CM(IsInSilentParking)() && !CM(IsRetainSilentParkingSatisfied)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
        MREG_VAL_SET(disable_start_timestamp_ms, NOW_MS);
        MREG_VAL_GET(disable_in_silent_searching) = true;
        // clear rads trajectory
        mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
        MFF_LOG_INFO("Silent Searching 11 to disable.");
        return;
    }

    // other -> 45
    if ((CM(IsInParkingStandby)() && MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF)) ||
        // 1 -> 45
        (CM(IsInParkingStandby)() && MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) &&
        MREG_VAL_GET(disable_in_silent_searching) &&
        MREG_VAL_GET(current_timestamp_ms) >= (MREG_VAL_GET(disable_start_timestamp_ms) +
            static_cast<uint64_t>(config.min_park_disable_wait_time_sec * SEC_TO_MS))) ||
        // 54/11 -> 45
        (CM(IsInSilentParking)() &&
        (!CM(IsVehicleSpeedSatisfiedRADS)() || CM(IsAirSuspensionAdjusting)() ||
        (CM(IsParkingStandbyEnterRadsSpeedSatisfied)() && CM(IsActiveCmdRecived)()) ||
            MREG_VAL_GET(extreme_drive_status) == 2 || CM(IsOneClickLevelingActivated)() ||CM(IsSCMActivated)()||CM(IsAirSuspensionAdjusting)()))) {
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY));
        MREG_VAL_GET(disable_in_silent_searching) = false;
        return;
    }

    // 45/1 -> 0
    if (CM(IsInParkingOff)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
        (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) &&
        MREG_VAL_GET(disable_in_silent_searching) &&
        MREG_VAL_GET(current_timestamp_ms) >= (MREG_VAL_GET(disable_start_timestamp_ms) +
            static_cast<uint64_t>(config.min_park_disable_wait_time_sec * SEC_TO_MS))))) {
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
        MREG_VAL_GET(disable_in_silent_searching) = false;
        return;
    }

    // 45 -> 11
    if (CM(IsAPARequestedFromIpk)() && !CM(IsCurrentInMpilotActiveState)() &&
        MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) &&
                !CM(IsInExtremeDriveState)() && !CM(IsOneClickLevelingActivated)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK));
        return;
    }

    // 45/11 -> 54
    if (CM(IsInRADSScanningState)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    }
}

void ResetAiparkingState(){
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) ||
        MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING)){

        MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
        MFF_LOG_INFO("reset aiparking_state from 1 to 0.");
    }
}

uint8_t GetTargetSlotType(){
    auto& slot_type_map = MREG_VAL_GET(parking_slot_type_map);
    auto &target_slot_id = MREG_VAL_GET(target_parking_slot_id);
    if(slot_type_map.find(target_slot_id) != slot_type_map.end()){
            MFF_LOG_INFO("Target slot type is :%d", slot_type_map[target_slot_id]);
            return slot_type_map[target_slot_id];
    }else{
        MFF_LOG_ERROR("Could not find target slot type");
        return 0;
    }
}

uint8_t GetParkOutSlotType(){
    uint8_t slot_type = 0;
    auto& slot_type_map = MREG_VAL_GET(parking_slot_type_map);
    auto &ego_parking_slot_id = MREG_VAL_GET(ego_parking_slot_id);
    if(slot_type_map.find(ego_parking_slot_id) != slot_type_map.end()){
            MFF_LOG_DEBUG("parkout slot type is :%d", slot_type_map[ego_parking_slot_id]);
            slot_type =  slot_type_map[ego_parking_slot_id];
    }else{
        MFF_LOG_ERROR("Could not find parkout slot type");
        slot_type =  0;
    }
    switch (slot_type)
    {
    case 1:
    case 3:
    case 4:
        return 2;
        break;
    case 2:
        return 1;
        break;
    default:
        return 0;
        break;
    }
}
//sentrymode related
static inline bool CompareX(const maf_perception_interface::Point2d& a, const maf_perception_interface::Point2d& b) {
    return a.x < b.x;
}

static inline  bool CompareY(const maf_perception_interface::Point2d& a, const maf_perception_interface::Point2d& b) {
    return a.y < b.y;
}

static inline  maf_perception_interface::Point2d GetRotateAroundOrinPoint(const maf_perception_interface::Point2d &point, const float & heading){
    maf_perception_interface::Point2d ret_point;
    ret_point.x = point.x * std::cos(heading) - point.y * std::sin(heading);
    ret_point.y = point.x * std::sin(heading) + point.y * std::cos(heading);
    return ret_point;
}

static inline  maf_perception_interface::Point2d GetSwitchAxisPoint(const maf_perception_interface::Point2d &point, const float & heading){
    return GetRotateAroundOrinPoint(point, -heading);
}

static inline  std::vector<double>  GetXandYMinMax(const std::vector<maf_perception_interface::Point2d>& rectangle){
    std::vector<double> ret_vec(4, 0);
    auto min_x_iter = std::min_element(rectangle.begin(), rectangle.end(), CompareX);
    auto max_x_iter = std::max_element(rectangle.begin(), rectangle.end(), CompareX);
    auto min_y_iter = std::min_element(rectangle.begin(), rectangle.end(), CompareY);
    auto max_y_iter = std::max_element(rectangle.begin(), rectangle.end(), CompareY);

    double min_x = min_x_iter->x;
    double max_x = max_x_iter->x;
    double min_y = min_y_iter->y;
    double max_y = max_y_iter->y;
    ret_vec[0] = min_x;
    ret_vec[1] = max_x;
    ret_vec[2] = min_y;
    ret_vec[3] = max_y;
    return ret_vec;
}

static inline bool IsSentryObjectStatic(const maf_perception_interface::Vector3d velocity){
    return std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y) <= MREG_VALMEM_GET(mff_config, sentry.static_max_speed);
}

static inline bool IsRegionsIntersection(const std::vector<double>& vec1, const std::vector<double>& vec2){
    return (vec1[1] >= vec2[0] && vec1[0] <= vec2[1] && vec1[3] >= vec2[2] && vec1[2] <= vec2[3]);
}

static inline std::vector<maf_perception_interface::Point2d> GetRectangleCoordVec(const double& length, const double& width){
    maf_perception_interface::Point2d tempPoint;
    std::vector<maf_perception_interface::Point2d> ret_vec;
    ret_vec.resize(4);
    tempPoint.x = -length /2.0;
    tempPoint.y = -width / 2.0;
    ret_vec[0] = tempPoint;
    tempPoint.y = -tempPoint.y;
    ret_vec[1] = tempPoint;
    tempPoint.x = -tempPoint.x;
    ret_vec[2] = tempPoint;
    tempPoint.y = -tempPoint.y;
    ret_vec[3] = tempPoint;
    return ret_vec;
}

SentryModeObjectInfo UpdateSentryObjInfo(const maf_perception_interface::PerceptionFusionObjectData &object){
    if(!(object.type_info.type.value == 1 || object.type_info.type.value == 2)){
        MFF_LOG_ERROR("process sentry mode, object type is not vehicle or vru");
    }
    /*
    const double rear_bumper_to_rear_axle = MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle;
    const double vehicle_length = MREG_VAL_GET(vehicle_param).vehicle_length;
    const double vehicle_width = MREG_VAL_GET(vehicle_param).vehicle_width;
    double veh_center_to_rear_bumper = MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle;
    double shape_len = object.shape.length;
    double shape_wid = object.shape.width;
    float heading = object.relative_heading_yaw;
    maf_perception_interface::Point2d obj_center, obj_center_rotateAxle, regionA_p1, regionA_p2, regionA_p3, regionA_p4, obj_p1, obj_p2, obj_p3, obj_p4, tempPoint;
    obj_center.x = object.relative_position.x - veh_center_to_rear_bumper;
    obj_center.y = object.relative_position.y;
    std::vector<maf_perception_interface::Point2d> rectangle_regionA;
    std::vector<maf_perception_interface::Point2d> rectangle_AroutateAxle;
    std::vector<maf_perception_interface::Point2d> rectangle_object;
    regionA_p1.x = -(vehicle_length / 2.0 + MREG_VAL_GET(sentry_mode_settings).distance_in_cm / 100.0);
    regionA_p1.y = -(vehicle_width / 2.0 + MREG_VAL_GET(sentry_mode_settings).distance_in_cm / 100.0);
    regionA_p2.x = regionA_p1.x;
    regionA_p2.y = -regionA_p1.y;
    regionA_p3.x = -regionA_p1.x;
    regionA_p3.y = -regionA_p1.y;
    regionA_p4.x = -regionA_p1.x;
    regionA_p4.y = regionA_p1.y;
    rectangle_regionA.push_back(regionA_p1);
    rectangle_regionA.push_back(regionA_p2);
    rectangle_regionA.push_back(regionA_p3);
    rectangle_regionA.push_back(regionA_p4);*/

    /*===========================new framework*/
    SentryModeObjectInfo sentryObjInfo;
    auto& object_moving_info_map =  MREG_VAL_GET(object_moving_info_map);
    bool is_tmp_static = true;
    bool is_result_static = true;
    sentryObjInfo.track_id = object.track_id;
    is_tmp_static = IsSentryObjectStatic(object.velocity);
    //if object is moving debounce 500ms, then judge object is not static
    if(!is_tmp_static){
        if(object_moving_info_map[object.track_id] == 0){
            object_moving_info_map[object.track_id] = NOW_NS;
        }else{
            is_result_static =  NOW_NS -  object_moving_info_map[object.track_id] <
                     static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, sentry.moving_debounce_sec) * SEC_TO_NS);
        }
    }else{
        object_moving_info_map[object.track_id] = 0;
    }
    sentryObjInfo.is_static = is_result_static;
    double veh_center_to_rear_bumper = MREG_VAL_GET(vehicle_param).vehicle_length / 2.0 - MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle;
    maf_perception_interface::Point2d obj_center, obj_center_rotateAxle;
    obj_center.x = object.relative_position.x - veh_center_to_rear_bumper;
    obj_center.y = object.relative_position.y;
    obj_center_rotateAxle = GetSwitchAxisPoint(obj_center, object.relative_heading_yaw);
    std::vector<double> object_min_max_axis{-object.shape.length / 2.0 + obj_center_rotateAxle.x,  object.shape.length / 2.0 + obj_center_rotateAxle.x,
                    -object.shape.width / 2.0 + obj_center_rotateAxle.y, object.shape.width / 2.0 + obj_center_rotateAxle.y};

    double regionA_length = MREG_VAL_GET(vehicle_param).vehicle_length + 2 * MREG_VAL_GET(sentry_mode_settings).distance_in_cm / 100.0;
    double regionA_width = MREG_VAL_GET(vehicle_param).vehicle_width + 2 * MREG_VAL_GET(sentry_mode_settings).distance_in_cm / 100.0;
    double regionB_length = MREG_VAL_GET(vehicle_param).vehicle_length + 2 * MREG_VAL_GET(sentry_mode_settings).distance_out_cm / 100.0;
    double regionB_width = MREG_VAL_GET(vehicle_param).vehicle_width + 2 * MREG_VAL_GET(sentry_mode_settings).distance_out_cm / 100.0;
    std::vector<double> regionA_min_max{-regionA_length / 2.0, regionA_length / 2.0, -regionA_width / 2.0, regionA_width / 2.0};
    std::vector<double> regionB_min_max{-regionB_length / 2.0, regionB_length / 2.0, -regionB_width / 2.0, regionB_width / 2.0};

    std::vector<maf_perception_interface::Point2d> regionA_rectangle_switchAxis = GetRectangleCoordVec(regionA_length, regionA_width);
    for(auto& regionA_point : regionA_rectangle_switchAxis){
        regionA_point = GetSwitchAxisPoint(regionA_point, object.relative_heading_yaw);
    }

    std::vector<maf_perception_interface::Point2d> regionB_rectangle_switchAxis = GetRectangleCoordVec(regionB_length, regionB_width);
    for(auto& regionB_point : regionB_rectangle_switchAxis){
        regionB_point = GetSwitchAxisPoint(regionB_point, object.relative_heading_yaw);
    }

    std::vector<maf_perception_interface::Point2d> object_rectangle = GetRectangleCoordVec(object.shape.length, object.shape.width);
    for(auto& obj_point : object_rectangle){
        obj_point = GetRotateAroundOrinPoint(obj_point, object.relative_heading_yaw);
        obj_point.x += object.relative_position.x - veh_center_to_rear_bumper;
        obj_point.y += object.relative_position.y;
    }

    /*判断regionA和object是否相交*/
    if(IsRegionsIntersection(regionA_min_max, GetXandYMinMax(object_rectangle)) && IsRegionsIntersection(GetXandYMinMax(regionA_rectangle_switchAxis), object_min_max_axis)){
        MFF_LOG_DEBUG("Object id:%lu is intersection with regionA", object.track_id);
        sentryObjInfo.is_in_region_a = true;
        sentryObjInfo.is_in_region_b_not_in_a = false;
    }
    /*判断是否在regionB并且不在regionA*/
    else if(IsRegionsIntersection(regionB_min_max, GetXandYMinMax(object_rectangle)) && IsRegionsIntersection(GetXandYMinMax(regionB_rectangle_switchAxis), object_min_max_axis)){
        MFF_LOG_DEBUG("Object id:%lu is not intersection with regionA, but intersection with regionB", object.track_id);
        sentryObjInfo.is_in_region_b_not_in_a = true;
        sentryObjInfo.is_in_region_a = false;
    }else{
        MFF_LOG_DEBUG("Object id:%lu is not intersection with regionB", object.track_id);
        sentryObjInfo.is_in_region_b_not_in_a = false;
        sentryObjInfo.is_in_region_a = false;
    }
    return sentryObjInfo;
    /*===========================new framework*/
/*
    rectangle_AroutateAxle.push_back(GetSwitchAxisPoint(regionA_p1, heading));
    rectangle_AroutateAxle.push_back(GetSwitchAxisPoint(regionA_p2, heading));
    rectangle_AroutateAxle.push_back(GetSwitchAxisPoint(regionA_p3, heading));
    rectangle_AroutateAxle.push_back(GetSwitchAxisPoint(regionA_p4, heading));
    obj_center_rotateAxle = GetSwitchAxisPoint(obj_center, heading);

    double min_x_regionA = regionA_p1.x;
    double max_x_regionA = -regionA_p1.x;
    double min_y_regionA = regionA_p1.y;
    double max_y_regionA = -regionA_p1.y;

    obj_p1.x = -shape_len / 2.0;
    obj_p1.y = -shape_wid /2.0;
    obj_p2.x = obj_p1.x;
    obj_p2.y = -obj_p1.y;
    obj_p3.x = -obj_p1.x;
    obj_p3.y = -obj_p1.y;
    obj_p4.x = -obj_p1.x;
    obj_p4.y = obj_p1.y;

    tempPoint = GetRotateAroundOrinPoint(obj_p1, heading);
    rectangle_object.push_back(tempPoint.x + obj_center.x, tempPoint.y + obj_center.y);
    tempPoint = GetRotateAroundOrinPoint(obj_p2, heading);
    rectangle_object.push_back(tempPoint.x + obj_center.x, tempPoint.y + obj_center.y);
    tempPoint = GetRotateAroundOrinPoint(obj_p3, heading);
    rectangle_object.push_back(tempPoint.x + obj_center.x, tempPoint.y + obj_center.y);
    tempPoint = GetRotateAroundOrinPoint(obj_p4, heading);
    rectangle_object.push_back(tempPoint.x + obj_center.x, tempPoint.y + obj_center.y);

    auto min_x_iter = std::min_element(rectangle_object.begin(), rectangle_object.end(), CompareX);
    auto max_x_iter = std::max_element(rectangle_object.begin(), rectangle_object.end(), CompareX);
    auto min_y_iter = std::min_element(rectangle_object.begin(), rectangle_object.end(), CompareY);
    auto max_y_iter = std::max_element(rectangle_object.begin(), rectangle_object.end(), CompareY);

    vector<double> minMaxObjectRotateOrin = GetXandYMinMax(rectangle_object);
    vector<double> minMaxObjectRotateAxis = GetXandYMinMax(rectangle_AroutateAxle);

    double min_obj_x = minMaxObjectRotateOrin[0];
    double max_obj_x = minMaxObjectRotateOrin[1];
    double min_obj_y = minMaxObjectRotateOrin[2];
    double max_obj_y = minMaxObjectRotateOrin[3];

    //rotate around axle
    double  min_obj_rotate_x = -shape_len / 2.0 + obj_center_rotateAxle.x;
    double max_obj_rotate_x = shape_len / 2.0 + obj_center_rotateAxle.x;
    double min_obj_rotate_y = -shape_wid / 2.0 + obj_center_rotateAxle.y;
    double max_obj_rotate_y = shape_wid /2.0 + obj_center_rotateAxle.y;


    if(!(max_obj_x >= min_x_regionA  && max_x_regionA >= min_obj_x && max_obj_y >= min_y_regionA && max_y_regionA >= min_obj_y)){
        MFF_LOG_INFO("niumm NOT intersection rotate origin obj track_id:%llu, min_obj_x:%f, max_obj_x:%f, min_obj_y:%f, max_obj_y:%f",
                obj.track_id, min_obj_x, max_obj_x, min_obj_y, max_obj_y);
        return false;
    }else if(!(max_obj_rotate_x >= minMaxObjectRotateAxis[0] && minMaxObjectRotateAxis[1] >= min_obj_rotate_x &&
                        max_obj_rotate_y >= minMaxObjectRotateAxis[2] && min_obj_rotate_y <= minMaxObjectRotateAxis[3])){
        MFF_LOG_INFO("niumm NOT intersection rotate Axis ");
        return false;
    }else{
        return true;
    }
    */

}

uint32_t SetSentryMode(){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    //PREDICTION_FUNCTION_MODE
    maf_system_manager::SysPredictionRequest prediction_request{};
    prediction_request.header.stamp = NOW_NS;
    prediction_request.header.seq = seq;
    prediction_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PREDICTION_FUNCTION_MODE;
    prediction_request.info.function_mode.value = 20;

    //LOCALIZATION  VISION_PERCEPTION
    maf_system_manager::ModuleControlCmdRequest resume_command{};
    resume_command.header.stamp = NOW_NS;
    resume_command.header.seq = seq;
    resume_command.module_control_cmd.value = maf_system_manager::ModuleControlCmdEnum::RESUME;
    resume_command.running_mode.value = 7;

    //CAMERA_SERVICE
    maf_system_manager::SysCameraServiceRequest camera_request{};
    camera_request.header.stamp = NOW_NS;
    camera_request.header.seq = seq;
    camera_request.cmd.value = 0x0003000c;

    // MREG_PUBLISH(MAF_PredictionRequest, prediction_request);
    MREG_PUBLISH(MAF_LocalizationControlRequest, resume_command);
    MREG_PUBLISH(MAF_VisionPerceptionControlRequest, resume_command);
    MREG_PUBLISH(MAF_CameraServiceRequest, camera_request);

    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    // MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PREDICTION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::LOCALIZATION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::VISION_PERCEPTION] = false;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::CAMERA_SERVICE] = false;

    MFF_LOG_INFO("%s executed  and cmd is (%d) ..", __FUNCTION__,  seq);
    return seq;
}


void SendSentryStatusInfo(){
    static uint8_t  sentry_status = 0;
    static bool  sentry_alarm = false;
    if(MREG_VAL_GET(sentry_info_report).sentry_status != 1){
        MREG_VAL_GET(sentry_info_report).sentry_alarm_flag = false;
        // if(!MREG_VAL_GET(sentry_object_info_map).empty()){
        //     MREG_VAL_GET(sentry_object_info_map).clear();
        // }
    }

    maf_std::Header report{};
    report.stamp = NOW_NS;
    report.seq = MFF_MCORE::GenSequenceId();
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj root{doc};
    JsonArr sentry_objects_id{doc};
    root.Set("status", MREG_VAL_GET(sentry_info_report).sentry_status);
    root.Set("sentry_alarm", MREG_VAL_GET(sentry_info_report).sentry_alarm_flag);
    // if(!MREG_VAL_GET(sentry_object_info_map).empty()){
    //     for(auto object_id : MREG_VAL_GET(sentry_object_info_map)){
    //         sentry_objects_id.PushBack(object_id.first);
    //     }
    //     root.Set("sentry_track_id", sentry_objects_id);
    // }
    report.frame_id = root.Dump();
    MREG_PUBLISH(MFF_SENTINEL_STATUS, report);

    if(MREG_VAL_GET(sentry_info_report).sentry_status != sentry_status){
        MFF_LOG_INFO("[SentryMode] publish sentry report:%s,ssm_current_state:%d", report.frame_id.c_str(), MREG_VAL_GET(ssm_current_state));
        sentry_status = MREG_VAL_GET(sentry_info_report).sentry_status;
    }else  if(MREG_VAL_GET(sentry_info_report).sentry_alarm_flag != sentry_alarm){
        MFF_LOG_INFO("[SentryMode] publish sentry report:%s,ssm_current_state:%d", report.frame_id.c_str(), MREG_VAL_GET(ssm_current_state));
        sentry_alarm = MREG_VAL_GET(sentry_info_report).sentry_alarm_flag;
    }
    MFF_LOG_DEBUG("[SentryMode] ssm_current_state:%d, sentry_status:%d, sentry_switch:%d, sentry_alarm:%d",
        MREG_VAL_GET(ssm_current_state), MREG_VAL_GET(sentry_info_report).sentry_status, MREG_VAL_GET(sentry_info_report).sentry_switch_flag, MREG_VAL_GET(sentry_info_report).sentry_alarm_flag);
}


void SetSOASentryResp(){
    auto& responseSentrySOA  = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal);
    responseSentrySOA.abnormality_detection.abn_det_work_sts = MREG_VAL_GET(sentry_info_report).sentry_status;//sentry status;
    responseSentrySOA.abnormality_detection.abn_det_scen_sts = MREG_VAL_GET(sentry_info_report).sentry_alarm_flag ? 0x2 : 0x1;//sentry alart status;
    responseSentrySOA.abnormality_detection.abn_det_threshold_sts.DistanceIN = MREG_VAL_GET(sentry_mode_settings).distance_in_cm;
    responseSentrySOA.abnormality_detection.abn_det_threshold_sts.DistanceOut = MREG_VAL_GET(sentry_mode_settings).distance_out_cm;
    responseSentrySOA.abnormality_detection.abn_det_threshold_sts.StaticTime = MREG_VAL_GET(sentry_mode_settings).near_static_cancel_time_sec;
    responseSentrySOA.abnormality_detection.abn_det_threshold_sts.EventTime = MREG_VAL_GET(sentry_mode_settings).far_cancel_time_sec;
}
void SendAPAInMsg(){
    if (!CM(IsMDCanEnterApaParking)() || CM(IsNomColdStart)()){
        MFF_LOG_INFO("MFF => APA: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => APA: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x5);
    }
    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => APA: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10000);
    }
    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => APA: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => APA: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsApaSearchingSpeedValid)()){
        MFF_LOG_INFO("MFF => APA: SpeedHigh!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2);
    }
    if (!CM(IsTrunkClosed)()){
        MFF_LOG_INFO("MFF => APA: IsTrunkClosed!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10);
    }
    if (!CM(IsHoodClosed)()){
        MFF_LOG_INFO("MFF => APA: IsHoodClosed");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x8);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
            CM(IsInExtremeDriveState)()) {
        MFF_LOG_INFO("MFF => APA: executor ECU failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    if (CM(IsRCTBActivated)() || CM(IsCurrentInActiveState)() || CM(IsAEBActive)()) {
        MFF_LOG_INFO("MFF => APA: other function active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x400000);
    }
    if(!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => APA: not on high voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4000);
    }
    if (!(CM(IsDriverPresent)())){
        MFF_LOG_INFO("MFF => APA: IsDriverPresent!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1);
    }
    if (!CM(IsCabinDoorClosed)()){
        MFF_LOG_INFO("MFF => APA: IsCabinDoorClosed!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4);
    }
   
}

void SendAPAOutMsg(){
    if (!CM(IsMDCanEnterApaSearching)() || CM(IsNomColdStart)()){
        MFF_LOG_INFO("MFF => APA: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }

    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => APA: Air Suspension Adjusting!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0xE);
    }
    if (CM(IsInWadeMode)()){
        MFF_LOG_INFO("MFF => APA: In Wade Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x12);
    }
    if (CM(IsInTraceMode)()){
        MFF_LOG_INFO("MFF => APA: In Trace Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x11);
    }
    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => APA: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x5);
    }
    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => APA: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10000);
    }
    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => APA: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => APA: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
        !CM(IsAPAOutButtonLightUp)() || CM(IsInExtremeDriveState)()) {
        if(!CM(IsExecutorECUOK)(FunctionMode::APA, true)){
            MFF_LOG_INFO("MFF => APA out: executor ECU failure!");
        }
        if(!CM(IsIPDStatusOK)()){
            MFF_LOG_INFO("MFF => APA out: IPD status not OK!");
        }
        if(!CM(IsSurrCameraOK)()){
            MFF_LOG_INFO("MFF => APA out: IsSurrCamera not OK!");
        }
        if(!CM(IsUSSOK)()){
            MFF_LOG_INFO("MFF => APA out: IsUSS not OK!");
        }
        if(CM(IsInCampMode)()){
            MFF_LOG_INFO("MFF => APA out:IsInCampMode!");
        }
        if(!CM(IsAPAOutButtonLightUp)()){
            MFF_LOG_INFO("MFF => APA out:IsAPAOutButtonLightUp not comfort, init_save_env_status:%d,IsAPAParkingOutAvailable:%d",
                 MREG_VAL_GET(init_save_env_status), CM(IsAPAParkingOutAvailable)() ? 1 : 0);
        }
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    if(!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => APA: not on high voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4000);
    }
    if (!CM(IsChargerUnplugged)()){
        MFF_LOG_INFO("MFF => APA: Charger Unplugged!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x80);
    }
}

void SendRPAOutMsg(){
    if (!CM(IsMDCanEnterRpaParking)() || CM(IsNomColdStart)()){
        MFF_LOG_INFO("MFF => APA: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }

    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => APA: Air Suspension Adjusting!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0xE);
    }
    if (CM(IsInWadeMode)()){
        MFF_LOG_INFO("MFF => APA: In Wade Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x12);
    }
    if (CM(IsInTraceMode)()){
        MFF_LOG_INFO("MFF => APA: In Trace Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x11);
    }
    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => APA: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x5);
    }
    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => APA: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10000);
    }
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => rpaout: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
        !CM(IsAPAOutButtonLightUp)() || CM(IsInExtremeDriveState)()) {
        if(!CM(IsExecutorECUOK)(FunctionMode::APA, true)){
            MFF_LOG_INFO("MFF => RPA out: executor ECU failure!");
        }
        if(!CM(IsIPDStatusOK)()){
            MFF_LOG_INFO("MFF => RPA out: IPD status not OK!");
        }
        if(!CM(IsSurrCameraOK)()){
            MFF_LOG_INFO("MFF => RPA out: IsSurrCamera not OK!");
        }
        if(!CM(IsUSSOK)()){
            MFF_LOG_INFO("MFF => RPA out: IsUSS not OK!");
        }
        if(CM(IsInCampMode)()){
            MFF_LOG_INFO("MFF => RPA out:IsInCampMode!");
        }
        if(!CM(IsAPAOutButtonLightUp)()){
            MFF_LOG_INFO("MFF => RPA out:IsAPAOutButtonLightUp not comfort, init_save_env_status:%d,IsAPAParkingOutAvailable:%d",
                 MREG_VAL_GET(init_save_env_status), CM(IsAPAParkingOutAvailable)() ? 1 : 0);
        }
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    if(CM(IsOnHighVoltageFail)()){
        MFF_LOG_INFO("MFF => APA: not on high voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4000);
    }
    if (!CM(IsChargerUnplugged)()){
        MFF_LOG_INFO("MFF => APA: Charger Unplugged!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x80);
    }
}

void SendRadsMsg(){
    if (!CM(IsMDCanEnterRads)()){
        MFF_LOG_INFO("MFF => RADS: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }

    if (CM(IsAPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => RADS: slope over limit!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x6);
    }
    if (!CM(IsAvailableRouteExist)()){
        MFF_LOG_INFO("MFF => RADS: not available route!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x14);
    }
    if (CM(IsInWadeMode)()){
        MFF_LOG_INFO("MFF => RADS: In Wade Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1B);
    }
    if (CM(IsInTraceMode)()){
        MFF_LOG_INFO("MFF => RADS: In Trace Mode!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1A);
    }
    if (!CM(IsHDCAPAOFF)()){
        MFF_LOG_INFO("MFF => RADS: HDC active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x19);
    }
    if (CM(IsSCMActivated)()){
        MFF_LOG_INFO("MFF => RADS: SCM active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1E);
    }
    if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => RADS: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => RADS: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsIPDStatusOK)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsVDCOFF)() ||
        CM(IsInExtremeDriveState)() || CM(IsRCTBActivated)()) {
        MFF_LOG_INFO("MFF => RADS: executor ECU failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1F);
    }
    if (!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => RADS: Not on High Voltage!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1D);
    }
    if (!CM(IsChargerUnplugged)()){
        MFF_LOG_INFO("MFF => RADS: Charger Unplugged!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1C);
    }
}

void SendRPAMsg(){
    if (!CM(IsMDCanEnterRpaParking)() || CM(IsNomColdStart)()){
        MFF_LOG_INFO("MFF => APA: MD failure!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
    }
    
    if(!CM(IsDoorClosed)()){
        if(!CM(IsTrunkClosed)()){
            MFF_LOG_INFO("MFF => RPA: trunk open!");
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10);
        }
        if(!CM(IsHoodClosed)()){
            MFF_LOG_INFO("MFF => RPA: hood open!");
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x8);
        }
        if(!CM(IsCabinDoorClosed)()){
            MFF_LOG_INFO("MFF => RPA: cabine door open!");
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4);
        }
    }
}

void SendHMIMsg(){
    static uint8_t hnp_diagfault_remind_count = 0;
    if(MREG_VALMEM_GET(mpilot_report, hnp_diagfault_remind)){
        if(hnp_diagfault_remind_count < 10){
            MREG_VALMEM_SET(mpilot_report, hnp_sound_warning, 2);
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
            hnp_diagfault_remind_count ++ ;
            MFF_LOG_INFO("Send hnp_diagfault, msg:%d. warning:2 count:%d.",
                          MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first, hnp_diagfault_remind_count);
        }else if(hnp_diagfault_remind_count < 30){
            MREG_VALMEM_SET(mpilot_report, hnp_sound_warning, 0);
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
            hnp_diagfault_remind_count ++ ;
            MFF_LOG_INFO("Send hnp_diagfault, msg:%d. count:%d.",
                          MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first, hnp_diagfault_remind_count);
        }else{
            hnp_diagfault_remind_count = 0;
            MREG_VALMEM_GET(mpilot_report, hnp_diagfault_remind) = false;
            MREG_VALMEM_SET(mpilot_report, hnp_sound_warning, 0);
        }
    }
}


void LpnpMappingCmdWarning(){
    if(!CM(IsLpnpMapStorageSpaceAvailable)() || CM(IsMapNumOverLimit)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x800);   
        MFF_LOG_INFO("MFF => LPNP:0x800, The map occupies more than 2GB of space or map num over limit!IsLpnpMapStorageSpaceAvailable:%d,IsMapNumOverLimit:%d",(bool)CM(IsLpnpMapStorageSpaceAvailable)(),(bool)CM(IsMapNumOverLimit)());
    }else if(!CM(IsFourDoorsClosed)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4);
        MFF_LOG_INFO("MFF => LPNP:0x4, Door not closed!");
    }else if(!CM(IsDriverPresent)() || !CM(IsDriverBeltOk)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1);
        MFF_LOG_INFO("MFF => LPNP:0x1, Driver present!");
    }else if(!CM(IsOnHighVoltage)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4000);
        MFF_LOG_INFO("MFF => LPNP:0x4000, Is on high voltage!");
    }else if(CM(IsOtherFunctionActiveInMapping)()||CM(IsRCTBActivated)()){//其他智驾功能开启
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x400000);
        MFF_LOG_INFO("MFF => LPNP:0x400000, Other function active!");
    }else if(!CM(IsLPNPMappingCanBeActivated)() &&
    (CM(IsInExtremeDriveState)()||!CM(IsLPNPExecutorECUOK)())
    ){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
        MFF_LOG_INFO("MFF => LPNP:0x20, IsInExtremeDriveState!");
    }else if(CM(IsBonnetOpen)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x8);
        MFF_LOG_INFO("MFF => LPNP:0x8, Bonnet not closed!");
    }else if(CM(IsTrunkOpen)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10);
        MFF_LOG_INFO("MFF => LPNP:0x10, Trunk not closed!");
    }else if(!CM(IsUnderGround)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0xC);
        MFF_LOG_INFO("MFF => LPNP:0xC, Not underground!");
    }else if(CM(IsUnderGround)() && !(CM(IsLPNPMappingActive)() && MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).update_mapping_status_timestamp_ns +1 *SEC_TO_NS > NOW_NS) && CM(IsCurrentInLPNPStandby)() && CM(IsCurrentInAPAStandby)()
    ){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2D);
        MFF_LOG_INFO("MFF => LPNP:0x2D, Currently in the underGround, not in silent mapping mode");
    }else if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => LPNP: one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }else if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => LPNP: AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }
    else if(CM(IsLPNPMappingOverSpeed)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2A);
        MFF_LOG_INFO("MFF => LPNP:0x2A, Speed over 25km/h!");
    }else if(CM(IsLPNPRetainMappingSlopeOverLimit)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2B);
        MFF_LOG_INFO("MFF => LPNP:0x2B, Retain mapping slope over limit!");
    }else{//其他故障
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
        MFF_LOG_INFO("MFF => LPNP:0x20, Other faults!");
    }
}

void LpnpCruisingCmdWarning(){
    //if的顺序是优先级确定的，不能修改
    if(CM(IsUnderGround)() && !CM(IsLPNPLocalizationValid)() && !CM(GetMapofParkingLot)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2F);
        MFF_LOG_INFO("MFF => LPNP:0x2F, Not matched map!");
    }else if(CM(IsUnderGround)() && !CM(IsLPNPLocalizationValid)() && CM(GetMapofParkingLot)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x30);
        MFF_LOG_INFO("MFF => LPNP:0x30,matched map,the match status is not 5.");
    }else if(!CM(IsFourDoorsClosed)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x4);
        MFF_LOG_INFO("MFF => LPNP:0x4, Door not closed!");
    }else if(!CM(IsDriverPresent)() || !CM(IsDriverBeltOk)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x1);
        MFF_LOG_INFO("MFF => LPNP:0x1, Driver's seat belt not fastened!");
    }else if(CM(IsBonnetOpen)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x8);
        MFF_LOG_INFO("MFF => LPNP:0x8, Bonnet not closed!");
    }else if(CM(IsTrunkOpen)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x10);
        MFF_LOG_INFO("MFF => LPNP:0x10, Trunk not closed!");
    }else if(!CM(IsRoutingResponseSuccess)() && CM(IsLPNPLocalizationValid)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0xB);
        MFF_LOG_INFO("MFF => LPNP:0xB, Unable to plan path!");
    }else if((!CM(IsCarInParkingSpace)() && MREG_VAL_GET(unp_planning_info).match_status == 4 && 
        (MREG_VALMEM_GET(pnp_planning_info,distance_to_destination) < 5.0))||
     (CM(IsCarInParkingSpace)() && CM(IsRoutingResponseSuccess)() && CM(IsLPNPParkingoutDirectionAllowed)() && 
       CM(IsLPNPLocalizationValid)() && (MREG_VALMEM_GET(lpnp_report, tour_total_length) < 5))){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
        MFF_LOG_INFO("MFF => LPNP:0x20, The remaining route is too short!");
    }else if(CM(IsLPNPEnterCruisingSlopeOverLimit)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x2C);
        MFF_LOG_INFO("MFF => LPNP:0x2C, Slope over limit!");
    }else if(CM(IsRoutingResponseSuccess)() && CM(IsLPNPLocalizationValid)()&&
    !CM(IsCarInParkingSpace)() && MREG_VAL_GET(pnp_planning_info).match_status != 4){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x9);
        MFF_LOG_INFO("MFF => LPNP:0x9, The vehicle has not reached the starting point of the trajectory!");
    }else if(!CM(IsTheSteeringWheelAligned)()){
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x29);
        MFF_LOG_INFO("ActRequestCruisingIn:0x29, Steering wheel not aligned");
    }else if (CM(IsOneClickLevelingActivated)()){
        MFF_LOG_INFO("MFF => LPNP:0x802, one click leveling active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x802);
    }else if (CM(IsAirSuspensionAdjusting)()){
        MFF_LOG_INFO("MFF => LPNP:0x801, AirSuspensionAdjusting active!");
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x801);
    }else if (CM(IsLPNPCruisingOverSpeed)()) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x28);
        MFF_LOG_INFO("ActRequestCruisingIn,warning:0x28, Vehicle OverSpeed,curr speed = %f.",
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH());
    }else{//其他故障
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0x20);
        MFF_LOG_INFO("MFF => LPNP:0x20, Other faults!");
    }
}
void SetConditionStartTimestamp(bool condition, uint64_t& timestamp_ns){
    if(!condition){
        timestamp_ns = NOW_NS;
    }

}

void UpdateRegularSpeedFile(uint8_t fix,uint8_t per,uint8_t mode){
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.power_down_resettable_config_file);
    auto& reader = MREG_VAL_GET(powerdown_resettable_config_mjson);
    reader.override_value(std::string("regula_speed_fixed"), std::to_string(fix));
    reader.override_value(std::string("regula_speed_per"), std::to_string(per));
    reader.override_value(std::string("regula_speed_mode"), std::to_string(mode));
    std::string resettable_config = reader.raw().dump();
    MffFile resettable_config_file(config);
    int ret = resettable_config_file.write_sync(resettable_config);
    if (ret == 0){
        MFF_LOG_INFO("[WriteFile] regula_speed_fixed is %d,regula_speed_per is %d,regula_speed_mode is %d",fix,per,mode);
    }
    else{
        MFF_LOG_ERROR("[WriteFile] UpdateRegularSpeedFile FAILED!!!");
    }
}

void SendSuppressCameraDetectionRequest(){
    if(CM(IsNeedSuppressCameraDetection)() && (MREG_VAL_GET(suppress_camera_detection_type) != SuppressCameraDetectionType::NEED_SUPPRESS)){
        uint32_t seq = MFF_MCORE::GenSequenceId();
        maf_std::Header request{};
        request.stamp = NOW_NS;
        request.seq = seq;
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj root{doc};
        JsonObj disableCameraInference{doc};
        disableCameraInference.Set("CAMERA_SOURCE_LEFT_FISHEYE", "1");
        disableCameraInference.Set("CAMERA_SOURCE_RIGHT_FISHEYE", "1");
        disableCameraInference.Set("CAMERA_SOURCE_FISHEYE", "1");
        root.Set("DisableCameraInference", disableCameraInference);
        request.frame_id = root.Dump();
        MREG_PUBLISH(MAF_SuppressCameraDetectionRequest, request);
        MFF_LOG_INFO("publish SendSuppressCameraDetectionRequest%s", request.frame_id.c_str());

        MREG_VAL_SET(suppress_camera_detection_type, SuppressCameraDetectionType::NEED_SUPPRESS);
    }else if(CM(IsNoNeedSuppressCameraDetection)() && (MREG_VAL_GET(suppress_camera_detection_type) != SuppressCameraDetectionType::DO_NOT_SUPPRESS)){
        uint32_t seq = MFF_MCORE::GenSequenceId();
        maf_std::Header request{};
        request.stamp = NOW_NS;
        request.seq = seq;
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj root{doc};
        JsonObj disableCameraInference{doc};
        disableCameraInference.Set("CAMERA_SOURCE_LEFT_FISHEYE", "0");
        disableCameraInference.Set("CAMERA_SOURCE_RIGHT_FISHEYE", "0");
        disableCameraInference.Set("CAMERA_SOURCE_FISHEYE", "0");
        root.Set("DisableCameraInference", disableCameraInference);
        request.frame_id = root.Dump();
        MREG_PUBLISH(MAF_SuppressCameraDetectionRequest, request);
        MFF_LOG_INFO("publish SendSuppressCameraDetectionRequest%s", request.frame_id.c_str());

        MREG_VAL_SET(suppress_camera_detection_type, SuppressCameraDetectionType::DO_NOT_SUPPRESS);
    }
}

uint64_t LidarCalibSecToUnixTimestamp(const std::string& dateStr) {
    std::tm tm{};
    std::istringstream iss(dateStr);
    // 设置解析日期和时间的格式
    iss.imbue(std::locale(std::locale::classic(), new std::time_get<char>()));
    // 解析日期时间字符串
    if (!(iss >> std::get_time(&tm, "%a %b %d %H:%M:%S.%f %Y"))) {
        MFF_LOG_WARN("Failed to parse date-time string");
        return -1;
    }

    // 将tm结构体转换为UTC时间戳
    auto utcTime = mktime(&tm);
    // C++的mktime默认转换为本地时区，需要调整为UTC
    std::time_t utc_timestamp_sec;
    tm = *gmtime(&utcTime);
    utc_timestamp_sec = mktime(&tm);

    return static_cast<uint64_t>(utc_timestamp_sec);
}

void GetLidarOnlineCalibrationRunning() {
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;
    if(lidar_num < 1) return;

    std::vector<bool>& lidar_online_processing_flags = MREG_VAL_GET(lidar_online_processing_flags);
    lidar_online_processing_flags.resize(lidar_num);

    MFF_LOG_INFO("online_ACE lidar_online_processing_flags SIZE IS %ld", lidar_online_processing_flags.size());

    std::string lidar_online_calib_status_file = MREG_VAL_GET(mff_config).lidar_online_calib_status_file;
    std::ifstream config_file(lidar_online_calib_status_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load the lidar online calib status from config file: %s!",
                     lidar_online_calib_status_file.c_str());
        return;
    }
    try
    {
        YAML::Node config = YAML::LoadFile(lidar_online_calib_status_file);
        if (config["Online"]) {
            size_t config_size = config["Online"].size();
            MFF_LOG_INFO("config_size IS %ld", config_size);
            MFF_FOR_START(size_t i = 0; i < config_size; ++i){
                if(config["Online"][i]["id"]){
                    if(2 == config["Online"][i]["id"].as<int>() && lidar_num > 0){
                        if(config["Online"][i]["calibration_running"]) lidar_online_processing_flags[0] = config["Online"][i]["calibration_running"].as<bool>();  // 左雷达
                        MFF_LOG_INFO("online_ACE left lidar online processing %d", (int)lidar_online_processing_flags[0]);
                    }else if(1 == config["Online"][i]["id"].as<int>() && lidar_num > 1){
                        if(config["Online"][i]["calibration_running"]) lidar_online_processing_flags[1] = config["Online"][i]["calibration_running"].as<bool>();  // 右雷达
                        MFF_LOG_INFO("online_ACE right lidar online processing %d", (int)lidar_online_processing_flags[1]);
                    }
                }
                MFF_FOR_END
            }
        }
    }
    catch(const std::exception& e)
    {
        MFF_LOG_ERROR("online_ACE Load Lidar calib online File error: %s", e.what());
    }

    return;
}

void StopLidarCalibrationModule() {

    msf_lidar::LidarModeRequest lidar_request{};
    lidar_request.mode.value = msf_lidar::LidarMode::Normal_Mode;
    lidar_request.id.value = 0x0;
    lidar_request.scenario.value = 0x0;
    MFF_LOG_INFO("%s is trigger, mode is %d", __FUNCTION__, lidar_request.mode.value);
    MREG_PUBLISH(MSF_LidarModeRequest, lidar_request);
}


void SendBusLaneMsg(){
    if(CM(IsCurrentInBusLane)() && CM(IsCloseToBusLaneCamera)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({39, MSG_PRIOR.at(39)});
        MFF_LOG_INFO("current in bus lane, send msg 39.");
    }
}

void SetVehiclePosition(int mapid,int floor,double posx,double posy,double posz){

    JsonDoc doc{JsonLib::kYYJson};

    JsonObj VehPos{doc};
    VehPos.Set("MapID", mapid);
    VehPos.Set("Floor", floor);
    VehPos.Set("PosX", posx);
    VehPos.Set("PosY", posy);
    VehPos.Set("PosZ", posz);
    JsonObj root{doc};
    root.Set("VehPos", VehPos);
    // MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).valet_parking.reserved_status3 = root.Dump();
}

bool isIntegerFloat(float number){    
    return (static_cast<int>(number) == number) && (std::ceil(number) == number);
}

float getMapZ(int curr_road_id, float curr_floor, ParkingMap &parking_map){    
    float z = 0.0;
    if(isIntegerFloat(curr_floor))//平层情况
    {
        auto it = parking_map.floorz_info.find(curr_floor);
        if(it == parking_map.floorz_info.end())
        {                                                                                                                     
            return float_max;
        }

        int size = it->second.raw.road_ids.size();
        for(const auto &road_ids :  it->second.raw.road_ids)
        {
            if(curr_road_id == road_ids.road_id)
            {
                // MFF_LOG_INFO("%s road_id=%d", __FUNCTION__, curr_road_id);
                int roadcenter_size = road_ids.road_centers.size();
                if(roadcenter_size != 0)
                {                   
                    int point_size = road_ids.road_centers[0].points.size();
                    if(point_size != 0)
                    {
                        z = road_ids.road_centers[0].points[0].z;
                        // MFF_LOG_INFO("%s z=%f", __FUNCTION__, z);
                        return z;
                    }                   
                }                
            }
        }        
    }  
    return z;
}

void saveMapProviderRoadData(const std::string &renderdata_json, ParkingMap &parking_map){
    
    JsonReader reader(renderdata_json, JsonLib::kYYJson);
    std::string err_info;
    mjson::Json jsonData = mjson::Json::parse(renderdata_json,err_info);            

    std::vector<JsonReader> floor_roadid_info;
    reader.Get<std::vector<JsonReader>>("floor_roadid_info", floor_roadid_info);                                                                                                                                                                                       

    std::vector<JsonReader> floor;
    reader.Get<std::vector<JsonReader>>("floor", floor);
    MFF_FOR_START(size_t i = 0; i < floor.size(); i++){
        floorCus floor_cus{};
        floors floor_info{};
        floor_info.floor_id = floor[i].GetFloat("floorName");
        MFF_LOG_INFO("floor_info.floor_id = %f",floor_info.floor_id);

        std::vector<JsonReader> road;
        floor[i].Get<std::vector<JsonReader>>("road", road);
        if(!road.empty())
        {
            MFF_FOR_START(size_t j = 0; j < road.size(); j++){
                roads road_s{};
                road_s.road_id = road[j].GetInt8("roadId");
                std::vector<JsonReader> roadCenter;       
                road[j].Get<std::vector<JsonReader>>("roadCenter", roadCenter);   
                if(!roadCenter.empty())
                {
                    JsonReader point;
                    roadCenter[0].Get<JsonReader>("point", point);
                    road_s.road_centers.resize(1);
                    road_s.road_centers[0].points.resize(1);
                    road_s.road_centers[0].points[0].x = point.GetDouble("x");
                    road_s.road_centers[0].points[0].y = point.GetDouble("y");
                    road_s.road_centers[0].points[0].z = point.GetDouble("z");
                    floor_info.road_ids.push_back(road_s);
                    floor_info.z = point.GetDouble("z");  
                    // MFF_LOG_INFO("floor_info.z = %f",floor_info.z);
                    // MFF_LOG_INFO("road_ids[j].z = %f",floor_info.road_ids[j].road_centers[0].points[0].z);
                    floor_cus.raw = floor_info;
                }   
                MFF_FOR_END;
            }
        }
        parking_map.floorz_info[floor_info.floor_id] = floor_cus;  

        MFF_FOR_END;      
    }     
}

void SendICMMapProviderHMI(const maf_system_manager::ParkingLotInfo& parking_lot){
    auto& mapdetailinfo = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_detail_info;
    mapdetailinfo.MapID = static_cast<uint64_t>(parking_lot.id);

    std::string renderdata("");
    renderdata = parking_lot.render_data;
    JsonReader reader(renderdata, JsonLib::kYYJson);
    //透传数据
    std::string err_info;
    mjson::Json jsonData = mjson::Json::parse(renderdata,err_info);
    std::string renderdata_json  = jsonData.dump();
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus31 =renderdata_json;
    MFF_LOG_INFO("transrenderdata: %s",MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus31.c_str());

    //获取floor和roadid的对应关系
    std::vector<JsonReader> floor_roadid_info;
    reader.Get<std::vector<JsonReader>>("floor_roadid_info", floor_roadid_info);
    std::map<int, float>& roadid_to_floor = MREG_VALMEM_GET(lpnp_report, roadid_to_floor);
    roadid_to_floor.clear();

    ParkingMap &parking_map = MREG_VALMEM_GET(lpnp_report, parking_map);
    parking_map.floorz_info.clear();
    saveMapProviderRoadData(renderdata_json, parking_map);      

    std::vector<std::pair<float, std::vector<int>>> floor_to_roadid;
    MFF_FOR_START(size_t i = 0; i < floor_roadid_info.size() ; i++){
        float floor = 0.0;
        std::vector<int> road_id_array{};
        floor = floor_roadid_info[i].GetFloat("floor");
        if(floor == 0.0)
        floor = floor_roadid_info[i].GetInt("floor");
        floor_roadid_info[i].Get<std::vector<int>>("roadid_array", road_id_array);
        MFF_LOG_INFO("%s, i = %lu ,curr floor = %lf,road_id_array.size = %lu",__FUNCTION__,i,floor,road_id_array.size());
        floor_to_roadid.push_back({floor, road_id_array});

        if(!road_id_array.empty()){
            MFF_FOR_START(size_t j=0;j < road_id_array.size() ; j++){
                roadid_to_floor[road_id_array[j]] = floor;
                MFF_LOG_INFO("%s, road_id_array[%lu]:%d , %lf",__FUNCTION__,j,road_id_array[j],roadid_to_floor.find(road_id_array[j])->second);
                MFF_FOR_END
            }
        }

        MFF_FOR_END
    }

    //地图更新后，需要重新读取road_id对应的floor，防止新图中出现于旧图有相同的road_id对应不同的floor
    MREG_VALMEM_GET(lpnp_report, old_road_id) = -1;


    JsonReader mapinfo;
    reader.Get<JsonReader>("info", mapinfo);

    uint8_t max_floor_number = 0;
    size_t map_provider_parkingspc_count = 0;
    int32_t default_space_id = 0;
    JsonReader lpnp_start_point;
    JsonReader lpnp_end_point;
    JsonReader target_prk;
    maf_perception_interface::Point3d start_point{};
    maf_perception_interface::Point3d end_point{};

    mapinfo.Get<uint8_t>("floorNumber",max_floor_number);
    mapinfo.Get<size_t>("psdNumber",map_provider_parkingspc_count);
    mapinfo.Get<JsonReader>("learningStart",lpnp_start_point);
    mapinfo.Get<JsonReader>("learningEnd",lpnp_end_point);
    mapinfo.Get<JsonReader>("targetPrk",target_prk);
    mapinfo.Get<uint64_t>("mapBuildTime",MREG_VALMEM_GET(lpnp_report, build_time));
    target_prk.Get<int32_t>("targetPrkId",default_space_id);
    lpnp_start_point.Get<double>("x", start_point.x, 0.0);
    lpnp_start_point.Get<double>("y", start_point.y, 0.0);
    lpnp_start_point.Get<double>("z", start_point.z, 0.0);
    lpnp_end_point.Get<double>("x", end_point.x, 0.0);
    lpnp_end_point.Get<double>("y", end_point.y, 0.0);
    lpnp_end_point.Get<double>("z", end_point.z, 0.0);

    MREG_VALMEM_GET(lpnp_report, default_spc_id)  = default_space_id > UINT16_MAX ? UINT16_MAX: default_space_id;
    MREG_VALMEM_GET(lpnp_report, map_provider_parkingspc_count) = map_provider_parkingspc_count;
    MREG_VALMEM_GET(lpnp_report, max_floor_number) = max_floor_number;
    MREG_VALMEM_GET(lpnp_report, end_point).x =end_point.x;
    MREG_VALMEM_GET(lpnp_report, end_point).y =end_point.y;
    MREG_VALMEM_GET(lpnp_report, end_point).z =end_point.z;

    
    MFF_LOG_INFO("%s,start_point.x: %f y: %f  z: %f  end _point.x:  %f   y: %f  z: %f,, mapBuildTime:%lu ,targetPrkId %d",__FUNCTION__,
    start_point.x,start_point.y,start_point.z,end_point.x,end_point.y,end_point.z,MREG_VALMEM_GET(lpnp_report, build_time),MREG_VALMEM_GET(lpnp_report, default_spc_id));

    mjson::Json::object &landmarks_info = MREG_VAL_GET(landmarks_info_object);
    mjson::Json::array cruising_trajector_points;
    if(MREG_VALMEM_GET(mff_config, lpnp_hmi_debug)){
        landmarks_info["cruising_trajector_points"] = cruising_trajector_points;
    }
    //reset pnp response result
    MREG_VALMEM_GET(lpnp_report, map_routing_request_seq) = 0;
    MREG_VALMEM_GET(lpnp_report, map_routing_out_request_seq) = 0;
    MREG_VALMEM_GET(lpnp_report, map_routing_response) = false;
}



maf_perception_interface::Point3d Boot2Map(const maf_perception_interface::Point3d &boot_position, const Pose &map_to_boot) {
    Eigen::Quaterniond quaternion_map2boot(map_to_boot.rotation.w,
                                           map_to_boot.rotation.x,
                                           map_to_boot.rotation.y,
                                           map_to_boot.rotation.z);

    Eigen::Vector3d boot_p{boot_position.x, boot_position.y, boot_position.z};

    Eigen::Vector3d offset(-map_to_boot.translation.x,
                           -map_to_boot.translation.y,
                           -map_to_boot.translation.z);

    Eigen::Vector3d map_p(0,0,0);

    map_p(0) = boot_p(0) + offset(0);
    map_p(1) = boot_p(1) + offset(1);
    map_p(2) = boot_p(2) + offset(2);

    Eigen::Matrix3d rotate = quaternion_map2boot.toRotationMatrix().inverse();

    map_p = rotate * map_p;

    maf_perception_interface::Point3d res_p;
    res_p.x = map_p(0);
    res_p.y = map_p(1);
    res_p.z = map_p(2);
    return res_p;
}

double GetYaw(const Pose &map_to_boot, const Pose &q_boot_pose) {
    Eigen::Quaterniond map_to_boot_q(map_to_boot.rotation.w,
                                    map_to_boot.rotation.x,
                                    map_to_boot.rotation.y,
                                    map_to_boot.rotation.z);

    Eigen::Matrix3d map_to_boot_R = map_to_boot_q.toRotationMatrix();
    Eigen::Matrix3d boot_to_map_R = map_to_boot_R.transpose();
    // 在boot系下的旋转
    Eigen::Quaterniond q_boot(q_boot_pose.rotation.w,
                            q_boot_pose.rotation.x,
                            q_boot_pose.rotation.y,
                            q_boot_pose.rotation.z);
    Eigen::Matrix3d R_boot = q_boot.toRotationMatrix();
    // 转到map系
    Eigen::Matrix3d R_map = boot_to_map_R * R_boot;

    Eigen::Vector3d euler_angles;
    euler_angles(0) = std::atan2(R_map(1,0),R_map(0,0)); // yaw_in_map
    euler_angles(1) = std::atan2(-R_map(2,0),std::sqrt(R_map(2,1)*R_map(2,1)+R_map(2,2)*R_map(2,2))); // pitch_in_map
    euler_angles(2) = std::atan2(R_map(2,1),R_map(2,2)); // roll_in_map
    double yaw_in_map = euler_angles(0);// Z轴对应的欧拉角即为yaw

    return yaw_in_map;
}

maf_perception_interface::Point3d Map2UserStart(const maf_perception_interface::Point3d &map_position, const Pose &user_start_to_avp) {
    Eigen::Quaterniond quaternion_user_start_to_avp(user_start_to_avp.rotation.w,
                                                    user_start_to_avp.rotation.x,
                                                    user_start_to_avp.rotation.y,
                                                    user_start_to_avp.rotation.z);

    Eigen::Vector3d map_p{map_position.x, map_position.y, map_position.z};

    Eigen::Vector3d offset(-user_start_to_avp.translation.x,
                           -user_start_to_avp.translation.y,
                           -user_start_to_avp.translation.z);

    Eigen::Vector3d user_start_p(0,0,0);

    user_start_p(0) = map_p(0) + offset(0);
    user_start_p(1) = map_p(1) + offset(1);
    user_start_p(2) = map_p(2) + offset(2);

    Eigen::Matrix3d rotate = quaternion_user_start_to_avp.toRotationMatrix().inverse();

    user_start_p = rotate * user_start_p;

    maf_perception_interface::Point3d res_p;
    res_p.x = user_start_p(0);
    res_p.y = user_start_p(1);
    res_p.z = user_start_p(2);
    return res_p;
}

//用户建图起点坐标系到建图坐标系
maf_perception_interface::Point3d MapUserStart2Map(const maf_perception_interface::Point3d &map_user_start_position, const Pose &map_user_start_to_map) {
    Eigen::Quaterniond quaternion(map_user_start_to_map.rotation.w,
                                  map_user_start_to_map.rotation.x,
                                  map_user_start_to_map.rotation.y,
                                  map_user_start_to_map.rotation.z);
    Eigen::Matrix3d rotate = quaternion.toRotationMatrix();
    Eigen::Vector3d map_user_start_p{map_user_start_position.x, map_user_start_position.y, map_user_start_position.z};
    Eigen::Vector3d p = rotate * map_user_start_p;
    Eigen::Vector3d offset(map_user_start_to_map.translation.x, map_user_start_to_map.translation.y,
                           map_user_start_to_map.translation.z);
    p(0) = p(0) + offset(0);
    p(1) = p(1) + offset(1);
    p(2) = p(2) + offset(2);
    maf_perception_interface::Point3d res_p;
    res_p.x = p(0);
    res_p.y = p(1);
    res_p.z = p(2);
    return res_p;
}

void GetMapCoordinateTransformation(const maf_system_manager::ParkingLotInfo& parking_lot){
    //get coordinate transformation
    auto& pose = MREG_VALMEM_GET(lpnp_report, avp_map_to_map_start);
    JsonReader reader(parking_lot.render_data, JsonLib::kYYJson);

    // read generic data types ...
    reader.Get<double>("transformation.rotation.w", pose.rotation.w, 0.0);
    reader.Get<double>("transformation.rotation.x", pose.rotation.x, 0.0);
    reader.Get<double>("transformation.rotation.y", pose.rotation.y, 0.0);
    reader.Get<double>("transformation.rotation.z", pose.rotation.z, 0.0);

    reader.Get<double>("transformation.translation.x", pose.translation.x, 0.0);
    reader.Get<double>("transformation.translation.y", pose.translation.y, 0.0);
    reader.Get<double>("transformation.translation.z", pose.translation.z, 0.0);
}

uint32_t SendDeleteRequestToMapProvider(uint32_t cmd, std::vector<uint64_t> delete_map_list){
    uint32_t seq = MFF_MCORE::GenSequenceId();

    maf_system_manager::SysMapProviderParkingRequest request{};
    request.header.stamp = NOW_NS;
    request.header.seq = seq;

    request.cmd.value = cmd;

    std::vector<uint32_t> map_id_list;
    MFF_FOR_START(const auto mapid: delete_map_list){
        map_id_list.push_back(static_cast<uint32_t>(mapid));
        MFF_LOG_INFO("Get delete mapid:%lu.", mapid);
        MFF_FOR_END
    }
    request.request_info.target_partition_id_list = map_id_list;
    request.request_info.type.type = 1;

    MREG_PUBLISH(MAF_MapProviderParkingRequest, request);

    MFF_LOG_INFO("%s executed, and request.cmd is (%d), and seq is (%d)",__FUNCTION__, cmd, seq);
    return seq;
}

uint32_t SendLPNPCruisingRequestToPlanning(NSPReqCmdEnum cmd){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlanningRequest planning_request{};
    planning_request.header.stamp = NOW_NS;
    planning_request.header.seq = seq;
    switch(cmd){
        case NSPReqCmdEnum::STOP:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;//    kStop = 0x000e0002
        break;
        case NSPReqCmdEnum::STOP_WITH_GEAR_P:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;//    kStop = 0x000e0002
            planning_request.ccmd.gear_req.value = 1;
        break;
        case NSPReqCmdEnum::ONLY_TURN_OFF_LIGHT:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;
            planning_request.ccmd.brake_req.value = 2; //no brake
            MFF_LOG_INFO("Cruising Stop without brake.");
        break;
        default:
        MFF_LOG_ERROR("receive fault nsp cmd enum:%d", static_cast<uint8_t>(cmd));
        return 0;
    }

    MREG_PUBLISH(MAF_PlanningRequest, planning_request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MFF_LOG_INFO("%s executed, and cmd is (%d), seq is (%u) ,cmd.value is(%d) ,ccmd.gear_req.value is(%d)..", __FUNCTION__, (uint8_t)cmd, seq,
        planning_request.cmd.value ,planning_request.ccmd.gear_req.value);
    return seq;
}

void SetParkingLotReferencePointWithJson(const maf_mla_localization::MLALocalization& reference_point){
    const auto& config_file_path = MREG_VALMEM_GET(mff_config, pilot.lpnp_refercence_point_config_file);

    mjson::Json::object reference_point_json{};

    mjson::Json::object position_json{};
    position_json["position_global_longitude"] =
        reference_point.position.position_global.longitude;
    position_json["position_global_latitude"] =
        reference_point.position.position_global.latitude;
    position_json["position_global_altitude"] =
        reference_point.position.position_global.altitude;
    position_json["available"] = reference_point.position.available;
    reference_point_json["position"] = position_json;

    mjson::Json::object orientation_json{};
    orientation_json["euler_global_yaw"] =
        reference_point.orientation.euler_global.yaw;
    orientation_json["quaternion_global_w"] =
        reference_point.orientation.quaternion_global.w;
    orientation_json["quaternion_global_z"] =
        reference_point.orientation.quaternion_global.z;
    orientation_json["available"] = reference_point.orientation.available;
    reference_point_json["orientation"] = orientation_json;

    mjson::Json::object meta_json{};
    meta_json["timestamp_us"] = reference_point.meta.timestamp_us;
    meta_json["seq"] = reference_point.meta.seq;
    reference_point_json["meta"] = meta_json;

    std::string reference_point_string = ((mjson::Json)reference_point_json).dump();

    MffFile file(config_file_path);
    int ret = file.write_sync(reference_point_string);
    if (ret == 0){
        MFF_LOG_INFO("Record Reference Point %s.",reference_point_string.c_str());
    }
    else{
        MFF_LOG_ERROR("[WriteFile] SetParkingLotReferencePointWithJson FAILED!!!");
    }
}

void SendExtremeResetRequest(){
    return;//tmp hack
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_std::Header ego_request{};
    maf_std::Header vision_request{};

    ego_request.stamp = NOW_NS;
    ego_request.seq = seq;
    vision_request.stamp = NOW_NS;
    vision_request.seq = seq;

    JsonDoc doc{JsonLib::kYYJson};
    JsonObj reset_req{doc};
    JsonObj vision_req{doc};

    reset_req.Set("reset", "True");
    vision_req.Set("reset", "True");
    vision_req.Set("WHICH_CAR", "/opt/m/calib/this_car");
    vision_req.Set("publish_interval", 1);
    vision_request.frame_id = vision_req.Dump();

    ego_request.frame_id = reset_req.Dump();
    MREG_PUBLISH(MAF_VisionPerceptionResetRequest, vision_request);
    MREG_PUBLISH(MAF_EgomotionResetRequest, ego_request);

    MFF_LOG_INFO("SendExtremeResetRequest:ego_req:%s, vision_req:%s", ego_request.frame_id.c_str(), vision_request.frame_id.c_str());
    MREG_VAL_SET(send_extreme_reset_flag, true);
}

uint32_t SendLiteAVPInfoToPlanning(){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlanningRequest planning_request{};
    planning_request.header.stamp = NOW_NS;
    planning_request.header.seq = seq;
    planning_request.cmd.value = 655382;
    planning_request.parking_info.id = MREG_VAL_GET(target_parking_slot_id);
    planning_request.parking_info.parking_direction.value = 2002;
    MREG_PUBLISH(MAF_PlanningRequest, planning_request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MREG_VAL_GET(quick_apa_report).avp_odd_status_back_in = -1;
    MFF_LOG_INFO(
        "%s executed, and seq_cmd_id is (%d), parking_slot_id is %d",
        __FUNCTION__, seq, MREG_VAL_GET(target_parking_slot_id));
    return seq;
}

void SendParkStyleSetRequest(){
    static uint8_t parkin_style = 0;
    uint8_t sysm_parkin_style = 0;
    switch((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[2] & 0x30)){
        case 0:
            sysm_parkin_style = 0;
            break;
        case 0x10:
            sysm_parkin_style = 1;
            break;
        case 0x20:
            sysm_parkin_style = 2;
            break;
        case 0x30:
            sysm_parkin_style = 3;
            break;
        default:
            break;
    }

    if(parkin_style != sysm_parkin_style){
        parkin_style = sysm_parkin_style;
        uint8_t style_to_planning = 0;
        switch(parkin_style){
            case 1:
                style_to_planning = 2;
                break;
            case 2:
                style_to_planning = 1;
                break;
            case 3:
                style_to_planning = 0;
                break;
            default:
                break;
        }
        uint32_t seq = MFF_MCORE::GenSequenceId();
        maf_std::Header request{};
        request.stamp = NOW_NS;
        request.seq = seq;
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj root{doc};
        root.Set("planning_drive_style", style_to_planning);
        request.frame_id = root.Dump();
        MREG_PUBLISH(MFF_PARKING_STYLE, request);
        MFF_LOG_INFO("publish SendParkStyleSetRequest%s", request.frame_id.c_str());
    }
}

bool IsValidSlotType(const uint8_t slot_type){
    switch(slot_type){
        case 1:
        case 2:
        case 3:
        case 4:
            return true;
        default:
            return false;
    }
}
void SendAPATakeOverStopReq(){
    maf_system_manager::SystemCmdChildType stop_ccmd{};
    stop_ccmd.steering_req.value = maf_system_manager::SteeringReq::NO_STEERING_RESET;
    stop_ccmd.gear_req.value = maf_system_manager::GearReq::NO_REQ;
    stop_ccmd.brake_req.value = maf_system_manager::BrakeReq::NO_BRAKE;  // not brake
    stop_ccmd.light_req.value = maf_system_manager::LightReq::TURN_OFF;

    uint32_t seq =
        MFF_MCORE::SendParkingRequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP,
                                     0, 0, 0, ParkingPlanningMode::PLANNING_APA, stop_ccmd);
    MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
    MFF_LOG_INFO("SendAPATakeOverStopReq");
}

bool IsStateUNPFakeActive(const SMStatePtrT& state) {
    return mff::core::main::IsState(state, MFF_MCORE::NAME_STATE_STATEUNP_FAKE);
}

uint32_t SendNSPRequestToPlanning(NSPReqCmdEnum cmd){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_system_manager::SysPlanningRequest planning_request{};
    planning_request.header.stamp = NOW_NS;
    planning_request.header.seq = seq;
    switch(cmd){
        case NSPReqCmdEnum::START:
            planning_request.cmd.value = 0x000e0001;//    kStart = 0x000e0001
        break;
        case NSPReqCmdEnum::PUASE:
            planning_request.highway_info.function_mode.value = maf_system_manager::FunctionModeEnum::NRP;
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE;
        break;
        case NSPReqCmdEnum::PUASE_WITH_GEAR_P:
            planning_request.highway_info.function_mode.value = maf_system_manager::FunctionModeEnum::NRP;
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P;
        break;
        case NSPReqCmdEnum::CONTINUE:
            planning_request.highway_info.function_mode.value = maf_system_manager::FunctionModeEnum::NRP;
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_CONTINUE;
        break;
        case NSPReqCmdEnum::STOP:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;//    kStop = 0x000e0002
            planning_request.ccmd.light_req.value = 1;
        break;
        case NSPReqCmdEnum::STOP_WITH_GEAR_P:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;//    kStop = 0x000e0002
            planning_request.ccmd.gear_req.value = 1;
            planning_request.ccmd.light_req.value = 1;
        break;
        case NSPReqCmdEnum::STOP_WITH_GEAR_P_STEERING:
            planning_request.cmd.value = maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP;//    kStop = 0x000e0002
            planning_request.ccmd.steering_req.value = 1;
            planning_request.ccmd.gear_req.value = 1;
            planning_request.ccmd.light_req.value = 1;
        break;
        case NSPReqCmdEnum::CLOSE:
            planning_request.cmd.value = 0x000e0002;
        break;
        default:
        MFF_LOG_ERROR("receive fault nsp cmd enum:%d", static_cast<uint8_t>(cmd));
        return 0;
    }

    MREG_PUBLISH(MAF_PlanningRequest, planning_request);
    MREG_VAL_GET(command_responses)[seq].send_timestamp_ns = NOW_NS;
    MREG_VAL_GET(command_responses)[seq].response_map[ModuleType::PLANNING] = false;
    MFF_LOG_INFO("%s executed, and cmd is (%d), seq is (%u),ccmd.steering_req.value:(%d),ccmd.gear_req.value:(%d),ccmd.light_req.value:(%d)..", __FUNCTION__, (uint8_t)cmd, seq, planning_request.ccmd.steering_req.value, planning_request.ccmd.gear_req.value, planning_request.ccmd.light_req.value);
    return seq;
}

bool IsStateNpActive(const SMStatePtrT& state) {
    return mff::core::main::IsState(state, MFF_MCORE::NAME_STATE_NPACTIVE);
}

void PersonalizedRegulaSpeed(uint8_t &cruise_speed,bool is_get_raw_speed)
{
    if(!MREG_VAL_GET(regula_speed_status)){
        return;
    }
    auto& raw_limits = MREG_VAL_GET(raw_speed_last);
    if (MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode == 0x00){
        switch (MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed){
            case 1:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed < 5 ? cruise_speed : cruise_speed - 5;
                }else{
                    cruise_speed = cruise_speed + 5;
                }
                break;
            case 2:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed < 10 ? cruise_speed : cruise_speed - 10;
                }else{
                    cruise_speed = cruise_speed + 10;
                }
                break;
            case 3:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed < 15 ? cruise_speed : cruise_speed - 15;
                }else{
                    cruise_speed = cruise_speed + 15;
                }
                break;
            case 4:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed < 20 ? cruise_speed : cruise_speed - 20;
                }else{
                    cruise_speed = cruise_speed + 20;
                }
                break;
            case 5:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed + 5;
                }else{
                    cruise_speed = cruise_speed < 5 ? cruise_speed : cruise_speed - 5;
                }
                break;
            case 6:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed + 10;
                }else{
                    cruise_speed = cruise_speed < 10 ? cruise_speed : cruise_speed - 10;
                }
                break;
            case 7:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed + 15;
                }else{
                    cruise_speed = cruise_speed < 15 ? cruise_speed : cruise_speed - 15;
                }
                break;
            case 8:
                if(is_get_raw_speed){
                    cruise_speed = cruise_speed + 20;
                }else{
                    cruise_speed = cruise_speed < 20 ? cruise_speed : cruise_speed - 20;
                }
                break;
            default:
                cruise_speed = cruise_speed;
                break;
        }
        MFF_LOG_DEBUG("PersonalizedRegulaSpeed Mode(%d)Fixed(%d) cruise speed(%d).",MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode,MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed,cruise_speed);
    }
    if(MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode == 0x01){
        switch (MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per){
            case 1:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 1.05));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 1.05));
                }
                break;
            case 2:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 1.10));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 1.10));
                }
                break;
            case 3:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 1.15));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 1.15));
                }
                break;
            case 4:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 1.20));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 1.20));
                }
                break;
            case 5:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 0.95));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 0.95));
                }
                break;
            case 6:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 0.90));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 0.90));
                }
                break;
            case 7:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 0.85));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 0.85));
                }
                break;
            case 8:
                if(is_get_raw_speed){
                    cruise_speed = floor((float)(cruise_speed / 0.80));
                }else{
                    cruise_speed = ceil((float)(cruise_speed * 0.80));
                }
                break;
            default:
                cruise_speed = cruise_speed;
                MFF_LOG_DEBUG("PersonalizedRegulaSpeed Mode(%d) cruise speed(%d).",MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode,cruise_speed);
                break;
        }
    }
    MFF_LOG_DEBUG("PersonalizedRegulaSpeed Mode(%d),Per(%d),fixed(%d) cruise speed(%d).",MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode,MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per,MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed,cruise_speed);
}

CmResult IsUNPLaneChangePointMissedFunc(const double ttc_sec, const double distance_m) {
    CmResult check = false;
    const auto speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const int order_id = MREG_VALMEM_GET(unp_planning_info, order_id);
    const int lc_map_decision = MREG_VALMEM_GET(unp_planning_info, lc_map_decision);
    const auto lc_map_decisions = MREG_VALMEM_GET(unp_planning_info, lc_map_decisions);
    const double lc_map_decision_offset = MREG_VALMEM_GET(unp_planning_info, lc_map_decision_offset);
    const auto lc_map_decision_offsets = MREG_VALMEM_GET(unp_planning_info, lc_map_decision_offsets);


    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double laneset_distance_m = config.unp_lane_change_laneset_distance_m;
    double laneset_ttc_s = config.unp_lane_change_laneset_ttc_sec;

    // lc_map_decision < 0, means change lane to the left;
    // lc_map_decision > 0, means change lane to the right;
    // lc_map_decision == 0, means do not change lane
    bool lane_change_distance_all_zeros =
        std::all_of(lc_map_decision_offsets.begin(), lc_map_decision_offsets.end(), [](double i){return almost_zero(i);});
    if (((lc_map_decision == 0 && lane_change_distance_all_zeros) ||
        ((long)std::abs(lc_map_decision) > (long)(lc_map_decision_offsets.size() * 2)) ||
        (lc_map_decisions.size() !=  lc_map_decision_offsets.size())) && !CM(IsDuringNPLaneChange)()) {
        check = true;
        CM_TURN_TRUE(INFO, check, "");
        CM_TURN_FALSE(WARN, check, "");
    }
    std::vector<int> lane_Set_index;

    // 打印lane_Set_index全部元素
    std::string lane_Set_index_str = "lane_Set_index : ";
	if (lc_map_decision != 0) {
        //遍历计算每次变道是否满足要求

        // 挑选满足条件的车道index
        int lane_size = lc_map_decisions.size() > 32 ? 32 : lc_map_decisions.size();
        MFF_FOR_START (int i = 0; i < lane_size; ++i){
            if(lc_map_decision_offset > lc_map_decisions[i] * laneset_distance_m ||
                lc_map_decision_offset > lc_map_decisions[i] * speed * laneset_ttc_s){
                lane_Set_index.push_back(i);
            }
            MFF_FOR_END
        }

        MFF_FOR_START (auto index : lane_Set_index){
            lane_Set_index_str += std::to_string(index) + " ";
            MFF_FOR_END
        }


        // 结合当前车道order_id，挑选最近的车道index
        // 如果左右车道都满足条件, 且距离相同，优先选择变道方向的车道

        if(lane_Set_index.empty()){
            check = true;
            MFF_LOG_DEBUG("lane_Set_index is empty!");
        }else{
            if(std::find(lane_Set_index.begin(), lane_Set_index.end(), order_id) != lane_Set_index.end() ){
                check = lc_map_decision_offset < distance_m;
                MFF_LOG_DEBUG("lane1 is current_lane order_id is %d! ", order_id);
            }else{
                int large_index = -1;
                int large_index_gap = INT_MAX;
                int small_index = -1;
                int small_index_gap = INT_MAX;

                MFF_FOR_START (auto index : lane_Set_index){
                    if(index > order_id){
                        if(index - order_id < large_index_gap){
                            large_index_gap = index - order_id;
                            large_index = index;
                        }
                    }else{
                        if(order_id - index < small_index_gap){
                            small_index_gap = order_id - index;
                            small_index = index;
                        }
                    }
                    MFF_FOR_END
                }
                // 打印变量large_index
                MFF_LOG_DEBUG("large_index: %d, large_index_gap: %d, small_index: %d, small_index_gap: %d", large_index, large_index_gap, small_index, small_index_gap);

                int target_index = -1;
                if(large_index != -1 && small_index != -1){
                    if(large_index_gap != small_index_gap){
                        target_index = (large_index_gap < small_index_gap) ? large_index : small_index;
                    }else{
                        target_index = (lc_map_decision > 0) ? large_index : small_index;
                    }

                }else if(large_index != -1){
                    target_index = large_index;
                }else if(small_index != -1){
                    target_index = small_index;
                }
                if(target_index != -1){
                    if(lc_map_decision_offset < abs(lc_map_decisions[order_id] - lc_map_decisions[target_index]) * distance_m){
                        check = true;
                    }
                }
                // 打印target_index
                MFF_LOG_DEBUG("target_index: %d", target_index);
            }
        }
    }

    check = check && !CM(IsDuringNPLaneChange)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
}

uint32_t SendPNPRoutingRequest(uint32_t parking_slot_id){
    
    uint32_t seq = MFF_MCORE::SendPNPRoutingRequest(parking_slot_id);
    MREG_VALMEM_GET(lpnp_report, map_routing_request_seq) = seq;
    if(INT32_MAX == parking_slot_id){
        MREG_VALMEM_GET(lpnp_report, map_routing_out_request_seq) = seq;
        MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) = 0;
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).sendparkingout_timestamp_ns = NOW_NS;
        MREG_VAL_GET(lpnp_map_parking_space_code) = INT32_MAX;
    }
    MFF_LOG_INFO("%s,seq(%d)",__FUNCTION__,seq);
    return seq;
}

uint32_t SendIBSRequestToVehicleService(bool  standstill){
    uint32_t seq = MFF_MCORE::GenSequenceId();
    maf_endpoint::MffCommand ibs_request;
    JsonDoc doc{JsonLib::kYYJson};
    JsonObj ibs_req{doc};
    ibs_req.Set("mff_standstill_request", standstill);
    ibs_request.mff_vehicle_command.json_command = ibs_req.Dump();
    MREG_PUBLISH(MAF_MFFVehicleServiceControlCommand, ibs_request);
    MFF_LOG_INFO("SendIBSRequestToVehicleService, standstill :%d, ibs_req:%s", standstill,  ibs_request.mff_vehicle_command.json_command.c_str());
    return seq;
}

void  SendIBSRequest(){
    //send IBS request to vehicle service, when aiparkingsts from 43 to others, or from others to 43
    static uint8_t previous_ai_parking_state = 0;
    static bool send_override_reset_flag = false;
    static bool is_in_liteavp_mode = false;
    static bool is_send_ibs_req = false;
    if(static_cast<bool>(CM(IsApaModeAvpIn)()) != is_in_liteavp_mode){
        if(!CM(IsApaModeAvpIn)() && CM(IsAVPPowerModeOn)()){
            //auto to normal
            SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
        }
        is_in_liteavp_mode = static_cast<bool>(CM(IsApaModeAvpIn)());
    }

    if(CM(IsCurrentInAPASearchingin)()){
        static uint8_t current_gear = 0;
        if(current_gear != 0 && current_gear != MREG_VAL_GET(chassis_report_widget)->GetCurrentGear()){
            MREG_VALMEM_GET(apa_time_counter, ibs_gear_override_start_timestamp_ns) = NOW_NS;
        }
        current_gear =  MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
    }else{
            MREG_VALMEM_GET(apa_time_counter, ibs_gear_override_start_timestamp_ns) = 0;
            is_send_ibs_req = false;
    }
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) != previous_ai_parking_state){
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)){
                if(!CM(IsIBSReqWithinTime)() && ((CM(Is8155CarType)() && !is_send_ibs_req) || !CM(Is8155CarType)())){
                    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);
                    SendIBSRequestToVehicleService(true);
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus21.ReservedSubElement_u8 = 0x1;
                    is_send_ibs_req = true;
                }else{
                    MFF_LOG_INFO("gearoverride within time, cancel ibs req");
                }
            MREG_VALMEM_GET(apa_time_counter, ibs_gear_override_start_timestamp_ns) = 0;    
        }else if(previous_ai_parking_state ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)){
                if(CM(IsAPAEnterParkingWithBrake)() && CM(IsCurrentInAPASearchingin)()){
                    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
                }
                SendIBSRequestToVehicleService(false);
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus21.ReservedSubElement_u8 = 0x0;
                send_override_reset_flag = false;
        }
        previous_ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    }

    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING) && CM(IsCurrentInAPASearchingin)()
                && !send_override_reset_flag &&
                (CM(IsGearIntervened)() || CM(IsThrottleOverride)())){
            MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
            SendIBSRequestToVehicleService(false);
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus21.ReservedSubElement_u8 = 0x0;
            send_override_reset_flag = true;
    }
}

void SendMEBRequest() {
    
    const auto& aebcontrol_msg = MREG_VAL_GET(MAF_RTE_MFFToAEBControlInfo_Internal);

    MREG_PUBLISH(MAF_RTE_MFFToAEBControlInfo_Internal, aebcontrol_msg);
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
