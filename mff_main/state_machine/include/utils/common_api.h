#pragma once
#include "common_type.h"
#include "mff/utils.hpp"
#include <fstream>

// #include "maf_interface/maf_mff_rte.h"
// #include "maf_interface/maf_mff_soa.h"
#include "maf_interface/maf_framework_status.h"
#include "TMAS/msf_interface/msf_lidar.h"
#include "maf_interface/maf_gps_imu.h"
#include "maf_interface/maf_hdmap.h"
using namespace TMAS;
#include "mjson/mjson.hpp"
namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

using namespace maf_perception_interface;

bool IsEqualTrackId(maf_landmark::TrackId id_1, maf_landmark::TrackId id_2);
bool IsEqualRoadId(maf_landmark::TrackId id_1, maf_landmark::TrackId id_2);
uint64_t TrackIdToHMIId(maf_landmark::TrackId track_id);

// ************************* Helper function for easy process *************************
std::string ReadCalibrationFlag();
CalibrationStatus GetCalibrationStatus();
uint32_t CheckNodesHealth();
bool RewriteCalibrationResult(CalibrationStatus mode);
// camera reset
std::string ReadResetFlag();
uint8_t GetResetStatus();

std::string ReadSaveEnvFlag();
uint8_t GetSaveEnvStatus();
bool RewriteSaveEnvFlag(uint8_t mode);


bool RewriteResetFlag(uint8_t mode);

// new for lidar
bool RewriteLidarCalibrationResult(CalibrationStatus mode);
//

void CheckParkingFusionDetailStatus();
void CheckDDParkingFusionDetailStatus();

std::string ExtractCameraStatusFromLog(const std::string& log_file_path,
                                       const std::string& match_regex, uint8_t group_id = 0);

void CalculateCruiseSpeed(bool Increase, bool long_press);
void CalculateCruiseTimeDistance(bool Increase);
void ClearOldSDLimits();
uint8_t GetHDMapSpeedLimit();
FusionSpeedLimit GetHNPHighWaySpeedLimit(bool is_ddld, bool is_fake = false, bool is_preactive = false);
FusionSpeedLimit GetUNPHighWaySpeedLimit(bool is_ddld, bool is_fake = false, bool is_preactive = false);
FusionSpeedLimit GetRampSpeedLimit(bool is_ddld);
FusionSpeedLimit GetSpeedLimit(bool is_ddld,bool is_hnp = false, bool is_fake = false, bool is_preactive = false);

void SetCruiseSpeedByVoice(uint8_t voice_speed_value);
void SetCruiseDistanceByVoice(uint8_t voice_distance_level);
void TriggerEvent(const std::string& event);

bool IsMrmActive(const SMStatePtrT& state);
bool IsForbiddenActive(const SMStatePtrT& state);
bool IsEPAStandby(const SMStatePtrT& state);
bool IsFollowCPActive(const SMStatePtrT& state);
CmResult IsTrajectoryNeeded();
void CheckSystemClockJittering();
void MonitorCameraService();
void SendFotaInfo();
void DebounceManagerUpdate();
void ResetCameraDIDAndFuncStatus();
void SetCameraStatusFromNodestatus(const uint16_t& camera_detail_status, const uint8_t& camera_id);
void SetDIDCameraError(const uint8_t& camera_id, const uint16_t& camera_bit_status);
void SetDIDB350CameraDiff(const std::vector<maf_calib_interface::CameraCalibInfo>& camera_calib_data);
void SetDIDB030CameraStatus(uint8_t camera_name, uint8_t code);
void SetDIDSensorError(const uint8_t& camera_id);
// void SetDIDB110CameraStatus(uint8_t camera_name, uint8_t code);
void SetDIDB031Camera45Status(uint8_t camera_name, uint8_t code);
void SetDIDB031ACEStatus(TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response response);
void SetDIDIMUStatus(uint8_t error);
// camera_id is bitmask which may contain multiple camera names
void SetCameraCalibStatus(uint32_t camera_id, CameraCalibStatusType status);
void SetCameraFailsafeStatus(uint32_t camera_id, maf_framework_status::NodeStatus node_status);
void SetCameraStatusToCan();
// ************************* MFF to RTE&SOA API *************************
void Send5A01Response(const TMAS::msf_hmi::Routine_Enter_Factory_EOL_mode_0x5A01_Response& response);
void Send5A02Response(const TMAS::msf_hmi::Routine_Write_Calibration_station_info_0x5A02_Response& response);
void Send5A03Response(const TMAS::msf_hmi::Routine_Check_Factoory_calibration_environment_0x5A03_Response& response);
void Send5A04Response(const TMAS::msf_hmi::Routine_Start_Factory_Calibration_and_get_result_0x5A04_Response& response);
void Send6A01Response(const TMAS::msf_hmi::Routine_Enter_Online_EOL_mode_0x6A01_Response& response);
void Send6A02Response(const TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response& response);
// new for lidar
void Send6A04Response(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response& response);
void Send6A03Response(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_EOL_0x6A03_Response& response);
void SetDMLidarStatus();
void SendLidarErrorCFDI();
void SetDIDLidarStatus(TMAS::msf_define::MeasuredValue_Lida_EOL_calibration_status_0xb007& all_lidars, uint8_t lidar_id, uint8_t error);
void SetDIDACELidarSts(TMAS::msf_define::MeasuredValue_Lida_online_calibration_status_0xb008& all_lidars, uint8_t lidar_id, uint8_t error);
void SetDIDACELidarRep(const TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response& response);

//
void SendDiagnosticData();
void SendDIDMessage();
void SetParkingOutSigToSysM();
void SendMainFuncManagerToSysM();
void SendFuncTMToCan();
void SendCalMFFToAdapter();
void SendSOAOutput();
void SendSOADataUploadOutput();
void SendSOANaviResponse();
void SendSuspensionReport();
void SendLidarAck();
void SendODFilter();
void SetSOASentryResp();
void SendELKOutput();
//**************************MFF TOMSF API NEW FOR LIDAR*****************
void AckToLidarNotification();
void SendSOARequest(std::string soa_request = "");
void SendCERequest();
void SendDLPRes();

void ResetReportTimeCounter();

// ************************* MFF to MAF API *************************
uint32_t SetFunctionMode(FunctionMode mode);
uint32_t EnableAutoDrive(bool enable);
uint32_t SetStandstillCmd(StartStop flag);
uint32_t SetDrivingStyle(DrivingStyle type);
// uint32_t SendRBData(std::map<uint32_t, std::vector<std::tuple<float, float, float>>> data);
uint32_t SetLaneChangeCmd(LaneChangeDirection direction, LaneChangeType type);
void SetNaviModeCmd(uint8_t navi_mode);
void ProcessHDMAPMapSpeed(bool is_hnp_state, bool is_fake = false);
void ProcessDDLDMapSpeed(bool is_hnp_state, bool is_fake = false);
uint32_t SetHdmapHNPCruiseSpeedAndTimeDistance(bool is_active = false, bool is_resume = false);
uint32_t SetDdldHNPCruiseSpeedAndTimeDistance(bool is_active = false, bool is_resume = false);
uint32_t SetHdmapUNPCruiseSpeedAndTimeDistance(bool is_active = false, bool is_resume = false);
uint32_t SetDdldUNPCruiseSpeedAndTimeDistance(bool is_active = false, bool is_resume = false);
uint32_t SetCPCruiseSpeedAndTimeDistance(bool is_cp_active, bool is_resume = false, bool is_up_or_down_grade = false);
uint32_t SendCruiseSpeedAndTimeDistance(uint8_t target_speed, uint8_t current_cruise_time_distance);
uint32_t SetCPCruiseSpeedAndTimeDistancebyThrottle();
uint32_t SetCPCruiseSpeedAndTimeDistancebyFollowcar();
uint32_t SetCruiseSpeedAndTimeDistancefromHNPFake();
uint32_t SendMRCCmd(MRCType type);
uint32_t SendSystemManagerInfoParking(const std::string &status, uint32_t parking_slot_id);

uint32_t EnableCalibrationModule(RunningMode mode, ControlCmd command);
void StopLidarCalibrationModule();
uint32_t RequestACE(uint32_t cmd, uint32_t camera_id = INT32_MAX);

uint32_t RequestPLAC(bool start);
uint32_t SwitchPlanningMode(FunctionMode mode);

void ProcessConfirmLaneChangeStatus();
void CalculateHandsOffWarning();

void SetLDWPStatus(uint8_t status, uint8_t sensitivity_level, bool ldw_only);
void SendControllerRequest();
void SendPMARequest();
void SendResetEnvRequest();
void SendUssRequest();
void SetInfoForCFDI(const std::string& event_info, uint32_t reason_code = 0);
void ExecutorECUReason(std::string event_type,mjson::Json::array& reasons);
void PrintInfoForLDM();
void EnableSafetyModule();

//new for apa parking out
void SendSaveEnviromentInfoRequst();
void SendResetToParkingFusion();
//for DIY
void SendParkingFusionSelfSelectedParkingSlot();
//new for rpa
void SetTargetSlotCenterPosToCAN();
//new for sentry mode report
uint32_t SetSentryMode();
void SendSentryStatusInfo();
//suppress camera detection request
void SendSuppressCameraDetectionRequest();
//LiteAVP related
uint32_t SendLiteAVPInfoToPlanning();


uint32_t SendRequestToParkingFusion(ParkFusionReqType req_type);

void SendImFilterInfo(const std::string& event_info, uint32_t reason_code = 0,uint32_t cmd_id = 0);
void SendHmiAppInfo();

void ProcessHNPSaftyNvaiMode();
uint32_t RequestCameraService(const uint32_t& command_type);
uint32_t RequestACECameraServiceStart(const uint32_t& command_type);
uint32_t SetTargetSLIFSpeed(uint8_t target_speed);

uint32_t SetTargetAutoSLIFSpeed();
uint32_t SetTargetManualSLIFSpeed();
void PersonalizedRegulaSpeed(uint8_t &cruise_speed,bool is_get_raw_speed =false);

void SetACCAutoToCPTimer();
void ResetACCAutoToCPTimer();
void CheckSafetyModuleStatus();
void MonitorIPDStatusOK();
void SendParkingInfo();
void SendStartMsg();
void SendCPPlanningInfo();
void SetMFFConfigSwitchToPlanning();
void SetActiveRearWheelSwitchToPlanning();
void SendETCSwitchToPlanning();
void SendAESStatus(uint8_t state);
uint32_t SetTraffficFnToPlanning(uint8_t type = 0);
void SendHMIWithDebounce(bool condition, uint8_t message_coding, uint8_t debounce_frame_count, bool& sent_msg, uint64_t& count);
void SetConditionStartTimestamp(bool condition, uint64_t& timestamp_ns);

uint32_t SetEPARunningMode();
uint32_t SetEPAFunctionMode();
uint32_t SetRunningMode(RunningMode mode);
uint32_t SetEPARunningModeInUnderGround();
uint32_t SetIMParkingWodeMode();
uint32_t SetEPAStoppingMode();
uint32_t SendEPARequestToPlanning(uint32_t cmd, uint32_t parking_slot_id = 0, uint32_t parking_out_direction = 0);
void ActionEnterEPA();
void ActionExitEPA();
void ActionEPAToRADSConfirming();
void ActionEPAToRADSScanning();
void SendEPAMsg();
void SendRadsMsg();
void SendAPAInMsg();
void SendAPAOutMsg();
void SendRPAOutMsg();
void SendRPAMsg();
uint32_t EnableIMAutoDrive(bool enable);
void CalculateEPADistance(double front_dis, double rear_dis, bool to_right);
void CalculateEPADistance2Version(double front_dis, double rear_dis, bool to_right);
void SetAIPilotSysStsInHMO(FunctionMode mode);
float CalculateEPAAngle(double front_wheel_horizontally_dis_, double rear_wheel_horizontally_dis_, bool move_to_right);
void DowngradeDecCruiseSpeed();
void SendHMIMsg();
void SendNSPMsg();
void UpdateRegularSpeedFile(uint8_t fix,uint8_t per,uint8_t mode);
void LpnpMappingCmdWarning();
void LpnpCruisingCmdWarning();
void SendExtremeResetRequest();

//send apa intelligent driving trip report
void CalculateAPAIntelligentDrivingTripReport();
void SendAPAIntelligentDrivingTripReport();
void SendLPNPMsg();
void SendParkStyleSetRequest();
bool IsValidSlotType(const uint8_t slot_type);
void SendAPATakeOverStopReq();
//set byte api
template<typename T>
void setByteToOne(int byteIndex, T& number) {
    unsigned char* bytePtr = reinterpret_cast<unsigned char*>(&number);
    bytePtr[byteIndex] |= 0x01;
}

template<typename T>
void setByteToZero(int byteIndex, T& number) {
    unsigned char* bytePtr = reinterpret_cast<unsigned char*>(&number);
    bytePtr[byteIndex] &= 0xFE;
}

void CheckModulesReady(const node_status::NodeType& module, const std::shared_ptr<maf_framework_status::NodesStatus>& data);

//set byte api
template<typename T>
void SetBits(int bitIndex, int bits, T& number) {
    const T mask = static_cast<T>(3) << (bitIndex * 2);  // 创建掩码以设置对应的两位
    number &= ~mask;  // 将要设置的两位清零
    number |= (bits & 3) << (bitIndex * 2);  // 将给定的两位设置为指定的数
}

#include <type_traits>
#include <limits>

// 设置任意整数类型中指定位置的比特位为1
template<typename T>
typename std::enable_if<std::is_integral<T>::value>::type
setBitToOne(T& value, std::size_t BitPosition) {

    value |= static_cast<T>(1) << BitPosition;
}

// 设置任意整数类型中指定位置的比特位为任意值
template<typename T>
typename std::enable_if<std::is_integral<T>::value>::type
setBitToValue(T& value, std::size_t BitPosition, bool BitValue) {
    // 清除指定位置的比特
    T mask = ~(static_cast<T>(1) << BitPosition);
    value &= mask;
    // 设置新的比特值
    T bitValue = static_cast<T>(BitValue) << BitPosition;
    value |= bitValue;
}

// 清零任意整数类型中指定位置的比特位（设置为0）
template<typename T>
typename std::enable_if<std::is_integral<T>::value>::type
setBitToZero(T& value, std::size_t BitPosition) {
    // 计算出与目标比特位相反的掩码，并按位与操作来清除该比特位
    value &= ~(static_cast<T>(1) << BitPosition);
}

// 获取任意整数类型中指定位置的比特位值（0或1）
template<typename T>
typename std::enable_if<std::is_integral<T>::value, bool>::type
getBitValue(const T& value, std::size_t BitPosition) {

    // 右移并按位与操作，获取指定位置的比特位值
    return (value >> BitPosition) & static_cast<T>(1);
}
// for lpnp

void SyncAPAMsgtoLPNP();
void CruisingFailureWarning();
void MappingFailureWarning();
void SetAiParkingState();
void ResetAiparkingState();
uint8_t GetTargetSlotType();
uint8_t GetParkOutSlotType();
void SendBusLaneMsg();
//sentry mode related
SentryModeObjectInfo UpdateSentryObjInfo(const maf_perception_interface::PerceptionFusionObjectData &object);
uint64_t LidarCalibSecToUnixTimestamp(const std::string& dateStr);
void GetLidarOnlineCalibrationRunning();
void SetVehiclePosition(int mapid,int floor,double posx,double posy,double posz);

int CalculateFloorNumber(int road_id, int slope_type);

void GetMapCoordinateTransformation(const maf_system_manager::ParkingLotInfo& parking_lot);
void SendICMMapProviderHMI(const maf_system_manager::ParkingLotInfo& parking_lot);

void saveMapProviderRoadData(const std::string &renderdata_json, ParkingMap &parking_map);
float getMapZ(int curr_road_id, float curr_floor,  ParkingMap &parking_map);
bool isIntegerFloat(float number);
const  float float_max = std::numeric_limits<float>::max();

maf_perception_interface::Point3d Boot2Map(const Point3d &boot_position, const Pose &map_to_boot);
maf_perception_interface::Point3d Map2UserStart(const Point3d &map_position, const Pose &user_start_to_avp);
maf_perception_interface::Point3d MapUserStart2Map(const maf_perception_interface::Point3d &map_user_start_position, const Pose &map_user_start_to_map);
double GetYaw(const Pose &map_to_boot, const Pose &q_boot_pose);

uint32_t SendDeleteRequestToMapProvider(uint32_t cmd, std::vector<uint64_t> delete_map_list);

uint32_t SendLPNPCruisingRequestToPlanning(NSPReqCmdEnum cmd);

void SetParkingLotReferencePointWithJson(const maf_mla_localization::MLALocalization& reference_point);

uint32_t SendIBSRequestToVehicleService(bool  standstill);
void  SendIBSRequest();

// 模板函数，将序列容器元素合并成一个字符串再打印
template<typename Container>
std::string concatenateContainerToString(const Container& container) {
    std::ostringstream oss;
    oss << "["; // 开始字符串
    for (const auto& element : container) {
        oss << element << ", ";
    }
    // 移除最后一个逗号和空格
    if (!container.empty()) {
        oss.seekp(-2, std::ios_base::end);
    }
    oss << "]"; // 结束字符串
    return oss.str();
}


bool IsStateUNPFakeActive(const SMStatePtrT& state);
uint32_t SendNSPRequestToPlanning(NSPReqCmdEnum cmd);
bool IsStateNpActive(const SMStatePtrT& state);

CmResult IsUNPLaneChangePointMissedFunc(const double ttc_sec, const double distance_m);
uint32_t SendPNPRoutingRequest(uint32_t parking_slot_id);

void SendMEBRequest();

}  // namespace main
}  // namespace ep33l
}  // namespace mff
