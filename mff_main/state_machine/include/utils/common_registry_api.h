#pragma once

#include "mjson/mjson.hpp"
#include "core_mjson_helper.h"
#include "common_type.h"
#include "mff/utils.hpp"

// #include "maf_interface/maf_mff_rte.h"
// #include "maf_interface/maf_mff_soa.h"
// #include "maf_interface/maf_mff_ce.h"
// #include "maf_interface/maf_mff_cfdi.h"
#include "maf_interface/maf_dms.h"
#include "maf_interface/maf_worldmodel.h"
#include "maf_interface/maf_endpoint.h"
#include "maf_interface/maf_perception_interface.h"
#include "maf_interface/maf_std.h"
#include "maf_interface/maf_mla_localization.h"
#include "maf_interface/maf_framework_status.h"
#include "maf_interface/maf_hdmap.h"
#include "maf_interface/maf_calib_interface.h"
#include "TMAS/msf_interface/msf_lidar.h"
#include "TMAS/msf_interface/msf_hmi.h"
#include "TMAS/msf_interface/msf_define.h"
#include "TMAS/msf_interface.h"
#include <maf_interface/maf_system_manager.h>
using namespace TMAS;
#include "maf_interface/maf_recorder.h"

using namespace mff::utils;

namespace mff {
namespace ep33l {
namespace main {

// Internal Camera ID => pair of (bitmask, external id)
extern const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kFirstCameraGroupMap;
extern const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kSecondCameraGroupMap;
// Internal Camera ID => tuple of (index of DM array, bit offset, index of CM array)
extern const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> kCameraDMBitMap;

extern const double kEarthRadiusByM;                   // radius of the earth in Meter
extern const uint64_t kEgoPoseTimestampSearchStep;  // 10ms

// ==================Process functions ==================
void ProcessChassisReport(const std::shared_ptr<maf_endpoint::ChassisReport> &data);
//for DIY
struct Point {
    double x;
    double y;
};
template <typename T>
bool IsValueInVector(const std::vector<T>& vec, const T& value) {
    return std::find(vec.begin(), vec.end(), value) != vec.end();
}
//计算两点的中点
Point CalCenter(const Point& point1, const Point& point2);
//计算两点之间的距离
double CalDistance(const Point& point1, const Point& point2);
//判断点是否在凸多边形内
bool IsPointInPolygon(const maf_perception_interface::Point3f& p,
                      const std::vector<maf_perception_interface::Point3f>& polygon);
//计算两点间的三等分点
std::vector<maf_perception_interface::Point3f> CalTrisection(const maf_perception_interface::Point3f& point1, 
                                                             const maf_perception_interface::Point3f& point2);
std::vector<uint8_t> GetSelfSlotOccupiedZone();
std::vector<std::vector<maf_perception_interface::Point3f>> SplitParallelogram(std::vector<maf_perception_interface::Point3f> points, 
                                                                                   bool is_vertical_slot);
                                                                                   
void ProcessParkingSlots(const std::shared_ptr<maf_worldmodel::FusionAPA> &data);
void ProcessFusionSmoothDisplay(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult> &data);
void ProcessVisionRoadMark(const std::shared_ptr<maf_perception_interface::RoadMarkPerception> &data);
void ProcessLaneDetectionData(const std::shared_ptr<maf_perception_interface::RoadLinePerception> &data);
void ProcessRoadEdgeData(const std::shared_ptr<maf_perception_interface::RoadLinePerception> &data);
void ProcessFusionGroundLine(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult> &data);
void ProcessPerceptionLandmarkData(const std::shared_ptr<maf_perception_interface::RoadLinePerception> &data);
void ProcessBodyReport(const std::shared_ptr<maf_endpoint::BodyReport>& data);
void ProcessPredictionDetectionData(const std::shared_ptr<maf_worldmodel::PredictionResult> &data);
void ProcessFusionGroundLineResultData(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult>& data);
void ProcessSmoothObjectDetectionData(const
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);
void ProcessHMIIMUData(const std::shared_ptr<maf_std::Header> &data);
void ProcessSimplifiedRoadData(const std::shared_ptr<maf_std::Header> &data);
void ProcessRecorderFileService(const std::shared_ptr<maf_std::Header> &data);
void ProcessCPPlanningInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessHNPPlanningInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessUNPPlanningInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessMDebug(const std::shared_ptr<maf_std::Header> &data);
void ProcessIMPlanningInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessIMEPAInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessCFDIFdrStatus(const std::shared_ptr<maf_std::Header> &data);
void ProcessCFDIFclSstatus(const std::shared_ptr<maf_std::Header> &data);
void ProcessDMZRecorderStatus(const std::shared_ptr<maf_std::Header> &data);
void ProcessDMZFclStatus(const std::shared_ptr<maf_std::Header> &data);
//new for apa parking out
void ProcessParkingFusionManualApaParkingIn(const std::shared_ptr<maf_std::Header> &data);
void ProcessParkFusionEnvResponse(const std::shared_ptr<maf_std::Header> &data, ParkFusionEnvResponseType type = ParkFusionEnvResponseType::NONE);

void ProcessMSDPlanningSwitchInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessPlanningSwitchInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessEgoMotion(const std::shared_ptr<maf_mla_localization::MLALocalization> &data);
void ProcessLocalizationResult(const std::shared_ptr<maf_mla_localization::MLALocalization> &data);
void ProcessVehicleServiceInfo(const std::shared_ptr<maf_std::Header>& data);
// void ProcessWorldModelInfo(const std::shared_ptr<maf_std::Header> &data);
// void ProcessMapMatchedInfo(const std::shared_ptr<maf_std::Header> &data);
void ProcessSysMFucMode(const std::shared_ptr<TMAS::msf_hmi::SysMToMFF> &data);
void ProcessCruiseSetting(const std::shared_ptr<TMAS::msf_hmi::IcmPdu52> &data);
void ProcessDirectionIndicator(const std::shared_ptr<TMAS::msf_hmi::DircnIndPdu> &data);
void ProcessSpeedLimitSign(const std::shared_ptr<maf_perception_interface::MLocPerception> &data);

void ProcessLSystemManagerRequest(const std::shared_ptr<TMAS::msf_hmi::SysMToMFF> &data);
void ProcessHighFrequencyPDU(const std::shared_ptr<TMAS::msf_hmi::HighFreqCanPdu> &data);
void ProcessLowFrequencyPDU(const std::shared_ptr<TMAS::msf_hmi::LowFreqCanPdu> &data);
void ProcessDegradeControlData(const std::shared_ptr<TMAS::msf_hmi::VMSSafeToMFF>& data);
void ProcessFuncDiagData(const std::shared_ptr<TMAS::msf_hmi::FuncDiagSts>& data);
void ProcessAEBControlToMFFMonitor(const std::shared_ptr<TMAS::msf_hmi::AEBControlToMFFMonitor> &data);
void ProcessADASPlanningStatus(const std::shared_ptr<maf_std::Header> &data);
void ProcessHmiAppReportData(const std::shared_ptr<maf_std::Header> &data);
void ProcessInternalNaviRoutingRequest(const std::shared_ptr<maf_framework_status::RoutingRequest> &data);
void ProcessSOAInput(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg> &data);
void ProcessICMRequest(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg> &data);
void ProcessMapManagerResponse(const std::shared_ptr<maf_system_manager::SysMapManagerResponse> &data);
void ProcessMapManagerESR(const std::string& data);
void ProcessPersonlizedRegulaSpeed(const std::shared_ptr<TMAS::msf_hmi::RegulationSpeed> &data);
void ProcessTrafficLight(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data);
void ProcessHDMapHorizon(const std::shared_ptr<maf_hdmap::LocalMap> &data);
// wait for map protoc
void ProcessMapODDInfo(const std::shared_ptr<maf_hdmap::ODDData> &data);
//new for lidar
void ProcessLidarStatus(const std::shared_ptr<msf_lidar::LidarStatusReport> &data);
void ProcessLidarNotification(const std::shared_ptr<msf_lidar::LidarNotificationAck> &data);
//
void ProcessHDMAPLandmarkNavi(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void ProcessHDMAPLandmarkNaviParking(const std::shared_ptr<maf_landmark::LandmarkNavi> &data);
void ProcessDDLDLandmarkNavi(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void ProcessDDLDLandmark(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void ProcessDDLDLandmarkVIS(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void ProcessLaneBoundary(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void FillHMIDDLDLane(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void FillHMIDDLDLaneCenter(const std::shared_ptr<maf_landmark::LandmarkNavi>& data);
void ProcessDataForStartStopReminder(const std::shared_ptr<maf_landmark::LandmarkNavi> &data);
void ProcessTrafficDataForStartStopReminder(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data);
void CheckNearLaneFlag(const LaneBoundaryDirection& DIRECTION, const maf_landmark::LaneBoundaryNode& lane,
                         const Point3D& front_axle_center);
uint8_t GetDirectionTrafficLight(uint8_t direction);
uint8_t GetWarningType(uint8_t warning_type);
void ProcessTrafficDataForStartReminder(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data);
bool IsTrafficLightTurnToGreenInCurrentDirection(bool based_on_roadmark);

// Add for CE feature
void ProcessCEResult(const std::shared_ptr<maf_std::Header>& data);
void ProcessCameraNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void ProcessEgoMotionNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void ProcessParkingFusoinNodesStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void CheckCameraStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void CheckCameraConnectionStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void ProcessCameraFailsafeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);
void ProcessImageFailsafeCFDI();
void CheckMPAInitStatus(const std::shared_ptr<maf_framework_status::NodesStatus> &data);
void ProcessNodesStatus(const std::shared_ptr<maf_framework_status::NodesStatus> &data);
void ProcessIMNodesStatus(const std::shared_ptr<maf_framework_status::NodesStatus> &data);
void ProcessModuleResponse(ModuleType module, uint32_t command_id, bool result);

void ProcessIMModuleResponse(const ModuleType module, uint32_t command_id, bool result);
void ProcessIMModuleStatus(const std::shared_ptr<maf_framework_status::ModuleStatus>& data);
void ProcessRecorderEvent(const std::shared_ptr<maf_recorder::EventV2> &data);
void ProcessAfterSalesACResult(const std::shared_ptr<maf_calib_interface::AceResults>& data);
void CheckFTPNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data);


void ProcessMFFDebugger(const std::shared_ptr<maf_std::Header>& data);
void ProcessMSDPlanningPlan(const std::shared_ptr<maf_planning::Planning> &data);
void ProcessLPNPMappingInfo(const std::shared_ptr<maf_system_manager::LPNPMappingInfo>& data);
void ProcessPNPPlanningInfo(const std::shared_ptr<maf_std::Header>& data);
void ProcessMDEnableSignalCmd(const std::shared_ptr<maf_std::Header>& data);

void ProcessNaviTBTInfo(const std::shared_ptr<maf_tbt::NavigationInfo>& data);
void SendNavigationInfo(const std::shared_ptr<maf_tbt::NavigationInfo>& tbt_info);

//sentrymode related
void ProcessSentryDetectionData(const
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);

void ProcessEgomotionResetResponse(const std::shared_ptr<maf_std::Header>& data);
void ProcessVisionPerceptionResetResponse(const std::shared_ptr<maf_std::Header>& data);

void ProcessMEBObjects(const std::shared_ptr<maf_adas::StaticObstacleCollision> &data);

//sentrymode related
void ProcessSentryDetectionData(const 
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);
void ProcessSSMCurrentState(const 
    std::shared_ptr<maf_system_manager::SsmCurrentState> &data);
void ProcessIMADASResultData(const 
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);
// ================== Other Used functions ==================
// Initiate the actions in global regsitry, which will be executed when 'MREG_EXEC' called

void InitRegistry();
void InitDebounceManager();
void RegistryRoutineEndingTask();
void PrintLog();
//void LoadMFFConfig(std::string config_file);
void GetVehicleParam(std::string vehicle_param_file);
void GetWheelParam(std::string wheel_param_file);
uint64_t GetLidarLastCalibTimestampSec(std::string lidar_calib_result_file);

void GetMFFCommitID();
void CleanLaneChangeMissed();
void GetMFFMonitor(std::string mff_monitor_file);
// void LoadMFFConfig(std::string config_file);
void GetPowerDownResettableConfig(std::string config_file_path);
bool LoadVehicleVariantConfiguration(std::string config_file_path);
bool GetFFFConfig(std::string config_file);
void GetAreaList(std::string config_file);
void GetLidarOnlineCalibStatus();

Eigen::Matrix3d rollPitchYawToMatrix(double roll, double pitch, double yaw);
Point3D BootToCar(const Point3D& point, const uint64_t& egopose_timestamp_us);
Point3D CarToBoot(const Point3D& point, const uint64_t& egopose_timestamp_us);
double CalculateSLIFDistance(const uint8_t limit);
bool IsLocationValid(double lon, double lat);
double CalculateWGS84Distance(double lon_a, double lat_a, double lon_b, double lat_b);
void FillInHMIRoadMarker(const maf_perception_interface::Lane& lane, TMAS::msf_define::RoadMarkStruct& markers);
void FillInHMILaneLines(const maf_perception_interface::Lane& lane, TMAS::msf_define::LaneLineStruct& lines);
double GetPolyLaneYCoordinate(const std::vector<float>& coefficients, const double& x);
uint64_t GetNearestPoseTimestamp(uint64_t observation_time);
Point3D GetPositionOffsetAtTime(const Point3D& position, uint64_t egopose_timestamp);
Point3D GetFrontBumperOffset(uint64_t egopose_timestamp);
Point3D GetFrontAxelCenterOffset(uint64_t egopose_timestamp);
double GetBoundaryYawAtX(const maf_perception_interface::Lane& lane, double x);
double GetDistancePointToSegment(const Point3D& point, const Point3D& segment_start,
                                 const Point3D& segment_end);
double GetLaneWidthAtX(const maf_perception_interface::Lane& left_lane,
                       const maf_perception_interface::Lane& right_lane, double left_yaw,
                       double right_yaw, double x);
double GetLaneWidthAtXNew(const maf_landmark::LaneBoundaryNode& left_lane,
                       const maf_landmark::LaneBoundaryNode& right_lane, double left_yaw,
                       double right_yaw, double x);
bool IsTargetLaneStable(const maf_perception_interface::Lane& ego,
                        const maf_perception_interface::Lane& target);
void LaneChangeStatusCheck(const std::shared_ptr<maf_perception_interface::RoadLinePerception>& data);
double CalculateCornerToObjectDistance(
    const Point3D& corner, const maf_perception_interface::PerceptionFusionObjectData& object);
void MapDistanceToHMIValue(double distance, uint8_t& hmi_val);
// void ProcessCornerCollisionWarning(
//     const maf_perception_interface::PerceptionFusionObjectData& object,
//     maf_mff_soa::SOA_ObstacleDistStruct& hmi_corners);
void ProcessObjectLaneInfo(const maf_perception_interface::PerceptionFusionObjectData& object);
void ClearSpeedLimitOnTurnOrUturn();
void SendNavigationEvent(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg>& navi_info);
void ProcessELKObject(const std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);
void ProcessHighlightScene(const std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data);
void ProcessHighlightModelOutput(const std::shared_ptr<maf_std::Header> &data);
void ProcessADASPerception(const std::shared_ptr<maf_perception_interface::ADASPerception>& data);
void ProcessMagicCarpetResult(const std::shared_ptr<maf_perception_interface::MagicCarpetResult>& data);
void ProcessPerceptionADBInfo(const std::shared_ptr<maf_perception_interface::ADBInfo>& data);
void ProcessEyedistance(const TMAS::msf_define::TrafficCamera& trafficcamera);
void ProcessFusionParkingSlotMapping(const std::shared_ptr<maf_std::Header>& data);
void ProcessMapProviderParkingResponse(const std::shared_ptr<maf_system_manager::SysMapProviderParkingResponse>& data);
void FeedMFR(const std::vector<maf_perception_interface::Point3f> &seg_points, mjson::Json::array &json_array);
void FeedMFR3D(const std::vector<maf_perception_interface::Point3d> &seg_points, mjson::Json::array &json_array);
void ProcessTrafficEyedistance(const TMAS::msf_define::TrafficCamera& soa_trafficcamera, 
                               mff::ep33l::main::BusLaneCameraInfo& global_camera_info,
                               int32_t traffic_eye_type);
bool IsLPNPReferencePointInJsonKeyValid(JsonReader json);
void GetLPNPReferencePoint(std::string config_file_path);
void ProcessSensorGnssRtk(const std::shared_ptr<maf_gps_imu::MLAGnss>& data);
void ProcessMapProviderNaviInfoData(const std::shared_ptr<maf_std::Header>& data);
void ProcessDMSData(const std::shared_ptr<maf_dms::DMS>& data);
void ProcessDMSNodesStatusData(const std::shared_ptr<maf_framework_status::NodesStatus>& data);

}  // namespace main
}  // namespace ep33l
}  // namespace mff



#define GET_CAMERA_STATUS(OFFSET_BIT)                                                                           \
    if((node.detail_status & 0x00ff) == 0x00 && node.detail_status != 0x0e00){                                  \
        camera_bit_status |= (1 << OFFSET_BIT);                                                                 \
    }                                                                                                           \
    if(node.detail_status == 0x0e00){                                                                           \
        std::string fps_tmp;                                                                                        \
        JsonReader reader(node.message, JsonLib::kYYJson);                                                      \
        reader.Get("fps", fps_tmp, std::string("error"));                                                       \
        if(fps_tmp != "error"){                                                                                         \
            if(fps_tmp == ""){                                                                                          \
                camera_fps_error |= (1 << OFFSET_BIT);                                                                 \
            }else{                                                                                                      \
                auto fps_d = std::stod(fps_tmp);                                                                        \
                if(fps_d < 0.99){                                                                                       \
                    camera_fps_error |= (1 << OFFSET_BIT);                                                             \
                }                                                                                                      \
                MFF_LOG_DEBUG("CheckCameraStatus camera %d fps is %f", OFFSET_BIT, fps_d);                              \
            }                                                                                                           \
        }                                                                                                               \
    }

