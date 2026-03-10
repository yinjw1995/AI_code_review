#include "core_mlog_macro.h"
#include "mff_main_node.h"
#include "mtime_core/mtime.h"
#include "timeline/timeline_mfr.h"
#include "mjson/mjson.hpp"
#include "maf_interface_lite_convert/maf_adas.hpp"

#include "utils/mff_factory.hpp"
#include "utils/system_process.h"
#include "utils/core_system_process.h"
#include "utils_common.h"

#include <cstdlib>  // std::getenv
#include <cstring>  // std::strlen & std::strcat
#include <regex>

namespace mff {
namespace ep33l {
namespace main {

bool MFFMainNode::on_init(mfr::MFRNodeHandle *nh) {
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
        "mlog_config_file", false, "/app/m/modules/mff/resource/mlog_config_main.json");
    MFF_MCOMMON::mlog_init(mlog_config_file);

    // Init MTime
    mtime::MTimeConfig config{};
    config.timeline_type = mtime::MTIMELINE_TYPE_mtime_customize_timeline;
    config.node_handle = nh;
    std::shared_ptr<mtime::Timeline> timeline =
        std::make_shared<mtime::TimelineMFR>(config.node_handle);
    config.timeline = timeline;
    MTIME()->init(config);

    // int sub_queue_size = param_reader.get<int>("sub_queue_size", false, 50);
    // int pub_queue_size = param_reader.get<int>("pub_queue_size", false, 10);

    //new for dmz
    REG_SM_SUB(MFF_RTE_DebugInfo_Internal);
    REG_SM_SUB(MFF_RTE_VehInfo_Internal);

    REG_SM_SUB(MFF_RTE_SystemManagerRequest_Internal);
    REG_SM_SUB(MFF_RTE_AEBMonitor_Internal);
    REG_SM_SUB(MFF_RTE_DiagnosticReport_Internal);
    REG_SM_SUB(MFF_RTE_DegradeControlIn_Internal);
    REG_SM_SUB(MFF_RTE_VIN);
    REG_SM_SUB(MFF_RTE_LowFrequencyCanPdu_Internal);
    REG_SM_SUB(MFF_RTE_HighFrequencyCanPdu_Internal);
    REG_SM_SUB(MFF_RTE_5A01Request_Internal);
    REG_SM_SUB(MFF_RTE_5A02Request_Internal);
    REG_SM_SUB(MFF_RTE_5A03Request_Internal);
    REG_SM_SUB(MFF_RTE_5A04Request_Internal);
    REG_SM_SUB(MFF_RTE_6A01Request_Internal);
    REG_SM_SUB(MFF_RTE_6A02Request_Internal);

    //new for lidar
    REG_SM_SUB(MFF_RTE_6A04Request_Internal);
    REG_SM_SUB(MFF_RTE_6A03Request_Internal);
    REG_SM_SUB(MSF_LidarModeResponse);
    REG_SM_SUB(MSF_LidarCalibrationResultResponse);
    REG_SM_SUB(MSF_LidarStatusReport);
    REG_SM_SUB(MSF_LidarNotification);
    //
    REG_SM_SUB(MFF_RTE_LdpMonitorToMFF);
    REG_SM_SUB(MFF_RTE_IcmPdu52_Internal);
    REG_SM_SUB(MFF_RTE_DircnIndPdu_Internal);
    REG_SM_SUB(MFF_RTE_SOAInput_Internal);
    REG_SM_SUB(MAF_BodyReport);
    REG_SM_SUB(MAF_ChassisReport);
    REG_SM_SUB(MAF_WheelReport);
    REG_SM_SUB(MAF_ADASMEBResult);
    REG_SM_SUB(MAF_CPPlanningInfo);
    REG_SM_SUB(MAF_HNPPlanningInfo);
    REG_SM_SUB(MAF_PNPPlanningInfo);
    REG_SM_SUB(MAF_UNPPlanningInfo);
    REG_SM_SUB(MAF_VehicleServiceInfo);
    REG_SM_SUB(MAF_HNPHdmapAvailableInfo);
    REG_SM_SUB(MAF_HNPDdldAvailableInfo);
    REG_SM_SUB(MAF_UNPHdmapAvailableInfo);
    REG_SM_SUB(MAF_UNPDdldAvailableInfo);
    REG_SM_SUB(MAF_IMPlanningInfo);
    REG_SM_SUB(MAF_IMEPAInfo);
    REG_SM_SUB(MAF_ControllerInfo);
    // REG_SUB(MAF_WorldModelInfo,"mff_main_sub", sub_queue_size);
    REG_SM_SUB(MAF_SensorServiceInfo);
    REG_SM_SUB(MAF_Simplified);
    REG_SM_SUB(MAF_EgoMotion);
    REG_SM_SUB(MAF_LocalizationResult);
    REG_SM_SUB(MAF_FusionGroundLineResult);
    REG_SM_SUB(MAF_FusionPredictionResult);
    REG_SM_SUB(MAF_FusionSmoothObjectResult);
    REG_SM_SUB(MAF_FusionSmoothObjectResultAuto);
    REG_SM_SUB(MAF_ObjectPerception);
    REG_SM_SUB(MAF_MagicCarpetResult);
    REG_SM_SUB(MAF_MLocPerception);
    REG_SM_SUB(MAF_RoadLinePerception);
    REG_SM_SUB(MFF_RoadLinePerception);
    REG_SM_SUB(MAF_LANDMARKPerception);
    REG_SM_SUB(MAF_FusionAPA);
    REG_SM_SUB(MAF_FusionAEBResult);
    REG_SM_SUB(MAF_FusionSmoothDisplay);
    REG_SM_SUB(MFF_FusionGroundLine);
    REG_SM_SUB(MAF_VisionRoadMark);
    REG_SM_SUB(MAF_ADASPerception);
    // REG_SUB(MAF_MapMatchedInfo,"mff_main_sub", sub_queue_size);
    // REG_SUB(MAF_ProcessedMap,"mff_main_sub", sub_queue_size);
    REG_SM_SUB(MAF_ODDInfo);
    REG_SM_SUB(MAF_LSSStatusInfo);
    REG_SM_SUB(MAF_SSRLAStatusInfo);
    REG_SM_SUB(MAF_PLACCameraResult);
    REG_SM_SUB(MAF_PLACIMUResult);
    REG_SM_SUB(MAF_RoutingRequestInput);
    REG_SM_SUB(MAF_HmiNodeRouteInfo);
    REG_SM_SUB(MAF_HmiNodeRequest);
    REG_SM_SUB(MAF_HmiAppRequest);
    // REG_SUB(MAF_RoutingResponse,"mff_main_sub", sub_queue_size);
    REG_SM_SUB(MAF_HDMapHorizon);
    // REG_SUB(MAF_RoutingResponse);
    REG_SM_SUB(MAF_HDMapLandmarkNavi);
    REG_SM_SUB(MAF_HDMapLandmarkNaviParking);
    REG_SM_SUB(MAF_DDLDLandmarkNavi);
    REG_SM_SUB(MSF_HMI_NAVI_TBT_INFO);
    REG_SM_SUB(MAF_DDLDLandmark);
    REG_SM_SUB(MAF_DDLDLandmarkVIS);
    REG_SM_SUB(MAF_PredictionControlResponse);
    REG_SM_SUB(MAF_PlanningControlResponse);
    REG_SM_SUB(MAF_WorldModelControlResponse);
    REG_SM_SUB(MAF_VisionPerceptionControlResponse);
    REG_SM_SUB(MAF_LocalizationControlResponse);
    REG_SM_SUB(MAF_MapManagerControlResponse);
    REG_SM_SUB(MAF_ParkingFusionControlResponse);
    REG_SM_SUB(MAF_ParkingWorldModelControlResponse);
    REG_SM_SUB(MAF_ACEControlResponse);
    REG_SM_SUB(MAF_DDPFControlResponse);
    REG_SM_SUB(MAF_ControllerResponse);
    REG_SM_SUB(MAF_LocalizationResponse);
    REG_SM_SUB(MAF_MapManagerResponse);
    REG_SM_SUB(MAF_PlanningResponse);
    REG_SM_SUB(MAF_IMPlanningResponse);
    REG_SM_SUB(MAF_PredictionResponse);
    REG_SM_SUB(MAF_MPAResponse);
    REG_SM_SUB(MAF_VehicleServiceResponse);
    REG_SM_SUB(MAF_WorldModelResponse);
    REG_SM_SUB(MAF_CameraServiceResponse);
    REG_SM_SUB(MAF_PLACResponse);
    REG_SM_SUB(MAF_ParkingMappingResponse);
    REG_SM_SUB(MAF_ParkingWorldModelResponse);
    REG_SM_SUB(MAF_AftersalesACResponse);
    REG_SM_SUB(MAF_PlanningArbitratorResponse);



    REG_SM_SUB(MAF_MSDPlanningArbitratorInfo);
    REG_SM_SUB(MAF_PlanningArbitratorInfo);
    REG_SM_SUB(MAF_AfterSalesACResult);
    REG_SM_SUB(MAF_ModuleStatus);
    REG_SM_SUB(MAF_ControlModuleStatus);
    REG_SM_SUB(MAF_IMControlModuleStatus);
    REG_SM_SUB(MAF_PredictionNodesStatus);
    REG_SM_SUB(MAF_CP_PlanningNodesStatus);
    REG_SM_SUB(MAF_UNP_PlanningNodesStatus);
    REG_SM_SUB(MAF_APA_PlanningNodesStatus);
    REG_SM_SUB(MAF_HNP_PlanningNodesStatus);
    REG_SM_SUB(MAF_IMPlanningNodesStatus);
    REG_SM_SUB(MAF_PNPPlanningNodesStatus);
    REG_SM_SUB(MAF_ControllerNodesStatus);
    REG_SM_SUB(MAF_VehicleServiceNodesStatus);
    REG_SM_SUB(MAF_WorldModelNodesStatus);
    REG_SM_SUB(MAF_VisionPerceptionNodesStatus);
    REG_SM_SUB(MAF_FusionNodesStatus);
    REG_SM_SUB(MAF_LocalizationNodesStatus);
    REG_SM_SUB(MAF_SensorServiceNodesStatus);
    REG_SM_SUB(MAF_CameraServiceNodesStatus);
    REG_SM_SUB(MAF_PoseManagerNodesStatus);
    REG_SM_SUB(MAF_EgoMotionNodesStatus);
    REG_SM_SUB(MAF_MapManagerNodesStatus);
    REG_SM_SUB(MAF_ParkingFusionNodesStatus);
    REG_SM_SUB(MAF_DDParkingFusionNodesStatus);
    REG_SM_SUB(MAF_ParkingWorldModelNodesStatus);
    REG_SM_SUB(MAF_ACENodesStatus);
    REG_SM_SUB(MAF_PLACNodesStatus);
    REG_SM_SUB(MAF_HNPHdmapDdldSwitchCmdResponse);
    REG_SM_SUB(MAF_UNPHdmapDdldSwitchCmdResponse);
    REG_SM_SUB(MAF_SwitchNodesStatus);
    REG_SM_SUB(MAF_RecorderEvent);
    REG_SM_SUB(MAF_MapVer);
    REG_SM_SUB(MAF_CameraFailsafeStatus);
    // REG_SUB(MAF_PlanningMFFRequestInput,"mff_main_sub", sub_queue_size);
    // REG_SUB(MAF_PlanningSettingResponse,"mff_main_sub", sub_queue_size);
    // REG_SUB(MAF_LDPSettingResponse,"mff_main_sub", sub_queue_size);
    // REG_SM_SUB(MAF_ControllerSettingResponse,"mff_main_sub", sub_queue_size);
    // Add for CE feature
    REG_SM_SUB(MFF_CE_Result);
    REG_SM_SUB(MFF_RTE_SOAWeather_Internal);
    REG_SM_SUB(MFF_RTE_SOARegulaSpeed_Internal);
    REG_SM_SUB(MAF_TrafficLight);

    //for wlc
    REG_SM_SUB(MAF_WLCReport);

    REG_SM_SUB(MAF_ParkingFusionSaveEnvInfoResponse);
    REG_SM_SUB(MAF_MapProviderPNPRoutingResponse);
    REG_SM_SUB(MAF_ParkingFusionResetEnvInfoResponse);
    REG_SM_SUB(MAF_ParkingFusionResponse);
    REG_SM_SUB(MAF_ParkingFusionManualApaParkingIn);
    REG_SM_SUB(MAF_MSDPlanningPlan);

    REG_SM_SUB(MAF_MDEnabelSignalCmd);
    REG_SM_SUB(MAF_DisableCameraInferenceResponse);
    REG_SM_SUB(MAF_MafAdasResponse);
    REG_SM_SUB(SSM_StateInfo);
    REG_SM_SUB(MAF_AdasSentryModeStatus);
    REG_SM_SUB(MAF_Perception_AdbInput);

    //for lpnp
    REG_SM_SUB(MAF_LPNPMappingControlResponse);
    REG_SM_SUB(MAF_LPNPMappingResponse);
    REG_SM_SUB(MAF_LPNPMappingInfo);
    REG_SM_SUB(MAF_MapProviderParkingResponse);
    REG_SM_SUB(MAF_FusionParkingSlotMapping);
    REG_SM_SUB(MAF_SensorGnssRtk);
    REG_SM_SUB(MAF_LocalizationParkingInitResponse);

    // for highlight
    REG_SM_SUB(MAF_HighhightScene);
    //for sentry state
    REG_SM_SUB(MAF_SSM_CURRENT_STATE);
    //for extreme response
    REG_SM_SUB(MAF_EgomotionResetResponse);
    REG_SM_SUB(MAF_VisionPerceptionResetResponse);
    REG_SM_SUB(MFF_ADAS_PLANNING_STATUS);
    REG_SM_SUB(MFF_IM_ADAS_Result);
    REG_SM_SUB(MAF_MapProviderNaviInfo);
    REG_SM_SUB(MAF_DMS);
    REG_SM_SUB(MAF_DMSNodesStatus);
    

#ifdef MFF_DEBUGGER_ON
    REG_SM_SUB(MFF_Debugger);
#endif

    REG_SM_PUB(MAF_SDRouteResponse);
    REG_SM_PUB(MFF_RTE_SystemManagerResponse_Internal);
    REG_SM_PUB(MFF_RTE_CalMFFToAdapte_Internal);
    REG_SM_PUB(MFF_RTE_DiagnosticStatus_Internal);
    REG_SM_PUB(MFF_RTE_DLPResult_Internal);
    REG_SM_PUB(MFF_RTE_FunctionResult_Internal);
    REG_SM_PUB(MFF_RTE_5A01Response_Internal);
    REG_SM_PUB(MFF_RTE_5A02Response_Internal);
    REG_SM_PUB(MFF_RTE_5A03Response_Internal);
    REG_SM_PUB(MFF_RTE_5A04Response_Internal);
    REG_SM_PUB(MFF_RTE_6A01Response_Internal);
    REG_SM_PUB(MFF_RTE_6A02Response_Internal);

        //new for lidar
    REG_SM_PUB(MFF_RTE_6A04Response_Internal);
    REG_SM_PUB(MFF_RTE_6A03Response_Internal);
    REG_SM_PUB(MSF_LidarModeRequest);
    REG_SM_PUB(MSF_LidarCalibrationResultRequest);
    REG_SM_PUB(MSF_LidarAck);
//
    REG_SM_PUB(MFF_RTE_DIDMessage_Internal);
    REG_SM_PUB(MFF_RTE_DegradeControl_Internal);
    REG_SM_PUB(MFF_RTE_SOAOutput_Internal);
    REG_SM_PUB(MFF_RTE_SOADataUpload_Internal);
    REG_SM_PUB(MFF_RTE_MFFToSOA_Internal);
    REG_SM_PUB(MFF_RTE_MFFToSOARequest_Internal);
    REG_SM_PUB(MAF_RTE_MFFToAEBControlInfo_Internal);
    REG_SM_PUB(MAF_AutoDriveCommand);
    REG_SM_PUB(IM_MAF_AutoDriveCommand);
    REG_SM_PUB(MAF_ControllRequest);
    REG_SM_PUB(MAF_LocalizationRequest);
    REG_SM_PUB(MAF_MapManagerRequest);
    REG_SM_PUB(MAF_MapManagerSDRouteRequest);
    REG_SM_PUB(MAF_CameraServiceRequest);
    REG_SM_PUB(MAF_PLACRequest);
    REG_SM_PUB(MAF_PlanningRequest);
    REG_SM_PUB(MAF_IMPlanningRequest);
    REG_SM_PUB(MAF_PredictionRequest);
    REG_SM_PUB(MAF_MPARequest);
    REG_SM_PUB(MAF_VehicleServiceRequest);
    REG_SM_PUB(MAF_WorldModelRequest);
    REG_SM_PUB(MAF_ParkingWorldModelRequest);
    REG_SM_PUB(MAF_PlanningArbitratorRequest);
    REG_SM_PUB(MAF_PredictionControlRequest);
    REG_SM_PUB(MAF_PlanningControlRequest);
    REG_SM_PUB(MAF_IMPlanningControlRequest);
    REG_SM_PUB(MAF_WorldModelControlRequest);
    REG_SM_PUB(MAF_VisionPerceptionControlRequest);
    REG_SM_PUB(MAF_LocalizationControlRequest);
    REG_SM_PUB(MAF_MapManagerControlRequest);
    REG_SM_PUB(MAF_ParkingMappingControlRequest);
    REG_SM_PUB(MAF_ParkingWorldModelControlRequest);
    REG_SM_PUB(MAF_ParkingFusionControlRequest);
    REG_SM_PUB(MAF_DDPFControlRequest);
    REG_SM_PUB(MAF_ACEControlRequest);
    REG_SM_PUB(MAF_RoutingRequestOutput);
    REG_SM_PUB(MAF_MFFLDPPlanningRequest);
    REG_SM_PUB(MAF_MFFSSRLARequest);
    REG_SM_PUB(MAF_MFFPlanningRequest);
    REG_SM_PUB(MAF_AESRequest);
    REG_SM_PUB(MAF_MFFControllerRequest);
    REG_SM_PUB(MAF_PlanningMFFResponse);
    REG_SM_PUB(MAF_HNPHdmapDdldSwitchCmdRequest);
    REG_SM_PUB(MAF_UNPHdmapDdldSwitchCmdRequest);
    REG_SM_PUB(MAF_MFFVehicleServiceRequest);
    REG_SM_PUB(MAF_HighwaySystemManagerInfo);
    REG_SM_PUB(MAF_ParkingSystemManagerInfo);
    REG_SM_PUB(MAF_MFFInfo);
    REG_SM_PUB(MAF_MFFInfoV2);
    REG_SM_PUB(MAF_HmiAppInfo);
    REG_SM_PUB(MAF_NavigationInfo);
    REG_SM_PUB(MAF_SUSPENSION_REPORT);
    REG_SM_PUB(MAF_NavigationTBTInfoOvrd);
    REG_SM_PUB(MAF_ParkingFusionSaveEnvInfoRequest);
    REG_SM_PUB(MAF_ParkingFusionResetEnvInfoRequest);
    REG_SM_PUB(MAF_ParkingFusionSelfSelectedParkingSlot);
    REG_SM_PUB(MAF_ParkingFusionEventRequest);
    REG_SM_PUB(MAF_ParkingFusionRequest);

    REG_SM_PUB(MAF_ACERequest);
    REG_SM_PUB(MAF_CameraServiceStatusRequest);
    REG_SM_PUB(MAF_CFDIInfo);
    REG_SM_PUB(MAF_CFDIFDRSTATUS);
    REG_SM_PUB(MAF_CFDIFCLSTATUS);
    REG_SM_PUB(MAF_DMZRECORDERSTATUS);
    REG_SM_PUB(MAF_DMZFCLSTATUS);
    REG_SM_PUB(IM_MFFInfo);
    REG_SM_PUB(MFF_CE_Request);
    //add for mock up allow hands off signal
    REG_SM_PUB(MFF_AdaptorSysInfo);
    REG_SM_PUB(EPA_CacheFusionAPA);
    REG_SM_PUB(MAF_MFFCMSRPlanningRequest);
    REG_SM_PUB(MAF_DisableCameraInferenceRequest);
    REG_SM_PUB(MPF_ResetSystemRequest);
    REG_SM_PUB(MAF_MFFVehicleServiceControlCommand);
    REG_SM_PUB(MAF_MFFVRPPlanningRequest);
    REG_SM_PUB(MAF_MafAdasRequest);

    //for lpnp
    REG_SM_PUB(MAF_MapProviderPNPRoutingRequest);
    REG_SM_PUB(MAF_MapProviderParkingRequest);
    REG_SM_PUB(MAF_LPNPMappingReferencePoint);
    REG_SM_PUB(MAF_LPNPMappingRequest);
    REG_SM_PUB(MAF_LocalizationParkingInitRequest);
    REG_SM_PUB(MAF_ParkingLocRequest);
    REG_SM_PUB(MAF_LPNPMappingControlRequest);
    REG_SM_PUB(MFF_MVIZ_LPNPMap);

    //new for sentry mode
    REG_SM_PUB(MFF_SENTINEL_STATUS);
    //extreme related
    REG_SM_PUB(MAF_VisionPerceptionResetRequest);
    REG_SM_PUB(MAF_EgomotionResetRequest);
    //suppress camera detection request
    REG_SM_PUB(MAF_SuppressCameraDetectionRequest);
    REG_SM_PUB(MFF_RTE_MFFToCtlFunc_Internal);

    MREG_VALMEM_GET(lpnp_report, mff_main_start_timestamp_s) = NOW_S;
    MFF_LOG_INFO("start timestamp:%f.", MREG_VALMEM_GET(lpnp_report, mff_main_start_timestamp_s));
    REG_SM_PUB(MFF_PARKING_STYLE);

    ContainerPreAllocation();

    std::string mff_config_file = param_reader.get<std::string>(
        "mff_config_file", false, "/app/m/modules/MFF/resource/mff_config.json");

    std::string mfl_mode_config_path{};
    if (MFF_MCORE::EnvironmentVarSubstitute("${MFL_CONFIG_PATH}", mfl_mode_config_path)) {
        if (!mfl_mode_config_path.empty()) {
            mff_config_file = mfl_mode_config_path;
            MFF_LOG_INFO(
                "**** IN MFL CONFIG MODE: MFL_CONFIG_PATH is set, use MFL_CONFIG_PATH as "
                "mff_config_file: %s",
                mff_config_file.c_str());
        }
    }

    if (!mff_config_file.empty()) {
        MREG_VAL_SET(mff_config_path, mff_config_file);
        MFF_MCORE::LoadMFFConfig(mff_config_file);
    } else {
        return false;
    }
    MFF_LOG_INFO("test1 LoadMFFConfig end ");
    static MffFactory gFactory;
    auto pRoot = gFactory.ProduceState(MFF_MCORE::NAME_STATE_ROOT);
    MFF_LOG_INFO("test2 ProduceState end ");


    MREG_VAL_SET(mff_root, pRoot);
    MREG_VAL_GET(mff_root) -> print_tree();
    MFF_LOG_INFO("test2 print_tree end ");

    if (SystemInit() != 0) {
        return false;
        MFF_LOG_INFO("test11111 SystemInit error ");
    }
    MFF_LOG_INFO("test2 SystemInit end ");

    auto frame_rate = CFG_GET(frame_rate);
    nh_->trigger_manager().set_time_trigger(frame_rate, "mff_main_10hz_trigger");
    MFF_LOG_INFO("test2 trigger_manager end ");

    return true;
};

void MFFMainNode::on_running(const mfr::MFRNodeRunningInfo &info) {
    if (info.trigger != mfr::MFRNodeTrigger::MFR_NODE_TRIGGER_TIME) return;

#if defined(RECORD_RUNONCE_TIME)
    ScopedTimer st_record {[](uint64_t dur) {
        MFF_LOG_INFO("mff run_once takes: %lu us", dur);
    }};
#endif

    {
        SM_LOCKGUARD();

        int ret = SystemRunOnce();
        if(ret != 0){
            MLOG_INFO("SystemRunOnce fail ret=%d",ret);
        }
    }


}

void MFFMainNode::ContainerPreAllocation() {
    auto allocateSize = [](auto& vec, size_t size) {
        vec.resize(size); 
    };
    
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved1, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved2, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved3, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved4, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->VMSSafeInfo.reserved1, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->VMSSafeInfo.reserved2, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->VMSSafeInfo.reserved3, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->VMSSafeInfo.reserved4, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->ErrorIDInfo.reserved1, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->ErrorIDInfo.reserved2, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->FSIInfo.reserved1, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved5, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved6, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved7, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved9, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved10, 100);

    //暂时未被使用
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoIrreversible, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoReserved1, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoReserved2, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoReserved3, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoReserved4, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->DegradeControlInfo.FaultInfoReserved5, 16);


    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).reserved, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedODD, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedPilotHMI, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedPilotStsResponse, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedLaneChange, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedParkingEvent, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedParkingHMI, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedParkingStsResponse, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedLDPLDWEvent, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedLDPLDWResponse, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedSlifEvent, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).ReservedSlifResponse, 8);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).Rebuild_Parking_StateMachine, 32);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).PilotCndNotSts, 6);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).E2EStsResponse, 16);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).reservedAVPfloat, 32);

    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved2, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved5, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved6, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved7, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved9, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved10, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_boolean, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_float32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved2, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved5, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved6, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved7, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved9, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved10, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved_uint8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved_boolean, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved_uint32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved_float32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved2, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved5, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved6, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved7, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved9, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved10, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved_uint8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved_boolean, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved_uint32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToVMS.CAL_Reserved_float32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved2, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved5, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved6, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved7, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved9, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved10, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved_uint8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved_boolean, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved_uint32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToCANAdpter.CAL_Reserved_float32, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal).camera_status, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal).lidar_status, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal).reserved, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_DLPResult_Internal).reserved, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).reserved, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).warning_info.reserved, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).system_state_info.soft_switch_info, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.parking_slot_info, 100);//里面的coner_points未用到，用到的时候再初始化
    

    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControl_Internal).stHeader.timestamp, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControl_Internal).camera_status, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControl_Internal).other_failure, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControl_Internal).reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DegradeControl_Internal).reserved2, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved2, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved4, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info.Reserved_uint8, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info.Reserved_uint16, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info.Reserved_sint16, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info.Reserved_uint32, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info.Reserved_float32, 100);


    allocateSize(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.reserved, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->FuncConfiguration, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedLDPLDWRequest, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedSlifRequest, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APSubSts, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvpReserved, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->E2EStsRequest, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Rebuild_Parking_StateMachine, 100);

    
    allocateSize(MREG_VAL_GET(MFF_RTE_VehInfo_Internal)->MCUVersion, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_VehInfo_Internal)->SwitchVersion, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_VehInfo_Internal)->VINInfo, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_VehInfo_Internal)->ConfigInfo, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_VehInfo_Internal)->Reserved, 100);


    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->AEBControl, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->CanAdapter, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->DiagManager, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->SysManager, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->SysManager, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->VMS, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->VMS_U64, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->VMSSafe, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->LDP, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DebugInfo_Internal)->ACC, 100);
    
//MPU_ASW_Software_Version_0xb203字段未被使用
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).MPU_ASW_Software_Version_0xb203.Software_Version3, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).MPU_ASW_Software_Version_0xb203.MPU_APP_Software_Version, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).MPU_ASW_Software_Version_0xb203.Software_Version1, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).MPU_ASW_Software_Version_0xb203.Software_Version4, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).MPU_ASW_Software_Version_0xb203.Software_Version2, 100);

    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB30C_DMS_camera_FUSA_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB110_DMS_camera_signal_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB801_Camera1_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB802_Camera2_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB803_Camera3_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB804_Camera4_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB805_Camera5_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB806_Camera6_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB807_Camera7_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB808_Camera8_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB809_Camera9_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB80A_Camera10_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB80B_Camera11_link_lost_error,100);
    allocateSize(MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).DID_0xB80C_Camera12_link_lost_error,100);
    
//StepStatusList_ TollStationLaneInfoList_ 字段未被使用
    allocateSize(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->scene_service.sce_scene_status.StepStatusList_, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.map_id_list, 100);
    allocateSize(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.toll_station_info.TollStationLaneInfoList_, 100);


    auto& aebcontrol_msg = MREG_VAL_GET(MAF_RTE_MFFToAEBControlInfo_Internal);
    allocateSize(aebcontrol_msg.reserved1, 100);
    allocateSize(aebcontrol_msg.reserved2, 100);
    allocateSize(aebcontrol_msg.reserved3, 100);
    allocateSize(aebcontrol_msg.reserved4, 100);
    allocateSize(aebcontrol_msg.stHeader.timestamp, 100);

}

MFR_REGISTER_NODE(MFFMainNode, "mff_main_node_type");

}  // namespace main
}  // namespace ep33l
}  // namespace mff
