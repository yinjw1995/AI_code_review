#pragma once

#include "mfr/mfr.h"
#include "TMAS/msf_interface/msf_lidar.h"
#include "TMAS/msf_interface/msf_hmi.h"
#include "TMAS_hmi_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "TMAS_lidar_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "TMAS/msf_interface/msf_syslvlswc.h"
#include "TMAS_syslvlswc_mfrmsgs/mfr_cpp_struct_convert.hpp"

using namespace TMAS;

// RTE & SOA Message
/*
#include "mff_mfrmsgs_rte/mfr_cpp_struct_convert.hpp"
#include "mff_mfrmsgs_soa/mfr_cpp_struct_convert.hpp"
#include "mff_mfrmsgs_ce/mfr_cpp_struct_convert.hpp"
#include "mff_mfrmsgs_cfdi/mfr_cpp_struct_convert.hpp"
*/
// MAF Message
#include "std_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "tbt_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "calib_interface_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "endpoint_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "framework_status_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "hdmap_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "mla_localization_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "momenta_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "planning_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "system_manager_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "worldmodel_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "adas_mfrmsgs/mfr_cpp_struct_convert.hpp"
#if MAF_VERSION >= 500
#include "pnp_mfrmsgs/mfr_cpp_struct_convert.hpp"
#else
#include "maf_interface_lite_convert/maf_pnp.hpp"
#endif

//For CFDI high_prior
#include "recorder_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "sensor_interface_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "gps_imu_mfrmsgs/mfr_cpp_struct_convert.hpp"
#include "maf_interface_lite_convert/maf_adas.hpp"

// maf_interface_beta message
#include "maf_interface_lite_convert/maf_adas.hpp"
#include "maf_interface_lite/maf_sdroute.h"
#include "dms_mfrmsgs/mfr_cpp_struct_convert.hpp"

#include "ep33l_definition.h"
#include "common_macro.h"
#include "core_macro.h"
#include <memory>

namespace mff {
namespace ep33l {
namespace main {

using namespace mmemory;

class MFFMainNode : public std::enable_shared_from_this<MFFMainNode>, public mfr::MFRNode {
   public:
    MFFMainNode(){};
    virtual ~MFFMainNode(){};

    bool on_init(mfr::MFRNodeHandle *nh) override;
    void on_finish() override{};
    void on_running(const mfr::MFRNodeRunningInfo &info) override;

private:
    void ContainerPreAllocation();

   private:
    mfr::MFRNodeHandle *nh_;
    std::string node_name_{};

    CORE_DECLARE_PUB(MAF_SDRouteResponse);
    CORE_DECLARE_PUB(MFF_RTE_SystemManagerResponse_Internal);
    CORE_DECLARE_PUB(MFF_RTE_CalMFFToAdapte_Internal);
    CORE_DECLARE_PUB(MFF_RTE_DiagnosticStatus_Internal);
    CORE_DECLARE_PUB(MFF_RTE_DLPResult_Internal);
    CORE_DECLARE_PUB(MFF_RTE_FunctionResult_Internal);
    CORE_DECLARE_PUB(MFF_RTE_5A01Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_5A02Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_5A03Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_5A04Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_6A01Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_6A02Response_Internal);
    //new for lidar
    CORE_DECLARE_PUB(MFF_RTE_6A04Response_Internal);
    CORE_DECLARE_PUB(MFF_RTE_6A03Response_Internal);
    CORE_DECLARE_PUB(MSF_LidarModeRequest);
    CORE_DECLARE_PUB(MSF_LidarCalibrationResultRequest);
    CORE_DECLARE_PUB(MSF_LidarAck);
    //
    CORE_DECLARE_PUB(MFF_RTE_DIDMessage_Internal);
    CORE_DECLARE_PUB(MFF_RTE_DegradeControl_Internal);
    CORE_DECLARE_PUB(MFF_RTE_SOAOutput_Internal);
    CORE_DECLARE_PUB(MFF_RTE_SOADataUpload_Internal);
    CORE_DECLARE_PUB(MFF_RTE_MFFToSOA_Internal);
    CORE_DECLARE_PUB(MFF_RTE_MFFToSOARequest_Internal);
    CORE_DECLARE_PUB(MAF_RTE_MFFToAEBControlInfo_Internal);

    CORE_DECLARE_PUB(MAF_AutoDriveCommand);
    CORE_DECLARE_PUB(IM_MAF_AutoDriveCommand);
    CORE_DECLARE_PUB(MAF_ControllRequest);
    CORE_DECLARE_PUB(MAF_LocalizationRequest);
    CORE_DECLARE_PUB(MAF_MapManagerRequest);
    CORE_DECLARE_PUB(MAF_MapManagerSDRouteRequest);
    CORE_DECLARE_PUB(MAF_CameraServiceRequest);
    CORE_DECLARE_PUB(MAF_PLACRequest);
    CORE_DECLARE_PUB(MAF_PlanningRequest);
    CORE_DECLARE_PUB(MAF_IMPlanningRequest);
    CORE_DECLARE_PUB(MAF_PredictionRequest);
    CORE_DECLARE_PUB(MAF_MPARequest);
    CORE_DECLARE_PUB(MAF_VehicleServiceRequest);
    CORE_DECLARE_PUB(MAF_WorldModelRequest);
    CORE_DECLARE_PUB(MAF_ParkingWorldModelRequest);

    CORE_DECLARE_PUB(MAF_PlanningArbitratorRequest);

    CORE_DECLARE_PUB(MAF_PredictionControlRequest);
    CORE_DECLARE_PUB(MAF_PlanningControlRequest);
    CORE_DECLARE_PUB(MAF_IMPlanningControlRequest);
    CORE_DECLARE_PUB(MAF_WorldModelControlRequest);
    CORE_DECLARE_PUB(MAF_VisionPerceptionControlRequest);
    CORE_DECLARE_PUB(MAF_CameraServiceControlRequest);
    CORE_DECLARE_PUB(MAF_LocalizationControlRequest);
    CORE_DECLARE_PUB(MAF_MapManagerControlRequest);
    CORE_DECLARE_PUB(MAF_ParkingMappingControlRequest);
    CORE_DECLARE_PUB(MAF_ParkingWorldModelControlRequest);
    CORE_DECLARE_PUB(MAF_ParkingFusionControlRequest);
    CORE_DECLARE_PUB(MAF_ACEControlRequest);

    CORE_DECLARE_PUB(MAF_ParkingFusionSaveEnvInfoRequest);
    CORE_DECLARE_PUB(MAF_ParkingFusionResetEnvInfoRequest);
    CORE_DECLARE_PUB(MAF_ParkingFusionSelfSelectedParkingSlot);
    CORE_DECLARE_PUB(MAF_ParkingFusionEventRequest);
    CORE_DECLARE_PUB(MAF_ParkingFusionRequest);

    CORE_DECLARE_PUB(MAF_RoutingRequestOutput);
    CORE_DECLARE_PUB(MAF_MFFLDPPlanningRequest);
    CORE_DECLARE_PUB(MAF_MFFSSRLARequest);
    CORE_DECLARE_PUB(MAF_MFFPlanningRequest);
    CORE_DECLARE_PUB(MAF_AESRequest);
    CORE_DECLARE_PUB(MAF_MFFControllerRequest);
    CORE_DECLARE_PUB(MAF_PlanningMFFResponse);
    CORE_DECLARE_PUB(MAF_HNPHdmapDdldSwitchCmdRequest);
    CORE_DECLARE_PUB(MAF_UNPHdmapDdldSwitchCmdRequest);
    CORE_DECLARE_PUB(MAF_MFFVehicleServiceRequest);

    CORE_DECLARE_PUB(MAF_HighwaySystemManagerInfo);
    CORE_DECLARE_PUB(MAF_ParkingSystemManagerInfo);
    CORE_DECLARE_PUB(MAF_MFFInfo);
    CORE_DECLARE_PUB(MAF_MFFInfoV2);
    CORE_DECLARE_PUB(MAF_OptionalSlot);
    CORE_DECLARE_PUB(MAF_HmiAppInfo);
    CORE_DECLARE_PUB(MAF_NavigationInfo);
    CORE_DECLARE_PUB(MAF_SUSPENSION_REPORT);
    CORE_DECLARE_PUB(MAF_NavigationTBTInfoOvrd);
    CORE_DECLARE_PUB(MAF_DDPFControlRequest);
    CORE_DECLARE_PUB(MAF_CFDIInfo);
    CORE_DECLARE_PUB(MAF_CFDIFDRSTATUS);
    CORE_DECLARE_PUB(MAF_CFDIFCLSTATUS);
    CORE_DECLARE_PUB(MAF_DMZRECORDERSTATUS);
    CORE_DECLARE_PUB(MAF_DMZFCLSTATUS);
    CORE_DECLARE_PUB(IM_MFFInfo);

    CORE_DECLARE_PUB(MAF_ACERequest);

    CORE_DECLARE_PUB(MAF_CameraServiceStatusRequest);

    // Add for CE feature
    CORE_DECLARE_PUB(MFF_CE_Request);

    CORE_DECLARE_PUB(EPA_CacheFusionAPA);

    //for lpnp
    CORE_DECLARE_PUB(MAF_MapProviderPNPRoutingRequest);
    CORE_DECLARE_PUB(MAF_MapProviderParkingRequest);
    CORE_DECLARE_PUB(MAF_LPNPMappingReferencePoint);
    CORE_DECLARE_PUB(MAF_LPNPMappingRequest);
    CORE_DECLARE_PUB(MAF_LocalizationParkingInitRequest);
    CORE_DECLARE_PUB(MAF_ParkingLocRequest);
    CORE_DECLARE_PUB(MAF_LPNPMappingControlRequest);

    //for sentry mode
    CORE_DECLARE_PUB(MFF_SENTINEL_STATUS);
    //suppress camera detection request
    CORE_DECLARE_PUB(MAF_SuppressCameraDetectionRequest);
    CORE_DECLARE_PUB(MFF_MVIZ_LPNPMap);
    //extreme related
    CORE_DECLARE_PUB(MAF_VisionPerceptionResetRequest);
    CORE_DECLARE_PUB(MAF_EgomotionResetRequest);
    CORE_DECLARE_PUB(MFF_PARKING_STYLE);

    //new for dmz
    CORE_DECLARE_SUB(MFF_RTE_DebugInfo_Internal);
    CORE_DECLARE_SUB(MFF_RTE_VehInfo_Internal);
    //add for mock up allow hands off signal
    CORE_DECLARE_PUB(MFF_AdaptorSysInfo);
    //for im adas
    CORE_DECLARE_PUB(MFF_RTE_MFFToCtlFunc_Internal);

    CORE_DECLARE_PUB(MAF_MFFCMSRPlanningRequest);
    CORE_DECLARE_PUB(MAF_DisableCameraInferenceRequest);
    CORE_DECLARE_PUB(MPF_ResetSystemRequest);
    CORE_DECLARE_PUB(MAF_MFFVehicleServiceControlCommand);
    // vrp function
    CORE_DECLARE_PUB(MAF_MFFVRPPlanningRequest);
    CORE_DECLARE_PUB(MAF_MafAdasRequest);

    CORE_DECLARE_SUB(MFF_RTE_SystemManagerRequest_Internal);
    CORE_DECLARE_SUB(MFF_RTE_AEBMonitor_Internal);
    CORE_DECLARE_SUB(MFF_RTE_DiagnosticReport_Internal);
    CORE_DECLARE_SUB(MFF_RTE_DegradeControlIn_Internal);
    CORE_DECLARE_SUB(MFF_RTE_VIN);
    CORE_DECLARE_SUB(MFF_RTE_LowFrequencyCanPdu_Internal);
    CORE_DECLARE_SUB(MFF_RTE_HighFrequencyCanPdu_Internal);
    CORE_DECLARE_SUB(MFF_RTE_5A01Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_5A02Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_5A03Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_5A04Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_6A01Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_6A02Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_LdpMonitorToMFF);
    CORE_DECLARE_SUB(MFF_RTE_IcmPdu52_Internal);
    CORE_DECLARE_SUB(MFF_RTE_DircnIndPdu_Internal);
    CORE_DECLARE_SUB(MFF_RTE_SOAInput_Internal);
    CORE_DECLARE_SUB(MFF_ADAS_PLANNING_STATUS);



    // Add for CE feature
    CORE_DECLARE_SUB(MFF_CE_Result);

    //new for lidar
    CORE_DECLARE_SUB(MFF_RTE_6A03Request_Internal);
    CORE_DECLARE_SUB(MFF_RTE_6A04Request_Internal);
    CORE_DECLARE_SUB(MSF_LidarModeResponse);
    CORE_DECLARE_SUB(MSF_LidarCalibrationResultResponse);
    CORE_DECLARE_SUB(MSF_LidarStatusReport);
    CORE_DECLARE_SUB(MSF_LidarNotification);

    CORE_DECLARE_SUB(MAF_BodyReport);
    CORE_DECLARE_SUB(MAF_ChassisReport);
    CORE_DECLARE_SUB(MAF_WheelReport);

    CORE_DECLARE_SUB(MAF_ADASMEBResult);
    CORE_DECLARE_SUB(MAF_CPPlanningInfo);
    CORE_DECLARE_SUB(MAF_HNPPlanningInfo);
    CORE_DECLARE_SUB(MAF_PNPPlanningInfo);
    CORE_DECLARE_SUB(MAF_UNPPlanningInfo);
    CORE_DECLARE_SUB(MAF_VehicleServiceInfo);
    CORE_DECLARE_SUB(MAF_IMPlanningInfo);
    CORE_DECLARE_SUB(MAF_IMEPAInfo);
    CORE_DECLARE_SUB(MAF_HNPHdmapAvailableInfo);
    CORE_DECLARE_SUB(MAF_HNPDdldAvailableInfo);
    CORE_DECLARE_SUB(MAF_UNPHdmapAvailableInfo);
    CORE_DECLARE_SUB(MAF_UNPDdldAvailableInfo);
    // CORE_DECLARE_SUB(MAF_WorldModelInfo);
    CORE_DECLARE_SUB(MAF_SensorServiceInfo);
    CORE_DECLARE_SUB(MAF_Simplified);
    CORE_DECLARE_SUB(MAF_ControllerInfo);

    CORE_DECLARE_SUB(MAF_EgoMotion);
    CORE_DECLARE_SUB(MAF_LocalizationResult);
    CORE_DECLARE_SUB(MAF_FusionGroundLineResult);
    CORE_DECLARE_SUB(MAF_FusionPredictionResult);
    CORE_DECLARE_SUB(MAF_FusionSmoothObjectResult);
    CORE_DECLARE_SUB(MAF_FusionSmoothObjectResultAuto);
    CORE_DECLARE_SUB(MAF_ObjectPerception);
    CORE_DECLARE_SUB(MAF_MagicCarpetResult);
    CORE_DECLARE_SUB(MAF_MLocPerception);
    CORE_DECLARE_SUB(MAF_RoadLinePerception);
    CORE_DECLARE_SUB(MFF_RoadLinePerception);
    CORE_DECLARE_SUB(MAF_LANDMARKPerception);
    CORE_DECLARE_SUB(MAF_FusionAPA);
    CORE_DECLARE_SUB(MAF_FusionAEBResult);
    CORE_DECLARE_SUB(MAF_FusionSmoothDisplay);
    CORE_DECLARE_SUB(MFF_FusionGroundLine);
    CORE_DECLARE_SUB(MAF_VisionRoadMark);
    CORE_DECLARE_SUB(MAF_ADASPerception);
    // CORE_DECLARE_SUB(MAF_MapMatchedInfo);
    // CORE_DECLARE_SUB(MAF_ProcessedMap);
    CORE_DECLARE_SUB(MAF_ODDInfo);
    CORE_DECLARE_SUB(MAF_LSSStatusInfo);
    CORE_DECLARE_SUB(MAF_SSRLAStatusInfo);
    CORE_DECLARE_SUB(MAF_PLACCameraResult);
    CORE_DECLARE_SUB(MAF_PLACIMUResult);
    CORE_DECLARE_SUB(MAF_RoutingRequestInput);
    CORE_DECLARE_SUB(MAF_HmiNodeRouteInfo);
    CORE_DECLARE_SUB(MAF_HmiNodeRequest);
    CORE_DECLARE_SUB(MAF_HmiAppRequest);
    // CORE_DECLARE_SUB(MAF_RoutingResponse);
    CORE_DECLARE_SUB(MAF_HDMapHorizon);
    CORE_DECLARE_SUB(MAF_HDMapLandmarkNavi);
    CORE_DECLARE_SUB(MAF_HDMapLandmarkNaviParking);
    CORE_DECLARE_SUB(MAF_DDLDLandmarkNavi);
    CORE_DECLARE_SUB(MSF_HMI_NAVI_TBT_INFO);
    CORE_DECLARE_SUB(MAF_DDLDLandmark);
    CORE_DECLARE_SUB(MAF_DDLDLandmarkVIS);
    CORE_DECLARE_SUB(MAF_WLCReport);

    CORE_DECLARE_SUB(MAF_PredictionControlResponse);
    CORE_DECLARE_SUB(MAF_PlanningControlResponse);
    CORE_DECLARE_SUB(MAF_WorldModelControlResponse);
    CORE_DECLARE_SUB(MAF_VisionPerceptionControlResponse);
    CORE_DECLARE_SUB(MAF_CameraServiceControlResponse);
    CORE_DECLARE_SUB(MAF_LocalizationControlResponse);
    CORE_DECLARE_SUB(MAF_MapManagerControlResponse);
    CORE_DECLARE_SUB(MAF_ParkingFusionControlResponse);

    CORE_DECLARE_SUB(MAF_ParkingWorldModelControlResponse);
    CORE_DECLARE_SUB(MAF_ACEControlResponse);
    CORE_DECLARE_SUB(MAF_DDPFControlResponse);

    CORE_DECLARE_SUB(MAF_ControllerResponse);
    CORE_DECLARE_SUB(MAF_LocalizationResponse);
    CORE_DECLARE_SUB(MAF_MapManagerResponse);
    CORE_DECLARE_SUB(MAF_PlanningResponse);
    CORE_DECLARE_SUB(MAF_IMPlanningResponse);
    CORE_DECLARE_SUB(MAF_PredictionResponse);
    CORE_DECLARE_SUB(MAF_MPAResponse);
    CORE_DECLARE_SUB(MAF_VehicleServiceResponse);
    CORE_DECLARE_SUB(MAF_WorldModelResponse);
    CORE_DECLARE_SUB(MAF_CameraServiceResponse);
    CORE_DECLARE_SUB(MAF_PLACResponse);
    CORE_DECLARE_SUB(MAF_ParkingMappingResponse);
    CORE_DECLARE_SUB(MAF_ParkingWorldModelResponse);
    CORE_DECLARE_SUB(MAF_AftersalesACResponse);
    CORE_DECLARE_SUB(MAF_PlanningArbitratorResponse);
    CORE_DECLARE_SUB(MAF_MSDPlanningArbitratorInfo);
    CORE_DECLARE_SUB(MAF_PlanningArbitratorInfo);

    CORE_DECLARE_SUB(MAF_AfterSalesACResult);

    CORE_DECLARE_SUB(MAF_ModuleStatus);
    CORE_DECLARE_SUB(MAF_ControlModuleStatus);
    CORE_DECLARE_SUB(MAF_IMControlModuleStatus);
    CORE_DECLARE_SUB(MAF_PredictionNodesStatus);
    CORE_DECLARE_SUB(MAF_CP_PlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_UNP_PlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_APA_PlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_HNP_PlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_IMPlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_PNPPlanningNodesStatus);
    CORE_DECLARE_SUB(MAF_ControllerNodesStatus);
    CORE_DECLARE_SUB(MAF_VehicleServiceNodesStatus);
    CORE_DECLARE_SUB(MAF_WorldModelNodesStatus);
    CORE_DECLARE_SUB(MAF_VisionPerceptionNodesStatus);
    CORE_DECLARE_SUB(MAF_FusionNodesStatus);
    CORE_DECLARE_SUB(MAF_LocalizationNodesStatus);
    CORE_DECLARE_SUB(MAF_SensorServiceNodesStatus);
    CORE_DECLARE_SUB(MAF_CameraServiceNodesStatus);
    CORE_DECLARE_SUB(MAF_PoseManagerNodesStatus);
    CORE_DECLARE_SUB(MAF_EgoMotionNodesStatus);
    CORE_DECLARE_SUB(MAF_MapManagerNodesStatus);
    CORE_DECLARE_SUB(MAF_ParkingFusionNodesStatus);
    CORE_DECLARE_SUB(MAF_DDParkingFusionNodesStatus);
    CORE_DECLARE_SUB(MAF_ParkingWorldModelNodesStatus);
    CORE_DECLARE_SUB(MAF_ACENodesStatus);
    CORE_DECLARE_SUB(MAF_PLACNodesStatus);
    CORE_DECLARE_SUB(MAF_SwitchNodesStatus);
    CORE_DECLARE_SUB(MAF_RecorderEvent);
    CORE_DECLARE_SUB(MAF_MapVer);
    CORE_DECLARE_SUB(MAF_CameraFailsafeStatus);
    CORE_DECLARE_SUB(MAF_HNPHdmapDdldSwitchCmdResponse);
    CORE_DECLARE_SUB(MAF_UNPHdmapDdldSwitchCmdResponse);

    CORE_DECLARE_SUB(MFF_RTE_SOAWeather_Internal);
    CORE_DECLARE_SUB(MFF_RTE_SOARegulaSpeed_Internal);
    CORE_DECLARE_SUB(MAF_TrafficLight);
    // CORE_DECLARE_SUB(MAF_PlanningMFFRequestInput);
    // CORE_DECLARE_SUB(MAF_PlanningSettingResponse);
    // CORE_DECLARE_SUB(MAF_LDPSettingResponse);
    // CORE_DECLARE_SUB(MAF_ControllerSettingResponse);

    CORE_DECLARE_SUB(MAF_ParkingFusionSaveEnvInfoResponse);
    CORE_DECLARE_SUB(MAF_MapProviderPNPRoutingResponse);
    CORE_DECLARE_SUB(MAF_ParkingFusionResetEnvInfoResponse);
    CORE_DECLARE_SUB(MAF_ParkingFusionResponse);
    CORE_DECLARE_SUB(MAF_ParkingFusionManualApaParkingIn);
    CORE_DECLARE_SUB(MAF_MSDPlanningPlan);

    CORE_DECLARE_SUB(MAF_MDEnabelSignalCmd);
    CORE_DECLARE_SUB(MAF_DisableCameraInferenceResponse);
    CORE_DECLARE_SUB(MAF_MafAdasResponse);
    CORE_DECLARE_SUB(SSM_StateInfo);
    CORE_DECLARE_SUB(MAF_AdasSentryModeStatus);
    CORE_DECLARE_SUB(MAF_Perception_AdbInput);

    // for lpnp
    CORE_DECLARE_SUB(MAF_LPNPMappingControlResponse);
    CORE_DECLARE_SUB(MAF_LPNPMappingResponse);
    CORE_DECLARE_SUB(MAF_LPNPMappingInfo);
    CORE_DECLARE_SUB(MAF_MapProviderParkingResponse);
    CORE_DECLARE_SUB(MAF_FusionParkingSlotMapping);
    CORE_DECLARE_SUB(MAF_SensorGnssRtk);
    CORE_DECLARE_SUB(MAF_LocalizationParkingInitResponse);

    // for highlight
    CORE_DECLARE_SUB(MAF_HighhightScene);
    //for  maf sentry status
    CORE_DECLARE_SUB(MAF_SSM_CURRENT_STATE);
    //sub extreme response
    CORE_DECLARE_SUB(MAF_EgomotionResetResponse);
    CORE_DECLARE_SUB(MAF_VisionPerceptionResetResponse);
    CORE_DECLARE_SUB(MFF_IM_ADAS_Result);
    //navi info
    CORE_DECLARE_SUB(MAF_MapProviderNaviInfo);
    CORE_DECLARE_SUB(MAF_DMS);
    CORE_DECLARE_SUB(MAF_DMSNodesStatus);


#ifdef MFF_DEBUGGER_ON
    CORE_DECLARE_SUB(MFF_Debugger);
#endif
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
