#include "core_mlog_macro.h"
#include "core_utils_common.hpp"
#include "core_mjson_helper.h"
#include "utils/core_common_process.h"
#include "const_define.h"
#include "mff/utils.hpp"
#include "utils_common.h"
#include "common_type.h"
#include "state/state_cruising_in_waiting.h"

#include <numeric>
namespace mff {
namespace ep33l {
namespace main {

// ================== PROCESS functions ==================
    PROCESS(MFF_RTE_AEBMonitor_Internal) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal) = data;
    };
    PROCESS(MFF_RTE_SystemManagerRequest_Internal) {
        SM_LOCKGUARD();
        ProcessLSystemManagerRequest(data);
    };
    // Add for CE feature
    PROCESS(MFF_CE_Result) {
        SM_LOCKGUARD();
        ProcessCEResult(data);
    };

    PROCESS(MFF_RTE_VehInfo_Internal) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_VehInfo_Internal) = data;
    };

    PROCESS(MFF_RTE_DebugInfo_Internal) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_DebugInfo_Internal) = data;
    // MREG_VAL_GET(vin) = data->frame_id;
    };

    PROCESS(MFF_RTE_DiagnosticReport_Internal) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal) = data;
        MonitorIPDStatusOK();
        ProcessFuncDiagData(data);
    };

    PROCESS(MFF_RTE_DegradeControlIn_Internal) {
        SM_LOCKGUARD();
        ProcessDegradeControlData(data);
    };

    PROCESS(MFF_ADAS_PLANNING_STATUS) {
        SM_LOCKGUARD();
        ProcessADASPlanningStatus(data);
    };

    PROCESS(MFF_RTE_VIN) {
        SM_LOCKGUARD();
        MREG_VAL_GET(vin) = data->frame_id;
    };

    PROCESS(MFF_RTE_LowFrequencyCanPdu_Internal) {
        SM_LOCKGUARD();
        ProcessLowFrequencyPDU(data);
    };

    PROCESS(MFF_RTE_HighFrequencyCanPdu_Internal) {
        SM_LOCKGUARD();
        ProcessHighFrequencyPDU(data);
    };

    PROCESS(MFF_RTE_5A01Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_5A01Request_Internal) = data;
        TriggerEvent(MFF_MCORE::EVT_5A01Request);
    };
    PROCESS(MFF_RTE_5A02Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_5A02Request_Internal) = data;
        TriggerEvent(MFF_MCORE::EVT_5A02Request);
    };
    PROCESS(MFF_RTE_5A03Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_5A03Request_Internal) = data;
        MFF_LOG_INFO("5A03Request is Trigger!!!");
        TriggerEvent(MFF_MCORE::EVT_5A03Request);
    };
    PROCESS(MFF_RTE_5A04Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_5A04Request_Internal) = data;
        MFF_LOG_INFO("5A04Request is Trigger!!!");
        TriggerEvent(MFF_MCORE::EVT_5A04Request);
    };
    PROCESS(MFF_RTE_6A01Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_6A01Request_Internal) = data;
        TriggerEvent(MFF_MCORE::EVT_6A01Request);
    };
    PROCESS(MFF_RTE_6A02Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_6A02Request_Internal) = data;
        TriggerEvent(MFF_MCORE::EVT_6A02Request);
    };

    PROCESS(MFF_RTE_6A03Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_6A03Request_Internal) = data;

        printf("6A03 call!!! Start_online_calibration_EOL is %d\n", data->Start_online_calibration_EOL);
        MFF_LOG_INFO("6A03 call!!! Start_online_calibration_EOL is %d\n", data->Start_online_calibration_EOL);
        TriggerEvent("6A03Request");
    };
    PROCESS(MFF_RTE_6A04Request_Internal) {
        SM_LOCKGUARD();
        // must set the request before triggering the event
        MREG_VAL_GET(MFF_RTE_6A04Request_Internal) = data;
        printf("6A04 call!!! Start_online_calibration_for_sales is %d\n", data->Start_online_calibration_for_sales);
        MFF_LOG_INFO("6A04 call!!! Start_online_calibration_for_sales is %d\n", data->Start_online_calibration_for_sales);
        TriggerEvent("6A04Request");
    };

    PROCESS(MSF_LidarStatusReport) {
        SM_LOCKGUARD();
        ProcessLidarStatus(data);
    };

    PROCESS(MAF_CFDIFDRSTATUS) {
        SM_LOCKGUARD();
        ProcessCFDIFdrStatus(data);
    };

    PROCESS(MAF_CFDIFCLSTATUS) {
        SM_LOCKGUARD();
        ProcessCFDIFclSstatus(data);
    };

    PROCESS(MAF_DMZRECORDERSTATUS) {
        SM_LOCKGUARD();
        ProcessDMZRecorderStatus(data);
    };

    PROCESS(MAF_DMZFCLSTATUS) {
        SM_LOCKGUARD();
        ProcessDMZFclStatus(data);
    };

    PROCESS(MSF_LidarNotification) {
        SM_LOCKGUARD();
        ProcessLidarNotification(data);
        MFF_LOG_INFO("ProcessLidarNotification is trigger!!!\n");
    };

    PROCESS(MSF_LidarModeResponse) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MSF_LidarModeResponse) = data;
    };

    PROCESS(MSF_LidarCalibrationResultResponse) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MSF_LidarCalibrationResultResponse) = data;
    };

    PROCESS(MFF_RTE_LdpMonitorToMFF) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_LdpMonitorToMFF) = data;
        SendELKOutput();
    };

    PROCESS(MFF_RTE_IcmPdu52_Internal) {
        SM_LOCKGUARD();
        ProcessCruiseSetting(data);
    };
    PROCESS(MFF_RTE_DircnIndPdu_Internal) {
        SM_LOCKGUARD();
        ProcessDirectionIndicator(data);
    };
    PROCESS(MFF_RTE_SOAInput_Internal) {
        SM_LOCKGUARD();
        ProcessSOAInput(data);
        ProcessICMRequest(data);
    };
    PROCESS(MAF_ChassisReport) {
        SM_LOCKGUARD();
        ProcessChassisReport(data);
    };
    PROCESS(MAF_WheelReport) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessWheelReport(data);
    };

    PROCESS(MAF_ParkingFusionSaveEnvInfoResponse){
        SM_LOCKGUARD();
        // ProcessParkFusionEnvResponse(data, ParkFusionEnvResponseType::SAVE);
    };

    PROCESS(MAF_MapProviderPNPRoutingResponse){
        SM_LOCKGUARD();
        if(data -> request_id == MREG_VALMEM_GET(lpnp_report, map_routing_request_seq)){
            MFF_LOG_INFO("Get pnp routing response: %d.", data -> status.status);
            MREG_VALMEM_GET(lpnp_report, map_routing_response) =
                            (data -> status.status == maf_pnp::RoutingStatusEnum::ROUTING_SUCCESS);
        }
        if(data -> request_id == MREG_VALMEM_GET(lpnp_report, map_routing_out_request_seq)){
            MFF_LOG_INFO("Get pnp out routing response: %d.", data -> status.status);
            if(data -> status.status == maf_pnp::RoutingStatusEnum::ROUTING_SUCCESS){
                if(MREG_VALMEM_GET(mff_config, recommend_parkout_direction_switch))
                {
                    MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) = MREG_VALMEM_GET(pnp_planning_info,recommend_park_out_direction);
                }
                else{
                MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) = 
                        StateCruisingInWaiting::instance().LpnpChooseParkingOutDirection();
                }
                MFF_LOG_INFO("[Pre_LPNP_OUT] => [Front:1 Left:2 Right:4 PARALLEL_LEFT_OUT:64 PARALLEL_RIGHT_OUT:256] Lpnp_Park_OUT_Direction : %u ,total_length: %lf",MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction),data->tour.total_length);
            MREG_VALMEM_GET(lpnp_report, tour_total_length) = data->tour.total_length;
            }
        }
    };

    PROCESS(MAF_ParkingFusionResetEnvInfoResponse){
        SM_LOCKGUARD();
        // ProcessParkFusionEnvResponse(data, ParkFusionEnvResponseType::RESET);
    };

    PROCESS(MAF_ADASMEBResult) {
        SM_LOCKGUARD();
        ProcessMEBObjects(data);
    };

    PROCESS(MAF_CPPlanningInfo) {
        SM_LOCKGUARD();
        ProcessCPPlanningInfo(data);
    };
    PROCESS(MAF_IMPlanningInfo) {
        SM_LOCKGUARD();
        ProcessIMPlanningInfo(data);
    };
    PROCESS(MAF_IMEPAInfo) {
        SM_LOCKGUARD();
        MREG_VAL_GET(epa_line_info_cache) = data;
        ProcessIMEPAInfo(data);
    };
    PROCESS(MAF_HNPPlanningInfo) {
        SM_LOCKGUARD();
        ProcessHNPPlanningInfo(data);
    };
    PROCESS(MAF_PNPPlanningInfo) {
        SM_LOCKGUARD();
        ProcessPNPPlanningInfo(data);
    };
    PROCESS(MAF_UNPPlanningInfo) {
        SM_LOCKGUARD();
        ProcessUNPPlanningInfo(data);
    };
    PROCESS(MAF_MSDPlanningArbitratorInfo) {
        SM_LOCKGUARD();
        ProcessMSDPlanningSwitchInfo(data);
    };
    PROCESS(MAF_PlanningArbitratorInfo) {
        SM_LOCKGUARD();
        ProcessPlanningSwitchInfo(data);
    };

    PROCESS(MAF_VehicleServiceInfo) {
        SM_LOCKGUARD();
        ProcessVehicleServiceInfo(data);
    };


    PROCESS(MAF_HNPHdmapAvailableInfo) {
        SM_LOCKGUARD();
        MREG_VAL_SET(MAF_HNPHdmapAvailableInfo, data);
    }

    PROCESS(MAF_HNPDdldAvailableInfo) {
        SM_LOCKGUARD();
        MREG_VAL_SET(MAF_HNPDdldAvailableInfo, data);
    }

    PROCESS(MAF_UNPHdmapAvailableInfo) {
        SM_LOCKGUARD();
        MREG_VAL_SET(MAF_UNPHdmapAvailableInfo, data);
    }

    PROCESS(MAF_UNPDdldAvailableInfo) {
        SM_LOCKGUARD();
        MREG_VAL_SET(MAF_UNPDdldAvailableInfo, data);
    }
    PROCESS(MAF_SensorServiceInfo) {
        SM_LOCKGUARD();
        ProcessHMIIMUData(data);
    };

    PROCESS(MAF_Simplified) {
        SM_LOCKGUARD();
        ProcessSimplifiedRoadData(data);
    };

    PROCESS(MAF_ControllerInfo) {
        SM_LOCKGUARD();
        // MFF_MCORE::ProcessControllerInfo(data);
    };

    PROCESS(MAF_FusionAEBResult){
        SM_LOCKGUARD();
        MREG_VAL_GET(MAF_FusionAEBResult) = data;
    };

    PROCESS(MAF_EgoMotion) {
        SM_LOCKGUARD();
        ProcessEgoMotion(data);
    };
    PROCESS(MAF_LocalizationResult) {
        SM_LOCKGUARD();
        ProcessLocalizationResult(data);
    };
    PROCESS(MAF_FusionPredictionResult) {
        SM_LOCKGUARD();
        ProcessPredictionDetectionData(data);
    };

    PROCESS(MAF_FusionGroundLineResult) {
        SM_LOCKGUARD();
        ProcessFusionGroundLineResultData(data);
    };

    PROCESS(MAF_FusionSmoothObjectResult) {
        SM_LOCKGUARD();
        if(!CM(IsCurrentInUNPActiveState)()){
            ProcessSmoothObjectDetectionData(data);
            /* process elk object */
            ProcessELKObject(data);
            /* process highlight scene */
            ProcessHighlightScene(data);
        }
        if(MREG_VAL_GET(sentry_info_report).sentry_switch_flag){
            ProcessSentryDetectionData(data);
        }
    };

    PROCESS(MAF_FusionSmoothObjectResultAuto) {
        SM_LOCKGUARD();
        if(CM(IsCurrentInUNPActiveState)()){
            ProcessSmoothObjectDetectionData(data);
            /* process highlight scene */
            ProcessHighlightScene(data);
        }
    };

    PROCESS(MAF_ObjectPerception) {
        SM_LOCKGUARD();
        MREG_VAL_GET(object_perception) = data;
    };

    PROCESS(MAF_MagicCarpetResult) {
        SM_LOCKGUARD();
        ProcessMagicCarpetResult(data);
    };

    PROCESS(MAF_ADASPerception) {
        SM_LOCKGUARD();
        // ProcessADASPerception(data);
    };

    PROCESS(MAF_MLocPerception) {
        SM_LOCKGUARD();
        ProcessSpeedLimitSign(data);
    };
    PROCESS(MAF_RoadLinePerception) {
        SM_LOCKGUARD();
        //ProcessLaneDetectionData(data);
    };

    PROCESS(MAF_LANDMARKPerception) {
        SM_LOCKGUARD();
       // ProcessPerceptionLandmarkData(data);
    };
    PROCESS(MAF_FusionAPA) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MAF_ParkingSlotInfo) = data;
        ProcessParkingSlots(data);
    };
    PROCESS(MAF_FusionSmoothDisplay) {
        SM_LOCKGUARD();
        ProcessFusionSmoothDisplay(data);
    };
    PROCESS(MAF_VisionRoadMark) {
        SM_LOCKGUARD();
        ProcessVisionRoadMark(data);
    };

    PROCESS(MAF_BodyReport) {
        SM_LOCKGUARD();
        ProcessBodyReport(data);
    };
    // PROCESS(MAF_MapMatchedInfo){};
    // PROCESS(MAF_ProcessedMap){};

    PROCESS(MAF_ODDInfo) {
        SM_LOCKGUARD();
        ProcessMapODDInfo(data);
    };
    PROCESS(MAF_LSSStatusInfo) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessLssPlanningInfo(data);
    };
    PROCESS(MAF_SSRLAStatusInfo) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessSSRLAInfo(data);
    };
    PROCESS(MAF_PLACCameraResult) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MAF_PLACCameraResult) = data;
    };
    PROCESS(MAF_PLACIMUResult) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MAF_PLACIMUResult) = data;
    };
    PROCESS(MAF_RoutingRequestInput) {
        SM_LOCKGUARD();
        if (CM(IsSDRouteSourceFromPad)()) {
            ProcessInternalNaviRoutingRequest(data);
        }
    };
    PROCESS(MAF_HmiNodeRouteInfo) {
        SM_LOCKGUARD();
        if (CM(IsSDRouteSourceFromPad)()) {
            MFF_MCORE::ProcessHmiNodeRouteInfo(data);
        }
    }
    PROCESS(MAF_HmiNodeRequest) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessHmiNodeRequest(data);
    }
    PROCESS(MAF_HmiAppRequest) {
        SM_LOCKGUARD();
        ProcessHmiAppReportData(data);
    }
    PROCESS(MAF_HDMapHorizon) {
        SM_LOCKGUARD();
        ProcessHDMapHorizon(data);
    };
    // PROCESS(MAF_HDMapLandmarkNavi) {
    //     SM_LOCKGUARD();
    //     MFF_MCORE::ProcessHDMAPLandmarkNavi(data);
    // };
    PROCESS(MAF_DDLDLandmarkNavi) {
        SM_LOCKGUARD();
        ProcessDDLDLandmarkNavi(data);
    };

    PROCESS(MAF_DDLDLandmarkVIS) {
        SM_LOCKGUARD();
        ProcessDDLDLandmarkVIS(data);
    };
    PROCESS(MAF_DDLDLandmark) {
        SM_LOCKGUARD();
        ProcessDDLDLandmark(data);
    };
	PROCESS(MAF_HDMapLandmarkNavi) {
        SM_LOCKGUARD();
        ProcessHDMAPLandmarkNavi(data);
    };
	PROCESS(MAF_HDMapLandmarkNaviParking) {
        SM_LOCKGUARD();
        ProcessHDMAPLandmarkNaviParking(data);
    };
    // PROCESS(MAF_DDLDLandmarkNavi) {
    //     SM_LOCKGUARD();
    //     if(MREG_VAL_GET(ddld_switch_on)){
    //         ProcessLandmarkNavi(data);
    //     }
    // };

    PROCESS(MSF_HMI_NAVI_TBT_INFO) {
        SM_LOCKGUARD();
        ProcessNaviTBTInfo(data);
    }

    PROCESS(MAF_WLCReport) {
        SM_LOCKGUARD();
        if (data->available & maf_endpoint::WirelessChargerReport::WIRELESS_CHARGER_REPORT_DATA){
            MREG_VAL_GET(MAF_WLCReport) = data;
        }
    };

    PROCESS(MAF_PredictionControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PREDICTION, data->request_seq, data->success);
    };
    PROCESS(MAF_PlanningControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLANNING, data->request_seq, data->success);
    };
    PROCESS(MAF_WorldModelControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::HIGHWAY_WORLDMODEL, data->request_seq, data->success);
    };
    PROCESS(MAF_VisionPerceptionControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::VISION_PERCEPTION, data->request_seq, data->success);
    };
    PROCESS(MAF_CameraServiceControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::CAMERA_SERVICE, data->request_seq,
                                        data->success);
    }
    PROCESS(MAF_LocalizationControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LOCALIZATION, data->request_seq, data->success);
    };
    PROCESS(MAF_MapManagerControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::MAP_MANAGER, data->request_seq, data->success);
    };
    PROCESS(MAF_ParkingFusionControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PARKING_FUSION, data->request_seq, data->success);
    };
    PROCESS(MAF_ParkingWorldModelControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PARKING_WORLDMODEL, data->request_seq, data->success);
    };
    PROCESS(MAF_DDPFControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::DDPF, data->request_seq, data->success);
    };
    PROCESS(MAF_ACEControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::ACE, data->request_seq, data->success);
    };

    PROCESS(MAF_ControllerResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::CONTROLLER, data->request_seq, data->success);
    };
    PROCESS(MAF_LocalizationResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LOCALIZATION, data->request_seq, data->success);
    };
    PROCESS(MAF_MapManagerResponse) {
        SM_LOCKGUARD();
        ProcessMapManagerResponse(data);
    };
    PROCESS(MAF_PlanningResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLANNING, data->request_seq, data->success);
    };
    PROCESS(MAF_IMPlanningResponse) {
        SM_LOCKGUARD();
        mff::ep33l::main::ProcessIMModuleResponse(ModuleType::PLANNING, data->request_seq, data->success);
    };
    PROCESS(MAF_PredictionResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PREDICTION, data->request_seq, data->success);
    };
    PROCESS(MAF_MPAResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::VISION_PERCEPTION, data->request_seq, data->success);
    };
    PROCESS(MAF_VehicleServiceResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::VEHICLE_SERVICE, data->request_seq, data->success);
    };
    PROCESS(MAF_WorldModelResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::HIGHWAY_WORLDMODEL, data->request_seq, data->success);
    };
    PROCESS(MAF_CameraServiceResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::CAMERA_SERVICE, data->request_seq, data->success);
    };
    PROCESS(MAF_PLACResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLAC, data->request_seq, data->success);
    };
    PROCESS(MAF_ParkingMappingResponse) {
        SM_LOCKGUARD();
        // TODO: the SysMapManagerResponse is a bit special
        MREG_VAL_GET(MAF_ParkingMappingResponse) = data;
    };
    PROCESS(MAF_ParkingWorldModelResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PARKING_WORLDMODEL, data->request_seq, data->success);
    };
    PROCESS(MAF_AftersalesACResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::ACE, data->request_seq, data->success);
    };
    PROCESS(MAF_PlanningArbitratorResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLANNING_ARBITRATOR, data->request_seq, data->success);
    };

    PROCESS(MAF_AfterSalesACResult) {
        SM_LOCKGUARD();
        mff::ep33l::main::ProcessAfterSalesACResult(data);
    };

    PROCESS(MAF_ModuleStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleStatus(data);
    };
    PROCESS(MAF_ControlModuleStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleStatus(data);
    };
    PROCESS(MAF_IMControlModuleStatus) {
        SM_LOCKGUARD();
        mff::ep33l::main::ProcessIMModuleStatus(data);
    };

    PROCESS(MAF_PredictionNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_CP_PlanningNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_UNP_PlanningNodesStatus) {
        SM_LOCKGUARD();
         MFF_MCORE::ProcessNodesStatus(data);
    }
    PROCESS(MAF_APA_PlanningNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        CheckModulesReady(node_status::NodeType::MODULE_PLANNING, data);
    };
    PROCESS(MAF_HNP_PlanningNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_IMPlanningNodesStatus) {
        SM_LOCKGUARD();
        ProcessIMNodesStatus(data);
    };
    PROCESS(MAF_PNPPlanningNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_ControllerNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        CheckModulesReady(node_status::NodeType::MODULE_CONTROLLER, data);
    };
    PROCESS(MAF_VehicleServiceNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_WorldModelNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_VisionPerceptionNodesStatus) {
        SM_LOCKGUARD();
        CheckMPAInitStatus(data);
        MFF_MCORE::ProcessNodesStatus(data);
        MFF_MCORE::ProcessVisionPerceptionNodesStatus(data);
    };
    PROCESS(MAF_FusionNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        CheckFTPNodeStatus(data);
    };
    PROCESS(MAF_LocalizationNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_SensorServiceNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        CheckModulesReady(node_status::NodeType::MODULE_SENSOR_SERVICE, data);
    };
    PROCESS(MAF_CameraServiceNodesStatus) {
        SM_LOCKGUARD();
        ProcessCameraNodeStatus(data);
        CheckCameraStatus(data);
        CheckCameraConnectionStatus(data);
        MREG_VAL_GET(timestamp_cameraservice) = NOW_S;
    };
    PROCESS(MAF_PoseManagerNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_EgoMotionNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        ProcessEgoMotionNodeStatus(data);
    };
    PROCESS(MAF_MapManagerNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_ParkingFusionNodesStatus) {
        SM_LOCKGUARD();
        // MFF_MCORE::ProcessNodesStatus(data);
        ProcessParkingFusoinNodesStatus(data);
        CheckParkingFusionDetailStatus();
        CheckModulesReady(static_cast<node_status::NodeType>(0x1D), data);
    };
    PROCESS(MAF_DDParkingFusionNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
        CheckDDParkingFusionDetailStatus();
    };
    PROCESS(MAF_ParkingWorldModelNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_ACENodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessACENodesStatus(data);
    };
    PROCESS(MAF_PLACNodesStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessNodesStatus(data);
    };
    PROCESS(MAF_HNPHdmapDdldSwitchCmdResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLANNING, data->request_seq, data->success);
    };
    PROCESS(MAF_UNPHdmapDdldSwitchCmdResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::PLANNING, data->request_seq, data->success);
    };
    PROCESS(MAF_SwitchNodesStatus) {
        SM_LOCKGUARD();
        MREG_VAL_SET(is_switch_status_received, true);
    };
    PROCESS(MAF_RecorderEvent) {
        SM_LOCKGUARD();
        ProcessRecorderEvent(data);
    };
    PROCESS(MAF_MapVer) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessMapVer(data);
    };
    PROCESS(MFF_RTE_SOAWeather_Internal) {
        SM_LOCKGUARD();
        MREG_VAL_GET(MFF_RTE_SOAWeather_Internal) = data;
        MFF_LOG_DEBUG("MFF_RTE_SOAWeather_Internal updated, Code = %s, Name = %s",
                     MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Code.c_str(),
                     MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Name.c_str());
    };
    PROCESS(MFF_RTE_SOARegulaSpeed_Internal) {
        SM_LOCKGUARD();
        ProcessPersonlizedRegulaSpeed(data);
    };
    PROCESS(MFF_RoadLinePerception) {
        SM_LOCKGUARD();
        //ProcessRoadEdgeData(data);
    };
    PROCESS(MFF_FusionGroundLine) {
        SM_LOCKGUARD();
        MREG_VAL_SET(MFF_SOA_FusionGroundLine,data);
    };
    PROCESS(MAF_CameraFailsafeStatus) {
        SM_LOCKGUARD();
        ProcessCameraFailsafeStatus(data);
        ProcessImageFailsafeCFDI();
    };

#ifdef MFF_DEBUGGER_ON
    PROCESS(MFF_Debugger) {
        // ProcessMFFDebugger中的操作已经有SM_LOCKGUARD()，此处不再增加锁，避免死锁
        ProcessMFFDebugger(data);
    };
#endif

// PROCESS(MAF_ParkingFusionSaveEnvInfoResponse) {
//     SM_LOCKGUARD();
//     MFF_MCORE::ProcessParkingFusionSaveEnvInfoResponse(data);
// }

// PROCESS(MAF_ParkingFusionResetEnvInfoResponse) {
//     SM_LOCKGUARD();
//     MFF_MCORE::ProcessParkingFusionResetEnvInfoResponse(data);
// }

PROCESS(MAF_ParkingFusionResponse) {
    SM_LOCKGUARD();
    MFF_MCORE::ProcessParkingFusionResponse(data);
}

PROCESS(MAF_ParkingFusionManualApaParkingIn) {
    SM_LOCKGUARD();
    ProcessParkingFusionManualApaParkingIn(data);
}
PROCESS(MAF_TrafficLight)
{
    SM_LOCKGUARD();
    ProcessTrafficLight(data);
}

PROCESS(MAF_MDEnabelSignalCmd) {
    SM_LOCKGUARD();
    MFF_MCORE::ProcessMDEnableSignalCmd(data);

}

PROCESS(MAF_MSDPlanningPlan) {
    SM_LOCKGUARD();
    ProcessMSDPlanningPlan(data);
}


PROCESS(MAF_DisableCameraInferenceResponse) {
    SM_LOCKGUARD();
    MFF_MCORE::ProcessDisableCameraInferenceResponse(data);
}
    //for lpnp
    PROCESS(MAF_LPNPMappingControlResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LPNP_MAPPING, data->request_seq, data->success);
    };
    PROCESS(MAF_LPNPMappingResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LPNP_MAPPING, data->request_seq, data->success);
    };
    PROCESS(MAF_LPNPMappingInfo) {
        SM_LOCKGUARD();
        ProcessLPNPMappingInfo(data);
    };
    PROCESS(MAF_MapProviderParkingResponse) {
        SM_LOCKGUARD();
        ProcessMapProviderParkingResponse(data);
        MFF_MCORE::ProcessModuleResponse(ModuleType::MAP_PROVIDER, data->request_seq, (data->error_code == 0));
    };
    PROCESS(MAF_FusionParkingSlotMapping) {
        SM_LOCKGUARD();
        ProcessFusionParkingSlotMapping(data);
    };
    PROCESS(MAF_SensorGnssRtk) {
        SM_LOCKGUARD();
        MREG_VAL_GET(gnss_data_cache) = data;
        ProcessSensorGnssRtk(data);
    };
    PROCESS(MAF_LocalizationParkingInitResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LOCALIZATION, data->request_seq, data->success);
    }

    // for highlight
    PROCESS(MAF_HighhightScene) {
        SM_LOCKGUARD();
        ProcessHighlightModelOutput(data);
    }
    //for maf sentry status
    PROCESS(MAF_SSM_CURRENT_STATE) {
        SM_LOCKGUARD();
        ProcessSSMCurrentState(data);
    };


    //for extreme response
    PROCESS(MAF_EgomotionResetResponse){
        SM_LOCKGUARD();
        ProcessEgomotionResetResponse(data);
    };
    PROCESS(MAF_VisionPerceptionResetResponse){
        SM_LOCKGUARD();
        ProcessVisionPerceptionResetResponse(data);
    };

    PROCESS(MAF_MafAdasResponse) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessModuleResponse(ModuleType::LDP_PLANNING, data->request_seq, data->success);
    }

    PROCESS(SSM_StateInfo) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessSsmStateInfo(data);
    }

    PROCESS(MAF_AdasSentryModeStatus) {
        SM_LOCKGUARD();
        MFF_MCORE::ProcessAdasSentryModeStatus(data);
    }
    
    PROCESS(MAF_Perception_AdbInput) {
        SM_LOCKGUARD();
        ProcessPerceptionADBInfo(data);
    }
    PROCESS(MFF_IM_ADAS_Result) {
        SM_LOCKGUARD();
        ProcessIMADASResultData(data);
    };

    PROCESS(MAF_MapProviderNaviInfo){
        SM_LOCKGUARD();
        ProcessMapProviderNaviInfoData(data);
        
    };

    PROCESS(MAF_DMS){
        SM_LOCKGUARD();
        ProcessDMSData(data);
    };

    PROCESS(MAF_DMSNodesStatus){
        SM_LOCKGUARD();
        ProcessDMSNodesStatusData(data);
    };
    

}  // namespace main
}  // namespace ep33l
}  // namespace mff
