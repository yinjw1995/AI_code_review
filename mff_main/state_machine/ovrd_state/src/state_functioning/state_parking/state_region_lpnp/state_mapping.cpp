#include "core_mlog_macro.h"
#include "ovrd_state/state_mapping.h"
#include "ovrd_state/state_mapping_active.h"
#include "ovrd_state/state_mapping_stopping.h"
#include "core_common_api.h"
#include "ovrd_state/state_region_lpnp.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMapping::Init() {
    MFF_MCORE::StateMapping::Init();
    substate_add(&StateMappingStopping::instance());

    auto state_mapping_active{substate_get(MFF_MCORE::NAME_STATE_MAPPING_ACTIVE)};
    auto state_mapping_stopping{substate_get("StateMappingStopping")};

    trans_cond_add(
            state_mapping_active, state_mapping_stopping, 1,
            "mapping_active_to_stopping",
            BUILD_CONDITION(
                CM(IsLPNPMappingCompleteSuccessed)() ||
                CM(IsLPNPMappingCompleteFailed)() ||
                !CM(IsLPNPCanRetainMapping)()),
            SM_BUILD_ACTION(&OvrdStateMapping::ActMappingActiveToStopping,this));
}

void OvrdStateMapping::ActMappingPreActiveToMappingActive(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_start.x_f = MREG_VAL_GET(road_edge_pose).x;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_start.y_f = MREG_VAL_GET(road_edge_pose).y;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_start.z_f = MREG_VAL_GET(road_edge_pose).z;
    MFF_LOG_INFO("Send Mapping Start Point.");
    MFF_MCORE::StateMapping::ActMappingPreActiveToMappingActive(event, trans);                                            
}

void OvrdStateMapping::ActMappingActiveToStopping(SMEventPtrT event, SMTransPtrT trans){
    // SetLpnpInExitMappingTriggeredReason(event);
    MREG_VALMEM_SET(lpnp_data, mapping_finished, true);
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_timestamp_ms = NOW_MS;
    // if(!CM(IsUnderGround)()){
    //     MFF_LOG_INFO("Exit parking lot during mapping.");
    //     MREG_VALMEM_GET(lpnp_report, exit_parkinglot_during_mapping_phase) = 1;
    // }
    if (CM(IsLPNPMappingCompleteSuccessed)()) {
        MFF_LOG_INFO("%s: Built map success", __FUNCTION__);
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPMappingCompleteSuccessed";
        const auto &config = MREG_VAL_GET(mff_config);
        maf_mla_localization::MLALocalization reference_point = 
                                MREG_VAL_GET(lpnp_mapping_reference_point);
        const auto radius = config.parking.lpnp_query_parking_lot_distance_m;
        std::vector<uint32_t> parking_lot_id_list{};
        uint32_t seq = mff::core::main::SendRequestToMapProvider(
        maf_system_manager::SystemCmdTypeEnum::
            MAP_PROVIDER_QUERY_PARKING_LOT,reference_point.position.position_global, radius,
        maf_system_manager::ParkingLotTypeEnum::BOTH, 0, parking_lot_id_list,2);

        MREG_VAL_SET(lpnp_query_map_seq, seq);

        MFF_LOG_INFO("%s: send request to map provider for query map",
                         __FUNCTION__);
        MREG_VALMEM_GET(lpnp_report, mapfail) = MappingBuildingFailReason::NONE;

        // if(!CM(IsUnderGround)()){
        //     MFF_LOG_INFO("Exit parking lot during mapping and build map success.");
        //     MREG_VALMEM_GET(lpnp_report, exit_parkinglot_during_mapping_phase) = 2;
        // }
        return;
    }

    MREG_VAL_GET(hmi_disp_mff_info).parking.lpnp.error_status.mapping_fail = true;

    MFF_MCORE::SendRequestToOnlineMapping(maf_system_manager::SysLPNPMappingCommand::ABORT);
    MFF_LOG_INFO("%s,send command to abort mapping",__FUNCTION__);
    if (CM(IsLPNPMappingCompleteFailed)()) {
        MFF_LOG_INFO("%s: Built map error", __FUNCTION__);
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPMappingCompleteFailed";
        // mapping failed ...
    } else if (!CM(IsLPNPSilentMappingSatisfied)()) {
        MFF_LOG_INFO("%s: Build map trigger mapping satisfied", __FUNCTION__);
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPCanNotRetainSilentMapping";
        MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) = LPNP_SilentMappingPhase::NONE;
    }
    
    if(CM(IsLPNPMappingCompleteFailed)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPMappingCompleteFailed";
        MREG_VALMEM_GET(lpnp_report, mapfail) = MappingBuildingFailReason::MappingCompleteFailed;
        MFF_LOG_INFO("Mapping Failed, LPNPMappingCompleteFailed.");

        if(MREG_VALMEM_GET(lpnp_mapping_info, learning_distance) > MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_learning_distance){
            MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingLearningDistanceOverLimit;
            MFF_LOG_INFO("Mapping Failed, MappingLearningDistanceOverLimit.");

        }else if((MREG_VALMEM_GET(lpnp_mapping_info, failure_case) 
                    == maf_system_manager::LPNPMappingFailureCase::FAILURE_TOO_SHORT_TRAVERL_DISTANCE) ||
                MREG_VALMEM_GET(lpnp_mapping_info, learning_distance) < MREG_VALMEM_GET(mff_config, lpnp_adaptor).min_learning_distance){
            MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingLearningDistanceTooShort;
            MFF_LOG_INFO("Mapping Failed, MappingLearningDistanceTooShort.");

        }else if(MREG_VALMEM_GET(lpnp_mapping_info, failure_case) 
                    == maf_system_manager::LPNPMappingFailureCase::FAILURE_ROUTE_REPEAT){
            MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingRepeatedRouteTooLong;
            MFF_LOG_INFO("Mapping Failed, MappingRepeatedRouteTooLong.");

        }else if(MREG_VALMEM_GET(lpnp_mapping_info, failure_case) 
                    == maf_system_manager::LPNPMappingFailureCase::FAILURE_TOO_LONG_BACK_UP_DISTANCE){
            MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingTooLongBackUp;
            MFF_LOG_INFO("Mapping Failed, MappingTooLongBackUp.");

        }
    }else if(!CM(IsUnderGround)()){
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::NotUnderGround;
        MFF_LOG_INFO("Mapping Failed, NotUnderGround.");

    }else if(!CM(IsFourDoorsClosed)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "DoorNotClosed";
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::FourDoorOpen;
        MFF_LOG_INFO("Mapping Failed, FourDoorOpen.");

    }else if(CM(IsTrunkOpen)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "DoorNotClosed";
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::TrunkOpen;
        MFF_LOG_INFO("Mapping Failed, TrunkOpen.");

    }else if(CM(IsBonnetOpen)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "DoorNotClosed";
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::BonnetOpen;
        MFF_LOG_INFO("Mapping Failed, BonnetOpen.");

    }else if(CM(IsLPNPRetainMappingOverSpeed)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPMappingOverSpeed";
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingOverSpeed;
        MFF_LOG_INFO("Mapping Failed, MappingOverSpeed.");

    }else if(CM(IsLPNPRetainMappingSlopeOverLimit)()){
        MREG_VAL_GET(lpnp_mapping_exit_reason) = "LPNPOverRampAngle";
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingSlopeOverLimit;
        MFF_LOG_INFO("Mapping Failed, MappingSlopeOverLimit.");

    }else if(CM(IsMappingCheckOvertime)()){
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingCheckOvertime;
        MFF_LOG_INFO("Mapping Failed, MappingCheckOvertime.");      

    }else if(CM(IsLPNPMappingActiveOvertime)()){
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::MappingActiveOvertime;
        MFF_LOG_INFO("Mapping Failed, MappingActiveOvertime.");

    }else if(!CM(IsGearParkApplied)() && !CM(IsDriverPresent)()){
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::DriverAbsent;
        MFF_LOG_INFO("Mapping Failed, DriverAbsent.");
    }else if(CM(IsLPNPMappingPgearWithoutDriverOvertime)()){
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::DriverAbsentLongTime;
        MFF_LOG_INFO("Mapping Failed, DriverAbsentLongTime.");
    }
    else{
        MREG_VALMEM_GET(lpnp_report, mapfail) = 
                        MappingBuildingFailReason::OtherReason;
        MFF_LOG_INFO("Mapping Failed, UnknownReason.");
    }
    MFF_LOG_INFO("Mapping Failed. Failed Reason: %d.", static_cast<uint8_t>(MREG_VALMEM_GET(lpnp_report, mapfail)));            
}


void OvrdStateMapping::SetLpnpInExitMappingTriggeredReason(SMEvtCstPtrT event) {
    /*
    auto& info_exit_mapping = INFO_FUNC_GET(pnp, lpnp_in, mapping, exit_mapping);
    info_exit_mapping.TriggeredSucceeded();
    const auto& analyzer = CFG_GET(parking.pnp.lpnp_in.mapping.exit_mapping.triggered_reason_analyzer);
    info_exit_mapping.AddTriggeredReason(GetInfoTriggeredReason(analyzer, event));
    */
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff