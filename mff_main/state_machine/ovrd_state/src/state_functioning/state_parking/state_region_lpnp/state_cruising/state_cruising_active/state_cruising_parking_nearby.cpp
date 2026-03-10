#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_parking_nearby.h"
#include "utils/core_common_api.h" 


namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingParkingNearby::Init() {
    MFF_MCORE::StateCruisingParkingNearby::Init();
    actor_cond_add(1, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(OvrdStateCruisingParkingNearby::RoutineTask();));
}

void OvrdStateCruisingParkingNearby::on_enter(){
    MFF_MCORE::StateCruisingParkingNearby::on_enter();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM));
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_parking_nearby_start_timestamp_ns = NOW_NS;
}

void OvrdStateCruisingParkingNearby::on_exit(){
    MFF_MCORE::StateCruisingParkingNearby::on_exit();
    MREG_VAL_SET(is_lpnp_cruising_epb_pulling, false);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 = 0x0;
    MREG_VALMEM_SET(lpnp_report, enter_cruisingnearby_with_roaming,false);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus9 = 0x0;
}

void OvrdStateCruisingParkingNearby::ActContinueCruising(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_SET(is_lpnp_cruising_epb_pulling, false);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM));
    MFF_MCORE::StateCruisingParkingNearby::ActContinueCruising(event, trans);
}


void OvrdStateCruisingParkingNearby::ActJudgeSuggestSpaceIdStatus(SMEventPtrT event, SMTransPtrT trans) {
    auto& parking_nearby = MREG_VAL_GET(lpnp_cruising_parking_nearby);
    if (parking_nearby.has_no_vacant_space_id()) {
        uint32_t seq = MFF_MCORE::SendParkingRequestToPlanning(
            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CONTINUE);
        MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
        cruising_stationary_start_time_ = MREG_VAL_GET(current_timestamp_ns);
        cruising_paused_and_wait_user_choose_parking_ = false;
        MREG_VALMEM_GET(lpnp_cruising_parking_nearby, suggest_parking_space_id) = 0;

        MFF_LOG_INFO("%s: ParkingNearby=> has no vacant space id",
                     __FUNCTION__);
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM));
        return;
    }else if(MREG_VAL_GET(suggested_parking_slot_id) > 0 && 
        static_cast<int32_t>(MREG_VAL_GET(lpnp_mapping_parking_space_id)) == MREG_VAL_GET(suggested_parking_slot_id)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM));
        if(CM(IsApaParkingInCanBeActivated)()){
            TriggerEvent("RequestAPAParkingFromCruisingParkingNearby");
            MFF_LOG_INFO("%s:Trigger Request APA Parking From Cruising Parking Nearby.",__FUNCTION__);
        }else{
            TriggerEvent("CruisingParkingNearbyToStopping");
            MFF_LOG_INFO("%s:Trigger Cruising Parking Nearby To Stopping.",__FUNCTION__);
        }
        return;
    }   
    MFF_LOG_INFO("%s:suggested_parking_slot_id = %d,lpnp_map_parking_space_code = %d,,lpnp_mapping_parking_space_id = %d.",__FUNCTION__,MREG_VAL_GET(suggested_parking_slot_id),MREG_VAL_GET(lpnp_map_parking_space_code),MREG_VAL_GET(lpnp_mapping_parking_space_id));
    
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING));
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 = 0x2;

    // Always recommend user mapping parking space id if
    // vacant
    auto& mapping_parking_space_id =
        MREG_VAL_GET(lpnp_mapping_parking_space_id);
    if (!has_suggest_user_mapping_parking_space_ &&
        (parking_nearby.is_current_space_id_vacant(mapping_parking_space_id))) {
        parking_nearby.suggest_parking_space_id = mapping_parking_space_id;
        has_suggest_user_mapping_parking_space_ = true;
        MFF_LOG_INFO(
            "%s: ParkingNearby=> user mapping parking space id "
            "is vacant, id = %lu",
            __FUNCTION__, parking_nearby.suggest_parking_space_id);
    }

    if (!parking_nearby.is_current_space_id_vacant(
            parking_nearby.suggest_parking_space_id) && !parking_nearby.has_no_vacant_space_id()) {
        MFF_LOG_INFO(
            "%s: ParkingNearby=> suggest id [%lu] is not vacant, change new "
            "space id is [%lu]",
            __FUNCTION__, parking_nearby.suggest_parking_space_id,
            *parking_nearby.current_vacant_space_ids.begin());
        parking_nearby.suggest_parking_space_id =
            *parking_nearby.current_vacant_space_ids.begin();
    }
}

void OvrdStateCruisingParkingNearby::RoutineTask(){
    if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM)){
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj root{doc};
        float dis = MREG_VAL_GET(pnp_planning_info).distance_to_destination;
        root.Set("ValetParkCursingRmnngDist", dis);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).valet_parking.reserved_status3 = root.Dump();       
               
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 = 0x0;
    }else if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING)){
            if(CM(IsCurrentInAPAStandby)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1D_PRESS_TO_START_PARKING_OR_GET_OFF_INPGEAR_TO_SELECTAPPOR_KEY_TO_CONTINUE_PARKING_IN));
                MFF_LOG_INFO("CruisingParkingNearby,warning:0x1D,PressToStartParkingOrGetOffInPGearToSelectAPPOrKeyToContinueParkingIn");

            }else if(CM(IsDriverBraking)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));    
                MFF_LOG_INFO("CruisingParkingNearby,warning:0x25,ReleaseBrakePedalAndAutoParkingContinue");
            }                     
    }
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff