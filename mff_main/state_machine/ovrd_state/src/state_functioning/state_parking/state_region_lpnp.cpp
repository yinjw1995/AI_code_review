
#include "core_mlog_macro.h"
#include "ovrd_state/state_region_lpnp.h"
#include "const_define.h"
#include "core_common_api.h"
#include "ovrd_state/state_lpnp_standby.h"
#include "state/state_cruising_in_waiting.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateRegionLPNP::Init() {

    MFF_MCORE::StateRegionLPNP::Init();
    auto state_cruising_active{substate_get(MFF_MCORE::NAME_STATE_CRUISING_ACTIVE)};
    auto state_lpnp_standby{substate_get(MFF_MCORE::NAME_STATE_LPNP_STANDBY)};
    auto state_mapping_active{substate_get(MFF_MCORE::NAME_STATE_MAPPING_ACTIVE)};
    auto state_cruising_complete{substate_get(MFF_MCORE::NAME_STATE_CRUISING_COMPLETE)};
    auto state_mapping_stopping{substate_get("StateMappingStopping")};
    auto state_cruising_parking_nearby{substate_get(MFF_MCORE::NAME_STATE_CRUISING_PARKING_NEARBY)};

    if (ENABLE(parking, pnp, lpnp_in, cruising, exit_cruising, direct_quit_cruising)) {
        trans_remove(MFF_MCORE::NAME_STATE_CRUISING_ACTIVE, MFF_MCORE::NAME_STATE_LPNP_STANDBY,
                    MFF_MCORE::CON_CruisingActiveToLPNPStandby);
    }

    trans_remove(MFF_MCORE::NAME_STATE_CRUISING_COMPLETE, MFF_MCORE::NAME_STATE_LPNP_STANDBY,
                 MFF_MCORE::EVT_QuitCruisingFromAPA);

    trans_remove(MFF_MCORE::NAME_STATE_CRUISING_PREACTIVE, MFF_MCORE::NAME_STATE_LPNP_STANDBY,
    MFF_MCORE::CON_CruisingPreActiveToLPNPStandby);
   

    trans_evt_add(
            state_mapping_active, state_lpnp_standby, 1,
            MFF_MCORE::EVT_RequestCancelMapping, SMCOND_TRUE,
            SM_BUILD_ACTION(&OvrdStateRegionLPNP::ActionBackToSilentMapping,this));

    trans_evt_add(
            state_mapping_stopping, state_lpnp_standby, 1,
            "ExitMappingStopping", SMCOND_TRUE,
            BUILD_ACTION(OvrdStateRegionLPNP::ActionExitMapping();));

    trans_evt_add(state_cruising_complete,
                state_lpnp_standby, 87, MFF_MCORE::EVT_QuitCruisingFromAPA,
                SMCOND_TRUE, BUILD_ACTION(OvrdStateRegionLPNP::ActionCruisingCompleteToStandby();
                                          EnableAutoDrive(false);));

    trans_evt_add(state_cruising_complete,
                state_lpnp_standby, 87, "QuitCruisingFromRPA",
                SMCOND_TRUE, nullptr);

    trans_evt_add(&StateCruisingInWaiting::instance(), state_lpnp_standby, 1,
                   "QuitCruisingInWaiting, QuitCruisingInWaitingWithoutActive", SMCOND_TRUE, 
                   SM_BUILD_ACTION(&OvrdStateRegionLPNP::ActionStateCruisingInWaitingToStandby,this));

    trans_evt_add(state_lpnp_standby, &StateCruisingInWaiting::instance(), 1,
            "RequestCruisingInWaiting",
            BUILD_CONDITION(CM(IsLPNPCanEnterCruisingInWaiting)()),
            BUILD_ACTION(
                TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingOut);));

    trans_evt_add(state_cruising_parking_nearby, state_lpnp_standby, 100, "ParkingNearbyConfrimingToRPAconfriming",
                  SMCOND_TRUE, BUILD_ACTION(OvrdStateRegionLPNP::ActionParkingNearbytoRPA()));    

    actor_cond_add(100, "Routine_Task", SMCOND_TRUE, BUILD_ACTION(RoutineTask();));
}

void OvrdStateRegionLPNP::on_enter() {
    MFF_MCORE::StateRegionLPNP::on_enter();
}

void OvrdStateRegionLPNP::on_exit() {
    MFF_MCORE::StateRegionLPNP::on_exit();
    ResetSwitchSignal();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                        static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) = LPNP_SilentMappingPhase::NONE;
    MREG_VAL_SET(lpnp_map_parking_space_code, 0);
    MREG_VAL_SET(lpnp_mapping_parking_space_id, 0);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status5.ReservedSubElement_u8 = 1;
}

void OvrdStateRegionLPNP::ActionExitMapping() {
    //学完即用
    int map_id = MREG_VALMEM_GET(lpnp_mapping_info, completed_parking_lot_id);
    if((MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::NONE) && (map_id > 0)){
        GET_SUB_STATE_PTR(NAME_STATE_LPNP_STANDBY)->LpnpMapReloadActivation(static_cast<uint32_t>(map_id));
    }
    MREG_VALMEM_GET(lpnp_report, mapfail) = MappingBuildingFailReason::NONE;
    MREG_VALMEM_SET(parking_report, parking_lot_type, MFF_MCORE::ParkingLotType::LPNP);
    MFF_LOG_INFO("%s: this parking lot map type is LPNP", __FUNCTION__);
}

void OvrdStateRegionLPNP::ResetSwitchSignal() {
    MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 0);
    MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 0);
    MREG_VALMEM_SET(lpnp_report, cruising_ready_status, 0);
    MREG_VALMEM_SET(lpnp_report, cruise_readiness_page_control, 0);
}

void OvrdStateRegionLPNP::SendSwitchSignal() {
    // mapping switch
    if (CM(IsInSilentParking)()){

        if (!CM(IsUnderGround)()){
            MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 0);
            MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 0);
        }else{
            if(!CM(GetMapofParkingLot)()){
                MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 0);
                if (CM(IsCurrentInLPNPStandby)() && CM(IsUnderGround)()) {
                    MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 1);
                    if(MREG_VALMEM_GET(lpnp_report, recommend_mapping_card_enable) &&
                       NOW_NS < (MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).lpnp_standby_start_timestamp_ns + 20.0 * SEC_TO_NS)){
                        if(CM(IsLPNPSwitchOn)()){
                            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x3;
                            MFF_LOG_INFO("AIScnEngn = 0x3");
                        }
                    }
                    if (CM(IsLPNPMappingCanBeActivated)()) {
                        MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 2);
                    }
                }
            }else{
                MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 0);
                if (CM(IsCurrentInLPNPStandby)() && CM(IsUnderGround)()) {
                    MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 1);
                    if (CM(IsLPNPMappingCanBeActivated)()) {
                        MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 2);
                    }
                }
            }
        }
    
    }else{
        MREG_VALMEM_SET(lpnp_report, mapping_ready_status, 0);
        MREG_VALMEM_SET(lpnp_report, rebuild_mapping_ready_status, 0);
    }
    // cruising switch
    if (CM(IsUnderGround)() && CM(IsLPNPSwitchOn)() &&
        (MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP ||
        MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::PNP ) &&
        CM(IsLPNPLocalizationValid)()) {
            MREG_VALMEM_SET(lpnp_report, cruising_ready_status, 1);
    }else {
        MREG_VALMEM_SET(lpnp_report, cruising_ready_status, 0);
    }

    static uint8_t pre_cruising_ready_status = 0;
    static uint8_t warning_msg_count = 0;
    
    if((pre_cruising_ready_status == 1) && (MREG_VALMEM_GET(lpnp_report, cruising_ready_status) == 0)){
        if(CM(IsNeedToSendSilentParkingCommand)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_41_APFUNCTION_PAUSING_PRESS_THE_BUTTON_TO_CONTINUE));
            warning_msg_count = 1;
            MFF_LOG_INFO("lpnp leaving route, send msg:%d.", MREG_VALMEM_GET(apa_report, ai_parking_warning));  
        }else if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)) && CM(IsCurrentInLPNPStandby)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xB1); 
            warning_msg_count = 1;
            MFF_LOG_INFO("lpnp something wrong, send msg:%d.", MREG_VALMEM_GET(apa_report, ai_parking_warning)); 
        }
    }

    pre_cruising_ready_status = MREG_VALMEM_GET(lpnp_report, cruising_ready_status);

    if((MREG_VALMEM_GET(apa_report, ai_parking_warning) == 
                                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_41_APFUNCTION_PAUSING_PRESS_THE_BUTTON_TO_CONTINUE)) || 
       (MREG_VALMEM_GET(apa_report, ai_parking_warning) == 0xB1)){
        warning_msg_count ++ ;
        if(warning_msg_count > 5){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        }
        MFF_LOG_INFO("lpnp send cruisng_ready fail msg:%d. count:%d.", MREG_VALMEM_GET(apa_report, ai_parking_warning), warning_msg_count); 
    }
    //巡航apa泊出界面控制
    if(CM(IsCurrentInLPNPStandby)() && !CM(IsLPNPCruisingCanBeActivated)() && CM(IsApaSearchingOutCanBeActivated)() && CM(IsLPNPLocalizationValid)()){
        if(!MREG_VALMEM_GET(lpnp_report, cruise_readiness_page_control)){
            MFF_LOG_INFO("cruise readiness page control is true");
        }
        MREG_VALMEM_SET(lpnp_report, cruise_readiness_page_control, 1);
    }else{
        if(MREG_VALMEM_GET(lpnp_report, cruise_readiness_page_control)){
            MFF_LOG_INFO("cruise readiness page control is false");
        }
        MREG_VALMEM_SET(lpnp_report, cruise_readiness_page_control, 0);
    }
    

    //拿到地图信号
    if (CM(IsUnderGround)() && 
        (MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP ||
        MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::PNP )) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status5.ReservedSubElement_u8 = 2;
    }else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status5.ReservedSubElement_u8 = 1;
    }


}

void OvrdStateRegionLPNP::ActCruisingActiveToLPNPStandby(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateRegionLPNP::ActCruisingActiveToLPNPStandby(event, trans);                                                    
}

void OvrdStateRegionLPNP::RoutineTask(){

    if(CM(IsLpnpCruisingReadyTips)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning,0xAF);    
        MFF_LOG_INFO("StateRegionLPNP,warning 0xAF,Valet parking ready.");
    }else if(MREG_VALMEM_GET(apa_report, ai_parking_warning) == 0xAF){
        MREG_VALMEM_SET(apa_report, ai_parking_warning,0x0);    
        MFF_LOG_INFO("StateRegionLPNP,0xaf waning clean");
    }

    SendSwitchSignal();
}

void OvrdStateRegionLPNP::ActionBackToSilentMapping(SMEventPtrT event, SMTransPtrT trans){
    // SetLpnpInExitMappingTriggeredReason(event);
    MREG_VALMEM_SET(lpnp_data, mapping_finished, true);
    MREG_VAL_GET(lpnp_mapping_exit_reason) = "UserCancelMapping";
    MFF_MCORE::SendRequestToOnlineMapping(
                    maf_system_manager::SysLPNPMappingCommand::BACK_TO_SILENT_MODE);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);

    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MFF_LOG_INFO("%s,back coding 0",__FUNCTION__);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    
}

void OvrdStateRegionLPNP::ActionCruisingCompleteToStandby(){
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MFF_LOG_INFO("Quit CruisingComplete."); 
}

void OvrdStateRegionLPNP:: ActionStateCruisingInWaitingToStandby(SMEventPtrT event, SMTransPtrT trans){
    TriggerEvent("CruisingInParkingoutFinish");
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MFF_LOG_INFO("Quit CruisingWaitingIn.");

    if((event != nullptr && event->id() == "QuitCruisingInWaitingWithoutActive")){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));

    }
    EnableAutoDrive(false);     
}

void OvrdStateRegionLPNP::ActionParkingNearbytoRPA(){
    EnableAutoDrive(false);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
}


void OvrdStateRegionLPNP::ActLPNPStandbyToCruisingOutWaiting(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateRegionLPNP::ActLPNPStandbyToCruisingOutWaiting(event,trans);
    if (MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP) {
        uint32_t seq = SendPNPRoutingRequest(INT32_MAX);
        MFF_LOG_INFO("%s,Send PNP Routing Request",__FUNCTION__);
        MFF_LOG_IF(ERROR, 0 == seq, "[MFF] => send request to planning fail");
    }
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff