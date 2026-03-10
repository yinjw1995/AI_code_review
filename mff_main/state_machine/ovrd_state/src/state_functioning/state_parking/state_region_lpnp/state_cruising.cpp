#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising.h"

#include "core_common_api.h"
#include "ovrd_state/state_cruising_preactive.hpp"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruising::Init(){
    MFF_MCORE::StateCruising::Init();
    substate_add(&StateCruisingInWaiting::instance());
    auto state_cruising_active{substate_get(MFF_MCORE::NAME_STATE_CRUISING_ACTIVE)};
    auto state_cruising_stopping{substate_get(MFF_MCORE::NAME_STATE_CRUISING_STOPPING)};
    auto state_cruising_preactive{substate_get(MFF_MCORE::NAME_STATE_CRUISING_PREACTIVE)};
    auto state_cruising_parking_nearby{substate_get(MFF_MCORE::NAME_STATE_CRUISING_PARKING_NEARBY)};

    trans_cond_add(
        state_cruising_active, state_cruising_stopping, 100,
        "adaptor_CruisingActiveToCruisingStopping",
        BUILD_CONDITION(!CM(IsLPNPCanRetainCruising)()),
        SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping, this));
    
    trans_evt_add(
        state_cruising_active, state_cruising_stopping, 100,
        MFF_MCORE::EVT_SteeringOverride, SMCOND_TRUE,
        SM_BUILD_ACTION(&OvrdStateCruising::ActCruisingActiveToStoppingDirectly, this));

    trans_cond_add(
        state_cruising_active, state_cruising_stopping, 100,
        "CON_CruisingActiveToStoppingWithBrake", 
        BUILD_CONDITION(!CM(IsLPNPEnterCruisingWithBrake)() && !CM(IsCurrentInAPAParkingActive)() && CM(IsCruisingBreakPedalOverlimit)()),
        SM_BUILD_ACTION(&OvrdStateCruising::ActCruisingActiveToStoppingDirectly, this));

    trans_evt_add(
        state_cruising_active, state_cruising_stopping, 100,
        MFF_MCORE::EVT_CollisionHappened, SMCOND_TRUE,
        SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping, this));


    trans_evt_add(
        state_cruising_active, state_cruising_stopping, 100,
        "CruisingStop", SMCOND_TRUE,
        SM_BUILD_ACTION(&OvrdStateCruising::ActCruisingActiveToStoppingDirectly, this));

    trans_cond_add(
        state_cruising_active, state_cruising_stopping, 1,
        "CON_CruisingActiveToStoppingManual",
        BUILD_CONDITION((CM(IsSteeringOverride)()) &&
                        !CM(IsCurrentInAPAParkingActive)()&& !CM(IsCurrentInAPAPreactiveState)()),
        SM_BUILD_ACTION(&OvrdStateCruising::ActCruisingActiveToStoppingDirectly,this));

    trans_cond_add(
        state_cruising_active, state_cruising_stopping, 1,
        "CON_AutodriveFailed",
        BUILD_CONDITION((!CM(IsAutoDriveReady)()&& MREG_VALMEM_GET(lpnp_report, is_cruising_autodrive)) &&
                        !CM(IsCurrentInAPAParkingActive)()&& !CM(IsCurrentInAPAPreactiveState)()),
        SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping,this));

    trans_evt_add(
            &StateCruisingInWaiting::instance(), state_cruising_preactive, 1, "ParkingOutRequestCruisingIn",
            BUILD_CONDITION(CM(IsLPNPCruisingCanBeActivated)()),
            BUILD_ACTION(OvrdStateCruising::ActRequestCruisingInFromParkingOut()));
        
    trans_cond_add(
        state_cruising_preactive, state_cruising_stopping, 1, "CruisingPreActiveToStopping",
        BUILD_CONDITION(GET_SUB_STATE_PTR(NAME_STATE_CRUISING_PREACTIVE)->ActivationFailed()),
        SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping, this));
    
    if(ENABLE(parking, pnp, lpnp_in, cruising, cruising_parking_nearby)) {
        trans_evt_add(state_cruising_parking_nearby, state_cruising_stopping, 100, "CruisingParkingNearbyToStopping", SMCOND_TRUE,
        SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping,this));

        trans_cond_add(state_cruising_parking_nearby,state_cruising_stopping,99,"ParkingNearbyToCruisingStopping",    
            BUILD_CONDITION(CM(IsGearParkFail)()),
            SM_BUILD_ACTION(&OvrdStateCruising::ActTransToCruisingStopping,this));
    }
    
    // trans_remove(MFF_MCORE::NAME_STATE_CRUISING_ACTIVE, MFF_MCORE::NAME_STATE_CRUISING_MRM,
    //     MFF_MCORE::CON_CruisingActiveToCruisingMRM);

}

void OvrdStateCruising::on_enter() {
    MFF_MCORE::StateCruising::on_enter();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::LPNP_CRUISE_IN);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                                    MREG_VALMEM_GET(apa_report, ai_parking_state));
    if(!CM(IsDriverBraking)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
        MFF_LOG_INFO("%s,warning clean",__FUNCTION__);
    }
}

void OvrdStateCruising::on_exit() {
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
}

void OvrdStateCruising::ActCruisingPreActiveToCruisingIn(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateCruising::ActCruisingPreActiveToCruisingIn(event, trans);
    if (!CM(IsDriverBraking)()) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::LPNP_CRUISE_IN);
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING));
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_3B_WHETHER_PARKING_IN_SELECTED_PARKING_SPACE));
        MFF_LOG_INFO("ActCruisingPreActiveToCruisingIn,warning:0x3B, Whether Parking In Selected Parking Space.");
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruisingin_user_release_brake_timestamp_ns = NOW_NS;                   
    }
    MREG_VALMEM_SET(lpnp_report, is_cruising_autodrive, false);
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruisingin_start_timestamp_ns = NOW_NS;
}

void OvrdStateCruising::ActTransToCruisingStopping(SMEventPtrT event, SMTransPtrT trans) {
    auto& cruising_exit_reason = MREG_VAL_GET(lpnp_cruising_exit_reason);

    if (nullptr != event) {
        cruising_exit_reason = event->id();
    } else if (!CM(IsDoorClosed)()) {
        cruising_exit_reason = "DoorNotClosed";
    } else if (!CM(IsPNPOnRoute)()) {
        cruising_exit_reason = "NotOnRoute";
    } else if (CM(IsLPNPRetainCruisingSlopeOverLimit)()) {
        cruising_exit_reason = "OverRampAngle";
    } else if (CM(IsPNPPlanningCompleteFail)()) {
        cruising_exit_reason = "NPPCompleteFailed";
    }

    AdpSendLPNPCruisingStopRequest(event,trans);

/*
    mff::utils::InfoFuncBase* info_exit_cruising = nullptr;
    if (CM(IsLpnpModeLpnpIn)()) {
        info_exit_cruising = &INFO_FUNC_GET(pnp, lpnp_in, cruising, exit_cruising);
    } else if (CM(IsLpnpModeLpnpOut)()) {
        info_exit_cruising = &INFO_FUNC_GET(pnp, lpnp_out, cruising, exit_cruising);
    }
    if (info_exit_cruising) {
        info_exit_cruising->TriggeredSucceeded();
        const auto& analyzer =
            CFG_GET(parking.pnp.lpnp_in.cruising.exit_cruising.triggered_reason_analyzer);
        info_exit_cruising->AddTriggeredReason(GetInfoTriggeredReason(analyzer, event));
    }

*/

    if (event != nullptr && event->id() == MFF_MCORE::EVT_CruiseEndMapNoTargetSlot){
        MFF_LOG_INFO("Mapping without pakringslots. complete cruising.");
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_58_LVP_COMPLETE));
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_62_AVP_FUNCTION_FINISHED)); 
        MFF_LOG_INFO("LVPComplete, AVPFunctionFinished.");
        return;
    }
    //警告信息
    CruisingFailureWarning();
    
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE));

    if ((event != nullptr && event->id() == MFF_MCORE::EVT_CruiseEndHasOtherCarSpace)){
        MFF_LOG_INFO("Cruising fail.lpnp parking space status is occupied, Please choose another parking space");
    }else if((event != nullptr && event->id() == MFF_MCORE::EVT_CruiseEndHasNoCarSpace)){
        MFF_LOG_INFO("Cruising fail.lpnp parking space status not occupied, There is no other parking space available");
        SendImFilterInfo("LPNPCruisingToOFF", 1601);
    }else if((event != nullptr && event->id() == MFF_MCORE::EVT_CruiseStationaryTimeOut)){
        SendImFilterInfo("LPNPCruisingToOFF", 1602);
    }else if((event != nullptr && event->id() == MFF_MCORE::EVT_CruiseEndNotFindTargetParkingSpace)){
        SendImFilterInfo("LPNPCruisingToOFF", 1603);
    }else if((event != nullptr && event->id() == MFF_MCORE::EVT_CollisionHappened)){
        SendImFilterInfo("LPNPCruisingToOFF", 1604);
    }else if((event != nullptr && event->id() == MFF_MCORE::EVT_CruiseEndParkingInCannotActivate)){
        MFF_LOG_INFO("Cruising fail.APA cannot be activated");
    }
    SendImFilterInfo("LPNPCruisingToOFF");
}

void OvrdStateCruising::ActCruisingActiveToStoppingDirectly(SMEventPtrT event, SMTransPtrT trans) {
    SendLPNPCruisingRequestToPlanning(NSPReqCmdEnum::ONLY_TURN_OFF_LIGHT);
    // EnableAutoDrive(false);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
    MREG_VALMEM_SET(lpnp_report, directly_quit_cuising, true);
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE));    
    CruisingFailureWarning();
    if (CM(IsSteeringOverride)()) {
        MFF_LOG_INFO("[MFF] LPNP: => Off Autodrive cond by SteeringOverride.\n");
         
    } else if (CM(IsGearIntervened)()) {
        MFF_LOG_INFO("[MFF] LPNP: => Off Autodrive cond by GearIntervened.\n");
        
    } else if (!CM(IsAutoDriveReady)()) {
        MFF_LOG_INFO("[MFF] LPNP: => Off Autodrive cond by AutoDriveOffReady.\n");
        
    }else if(CM(IsDriverBraking)()){
        MFF_LOG_INFO("[MFF] LPNP: => Off Autodrive evt by BrakeOverride.\n");

    }
}


void OvrdStateCruising::ActCruisingInToCruisingComplete(SMEventPtrT event, SMTransPtrT trans) {
    if(!CM(IsCurrentInAPAStandby)()){
        MFF_LOG_INFO("Current not in apastandby.");
        TriggerEvent("CruisingCompleteBackToAPAStandby");
    }
    MFF_MCORE::StateCruising::ActCruisingInToCruisingComplete(event, trans);                                                    
}

void OvrdStateCruising::ActRequestCruisingInFromParkingOut(){
    // set lpnp mode
    MREG_VALMEM_SET(parking_report, lpnp_mode, MFF_MCORE::LpnpMode::LPNP_IN);
    GET_SUB_STATE_PTR(NAME_STATE_CRUISING_PREACTIVE)->StartActivation();    
}

void OvrdStateCruising::AdpSendLPNPCruisingStopRequest(SMEventPtrT event, SMTransPtrT trans){
    maf_system_manager::SystemCmdChildType stop_ccmd{};
    stop_ccmd.steering_req.value = maf_system_manager::SteeringReq::STEERING_RESET;
    stop_ccmd.gear_req.value = maf_system_manager::GearReq::GEAR_P;
    stop_ccmd.brake_req.value = maf_system_manager::BrakeReq::NO_REQ;  // normal brake
    stop_ccmd.light_req.value = maf_system_manager::LightReq::TURN_OFF;

    if (event != nullptr && (event->id() == "CruisingStop" || event->id() == MFF_MCORE::EVT_SteeringOverride 
        || event->id()=="BrakeOverride"))
    {
        uint32_t seq =
        MFF_MCORE::SendParkingRequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP,
                                     0, 0, 0,
                                     MFF_MCORE::ParkingPlanningMode::PLANNING_APA, stop_ccmd);
        MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
        MFF_LOG_INFO("MFF => ExitCruising!");

    }
    else{
        uint32_t seq =
        MFF_MCORE::SendParkingRequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_EMERGENCY_STOP,
                                     0, 0, 0, MFF_MCORE::ParkingPlanningMode::PLANNING_APA, stop_ccmd);
        MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
        if(event != nullptr)
        {
            MFF_LOG_INFO("MFF => EmergenceExitCruising!");
        }
        else{
            MFF_LOG_INFO("MFF => event is nullptr!");
        }
        
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff