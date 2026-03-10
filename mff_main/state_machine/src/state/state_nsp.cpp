#include "core_mlog_macro.h"
#include "utils_common.h"
#include "state/state_nsp.h"
#include "core_common_api.h"


namespace mff {
namespace ep33l {
namespace main {

StateNSP::StateNSP(const std::string& name) : MFFState(name) {
    substate_add(&StateNSPStandby::instance());
    substate_add(&StateNSPPreActive::instance());
    substate_add(&StateNSPActive::instance());
    substate_add(&StateNSPPaused::instance());
    substate_add(&StateNSPStopping::instance());
    default_substate_set(&StateNSPStandby::instance());

    trans_evt_add(&StateNSPStandby::instance(), &StateNSPPreActive::instance(), 1, 
                "EVT_RequestNSPActive", 
                BUILD_CONDITION(CM(IsNSPActiveCanBeActivated)()),
                nullptr);

    trans_cond_add(&StateNSPPreActive::instance(), &StateNSPActive::instance(), 2,
                "Cond_Preactive_To_Active",
                BUILD_CONDITION(StateNSPPreActive::instance().ActivationSucceeded()),
                BUILD_ACTION(ActNSPPreactiveToActive()));

    trans_cond_add(&StateNSPPreActive::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_Preactive_To_Stopping",
                   BUILD_CONDITION(StateNSPPreActive::instance().ActivationFailed()),
                   BUILD_ACTION(ActNSPToStopping()));
    trans_evt_add(&StateNSPActive::instance(), &StateNSPPaused::instance(), 2,
                "EVT_RequestNSPPaused",
                BUILD_CONDITION(!CM(IsNSPArrivedToDest)() || (CM(IsNSPArrivedToDest)() && CM(IsNSPCompletedWithinTime)())),
                BUILD_ACTION(ActToNSPPaused()));
    
    trans_cond_add(&StateNSPActive::instance(), &StateNSPPaused::instance(), 1,
                "Con_NSPActive_To_Paused",
                BUILD_CONDITION(((!CM(IsNSPArrivedToDest)() && (!CM(IsDoorClosed)() || !CM(IsDriverBeltOk)() ||
                    CM(IsDriverBraking)() || CM(IsNspActiveStandstillConditionToPause)())) ||
                        (CM(IsNSPArrivedToDest)() && CM(IsNSPCompletedWithinTime)() && 
                        (!CM(IsDoorClosed)() || !CM(IsDriverBeltOk)()))) && !MREG_VAL_GET(nsp_planning_is_ok_with_brake)),
                BUILD_ACTION(ActToNSPPaused()));
    
    trans_evt_add(&StateNSPPaused::instance(), &StateNSPActive::instance(), 2,
                "EVT_RequestNSPResume",
                BUILD_CONDITION(!CM(IsNSPArrivedToDest)() && !CM(IsNSPObstacleAhead)()),
                BUILD_ACTION(SendNSPRequestToPlanning(NSPReqCmdEnum::CONTINUE);
                        MREG_VALMEM_SET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns, 0);
                        MREG_VALMEM_SET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns, 0);
));
    
    trans_cond_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_active_To_Stopping",
                   BUILD_CONDITION((CM(IsNSPArrivedToDest)() && (!CM(IsNSPCompletedWithinTime)() ||
                        (CM(IsNSPCompletedWithinTime)() && (CM(IsThrottleOverride)() || CM(IsBrakeOverride)() || CM(IsSteeringOverride)())))) || 
                            CM(IsPNPPlanningCompleteFail)()  || !CM(IsNSPRetainActiveCondition)()  || (!MREG_VAL_GET(nsp_planning_is_ok_with_brake) && !CM(IsAutoDriveReady)()) ||
                          CM(IsNspActiveStandstillOvertime)() || CM(IsParkingFunctionalSafetyTriggered)()),
                   BUILD_ACTION(ActNSPToStopping()));
    
    trans_cond_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_active_To_Stopping",
                   BUILD_CONDITION(CM(IsPNPPlanningCompleteFail)()  || (!MREG_VAL_GET(nsp_planning_is_ok_with_brake) && !CM(IsNSPRetainActiveCondition)())  || (!MREG_VAL_GET(nsp_planning_is_ok_with_brake) && !CM(IsAutoDriveReady)()) ||
                           CM(IsNspPausingOvertime)() || CM(IsParkingFunctionalSafetyTriggered)()),
                   BUILD_ACTION(ActNSPToStopping()));

    trans_cond_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 3,
                 "Con_NSPJudgingPaused_To_Stopping",
                   BUILD_CONDITION((CM(IsBrakeOverride)()  || CM(IsNspJudgePausingOvertime)() || CM(IsThrottleOverride)()) && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_95_NSP_JUDGING_PAUSE)),
                   BUILD_ACTION(ActNSPPauseToStopping()));
    
    //pause to stop, event by override
        trans_evt_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 3,
                "EVT_NSPGearOverride",
                SMCOND_TRUE,
                BUILD_ACTION(
                    MREG_VAL_GET(nsp_override_type) = OverrideType::GEAR_OVERRIDE;
                    ActNSPToStopping();
));

    trans_evt_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 3,
                "SteeringOverride",
                SMCOND_TRUE,
                BUILD_ACTION(
                    if(!CM(IsNSPArrivedToDest)()){
                        MREG_VAL_GET(nsp_override_type) = OverrideType::STEERING_OVERRIDE;
                    }
                    ActNSPToStopping();
));

//nspactive to stop, event by override
        trans_evt_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 3,
                "EVT_NSPGearOverride",
                SMCOND_TRUE,
                BUILD_ACTION(
                    MREG_VAL_GET(nsp_override_type) = OverrideType::GEAR_OVERRIDE;
                    ActNSPToStopping();
));

    trans_evt_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 3,
                "SteeringOverride",
                BUILD_CONDITION(!CM(IsNSPArrivedToDest)()),
                BUILD_ACTION(
                    MREG_VAL_GET(nsp_override_type) = OverrideType::STEERING_OVERRIDE;
                    ActNSPToStopping();
));

    trans_cond_add(&StateNSPStandby::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_standby_To_Stopping",
                   BUILD_CONDITION(!CM(IsNSPRetainConfirmCondition)()),
                   BUILD_ACTION(
                            MREG_VAL_GET(nsp_quit_from_confirm_flag) = true;
                            ActNSPToStopping()));

    trans_evt_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 2,
                 "ExitParking",
                   SMCOND_TRUE,
                   BUILD_ACTION(
                    MREG_VAL_GET(nsp_override_type) = OverrideType::ICM_QUIT;
                    ActNSPToStopping()));
    
    trans_evt_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 2,
                 "ExitParking",
                   SMCOND_TRUE,
                   BUILD_ACTION(
                    MREG_VAL_GET(nsp_override_type) = OverrideType::ICM_QUIT;
                    ActNSPPauseToStopping()));

     trans_evt_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 2,
                 "IsNSPExitFromOtherFunction",
                   SMCOND_TRUE,
                   BUILD_ACTION(ActNSPToStopping()));

    trans_evt_add(&StateNSPPaused::instance(), &StateNSPStopping::instance(), 2,
                 "IsNSPExitFromOtherFunction",
                   SMCOND_TRUE,
                   BUILD_ACTION(ActNSPToStopping()));

    trans_evt_add(&StateNSPStandby::instance(), &StateNSPStopping::instance(), 2,
                 "IsNSPExitFromOtherFunction",
                   SMCOND_TRUE,
                   BUILD_ACTION(ActNSPToStopping()));
    //remember nsp trajectory
    actor_cond_add(1, "remember_nsp_trajectory",   SMCOND_TRUE,
                        BUILD_ACTION(mff::utils::TrajectoryRecorder::instance().UpdateLocation(MREG_VAL_GET(current_mla_location), (static_cast<bool>(CM(IsGearDriveApplied)()) || static_cast<bool>(CM(IsGearNeutralApplied)())), 0.0);
    MFF_LOG_DEBUG("nsp remember trajectory is %f", mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength());));
}
StateNSP& StateNSP::instance() {
    static StateNSP instance{"StateNSP"};
    return instance;
}

/*
void StateNSP::Init(){
    // auto state_nsp_standby = &StateNSPStandby::instance();
    // auto state_nsp_preactive = &StateNSPPreActive::instance();
    // auto state_nsp_active = &StateNSPActive::instance();
    // auto state_nsp_paused = &StateNSPPaused::instance();
    // auto state_nsp_stopping = &StateNSPStopping::instance();
    substate_add(&StateNSPStandby::instance());
    substate_add(&StateNSPPreActive::instance());
    substate_add(&StateNSPActive::instance());
    substate_add(&StateNSPPaused::instance());
    substate_add(&StateNSPStopping::instance());
    default_substate_set(&StateNSPStandby::instance());

    trans_evt_add(&StateNSPStandby::instance(), &StateNSPPreActive::instance(), 1, 
                "EVT_RequestNSPActive", 
                BUILD_CONDITION(CM(IsNSPActiveCanBeActivated)()),
                nullptr);

    trans_cond_add(&StateNSPPreActive::instance(), &StateNSPActive::instance(), 2,
                "Cond_Preactive_To_Active",
                BUILD_CONDITION(StateNSPPreActive::instance().ActivationSucceeded()),
                BUILD_ACTION(ActNSPPreactiveToActive()));

    trans_cond_add(&StateNSPPreActive::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_Preactive_To_Stopping",
                   BUILD_CONDITION(StateNSPPreActive::instance().ActivationFailed()),
                   BUILD_ACTION(ActNSPToStopping()));
    trans_evt_add(&StateNSPActive::instance(), &StateNSPPaused::instance(), 2,
                "EVT_RequestNSPPaused",
                BUILD_CONDITION(!CM(IsPNPPlanningCompleteOk)() || (CM(IsPNPPlanningCompleteOk)() && CM(IsNSPCompletedWithinTime)())),
                BUILD_ACTION(ActToNSPPaused()));
    
    trans_cond_add(&StateNSPActive::instance(), &StateNSPPaused::instance(), 1,
                "Con_NSPActive_To_Paused",
                BUILD_CONDITION((!CM(IsPNPPlanningCompleteOk)() && (
                    CM(IsNSPObstacleAheadOvertime)() || CM(IsDoorClosed)() || CM(IsDriverBeltOk)() ||
                    CM(IsDriverBraking)())) ||
                        (CM(IsPNPPlanningCompleteOk)() && CM(IsNSPCompletedWithinTime)() && 
                        (CM(IsDoorClosed)() || CM(IsDriverBeltOk)()))),
                BUILD_ACTION(ActToNSPPaused()));
    
    trans_cond_add(&StateNSPPaused::instance(), &StateNSPActive::instance(), 2,
                "EVT_RequestNSPResume",
                BUILD_CONDITION(!CM(IsPNPPlanningCompleteOk)() && !CM(IsNSPObstacleAhead)()),
                BUILD_ACTION(SendNSPRequestToPlanning(NSPReqCmdEnum::CONTINUE);));
    
    trans_cond_add(&StateNSPActive::instance(), &StateNSPStopping::instance(), 2,
                 "Con_NSP_active_To_Stopping",
                   BUILD_CONDITION((CM(IsPNPPlanningCompleteOk)() && (!CM(IsNSPCompletedWithinTime)() ||
                        (CM(IsNSPCompletedWithinTime)() && (CM(IsThrottleOverride)() || CM(IsBrakeOverride)() || CM(IsSteeringOverride)()))))),
                   BUILD_ACTION(ActNSPToStopping()));
}
*/
void StateNSP::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VAL_GET(nsp_override_type) = OverrideType::NONE;
    MREG_VAL_SET(nsp_planning_is_ok_with_brake, true);
    MFF_LOG_IF(ERROR, 0 == mff::ep33l::main::SetRunningMode((MFF_MCORE::RunningMode)(8)),
               "set running mode to parking NRP fail");
    SendNSPRequestToPlanning(NSPReqCmdEnum::START);
}

void StateNSP::on_exit() {
    MREG_VAL_GET(nsp_override_type) = OverrideType::NONE;
    MREG_VAL_SET(nsp_planning_is_ok_with_brake, true);
    SendNSPRequestToPlanning(NSPReqCmdEnum::CLOSE);
}

void StateNSP::ActNSPPreactiveToActive(){
    // MREG_VALMEM_SET(apa_time_counter, nsp_complete_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
}
void StateNSP::ActNSPPauseToStopping(){
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_95_NSP_JUDGING_PAUSE)){
        SendNSPRequestToPlanning(NSPReqCmdEnum::STOP);
    }else{
        SendNSPRequestToPlanning(NSPReqCmdEnum::STOP_WITH_GEAR_P_STEERING);
    }

    if(CM(IsNSPArrivedToDest)() && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_95_NSP_JUDGING_PAUSE)){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING));
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9f);
    }else{
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    if(MREG_VAL_GET(nsp_override_type) == OverrideType::ICM_QUIT){
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0);
    }else if(CM(IsNspPausingOvertime)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xf);
    }else if(CM(IsNSPSpeedHigh)()){
        MFF_LOG_INFO("NSP IsNSPSpeedHigh!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x18);
    }else if(CM(IsGearIntervened)() || MREG_VAL_GET(nsp_override_type) == OverrideType::GEAR_OVERRIDE){
        MFF_LOG_INFO("NSP IsGearIntervened!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x13);
    }else if(!CM(IsNSPArrivedToDest)() && (CM(IsSteeringOverride)() || MREG_VAL_GET(nsp_override_type) == OverrideType::STEERING_OVERRIDE)){
        MFF_LOG_INFO("NSP IsSteeringOverride!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x11);
    }else{
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x96);
    }
    }
}
void StateNSP::ActNSPToStopping(){

    if(CM(IsNSPCompletedWithinTime)() && CM(IsNSPArrivedToDest)() && MREG_VAL_GET(nsp_override_type) != OverrideType::GEAR_OVERRIDE){
        SendNSPRequestToPlanning(NSPReqCmdEnum::STOP);
    }else{
        SendNSPRequestToPlanning(NSPReqCmdEnum::STOP_WITH_GEAR_P_STEERING);
    }

    if(CM(IsNSPArrivedToDest)()  && !MREG_VAL_GET(nsp_planning_is_ok_with_brake) && 
            (!CM(IsNSPCompletedWithinTime)() ||
                        (CM(IsNSPCompletedWithinTime)() && (CM(IsThrottleOverride)() || CM(IsBrakeOverride)() || CM(IsSteeringOverride)())))){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING));
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9f);
    }else{
    if(CM(IsNSPSpeedHigh)()){
        MFF_LOG_INFO("NSP IsNSPSpeedHigh!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x18);
    }else if(CM(IsGearIntervened)() || MREG_VAL_GET(nsp_override_type) == OverrideType::GEAR_OVERRIDE){
        MFF_LOG_INFO("NSP IsGearIntervened!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x13);
    }else if(CM(IsPNPPlanningCompleteFail)()){
        MFF_LOG_INFO("NSP IsPNPPlanningCompleteFail!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x3d);
    }else if(CM(IsNspActiveStandstillOvertime)()){
        MFF_LOG_INFO("NSP IsNspActiveStandstillOvertime!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xF);
    }else if(!CM(IsNSPArrivedToDest)() && (CM(IsSteeringOverride)() || MREG_VAL_GET(nsp_override_type) == OverrideType::STEERING_OVERRIDE)){
        MFF_LOG_INFO("NSP IsSteeringOverride!!")
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x11);
    }else if(CM(IsNspPausingOvertime)() ||  CM(IsNspActiveStandstillOvertime)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xf);
        }else if(MREG_VAL_GET(nsp_override_type) == OverrideType::ICM_QUIT){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0);
        }else{
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x96);
    }
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
 }
    
}

void StateNSP::ActToNSPPaused(){
    NSPReqCmdEnum pause_cmd = CM(IsDoorClosed)() ? NSPReqCmdEnum::PUASE : NSPReqCmdEnum::PUASE_WITH_GEAR_P;
    uint32_t seq =   SendNSPRequestToPlanning(pause_cmd);
    MFF_LOG_IF(ERROR, seq == 0, "MFF => send pause request to nsp planning fail");
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff
