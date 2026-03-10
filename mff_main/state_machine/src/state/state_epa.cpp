#include "core_mlog_macro.h"
#include "utils_common.h"
#include "state/state_epa.h"

namespace mff {
namespace ep33l {
namespace main {

StateEPA::StateEPA(const std::string& name) : MFFState(name) {
    substate_add(&StateEPAStandby::instance());
    substate_add(&StateEPAPreActive::instance());
    substate_add(&StateEPAPausing::instance());
    substate_add(&StateEPAActive::instance());
    substate_add(&StateEPAStopping::instance());
    substate_add(&StateEPAJudging::instance());
    default_substate_set(&StateEPAStandby::instance());

    trans_evt_add(&StateEPAStandby::instance(), &StateEPAPreActive::instance(), 1, 
                    "RequestEPAActive",
                    BUILD_CONDITION(ConditionEpaStandbytoPreactive()),
                    BUILD_ACTION(StateEPA::ActionEpaStandbytoPreactive();));

    trans_cond_add(&StateEPAPreActive::instance(), &StateEPAActive::instance(), 1,
                   "epapreactive_to_epaactive",
                   BUILD_CONDITION(StateEPA::ConditionEpaPreactivetoActive()),
                   BUILD_ACTION(StateEPA::ActionEpaPreactivetoActive();));
    
    trans_cond_add(&StateEPAPreActive::instance(), &StateEPAStopping::instance(), 1,
                   "epapreactive_to_epastopping",
                   BUILD_CONDITION(StateEPA::ConditionEpaPreactivetoStandby()),
                   BUILD_ACTION(StateEPA::ActionEPAActiveToStopping();));

    trans_cond_add(&StateEPAActive::instance(), &StateEPAPausing::instance(), 1,
                   "epaactive_to_epapaused",
                   BUILD_CONDITION(StateEPA::ConditionEPAActiveToPausing()),
                   BUILD_ACTION(StateEPA::ActionEPAActiveToPausing();));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAPausing::instance(), 1,
                   "BrakeOverride", 
                   BUILD_CONDITION(MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)),
                   BUILD_ACTION(StateEPA::ActionEPAActiveToPausing();));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAPausing::instance(), 10,
                   "RequestEPAPaused", SMCOND_TRUE,
                   BUILD_ACTION(StateEPA::ActionEPAActiveToPausing();));

    trans_evt_add(&StateEPAPausing::instance(), &StateEPAActive::instance(), 1,
                   "RequestEPAResume",
                   BUILD_CONDITION(StateEPA::ConditionEPAPausingToActive()),
                   BUILD_ACTION(StateEPA::ActionEPAPausingToActive();));


    trans_cond_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 1,
                   "epaactive_to_epastopping",
                   BUILD_CONDITION(StateEPA::ConditionEPAActiveToStopping()),
                   BUILD_ACTION(StateEPA::ActionEPAActiveToStopping();));

    trans_cond_add(&StateEPAActive::instance(), &StateEPAJudging::instance(), 1,
                   "epaactive_to_epajudging",
                   BUILD_CONDITION(StateEPA::ConditionEPAActiveToJudging()),
                   BUILD_ACTION(StateEPA::ActionEPAActiveToJudging();));    

    trans_cond_add(&StateEPAPausing::instance(), &StateEPAStopping::instance(), 1,
                   "epapaused_to_epastopping", 
                   BUILD_CONDITION(StateEPA::ConditionEPAPausingToStopping()),
                   BUILD_ACTION(StateEPA::ActionEPAPausingToStopping();));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 10,
                  "SteeringOverride", SMCOND_TRUE,
                  BUILD_ACTION(MFF_LOG_INFO("MFF => EPA_event: driver steering override!");
                            StateEPA::ActionEPAActiveToStopping();
                            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));));

    trans_evt_add(&StateEPAPausing::instance(), &StateEPAStopping::instance(), 10,
                  "SteeringOverride", SMCOND_TRUE,
                  BUILD_ACTION(MFF_LOG_INFO("MFF => EPA_event: driver steering override!");
                            StateEPA::ActionEPAPausingToStopping();
                            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                    AIParkngWarningMsg::AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 10,
                  "QuitFromRecorder", SMCOND_TRUE,
                  BUILD_ACTION(StateEPA::ActionEPAActiveToStopping();));

    trans_evt_add(&StateEPAPausing::instance(), &StateEPAStopping::instance(), 10,
                  "QuitFromRecorder", SMCOND_TRUE,
                  BUILD_ACTION(StateEPA::ActionEPAActiveToStopping();));

    trans_cond_add(&StateEPAJudging::instance(), &StateEPAStandby::instance(), 1,
                   "epapreactive_to_epastandby",
                   BUILD_CONDITION(StateEPA::ConditionEpaJudgingtoStandby()),
                   BUILD_ACTION(StateEPA::ActionEpaJudgingtoStandby();));

    trans_cond_add(&StateEPAStandby::instance(), &StateEPAStopping::instance(), 10,
                   "epastandby_to_epastopping", 
                   BUILD_CONDITION(StateEPA::ConditionEPAStandbyToStopping()),
                   BUILD_ACTION(StateEPA::ActionEPAStandbyToStopping();));


    trans_evt_add(&StateEPAPausing::instance(), &StateEPAStopping::instance(), 1,
                "ExitParking", SMCOND_TRUE,
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStop_EVT");
                    StateEPA::ActionEPAPausingToStopping();
                    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0);));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 1,
                "ExitParking", 
                BUILD_CONDITION(MREG_VALMEM_GET( apa_report, ai_parking_state ) != 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE)),
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStop_EVT");
                    StateEPA::ActionEPAActiveToStopping();
                    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0);));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 2,
                "ExitParking", 
                BUILD_CONDITION(MREG_VALMEM_GET(apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE)),
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStop_EVT in EPAActive with brake.");
                    StateEPA::ActionEPAPreActiveToStopping();));

    trans_evt_add(&StateEPAActive::instance(), &StateEPAStopping::instance(), 2,
                "RequestEPAStopFromConfirming", 
                BUILD_CONDITION(MREG_VALMEM_GET(apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE)),
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStop_EVT in EPAActive with brake.");
                    StateEPA::ActionEPAStandbyToStopping();));

    trans_evt_add(&StateEPAPreActive::instance(), &StateEPAStopping::instance(), 1,
                "ExitParking", SMCOND_TRUE,
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStop_EVT in EPAPreActive.");
                    StateEPA::ActionEPAPreActiveToStopping();));

    trans_evt_add(&StateEPAStandby::instance(), &StateEPAStopping::instance(), 1,
                "RequestEPAStopFromConfirming", SMCOND_TRUE,
                BUILD_ACTION(MFF_LOG_INFO("RequestEPAStopFromConfirming");
                    StateEPA::ActionEPAStandbyToStopping();));

    // actor_cond_add(10, "RoutineTask", SMCOND_TRUE,
    //               BUILD_ACTION(&StateRegionAPA::RoutineTask, this));
    
}

StateEPA& StateEPA::instance() {
    static StateEPA instance{"StateEPA"};
    return instance;
}

void StateEPA::on_enter() {
    MFF_LOG_INFO("Enter EPA");
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_STANDBY));
    MREG_VALMEM_SET(epa_info,epa_to_right,true);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.DirectionRecommended = 0x2;
}

void StateEPA::on_exit() {
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_NOT_READY));
    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,left_edge_type) = 255;
    MREG_VALMEM_GET(epa_info,right_edge_type) = 255;
    MREG_VALMEM_GET(epa_info,center_distance) = 0;
    MREG_VALMEM_SET(epa_info,epa_to_right,true);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.DirectionRecommended = 0x0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts = 1;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0;
    MREG_VALMEM_GET(epa_info, epa_confirming_speed_high) = false;
}

//EpaStandbytoPreactive
CmResult StateEPA::ConditionEpaStandbytoPreactive(){
    //hack for epa test
    // return true;
    if((CM(IsDriverPresent)() || CM(IsDriverBeltOk)()) && 
        (CM(IsGearParkApplied)() || CM(IsAutoHoldActive)()) &&!CM(IsSteeringOverride)() &&
        CM(IsDoorClosed)() && !CM(IsGearIntervened)()){
        return true;
    }
    return false;
}
void StateEPA::ActionEpaStandbytoPreactive(){
    StateEPAPreActive::instance().StartActivation();
}

//EpaPreactivetoActive
CmResult StateEPA::ConditionEpaPreactivetoActive(){
    //hack for epa test
    // return true;
    return StateEPAPreActive::instance().ActivationSuccedded();
}
void StateEPA::ActionEpaPreactivetoActive(){
    MREG_VALMEM_SET(epa_info, epa_active_start_timestamp_ns,MREG_VAL_GET(current_timestamp_ns));
    MREG_VALMEM_SET(epa_info, epa_real_active_timestamp_ns,MREG_VAL_GET(current_timestamp_ns));
    // MREG_VAL_SET(apa_status, "apa_parking_in");
}

//EpaPreactivetoStandby
CmResult StateEPA::ConditionEpaPreactivetoStandby(){
    return StateEPAPreActive::instance().ActivationFailed();
}
void StateEPA::ActionEpaPreactivetoStandby(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_STANDBY));
    EnableIMAutoDrive(false);
}

//EpaActiveToPausing
CmResult StateEPA::ConditionEPAActiveToPausing(){
    //hack for epa test
    // return false;
    if(CM(IsPMAError)() || CM(IsEPASpeedHigh)() || 
       !CM(IsDoorClosed)() || ((CM(IsDriverBraking)() || CM(IsEPAObstacleAhead)()) && 
       MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)) ||
       (!CM(IsDriverPresent)() && !CM(IsDriverBeltOk)())){
        return true;
    }
    return false;
}

void StateEPA::ActionEPAActiveToPausing(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE);
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_PAUSE));
}

//EPAPausingToActive
CmResult StateEPA::ConditionEPAPausingToActive(){
    //hack for epa test
    // return true;
    if((CM(IsDriverPresent)() || CM(IsDriverBeltOk)()) && !CM(IsEPASpeedHigh)() &&
        !CM(IsEPAObstacleAhead)() && CM(IsPMANormal)()){
        return true;
    }
    return false;
}
void StateEPA::ActionEPAPausingToActive(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CONTINUE);
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE));
}

//EPAPausingToStopping
CmResult StateEPA::ConditionEPAPausingToStopping(){
    //hack for epa test
    // return false;
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)() ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || !CM(IsOnHighVoltage)() || CM(IsEPAPauseOvertime)() || CM(IsEPAActiveOvertime)() ||
        CM(IsParkingQuitCmdFromFicm)() || CM(IsEPASteeringOverride)() || CM(IsGearIntervened)() || CM(IsEPASlopeOverLimit)() ||
        !CM(IsIPDStatusOK)() || CM(IsRCTBActivated)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()||
        CM(IsParkingFunctionalSafetyTriggered)() || CM(IsInCampMode)() ||
        !CM(IsEBDOFF)() || !CM(IsMSROFF)() || CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(epa_info, epa_real_active_timestamp_ns)) || 
        !CM(IsIMAutoDriveReady)() || !CM(IsExecutorShakeHandsOK)(FunctionMode::APA) || CM(IsInWadeMode)() || CM(IsInTraceMode)()) {
            return true;
    }
    return false;
}
void StateEPA::ActionEPAPausingToStopping(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    SendStoppingMsg();
    if(CM(IsEPAPauseOvertime)()){
        MFF_LOG_INFO("MFF => EPA: pause overtime!");
        MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
    }else if(CM(IsEPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => EPA: slope over limit!");
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::
                                AIPARKNG_DSP_37_VEHICLE_IS_START));
    }else if (CM(IsEPAPlanningCompleteFailed)()) {
        MFF_LOG_INFO("MFF => EPA: maf planning failure!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_3D_ABNORMAL_ENVIRONMENT__FUNCTION_EXIT));
    }else if(CM(IsEPASteeringOverride)()){
        MFF_LOG_INFO("MFF => EPA: driver steering override!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));
    }else if(CM(IsGearIntervened)()){
        MFF_LOG_INFO("MFF => EPA: driver gear override!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
    }
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_FINISH));
}

//EPAActiveToStopping
CmResult StateEPA::ConditionEPAActiveToStopping(){
    //hack for epa test
    // return false;
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) || !CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)() || 
        CM(IsRCTBActivated)() || !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || !CM(IsOnHighVoltage)()  || CM(IsEPASlopeOverLimit)() ||
        CM(IsEPAPlanningCompleteFailed)() ||
        ((!CM(IsIMAutoDriveReady)() || !CM(IsExecutorShakeHandsOK)(FunctionMode::APA) || CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(epa_info, epa_real_active_timestamp_ns))) &&
         MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)) ||
        CM(IsParkingQuitCmdFromFicm)() || CM(IsEPASteeringOverride)() || CM(IsGearIntervened)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| CM(IsEPAActiveOvertime)() ||
        !CM(IsIPDStatusOK)() || CM(IsEPAActiveDriverbrakeOvertime)() || CM(IsParkingFunctionalSafetyTriggered)() ||
        CM(IsInCampMode)() || !CM(IsEBDOFF)() || !CM(IsMSROFF)() || CM(IsInWadeMode)() || CM(IsInTraceMode)() || CM(IsEPAPlanningOKOvertime)()) {
        return true;
    }
    return false;
}
void StateEPA::ActionEPAActiveToStopping(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    SendStoppingMsg();
    if (CM(IsEPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => EPA: slope over limit!");
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::
                                AIPARKNG_DSP_37_VEHICLE_IS_START));
    }else if (CM(IsEPAPlanningCompleteFailed)()) {
            MFF_LOG_INFO("MFF => EPA: maf planning failure!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_3D_ABNORMAL_ENVIRONMENT__FUNCTION_EXIT));
    }else if(CM(IsEPASteeringOverride)()){
        MFF_LOG_INFO("MFF => EPA: driver steering override!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));
    }else if(CM(IsGearIntervened)()){
        MFF_LOG_INFO("MFF => EPA: driver gear override!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
    }
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_FINISH));
}

CmResult StateEPA::ConditionEpaJudgingtoStandby(){
    uint64_t juding_time_counter = 
        MREG_VAL_GET(current_timestamp_ns) - MREG_VALMEM_GET(epa_info, epa_judging_start_timestamp_ns);
    if ((MREG_VALMEM_GET(epa_info, epa_judging_start_timestamp_ns) > 0) &&
        (((juding_time_counter > 3.0 * SEC_TO_NS) && CM(IsGearParkApplied)())
        || (juding_time_counter > 10.0 * SEC_TO_NS)) && 
        (MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis == 0x1 ||
         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis == 0x3)) {
        return true;
    }
    return false;
}
void StateEPA::ActionEpaJudgingtoStandby(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PULL_OVER);
    uint32_t seq = EnableIMAutoDrive(false);
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_STANDBY));
}

CmResult StateEPA::ConditionEPAActiveToJudging(){
    if(CM(IsEPAPlanningCompleteSucess)() && 
        MREG_VALMEM_GET(epa_info, park_phase) >= static_cast<uint8_t>(LEPAPhase::PLANNING_OK) && (MREG_VAL_GET(enter_parking_in_count) > 2)){
        return true;
    }
    return false;
}
void StateEPA::ActionEPAActiveToJudging(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    MFF_LOG_INFO("EPA complete sucess.");
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_67_AVP_PARKIN_PREACTIVE));
    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x98);   
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_FINISH));
}

CmResult StateEPA::ConditionEPAStandbyToStopping(){
    //hack for epa test
    // return false;
    if (!CM(IsExecutorECUOK)(FunctionMode::APA, true) ||
        !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || !CM(IsOnHighVoltage)() || CM(IsParkingQuitCmdFromFicm)() ||
        !CM(IsIPDStatusOK)()  || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| !CM(IsHDCAPAOFF)() || CM(IsInTraceMode)() || CM(IsEPASlopeOverLimit)() ||
        CM(IsInWadeMode)() || CM(IsEPAStandbyQuitByUser)() || CM(IsInCampMode)() || CM(IsEPAConfirmingSpeedHighExit)()){
        return true;
    }
    return false;
}
void StateEPA::ActionEPAStandbyToStopping(){
    SendStoppingMsg();
    if(CM(IsEPAStandbyQuitByUser)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0);
        MFF_LOG_INFO("EPAStandby exit from User.");
    }else if(CM(IsEPAConfirmingSpeedHighExit)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x18);
        MFF_LOG_INFO("EPAStandby exit because of speed high.");
    }else if (CM(IsEPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => EPA: slope over limit!");
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::
                                AIPARKNG_DSP_37_VEHICLE_IS_START));
    }
    MREG_VALMEM_GET(epa_info, epa_confirming_speed_high) = false;
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_FINISH));
}

void StateEPA::SendStoppingMsg(){
    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x96);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
}

void StateEPA::ActionEPAPreActiveToStopping(){
    SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_FINISH));
    MREG_VALMEM_SET(epa_info, from_preactive_to_stopping, true);
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff
