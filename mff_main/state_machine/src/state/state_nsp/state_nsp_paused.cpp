#include "core_mlog_macro.h"
#include "state/state_nsp/state_nsp_paused.hpp"
#include "utils_common.h"
#include "core_common_api.h"


namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;
StateNSPPaused::StateNSPPaused(const std::string& name) : MFFState(name) {
    actor_cond_add(3, "Con_NSP_PauseRoutine", SMCOND_TRUE,
                  SM_BUILD_ACTION(&StateNSPPaused::RoutineTask, this));
}

StateNSPPaused& StateNSPPaused::instance() {
    static StateNSPPaused instance{"StateNSPPaused"};
    return instance;
}

// void StateNSPPaused::Init(){
//     actor_cond_add(3, "Con_NSP_PauseRoutine", SMCOND_TRUE,
//                   SM_BUILD_ACTION(&StateNSPPaused::RoutineTask, this));
// }
void StateNSPPaused::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VALMEM_SET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns, 0);
    MREG_VALMEM_SET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns, 0);
    last_pause_sts = 0;
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
}
void StateNSPPaused::on_exit() {
    last_pause_sts = 0;
}
void StateNSPPaused::NSPPauseAction(SMEventPtrT event, SMTransPtrT trans){
    //if vehicle is not arrive to the destination
    if(!CM(IsNSPArrivedToDest)()){
        if(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || !CM(IsDriverBeltOk)()){
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND));
            if (CM(IsDriverBraking)()) {
                    MFF_LOG_INFO("MFF => NSP:: braking!");
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                    static_cast<uint32_t>(
                                        AIParkngWarningMsg::
                                            AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
            }
            else if (!CM(IsDoorClosed)()) {
            MFF_LOG_INFO("MFF => NSP: door is open!");
                MREG_VALMEM_SET(
                        apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
                if (CM(IsBonnetOpen)()) {
                        MREG_VALMEM_SET(
                            apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
                }
                if (CM(IsTrunkOpen)()) {
                        MREG_VALMEM_SET(
                            apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
                }
             }
             else if(!CM(IsDriverBeltOk)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9d);
            }
        }
        else{
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_94_NSP_PAUSED));
            MREG_VALMEM_SET(
                            apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::
                                    AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
            if(CM(IsNSPObstacleAhead)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(
                                    AIParkngWarningMsg::
                                        AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
            }
        }
    }
    else if(CM(IsNSPArrivedToDest)() && CM(IsNSPCompletedWithinTime)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_95_NSP_JUDGING_PAUSE));
        if(MREG_VALMEM_GET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns) == 0){
            MREG_VALMEM_SET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
        }
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9e);
    }

    if(MREG_VALMEM_GET(apa_report, ai_parking_state) != last_pause_sts){
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_94_NSP_PAUSED) ||
        MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND)){
            MREG_VALMEM_SET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
        }
        last_pause_sts = MREG_VALMEM_GET(apa_report, ai_parking_state);
    }

    
}
void StateNSPPaused::CheckGearP(SMEventPtrT event, SMTransPtrT trans){
    if(!CM(IsDoorClosed)() && !CM(IsGearParkApplied)()){
       uint32_t seq =  SendNSPRequestToPlanning(NSPReqCmdEnum::PUASE_WITH_GEAR_P);
       MFF_LOG_IF(ERROR, seq == 0, "MFF==>NSP send PUASE_WITH_GEAR_P fail");
    }
}
void StateNSPPaused::RoutineTask(SMEventPtrT event, SMTransPtrT trans){
    NSPPauseAction(event,trans);   
    CheckGearP(event,trans);   
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff