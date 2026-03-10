#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_pausing.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAPausing::StateEPAPausing(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "epapausing_condition", SMCOND_TRUE,
                  BUILD_ACTION(StateEPAPausing::PausedAction();));
}

StateEPAPausing& StateEPAPausing::instance() {
    static StateEPAPausing instance{"StateEPAPausing"};
    return instance;
}

void StateEPAPausing::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MREG_VALMEM_SET(epa_info, epa_pause_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
    MREG_VALMEM_SET(epa_info, pre_epa_pausing_state, 0);
    if (CM(IsEPAObstacleAhead)()) {
        obstacle_warning_time_ns = MREG_VAL_GET(current_timestamp_ns);
    }
    epa_need_to_set_gear_p = false;
    if(!(CM(IsDriverPresent)() || CM(IsDriverBeltOk)())){
        MFF_LOG_INFO("MFF => EPA: driver is absent!");
        MREG_VALMEM_SET(epa_info, is_driver_absent, true); 
    }
}
void StateEPAPausing::on_exit() {
    uint64_t obstacle_warning_time_ns = 0;
    epa_need_to_set_gear_p = false;
}

void StateEPAPausing::PausedAction(){
    if(!CM(IsDoorClosed)() || CM(IsDriverBraking)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_71_ULTRAFAST_MAPPING_PHASE_2));
        if (CM(IsDriverBraking)()) {
                MFF_LOG_INFO("MFF => EPA: braking!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(
                                    AIParkngWarningMsg::
                                        AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
        } else if (!CM(IsDoorClosed)()) {
            MFF_LOG_INFO("MFF => EPA: door is open!");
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
    }else{
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_70_ULTRAFAST_MAPPING_PHASE_1));

        if (CM(IsVehicleStationary)()) {
                MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::
                            AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
        }

        uint64_t current_warning_time_ns =
            MREG_VAL_GET(current_timestamp_ns) - obstacle_warning_time_ns;
        if (CM(IsHorizontalDistanceExit)() && CM(IsEPAObstacleAhead)()) {
            if (current_warning_time_ns >
                static_cast<uint64_t>(
                    CFG_GET(parking.max_obstacle_warning_time_sec) *
                    SEC_TO_NS)) {
                obstacle_warning_time_ns = MREG_VAL_GET(current_timestamp_ns);
                current_warning_time_ns = 0;
            }
        }

        if (obstacle_warning_time_ns > 0 &&
            current_warning_time_ns <=
                static_cast<uint64_t>(
                    CFG_GET(parking.max_obstacle_warning_time_sec) *
                    SEC_TO_NS)) {
            MFF_LOG_INFO("MFF => EPA: There is obstacle!");
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::
                                    AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
        }

        if(MREG_VALMEM_GET(epa_info, is_driver_absent)){
                MFF_LOG_INFO("MFF => EPA: driver is absent!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 
                            static_cast<uint32_t>(
                                    AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
        }
    }
    if (!CM(IsDoorClosed)()) {
        if (!epa_need_to_set_gear_p) {
            // set cmd to set the Gear P
            // Planning has cache for gear-p cmd and pause cmd
            // If planning receives the gear-p first, it will set gear-p 
            // after receiving the pause cmd 
            // If planning receives both cmds at almost the same time, it will also set
            // gear-p in pause state
            SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P);
            epa_need_to_set_gear_p = true;
        } else if (!CM(IsGearParkApplied)() && epa_need_to_set_gear_p) {
            // add extra gear-p cmd
            SendEPARequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P);
        }
    } else {
        epa_need_to_set_gear_p = false;
    }

    if((CM(IsDriverPresent)() || CM(IsDriverBeltOk)())){
        MREG_VALMEM_SET(epa_info, is_driver_absent, false); 
    }

    if(MREG_VALMEM_GET(apa_report, ai_parking_state) !=  MREG_VALMEM_GET(epa_info, pre_epa_pausing_state)){
        MREG_VALMEM_SET(epa_info, epa_pause_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
        MFF_LOG_INFO("ai_parking_state in pausing changed. record timestamp.");
    }
    MREG_VALMEM_GET(epa_info, pre_epa_pausing_state) = MREG_VALMEM_GET(apa_report, ai_parking_state);
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff