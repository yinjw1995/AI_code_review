#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_active.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAActive::StateEPAActive(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "epaactive_condition", SMCOND_TRUE,
                  BUILD_ACTION(StateEPAActive::RoutingAction();));
}

StateEPAActive& StateEPAActive::instance() {
    static StateEPAActive instance{"StateEPAActive"};
    return instance;
}

void StateEPAActive::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MREG_VALMEM_SET(epa_info, epa_obstacle_exist_start_timestamp_ms,
                                                MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_GET(enter_parking_in_count) = 0;
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
}
void StateEPAActive::on_exit() {
    MREG_VALMEM_SET(epa_info, epa_active_and_driver_braking_timestamp_ns, 0);
    MREG_VALMEM_SET(epa_info,epa_active_and_driver_braking_overtime, false);
    MREG_VAL_GET(enter_parking_in_count) = 0;
}

void StateEPAActive::RoutingAction(){
    if(!CM(IsIMAutoDriveReady)()){
        EnableIMAutoDrive(true);
        MREG_VALMEM_SET(epa_info, epa_real_active_timestamp_ns,MREG_VAL_GET(current_timestamp_ns));
    }
    if (CM(IsEPAPlanningOk)() &&
        MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_STANDBY)) {
        MREG_VALMEM_SET(epa_info, epa_plan_ok_start_timestamp_ns, NOW_NS);
        MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::PLANNING_OK));
    }
    if (MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::PLANNING_OK)) {
        // planning ok
        if (CM(IsDriverBraking)()) {
            if ((MREG_VALMEM_GET(L_controller_info, eps_parking_resp) == 1) ||
                (MREG_VALMEM_GET(L_controller_info, ibs_parking_resp) == 1) ||
                ((NOW_NS - MREG_VALMEM_GET(epa_info, epa_plan_ok_start_timestamp_ns)) >
                 static_cast<uint64_t>(1.0 * SEC_TO_NS))) {
                MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::
                            AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
            }
            if (MREG_VALMEM_GET(epa_info, epa_active_and_driver_braking_timestamp_ns) == 0){
                MREG_VALMEM_SET(epa_info, epa_active_and_driver_braking_timestamp_ns, NOW_NS);
            }else if(NOW_NS - MREG_VALMEM_GET(epa_info, epa_active_and_driver_braking_timestamp_ns) > 60.0 * SEC_TO_NS){
                MREG_VALMEM_SET(epa_info,epa_active_and_driver_braking_overtime, true);
            }
        } else {
            if (CM(IsIMAutoDriveReady)() ||
                ((NOW_NS - MREG_VALMEM_GET(epa_info, epa_plan_ok_start_timestamp_ns)) >
                 static_cast<uint64_t>(1.0 * SEC_TO_NS))) {
                MREG_VALMEM_SET(epa_info, park_phase,
                                    static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE));
            }
        }
    }
    if (MREG_VALMEM_GET(epa_info, park_phase) ==
                static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)) {
            if(MREG_VAL_GET(enter_parking_in_count) < 5)  MREG_VAL_GET(enter_parking_in_count)++;
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_64_PARKOUT_MAP_BUILDING));
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x97);

            // if(MREG_VALMEM_GET(epa_info, epa_obstacle_appear_once)){
            //     MREG_VALMEM_SET(
            //         apa_report, ai_parking_warning, 
            //             static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_2D_POWER_BUTTON_IS_PRESSED_AUTO_PARKING_CANCEL));
            //     MFF_LOG_INFO("EPA:Obstacle appear.");
                    
            // }
    }


}
}  // namespace main
}  // namespace ep33l
}  // namespace mff