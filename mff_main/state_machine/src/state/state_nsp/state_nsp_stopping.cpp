#include "core_mlog_macro.h"
#include "state/state_nsp/state_nsp_stopping.hpp"
#include "utils_common.h"
#include "core_utils_common.hpp"


namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateNSPStopping::StateNSPStopping(const std::string& name) : MFFState(name) {
    actor_cond_add(3, "CON_ExitNSPStopping",
                    SMCOND_TRUE,
                    BUILD_ACTION(StateNSPStopping::ActExitNSPStopping();));
}

StateNSPStopping& StateNSPStopping::instance() {
    static StateNSPStopping instance{"StateNSPStopping"};
    return instance;
}
// void StateNSPStopping::Init(){
//     actor_cond_add(3, "CON_ExitNSPStopping",
//                     SMCOND_TRUE,
//                     BUILD_ACTION(StateNSPStopping::ActExitNSPStopping();));
// }
void StateNSPStopping::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VALMEM_SET(apa_time_counter, nsp_stopping_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
}
void StateNSPStopping::on_exit() {
    MREG_VAL_SET(nsp_quit_from_confirm_flag, false);
    ResetAiparkingState();
    MREG_VALMEM_SET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns, 0);
    MREG_VALMEM_SET(apa_time_counter, nsp_complete_start_timestamp_ns, 0);
}

// bool StateNSPStopping::CondExitNSPStopping(){
//     const auto& config = MREG_VALMEM_GET(mff_config, parking);
//     if((!CM(IsAutoDriveReady)() || (MREG_VAL_GET(current_timestamp_ns) >
//                   MREG_VALMEM_GET(apa_time_counter, nsp_stopping_start_timestamp_ns) +
//               static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS)) ||
//               (CM(IsPNPPlanningCompleteOk)() && !CM(IsNSPCompletedWithinTime)())) && (
//                 CM(IsLSysManagerInStandby)() || CM(IsLSysManagerInOff)()
//               )){
//                 MFF_LOG_INFO("EXIT nsp stopping!!");
//                 return true;
//               }
//     else{
//         return false;
//     }
// }

void StateNSPStopping::ActExitNSPStopping(){
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    if(MREG_VAL_GET(nsp_quit_from_confirm_flag)){
        if(NOW_NS > MREG_VALMEM_GET(apa_time_counter, nsp_stopping_start_timestamp_ns) + 3 * SEC_TO_NS){
            MFF_LOG_INFO("EXIT nsp stopping from nsp confirm, wait for 3 sec!!");
            TriggerEvent("EVT_QuitNSPStopping");
        }
    }else if(!CM(IsAutoDriveReady)() || CM(IsPNPPlanningStop)() ||
            (MREG_VAL_GET(current_timestamp_ns) >
                MREG_VALMEM_GET(apa_time_counter, nsp_stopping_start_timestamp_ns) +
            static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS))){
            MFF_LOG_INFO("EXIT nsp stopping!!");
            TriggerEvent("EVT_QuitNSPStopping");
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff