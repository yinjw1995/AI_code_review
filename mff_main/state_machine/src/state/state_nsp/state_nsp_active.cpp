#include "core_mlog_macro.h"
#include "state/state_nsp/state_nsp_active.hpp"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateNSPActive::StateNSPActive(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "NSP_ACTIVE_Condition", SMCOND_TRUE,
                  BUILD_ACTION(RoutineTask();));
}

StateNSPActive& StateNSPActive::instance() {
    static StateNSPActive instance{"StateNSPActive"};
    return instance;
}

void StateNSPActive::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VALMEM_SET(apa_time_counter, nsp_active_standstill_start_timestamp_ns, 0);
    MREG_VALMEM_SET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns, 0);
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
}
void StateNSPActive::on_exit() {
}

void StateNSPActive::RoutineTask(){
        if(!CM(IsAutoDriveReady)()){
            EnableAutoDrive(true);
        }
        if(CM(IsDriverBraking)()){
            if(!CM(IsNSPArrivedToDest)() && MREG_VAL_GET(nsp_planning_is_ok_with_brake)){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x25);
            }
        } else{
            if(CM(IsAutoDriveReady)()){
                MREG_VAL_SET(nsp_planning_is_ok_with_brake, false);
            }
        }
        if(!MREG_VAL_GET(nsp_planning_is_ok_with_brake)){
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_93_NSP_ACTIVATED));
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9c);
            
            if(CM(IsNSPArrivedToDest)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9e);
            }
            
            if(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 0.1){
                if(MREG_VALMEM_GET(apa_time_counter, nsp_active_standstill_start_timestamp_ns) == 0){
                       MREG_VALMEM_SET(apa_time_counter, nsp_active_standstill_start_timestamp_ns, 
                                                        MREG_VAL_GET(current_timestamp_ns));
                }
            }else{
                MREG_VALMEM_SET(apa_time_counter, nsp_active_standstill_start_timestamp_ns, 0);
            }
        }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff