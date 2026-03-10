#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_stopping.h"
#include "utils_common.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAStopping::StateEPAStopping(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "epastopping_condition", 
                BUILD_CONDITION(CondExitEPAStopping()),
                BUILD_ACTION(ActExitEPAStopping();));
}

StateEPAStopping& StateEPAStopping::instance() {
    static StateEPAStopping instance{"StateEPAStopping"};
    return instance;
}

void StateEPAStopping::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MREG_VALMEM_SET(epa_info, epa_stopping_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,left_edge_type) = 255;
    MREG_VALMEM_GET(epa_info,right_edge_type) = 255;
}
void StateEPAStopping::on_exit() {
    MREG_VALMEM_GET(epa_info, from_preactive_to_stopping) = false;
}

CmResult StateEPAStopping::CondExitEPAStopping() {
    if(MREG_VALMEM_GET(epa_info, from_preactive_to_stopping)){
        return (MREG_VAL_GET(current_timestamp_ns) > 
                        MREG_VALMEM_GET(epa_info, epa_stopping_start_timestamp_ns) + static_cast<uint64_t>(CFG_GET(enable_autodrive_debounce_ms) * MS_TO_NS));
    }else{
        return ((CM(IsGearParkApplied)() || !CM(IsIMAutoDriveReady)()) && 
                (MREG_VAL_GET(current_timestamp_ns) > 
                        MREG_VALMEM_GET(epa_info, epa_stopping_start_timestamp_ns) + static_cast<uint64_t>(3.0 * SEC_TO_NS)))||
                (MREG_VAL_GET(current_timestamp_ns) > 
                        MREG_VALMEM_GET(epa_info, epa_stopping_start_timestamp_ns) + 
                            static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, parking).max_park_complete_wait_time_sec * SEC_TO_NS));
    }
}

void StateEPAStopping::ActExitEPAStopping() {
    if(MREG_VALMEM_GET(epa_info, from_preactive_to_stopping)){
        MFF_LOG_INFO("[MFF] => EPA: %s: epapreactive stopping exit.", __FUNCTION__);
        TriggerEvent("ExitEPAPreactive");
    }else{
        MFF_LOG_INFO("[MFF] => EPA: %s: epa stopping exit.", __FUNCTION__);
        TriggerEvent("ExitEPA");
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff