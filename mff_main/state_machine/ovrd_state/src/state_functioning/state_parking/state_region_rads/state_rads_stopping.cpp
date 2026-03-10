
#include "core_mlog_macro.h"
#include "ovrd_state/state_rads_stopping.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {

OvrdStateRADSStopping::OvrdStateRADSStopping(const std::string& name): MFF_MCORE::StateRADSStopping(name) {}

void OvrdStateRADSStopping::on_enter() {
    // MREG_VAL_SET(current_state, this);
    MFF_MCORE::StateRADSStopping::on_enter();
    MREG_VAL_GET(rads_info).current_state = this;
    
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                        0.0);
    MREG_VALMEM_SET(apa_time_counter, rads_stopping_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    MREG_VAL_GET(epa_enter_rads_scanning) = false;
}

void OvrdStateRADSStopping::on_exit(){
    MFF_MCORE::StateRADSStopping::on_exit();
    if(MREG_VAL_GET(stopping_triggerby_epa_flag)){
        TriggerEvent("RequestEPA");
    }  
    
    MREG_VAL_GET(rads_info).previous_state = this;
    ResetAiparkingState();
    if(CM(IsLpnpParkingModeMapping)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
    }
    MFF_LOG_INFO("Exit rads stopping.");
}

CmResult OvrdStateRADSStopping::CondExitStopping(SMEventPtrT event, SMTransPtrT trans) {
    const auto& config = CFG_GET(parking);
    if(!MREG_VAL_GET(stopping_triggerby_epa_flag) && !MREG_VAL_GET(stopping_triggerby_rads_enable_flag)){
        return (((!CM(IsAutoDriveReady)() || CM(IsPNPPlanningStop)()) &&
            (MREG_VAL_GET(current_timestamp_ns) >
                  MREG_VALMEM_GET(apa_time_counter, rads_stopping_start_timestamp_ns) +
              static_cast<uint64_t>(config. min_park_disable_wait_time_sec* SEC_TO_NS))) ||
             (MREG_VAL_GET(current_timestamp_ns) >
                  MREG_VALMEM_GET(apa_time_counter, rads_stopping_start_timestamp_ns) +
              static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS)));
    }
    else{
        return (!CM(IsAutoDriveReady)() || CM(IsPNPPlanningStop)() ||
            (MREG_VAL_GET(current_timestamp_ns) >
                MREG_VALMEM_GET(apa_time_counter, rads_stopping_start_timestamp_ns) +
            static_cast<uint64_t>(CFG_GET(enable_autodrive_debounce_ms) * MS_TO_NS)));
    }
                                        
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff





