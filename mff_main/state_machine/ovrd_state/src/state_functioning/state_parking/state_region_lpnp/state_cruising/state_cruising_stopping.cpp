#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_stopping.h"
#include "utils/common_api.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingStopping::Init() {
    MFF_MCORE::StateCruisingStopping::Init();
    actor_cond_add(100, "ExitCruisingStopping_directly",
                   BUILD_CONDITION((MREG_VAL_GET(current_timestamp_ns) > cruising_stopping_start_time_ + 0.2 * SEC_TO_NS) && 
                                   (CM(IsAutoDriveReady)() || CM(IsControlRunningOk)()|| CM(IsVehicleServiceRunningOk)()) && 
                                    MREG_VALMEM_GET(lpnp_report, directly_quit_cuising)),
                   BUILD_ACTION(EnableAutoDrive(false);
                                MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);));
}

void OvrdStateCruisingStopping::on_enter(){
    MFF_MCORE::StateCruisingStopping::on_enter();
}

void OvrdStateCruisingStopping::on_exit(){
    MFF_MCORE::StateCruisingStopping::on_exit();
}

CmResult OvrdStateCruisingStopping::CondExitCruisingStopping(SMEventPtrT event, SMTransPtrT trans)  {
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    const auto kCruiseAbnormalExitTime = config.max_lpnp_cruise_abnormal_exit_time;

    return (MREG_VAL_GET(current_timestamp_ns) >
             cruising_stopping_start_time_ +
                 static_cast<uint64_t>(config.min_park_disable_wait_time_sec * SEC_TO_NS)) &&
            (CM(IsPNPPlanningStoppingCompleteOk)() || !CM(IsAutoDriveReady)() ||
            (MREG_VAL_GET(current_timestamp_ns) >
             cruising_stopping_start_time_ +
                 static_cast<uint64_t>(kCruiseAbnormalExitTime * SEC_TO_NS)) ||
            MREG_VALMEM_GET(lpnp_report, directly_quit_cuising));                                    
}

void OvrdStateCruisingStopping::ActExitCruisingStopping(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(lpnp_report, directly_quit_cuising, false);
    MFF_MCORE::StateCruisingStopping::ActExitCruisingStopping(event, trans);
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff