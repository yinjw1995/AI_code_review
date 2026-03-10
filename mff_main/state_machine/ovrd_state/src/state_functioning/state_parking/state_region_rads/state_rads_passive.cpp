
#include "core_mlog_macro.h"
#include "ovrd_state/state_rads_passive.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {

OvrdStateRADSPassive::OvrdStateRADSPassive(const std::string& name): MFF_MCORE::StateRADSPassive(name) {}

void OvrdStateRADSPassive::on_enter() {
    // MREG_VAL_SET(current_state, this);
    MFF_MCORE::StateRADSPassive::on_enter();
    MREG_VAL_GET(rads_info).current_state = this;
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                        0.0);
    MREG_VALMEM_SET(apa_time_counter, rads_stopping_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
}



}  // namespace main
}  // namespace ep33l
}  // namespace mff





