#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_judging.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAJudging::StateEPAJudging(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "epajudging_condition", SMCOND_TRUE,
                  BUILD_ACTION(MFF_LOG_INFO("StateEPAJudging")));
}

StateEPAJudging& StateEPAJudging::instance() {
    static StateEPAJudging instance{"StateEPAJudging"};
    return instance;
}

void StateEPAJudging::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MREG_VALMEM_SET(epa_info, epa_judging_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = 0;
    MREG_VALMEM_GET(epa_info,left_edge_type) = 255;
    MREG_VALMEM_GET(epa_info,right_edge_type) = 255;
}
void StateEPAJudging::on_exit() {
    MREG_VALMEM_SET(epa_info, epa_judging_start_timestamp_ns, 0);
    MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff