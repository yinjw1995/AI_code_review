#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_in.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingIn::Init() {
    MFF_MCORE::StateCruisingIn::Init();
}

void OvrdStateCruisingIn::on_exit(){
    MFF_MCORE::StateCruisingIn::on_exit();
}

void OvrdStateCruisingIn::on_enter() {
    MFF_MCORE::StateCruisingIn::on_enter();
    MREG_VAL_GET(pnp_planning_info).accumlation_distance_history = MREG_VAL_GET(pnp_planning_info).accumlation_distance;
    MREG_VAL_GET(pnp_planning_info).avoid_vru_num_history = MREG_VAL_GET(pnp_planning_info).avoid_vru_num;
    MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num_history = MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num;
    MREG_VAL_GET(pnp_planning_info).passed_turns_num_history = MREG_VAL_GET(pnp_planning_info).passed_turns_num;
    MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num_history = MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num;
    MREG_VAL_GET(pnp_planning_info).passed_slopes_num_history = MREG_VAL_GET(pnp_planning_info).passed_slopes_num;
    MFF_LOG_INFO("accumlation_distance_history:%f,avoid_vru_num_history:%d,avoid_vehicle_num_history:%d,passed_turns_num_history:%d,passed_speed_bumps_num_history:%d,passed_slopes_num_history:%d",
    MREG_VAL_GET(pnp_planning_info).accumlation_distance_history,
    MREG_VAL_GET(pnp_planning_info).avoid_vru_num_history,
    MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num_history,
    MREG_VAL_GET(pnp_planning_info).passed_turns_num_history,
    MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num_history,
    MREG_VAL_GET(pnp_planning_info).passed_slopes_num_history);
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff