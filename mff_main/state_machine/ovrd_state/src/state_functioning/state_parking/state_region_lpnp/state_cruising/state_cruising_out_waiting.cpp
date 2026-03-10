#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_out_waiting.h"
#include "utils/common_api.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingOutWaiting::Init() {
    MFF_MCORE::StateCruisingOutWaiting::Init();
}

void OvrdStateCruisingOutWaiting::on_enter(){
    MFF_MCORE::StateCruisingOutWaiting::on_enter();
}

void OvrdStateCruisingOutWaiting::on_exit(){
    MFF_MCORE::StateCruisingOutWaiting::on_exit();
}

void OvrdStateCruisingOutWaiting::ActWaitParkingOutDirection(){
    const auto kMaxWaitParkingOutDirectionTime =
        CFG_GET(parking)
            .pnp.lpnp_out.parking_out
            .max_wait_planning_parking_out_direction_time;
    if (MREG_VAL_GET(current_timestamp) >  mff::utils::ns(wait_parking_out_direction_start_time_) + 
                                          kMaxWaitParkingOutDirectionTime) {
        MFF_LOG_INFO(
            "[MFF] => LPNP_OUT %s: wait parking out direction time out",
            __FUNCTION__);

        TriggerEvent(MFF_MCORE::EVT_QuitCruisingOutWaiting);
    } else {
        MFF_LOG_INFO("[MFF] => LPNP_OUT %s: wait parking out direction %d",
            __FUNCTION__,
            MREG_VALMEM_GET(cp_apa_planning_info,
                            available_park_out_direction));

        if (MREG_VALMEM_GET(cp_apa_planning_info,
                            available_park_out_direction) &
            static_cast<uint32_t>(maf_system_manager::ParkingDirectionType::
                PERPENDICULAR_FRONT_RIGHT_OUT)) {
            wait_parking_out_direction_ = false;

            MREG_VAL_GET(chosen_parking_out_direction) =
                static_cast<uint32_t>(maf_system_manager::ParkingDirectionType::
                    PERPENDICULAR_FRONT_RIGHT_OUT);
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingOut);
        }
    }
}



}  // namespace main
}  // namespace ep33l
}  // namespace mff