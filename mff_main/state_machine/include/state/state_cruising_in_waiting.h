#pragma once

#include "state_core/core_mff_state.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateCruisingInWaiting : public MFF_MCORE::MFFState {
   public:
    static StateCruisingInWaiting& instance();

    virtual ~StateCruisingInWaiting() = default;

    void on_enter() override;
    void on_exit() override;

    // declare condition here ...
    bool CondWaitParkingOutDirection();
    //judge WaitParkingOutDirectionTimedOut
    bool isWaitParkingOutDirectionTimedOut();

    // declare action here ...
    void ActWaitParkingOutDirection();

    // choose parking out direction
    uint32_t LpnpChooseParkingOutDirection();

   private:
    StateCruisingInWaiting(const std::string& name);
    bool wait_parking_out_direction_{true};
    mff::utils::Duration wait_parking_out_direction_start_time_ = mff::utils::ns(0);
    bool has_executed_lpnp_park_out_direction_{false};
    uint32_t lpnp_park_out_direction_{maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_RIGHT_OUT};

    bool ConditionPreventBug();
    void ActionPreventBug();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff