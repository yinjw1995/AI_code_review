#pragma once

#include "core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAPausing : public MFF_MCORE::MFFState {
   public:
    static StateEPAPausing& instance();

    virtual ~StateEPAPausing() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPAPausing(const std::string& name);

    void PausedAction();
    uint64_t obstacle_warning_time_ns = 0;
    bool epa_need_to_set_gear_p = false;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff