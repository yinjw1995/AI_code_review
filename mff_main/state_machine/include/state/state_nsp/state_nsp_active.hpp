#pragma once
#include "state_core/core_mff_state.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateNSPActive : public MFF_MCORE::MFFState {
   public:
    StateNSPActive(const std::string& name);
    static StateNSPActive& instance();
    virtual ~StateNSPActive() = default;

    // virtual void Init();
    void on_enter() override;
    void on_exit() override;
    void RoutineTask();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff