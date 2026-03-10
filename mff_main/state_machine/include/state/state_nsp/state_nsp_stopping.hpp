#pragma once
#include "state_core/core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateNSPStopping : public MFF_MCORE::MFFState {
   public:
    StateNSPStopping(const std::string& name);
    static StateNSPStopping& instance();
    virtual ~StateNSPStopping() = default;

    // virtual void Init();
    void on_enter() override;
    void on_exit() override;
    // bool CondExitNSPStopping();
    void ActExitNSPStopping();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff