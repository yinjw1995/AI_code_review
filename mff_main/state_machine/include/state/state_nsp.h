#pragma once

#include "state_core/core_mff_state.h"
#include "state/state_nsp/state_nsp_active.hpp"
#include "state/state_nsp/state_nsp_paused.hpp"
#include "state/state_nsp/state_nsp_preactive.hpp"
#include "state/state_nsp/state_nsp_standby.hpp"
#include "state/state_nsp/state_nsp_stopping.hpp"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;
class StateNSP : public MFF_MCORE::MFFState {
   public:
    StateNSP(const std::string& name);
    static StateNSP& instance();

    virtual ~StateNSP() = default;

    // virtual void Init();
    void on_enter() override;
    void on_exit() override;
    void ActNSPPreactiveToActive();
    void ActNSPPauseToStopping();
    void ActNSPToStopping();
    void ActToNSPPaused();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff