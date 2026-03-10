#pragma once
#include "state_core/core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateNSPPreActive : public MFF_MCORE::MFFState {
   public:
    StateNSPPreActive(const std::string& name);
    static StateNSPPreActive& instance();
    virtual ~StateNSPPreActive() = default;

    // virtual void Init() ;
    void on_enter() override;
    void on_exit() override;
    virtual void ActivateFunction();
    virtual void StartActivation() { activate_.emit(); }
    bool ActivationSucceeded() { return process_finished_ && activation_ok_; }
    bool ActivationFailed() { return process_finished_ && !activation_ok_; }

   protected:
    ::mff::utils::MSignal<> activate_;
    std::atomic<bool> process_finished_;
    std::atomic<bool> activation_ok_;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff