#pragma once

#include "core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAPreActive : public MFF_MCORE::MFFState {
   public:
    static StateEPAPreActive& instance();

    virtual ~StateEPAPreActive() = default;

    void on_enter() override;
    void on_exit() override;

    void StartActivation() {activate_.emit();};
    bool ActivationSuccedded() {
        return process_finished_.load() && activation_ok_.load();
    };
    bool ActivationFailed() {
        return process_finished_.load() && !activation_ok_.load();
    };

   private:
    // don't allow building new objects except itself
    StateEPAPreActive(const std::string& name);

    void ActivateFunction();

    MSignal<> activate_;

    std::atomic<bool> process_finished_;
    std::atomic<bool> activation_ok_;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff