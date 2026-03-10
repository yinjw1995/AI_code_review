#pragma once
#include "state_core/core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateNSPPaused : public MFF_MCORE::MFFState {
   public:
    StateNSPPaused(const std::string& name);
    static StateNSPPaused& instance();
    virtual ~StateNSPPaused() = default;

    // virtual void Init() ;
    void on_enter() override;
    void on_exit() override;
    void RoutineTask(SMEventPtrT event, SMTransPtrT trans);
    void NSPPauseAction(SMEventPtrT event, SMTransPtrT trans);
    void CheckGearP(SMEventPtrT event, SMTransPtrT trans);
    private:
    uint8_t last_pause_sts = 0;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff