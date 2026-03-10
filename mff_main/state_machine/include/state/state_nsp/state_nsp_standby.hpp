#pragma once
#include "state_core/core_mff_state.h"
#include "core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateNSPStandby : public MFF_MCORE::MFFState {
   public:
    StateNSPStandby(const std::string& name);
    static StateNSPStandby& instance();
    virtual ~StateNSPStandby() = default;

    // virtual void Init();
    void on_enter() override;
    void on_exit() override;
    protected:
    void NSPStandbyRoutineTask();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff