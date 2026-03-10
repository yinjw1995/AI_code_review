#pragma once

#include "core_common_macro.h"
#include "state_core/state_region_rads.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRegionRADS : public MFF_MCORE::StateRegionRADS {
   public:
    OvrdStateRegionRADS(const std::string& name);

    void Init() override;
    
    void on_exit() override;
    void on_enter() override;

    void RoutineTask();

    void UpdataHMIForRads(SMEventPtrT event, SMTransPtrT trans);

    void ActionStandbyToPassive(SMEventPtrT event, SMTransPtrT trans);
    void ActionPreActiveToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionActiveToStopping(SMEventPtrT event, SMTransPtrT trans);
    void ActionPreActiveToStopping(SMEventPtrT event, SMTransPtrT trans);
    void ActionStandbyToStopping(SMEventPtrT event, SMTransPtrT trans);
    void ActionActiveToPaused(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionPausedToStopping(SMEventPtrT event, SMTransPtrT trans);
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff



