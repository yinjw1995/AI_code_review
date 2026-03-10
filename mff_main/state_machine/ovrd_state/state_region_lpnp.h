#pragma once

#include "const_define.h"
#include "state_core/state_region_lpnp.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateRegionLPNP : public MFF_MCORE::StateRegionLPNP {
public:
    OvrdStateRegionLPNP(const std::string& id): MFF_MCORE::StateRegionLPNP(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;

    void on_enter();
    void on_exit();
    void ResetSwitchSignal();
    void SendSwitchSignal();
    void ActCruisingActiveToLPNPStandby(SMEventPtrT event, SMTransPtrT trans) override;
    void RoutineTask();
    void ActionBackToSilentMapping(SMEventPtrT event, SMTransPtrT trans);
    void ActionCruisingCompleteToStandby();
    void ActionStateCruisingInWaitingToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionExitMapping();
    void ActionParkingNearbytoRPA();
    void ActLPNPStandbyToCruisingOutWaiting(SMEventPtrT event, SMTransPtrT trans) override;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff