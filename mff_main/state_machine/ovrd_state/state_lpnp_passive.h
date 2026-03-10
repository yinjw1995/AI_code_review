#pragma once

#include "const_define.h"
#include "state_core/state_lpnp_passive.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateLPNPPassive : public MFF_MCORE::StateLPNPPassive {
public:
    OvrdStateLPNPPassive(const std::string& id): MFF_MCORE::StateLPNPPassive(id){}

    void Init() override;
    CmResult ConditionEnterLPNP(SMEventPtrT event, SMTransPtrT trans) override;
    void on_enter() override;
    void on_exit() override;

    void ActionEnterLPNP(SMEventPtrT event, SMTransPtrT trans) override;
protected:
    void ActionEnterLpnpStandby() override;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff