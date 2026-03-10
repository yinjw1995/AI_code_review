#pragma once

#include "state_core/state_rads_stopping.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace MFF_MCORE;
using namespace mff::utils;
class OvrdStateRADSStopping : public MFF_MCORE::StateRADSStopping {
   public:
    OvrdStateRADSStopping(const std::string& name);

    void on_enter() override;
    void on_exit() override;
    CmResult CondExitStopping(SMEventPtrT event, SMTransPtrT trans) override;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff





