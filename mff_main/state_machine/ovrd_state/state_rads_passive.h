#pragma once

#include "state_core/state_rads_passive.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRADSPassive : public MFF_MCORE::StateRADSPassive {
   public:
    OvrdStateRADSPassive(const std::string& name);

    void on_enter() override;


};

}  // namespace main
}  // namespace ep33l
}  // namespace mff





