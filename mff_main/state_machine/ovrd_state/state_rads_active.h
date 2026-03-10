#pragma once

#include "state_core/state_rads_active.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRADSActive : public MFF_MCORE::StateRADSActive {
   public:
    OvrdStateRADSActive(const std::string& name);

    void Init() override;
    void on_enter() override;
    void on_exit() override;

    void RoutineTask();

   protected:

    bool is_brake_released_before_ = false;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff



