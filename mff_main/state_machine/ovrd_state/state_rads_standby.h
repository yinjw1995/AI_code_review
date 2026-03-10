#pragma once

#include "state_core/state_rads_standby.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRADSStandby : public MFF_MCORE::StateRADSStandby {
   public:
    OvrdStateRADSStandby(const std::string& name);
    
    void Init() override;
    void on_enter() override;
    void on_exit() override;


    void RoutineTask();

    bool flag_maskspeed = false;

   protected:

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff


