#pragma once

#include "state_core/state_rads_preactive.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRADSPreActive : public MFF_MCORE::StateRADSPreActive {
   public:
    OvrdStateRADSPreActive(const std::string& name);
    
    void Init() override;
    void on_enter() override;
    
    void on_exit() override;

protected:
    void ActivateFunction() override;

//     void StartActivation() {activate_.emit();};


//    protected:
//     ::mff::utils::MSignal<> activate_;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff


