#pragma once

#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingPausedDefault: public MFF_MCORE::MFFState {
public:

    OvrdStateAPAParkingPausedDefault(const std::string& name) : MFF_MCORE::MFFState(name) {}
    virtual ~OvrdStateAPAParkingPausedDefault() = default;

    void Init() override{
        
    }

    void on_enter() {
        MREG_VAL_SET(current_apa_state, this);
    }

    void on_exit() {}

    static OvrdStateAPAParkingPausedDefault& instance(){
        static OvrdStateAPAParkingPausedDefault instance{"StateAPAParkingPausedDefault"};
        return instance;
    }

protected:
};

}  // namespace main
}  // namespace core
}  // namespace mff
