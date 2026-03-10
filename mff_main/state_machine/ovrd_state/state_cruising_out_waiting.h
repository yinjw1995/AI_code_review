#pragma once

#include "const_define.h"
#include "state_core/state_cruising_out_waiting.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingOutWaiting : public MFF_MCORE::StateCruisingOutWaiting {
public:
    OvrdStateCruisingOutWaiting(const std::string& id): MFF_MCORE::StateCruisingOutWaiting(id){}

    void Init() override;
    void on_exit() override;
    void on_enter() override;

    void ActWaitParkingOutDirection() override;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff