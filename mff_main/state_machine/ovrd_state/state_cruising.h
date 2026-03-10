#pragma once

#include "const_define.h"
#include "state_core/state_cruising.h"
#include "utils/core_factory.h"
#include "state/state_cruising_in_waiting.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruising : public MFF_MCORE::StateCruising {
public:
    OvrdStateCruising(const std::string& id): MFF_MCORE::StateCruising(id){}
    void Init() override;
    void on_enter() override;
    void on_exit() override;


protected:
    void ActCruisingInToCruisingComplete(SMEventPtrT event, SMTransPtrT trans) override;
    void ActCruisingPreActiveToCruisingIn(SMEventPtrT event, SMTransPtrT trans) override;
    void ActTransToCruisingStopping(SMEventPtrT event, SMTransPtrT trans) override;

    void ActCruisingActiveToStoppingDirectly(SMEventPtrT event, SMTransPtrT trans);
    void AdpSendLPNPCruisingStopRequest(SMEventPtrT event, SMTransPtrT trans);
    void ActRequestCruisingInFromParkingOut();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff