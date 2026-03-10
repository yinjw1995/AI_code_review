#pragma once

#include "core_mff_state.h"

#include "state/state_epa/state_epa_standby.h"
#include "state/state_epa/state_epa_active.h"
#include "state/state_epa/state_epa_pausing.h"
#include "state/state_epa/state_epa_stopping.h"
#include "state/state_epa/state_epa_preactive.h"
#include "state/state_epa/state_epa_judging.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPA : public MFF_MCORE::MFFState {
   public:
    static StateEPA& instance();

    virtual ~StateEPA() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPA(const std::string& name);


    CmResult ConditionEpaStandbytoPreactive();
    void ActionEpaStandbytoPreactive();

    CmResult ConditionEpaPreactivetoActive();
    void ActionEpaPreactivetoActive();

    CmResult ConditionEpaPreactivetoStandby();
    void ActionEpaPreactivetoStandby();

    CmResult ConditionEPAActiveToPausing();
    void ActionEPAActiveToPausing();

    CmResult ConditionEPAPausingToActive();
    void ActionEPAPausingToActive();

    CmResult ConditionEPAPausingToStopping();
    void ActionEPAPausingToStopping();

    CmResult ConditionEPAActiveToStopping();
    void ActionEPAActiveToStopping();

    CmResult ConditionEpaJudgingtoStandby();
    void ActionEpaJudgingtoStandby();

    CmResult ConditionEPAActiveToJudging();
    void ActionEPAActiveToJudging();

    CmResult ConditionEPAStandbyToStopping();
    void ActionEPAStandbyToStopping();

    void RoutineTask();

    void SendStoppingMsg();

    void ActionEPAPreActiveToStopping();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff