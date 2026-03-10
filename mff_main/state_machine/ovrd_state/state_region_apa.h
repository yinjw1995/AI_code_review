#pragma once

#include "const_define.h"
#include "state_core/state_region_apa.h"
#include "utils/core_factory.h"
#include "utils_common.h"
#include "state/state_epa.h"


namespace mff {
namespace ep33l {
namespace main {

class OvrdStateRegionAPA : public MFF_MCORE::StateRegionAPA {
public:
    OvrdStateRegionAPA(const std::string& name) : MFF_MCORE::StateRegionAPA(name) {}
    virtual ~OvrdStateRegionAPA() = default;
    void Init() override;
    void on_enter() override;
    void on_exit() override;
protected:

    void ActAPAStandbyToSearchingIn(SMEventPtrT event, SMTransPtrT trans);
    void ActAPAStandbyToSearchingOut(SMEventPtrT event, SMTransPtrT trans);
    void ActPreactiveToSearchingIn(SMEventPtrT event, SMTransPtrT trans);
    void ActPreActiveToParkingIn(SMEventPtrT event, SMTransPtrT trans);
    void ActToParkingPaused(SMEventPtrT event, SMTransPtrT trans);
    void ActResumeStraightInOut(SMEventPtrT event, SMTransPtrT trans);
    void ActParkingToStopping(SMEventPtrT event, SMTransPtrT trans);
    void ActSearchingInToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActSearchingOutToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActSearchingCancelToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActAVPConfirmToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActPreactiveToSearchingOut(SMEventPtrT event, SMTransPtrT trans);
    void ActAPAPreactiveToStopping(SMEventPtrT event, SMTransPtrT trans);

    void RoutineTask(SMEventPtrT event, SMTransPtrT trans);
    void PubParkingInfo(SMEventPtrT event, SMTransPtrT trans) {};
    CmResult ConditionEnterEpa();
    CmResult ConditionEpaJudgingtoAPAStandby();
    void ActionEpaJudgingtoAPAStandby();

    void UpdataHMIForApa(SMEventPtrT event, SMTransPtrT trans);
    void UpdataHMIForStraightInOut(SMEventPtrT event, SMTransPtrT trans);

    void ActPreActiveToParkingOut(SMEventPtrT event, SMTransPtrT trans);
    void ActParkingOutToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActParkingPausedToParkingIn(SMEventPtrT event, SMTransPtrT trans);
    void ActAPAStandbyToParkInPreactive(SMEventPtrT event, SMTransPtrT trans);
    void ActParkingTakeOverToStopping(SMEventPtrT event, SMTransPtrT trans);
    bool ConditionEnterScanningRADS();
    void ActParkingOutToCruisingIn(SMEventPtrT event, SMTransPtrT trans);
    bool ConditionResetDisable();

    void ActNSPStoppingToStandby();
    void ActNSPStandbyToStandby();
    void ActionResetDisable();
    //lite avp related
    void ActLiteAVPRrequestParkingin(SMEventPtrT event, SMTransPtrT trans);
    void SendAPAStopRequest();
};


}  // namespace main
}  // namespace ep33l
}  // namespace mff