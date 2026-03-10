#pragma once

#include "state_core/state_mpilot.h"
#include "const_define.h"

#include "utils/core_factory.h"
namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMPilotRegion : public MFF_MCORE::StateMPilotRegion {
   public:
    OvrdStateMPilotRegion(const std::string& name);
    void Init() override;
    virtual ~OvrdStateMPilotRegion() = default;
};

class OvrdStateMPilot : public MFF_MCORE::StateMPilot {
   public:
    OvrdStateMPilot(const std::string& name);
    void Init();
    void on_enter();
    void on_exit();
    virtual ~OvrdStateMPilot() = default;

   protected:
    // void SetL2HighestFuncLevel();
    void RoutineTask();
    void ProcessUNPMapOdd(){};
    void SetMPilotQuitReason();
    void SetStandbyTargetState(bool is_resume);
    void SetHMIDisplayInMPilot();
    void SetFucScope();
    void SetCurrentFuncLevel();
    void SetFollowCarState();
    bool IsUNPOvertakingLaneChangeInhibit();
    CmResult IsUNPAutoLaneChangeInhibit() override;
    CmResult IsUNPNaviLaneChangeInhibit() override;
    CmResult IsHNPAutoLaneChangeInhibit();
    CmResult IsHNPNaviLaneChangeInhibit();
    void CalculateCruiseTimeDistance(bool Increase);
    void SetCruiseDisAndSpeedToCan();
    void AbnormalDownGradeDecSpeed(SMEventPtrT event, SMTransPtrT trans);

    void ActionUNPToHDMAPHNP(SMEventPtrT event, SMTransPtrT trans);
    void ActionUNPToDDLDHNP(SMEventPtrT event, SMTransPtrT trans);
    void ActionHNPToHDMAPUNP(SMEventPtrT event, SMTransPtrT trans);
    void ActionHNPToDDLDUNP(SMEventPtrT event, SMTransPtrT trans);

    void ActionPreactiveToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionACCToCP(SMEventPtrT event, SMTransPtrT trans);
    void ActionACCToHNP(SMEventPtrT event, SMTransPtrT trans);
    void ActionHNPToACC(SMEventPtrT event, SMTransPtrT trans);
    void ActionACCToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionCPToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionHNPToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionQuitRequest(SMEventPtrT event, SMTransPtrT trans);
    void ActionBrakeOverride(SMEventPtrT event, SMTransPtrT trans);
    void ActionCollisionHappened(SMEventPtrT event, SMTransPtrT trans);
    void ActionNanOverTimes(SMEventPtrT event, SMTransPtrT trans);
    void ActionCPToForbidden(SMEventPtrT event, SMTransPtrT trans);
    void ActionUNPToForbidden(SMEventPtrT event, SMTransPtrT trans);
    void ActionACCToUNP(SMEventPtrT event, SMTransPtrT trans);
    void ActionHNPToCP(SMEventPtrT event, SMTransPtrT trans);
    void ActionUNPToACC(SMEventPtrT event, SMTransPtrT trans);
    void ActionUNPToCP(SMEventPtrT event, SMTransPtrT trans);
    void ActionUNPToStandby(SMEventPtrT event, SMTransPtrT trans);
    void ActionMrmToForbidden(SMEventPtrT event, SMTransPtrT trans);
    void ActionPreactiveToCPActive();
    std::atomic<bool> trigger_from_function_mode_control_{false};
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff

