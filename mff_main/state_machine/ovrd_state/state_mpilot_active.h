#pragma once

#include "state_core/state_mpilot_active.h"
#include "const_define.h"
#include "utils_common.h"
#include "state_core/core_mff_state.h"
namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMPilotActive : public MFF_MCORE::StateMPilotActive {
   public:
    OvrdStateMPilotActive(const std::string& name) : MFF_MCORE::StateMPilotActive(name) {}
    void Init() override;
    virtual ~OvrdStateMPilotActive() = default;
};

class OvrdStateMPilotFunctionActive : public MFF_MCORE::StateMPilotFunctionActive {
   public:
    OvrdStateMPilotFunctionActive(const std::string& name) : MFF_MCORE::StateMPilotFunctionActive(name) {
        force_stop_cmd_in_process_ = false;
        force_stop_cmd_executed_ = false;
    };
        

    /// @brief 生成子节点，加跳转功能
    void Init();

    void SetUpgradeWarning();

    void RoutineTask();

    void SetHMIDisplayInfo();

    void Calculate2V1RErrorWarning();

    void CalculateHDCErrorWarning();

    void CalculateLaneBoundaryArraryMissingWarning();

    void Calculate7V4RErrorWarning();

    void CalculateDriverBeltWarning();

    void CalculateDownGradeTime();

    void on_enter();

    void on_exit();

    void LeftIndicatorLongTriggerAction();

    void RightIndicatorLongTriggerAction();

    void LeftIndicatorShortTriggerAction();

    void RightIndicatorShortTriggerAction();

    void UNPLeftIndicatorShortTriggerAction() override;

    CmResult CheckIsReadyLaneChange() override;

    void UNPRightIndicatorShortTriggerAction() override;

    void UNPLeftIndicatorLongTriggerAction() override;

    void UNPRightIndicatorLongTriggerAction() override;

    bool IsUNPReadyLaneChangeLeft();

    bool IsUNPReadyLaneChangeRight();

   protected:
    void ActCPToACCAuto(SMEventPtrT event, SMTransPtrT trans);
    void ActCPToACC(SMEventPtrT event, SMTransPtrT trans);
    void AbnormalDownGradeDecSpeed(SMEventPtrT event, SMTransPtrT trans);
    void CalculateCruiseSpeed(bool Increase, bool long_press);

    void AttemptToForceStop();

    uint32_t SetHdmapHNPCruiseSpeedAndTimeDistance(bool is_active = false) override;
    
    uint32_t SetDdldHNPCruiseSpeedAndTimeDistance(bool is_active = false) override;

    uint32_t SetHdmapUNPCruiseSpeedAndTimeDistance(bool is_active = false) override;
    uint32_t SetTargetManualSLIFSpeed() override;
    uint32_t SetTargetAutoSLIFSpeed() override;

    uint32_t SetDdldUNPCruiseSpeedAndTimeDistance(bool is_active = false) override;

    uint32_t SetCPCruiseSpeedAndTimeDistance(bool is_cp_active, bool is_resume, bool is_up_or_down_grade);
    void UNPDoubleConfirmLeftAction(SMEventPtrT event, SMTransPtrT trans);
    void UNPDoubleConfirmRightAction(SMEventPtrT event, SMTransPtrT trans);
    int send_degration_num_ = 0;

    bool is_hnp_merge_point_warned_ = false;
    
    std::atomic<bool> force_stop_cmd_executed_;
    std::atomic<bool> force_stop_cmd_in_process_;


    ::mff::utils::MSignal<> force_stop_cmd_;

};

class OvrdStateACCActive : public MFF_MCORE::StateACCActive {
   public:
    OvrdStateACCActive(const std::string& name) : MFF_MCORE::StateACCActive(name) {}
    void Init();
    void on_enter();
    void on_exit();
};

class OvrdStateCP : public MFF_MCORE::StateCP {
public:
    OvrdStateCP(const std::string& name) : MFF_MCORE::StateCP(name) {}
    void Init();
    void on_enter();
    void on_exit();
};

class OvrdStateHNPFake: public MFF_MCORE::StateHNPFake {
public:
    OvrdStateHNPFake(const std::string& name) : MFF_MCORE::StateHNPFake(name) {}
    void Init();
    void on_enter();
    void on_exit();
};

class OvrdStateUNPFake: public MFF_MCORE::StateUNPFake {
public:
    OvrdStateUNPFake(const std::string& name) : MFF_MCORE::StateUNPFake(name) {}
    void Init();
    void on_enter();
    void on_exit();
};

class StateFollowCP : public MFF_MCORE::MFFState {
   public:
    static StateFollowCP& instance();

    virtual ~StateFollowCP() = default;

    void on_enter() override;
    void on_exit() override;
    void RoutineTask();
    void SetLanechangeCmdbyFollowcar();
   private:
    // don't allow building new objects except itself
    StateFollowCP(const std::string& name);
    double setspeed_timestamp_ms_ = 0.0;

};


class OvrdStateCPActive : public MFF_MCORE::StateCPActive {
   public:
    OvrdStateCPActive(const std::string& name) : MFF_MCORE::StateCPActive(name) {}
    void Init();
    void Process6V5RFail();
    void on_exit();
    void on_enter();

   private:
    bool is_lane_change_normal_ = true;
};

class OvrdStateHNPActive : public MFF_MCORE::StateHNPActive {
   public:
    OvrdStateHNPActive(const std::string& name) : MFF_MCORE::StateHNPActive(name) {}
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void RoutineTask() override;
    void Process6V5RFail();

   private:
    bool is_lane_change_normal_ = true;
    uint8_t lane_change_missed_count_ = 0;
};

class OvrdStateUNPActive : public MFF_MCORE::StateUNPActive {
   public:
    OvrdStateUNPActive(const std::string& name) : MFF_MCORE::StateUNPActive(name) {}
    void Init();
    void on_enter();
    void on_exit();
    void RoutineTask() override;
};

// class OvrdStateNPActive : public MFF_MCORE::StateNPActive {
// public:
//     OvrdStateNPActive(const std::string& name) : MFF_MCORE::StateNPActive(name) {}
//     void Init();
//     void on_enter();
//     void RoutineTask();
// };

class OvrdStateHDMAPHNPActive : public MFF_MCORE::StateHDMAPHNPActive {
   public:
    OvrdStateHDMAPHNPActive(const std::string& name) : MFF_MCORE::StateHDMAPHNPActive(name) {}
    void Init();
    void on_enter();
    void on_exit();
    void RoutineTask();
    void Process6V5RFail();

   private:
    bool is_lane_change_normal_ = true;
};

class OvrdStateDDLDHNPActive : public MFF_MCORE::StateDDLDHNPActive {
   public:
    OvrdStateDDLDHNPActive(const std::string& name) : MFF_MCORE::StateDDLDHNPActive(name) {}
    void Init() override;
    void on_exit() override;
    void RoutineTask() override;
};

class OvrdStateHDMAPUNPActive : public MFF_MCORE::StateHDMAPUNPActive {
   public:
    OvrdStateHDMAPUNPActive(const std::string& name) : MFF_MCORE::StateHDMAPUNPActive(name) {}
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void RoutineTask() override;
};

class OvrdStateDDLDUNPActive : public MFF_MCORE::StateDDLDUNPActive {
   public:
    OvrdStateDDLDUNPActive(const std::string& name) : MFF_MCORE::StateDDLDUNPActive(name) {}
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void RoutineTask() override;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
