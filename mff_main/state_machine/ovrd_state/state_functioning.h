#pragma once
#include "state_core/core_mff_state.h"

#include "state_core/state_functioning.h"
#include "const_define.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {

class OvrdFunctioning : public MFF_MCORE::StateFunctioning {
   public:
    OvrdFunctioning(const std::string& name);

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void on_enter();
    void on_exit();

    // declare condition here ...
    // for those which needs to be reused, register it with SMCOND_SET so others can get it
    // bool ConditionEnterApa(SMEventPtrT event, SMTransPtrT trans);

    bool ConditionEventExitRADS(SMEventPtrT event, SMTransPtrT trans);
    CmResult ConditionEnterRADSFunc(SMEventPtrT event, SMTransPtrT trans);
    CmResult ConditionExitRADS(SMEventPtrT event, SMTransPtrT trans);
    CmResult ConditionScanningRADS(SMEventPtrT event, SMTransPtrT trans);
    
    // declare action here ...

    // declare action here ...    
    void ActionEnterApaSearchingIn(SMEventPtrT event, SMTransPtrT trans) override;    
    void ActionEnterApaSearchingOut(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionEnterApaWLCSearchingIn(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionEnterRpaStraightInOut(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionEnterRADS(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionExitApa(SMEventPtrT event, SMTransPtrT trans) override;
    void ActionExitParking(SMEventPtrT event, SMTransPtrT trans) override;
    // void ActionScanningRADS(SMEventPtrT event, SMTransPtrT trans);
    void ActionExitRADS(SMEventPtrT event, SMTransPtrT trans)  override;
    void ActionManualToPilot(SMEventPtrT event, SMTransPtrT trans) override;

    // declare action here ...
    void RoutineTask(SMEventPtrT event, SMTransPtrT trans) override;
    void RadsRoutineTask(SMEventPtrT evt, SMTransPtrT trans);
    void ProcessWlcReadySignal();
    void ProcessSLIF();
    void ProcessOnlineCalib();
    void ProcessLidarOnlineCalib();
    void StartLidarOnlineCalibration();
    void RequestLidarOnlineResult();
    void StartOnlineCalibration();
    void RequestUpdateCalibResults();
    void ProcessFCTA();
    void ProcessRoadProfile();
    void SendToLDM();
    void SendToLSysM();
    void SendSysMToMFF();
    void SendToLDC();
    void SendCancelAuthorizationToSysM();
    double CalculateLimitDuration(uint8_t limit);
    std::atomic<bool> is_updating_calib_results_;
    std::atomic<bool> process_finished_;
    std::atomic<bool> ace_started_ok_;
    // file for recording persistent logs
    std::fstream persistent_log_;
    MSignal<> update_calib_results_;
    MSignal<> start_ace_;

    // Lidar Online Calib
    MSignal<> start_lidar_ace_;
    MSignal<> request_lidar_ace_result_;
    std::atomic<bool> lidar_process_finished_{false};
    std::atomic<bool> lidar_ace_started_ok_{false};
    bool ConditionEnterScanningRADS();
    CmResult ConditionEnterEpa();
    CmResult ConditionEnterSilentParking();

    uint8_t parkingfusion_pending_counter_ = 0;
    CmResult IsNeedToSetSecondRunningModeToParkingFusion();
    void SetSilentRunnningMode();
    void InitSetSilentRunnningMode();
    void QueryMapProviderWhenColdStart();
    void CannotQueryMapProviderWhenColdStart();
    void ActionEnterDefaultLPNP(SMEventPtrT, SMTransPtrT) override;
    void ProcessSilentSearching() override;
};

// sub state below

class OvrdStateManualDrive : public MFF_MCORE::StateManualDrive {
   public:
    OvrdStateManualDrive(const std::string& name): MFF_MCORE::StateManualDrive(name) {}
    void on_enter() {
        MREG_VAL_SET(current_state, this);
        MREG_VAL_GET(suggested_parking_slot_id) = 0;
        ResetAiparkingState();
        // 随心跟车状态清0
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x2;
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        mff::ep33l::main::SetRunningMode(RunningMode::MANUAL_DRIVING);
    }
    void Init(){
        actor_cond_add(1, MFF_MCORE::CON_RoutineTask, SMCOND_TRUE, BUILD_ACTION(SetAiParkingState();));
    };
        
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
