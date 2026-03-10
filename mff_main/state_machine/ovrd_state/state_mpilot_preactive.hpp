#pragma once

#include "state_core/state_mpilot_preactive.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils/core_common_api.h"

#include "utils_common.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMPilotPreActive : public MFF_MCORE::StateMPilotPreActive {
   public:
    OvrdStateMPilotPreActive(const std::string& name)
        : MFF_MCORE::StateMPilotPreActive(name), preactive_on_processing_(false) {}

    void on_enter() override{
        MFF_MCORE::StateMPilotPreActive::on_enter();
        preactive_on_processing_ = true;
    }

    void on_exit() override{
        MFF_MCORE::StateMPilotPreActive::on_exit();
        preactive_on_processing_ = false;
    }

    // this function blocks
    void ActivateFunction() override{
        const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);

        // Autohold will be released at the time of autodrive ready,
        // so the standstill flag must be checked  before that.
        // send STOP to planning
        uint32_t cmd_id{0};

        bool mrm_cmd_sent = false;
        {   
            SM_LOCKGUARD();
            if (!ENABLE(pilot, mrm, eesf) && MFF_MCORE::IsStateMRM(MREG_VAL_GET(target_state))) {
                cmd_id = MFF_MCORE::SendMRCCmd(MREG_VAL_GET(mrc_type));
                mrm_cmd_sent = true;
            }
        }
        if (mrm_cmd_sent) {
            const CmResult trigger_mrc_failed = !CM(PreActivetriggerMRCSuccess)(cmd_id, timeout_ms);
            if (trigger_mrc_failed) {
                MFF_LOG_ERROR("mrm command execution is failed.");
                preactive_failed_cm_result_ = trigger_mrc_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
            if (preactive_on_processing_) {
                activation_ok_ = true;
                process_finished_ = true;
            } else {
                ProcessAbnormalQuitPreactive(true);
            }
            return;
        }

        //Stop Online Calibration when online calibration running before entering highway
        {
            SM_LOCKGUARD();
            mff::ep33l::main::EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
            MREG_VAL_SET(online_calibration_is_starting, false);
            StopLidarCalibrationModule();
            MREG_VAL_SET(lidar_online_calibration_is_starting, false);
        }

        FunctionMode mode = FunctionMode::ACC;
        NPRunningMode np_mode = NPRunningMode::HDMAP;
        {
            SM_LOCKGUARD();
            if (MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state))) {
                mode = FunctionMode::CP;
                np_mode = MFF_MCORE::IsStateDdldHnpState(MREG_VAL_GET(previous_state)) ? NPRunningMode::DDLD : NPRunningMode::HDMAP;
            } else if (MFF_MCORE::IsStateHdmapHnpState(MREG_VAL_GET(target_state))) {
                mode = FunctionMode::HNP;
                np_mode = NPRunningMode::HDMAP;
            } else if (MFF_MCORE::IsStateDdldHnpState(MREG_VAL_GET(target_state))) {
                mode = FunctionMode::HNP;
                np_mode = NPRunningMode::DDLD;
            } else if (MFF_MCORE::IsStateHdmapUnpState(MREG_VAL_GET(target_state))) {
                mode = FunctionMode::UNP;
                np_mode = NPRunningMode::HDMAP;
            } else if (MFF_MCORE::IsStateDdldUnpState(MREG_VAL_GET(target_state))) {
                mode = FunctionMode::UNP;
                np_mode = NPRunningMode::DDLD;
            }
        }
        MFF_LOG_INFO("ActivateFunction MODE IS %d", static_cast<uint8_t>(mode));

        //set standstill cmd
        if(!MREG_VAL_GET(mff_ct_flag)){
            bool need_to_stop = false;
            {
                SM_LOCKGUARD();
                if ((CM(IsStandstillWait)(MFF_MCORE::IsStateFunctionState(MREG_VAL_GET(previous_state))) && mode != FunctionMode::HNP) ||
                    CM(IsNeedStopWhenUNPDowngrade)() ||
                    CM(IsNeedStopWhenCPDowngrade)()) {
                    cmd_id = mff::ep33l::main::SetStandstillCmd(StartStop::STOP);
                    need_to_stop = true;
                    if(CM(IsCIPVLost)()){
                        MREG_VAL_GET(cipv_lost_need_warning) = true;
                        MFF_LOG_INFO("CIPV lost in standstillwait. need send msg.");
                    }
                }
            }
            if (need_to_stop) {
                const CmResult set_standstill_cmd_failed = !CM(PreActiveSetStandstillSuccess)(cmd_id, timeout_ms);
                if (set_standstill_cmd_failed) {
                    MFF_LOG_ERROR("Stop command execution is failed.");
                    preactive_failed_cm_result_ = set_standstill_cmd_failed;
                    activation_ok_ = false;
                    process_finished_ = true;
                    return;
                }

                MREG_VAL_SET(enter_standstill_by_autohold,
                            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AutoHoldSysSts == 1);

                MREG_VAL_SET(in_standstill_wait, true);
            }
        }

        if (!preactive_on_processing_) {
            SM_LOCKGUARD();
            MFF_LOG_WARN("Preactive is interrupted!");
            activation_ok_ = false;
            process_finished_ = true;
            return;
        }

        // set cruise speed and time distance
        {
            SM_LOCKGUARD();
            if (FunctionMode::HNP == mode) {
                MREG_VAL_SET(cruise_speed, -1);
                if(np_mode == NPRunningMode::HDMAP){
                    cmd_id = mff::ep33l::main::SetHdmapHNPCruiseSpeedAndTimeDistance();
                }else if(np_mode == NPRunningMode::DDLD){
                    cmd_id = mff::ep33l::main::SetDdldHNPCruiseSpeedAndTimeDistance();
                }
            } else if(FunctionMode::UNP == mode){
                MREG_VAL_SET(cruise_speed, -1);
                if (np_mode == NPRunningMode::HDMAP) {
                    cmd_id = mff::ep33l::main::SetHdmapUNPCruiseSpeedAndTimeDistance();
                } else if (np_mode == NPRunningMode::DDLD) {
                    cmd_id = mff::ep33l::main::SetDdldUNPCruiseSpeedAndTimeDistance();
                }
            } else if (MFF_MCORE::IsStateHNPFakeActive(MREG_VAL_GET(target_state))) {
                MREG_VAL_SET(cruise_speed, -1);
                if (np_mode == NPRunningMode::DDLD)
                {
                    cmd_id = mff::ep33l::main::SetDdldHNPCruiseSpeedAndTimeDistance(false, true);
                }else{
                    cmd_id = mff::ep33l::main::SetHdmapHNPCruiseSpeedAndTimeDistance(false, true);
                }
            } else if (IsStateUNPFakeActive(MREG_VAL_GET(target_state))) {
                MREG_VAL_SET(cruise_speed, -1);
                if (np_mode == NPRunningMode::DDLD){
                    cmd_id = mff::ep33l::main::SetDdldUNPCruiseSpeedAndTimeDistance(false, true);
                }else{
                    cmd_id = mff::ep33l::main::SetHdmapUNPCruiseSpeedAndTimeDistance(false, true);
                }
            } else if (MREG_VAL_GET(FollowCPReport).follow_car_active == true){
                cmd_id = mff::ep33l::main::SetCPCruiseSpeedAndTimeDistancebyFollowcar();
                MFF_LOG_INFO("SetCPCruiseSpeedAndTimeDistancebyFollowcar in preactive.");
            }
            else {
                cmd_id = mff::ep33l::main::SetCPCruiseSpeedAndTimeDistance(
                    false, MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x4,
                    (MFF_MCORE::IsStateFunctionState(MREG_VAL_GET(previous_state)) ||
                     IsStateNpActive(MREG_VAL_GET(previous_state))));
                    MFF_LOG_INFO("SetCPCruiseSpeedAndTimeDistance in preactive.");
            }
        }


        if(!MREG_VAL_GET(mff_ct_flag)){
            const CmResult set_cruise_speed_and_time_dist_failed = !CM(PreActiveSetCSTDSuccess)(cmd_id, timeout_ms);
            if (set_cruise_speed_and_time_dist_failed) {
                MFF_LOG_ERROR("Set cruise speed and time distance failed.");
                preactive_failed_cm_result_ = set_cruise_speed_and_time_dist_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
        }

        // inhibit lane change (auto/navi)
        SetLaneChangeCmd(LaneChangeType::FORBIDDEN_AUTO, LaneChangeDirection::LEFT);
        SetLaneChangeCmd(LaneChangeType::FORBIDDEN_NAVI, LaneChangeDirection::LEFT);

        // change planning mode (CP/NP)
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SwitchPlanningMode(mode);
        }
        if(!MREG_VAL_GET(mff_ct_flag)){
            const CmResult switch_planning_mode_failed = !CM(PreActiveSetPlanningModeSuccess)(cmd_id, timeout_ms);
            if (switch_planning_mode_failed) {
                MFF_LOG_ERROR("Switch planning mode failed.");
                preactive_failed_cm_result_ = switch_planning_mode_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
        }

        if (!preactive_on_processing_) {
            SM_LOCKGUARD();
            MFF_LOG_WARN("Preactive is interrupted!");
            activation_ok_ = false;
            process_finished_ = true;
            return;
        }

        // set function mode
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SetFunctionMode(mode);
        }

        if(!MREG_VAL_GET(mff_ct_flag)){
            const CmResult set_function_mode_failed = !CM(PreActiveSetFunctionModeSuccess)(cmd_id, timeout_ms);
            if (set_function_mode_failed) {
                MFF_LOG_ERROR("Set function mode failed.");
                preactive_failed_cm_result_ = set_function_mode_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
            // if(CM(IsCommandExecutedOK)(cmd_id, timeout_ms)){
            //     SendImFilterInfo("SetfunctionModeFailed",0,cmd_id);
            // }
        }

        if (!preactive_on_processing_) {
            SM_LOCKGUARD();
            MFF_LOG_WARN("Preactive is interrupted!");
            activation_ok_ = false;
            process_finished_ = true;
            return;
        }
        // enable autodrive
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::EnableAutoDrive(true);
        }

        if(!MREG_VAL_GET(mff_ct_flag)){
            const CmResult enable_autodrive_failed = !CM(PreActiveEnableAutoSuccess)(cmd_id, mode, timeout_ms*2);
            if (enable_autodrive_failed) {
                SM_LOCKGUARD();
                MFF_LOG_ERROR("Enable autodrive failed.");
                EnableAutoDrive(false);
                preactive_failed_cm_result_ = enable_autodrive_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
        }
        else{
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }

        // set driving style
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SetDrivingStyle(static_cast<DrivingStyle> MREG_VAL_GET(converted_driving_style));
        }

        if(!MREG_VAL_GET(mff_ct_flag)){
            const CmResult set_driving_style_failed = !CM(PreActiveSetDrivingStyleSuccess)(cmd_id, timeout_ms);
            if (set_driving_style_failed) {
                MFF_LOG_ERROR("Set driving style failed.");
                preactive_failed_cm_result_ = set_driving_style_failed;
                activation_ok_ = false;
                process_finished_ = true;
                return;
            }
        }

        // if(MREG_VAL_GET(mff_ct_flag)){
        //     std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        // }

        if (preactive_on_processing_.load()) {
            activation_ok_ = true;
            process_finished_ = true;
        } else {
            SM_LOCKGUARD();
            MFF_LOG_WARN("Preactive is interrupted, exit auto!");
            mff::ep33l::main::EnableAutoDrive(false);
            activation_ok_ = false;
            process_finished_ = true;
        }
    }

    protected:
    std::atomic<bool> preactive_on_processing_;
};
}  // namespace main
}  // namespace ep33l
}  // namespace mff
