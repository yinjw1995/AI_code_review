#include "core_mlog_macro.h"
#include "ovrd_state/state_mpilot_active.h"
#include "utils/core_factory.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMPilotActive::Init(){
    MFF_MCORE::StateMPilotActive::Init();
    auto state_mpilot_active_warning{PRODUCE_REGION(MFF_MCORE::NAME_STATE_MPILOT_ACTIVE_WARNING)};
    region_add(state_mpilot_active_warning);
}

void OvrdStateMPilotFunctionActive::Init() {

    MFF_MCORE::StateMPilotFunctionActive::Init();
    auto state_acc_active{substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE)};
    auto state_cp_active{substate_get(MFF_MCORE::NAME_STATE_CPACTIVE)};


    // request to acc by user cmd
    trans_evt_add(state_cp_active, state_acc_active, 81, "MPilotDownToAccRequest", SMCOND_TRUE,
                  BUILD_ACTION(MREG_VAL_SET(acc_request_by_user, true);
                               MREG_VAL_SET(downgrade_by_user_action, true);
                               mff::ep33l::main::SetFunctionMode(FunctionMode::ACC);));

    actor_evt_add(
        100, "ResetToSLIFSpeed", BUILD_CONDITION(!CM(IsCurrentInHNPActiveState)()),
        BUILD_ACTION(
            mff::ep33l::main::SetTargetManualSLIFSpeed();
            MFF_LOG_INFO("ResetToSLIFSpeed Set In MPilot Active!!!!\n");));
    actor_evt_add(100, "UpdateCmd", SMCOND_TRUE, BUILD_ACTION(SetUpgradeWarning();));
    force_stop_cmd_.connect(this, &OvrdStateMPilotFunctionActive::AttemptToForceStop, EventLoop::Policy::async);
}



void OvrdStateMPilotFunctionActive::SetUpgradeWarning() {
    //升级失败,拨杆升级，发现条件不满足
    if (CM(IsCurrentInACCActiveState)() && !CM(IsEnterCpSatisfied)() &&
        !CM(IsEnterHdmapHnpSatisfied)() && !CM(IsEnterDdldHnpSatisfied)() && CM(IsCPSwitchOn)()) {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[0], 1);
    } else if (CM(IsCurrentInPilotActiveState)() && !CM(IsEnterHdmapHnpSatisfied)() && !CM(IsEnterDdldHnpSatisfied)()) {
        // reserved
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[0], 2);
    }
}

void OvrdStateMPilotFunctionActive::CalculateCruiseSpeed(bool Increase, bool long_press) {
    mff::ep33l::main::CalculateCruiseSpeed(Increase, long_press);
    // if (CM(IsCurrentInHNPActiveState)()) {
    //     mff::ep33l::main::SetNPCruiseSpeedAndTimeDistance(true, false, FunctionMode::HNP);
    // } else if (CM(IsCurrentInUNPActiveState)()) {
    //     mff::ep33l::main::SetNPCruiseSpeedAndTimeDistance(true, false, FunctionMode::UNP);
    // }
}

uint32_t OvrdStateMPilotFunctionActive::SetHdmapHNPCruiseSpeedAndTimeDistance(bool is_active) {
    return mff::ep33l::main::SetHdmapHNPCruiseSpeedAndTimeDistance(is_active);
}

uint32_t OvrdStateMPilotFunctionActive::SetDdldHNPCruiseSpeedAndTimeDistance(bool is_active) {
    return mff::ep33l::main::SetDdldHNPCruiseSpeedAndTimeDistance(is_active);
}

uint32_t OvrdStateMPilotFunctionActive::SetHdmapUNPCruiseSpeedAndTimeDistance(bool is_active) {
    return mff::ep33l::main::SetHdmapUNPCruiseSpeedAndTimeDistance(is_active);
}
uint32_t OvrdStateMPilotFunctionActive::SetDdldUNPCruiseSpeedAndTimeDistance(bool is_active) {
    return mff::ep33l::main::SetDdldUNPCruiseSpeedAndTimeDistance(is_active);
}

uint32_t OvrdStateMPilotFunctionActive::SetCPCruiseSpeedAndTimeDistance(bool is_cp_active,
                                                                        bool is_resume,
                                                                        bool is_up_or_down_grade) {
    return mff::ep33l::main::SetCPCruiseSpeedAndTimeDistance(is_cp_active, is_resume, is_up_or_down_grade);
}

uint32_t OvrdStateMPilotFunctionActive::SetTargetManualSLIFSpeed() {
    return mff::ep33l::main::SetTargetManualSLIFSpeed();
}

uint32_t OvrdStateMPilotFunctionActive::SetTargetAutoSLIFSpeed() {
    return mff::ep33l::main::SetTargetAutoSLIFSpeed();
}

void OvrdStateMPilotFunctionActive::RoutineTask() {
    // Check Standstill Wait status
    // if(CM(IsVehicleStationary)() &&(MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_UNPACTIVE) &&
    //                 (MREG_VAL_GET(current_state) == substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE)||
    //                 MREG_VAL_GET(current_state) == substate_get(MFF_MCORE::NAME_STATE_CPACTIVE))) && !CM(IsFrontHasCar)()
    //                 && CM(IsCurrentNearInteractionSupressAutoUpgrade)())
    // {
    //     MREG_VAL_SET(Confir_brake_stop, true);
    // }  else {
    //     MREG_VAL_SET(Confir_brake_stop, false);
    // }
    MFF_LOG_DEBUG("MREG_VAL_GET(unp_downgrade_force_stop_flag) is %d", MREG_VAL_GET(unp_downgrade_force_stop_flag));

    if (start_cmd_executed_.load()) {
        MREG_VAL_SET(in_standstill_wait, false);
        MREG_VAL_SET(in_force_stop_standstill_wait, false);
        MREG_VAL_SET(enter_standstill_by_autohold, false);
        MREG_VAL_SET(stationary_started_sec, NOW_S);
        start_cmd_executed_ = false;
    }

    if (stop_cmd_executed_.load()) {
        MREG_VAL_SET(in_standstill_wait, true);
        stop_cmd_executed_ = false;
    }

    if (force_stop_cmd_executed_.load()) {
        MREG_VAL_SET(in_force_stop_standstill_wait, true);
        force_stop_cmd_executed_ = false;
    }

    if (!MREG_VAL_GET(in_standstill_wait) && (CM(IsStandstillWait)(true)) &&
        !stop_cmd_in_process_.load()) {
        stop_cmd_.emit();
        if(CM(IsCIPVLost)()){
            MREG_VAL_GET(cipv_lost_need_warning) = true;
            MFF_LOG_INFO("CIPV lost in standstillwait. need send msg.");
        }
    }

    if (!MREG_VAL_GET(in_force_stop_standstill_wait) && MREG_VAL_GET(unp_downgrade_force_stop_flag) &&
        !force_stop_cmd_in_process_.load()) {
        force_stop_cmd_.emit();
        MREG_VAL_GET(unp_downgrade_force_stop_flag) = false;
    }

    if ((MREG_VAL_GET(in_standstill_wait)) && !start_cmd_in_process_.load() &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
            CFG_GET(pilot.min_speed_for_stop_to_go_without_intervened_kph)) {
        MFF_LOG_WARN("Vehicle is going in standstill wait!!");
        MREG_VAL_SET(in_standstill_wait, false);
    }

    if ((MREG_VAL_GET(in_force_stop_standstill_wait)) && !start_cmd_in_process_.load() &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
            CFG_GET( pilot.min_speed_for_force_stop_to_go_without_intervened_kph)) {
        MFF_LOG_WARN("Vehicle is going in force_stop standstill wait!!");
        MREG_VAL_SET(in_force_stop_standstill_wait, false);
    }

    if (MREG_VAL_GET(in_standstill_wait) && !start_cmd_in_process_.load() &&
        CM(IsCurrentInHNPActiveState)()) {
        MFF_LOG_WARN("Standstill wait in HNPActive, go!!");
        MREG_VAL_SET(in_standstill_wait, false);
    }

    if (!MREG_VAL_GET(in_standstill_wait) && !stop_cmd_in_process_.load()){
        MREG_VAL_GET(cipv_lost_need_warning) = false;
    }

    
    
    // Set HMI display info
    SetHMIDisplayInfo();
    Calculate2V1RErrorWarning();
    CalculateHDCErrorWarning();
    if(CM(IsCurrentDrivingOnUrban)()){
        Calculate7V4RErrorWarning();
    }
    //CalculateDriverBeltWarning();
    if(CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)() || CM(IsCurrentInUNPActiveState)()){
        CalculateDownGradeTime();
    }
    if(CM(IsCurrentDrivingOnHighway)() && CM(IsCurrentInUNPActiveState)()){
        CalculateLaneBoundaryArraryMissingWarning();
    }

    static bool tpms_flag = false ;
    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"] && tpms_flag == false){
        MREG_VAL_SET(tpms_warning_flag, true);
        SetMFFConfigSwitchToPlanning();
        tpms_flag = true;
    } else if(!MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"] && tpms_flag == true){
        MREG_VAL_SET(tpms_warning_flag, false);
        SetMFFConfigSwitchToPlanning();
        tpms_flag = false;
    }

    

    MFF_LOG_DEBUG("in_standstill_wait:%d - (stop cmd: %s).in_force_stop_standstill_wait:%d - (force_stop cmd: %s).", (int)MREG_VAL_GET(in_standstill_wait),
                  stop_cmd_in_process_.load() ? "processing" : "not processing", (int)MREG_VAL_GET(in_force_stop_standstill_wait),
                  force_stop_cmd_in_process_.load() ? "processing" : "not processing");


    static uint8_t lastStyle = {1};
    if(lastStyle != MREG_VAL_GET(converted_driving_style)){
        mff::ep33l::main::SetDrivingStyle(static_cast<DrivingStyle> MREG_VAL_GET(converted_driving_style));
        lastStyle = MREG_VAL_GET(converted_driving_style);
    }

    MFF_LOG_DEBUG("in_standstill_wait:%d - (stop cmd: %s).", (int)MREG_VAL_GET(in_standstill_wait),
                  stop_cmd_in_process_.load() ? "processing" : "not processing");

    if( MREG_VAL_GET(cloud_config).AccSetSpd &&
        !MREG_VALMEM_GET(throttle_override_setspeed_info, is_current_override) &&
        MREG_VALMEM_GET(throttle_override_setspeed_info, is_previous_override)){
        MFF_LOG_INFO("release throttle in active state.");
        if((CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)()) &&
            CM(IsSetSpeedFromAurixOvertime)()){
            MFF_LOG_INFO("current_speed: %d. set_speed: %d.",
                MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd, MREG_VAL_GET(cruise_speed));
            SetCPCruiseSpeedAndTimeDistancebyThrottle();
        }
    }
    MREG_VALMEM_GET(throttle_override_setspeed_info, is_previous_override) = MREG_VALMEM_GET(throttle_override_setspeed_info, is_current_override);

    if(!CM(IsUnpSteeringAngleWithinThreshold)()){
        MREG_VAL_GET(steering_angle_inhibit_np_switch_timestamp_ms) = MREG_VAL_GET(current_timestamp_ms);
    }

    //智驾激活记录分心无反应时刻
    if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value != 3) {
        MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) = NOW_NS;
        MFF_LOG_DEBUG("[临时测试]非无反应分心，更新时间戳.")
    }
    //智驾激活记录疲劳无反应时刻
    if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value != 3) {
        MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) = NOW_NS;
        MFF_LOG_DEBUG("[临时测试]非无反应疲劳，更新时间戳.")
    }
    /*
    //车速小于30，更新时间戳重新计时
    if (MREG_VAL_GET(HMI)->vehicle_speed_kph() < 30) {
        MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) = NOW_NS;
        MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) = NOW_NS;
        MFF_LOG_DEBUG("[临时测试]车速小于30,更新时间戳.")
    }
    */

    //一个无反应周期恢复后，重置has_send_aeb_dms_flag为false
    static uint16_t last_drowsiness_level = 0;
    static uint16_t last_distraction_level = 0;
    if((last_drowsiness_level == 3 && 
        MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value != 3) ||
       (last_distraction_level == 3 && 
        MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value != 3)) {
        MREG_VAL_GET(has_send_aeb_dms_flag) = false;
        MFF_LOG_INFO("[临时测试]驾驶员无反应疲劳恢复: %d, 驾驶员无反应分心恢复: %d.",
                (last_drowsiness_level == 3 && 
                MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value != 3),
                (last_distraction_level == 3 && 
                MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value != 3));

    }
    last_drowsiness_level = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value;
    last_distraction_level = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value;

}

void OvrdStateMPilotFunctionActive::LeftIndicatorLongTriggerAction() {
    if (CheckIsReadyLaneChange() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        //左交互式变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::INTERACTIVE);
    }else if(CM(IsInRightLaneChange)() && (!CM(IsConfirmLaneChangeActived)())){
        //取消右交互式变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));
    } else if (!CheckIsReadyLaneChange() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        //抑制变道，关闭左转向灯
        SendImFilterInfo("CannotChangeLane");
        MREG_VAL_SET(suppress_direction_light, 1);
        MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    } else if (CM(IsConfirmLaneChangeActived)() && CM(IsInLeftLaneChange)()) {
        //同意确认式左变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::CONFIRM_APPROVED);
        MREG_VAL_SET(confirm_lane_change_approved, true);
    } else if (CM(IsConfirmLaneChangeActived)() && CM(IsInRightLaneChange)()) {
        //拒绝确认式右变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::CONFIRM_REFUSED);
    }
    MFF_LOG_INFO("LEFT LONG CheckIsReadyLaneChange %d,IsConfirmLaneChangeActived%d",static_cast<bool>(CheckIsReadyLaneChange()),(bool)CM(IsConfirmLaneChangeActived)());
}

void OvrdStateMPilotFunctionActive::RightIndicatorLongTriggerAction() {
    if (CheckIsReadyLaneChange() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        //右交互式变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::INTERACTIVE);

    }else if(CM(IsInLeftLaneChange)() && (!CM(IsConfirmLaneChangeActived)())){
        //取消左交互式变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));
    } else if (!CheckIsReadyLaneChange() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        //抑制变道，关闭右转向灯
        MREG_VAL_SET(suppress_direction_light, 2);
        MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    } else if (CM(IsConfirmLaneChangeActived)() && CM(IsInRightLaneChange)()) {
        //同意确认式右变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::CONFIRM_APPROVED);
        MREG_VAL_SET(confirm_lane_change_approved, true);
    } else if (CM(IsConfirmLaneChangeActived)() && CM(IsInLeftLaneChange)()) {
        //拒绝确认式左变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::CONFIRM_REFUSED);
    }
    MFF_LOG_INFO("Right LONG CheckIsReadyLaneChange %d,IsConfirmLaneChangeActived%d",static_cast<bool>(CheckIsReadyLaneChange()),(bool)CM(IsConfirmLaneChangeActived)());
}

void OvrdStateMPilotFunctionActive::LeftIndicatorShortTriggerAction() {
    if(CM(IsConfirmLaneChangeActived)() && CM(IsInLeftLaneChange)() &&
        !MREG_VAL_GET(confirm_lane_change_approved)) {
        //同意确认式左变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::CONFIRM_APPROVED);
        MREG_VAL_SET(confirm_lane_change_approved, true);
    }else if(CM(IsConfirmLaneChangeActived)()){
        //拒绝确认式右变道或取消确认式左变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::CONFIRM_REFUSED);
    } 
    /*
    else if(CM(IsInLeftLaneChange)()){
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));
    } */
    else if (CM(IsInRightLaneChange)()) {
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));
    }
    MFF_LOG_INFO("LEFT short IsInLeftLaneChange %d,IsConfirmLaneChangeActived%d",static_cast<bool>(CM(IsInLeftLaneChange)()),(bool)CM(IsConfirmLaneChangeActived)());
}

void OvrdStateMPilotFunctionActive::UNPLeftIndicatorShortTriggerAction() {
    if (CM(IsInRightLaneChange)()) {
            // 取消右交互式变道
            SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE,
                                        LaneChangeDirection::RIGHT);
        } else if (!IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
            if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
                // L:抑制变道，关闭左转向灯
                MREG_VAL_SET(suppress_direction_light, 1);
                MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
            }
        }
}

void OvrdStateMPilotFunctionActive::UNPRightIndicatorShortTriggerAction() {
    if (CM(IsInLeftLaneChange)()) {
        // 取消左交互式变道
        SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE,
                                        LaneChangeDirection::LEFT);
    } else if (!IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
            // L:抑制变道，关闭右转向灯
            MREG_VAL_SET(suppress_direction_light, 2);
            MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        }
    }
}

void OvrdStateMPilotFunctionActive::RightIndicatorShortTriggerAction() {
    if(CM(IsConfirmLaneChangeActived)() && CM(IsInRightLaneChange)() &&
        !MREG_VAL_GET(confirm_lane_change_approved)) {
         //同意确认式右变道
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::CONFIRM_APPROVED);
        MREG_VAL_SET(confirm_lane_change_approved, true);
    }else if(CM(IsConfirmLaneChangeActived)()){
        //拒绝确认式左变道
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::CONFIRM_REFUSED);
    } else if(CM(IsInLeftLaneChange)()){
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));
    }
    /* 
    else if (CM(IsInRightLaneChange)()) {
        SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::REMOVE_INTERACTIVE);
        if (MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(last_lanechange_cancel_time_ms) +
            CFG_GET(pilot.inhibit_auto_lane_change_between_cancellation_sec) *
                1000) {
            MREG_VAL_SET(last_lanechange_double_cancellation_time_ms,
                         MREG_VAL_GET(current_timestamp_ms));
        }
        MREG_VAL_SET(last_lanechange_cancel_time_ms, MREG_VAL_GET(current_timestamp_ms));

    }
    */
}

void OvrdStateMPilotFunctionActive::UNPRightIndicatorLongTriggerAction() {
    if (IsUNPReadyLaneChangeRight() && !CM(IsInRightLaneChange)() && !CM(IsInLeftLaneChange)()) {
            // 右交互式变道
            SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::RIGHT);
            if(MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 5){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({199, MSG_PRIOR.at(199)});
                MFF_LOG_INFO("UNP SEND warning 199 because bus lane");
            }
            
        } else if (CM(IsInLeftLaneChange)()) {
            // 取消左交互式变道
            SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE,
                                        LaneChangeDirection::LEFT);
        } else if (!IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
            if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
                // L:抑制变道，关闭右转向灯
                MREG_VAL_SET(suppress_direction_light, 2);
                MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
            }
            if (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 5 && CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_type ==1 
            && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_length == 0 && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_restrict_lanes_flag){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({202, MSG_PRIOR.at(202)});
                MFF_LOG_INFO("cant lane change because bus lane");
            }
        }
        MFF_LOG_INFO("IsInUNPInteractiveLaneChange %d,IsInLeftLaneChange %d",(bool)CM(IsInUNPInteractiveLaneChange)(),(bool)CM(IsInLeftLaneChange)());
}

void OvrdStateMPilotFunctionActive::UNPLeftIndicatorLongTriggerAction() {
    if (IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
            // 左交互式变道
            SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::LEFT);
            if(MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 5){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({199, MSG_PRIOR.at(199)});
                MFF_LOG_INFO("UNP SEND warning 199 because bus lane");
            }
        } else if (CM(IsInRightLaneChange)()) {
            // 取消右交互式变道
            SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE,
                                        LaneChangeDirection::RIGHT);
        } else if (!IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
            if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
                // L:抑制变道，关闭左转向灯
                MREG_VAL_SET(suppress_direction_light, 1);
                MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
            }
            if (MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 5 && CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_type ==1 
            && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_length == 0 && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_restrict_lanes_flag){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({202, MSG_PRIOR.at(202)});
                MFF_LOG_INFO("cant lane change because bus lane");
            }
        }
}

void OvrdStateMPilotFunctionActive::AttemptToForceStop() {
    if (!ENABLE(pilot, stop_and_go, stop)) {
        return;
    }

    const std::lock_guard<std::mutex> lock(mtx_start_stop_);
    force_stop_cmd_executed_ = false;
    force_stop_cmd_in_process_ = true;
    const static uint64_t timeout_ms =
        (uint64_t)MREG_VALMEM_GET(mff_config, max_response_wait_time_ms);
    uint32_t cmd_id{0};
    static uint8_t loop_count = 0;
    while(loop_count++ < 5){
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SetStandstillCmd(MFF_MCORE::StartStop::FORCE_STOP);
            MFF_LOG_INFO("%s, LOOP_COUNT IS %d",__FUNCTION__, loop_count);
        }
        if (!CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("Stop command execution is failed.");
        } else {
            force_stop_cmd_executed_ = true;
            break;
        }
    }
    loop_count = 0;

    MREG_VAL_GET(unp_downgrade_force_stop_flag) = false;
    force_stop_cmd_in_process_ = false;

}

void OvrdStateMPilotFunctionActive::SetHMIDisplayInfo() {
    // msg -> ms
    static std::map<uint8_t, uint64_t> warning_msg_time_ms_map{{7, 0}, {34, 0}, {39, 0}, {54, 0}, {56, 0}, {170, 0}};
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : CM(IsCurrentInUNPActiveState)() ?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    MREG_VAL_GET(debounce_strategy_manager).Update();

    if(CM(IsABSOrTCSError)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MREG_VAL_GET(soft_off_to_vs) = false;
    } 

    if (CM(IsInHMOMode)()){
        if(!MREG_VALMEM_GET(co_driving_info, pre_co_satisfied)){
            if(MREG_VAL_GET(current_timestamp_ns) - MREG_VALMEM_GET(co_driving_info, co_sent_msg_start_timestamp_ns) >= 10.0 * SEC_TO_NS){
                MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = true;
            }else if((MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) > 0) &&
                     (MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) < 30)){
                MFF_LOG_INFO("[COD] Now COD Mode close and open in very short time and need to send message.");
                MREG_VALMEM_GET(co_driving_info, is_in_cod_mode) = true;
                MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = true;
            }
        }else{
            MFF_LOG_INFO("[COD] Now is in COD Mode and need to send message.");
            MREG_VALMEM_GET(co_driving_info, is_in_cod_mode) = true;
            MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = true;
        }
    }else{
        MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = false;
    }

    if(MREG_VALMEM_GET(co_driving_info, is_in_cod_mode)){
        if (MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) < 30){
            MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) += 1;
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({40, MSG_PRIOR.at(40)});
            MFF_LOG_INFO("[COD] Now in COD Mode,frame: %d!",
                          MREG_VALMEM_GET(co_driving_info,co_sent_msg_frame));
            MREG_VALMEM_SET(co_driving_info, co_sent_msg_start_timestamp_ns, NOW_NS);
        }else{
            MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) = 30;
            MREG_VALMEM_GET(co_driving_info, is_in_cod_mode) = false;
            // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({40, MSG_PRIOR.at(40)});
            MFF_LOG_INFO("[COD] Now in COD Mode,frame: %d!",
                          MREG_VALMEM_GET(co_driving_info,co_sent_msg_frame));
            // MREG_VALMEM_SET(co_driving_info, co_sent_msg_start_timestamp_ns, NOW_NS);
        }
    }else{
        MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) = 0;
    }

    const auto& config = CFG_GET( pilot);
    // Back Slide Report
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, FollowCarRpt, static_cast<bool>(CM(IsBackSlide)()));
    // FCTA Status
    if (info.dodge_object_id != UINT32_MAX || info.cutin_object_id != UINT32_MAX) {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, FCTAActRpt, 1);
    }
    // RCW Warning
    if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->RCWSelSw == 2) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.RCWWrnng, 2);
    } else if (info.rcw_is_triggered && info.rcw_is_active) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.RCWWrnng, 1);
    }
    // LaneChngSts_HMI
    static uint8_t last_LaneChngSts_HMI = UINT8_MAX;
    static bool start_debounce = false;
    if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {  // wait
        if (MREG_VAL_GET(current_timestamp_s) - info.lane_change_start_timestamp_s >
            CFG_GET(pilot.odd.hnp_inhibit_lane_change_wait_status_time_sec)) {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 2);
        } else {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 1);
            MFF_LOG_WARN("Lane change status is wait within 1.2s, trans to ready!");
        }
    } else if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) {  // processing
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 3);
        if (CM(IsCurrentInPilotActiveState)() ||
            (info.merge_split_turn_signal != 1 &&
             info.merge_split_turn_signal != 2)) {
            if (info.lane_change_direction == 0) {
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr, 1);
            } else if (info.lane_change_direction == 1) {
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr, 2);
            }
        }
    } else if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) {  // return
        if(MREG_VAL_GET(is_lane_change_return) == false) {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 4);
        } else {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 0);
        }
    } else if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::CANCEL) {  // cancel
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 0);
    } else if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE) {  // complete
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 5);
    } else if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::READY) {  // ready
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 1);
    } else {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 0);
        MREG_VAL_GET(is_lane_change_return) = true;
    }


    MFF_LOG_DEBUG("Lanechange lane_change_status is %d, last status is %d",MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI),
    CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(last_npp_lanechange_status) : MREG_VAL_GET(last_cpp_lanechange_status));
    // off/ready -> wait, deounce 7s
     if (((last_LaneChngSts_HMI == 0 || last_LaneChngSts_HMI == 1) &&
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI) == 2) ||
        (start_debounce && MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI) == 2)){
        start_debounce = true;
        MREG_VAL_GET(lanechange_start_wait_count) += 1;
        // planning right/left Lanechange fail because of insufficient space
        if ((info.lane_change_condition_detail == 5 || info.lane_change_condition_detail == 6) &&
            MREG_VAL_GET(lanechange_start_wait_count) == config.lanechange_fail_debounce_count){
            MFF_LOG_WARN("Lanechange fail because of insufficient space!, lane_change_condition_detail is %d",info.lane_change_condition_detail);
            MREG_VAL_SET(lanechange_fail_nospace, true);
        }
    }
    // if not in wait, then reset this debounce
    else if(MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI) != 2){
        start_debounce = false;
        MREG_VAL_GET(lanechange_start_wait_count) = 0;
    }

    last_LaneChngSts_HMI = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI);

    // LaneChangeFailed
    if (info.lane_change_fail_reason < 16) MFF_LOG_INFO("LaneChangeFailed In MPilot Active!!!!\n");

    if (info.lane_change_fail_reason == 0) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
    } else if (info.lane_change_fail_reason == 1) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({27, MSG_PRIOR.at(27)});
    } else if (info.lane_change_fail_reason == 2) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({26, MSG_PRIOR.at(26)});
    } else if (info.lane_change_fail_reason < 16) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
    }

    static uint64_t radar_inhibit_hnp_lane_change_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
    if(info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT && (8 == info.act_return_reason_detail || 9 == info.act_return_reason_detail)){
        MFF_LOG_INFO("Inhibit HNP Lane Change Due To Radar Once lane_change_status %d, act_return_reason_detail %d!!!!", info.lane_change_status, info.act_return_reason_detail);
    }else{
        radar_inhibit_hnp_lane_change_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
    }
    if((CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)()) && MREG_VAL_GET(current_timestamp_ms) > radar_inhibit_hnp_lane_change_timestamp_ms + 
            CFG_GET( pilot.odd.hnp_radar_inhibit_lane_change_debounce_sec) * SEC_TO_MS){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({39, MSG_PRIOR.at(39)});
        MFF_LOG_INFO("Inhibit HNP Lane Change Due To Radar Send Msg 39!!!");
    }

    if(MREG_VAL_GET(cannot_lane_change)){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
        MFF_LOG_INFO("cannot lane change and send ai_pilot_msg:%d.", MREG_VALMEM_GET(mpilot_report, functioning_warning).front().first);
        MREG_VAL_SET(cannot_lane_change, false);
    }
    
    int32_t objectType = -1;
    if(0 <= info.lane_borrow_object_id){
        MFF_FOR_START (auto& object : MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.ObjectArray_) {
            if (object.ID == (uint64_t)info.lane_borrow_object_id) {
                objectType = object.ObjectType;
                MFF_LOG_INFO("Collision avoidance for objectType %d ", objectType);
                break;
            }
            MFF_FOR_END
        }
    } 

    if((info.hmi_lane_change_type == 20001 || info.hmi_lane_change_type == 20002 || info.hmi_lane_change_type == 20005) && 
        CM(IsCurrentInUNPActiveState)()){
            if((0 == info.lane_change_direction && MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 5) || 
            (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 5 && 1 == info.lane_change_direction)){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({199, MSG_PRIOR.at(199)});
                MFF_LOG_INFO("NP Msg :Send msg 199");
            }
    }

    if (CM(IsConfirmLaneChangeActived)() && MREG_VAL_GET(confirm_lane_change_warning)) {
        if ((1 == info.lane_change_direction) && info.distance_to_ramp_start < 1000 && info.distance_to_ramp_start  > 0 && (3 == info.concrete_request_type || 4 == info.concrete_request_type || 10002 == info.concrete_request_type || 
            (20001 == info.concrete_request_type  && (3 == info.concrete_request_type || 14 == info.concrete_request_type || 15 == info.concrete_request_type)))  ) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({1, MSG_PRIOR.at(1)});
            MFF_LOG_INFO("NP Msg :Send msg 1");
        } else if (0 == info.lane_change_direction && (5 == info.concrete_request_type || 10010 == info.concrete_request_type || 
                  (16 == info.concrete_request_type && 20001 == info.concrete_request_type))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({4, MSG_PRIOR.at(4)});
            MFF_LOG_INFO("NP Msg :Send msg 4");
        } else if (8 == info.hmi_lane_change_type || 9 == info.hmi_lane_change_type || 10 == info.hmi_lane_change_type ||
                   11 == info.hmi_lane_change_type || 12 == info.hmi_lane_change_type || 13 == info.hmi_lane_change_type ||
                   16 == info.hmi_lane_change_type || 17 == info.hmi_lane_change_type || 22 == info.hmi_lane_change_type || 10008 == info.hmi_lane_change_type ||
                   (8 == info.concrete_request_type && (20002 == info.hmi_lane_change_type || 20003 == info.hmi_lane_change_type))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({9, MSG_PRIOR.at(9)});  // faster lane
            MFF_LOG_INFO("NP Msg :Send msg 9");
        } else if (21 == info.hmi_lane_change_type || (20005 == info.hmi_lane_change_type && 7 == info.concrete_request_type)) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({11, MSG_PRIOR.at(11)}); 
            MFF_LOG_INFO("NP Msg :Send msg 11");
        } else if (14 == info.hmi_lane_change_type || ((20004 == info.hmi_lane_change_type  || 20009 == info.hmi_lane_change_type )&& 13 == info.concrete_request_type)) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({13, MSG_PRIOR.at(13)});
        } else if (15 == info.hmi_lane_change_type || ((20005 == info.hmi_lane_change_type || 20010 == info.hmi_lane_change_type) && 10 == info.concrete_request_type) ||
                (true == info.lane_borrow_status && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_TRAFFIC_BARRIER))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({15, MSG_PRIOR.at(15)});
            MFF_LOG_INFO("NP Msg :Send msg 15");
        } else if (10001 == info.hmi_lane_change_type || (20005 == info.hmi_lane_change_type && (5 == info.concrete_request_type || 6 == info.concrete_request_type)) ||
                (true == info.lane_borrow_status && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VEHICLE))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({21, MSG_PRIOR.at(21)});
            MFF_LOG_INFO("NP Msg :Send msg 21");
        } else if (10003 == info.hmi_lane_change_type || (20005 == info.hmi_lane_change_type && 9 == info.concrete_request_type) ||
                (true == info.lane_borrow_status && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VRU))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({23, MSG_PRIOR.at(23)});
            MFF_LOG_INFO("NP Msg :Send msg 23");
        }  else if (info.hmi_lane_change_type != 0) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({7, MSG_PRIOR.at(7)});
            MFF_LOG_INFO("NP Msg :Send msg 7");
        } else {
            MFF_LOG_INFO("Is Confirmed LaneChange Actived no push any MSG_PRIOR.at()");
        }
    } else if (!CM(IsConfirmLaneChangeActived)() &&
               (info.lane_change_status == UINT8_MAX || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::READY)) {
        if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::ENTER_RAMP) {
            if (CM(IsAtRainyNight)() || !CM(Is6V5RSensorSetFullyOK)()) {  // rainy night | failsafe
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({62, MSG_PRIOR.at(62)});
            } 
        } else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::MERGE_MAIN_ROAD) {
            if (CM(IsAtRainyNight)() || !CM(Is6V5RSensorSetFullyOK)()) {  // rainy night | failsafe
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({62, MSG_PRIOR.at(62)});
            } else {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({5, MSG_PRIOR.at(5)});  // leave ramp
                MFF_LOG_INFO("NP MERGE_MAIN_ROAD Msg :Send msg 5");
            }
        } else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::FASTER_LANE || info.hmi_lane_change_type == 10008
            || info.hmi_lane_change_type == 8 || info.hmi_lane_change_type == 9 || info.hmi_lane_change_type == 10 || info.hmi_lane_change_type == 11 
            || info.hmi_lane_change_type == 12 || info.hmi_lane_change_type == 13 || info.hmi_lane_change_type == 16 || info.hmi_lane_change_type == 17
            || info.hmi_lane_change_type == 22 || (8 == info.concrete_request_type && (20002 == info.hmi_lane_change_type || 20003 == info.hmi_lane_change_type))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({10, MSG_PRIOR.at(10)});  // faster lane
            MFF_LOG_INFO("FASTER_LANE Msg :Send msg 10");
        } //else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::AVOID_TRUCK) {
           // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({12, MSG_PRIOR.at(12)});  // avoiding truck
        //} else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::AVOID_MERGE_AREA) {
            //MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({14, MSG_PRIOR.at(14)});  // avoiding merge lane
        //} 
        else if ((info.hmi_lane_change_type == 15) || ((20005 == info.hmi_lane_change_type || 20010 == info.hmi_lane_change_type ) && 10 == info.concrete_request_type) || 
                 ((true == info.lane_borrow_status && !debounce_strategy_manager["Lane_Borrow_Info_COOL"]) && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_TRAFFIC_BARRIER))) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({16, MSG_PRIOR.at(16)});
            MFF_LOG_INFO("NP Msg :Send msg 16");
            if(CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    60);
            }                       // avoiding cone
        } else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::AVOID_BUS_LANE) {
            if (CM(IsAtRainyNight)() || !CM(Is6V5RSensorSetFullyOK)()) {  // rainy night | failsafe
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({62, MSG_PRIOR.at(62)});
            } else {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({20, MSG_PRIOR.at(20)});  // avoiding bus lane
                MFF_LOG_INFO("NP Msg :Send msg 20");
            }
        } else if(((info.hmi_lane_change_type == 3 || info.hmi_lane_change_type == 4 || info.hmi_lane_change_type == 10002) ||  
                   (info.hmi_lane_change_type == 20001 && (3 == info.concrete_request_type || 4 == info.concrete_request_type || 15 == info.concrete_request_type))) && 
                    CM(IsCurrentInUNPActiveState)() && info.lane_change_direction == 1 && info.distance_to_ramp_start < 1000 && info.distance_to_ramp_start > 0 && CM(IsCurrentDrivingOnHighway)()) {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({2, MSG_PRIOR.at(2)});
                MFF_LOG_INFO("NP Msg :Send msg 2");
        } else if ((info.hmi_lane_change_type == 21 || (20005 == info.hmi_lane_change_type && 7 == info.concrete_request_type)) && 
                   CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({12, MSG_PRIOR.at(12)});
                MFF_LOG_INFO("NP Msg :Send msg 12");
        } else if ((info.hmi_lane_change_type == 14 || ((20004 == info.hmi_lane_change_type || 20009 == info.hmi_lane_change_type) && 13 == info.concrete_request_type)) && 
                 CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({14, MSG_PRIOR.at(14)});
            MFF_LOG_INFO("NP Msg :Send msg 14");
        }
        else if (CM(IsUNPDrivingOnUrban)() && (10003 == info.hmi_lane_change_type || 
                (20005 == info.hmi_lane_change_type && 9 == info.concrete_request_type) ||
                ((true == info.lane_borrow_status && !debounce_strategy_manager["Lane_Borrow_Info_COOL"])  && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VRU)) )) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({24, MSG_PRIOR.at(24)});
            MFF_LOG_INFO("NP Msg :Send msg 24");
            if(CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    60);                       // avoiding vru
            }

        } else if (CM(IsUNPDrivingOnUrban)() && (10001 == info.hmi_lane_change_type || 
                    (20005 == info.hmi_lane_change_type && (5 == info.concrete_request_type || 6 == info.concrete_request_type)) ||
                    ((true == info.lane_borrow_status && !debounce_strategy_manager["Lane_Borrow_Info_COOL"]) && (objectType >= -1 && objectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VEHICLE)))) {

            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({31, MSG_PRIOR.at(31)});
            MFF_LOG_INFO("NP Msg :Send msg 31");
            if(CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    60);
            }
                                   // avoiding car
        } else if (debounce_strategy_manager["LaneChane_AIPilotMsgIndcr_46_KEEP"]) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({46, MSG_PRIOR.at(46)});
            MFF_LOG_INFO("NP Msg :Send msg 46");
        } else if (debounce_strategy_manager["LaneChane_AIPilotMsgIndcr_195_KEEP"]) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({195, MSG_PRIOR.at(195)});
            MFF_LOG_INFO("Prepare to move away from the rightmost lane (Lane 1), Msg :Send msg 195")
        } else if (info.hmi_lane_change_type == 10010 || info.hmi_lane_change_type == 5 ||
                   (info.hmi_lane_change_type == 20001 && info.concrete_request_type == 16)){
            if (CM(IsCurrentInUNPActiveState)() && info.lane_change_direction == 0 && CM(IsCurrentDrivingOnHighway)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({5, MSG_PRIOR.at(5)});
                MFF_LOG_INFO("NP Msg :Send msg 5");
            } else {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
                MFF_LOG_INFO("5 Msg :Send msg 8");
            }
        } else if (info.hmi_lane_change_type == 10007 || info.hmi_lane_change_type == 18 || 
                   ((20006 == info.hmi_lane_change_type || 20011 == info.hmi_lane_change_type) && 11 == info.concrete_request_type)) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({20, MSG_PRIOR.at(20)});  // avoiding bus line
            MFF_LOG_INFO("concrete_request_type Msg :Send msg 20");
        } else if (info.hmi_lane_change_type == 10002 || (20001 == info.hmi_lane_change_type && (3 == info.concrete_request_type || 14 == info.concrete_request_type))) {
            if (CM(IsCurrentInUNPActiveState)() &&   info.intersection_passing_direction_all == 1 && CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({73, MSG_PRIOR.at(73)});
                MFF_LOG_INFO("NP Msg :Send msg 73");
            }  else if ((10002 == info.hmi_lane_change_type || (20001 == info.hmi_lane_change_type && (3 == info.concrete_request_type || 14 == info.concrete_request_type))) && 
            CM(IsCurrentInUNPActiveState)() && info.intersection_passing_direction_all == 4 && CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({32, MSG_PRIOR.at(32)});
                MFF_LOG_INFO("NP Msg :Send msg 32");
            }  else if (CM(IsCurrentInUNPActiveState)() && info.intersection_passing_direction_all == 2 && CM(IsUNPDrivingOnUrban)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({66, MSG_PRIOR.at(66)});
                MFF_LOG_INFO("NP Msg :Send msg 66");
            }  else {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
                MFF_LOG_INFO("DEFAULT Msg :Send msg 8");
            }
        }  else if (info.hmi_lane_change_type != 0) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});    // 豁口避让变道 避让右一车道
            MFF_LOG_INFO("hmi_lane_change_type not 0, Msg :Send msg 8");

        } else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::AVOID_TRAFFIC_CONE) {
            // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({16, MSG_PRIOR.at(16)});  // avoiding traffic cone
        } else if (info.lane_change_trigger_reason == (uint8_t)MFF_MCORE::LaneChangeTriggerReason::DEFAULT) {
            if (CM(IsAtRainyNight)() || !CM(Is6V5RSensorSetFullyOK)()) {  // rainy night | failsafe
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({62, MSG_PRIOR.at(62)});
            } else {
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});  // default
                MFF_LOG_INFO("default Msg :Send msg 8");
            }
        }
    } 
    
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto dis_threshold = speed * 5 > 10 ? speed * 5 :10 ;
    // interaction turn left or right
    if (CM(IsUNPDrivingOnUrban)() && info.distance_to_intersection_stop_line_all >= -4.5 && info.distance_to_intersection_stop_line_all <= dis_threshold) {
        if(2 == info.intersection_passing_direction_all ){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({35, MSG_PRIOR.at(35)});
            MFF_LOG_INFO("Interaction Turn Right!");
        }else if(4 == info.intersection_passing_direction_all){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({33, MSG_PRIOR.at(33)});
            MFF_LOG_INFO("Interaction Turn Left!");
        }
    }

    // max acc cant brake or driver override
    if ((CM(IsUNPDrivingOnUrban)()) &&
        (info.traffic_light_info_cannot_stop_comfortably && info.stop_flag) &&
        (MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[54] > 15000) &&
        (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 10)
        ) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
        warning_msg_time_ms_map[54] = MREG_VAL_GET(current_timestamp_ms);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    30);
        MFF_LOG_INFO("Cant stop comfortably!");
    }
    
    if (CM(IsUnpNarrowRoadReminderTrigger)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
        MFF_LOG_INFO("UNP Narrow Road Reminder!");
    }

    if (CM(IsPotentialCollisionRiskTrigger)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({95, MSG_PRIOR.at(95)});
        MFF_LOG_INFO("Potential Collision Risk Warning Reminder!");
    }
    if(CM(IsImageFailSafeTrigger)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
        MFF_LOG_INFO("Image failsafe partial glare weak!");
    }
    
    if(debounce_strategy_manager["RWS_Auto_DrivingFn_Status_Error_KEEP"]) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});
        MFF_LOG_INFO("RWS WARNING MSG : SEND MSG 99");
    } 
    // if(debounce_strategy_manager["PILOT_IMAGE_FAILSAFE_STRONG_REMIND_KEEP"]){
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    //     MFF_LOG_INFO("Image failsafe partial glare strong!");
    // }else if(debounce_strategy_manager["PILOT_IMAGE_FAILSAFE_STRONG_REMIND_TIMING"]){
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    //     MFF_LOG_INFO("Reset image failsafe partial glare hmi_warning_hmi value!");
    // }

    // highway sdnp crossing lane
    if (CM(IsUNPDrivingOnHighway)() &&
         CM(IsSDNPCrossingSolidLaneInHighway)() &&
         (MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[54] > 15000)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
        warning_msg_time_ms_map[54] = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_INFO("SDNP highway crossing solid lane!");
    }

    // fault infos action
    if ((CM(IsUNPDrivingOnUrban)()) &&
         CM(IsUNPPlanningFaultWarning)() &&
         (MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[54] > 15000)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
        warning_msg_time_ms_map[54] = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_INFO("UNP planning FaultWarning!");
    }
    // traffic light fault info
    if ((CM(IsUNPDrivingOnUrban)()) &&
        (info.fault_info_traffic_light_action == "A_TAKEOVER") &&
        MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[56] > 15000) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({56, MSG_PRIOR.at(56)});
        warning_msg_time_ms_map[56] = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_INFO("UNP FaultWarning traffic_light A_TAKEOVER!");
    }

    const auto fault_info_traffic_dis_max = speed * 3 > 30 ? speed * 3 : 30 ;
    const auto fault_info_traffic_dis_min = speed * 1 > 0.0 ? speed * 1 : 0.0 ;
    // unknown traffic light narrow lane
    static bool traffic_failsafe_has_trigger = false; // 保证路口前只激活一次
    if (CM(IsUNPDrivingOnUrban)() &&
        info.fault_info_traffic_light_action == "A_WARNING" &&
        !CM(IsFrontHasCar)() &&
        info.distance_to_intersection_stop_line_all < fault_info_traffic_dis_max &&
        info.distance_to_intersection_stop_line_all > fault_info_traffic_dis_min &&
        !traffic_failsafe_has_trigger &&
        MREG_VAL_GET(current_timestamp_ms)-warning_msg_time_ms_map[170] > 15000
        ) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({170, MSG_PRIOR.at(170)});
        warning_msg_time_ms_map[170] = MREG_VAL_GET(current_timestamp_ms);
        if(info.fault_info_traffic_light_action == "A_WARNING") MFF_LOG_INFO("Fault Info traffic_light!");
        traffic_failsafe_has_trigger = true;
    }
    if(info.distance_to_intersection_stop_line_all < 0.0) traffic_failsafe_has_trigger = false;

    // // narrow lane 0620撤销超窄车道需求-shiq
    // static auto narrow_lane_status_1_flag = 0;
    // static auto narrow_lane_status_12_flag = 0;
    // static double narrow_lane_status_1_time = 0;
    // static double narrow_lane_status_12_time = 0;
    // if(CM(IsUNPDrivingOnUrban)()){
    //     if(info.narrow_lane_status == 1 && narrow_lane_status_1_flag == 0){
    //         narrow_lane_status_1_time = MREG_VAL_GET(current_timestamp_ms);
    //         narrow_lane_status_1_flag = 1;
    //     }
    //     if((info.narrow_lane_status == 1 || info.narrow_lane_status == 2)  && narrow_lane_status_12_flag == 0){
    //         narrow_lane_status_12_time = MREG_VAL_GET(current_timestamp_ms);
    //         narrow_lane_status_12_flag = 1;
    //     }
    //     if (info.narrow_lane_status != 1){
    //         narrow_lane_status_1_flag = 0;
    //         narrow_lane_status_1_time = 0;
    //     }
    //     if (info.narrow_lane_status == 0){
    //         narrow_lane_status_12_flag = 0;
    //         narrow_lane_status_12_time = 0;
    //     }
    // }
    // if (CM(IsUNPDrivingOnUrban)() &&
    //     ((info.narrow_lane_status == 1) && ((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_1_time) > 6 * 1000 ) && ((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_1_time) < 10 * 1000 ))){
    //         MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat,
    //                                 60);
    // }

    // if (CM(IsUNPDrivingOnUrban)() &&
    //     ((info.narrow_lane_status == 2) || (((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_12_time) > 10 * 1000 ) && (((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_12_time) < 12 * 1000 ))))){
    //         MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat,
    //                                 30);
    // }


    // if (CM(IsUNPDrivingOnUrban)() &&
    //     (((info.narrow_lane_status == 1) && ((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_1_time) > 6 * 1000 ) && ((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_1_time) < 10 * 1000 ))  ||
    //     ((info.narrow_lane_status == 2) || (((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_12_time) > 10 * 1000 ) && ((MREG_VAL_GET(current_timestamp_ms)-narrow_lane_status_12_time) < 12 * 1000 )))) &&
    //     MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[34] > 15000) {
    //     warning_msg_time_ms_map[34] = MREG_VAL_GET(current_timestamp_ms);
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({34, MSG_PRIOR.at(34)});
    //     MFF_LOG_INFO("Narrow Lane!!");
    // }

    // Interaction stationary for 2 mins because of vru
    if (CM(IsUNPDrivingOnUrban)() && info.intersection_vru_caution_ego_status == 2 && CM(IsVehicleStationaryInInteraction)(CFG_GET( pilot.unp.stationary_for_warning_interaction_sec)) && CM(IsCrossStopLine)() && MREG_VAL_GET(unp_planning_info).stop_flag == false) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({86, MSG_PRIOR.at(86)});
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    30);
        MFF_LOG_INFO("Interaction stationary for 2 mins because of vru!!");
    }

    if (CM(IsUNPDrivingOnUrban)() && info.intersection_vru_caution_ego_status == 2 && CM(IsVehicleStationaryInInteraction)(CFG_GET( pilot.unp.stationary_for_indication_interaction_sec)) && CM(IsCrossStopLine)() && MREG_VAL_GET(unp_planning_info).stop_flag == false) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 7);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                    60);
        MFF_LOG_INFO("CAMsgIndcr Interaction stationary for 10s because of vru!!");
    }
    // Interaction stationary for 2 mins because of car
    if (CM(IsUNPDrivingOnUrban)() &&
        (info.distance_to_intersection_stop_line_all < config.unp.interaction_threshold_distance_m || MREG_VAL_GET(ld_timeout)) &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < 0.5 &&
        !MREG_VAL_GET(collision_risk_info).empty() && 
        CM(IsVehicleStationaryInInteraction)(CFG_GET( pilot.unp.stationary_for_warning_interaction_sec)) && CM(IsCrossStopLine)() && MREG_VAL_GET(unp_planning_info).stop_flag == false) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({86, MSG_PRIOR.at(86)});
        MFF_LOG_INFO("Interaction stationary for 2 mins because of car!!");
    }

    if (CM(IsUNPDrivingOnUrban)() &&
        (info.distance_to_intersection_stop_line_all < config.unp.interaction_threshold_distance_m || MREG_VAL_GET(ld_timeout)) &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < 0.5 &&
        !MREG_VAL_GET(collision_risk_info).empty() &&
        CM(IsVehicleStationaryInInteraction)(CFG_GET( pilot.unp.stationary_for_indication_interaction_sec)) && CM(IsCrossStopLine)() && MREG_VAL_GET(unp_planning_info).stop_flag == false) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 7);
        MFF_LOG_INFO("CAMsgIndcr Interaction stationary for 10s because of car!!");
    }
    // unknown traffic light
    static uint64_t traffic_light_stationary_timestamp_ns = 0;
    if (CM(IsUNPDrivingOnUrban)() &&
        info.distance_to_intersection_stop_line_all < 8.0 && info.distance_to_intersection_stop_line_all >= 0.0 &&
        info.stop_flag &&
        info.traffic_light_info_not_detected_by_perception &&
        CM(IsVehicleStationary)() &&
        !CM(IsFrontHasCar)()) {
        MFF_LOG_INFO("traffic light and dont move! time start");
    }else{
        traffic_light_stationary_timestamp_ns = MREG_VAL_GET(current_timestamp_ns);
    }
    if (MREG_VAL_GET(current_timestamp_ns) > traffic_light_stationary_timestamp_ns + 3 * SEC_TO_NS) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
        MFF_LOG_INFO("Brake due to traffic light and dont move!");
    }

    // traffic light ok but DLP dont move
    static uint64_t traffic_dlp_cant_start_timestamp_ns = 0;
    if (CM(IsUNPDrivingOnUrban)() &&
        info.distance_to_intersection_stop_line_all < 8.0 && info.distance_to_intersection_stop_line_all >= 0.0 &&
        !info.stop_flag &&
        CM(IsVehicleStationary)() &&
        !CM(IsFrontHasCar)()){
        MFF_LOG_INFO("traffic light ok but dlp dont start ");
    }else{
        traffic_dlp_cant_start_timestamp_ns = MREG_VAL_GET(current_timestamp_ns);
    }
    if (MREG_VAL_GET(current_timestamp_ns) > traffic_dlp_cant_start_timestamp_ns + CFG_GET( pilot.unp.traffic_ok_dlp_cant_move_sec) * SEC_TO_NS &&
        MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[7] > 15000) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 7);
        MFF_LOG_INFO("Traffic light ok but DLP cant start!");
        warning_msg_time_ms_map[7] = MREG_VAL_GET(current_timestamp_ms);
    }

    // // interaction avoidance
    // static uint64_t warning_34_interaction_avoidance_timer = 0;
    // if (CM(IsUNPDrivingOnUrban)() &&
    //     info.dodge_object_id &&
    //     info.lateral_dodge_info_distance < 0.35 &&
    //     (MREG_VAL_GET(current_timestamp_ms)-warning_34_interaction_avoidance_timer > 5000)) {
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({61, MSG_PRIOR.at(61)});
    //     warning_34_interaction_avoidance_timer = MREG_VAL_GET(current_timestamp_ms);
    //     MFF_LOG_INFO(" Interaction Avoidance!");
    // }

    // collision avoidance
    if (CM(IsUNPDrivingOnUrban)()) {
        bool od_collision_warn_exist = false;
        const auto& collision_info = MREG_VAL_GET(collision_risk_info);
        static auto barrier_msg_time = 0; 
        MFF_FOR_START (auto& info : collision_info) {
            if(4 == info.collision_risk){
                MFF_FOR_START (auto& object : MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.ObjectArray_) {
                    if (object.ID == info.object_id) {
                        if(object.ObjectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VEHICLE){ // vehicle
                            // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({47, MSG_PRIOR.at(47)});
                            // MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                            //     planning_control.pla_con_ap_confidence_struct
                            //         .APConfidenceInfoStruct_.APConfiRat, 30);
                            MFF_LOG_INFO("Collision avoidance for Vehicle!");
                        }else if(object.ObjectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VRU){ // vru
                            //MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({50, MSG_PRIOR.at(50)});
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 30);
                            MFF_LOG_INFO("Collision avoidance for VRU!");
                        } 
                        if(object.ObjectType == maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_TRAFFIC_BARRIER && (MREG_VAL_GET(current_timestamp_ms) - barrier_msg_time > 15 * SEC_TO_MS)){ // static barrier
                            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({48, MSG_PRIOR.at(48)});
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 30);
                             barrier_msg_time = MREG_VAL_GET(current_timestamp_ms);
                            MFF_LOG_INFO("Collision avoidance for Static Barrier!");
                        }
                        break;
                    }
                    MFF_FOR_END
                }
            }
            if(info.collision_risk >= 3){
                od_collision_warn_exist = true;
            }
            MFF_FOR_END
        }
        static uint8_t ref_smoothing_count = 0;
        if(od_collision_warn_exist &&
           MREG_VAL_GET(unp_planning_info).distance_to_intersection_stop_line_all < 5.0 &&
           !MREG_VAL_GET(unp_planning_info).is_smoothing_successful){
            if(ref_smoothing_count < 10) ref_smoothing_count ++;
        } else{
            ref_smoothing_count = 0;
        }

        if(ref_smoothing_count >= 5 &&
            MREG_VAL_GET(current_timestamp_ms) - warning_msg_time_ms_map[34] > 15000) {
            warning_msg_time_ms_map[34] = MREG_VAL_GET(current_timestamp_ms);
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({34, MSG_PRIOR.at(34)});
        }

    }


    // lane change return
    if ((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && info.lane_change_return_flag &&
        info.lane_change_status != UINT8_MAX && CM(IsNPAutoLaneChangeReturn)()) {
        //2025/02/18 不发送AIPilotMsgIndcr_43
        // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({43, MSG_PRIOR.at(43)});
        MFF_LOG_INFO("Lane change returning!");
    }
    if(CM(IsUNPDrivingOnUrban)()){
        if(MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM) ||
           MREG_VALMEM_GET(double_confirm, cancel_intersection_turn_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({59, MSG_PRIOR.at(59)});
            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 60);
            MFF_LOG_INFO("Lane change need comfirm!");
            MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) = static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NONE);
            MREG_VALMEM_GET(double_confirm, cancel_intersection_turn_stage) = static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NONE);
        }else if(MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_CONFIRM)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({60, MSG_PRIOR.at(60)});
            MFF_LOG_INFO("Lane change cancel with comfirm!");
            MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) = static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NONE);
        }else if(MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_NEED_CONFIRM)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({53, MSG_PRIOR.at(53)});
            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 60);
            MFF_LOG_INFO("Lane change off route need comfirm!");
            MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) = static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NONE);
        }else if(MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_WITH_DOUBLE_CONFIRM)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({74, MSG_PRIOR.at(74)});
            MFF_LOG_INFO("Lane change off route with double comfirm!");
            MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) = static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NONE);
        }
    }

    // recommended to change lanes manually (the current environment is complex).
    if(debounce_strategy_manager["UNP_LaneChangeNotSuccessful_BeforeLatestPoint_KEEP"] && 
      !debounce_strategy_manager["UNP_LaneChangeNotSuccessful_BeforeLatestPoint_COOL"]) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({39, MSG_PRIOR.at(39)});
        MFF_LOG_WARN("Recommended to change lanes manually!!");
    }

    // Yaw Cruise Prompt, Off map.
    if(debounce_strategy_manager["UNP_Vehicle_Off_Map_Path_KEEP"] && 
      !debounce_strategy_manager["UNP_Vehicle_Off_Map_Path_COOL"]) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({192, MSG_PRIOR.at(192)});
        MFF_LOG_WARN("Vehicle has deviated from its intended path.");
    }

    // missing lane change point
    if ((CM(IsUNPDrivingOnUrban)()) && info.lc_need_warning &&
         (MREG_VAL_GET(current_timestamp_ms) > warning_msg_time_ms_map[39] + 15000)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({39, MSG_PRIOR.at(39)});
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 60);
        warning_msg_time_ms_map[39] = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_WARN("UNP Missing lane change point, (%f)m remaining!!", info.lc_map_decision_offset);
    }

    // missing lane change point
    if ((CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)()) && info.lc_need_warning) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({3, MSG_PRIOR.at(3)});
        MFF_LOG_WARN("Missing lane change point, (%f)m remaining!!", info.lc_map_decision_offset);
    }

    // missing lane change point
    if ((CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)()) && debounce_strategy_manager["HIGHWAY_CHANGE_POINT_QUIT_WARNNING"]) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({86, MSG_PRIOR.at(86)});
        MFF_LOG_WARN("Highway Missing lane change point quit warning!!");
    }

    // merge 2in1 warning
    if((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && info.merge_2in1_type){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({46, MSG_PRIOR.at(46)});
        MFF_LOG_WARN("Warning for merge point 2in1!");
    }

    if(CM(IsCurrentInUNPActiveState)() && CM(IsNearServiceAreaOdd)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({163, MSG_PRIOR.at(163)});
        MFF_LOG_WARN("Current Near Service Odd!");
    }


    //发送override弹窗提示
    if (MREG_VAL_GET(debounce_strategy_manager)["Throttle_Override_Keep"] && !MREG_VAL_GET(debounce_strategy_manager)["Throttle_Override_Cool"]) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({55, MSG_PRIOR.at(55)});
        MFF_LOG_INFO("Wanring : Send msg 55_1");
    } 

    if ((CM(IsThrottleOverride)() || CM(IsThrottlePedalInputOverride)()) &&
        (MREG_VAL_GET(driver_request_pilotactive_time_ns) + 3.0 * SEC_TO_NS < NOW_NS)) {
        MREG_VALMEM_SET(throttle_override_setspeed_info, is_current_override, true);
    } else{
        MREG_VALMEM_SET(throttle_override_setspeed_info, is_current_override, false);
    }
    
    // standstill 弹窗提示
    if (MREG_VAL_GET(in_standstill_wait) && (MREG_VAL_GET(cipv_lost_need_warning) || CM(IsCIPVLeaving)())
        && !CM(IsUNPDrivingOnUrban)()) {
        if (MREG_VAL_GET(enter_standstill_by_autohold)) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
        } else {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
        }
    }

    // if (MREG_VAL_GET(in_standstill_wait) && (CM(IsNeedStopWhenUNPDowngrade)() || CM(IsNeedStopWhenCPDowngrade)())) {
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
    //     MFF_LOG_INFO("UNP/CP downgrade to CP/ACC Processing! ");
    // }

    if (MREG_VAL_GET(in_force_stop_standstill_wait) && (CM(IsNeedForceStopWhenUNPDowngrade)() || CM(IsNeedForceStopWhenCPDowngrade)())) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
        MFF_LOG_INFO("UNP/CP downgrade to CP/ACC Finished! ");
    }

    // if(CM(IsVehicleStationary)() && CM(IsCIPVLost)() && MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_UNPACTIVE) &&
    //     (MREG_VAL_GET(current_state) == substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE)||
    //      MREG_VAL_GET(current_state) == substate_get(MFF_MCORE::NAME_STATE_CPACTIVE)) && CM(IsCurrentNearInteractionSupressAutoUpgrade)() &&
    //      !CM(IsFrontHasCar)()){
    //      {
    //         MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
    //         MFF_LOG_INFO("UNP1115 send warning 57");
    //      }
    // }
    //发送降级到ACC弹窗提示
    if (MREG_VAL_GET(current_state) == substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE) &&
        (MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_CPACTIVE) ||
         MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_UNPACTIVE) ||
         MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE) ||
         MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE) ||
         MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE) ||
         MREG_VAL_GET(previous_state) == substate_get(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE)) &&
        send_degration_num_ < 2) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({77, MSG_PRIOR.at(77)});
        send_degration_num_++;
    }
    if (CM(IsCurrentInPilotActiveState)() || (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)())) {
        send_degration_num_ = 0;
    }

    // 超速提示
    if ((!CM(IsUNPDrivingOnUrban)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd >= CFG_GET( pilot.over_speed_warning_kph)) || 
        (CM(IsUNPDrivingOnUrban)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd >= CFG_GET( pilot.unp_over_speed_warning_kph))  ) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});
    }

    //智慧躲闪弹窗提示
    if (info.dodge_direction < 2 &&
        (CM(IsCurrentInPilotActiveState)() || (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)())) &&
        MREG_VAL_GET(current_timestamp_ns) >
            info.last_lane_change_timestamp_ns +
                static_cast<uint64_t>(
                    CFG_GET(pilot.inhibit_avoiding_warning_after_lane_change_sec) *
                    SEC_TO_NS)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({58, MSG_PRIOR.at(58)});
        if (info.truck_overlap_signal == 1) {
            MREG_VALMEM_SET(MFF_RTE_DLPResult_Internal, DspWidthlnCndSts_Veh_HMI,
                            info.dodge_direction == 0 ? 1 : 2);
            MFF_LOG_INFO("DLP signal is received!");
        }
    }

    // VRU提示
    if(CM(IsVRUNeedWarning)() && (CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)())){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({102, MSG_PRIOR.at(102)});
        MFF_LOG_INFO("Warning for VRU!");
    }

    static double msg_67_active_time = 0.0;
    static double msg_67_end_time = 0.0;
    static bool cone_bucket_warn_level_flag = false;
    static int8_t pre_cone_bucket_warn_level = 0;
    if(pre_cone_bucket_warn_level == 0 && info.cone_bucket_warn_level !=0){
        cone_bucket_warn_level_flag = true;
    } else {
        cone_bucket_warn_level_flag = false;
    }
    pre_cone_bucket_warn_level = info.cone_bucket_warn_level;
    
    // 锥桶前接管提示
    if (((CM(IsCurrentInPilotActiveState)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) ||
         ((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && !CM(IsNPLaneChangeInhibitWarning)()) ||
         CM(IsCurrentInACCActiveState)()) && (cone_bucket_warn_level_flag) &&  
        (((MREG_VAL_GET(current_timestamp_ms) - msg_67_end_time > 60 * SEC_TO_MS) && (msg_67_end_time != 0.0)) || (msg_67_active_time == 0.0) )) {
            msg_67_active_time = MREG_VAL_GET(current_timestamp_ms);
            MFF_LOG_INFO("Update msg_67_active_time ");
    } 
    if (MREG_VAL_GET(current_timestamp_ms) - msg_67_active_time < 3000){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({67, MSG_PRIOR.at(67)});
        msg_67_end_time = MREG_VAL_GET(current_timestamp_ms);
    }  

    //摄像头遮挡
    if (!CM(IsFrontCameraNormal)()) {
        if (CM(IsFrontCameraInFault)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({100, MSG_PRIOR.at(100)});  // fault
        } else {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({91, MSG_PRIOR.at(91)});  // block
        }
    }

    if((!CM(Is7V4RSensorSetOK)() || !CM(Is4V4RSensorSetOK)()) && CM(IsUNPDrivingOnUrban)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({91, MSG_PRIOR.at(91)});
    }


    // camera_failsafe warning
    if (CM(Is2VFailSafeNeedWarning)() && CameraStatus::image_failsafe_switch.warning_switch){
        MREG_VAL_GET(is_camera_failsafe_warning) = true;
        MFF_LOG_INFO("Camera failsafe warning!");
    }

    if(MREG_VAL_GET(is_camera_failsafe_warning)){
        if (MREG_VAL_GET(camerafailsafe_warning_frame_count) < 28){
            MREG_VAL_GET(camerafailsafe_warning_frame_count) += 1;
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({34, MSG_PRIOR.at(34)});
            MFF_LOG_INFO("Camera failsafe warning,frame: %d!",
                         MREG_VAL_GET(camerafailsafe_warning_frame_count));
        } else {
            MREG_VAL_GET(camerafailsafe_warning_frame_count) = 28;
            MREG_VAL_GET(is_camera_failsafe_warning) = false;
        }
    }else{
        MREG_VAL_GET(camerafailsafe_warning_frame_count) = 0;
    }

    //雷达遮挡
    if (CM(IsFrontRadarBlocked)()) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({92, MSG_PRIOR.at(92)});
    }
    //雷达故障
    if (CM(IsFrontRadarFault)()) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({100, MSG_PRIOR.at(100)});
    }
    if((MREG_VAL_GET(image_failsafe_strong_status) && (MREG_VAL_GET(image_failsafe_config) >> 1) & 1) && MREG_VAL_GET(image_failsafe_timestamp_us) == 0){
        MREG_VAL_GET(image_failsafe_timestamp_us) = NOW_US;
    }
    // CIPV lost
    if (info.cipv_fn_trigger_timestamp_us != 0 || MREG_VAL_GET(image_failsafe_timestamp_us) != 0){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({91, MSG_PRIOR.at(91)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
        MFF_LOG_INFO("CIPV lost !cipv_fn_trigger_timestamp_us is %ld", info.cipv_fn_trigger_timestamp_us);
    }

    // // CP abnormal lane
    // if (CM(IsCurrentInPilotActiveState)() && CM(IsCpKeepAbnormalLane)()){
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    //     MFF_LOG_INFO("CP abnormal lane trigger !!!");
    // }else if(MREG_VAL_GET(debounce_strategy_manager)["CP_ABNORMAL_LANE_Reset"]){
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    //     MFF_LOG_INFO("CP abnormal lane reset !!!");
    // }

    // // CP abnormal lane
    // if (CM(IsCurrentInPilotActiveState)() && CM(IsCpDegradationInfoAbnormalTrigger)()){
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    //     MFF_LOG_INFO("CP degration abnormal trigger !!!");
    // }else if(MREG_VAL_GET(debounce_strategy_manager)["CP_Degration_Abnormal_Reset"]){
    //     MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    //     MFF_LOG_INFO("CP degration abnormal reset !!!");
    // }

    // MFF_LOG_DEBUG("CP_ABNORMAL_LANE_Reset is %d, CP_Degration_Abnormal_Reset is %d", 
    //     MREG_VAL_GET(debounce_strategy_manager)["CP_ABNORMAL_LANE_Reset"], MREG_VAL_GET(debounce_strategy_manager)["CP_Degration_Abnormal_Reset"]);

    static auto cipv_lost_flag = false;
    if(cipv_lost_flag == false &&  (info.cipv_fn_trigger_timestamp_us != 0 || MREG_VAL_GET(image_failsafe_timestamp_us) != 0)){
        mff::ep33l::main::SendMRCCmd(MRCType::INLANEBRAKE);
        cipv_lost_flag = true;
    } else if(info.cipv_fn_trigger_timestamp_us == 0){
        cipv_lost_flag = false;
    }


    if(CM(IsCameraErrorOvertimeToInLaneBake)()){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Send_Planning_Stop"]){
         mff::ep33l::main::SendMRCCmd(MRCType::INLANEBRAKE);
         MFF_LOG_INFO("camerafailsafe send mrccmd INLANEBRAKE %ld",(uint64_t)MRCType::INLANEBRAKE);
    }




    // 汇流困难二级提醒
    if (info.emergency_warning_in_merge_lc_flag == true){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        // MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
        MFF_LOG_INFO("Emergency warning in merge lc %d", info.emergency_warning_in_merge_lc_flag);
    }

    // LD无输出报警
    if(CM(IsLDNeedWarning)()){
        const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
        MREG_VAL_SET(ld_empty_warning_odo, cur_odo);
        MREG_VAL_SET(ld_empty_frame_count, 0);
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({41, MSG_PRIOR.at(41)});
        MFF_LOG_WARN("LD is empty for 10 frames!");
    }

    // 加速度超限报警, 连续超限2帧才报警
    if (CM(IsPlanningAccNeedWarning)()) {
        MREG_VAL_GET(acc_warning_frame_count) += 1;
    } else {
        MREG_VAL_SET(acc_warning_frame_count, 0);
    }
    if (MREG_VAL_GET(acc_warning_frame_count) >=
        CFG_GET(pilot.warning.accelaration.warning_frame_count_debounce)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({36, MSG_PRIOR.at(36)});
        MFF_LOG_WARN("Accelaration warninig,frame: %u!", MREG_VAL_GET(acc_warning_frame_count));
    }

    if (CM(IsHODErrorOvertime)()){
        MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg) = true;
    }
    if (MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg)){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) ++;
        MFF_LOG_INFO("HOD error overtime, send ai_pilot_msg:98. sent_frame:%d.",
                      MREG_VALMEM_GET(hod_error_report, hod_error_msg_count));
    }
    if(MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) > 100){
        MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = true;
        MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg) = false;
        MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) = 0;
    }

    //collision warning
    if(MREG_VAL_GET(cp_apa_planning_info).rb_collision_level == 1 && CM(IsCurrentInPilotActiveState)()){
        MREG_VAL_GET(is_rb_collision_warning) = true;
    }
    if(MREG_VAL_GET(is_rb_collision_warning)){
        if(MREG_VAL_GET(rb_collision_frame_count) < 30){
            MREG_VAL_GET(rb_collision_frame_count) += 1;
        }else{
            MREG_VAL_GET(rb_collision_frame_count) = 30;
            MREG_VAL_GET(is_rb_collision_warning) = false;
        }
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({36, MSG_PRIOR.at(36)});
        MFF_LOG_INFO("rb_collision warning,frame: %d!",
                            MREG_VAL_GET(rb_collision_frame_count));
    }else{
        MREG_VAL_GET(rb_collision_frame_count) = 0;
    }

    if(MREG_VAL_GET(cp_apa_planning_info).rear_vehicle_collision_level == 1 && CM(IsCurrentInPilotActiveState)()){
        MREG_VAL_GET(is_rear_vehicle_collision_warning) = true;
    }
    if(MREG_VAL_GET(is_rear_vehicle_collision_warning)){
        if(MREG_VAL_GET(rear_vehicle_collision_frame_count) < 30){
            MREG_VAL_GET(rear_vehicle_collision_frame_count) += 1;
        }else{
            MREG_VAL_GET(rear_vehicle_collision_frame_count) = 30;
            MREG_VAL_GET(is_rear_vehicle_collision_warning) = false;
        }
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({51, MSG_PRIOR.at(51)});
        MFF_LOG_INFO("rear_vehicle_collision warning,frame: %d!",
                            MREG_VAL_GET(rear_vehicle_collision_frame_count));
    }else{
        MREG_VAL_GET(rear_vehicle_collision_frame_count) = 0;
    }

    if(CM(IsTrafficlightStartStopFunctionOn)()){
        MFF_LOG_DEBUG("start stop reminder function on.");
        auto start_stop_reminder_braking_msg_flag = MREG_VALMEM_GET(start_stop_reminder_report,start_stop_reminder_braking_msg_flag);
        static auto start_stop_reminder_braking_103_time = 0;
        static auto start_stop_reminder_braking_103_endtime = 0;
        static auto start_stop_reminder_111_time = 0;
        if(CM(IsDirectionNeedToReminder)() &&  MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 0){
            if(MREG_VALMEM_GET(start_stop_reminder_report,start_stop_reminder_braking_msg_flag) == 0 ){
                MREG_VALMEM_SET(start_stop_reminder_report,start_stop_reminder_braking_msg_flag, 1);
                start_stop_reminder_braking_103_time = MREG_VAL_GET(current_timestamp_ms);
            }
            if (MREG_VAL_GET(current_timestamp_ms) - start_stop_reminder_braking_103_time < 3000 ){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({103, MSG_PRIOR.at(103)});
                MFF_LOG_INFO("start_stop_reminder: Passing direction is warning, send msg 103.");
                start_stop_reminder_braking_103_endtime = MREG_VAL_GET(current_timestamp_ms);
            }  else if (MREG_VAL_GET(current_timestamp_ms) - start_stop_reminder_braking_103_endtime > 15 *1000){
                MREG_VALMEM_SET(start_stop_reminder_report,start_stop_reminder_braking_msg_flag, 0);
            }
        }

        static auto start_stop_msg_104_flag = 0 ;
        if(CM(IsRedLightBraking)() && MREG_VALMEM_GET(start_stop_reminder_report, is_vehicle_stationary_status) == 1 && start_stop_msg_104_flag ==0){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({104, MSG_PRIOR.at(104)});
            MREG_VALMEM_SET(start_stop_reminder_report, is_stop_line_red, true);
            start_stop_msg_104_flag = 1;
            MFF_LOG_INFO("start_stop_reminder: red light, vehicle is braking, send msg 104.");
        }
        if(MREG_VALMEM_GET(start_stop_reminder_report, is_vehicle_stationary_status) == 0){
            start_stop_msg_104_flag = 0;
        }

        if(CM(IsGreenLightBraking)() && MREG_VALMEM_GET(start_stop_reminder_report, is_over_speed_status) == 1){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({110, MSG_PRIOR.at(110)});
            MREG_VALMEM_SET(start_stop_reminder_report, is_stop_line_red, true);
            MFF_LOG_INFO("start_stop_reminder: green light is counting, vehicle is braking, send msg 110.");
        }

        if(CM(IsGreenLightOcclusion)() && MREG_VAL_GET(current_timestamp_ms) - start_stop_reminder_111_time > 15000){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({111, MSG_PRIOR.at(111)});
            start_stop_reminder_111_time = MREG_VAL_GET(current_timestamp_ms);
            MFF_LOG_INFO("start_stop_reminder: green light is about over, send msg 111.");
        }

        if(CM(IsVehicleCannotStop)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({112, MSG_PRIOR.at(112)});
            MREG_VALMEM_SET(start_stop_reminder_report, is_stop_line_red, true);
            MFF_LOG_INFO("start_stop_reminder: Vehicle cannot stop, send msg 112.");
        }

        if(CM(IsVehicleAboutStart)() && !MREG_VAL_GET(in_standstill_wait)){
           // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({105, MSG_PRIOR.at(105)});
           // MFF_LOG_INFO("start_stop_reminder: Light turns green. Vehicle is about start, send msg 105.");
        }

        if(CM(IsVehicleAboutStart)() && MREG_VAL_GET(in_standstill_wait)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
            MFF_LOG_INFO("start_stop_reminder: Light turns green. Vehicle is about start in standstill, send msg 57.");
        }

        if(CM(IsTrafficLightBlocked)() && !MREG_VAL_GET(in_standstill_wait)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({105, MSG_PRIOR.at(105)});
            MFF_LOG_INFO("start_stop_reminder: Traffic light is blocked, send msg 105.");
        }

        if(CM(IsTrafficLightBlocked)() && MREG_VAL_GET(in_standstill_wait)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({114, MSG_PRIOR.at(114)});
            MFF_LOG_INFO("start_stop_reminder: Traffic light is blocked over 10s, send msg 114.");
        }

        if(CM(IsVehicleAboutTurning)() && MREG_VAL_GET(in_standstill_wait)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
            MFF_LOG_INFO("start_stop_reminder: Light turns green. Vehicle is about truning in standstill, send msg 57.");
        }
        /*
        if(CM(IsPassingCrossing)() &&
            (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN) ||
            MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN_BLINKING))){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({106, MSG_PRIOR.at(106)});
            MFF_LOG_INFO("start_stop_reminder: Vehicle is passing intersection green light, send msg 106.");
        }
        */
        if(CM(IsPassingCrossing)() && CM(IsCurrentYellowLightOvertime)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({108, MSG_PRIOR.at(108)});
            MFF_LOG_INFO("start_stop_reminder: Vehicle is passing intersection yellow light, send msg 108.");
        }

        if(CM(IsTurnLeftOrRight)() && MREG_VALMEM_GET(start_stop_reminder_report, is_over_speed_status) == 1){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({107, MSG_PRIOR.at(107)});
            MFF_LOG_INFO("start_stop_reminder: Vehicle is about to turning with green light, send msg 107.");
        }
        if  ((MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 7) && !CM(IsVehicleStationary)()){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =2;
        } else if (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 2 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 3 ||
              MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 4 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 5 ||
              MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 6 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 8   ){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =1;
        } else if (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 0 )
        {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =0;
        } else {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =0;
        }
        /*s
        if(((MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 1)
          ||(MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 2)) && CM(IsStopLineCrossLane)()){
            if(CM(IsThrottleOverride)()){
               MREG_VALMEM_SET(start_stop_reminder_report, user_override_before_stopline, true);
            }
        }
        if((MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) > 100.0) ||
           (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < -6.5)){
            MREG_VALMEM_SET(start_stop_reminder_report, user_override_before_stopline, false);
        }*/
    } else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =0;
    }

    //bus lane hmi
    if(CM(IsCurrentInHNPActiveState)() || CM(IsUNPDrivingOnHighway)()){
        SendBusLaneMsg();
    }

    //if(CM(IsFrontWiperNeedReminder)()){
    //    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({54, MSG_PRIOR.at(54)});
    //    MFF_LOG_INFO("frontwiper high level, send msg 54.");
    //}

    // missing merge point
    if ((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && 
        (info.lane_change_warning_at_merge_point)) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({176, MSG_PRIOR.at(176)});
        MFF_LOG_WARN("Missing merge point, (%f)m remaining!!", info.distance_to_merge_point);
    }

    static bool is_last_in_highway = false;
    static bool is_last_in_urban = false;
    auto& last_map_speed = MREG_VAL_GET(last_ddld_map_speed);
    const auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    if(is_last_in_highway && CM(IsCurrentDrivingOnUrban)() && CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({179, MSG_PRIOR.at(179)});
        MFF_LOG_WARN("[hnp to unp] odd 202 TO 201!!");
        // ODD切换重新发送当前速度
        // ProcessDDLDMapSpeed(false);
        const auto& map_speed = GetSpeedLimit(true,false);
        uint8_t target_speed = map_speed.speed;
        last_map_speed = target_speed;
        MREG_VAL_GET(cruise_speed) = -1;
        MFF_LOG_INFO("[hnp to unp] last map speed: %ld.",last_map_speed);
        SendCruiseSpeedAndTimeDistance(MREG_VAL_GET(last_ddld_map_speed),current_cruise_time_distance);
    }
    if(is_last_in_urban && CM(IsCurrentDrivingOnHighway)() && CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({178, MSG_PRIOR.at(178)});
        MFF_LOG_WARN("[unp to hnp] odd 201 TO 202!!");
        // 调用 ProcessDDLDMapSpeed 函数处理限速调整
        // ProcessDDLDMapSpeed(true);
        const auto& map_speed = GetSpeedLimit(true,true);
        uint8_t target_speed = map_speed.speed;
        last_map_speed = target_speed;
        MREG_VAL_GET(cruise_speed) = -1;
        MFF_LOG_INFO("[unp to hnp] last map speed: %ld.",last_map_speed);
        SendCruiseSpeedAndTimeDistance(last_map_speed,current_cruise_time_distance);
    }

    is_last_in_highway = static_cast<bool>(CM(IsCurrentDrivingOnHighway)());
    is_last_in_urban = static_cast<bool>(CM(IsCurrentDrivingOnUrban)());

    if(CM(IsUNPDrivingOnUrban)() && info.traffic_light_info_ambiguous_intersection_caution){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({111, MSG_PRIOR.at(111)});
        MFF_LOG_INFO("UNP traffic light failsafe, send msg 111.");
    }

    if(CM(IsNeedReleaseAcceleratorPedalToRedLight)() && !debounce_strategy_manager["RELEASE_ACCELERATOR_PEDAL_To_RedLight_COOL"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({18, MSG_PRIOR.at(18)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 18")
    }

    //cutin碰撞风险
    if (CM(IsUNPDrivingOnHighway)() && info.is_cutin_takeover_request) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({47, MSG_PRIOR.at(47)});
        MFF_LOG_INFO("Cutin collision risk detected, send msg 47.");
    }

    //溜车提醒
    if(debounce_strategy_manager["SLIP_WAY_WARNING_Delay"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
        MFF_LOG_INFO("IsSlipWay warning, send msg 98 hmi_warning_hmi 3 .");
    }else if(debounce_strategy_manager["CLEAR_SLIP_WAY_WARNING"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MFF_LOG_INFO("IsSlipWay warning, send msg 98 clear hmi_warning_hmi 0 .");
    }

     if(MREG_VAL_GET(debounce_strategy_manager)["CP_Degradation_Warning_Keep"]){
        MFF_LOG_INFO("DegradeFromPlanning, because of %d!!!", info.degradation_info.reason);
        //TriggerEvent(mff::core::main::EVT_DegradeFromPlanning);
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    } else if(MREG_VAL_GET(debounce_strategy_manager)["CP_Degradation_Warning_Timing"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }
    if(CM(IsNeedReleaseAcceleratorPedal)() && !debounce_strategy_manager["RELEASE_ACCELERATOR_PEDAL_COOL"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({18, MSG_PRIOR.at(18)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 18");
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Np_Limited_Msg_Keep"] && !MREG_VAL_GET(is_np_limited_msg_flag)){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({49, MSG_PRIOR.at(49)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 49");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["Np_Limited_Msg_Timing"]){
        MREG_VAL_GET(is_np_limited_msg_flag) = true;
        MFF_LOG_INFO("WARNING MSG : set is_np_limited_msg_flag true");
    }

    static uint8_t np_class_road_last = 0xff; 
    if (MREG_VAL_GET(NPOverSpeedAlertSw) == true && np_class_road_last != MREG_VAL_GET(road_class)) {
        if (MREG_VAL_GET(debounce_strategy_manager)["NP_OverSpeedReminder_Keep"] && 
           !MREG_VAL_GET(debounce_strategy_manager)["NP_OverSpeedReminder_COOL"]) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({82, MSG_PRIOR.at(82)}); 
            np_class_road_last = MREG_VAL_GET(road_class);
            MFF_LOG_INFO("Send NP MSG_PRIOR 82")
        }
    }

    const bool is_hnp = static_cast<bool>(CM(IsCurrentDrivingOnHighway)());                              
    if (MREG_VAL_GET(CPOverSpeedAlertSw) == true && MREG_VAL_GET(cp_class_road_last) != MREG_VAL_GET(road_class) && 
        0 != MREG_VAL_GET(road_class) && 1 != MREG_VAL_GET(road_class) && 6 != MREG_VAL_GET(road_class)) {
        if (MREG_VAL_GET(debounce_strategy_manager)["CP_OverSpeedReminder_Keep"]) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({82, MSG_PRIOR.at(82)});
            MREG_VAL_GET(cp_class_road_last) = MREG_VAL_GET(road_class);  
            MFF_LOG_INFO("Send CP MSG_PRIOR 82")  
        }
    }
    
    //MD 故障降级预提醒
    if(debounce_strategy_manager["UNP_ACTIVE_DEMOTE_MD_REMIND"] || debounce_strategy_manager["HNP_ACTIVE_DEMOTE_MD_REMIND"]){
        MFF_LOG_INFO("UNP_DEMOTE_MD_REMIND MFF_RTE_FunctionResult_Internal AIPilotMsgIndcr 60");
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({60, MSG_PRIOR.at(60)});
    }
    
    //lidar 故障降级预提醒
    if(debounce_strategy_manager["UNP_ACTIVE_DEMOTE_LIDAR_REMIND"]){
        MFF_LOG_INFO("IsUnpRestrainLidarErrorFromMD MFF_RTE_FunctionResult_Internal AIPilotMsgIndcr 60");
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({60, MSG_PRIOR.at(60)});
        if(CM(IsUnpRestrainLeftLidarErrorFromMD)()){
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.LLidarSts = 0x3;
        }
        if(CM(IsUnpRestrainRightLidarErrorFromMD)()){
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info.RLidarSts = 0x3;
        }
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["HMO_Active_Warning_KEEP"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MFF_LOG_INFO("HMO active send hmi level 2");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["HMO_Active_Warning_Timing"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MFF_LOG_INFO("clear hmo active hmi level");
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Approach_Tool_Station_Keep"] && !MREG_VAL_GET(debounce_strategy_manager)["Approach_Tool_Station_Cool"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({189, MSG_PRIOR.at(189)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 189");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["ETCPreferredSwReq_On_Manual_Request_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({59, MSG_PRIOR.at(59)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 59");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["ETCPreferredSwReq_On_ETC_Request_Keep"] ){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({74, MSG_PRIOR.at(74)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 74");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["Etc_Start_Stop_Remind_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({114, MSG_PRIOR.at(114)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 114");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Keep"] && !MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Cool"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({190, MSG_PRIOR.at(190)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 190");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Manual_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({191, MSG_PRIOR.at(191)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 191");
    } 

    if(MREG_VAL_GET(debounce_strategy_manager)["Passing_Toll_Station_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({164, MSG_PRIOR.at(164)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 164");
    } 

       
    //移植原AIPilotMsgIndcr_43
    if((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && (info.lane_change_status == 2) &&
        CM(IsNPAutoLaneChangeReturn)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({161, MSG_PRIOR.at(161)});
            MFF_LOG_INFO("NP_Warning_Msg: Auto lane change return, send msg 161.");
    }
    //驾驶员拨杆取消变道发送文言AIPilotMsgIndcr_162
    if((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && (info.lane_change_status == 2) &&
        CM(IsNPDriverLaneChangeReturn)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({162, MSG_PRIOR.at(162)});
            MFF_LOG_INFO("NP_Warning_Msg: lane_change_cancel, send msg 162.");
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Keep"] && 
        MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Cool"] && CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({65, MSG_PRIOR.at(65)});
        MFF_LOG_INFO("gaode dynamic occupation  send hmi level 65.");
    } 
    // static uint64_t rb_risk_time_stamp = 0;
    // static uint64_t rb_risk_time_stamp_cool = 0;
    // static bool rb_risk_cool = false;
    //RB绕行刹不停AIPilotMsgIndcr_36
    // if ((static_cast<bool>(CM(IsCurrentInNPActiveState)()) && MREG_VAL_GET(unp_planning_info).rb_risk_hmi && !rb_risk_cool)){
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({36, MSG_PRIOR.at(36)});
    //     rb_risk_time_stamp = NOW_S;
    // }
    // if (NOW_S - rb_risk_time_stamp <= 3){
    //     MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({36, MSG_PRIOR.at(36)});
    //     MFF_LOG_INFO("RB Detour BrakeWarning Reminder 36!");
    //     rb_risk_time_stamp_cool = NOW_S;
    // }else if(NOW_S - rb_risk_time_stamp_cool >= 15){
    //     rb_risk_cool = false;
    //     MFF_LOG_INFO("RB Detour BrakeWarning Reminder remove the cooldown.");
    // }else{
    //     rb_risk_cool = true;
    //     MFF_LOG_INFO("RB Detour BrakeWarning Reminder enter to cool.");
    // }
    //RB绕行刹不停AIPilotMsgIndcr_36
    if(MREG_VAL_GET(debounce_strategy_manager)["Rb_Warn_Detour_Brake_Keep"] && !MREG_VAL_GET(debounce_strategy_manager)["Rb_Warn_Detour_Brake_Cool"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({36, MSG_PRIOR.at(36)});
        MFF_LOG_INFO("RB Detour BrakeWarning Reminder 36!");
    }
    if(MREG_VAL_GET(debounce_strategy_manager)["Control_Failsafe_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});
        MFF_LOG_INFO("WARNING MSG 2: SEND MSG 99");
    }
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Warning_Keep"] &&
        !MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Warning_Cool"] && CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({65, MSG_PRIOR.at(65)});
        MFF_LOG_INFO("traffic jam bad send hmi level 65.");
    } 

    //增加异常降级到ACC Beep音2S提醒
    MFF_LOG_DEBUG("NP_Abnormal_Degradation test 0329.");

    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Abnormal_Degradation_Warning_Keep"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MFF_LOG_INFO("NP normal  degradation acc  send hmi level 2");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["NP_Abnormal_Degradation_Warning_Timing"] ) {
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MREG_VAL_GET(abnormal_downgrade_acc_flag) = false;
        MFF_LOG_INFO("clear NP normal  degradation hmi level.");
    }

    /*
    if(MREG_VAL_GET(debounce_strategy_manager)["Warning_Tollpole_Passing_Keep"] && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate)){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({86, MSG_PRIOR.at(86)});
        MFF_LOG_INFO("Warning_Tollpole_Passing SEND MSG 86");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["Warning_Tollpole_Passing_Timing"] ) {
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }
    */  

    if(MREG_VAL_GET(debounce_strategy_manager)["Latest_Lane_Change_Point_Remind_Delay"] && !MREG_VAL_GET(debounce_strategy_manager)["Latest_Lane_Change_Point_Remind_Cool"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({39, MSG_PRIOR.at(39)});
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 60);
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Missing_Ramp_Remind_Delay"] && !MREG_VAL_GET(debounce_strategy_manager)["Missing_Ramp_Remind_Cool"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({3, MSG_PRIOR.at(3)});
    }

    //无反应驾驶员触发3s tbd后，MFF发送3帧AEB信号
    if(debounce_strategy_manager["DMS_No_Reaction_Warnning_Keep"]){
        auto& aebcontrol_msg = MREG_VAL_GET(MAF_RTE_MFFToAEBControlInfo_Internal);
        aebcontrol_msg.reserved3[6] = 0x2;
        MREG_VAL_GET(has_send_aeb_dms_flag) = true;
        MFF_LOG_INFO("DMS no reaction warnning keep send  AEB request: %d",aebcontrol_msg.reserved3[6]);
    } else {
        auto& aebcontrol_msg = MREG_VAL_GET(MAF_RTE_MFFToAEBControlInfo_Internal);
        aebcontrol_msg.reserved3[6] = 0;
        MFF_LOG_DEBUG("发送3帧后,需重置为0. Send  AEB request: %d",aebcontrol_msg.reserved3[6]);

    }

    //无反应驾驶员触发24S后，进入疲劳状态安全停车MRC发送一帧
    if(!MREG_VAL_GET(has_send_mrc_dms_flag) && CM(IsDriverNoReactionMRC)()) {
        mff::ep33l::main::SendMRCCmd(MRCType::INLANEBRAKE);
        MFF_LOG_INFO("DMS no reaction send mrccmd INLANEBRAKE %ld.", (uint64_t)MRCType::INLANEBRAKE);
        MREG_VAL_GET(has_send_mrc_dms_flag) = true;
    }
    //满足条件文言一直发送直至退智驾
    if(CM(IsDriverNoReactionMRC)()) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({90, MSG_PRIOR.at(90)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MFF_LOG_INFO("DMS no reaction NP_Warning_Msg: Safe parking TakeOver Please, send msg 90.send hmi level 2");
    }


    if(MREG_VAL_GET(debounce_strategy_manager)["IsSendRouteOverLimitFiveSeconds"])
    {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({60, MSG_PRIOR.at(60)});
        MFF_LOG_INFO("Send route request exceeds 5 seconds!");
    }

    if(CM(IsCurrentInACCActiveState)() && CM(IsCrossLane)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10 
    && !MREG_VAL_GET(body_report_widget)->CheckIsLeftTurnSignalOn() && !MREG_VAL_GET(body_report_widget)->CheckIsRightTurnSignalOn()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({19, MSG_PRIOR.at(19)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    } else if (MREG_VAL_GET(debounce_strategy_manager)["Crossing_Lane_Timing"] && CM(IsCurrentInACCActiveState)()){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Hands_Off_Delay"] && CM(IsCurrentInACCActiveState)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({19, MSG_PRIOR.at(19)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MFF_LOG_INFO("handsoff send msg 19");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["Hands_On_Timing"] && CM(IsCurrentInACCActiveState)()){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MFF_LOG_INFO("clear handsoff warning 2");
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["Is_ACC_Auto_UpGrade_Keep"]){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({19, MSG_PRIOR.at(19)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        MFF_LOG_INFO("Is_ACC_Auto_UpGrade send msg 19");
    } else if(MREG_VAL_GET(debounce_strategy_manager)["Is_ACC_Auto_UpGrade_Timing"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag) = false;
        MFF_LOG_INFO("clear Is_ACC_Auto_UpGrade send msg 19");
    }                                     

    static bool pre_gear_drive_flag = false;
    if(CM(IsGearDriveApplied)()){
        pre_gear_drive_flag = true;
    } 

    if(CM(IsGearReverseApplied)() && pre_gear_drive_flag && CM(IsCurrentInDDLDUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({245, MSG_PRIOR.at(245)});
        MFF_LOG_INFO("WARNING MSG : SEND MSG 245");
    }

    if(!CM(IsGearDriveApplied)() && pre_gear_drive_flag){
        pre_gear_drive_flag = false;
    }
}

void OvrdStateMPilotFunctionActive::Calculate2V1RErrorWarning(){
    auto& report = MREG_VAL_GET(warning_report);
    static double check_timestamp_s = 0.0;
    if (!CM(IsFrontCameraNormal)()) {
        if (!report.camera_error_flag) {
            report.camera_error_flag = true;
    } 
    }
    if(report.camera_error_flag){
        report.camera_error_time_counter +=
                MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
        MFF_LOG_INFO("Camera error time counter : %f", report.camera_error_time_counter);
    }

    if (!CM(IsFrontRadarNormal)()) {
        if (!report.radar_error_flag) {
            report.radar_error_flag = true;
        } else {
            report.radar_error_time_counter +=
                MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
            MFF_LOG_INFO("Radar error time counter : %f", report.radar_error_time_counter);
        }
    } else if (report.radar_error_flag) {
        report.radar_error_time_counter = 0.0;
        report.radar_error_flag = false;
    }
    check_timestamp_s = MREG_VAL_GET(current_timestamp_s);
};

void OvrdStateMPilotFunctionActive::CalculateLaneBoundaryArraryMissingWarning(){
    auto& report = MREG_VAL_GET(warning_report);
    static double check_timestamp_s = 0.0;
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    static double lane_boundary_arrary_missing_odo = 0.0;
    if(CM(IsCurrentDrivingOnHighway)() && CM(IsCurrentInUNPActiveState)() && CM(IsLaneBoundaryMissingWithCPActivate)() && !MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag)){
        lane_boundary_arrary_missing_odo = cur_odo;
        MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag) = true;
    } else if(CM(IsVehicleStationary)()){
        MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag) = false;
        lane_boundary_arrary_missing_odo = cur_odo;
    } else if(!CM(IsLaneBoundaryMissingWithCPActivate)() &&  MREG_VAL_GET(lane_boundary_arrary_missing_dis)< 140){
        MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag) = false;
        MREG_VAL_GET(lane_boundary_arrary_missing_dis) = 0.0;
    }
    if(MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag)){
         MREG_VAL_GET(lane_boundary_arrary_missing_dis) = cur_odo - lane_boundary_arrary_missing_odo;
    }
    if (MREG_VAL_GET(lane_boundary_arrary_missing_dis) > 140 && lane_boundary_arrary_missing_odo != 0 && !CM(IsLaneChangeOnGoing)())  {
        if (!report.lane_boundary_arrary_missing_flag) {
            report.lane_boundary_arrary_missing_flag = true;
        } else {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
            MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
            report.lane_boundary_arrary_missing_time_count +=
                MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
            MFF_LOG_INFO("lane_boundary_arrary_missing_time_count counter : %f", report.lane_boundary_arrary_missing_time_count);
        }
    }   
    check_timestamp_s = MREG_VAL_GET(current_timestamp_s);
};

void OvrdStateMPilotFunctionActive::CalculateHDCErrorWarning(){
    
    auto& report = MREG_VAL_GET(warning_report);
    static double check_timestamp_s = 0.0;
     if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x40) == 0x40) {
        if (!report.hdc_error_flag) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});
            MFF_LOG_INFO("Send HDC Eorr msg 0x99");
            report.hdc_error_flag = true;
        } else {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});
            report.hdc_error_time_counter +=
                MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
            MFF_LOG_INFO("Hdc error time counter : %f", report.hdc_error_time_counter);
        }
    } else if (report.hdc_error_flag) {
        report.hdc_error_time_counter = 0.0;
        report.hdc_error_flag = false;
    }
    check_timestamp_s = MREG_VAL_GET(current_timestamp_s);
}


void OvrdStateMPilotFunctionActive::Calculate7V4RErrorWarning(){
    auto& report = MREG_VAL_GET(warning_report);
    static double check_timestamp_s = 0.0;
    if (!CM(Is7V4RSensorSetOK)() || !CM(Is4V4RSensorSetOK)()) {
        if (!report.is_7V4R_error_flag) {
            report.is_7V4R_error_flag = true;
    } 
    }
    if (report.is_7V4R_error_flag) {
        report.is_7V4R_error_time_count +=
        MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
        MFF_LOG_INFO("7V4R Camera error time counter : %f", report.is_7V4R_error_time_count);
    }

   
    check_timestamp_s = MREG_VAL_GET(current_timestamp_s);
};

void OvrdStateMPilotFunctionActive::CalculateDriverBeltWarning(){
    auto& report = MREG_VAL_GET(warning_report);
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    static double check_timestamp_s = 0.0;
    if (!CM(IsDriverBeltOk)()) {
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
        if (!report.is_driver_belt_error_flag) {
            report.is_driver_belt_error_flag = true;
        } else {
            report.is_driver_belt_error_time_count +=
                MREG_VAL_GET(current_timestamp_s) - check_timestamp_s;
            MFF_LOG_INFO("driver_belt_error_time_count counter : %f", report.is_driver_belt_error_time_count);
        } 
    } else if (report.is_driver_belt_error_flag) {
        report.is_driver_belt_error_time_count = 0.0;
        report.is_driver_belt_error_flag = false;
    } 
    if(debounce_strategy_manager["IS_DRIVER_BELT_OK_OVER_TIME_QUIT"]){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MFF_LOG_INFO("IsDriverBeltOk clear hmi_warning_hmi ");
    }

   
    check_timestamp_s = MREG_VAL_GET(current_timestamp_s);
};

void OvrdStateMPilotFunctionActive::CalculateDownGradeTime(){
    if(CM(IsGradualDowngradeToManual)() && !MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_flag)) {
        MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_acc_time_ms,0.0);
        MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,0.0);
        MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_manual_time_ms,MREG_VAL_GET(current_timestamp_ms));
        MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_manual_flag,true);
    } else if (CM(IsGradualDowngradeToAcc)() && !MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_flag) && 
            MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) == 0.0){
                MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,0.0);
                MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_acc_time_ms,MREG_VAL_GET(current_timestamp_ms));
                MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_acc_flag,true);
    } else if (CM(IsGradualDowngradeToMRC)() && !MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_flag) && 
            MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) == 0.0 && 
            MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_time_ms) == 0.0){
                MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,MREG_VAL_GET(current_timestamp_ms));
                MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_flag,true);
    }

    if((((MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) < 3 * SEC_TO_MS) || 
        (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_time_ms) < 3 * SEC_TO_MS) || 
       (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_time_ms) < 3 * SEC_TO_MS) )  
        && !CM(IsManuallyTakeOver)()) 
            ){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({99, MSG_PRIOR.at(99)});

    } else if (((MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) < 6 * SEC_TO_MS) || 
        (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_time_ms) < 6 * SEC_TO_MS) || 
        ((MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_time_ms) < 6 * SEC_TO_MS)))  && !CM(IsManuallyTakeOver)()
       ){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({98, MSG_PRIOR.at(98)});
            MFF_LOG_INFO("downgrade 3s-6s :send msg 99 warning_level 2");
    } 
    if((MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_time_ms) > 6 * SEC_TO_MS && MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_time_ms) != 0.0) || 
        CM(IsSpeedOverLimitToMRMInGearReverse)()){
        MREG_VALMEM_SET(mrm_report, is_mrm_triggered, true);
        MREG_VALMEM_SET(mrm_report, is_special_scene_to_mrm_triggered, true);
    }

}

void OvrdStateMPilotFunctionActive::on_enter() {
    MFF_MCORE::StateMPilotFunctionActive::on_enter();
    MREG_VAL_SET(image_failsafe_timestamp_us, 0);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 2);
    MREG_VAL_SET(is_odd_warned, 0);
    MREG_VAL_SET(suppress_direction_light, 0);
    MREG_VAL_SET(has_pilot_been_activated, true);
    send_degration_num_ = 0;
    MREG_VAL_SET(suppress_direction_light, 0);
     MREG_VAL_SET(image_failsafe_timestamp_us, 0);
    MFF_LOG_DEBUG("Entered StateMPilotFunctionActive...\n");
    MREG_VAL_SET(has_pilot_been_activated, true);
    MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag) = false;
    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    //为了防止在进智驾前就已经触发dms驾驶员无反应(value=3)，无法更新时间戳，所以在进智驾更新一次时间戳
    MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) = NOW_NS;
    MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) = NOW_NS;
    MFF_LOG_DEBUG("[临时测试]进智驾更新一次dms驾驶员无反应时间戳.");
}
void OvrdStateMPilotFunctionActive::on_exit() {
    MFF_MCORE::StateMPilotFunctionActive::on_exit();
    MREG_VAL_SET(image_failsafe_timestamp_us, 0);
    send_degration_num_ = 0;
    is_hnp_merge_point_warned_ = false;
    MREG_VAL_SET(suppress_direction_light, 0);
    // When SM quits to OFF because of 2v1r error or throttle-override overtime, MFF also needs to
    // show AIPilotMsgIndcr， not just only AIPiloTIntervQuit_HMI；
    SetHMIDisplayInfo();
    // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({0, MSG_PRIOR.at(0)});
    MREG_VALMEM_SET(warning_report, camera_error_flag, false);
    MREG_VALMEM_SET(warning_report, camera_error_time_counter, 0);
    MREG_VALMEM_SET(warning_report, is_7V4R_error_flag, false);
    MREG_VALMEM_SET(warning_report, is_7V4R_error_time_count, 0);
    MREG_VALMEM_SET(warning_report, is_driver_belt_error_flag, false);
    MREG_VALMEM_SET(warning_report, is_driver_belt_error_time_count, 0);
    MREG_VALMEM_SET(warning_report, radar_error_flag, false);
    MREG_VALMEM_SET(warning_report, radar_error_time_counter, 0);
    MREG_VALMEM_SET(warning_report, hdc_error_flag, false);
    MREG_VALMEM_SET(warning_report, hdc_error_time_counter, 0);
    MREG_VAL_SET(is_camera_failsafe_warning, false);
    MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = false;
    MREG_VALMEM_GET(co_driving_info, is_in_cod_mode) = false;
    MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) = 0;
    MREG_VAL_SET(cannot_lane_change, false);
    MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg) = false;
    MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) = 0;
    MREG_VALMEM_SET(throttle_override_setspeed_info, is_current_override, false);
    MREG_VALMEM_SET(throttle_override_setspeed_info, is_previous_override, false);
    MREG_VAL_GET(soft_off_to_vs) = true;
    MREG_VALMEM_SET(warning_report, lane_boundary_arrary_missing_flag, false);
    MREG_VALMEM_SET(warning_report, lane_boundary_arrary_missing_time_count, 0);
    MREG_VAL_SET(lane_change_missed_flag, false); // 重置掉HNP 错过最晚换道点降级
    

    MREG_VALMEM_GET(abnormal_downgrade_warning, is_exit_from_active) = true;
    SetBits(1, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
    MREG_VAL_GET(abnormal_downgrade_acc_flag) = false;
    MREG_VAL_GET(has_send_mrc_dms_flag) = false;
    MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) = NOW_NS;
    MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) = NOW_NS;
    MFF_LOG_DEBUG("[临时测试]退智驾更新一次dms驾驶员无反应时间戳.");
}

CmResult OvrdStateMPilotFunctionActive::CheckIsReadyLaneChange() {
    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){
        MFF_LOG_INFO("cant lane change because tpms");
        MREG_VAL_SET(tpms_warning_flag, true); 
        return false;
    }
    if (!CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        if (CM(IsAtRainyNight)() || !CM(Is6V5RSensorSetFullyOK)() || !CM(IsMDCanEnterIlc)() ||
            CM(IsLanechangeInhibitedByOddDestination)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
        }
        if (!CM(IsLaneChangeSpeedWithinThreshold)()) {
            if(CM(IsLaneChangeOverSpeed)()){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
            }else{
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({30, MSG_PRIOR.at(30)});
            }

        }
    }

    if (CM(IsLaneChangeSpeedWithinThreshold)() &&
        CM(Is6V5RSensorSetFullyOK)() && CM(IsMDCanEnterIlc)() &&  !CM(IsLanechangeInhibitedByOddDestination)()) {
        return true;
    }
    MFF_LOG_INFO("%s check result is false.", __FUNCTION__);
    return false;
}


bool OvrdStateMPilotFunctionActive::IsUNPReadyLaneChangeLeft() {

    if (MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 5 && CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_type ==1 
        && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_length == 0 && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_restrict_lanes_flag){
        return false;
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){
        MREG_VAL_SET(tpms_warning_flag, true); 
        MFF_LOG_INFO("cant lane change because tpms");
        return false;
    }
    if (CM(IsCurrentInUNPActiveState)() && CM(IsLaneChangeSpeedWithinThreshold)() &&
        !CM(IsSolidLineChangeToLeft)() && !CM(IsVariableLaneChangeToLeft)() && !CM(IsInBorrowLaneChangeToLeft)()) {
        MFF_LOG_INFO("%s is true", __FUNCTION__);
        return true;
    }

    if (CM(IsCurrentInUNPActiveState)() && !CM(IsLaneChangeSpeedWithinThreshold)()) {
        MREG_VAL_SET(interactive_lane_change_fail_reason,
                        static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::LOW_SPEED));
        MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    }

    if (CM(IsCurrentInUNPActiveState)() && CM(IsSolidLineChangeToLeft)()) {
        MREG_VAL_SET(interactive_lane_change_fail_reason,
                        static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::SOLID_LINE));
        MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    }

    if (!CM(Is6V5RSensorSetFullyOK)() ||
            CM(IsLanechangeInhibitedByOddDestination)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
    }
    if (!CM(IsLaneChangeSpeedWithinThreshold)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({30, MSG_PRIOR.at(30)});
    }

    if (CM(IsCurrentInUNPActiveState)() && CM(IsVariableLaneChangeToLeft)() ){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
        //MFF_LOG_INFO("UNP SEND warning 25 because bus lane");
    }

    

    MFF_LOG_INFO("%s is false", __FUNCTION__);
    return false;
}

bool OvrdStateMPilotFunctionActive::IsUNPReadyLaneChangeRight() {
    if (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 5 && CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_type ==1 
        && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_length == 0 && MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_restrict_lanes_flag){
        return false;
    }

    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){
        MREG_VAL_SET(tpms_warning_flag, true); 
        MFF_LOG_INFO("cant lane change because tpms");
        return false;
    }
    if (CM(IsCurrentInUNPActiveState)() && CM(IsLaneChangeSpeedWithinThreshold)() &&
        !CM(IsSolidLineChangeToRight)() && !CM(IsVariableLaneChangeToRight)() && !CM(IsInBorrowLaneChangeToRight)()) {
        MFF_LOG_INFO("%s is true.", __FUNCTION__);
        return true;
    }

    if (CM(IsCurrentInUNPActiveState)() && !CM(IsLaneChangeSpeedWithinThreshold)()) {
        MREG_VAL_SET(interactive_lane_change_fail_reason,
                        static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::LOW_SPEED));
        MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    }

    if (CM(IsCurrentInUNPActiveState)() && CM(IsSolidLineChangeToRight)()) {
        MREG_VAL_SET(interactive_lane_change_fail_reason,
                        static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::SOLID_LINE));
        MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    }

    if (!CM(Is6V5RSensorSetFullyOK)() ||
            CM(IsLanechangeInhibitedByOddDestination)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
    }
    if (!CM(IsLaneChangeSpeedWithinThreshold)()) {
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({30, MSG_PRIOR.at(30)});
    }

     if (CM(IsCurrentInUNPActiveState)() && CM(IsVariableLaneChangeToRight)() ){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({25, MSG_PRIOR.at(25)});
        //MFF_LOG_INFO("UNP SEND warning 25 because bus lane");
    }

    MFF_LOG_INFO("%s is false.", __FUNCTION__);
    return false;
}

void OvrdStateMPilotFunctionActive::ActCPToACC(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("CPToACC");
    SendImFilterInfo("CPToACC");
    mff::ep33l::main::SetFunctionMode(FunctionMode::ACC);
    if (MREG_VALMEM_GET(vehicleservice_info, steering) != 0) {
        SetACCAutoToCPTimer();
        MREG_VAL_SET(downgrade_by_user_action, true);
    }
    if (!CM(IsCPSwitchOn)()){
        MREG_VAL_SET(downgrade_by_user_action, true);
    }
    if (CM(IsHODErrorNeedQuitToACC)()){
        MREG_VALMEM_SET(accautotocp, enable_accautotocp, false);
        MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = false;
        MFF_LOG_WARN("Acc auto upgrade is inhibited by HOD Error!");
    }

    AbnormalDownGradeDecSpeed(event, trans);
}

void OvrdStateMPilotFunctionActive::ActCPToACCAuto(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateMPilotFunctionActive::ActCPToACCAuto(event,trans);
    if(CM(IsInHMOMode)()){
        MREG_VALMEM_GET(abnormal_downgrade_warning, warning_msg_start_timestamp_ms) = MREG_VAL_GET(current_timestamp_ms);
    }
}

void OvrdStateMPilotFunctionActive::AbnormalDownGradeDecSpeed(SMEventPtrT event, SMTransPtrT trans){
    const auto src = trans->src_get();
    if(!(event != nullptr && event->id() == MFF_MCORE::EVT_SteeringOverride) &&
       !(event != nullptr && event->id() == EVT_MPilotDownToAccRequest) &&
       !(CM(IsPilotRetainCrossingLane)() && CM(IsInHMOMode)()) &&
       !(!CM(IsCPSwitchOn)())
       ){
            MREG_VAL_GET(downgrade_dec_cruise_speed_flag) = true;
            MREG_VAL_GET(downgrade_dec_cruise_speed_timestamp_ns) = MREG_VAL_GET(current_timestamp_ns);
            MFF_LOG_INFO("%s trigger, CPToACC inhibit 5s acc auto upgrade!", __FUNCTION__);
       }

    if(!(event != nullptr && event->id() == EVT_MPilotDownToAccRequest) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_CPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_STATECP) && !CM(IsCPSwitchOn)())
       ) {
            MREG_VAL_GET(abnormal_downgrade_acc_flag) = true;
            MFF_LOG_INFO("%s trigger, CP normal down grade acc!", __FUNCTION__);
    }
}

void OvrdStateMPilotFunctionActive::UNPDoubleConfirmLeftAction(SMEventPtrT event, SMTransPtrT trans) {
    /*if (CM(IsInUNPNaviLaneChange)() && (CM(IsInRightLaneChange)()  || (event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation && CM(IsInLeftLaneChange)())) &&
            (MREG_VAL_GET(current_timestamp_ms) >
                MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms) +
                CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS) &&
            CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向右导航变道且当前车道on route距离小于300米,第一次取消导航变道 -> 文言提示需要二次确认
        MREG_VALMEM_SET(double_confirm, last_cancel_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM));
        MFF_LOG_INFO("%s set cancel navi time %f", __FUNCTION__, MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms));
    } else if (CM(IsInUNPNaviLaneChange)() && (CM(IsInRightLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation && CM(IsInLeftLaneChange)())) &&
            (MREG_VAL_GET(current_timestamp_ms) <=
                MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms) +
                CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS) &&
            CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向右导航变道且当前车道on route距离小于300米,第二次取消导航变道 -> 取消导航变道且取消完成时降级CP
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");

        MREG_VALMEM_SET(double_confirm, is_canceling_navi_lane_change, true);
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_CONFIRM));
        MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::DOWNGRADE));
    } else if (CM(IsInUNPNaviLaneChange)() && 
    (CM(IsInRightLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation && CM(IsInLeftLaneChange)())) &&
                CM(IsOnRouteDistanceLevelTwo)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向右导航变道且当前车道on route距离为[300, 500)米 -> 取消导航变道并抑制导航变道5s
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");

        MREG_VALMEM_SET(double_confirm, inhibit_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));

        MREG_VALMEM_SET(double_confirm, is_canceling_navi_lane_change, true);
        MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::INHIBIT_NAVI_LANE_CHANGE));
    } else */if (CM(IsInUNPNaviLaneChange)() && (CM(IsInRightLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation && CM(IsInLeftLaneChange)())) /*&&
                CM(IsOnRouteDistanceLevelThree)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))*/) {
        // 处于向右导航变道且当前车道on route距离大于等于500米 -> 取消导航变道
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");
    }  else if (CM(IsInUNPAutoLaneChange)() && CM(IsInRightLaneChange)() &&
            (NOW_MUNIT > MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration) +
                CFG_GET( pilot.confirm_inhibit_auto_lane_change_duration) )) {
        // 处于向右主动变道，第一次拨杆 -> 取消当前变道并抑制主动变道3s
        MREG_VALMEM_SET(double_confirm, first_cancel_auto_lane_change_duration, NOW_MUNIT);
        MFF_LOG_INFO("%s set first cancel auto time %ld", __FUNCTION__, mff::utils::ms(MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration)).to_int());
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling auto lane change for the first time fail");
    } else if (CM(IsInUNPAutoLaneChange)() && CM(IsInRightLaneChange)() &&
            (NOW_MUNIT <= MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration) +
                CFG_GET(pilot.confirm_inhibit_auto_lane_change_duration))) {
        // 处于向右主动变道，6s内第二次拨杆 -> 取消当前变道并抑制主动变道30s
        MREG_VALMEM_SET(double_confirm, second_cancel_auto_lane_change_duration, NOW_MUNIT);
        MFF_LOG_INFO("%s set second cancel auto time %ld", __FUNCTION__, mff::utils::ms(MREG_VALMEM_GET(double_confirm, second_cancel_auto_lane_change_duration)).to_int());
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling auto lane change for the second time fail");
    }   else if (CM(IsInUNPInteractiveLaneChange)() && (CM(IsInRightLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation && CM(IsInLeftLaneChange)()))) {
        // 处于向右交互式变道的等待/准备状态 -> 取消当前变道
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling interactive lane change fail");
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 && event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) <= 0) {
        // map_turn_signal: 0-无Planning转向灯指令 1-Planning正在打左转向灯 2-Planning正在打右转向灯
        // 前方路口右转已打右转向灯且已到达路口停止线 -> 忽略此次路口右转的取消
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::IGNORE_CANCEL));
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 && event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) > 0 &&
                (MREG_VAL_GET(current_timestamp_ms) > MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms) +
                    CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS)) {
        // 前方路口右转已打右转向灯且未到达路口停止线，第一次拨杆 -> 等待确认是否取消本次路口右转
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM));
        MREG_VALMEM_SET(double_confirm, last_cancel_intersection_turn_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        MFF_LOG_INFO("%s set cancel turn time %f", __FUNCTION__, MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms));
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 && event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) > 0 &&
                (MREG_VAL_GET(current_timestamp_ms) <= MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms) +
                    CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS)) {
        // 前方路口右转已打右转向灯且未到达路口停止线，3s内第二次拨杆 -> 取消本次路口右转并降级CP
        MREG_VALMEM_SET(double_confirm, is_cancel_intersection_turn_success, true);
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_CONFIRM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling right turn fail");
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorLongActivation) && IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             CM(IsLeftLaneOffRoute)() &&
    //             CM(IsLeftRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, left_lane_on_route_distance)) &&
    //             (MREG_VAL_GET(current_timestamp_ms) > MREG_VALMEM_GET(double_confirm, left_confirm_change_to_offroute_lane_start_timestamp_ms) +
    //                 MREG_VALMEM_GET(mff_config, pilot.confirm_change_to_offroute_lane_duration_sec) * SEC_TO_MS)) {
    //     // 左车道为Off Route车道且左车道on route距离小于300米，第一次向左发起交互式变道 -> 文言提示需要二次确认
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         MREG_VAL_SET(interactive_lane_change_fail_reason,
    //             static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::CONFIRM_OFF_ROUTE_LANE));
    //         MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_NEED_CONFIRM));

    //         MREG_VALMEM_SET(double_confirm, left_confirm_change_to_offroute_lane_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MFF_LOG_INFO("%s set confirm change to off route lane time %f",
    //                         __FUNCTION__, MREG_VALMEM_GET(double_confirm, left_confirm_change_to_offroute_lane_start_timestamp_ms));
    //     }
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorLongActivation) &&IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             CM(IsLeftLaneOffRoute)() &&
    //             CM(IsLeftRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, left_lane_on_route_distance)) &&
    //             (MREG_VAL_GET(current_timestamp_ms) <= MREG_VALMEM_GET(double_confirm, left_confirm_change_to_offroute_lane_start_timestamp_ms) +
    //                 MREG_VALMEM_GET(mff_config, pilot.confirm_change_to_offroute_lane_duration_sec) * SEC_TO_MS)) {
    //      // 左车道为Off Route车道且左车道on route距离小于300米，3s内第二次向左发起交互式变道 -> 向左变道且在变道完成时降级CP
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::LEFT);
    //         MFF_LOG_IF(WARN, seq == 0, "send for left interactive lane change fail");

    //         MREG_VALMEM_SET(double_confirm, confirmed_offroute_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, change_offroute_lane_direction, static_cast<uint8_t>(LaneChangeDirection::LEFT));
    //         MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_WITH_DOUBLE_CONFIRM));
    //         MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::DOWNGRADE));
    //     }
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorLongActivation) && IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             ((CM(IsLeftLaneOffRoute)() &&
    //             CM(IsLeftRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelTwo)(MREG_VALMEM_GET(unp_planning_info, left_lane_on_route_distance))) ||
    //             (!CM(IsLeftRCDecisionMorethanCurrent)()))) {  // 目标车道变线次数小于当前车道，直接发起变道
    //     // 左车道为Off Route车道且左车道on route距离在[300, 500)米，向左发起交互式变道 -> 向左变道且抑制导航变道5s
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::LEFT);
    //         MFF_LOG_IF(WARN, seq == 0, "send for left interactive lane change fail");

    //         MREG_VALMEM_SET(double_confirm, need_check_offroute_lane_change_start, true);
    //         MREG_VALMEM_SET(double_confirm, inhibit_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));

    //         MREG_VALMEM_SET(double_confirm, confirmed_offroute_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, change_offroute_lane_direction, static_cast<uint8_t>(LaneChangeDirection::LEFT));
    //         MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::INHIBIT_NAVI_LANE_CHANGE));
    //     }
    }else if (CM(IsInBorrowLaneChangeToRight)()) {
        // 取消向右借道避让
        uint32_t seq = SetLaneChangeCmd(static_cast<LaneChangeType>(19), LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancel right borrow lane change fail");
    }else if ((event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorLongActivation) && IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        // 普通的向左交互式变道
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for left interactive lane change fail");
    } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_LeftIndicatorLongActivation) && !IsUNPReadyLaneChangeLeft() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
            // L:抑制变道，关闭左转向灯
            MREG_VAL_SET(suppress_direction_light, 1);
            MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        }
    }

    MFF_LOG_INFO("ovrd %s called: lane type:%d, lane stage:%d, intersection idrection:%d, intersection stage:%d, ",
                    __FUNCTION__,
                    MREG_VALMEM_GET(unp_planning_info, hmi_lane_change_type),
                    MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage),
                    MREG_VALMEM_GET(unp_planning_info, intersection_passing_direction),
                    MREG_VALMEM_GET(double_confirm, cancel_intersection_turn_stage));
}

void OvrdStateMPilotFunctionActive::UNPDoubleConfirmRightAction(SMEventPtrT event, SMTransPtrT trans) {
    /*if (CM(IsInUNPNaviLaneChange)() && (CM(IsInLeftLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation && CM(IsInRightLaneChangeJ)())) &&
            (MREG_VAL_GET(current_timestamp_ms) >
                MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms) +
                CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS) &&
            CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向左导航变道且当前车道on route距离小于300米,第一次取消导航变道 -> 文言提示需要二次确认
        MREG_VALMEM_SET(double_confirm, last_cancel_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM));
        MFF_LOG_INFO("%s set cancel navi time %f", __FUNCTION__, MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms));
    } else if (CM(IsInUNPNaviLaneChange)() && (CM(IsInLeftLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation && CM(IsInRightLaneChange)())) &&
            (MREG_VAL_GET(current_timestamp_ms) <=
                MREG_VALMEM_GET(double_confirm, last_cancel_navi_lane_change_timestamp_ms) +
                CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS) &&
            CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向左导航变道且当前车道on route距离小于300米,第二次取消导航变道 -> 取消导航变道且取消完成时降级CP
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");
        MREG_VALMEM_SET(double_confirm, inhibit_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        MREG_VALMEM_SET(double_confirm, is_canceling_navi_lane_change, true);
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_CONFIRM));
        MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::DOWNGRADE));
    } else if (CM(IsInUNPNaviLaneChange)() && (CM(IsInLeftLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation && CM(IsInRightLaneChange)())) &&
                CM(IsOnRouteDistanceLevelTwo)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))) {
        // 处于向左导航变道且当前车道on route距离为[300, 500)米 -> 取消导航变道并抑制导航变道5s
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");

        MREG_VALMEM_SET(double_confirm, inhibit_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));

        MREG_VALMEM_SET(double_confirm, is_canceling_navi_lane_change, true);
        MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::INHIBIT_NAVI_LANE_CHANGE));
    } else */if (CM(IsInUNPNaviLaneChange)() && (CM(IsInLeftLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation && CM(IsInRightLaneChange)())) /*&&
                CM(IsOnRouteDistanceLevelThree)(MREG_VALMEM_GET(unp_planning_info, current_lane_on_route_distance))*/) {
        // 处于向左导航变道且当前车道on route距离大于等于500米 -> 取消导航变道
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling navi lane change fail");
    }  else if (CM(IsInUNPAutoLaneChange)() && CM(IsInLeftLaneChange)() &&
            (NOW_MUNIT > MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration) +
                CFG_GET( pilot.confirm_inhibit_auto_lane_change_duration))) {
       // 处于向左主动变道，第一次拨杆 -> 取消当前变道并抑制主动变道3s
        MREG_VALMEM_SET(double_confirm, first_cancel_auto_lane_change_duration, NOW_MUNIT);
        MFF_LOG_INFO("%s set first cancel auto time %ld", __FUNCTION__, mff::utils::ms(MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration)).to_int());
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling auto lane change for the first time fail");
    } else if (CM(IsInUNPAutoLaneChange)() && CM(IsInLeftLaneChange)() &&
            (NOW_MUNIT <= MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration) +
                CFG_GET( pilot.confirm_inhibit_auto_lane_change_duration))) {
        // 处于向左主动变道，6s内第二次拨杆 -> 取消当前变道并抑制主动变道30s
        MREG_VALMEM_SET(double_confirm, second_cancel_auto_lane_change_duration, NOW_MUNIT);
        MFF_LOG_INFO("%s set second cancel auto time %ld", __FUNCTION__, mff::utils::ms(MREG_VALMEM_GET(double_confirm, second_cancel_auto_lane_change_duration)).to_int());
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling auto lane change for the second time fail");
    } else if (CM(IsInUNPInteractiveLaneChange)() && (CM(IsInLeftLaneChange)() || (event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation && CM(IsInRightLaneChange)()))) {
        // 处于向左交互式变道的等待/准备状态 -> 取消当前变道
        MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling interactive lane change fail");
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 && event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) <= 0) {
        // map_turn_signal: 0-无Planning转向灯指令 1-Planning正在打左转向灯 2-Planning正在打右转向灯
        // 前方路口左转/向左调头已打左转向灯且已到达路口停止线 -> 忽略此次路口左转/向左调头的取消
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::IGNORE_CANCEL));
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 && event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) > 0 &&
                (MREG_VAL_GET(current_timestamp_ms) > MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms) +
                    CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS)) {
        // 前方路口左转/向左调头已打左转向灯且未到达路口停止线，第一次拨杆 -> 等待确认是否取消本次路口左转/向左调头
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::NEED_COMFIRM));
        MREG_VALMEM_SET(double_confirm, last_cancel_intersection_turn_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        MFF_LOG_INFO("%s set cancel turn time %f", __FUNCTION__, MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms));
    } else if ((MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 1 || (MREG_VALMEM_GET(unp_planning_info, intersection_map_turn_signal) == 2 && event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorShortActivation)) &&
                MREG_VALMEM_GET(unp_planning_info, distance_to_intersection_stop_line_all) > 0 &&
                (MREG_VAL_GET(current_timestamp_ms) <= MREG_VALMEM_GET(double_confirm, last_cancel_intersection_turn_timestamp_ms) +
                    CFG_GET( pilot.confirm_cancel_turn_and_navi_lane_change_duration_sec) * SEC_TO_MS)) {
        // 前方路口左转/向左调头已打左转向灯且未到达路口停止线，3s内第二次拨杆 -> 取消本次路口左转/向左调头并降级CP
        MREG_VALMEM_SET(double_confirm, is_cancel_intersection_turn_success, true);
        MREG_VALMEM_SET(double_confirm, cancel_intersection_turn_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_CONFIRM));
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::REMOVE_INTERACTIVE, LaneChangeDirection::LEFT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancelling left turn / U-turn fail");
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorLongActivation) && IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             CM(IsRightLaneOffRoute)() &&
    //             CM(IsRightRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, right_lane_on_route_distance)) &&
    //             (MREG_VAL_GET(current_timestamp_ms) > MREG_VALMEM_GET(double_confirm, right_confirm_change_to_offroute_lane_start_timestamp_ms) +
    //                 MREG_VALMEM_GET(mff_config, pilot.confirm_change_to_offroute_lane_duration_sec) * SEC_TO_MS)) {
    //     // 右车道为Off Route车道且右车道on route距离小于300米，第一次向右发起交互式变道 -> 文言提示需要二次确认
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         MREG_VAL_SET(interactive_lane_change_fail_reason,
    //             static_cast<uint8_t>(MFF_MCORE::InteractiveLaneChangeFailReason::CONFIRM_OFF_ROUTE_LANE));
    //         MREG_VAL_SET(start_send_interactive_lane_change_fail_reason_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_NEED_CONFIRM));

    //         MREG_VALMEM_SET(double_confirm, right_confirm_change_to_offroute_lane_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MFF_LOG_INFO("%s set confirm change to off route lane time %f",
    //                         __FUNCTION__, MREG_VALMEM_GET(double_confirm, right_confirm_change_to_offroute_lane_start_timestamp_ms));
    //     }
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorLongActivation) && IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             CM(IsRightLaneOffRoute)() &&
    //             CM(IsRightRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelOne)(MREG_VALMEM_GET(unp_planning_info, right_lane_on_route_distance)) &&
    //             (MREG_VAL_GET(current_timestamp_ms) <= MREG_VALMEM_GET(double_confirm, right_confirm_change_to_offroute_lane_start_timestamp_ms) +
    //                 MREG_VALMEM_GET(mff_config, pilot.confirm_change_to_offroute_lane_duration_sec) * SEC_TO_MS)) {
    //    // 右车道为Off Route车道且右车道on route距离小于300米，3s内第二次向右发起交互式变道 -> 向右变道且在变道完成时降级CP
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::RIGHT);
    //          MFF_LOG_IF(WARN, seq == 0, "send for left interactive lane change fail");
    //         MREG_VALMEM_SET(double_confirm, confirmed_offroute_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, change_offroute_lane_direction, static_cast<uint8_t>(LaneChangeDirection::RIGHT));
    //         MREG_VALMEM_SET(double_confirm, cancel_lane_change_stage, static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::OFF_ROUTE_WITH_DOUBLE_CONFIRM));
    //         MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::DOWNGRADE));
    //     }
    // } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorLongActivation) && IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)() &&
    //             ((CM(IsRightLaneOffRoute)() &&
    //             CM(IsRightRCDecisionMorethanCurrent)() &&
    //             CM(IsOnRouteDistanceLevelTwo)(MREG_VALMEM_GET(unp_planning_info, right_lane_on_route_distance))) ||
    //             (!CM(IsRightRCDecisionMorethanCurrent)()))) { // 目标车道变线次数小于当前车道，直接发起变道
    //     // 右车道为Off Route车道且右车道on route距离在[300, 500)米，向右发起交互式变道 -> 向右变道且抑制导航变道5s
    //     if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change, change_to_off_route)) {
    //         uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::RIGHT);
    //         MFF_LOG_IF(WARN, seq == 0, "send for left interactive lane change fail");

    //         MREG_VALMEM_SET(double_confirm, need_check_offroute_lane_change_start, true);
    //         MREG_VALMEM_SET(double_confirm, inhibit_navi_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));

    //         MREG_VALMEM_SET(double_confirm, confirmed_offroute_lane_change_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    //         MREG_VALMEM_SET(double_confirm, change_offroute_lane_direction, static_cast<uint8_t>(LaneChangeDirection::RIGHT));
    //         MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::INHIBIT_NAVI_LANE_CHANGE));
    //     }
    }else if (CM(IsInBorrowLaneChangeToLeft)()) {
        // 取消向向左借道避让
        uint32_t seq = SetLaneChangeCmd(static_cast<LaneChangeType>(19), LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for cancel left borrow lane change fail");
    } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorLongActivation) && IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        // 普通的向右交互式变道
        uint32_t seq = SetLaneChangeCmd(LaneChangeType::INTERACTIVE, LaneChangeDirection::RIGHT);
        MFF_LOG_IF(WARN, seq == 0, "send for right interactive lane change fail");
    } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_RightIndicatorLongActivation) && !IsUNPReadyLaneChangeRight() && !CM(IsInLeftLaneChange)() && !CM(IsInRightLaneChange)()) {
        if (ENABLE(pilot, lane_change_control, inhibit_and_turn_off_light)) {
            // L:抑制变道，关闭右转向灯
            MREG_VAL_SET(suppress_direction_light, 2);
            MREG_VAL_SET(suppress_direction_light_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
        }
    }

    MFF_LOG_INFO("ovrd %s called: lane type:%d, lane stage:%d, intersection idrection:%d, intersection stage:%d, ",
                __FUNCTION__,
                MREG_VALMEM_GET(unp_planning_info, hmi_lane_change_type),
                MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage),
                MREG_VALMEM_GET(unp_planning_info, intersection_passing_direction),
                MREG_VALMEM_GET(double_confirm, cancel_intersection_turn_stage));
}


void OvrdStateACCActive::Init() {
    actor_cond_add(10, "DowngradeDecCruiseSpeed", SMCOND_TRUE, BUILD_ACTION(DowngradeDecCruiseSpeed();));
}
void OvrdStateACCActive::on_enter() {
    MFF_MCORE::StateACCActive::on_enter();
    if(MFF_MCORE::IsStateCpActive(MREG_VAL_GET(previous_state)) &&
       (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 7 || MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 13 ||
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0xF)){
        SetCruiseSpeedAndTimeDistancefromHNPFake();
        MFF_LOG_INFO("HNPFake to ACC.");
    }
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 3);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 3);
    MREG_VAL_SET(suppress_direction_light, 0);
    MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg) = false;
    MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) = 0;

    MREG_VALMEM_GET(co_driving_info, pre_co_satisfied) = false;
    MREG_VALMEM_GET(co_driving_info, is_in_cod_mode) = false;
    MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame) = 0;

    DowngradeDecCruiseSpeed();

    if(!MREG_VAL_GET(unp_downgrade_force_stop_flag) && (CM(IsNeedForceStopWhenUNPDowngrade)() || CM(IsNeedForceStopWhenCPDowngrade)())){
        MREG_VAL_GET(unp_downgrade_force_stop_flag) = true;
    }

    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_flag) = false;
    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi,0);
}

void OvrdStateACCActive::on_exit() {
    MFF_MCORE::StateACCActive::on_exit();
    MREG_VAL_SET(acc_request_by_user, false);
    MREG_VAL_SET(downgrade_by_user_action, false);
    MREG_VAL_SET(tpms_warning_flag, false);
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,0.0);
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) = 0.0;
}

void OvrdStateCP::Init() {
    actor_cond_add(11, "PilotOverrideSignal", SMCOND_TRUE,
                  BUILD_ACTION(uint8_t val = CM(IsThrottleOverride)() ? 0x6 : 0x4; MREG_VALMEM_SET(
                                   MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, val);));
    actor_cond_add(12, "HMO_Mode", SMCOND_TRUE,
                  BUILD_ACTION(SetAIPilotSysStsInHMO(FunctionMode::CP);));
}

void OvrdStateCP::on_enter() {
    MFF_MCORE::StateCP::on_enter();
    MREG_VAL_SET(current_state, this);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 4);
    SetAIPilotSysStsInHMO(FunctionMode::CP);
    if(!CM(IsTrafficlightStartStopFunctionOn)()){
        SetTraffficFnToPlanning(100);                            //红绿灯启停开关进入cp 若关，向planning发送一次
    }
    SetMFFConfigSwitchToPlanning();
}

void OvrdStateCP::on_exit() {
    MFF_MCORE::StateCP::on_exit();
    MREG_VAL_SET(previous_state, this);
}

void OvrdStateHNPFake::Init() {
    MREG_VAL_SET(hnp_fake_enabled, true);
    actor_evt_add(20, "NaviRerouting",
                  BUILD_CONDITION(!MREG_VAL_GET(is_navigation_rerouting) && CM(IsEnterHNPFakeReady)()),
                  BUILD_ACTION(MREG_VAL_SET(is_navigation_rerouting, true);
                               MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);));
    actor_cond_add(19, "SwitchRoute",
                   BUILD_CONDITION(!MREG_VAL_GET(is_navigation_rerouting) &&
                                   !CM(IsRoutingComplete)() && CM(IsEnterHNPFakeReady)()),
                   BUILD_ACTION(MREG_VAL_SET(is_navigation_rerouting, true);
                                MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);));
    actor_cond_add(100, "UpdateHDMAPSpeed", SMCOND_TRUE, BUILD_ACTION(MREG_VAL_GET(np_mode_switch_info).current_hnp_mode == NPRunningMode::DDLD ? ProcessDDLDMapSpeed(true, true)
                                                                                                                                                : ProcessHDMAPMapSpeed(true, true)));    
    actor_cond_add(21, "HNPOverrideSignal", SMCOND_TRUE,
                   BUILD_ACTION(uint8_t val = CM(IsThrottleOverride)() ? 0x8 : 0x7; MREG_VALMEM_SET(
                                    MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, val);));
    actor_cond_add(12, "HMO_Mode", SMCOND_TRUE,
                  BUILD_ACTION(SetAIPilotSysStsInHMO(FunctionMode::HNP_FAKE);));

    actor_cond_add(12, "Fake_CE_LEVEL", SMCOND_TRUE,
                BUILD_ACTION(MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));));
}

void OvrdStateHNPFake::on_enter() {
    MFF_MCORE::StateHNPFake::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 7);
    SetAIPilotSysStsInHMO(FunctionMode::HNP_FAKE);
}

void OvrdStateHNPFake::on_exit() {
    MFF_MCORE::StateHNPFake::on_exit();
    MREG_VAL_SET(is_navigation_rerouting, false);
}

void OvrdStateUNPFake::Init() {
    MREG_VAL_SET(unp_fake_enabled, true);
    actor_evt_add(20, "NaviRerouting",
                  BUILD_CONDITION(!MREG_VAL_GET(is_navigation_rerouting) && CM(IsEnterUNPFakeReady)()),
                  BUILD_ACTION(MREG_VAL_SET(is_navigation_rerouting, true);
                               MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);));
    actor_cond_add(19, "SwitchRoute",
                   BUILD_CONDITION(!MREG_VAL_GET(is_navigation_rerouting) &&
                                   !CM(IsRoutingComplete)() && CM(IsEnterUNPFakeReady)()),
                   BUILD_ACTION(MREG_VAL_SET(is_navigation_rerouting, true);
                                MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);));
    actor_cond_add(100, "UpdateHDMAPSpeed", SMCOND_TRUE, BUILD_ACTION(MREG_VAL_GET(np_mode_switch_info).current_unp_mode == NPRunningMode::DDLD ? ProcessDDLDMapSpeed(false, true)
                                                                                                                                                : ProcessHDMAPMapSpeed(false, true)));
    actor_cond_add(21, "UNPOverrideSignal", SMCOND_TRUE,
                   BUILD_ACTION(uint8_t val = CM(IsThrottleOverride)() ? 0xE : 0xD; MREG_VALMEM_SET(
                                    MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, val);));
    actor_cond_add(12, "HMO_Mode", SMCOND_TRUE,
                BUILD_ACTION(SetAIPilotSysStsInHMO(FunctionMode::UNP_FAKE);));

    actor_cond_add(12, "Fake_CE_LEVEL", SMCOND_TRUE,
                BUILD_ACTION(MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));));
}

void OvrdStateUNPFake::on_enter() {
    MREG_VAL_SET(current_state, this);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 13);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 13);
    SetAIPilotSysStsInHMO(FunctionMode::UNP_FAKE);
}

void OvrdStateUNPFake::on_exit() {
    MREG_VAL_SET(previous_state, this);
    MREG_VAL_SET(is_navigation_rerouting, false);
}

StateFollowCP::StateFollowCP(const std::string& name) : MFFState(name) {
    actor_cond_add(100, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(RoutineTask()));
}

StateFollowCP& StateFollowCP::instance() {
    static StateFollowCP instance{"StateFollowCP"};
    return instance;
}

void StateFollowCP::on_enter() {
    MREG_VAL_GET(FollowCPReport).follow_car_active  = true;
    MREG_VAL_SET(current_state, this);
    setspeed_timestamp_ms_ = MREG_VAL_GET(current_timestamp_ms);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x4;
    SetAIPilotSysStsInHMO(FunctionMode::CP);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 4);
    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({187, MSG_PRIOR.at(187)});
    MFF_LOG_INFO("[followcar:] active");
    
}
void StateFollowCP::on_exit() {
    auto& highway_config = CFG_GET( pilot);
    const auto& info = MREG_VAL_GET(cp_apa_planning_info);
    MREG_VAL_SET(previous_state, this);
    MREG_VAL_GET(FollowCPReport).follow_car_active  = false;
    MREG_VAL_GET(FollowCPReport).is_followcar_confirm = false;
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
    current_cruise_speed = static_cast<uint8_t>(std::ceil((float)MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd / 5.0) * 5);
    current_cruise_speed = clamp(current_cruise_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,current_cruise_speed);
    SendCruiseSpeedAndTimeDistance(current_cruise_speed,current_cruise_time_distance);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x1;
    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({188, MSG_PRIOR.at(188)});
    MFF_LOG_INFO("[followcar:] exit ReservedSubElement_u8:%d ,CAMsgIndcr %d, AIPilotWrnng_HMI%d ",MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8,MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr),
    MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).warning_info.AIPilotWrnng_HMI );
    //if((info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) &&
    //             (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN)){
        SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
    //}
    MREG_VAL_GET(FollowCPReport).is_followcar_out_of_range = false;
}

// TODO:3s可配置
void StateFollowCP::RoutineTask() {
    if(MREG_VAL_GET(current_timestamp_ms) >= setspeed_timestamp_ms_ + 1 * SEC_TO_MS){
        setspeed_timestamp_ms_ = MREG_VAL_GET(current_timestamp_ms);
        SetCPCruiseSpeedAndTimeDistancebyFollowcar();
    
    }
    auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    auto& highway_config = CFG_GET( pilot);
    const auto& info = MREG_VAL_GET(cp_apa_planning_info);
    if((info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) ||
                 (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN)){
        
        auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
        current_cruise_speed = static_cast<uint8_t>(std::ceil((float)MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd / 5.0) * 5);
        current_cruise_speed = clamp(current_cruise_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,current_cruise_speed);
        SendCruiseSpeedAndTimeDistance(current_cruise_speed,current_cruise_time_distance);
    }
}


void OvrdStateCPActive::Init() {
    if(ENABLE(pilot, cp, hnp_fake) && ENABLE(pilot, cp, unp_fake)){
        auto* state_cp = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATECP);
        auto* state_hnp_fake = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATEHNP_FAKE);
        auto* state_unp_fake = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATEUNP_FAKE);
        substate_add(state_cp);
        substate_add(state_hnp_fake);
        substate_add(state_unp_fake);
        substate_add(&StateFollowCP::instance());
        default_substate_set(state_cp);
        trans_cond_add(state_hnp_fake, state_cp, 0, "HNPFakeToCP",
                       BUILD_CONDITION(
                           (!MREG_VAL_GET(is_navigation_rerouting) && !CM(IsRetainHdmapHnpSatisfied)()) ||
                           (MREG_VAL_GET(is_navigation_rerouting) &&
                            (!CM(IsRetainHNPFakeReady)() || CM(IsHNPNaviReroutingTimeout)()))),
                       BUILD_ACTION(SetCruiseSpeedAndTimeDistancefromHNPFake();));
        trans_cond_add(state_unp_fake, state_cp, 0, "UNPFakeToCP",
                       BUILD_CONDITION(
                           (!MREG_VAL_GET(is_navigation_rerouting) && !CM(IsRetainHdmapUnpSatisfied)() && !CM(IsRetainDdldUnpSatisfied)()) ||
                           (MREG_VAL_GET(is_navigation_rerouting) &&
                            (!CM(IsRetainUNPFakeReady)() || CM(IsUNPNaviReroutingTimeout)()))),
                       nullptr);
        actor_cond_add(60, "6V5RFail",
                       BUILD_CONDITION(!CM(Is6V5RSensorSetFullyOK)() && is_lane_change_normal_),
                       BUILD_ACTION(Process6V5RFail(); is_lane_change_normal_ = false;));
        actor_cond_add(61, "6V5ROK",
                       BUILD_CONDITION(CM(Is6V5RSensorSetFullyOK)() && !is_lane_change_normal_),
                       BUILD_ACTION(is_lane_change_normal_ = true;));
        trans_cond_add(&StateFollowCP::instance(), state_cp, 0, "FollowCPToCP",
                       BUILD_CONDITION(!CM(IsRetainFollowCpSatisfied)()),
                       nullptr);
        trans_evt_add(
            state_cp, &StateFollowCP::instance(), 0, "CPToFollowCP",
            SMCOND_TRUE,
            BUILD_ACTION(MREG_VAL_GET(FollowCPReport).follow_car_active= true;));
    } else if(ENABLE(pilot, cp, hnp_fake)) {
        auto* state_cp = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATECP);
        auto* state_hnp_fake = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATEHNP_FAKE);

        substate_add(state_cp);
        substate_add(state_hnp_fake);
        substate_add(&StateFollowCP::instance());
        default_substate_set(state_cp);
        trans_cond_add(state_hnp_fake, state_cp, 0, "HNPFakeToCP",
                       BUILD_CONDITION(
                           (!MREG_VAL_GET(is_navigation_rerouting) && !CM(IsRetainHdmapHnpSatisfied)()) ||
                           (MREG_VAL_GET(is_navigation_rerouting) &&
                            (!CM(IsRetainHNPFakeReady)() || CM(IsHNPNaviReroutingTimeout)()))),
                       BUILD_ACTION(SetCruiseSpeedAndTimeDistancefromHNPFake();));
        actor_cond_add(60, "6V5RFail",
                       BUILD_CONDITION(!CM(Is6V5RSensorSetFullyOK)() && is_lane_change_normal_),
                       BUILD_ACTION(Process6V5RFail(); is_lane_change_normal_ = false;));
        actor_cond_add(61, "6V5ROK",
                       BUILD_CONDITION(CM(Is6V5RSensorSetFullyOK)() && !is_lane_change_normal_),
                       BUILD_ACTION(is_lane_change_normal_ = true;));
        trans_cond_add(&StateFollowCP::instance(), state_cp, 0, "FollowCPToCP",
                       BUILD_CONDITION(!CM(IsRetainFollowCpSatisfied)()),
                       nullptr);
        trans_evt_add(
            state_cp, &StateFollowCP::instance(), 0, "CPToFollowCP",
            SMCOND_TRUE,
            BUILD_ACTION(MREG_VAL_GET(FollowCPReport).follow_car_active= true;));
        
    }else if(ENABLE(pilot, cp, unp_fake)){
        auto* state_cp = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATECP);
        auto* state_unp_fake = PRODUCE_STATE(MFF_MCORE::NAME_STATE_STATEUNP_FAKE);
        substate_add(state_cp);
        substate_add(state_unp_fake);
        substate_add(&StateFollowCP::instance());
        default_substate_set(state_cp);
        trans_cond_add(state_unp_fake, state_cp, 0, "UNPFakeToCP",
                       BUILD_CONDITION(
                           (!MREG_VAL_GET(is_navigation_rerouting) && !CM(IsRetainHdmapUnpSatisfied)() && !CM(IsRetainDdldUnpSatisfied)()) ||
                           (MREG_VAL_GET(is_navigation_rerouting) &&
                            (!CM(IsRetainUNPFakeReady)() || CM(IsUNPNaviReroutingTimeout)()))),
                       nullptr);

        actor_cond_add(60, "6V5RFail",
                       BUILD_CONDITION(!CM(Is6V5RSensorSetFullyOK)() && is_lane_change_normal_),
                       BUILD_ACTION(Process6V5RFail(); is_lane_change_normal_ = false;));
        actor_cond_add(61, "6V5ROK",
                       BUILD_CONDITION(CM(Is6V5RSensorSetFullyOK)() && !is_lane_change_normal_),
                       BUILD_ACTION(is_lane_change_normal_ = true;));
        trans_cond_add(&StateFollowCP::instance(), state_cp, 0, "FollowCPToCP",
                       BUILD_CONDITION(!CM(IsRetainFollowCpSatisfied)()),
                       nullptr);        
        trans_evt_add(
            state_cp, &StateFollowCP::instance(), 0, "CPToFollowCP",
            SMCOND_TRUE,
            BUILD_ACTION(MREG_VAL_GET(FollowCPReport).follow_car_active= true;));
        
    }
}

void OvrdStateCPActive::on_enter() {
    StateCPActive::on_enter();
    DowngradeDecCruiseSpeed();
    if(!MREG_VAL_GET(unp_downgrade_force_stop_flag) && CM(IsNeedForceStopWhenUNPDowngrade)()){
        MREG_VAL_GET(unp_downgrade_force_stop_flag) = true;
    }
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_flag) = false;
}

void OvrdStateCPActive::Process6V5RFail() {
    const auto& info = MREG_VAL_GET(cp_apa_planning_info);
    // ready or wait
    if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::READY) {
        if (0 == info.lane_change_direction) {  // left
            SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
        } else {  // right
            SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::REMOVE_INTERACTIVE);
        }
    }
}

void OvrdStateCPActive::on_exit(){
    MFF_MCORE::StateCPActive::on_exit();
    MREG_VAL_GET(is_rb_collision_warning) = false;
    MREG_VAL_GET(rb_collision_frame_count) = 0;
    if(CM(IsLaneBoundaryArraryMissingOvertime)()){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }
    MREG_VAL_GET(is_rear_vehicle_collision_warning) = false;
    MREG_VAL_GET(rear_vehicle_collision_frame_count) = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.green_warning =0;
    MREG_VALMEM_SET(warning_report, lane_boundary_arrary_missing_flag, false);
    MREG_VALMEM_SET(warning_report, lane_boundary_arrary_missing_time_count, 0);
    MREG_VAL_GET(lane_boundary_arrary_missing_dis_flag) = false;
    MREG_VAL_GET(lane_boundary_arrary_missing_dis) = 0.0;
    
    MREG_VAL_GET(is_np_limited_msg_flag) = false;
    MREG_VAL_GET(cp_class_road_last) = UINT8_MAX;

    if(CM(IsDownGradeToACCInHmo)()){
       MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag) = true; 
    }
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_acc_time_ms,0.0);
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,0.0);
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_manual_time_ms,0.0);
}

void OvrdStateHNPActive::Init() {
    MFF_MCORE::StateHNPActive::Init();

    actor_cond_add(21, "HNPOverrideSignal", SMCOND_TRUE,
                   BUILD_ACTION(uint8_t val = CM(IsThrottleOverride)() ? 0x8 : 0x7; MREG_VALMEM_SET(
                                    MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, val);));
    actor_cond_add(60, "6V5RFail",
                   BUILD_CONDITION(!CM(Is6V5RSensorSetFullyOK)() && is_lane_change_normal_),
                   BUILD_ACTION(Process6V5RFail(); is_lane_change_normal_ = false;));
    actor_cond_add(61, "6V5ROK",
                   BUILD_CONDITION(CM(Is6V5RSensorSetFullyOK)() && !is_lane_change_normal_),
                   BUILD_ACTION(is_lane_change_normal_ = true;));
    actor_cond_add(12, "HMO_Mode", SMCOND_TRUE,
                  BUILD_ACTION(SetAIPilotSysStsInHMO(FunctionMode::HNP);));
}

void OvrdStateHNPActive::Process6V5RFail(){
    const auto& info = MREG_VAL_GET(hnp_planning_info);
    // (ready or wait) && (auto || interactive)
    if ((info.lane_change_status == 0 || info.lane_change_status == 5) &&
        (info.lane_change_type == 1 || info.lane_change_type == 2)) {
        if (0 == info.lane_change_direction) {  // left
            SetLaneChangeCmd(LaneChangeDirection::LEFT, LaneChangeType::REMOVE_INTERACTIVE);
        } else {  // right
            SetLaneChangeCmd(LaneChangeDirection::RIGHT, LaneChangeType::REMOVE_INTERACTIVE);
        }
    }
}

void OvrdStateHNPActive::on_enter() {
    MFF_MCORE::StateHNPActive::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 7);
    SetAIPilotSysStsInHMO(FunctionMode::HNP);
    MREG_VAL_SET(confirm_lane_change_approved, false);
    MREG_VAL_SET(confirm_lane_change_warning, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 7);
    MREG_VAL_SET(last_lanechange_cancel_time_ms, 0);
    MREG_VAL_SET(last_lanechange_double_cancellation_time_ms, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum, 0);
    MREG_VAL_SET(lane_change_missed_flag, false);
    lane_change_missed_count_ = 0;

    MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag) = false;
}

void OvrdStateHNPActive::on_exit() {
    MFF_MCORE::StateHNPActive::on_exit();
    SendImFilterInfo("NOAToOFF");
    MREG_VAL_SET(hnp_last_ce_level, MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat));  // 保留最后一帧置信度等级用来给hnpfake显示
    MREG_VAL_SET(confirm_lane_change_approved, false);
    MREG_VAL_SET(confirm_lane_change_warning, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum, 0);
    const auto &info = MREG_VAL_GET(hnp_planning_info);
    if (CM(IsDuringNPLaneChange)() || (info.merge_split_turn_signal == 1) ||
        (info.merge_split_turn_signal == 2)) {
        MREG_VAL_SET(hnp_quit_during_lanechange_time_ns, MREG_VAL_GET(current_timestamp_ns));
        MFF_LOG_INFO("HNP quit during lane changing at %lu ns",
                     MREG_VAL_GET(hnp_quit_during_lanechange_time_ns));
    }
    lane_change_missed_count_ = 0;
    if (CM(IsNPPlanningDiagInfoFault)(FunctionMode::HNP)){
        MREG_VALMEM_SET(upgrade_noa_info, npp_fault_downgrade_timestamp_ns, NOW_NS);
        MFF_LOG_WARN("NPPlanningDiagInfoFault!, timestamp:%lu.",
                MREG_VALMEM_GET(upgrade_noa_info, npp_fault_downgrade_timestamp_ns));
    }
    if (CM(IsHNPDiagFaultNeedReminder)()){
        MREG_VALMEM_SET(mpilot_report, hnp_diagfault_remind, true);
        MFF_LOG_INFO("HNP quit because diagfault and fault_type == 7");
    }

    // 重置最晚换道点提醒
    MREG_VAL_GET(hnp_planning_info).lc_need_warning = false;

    if(MREG_VALMEM_GET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited)){
        SetLaneChangeCmd(LaneChangeType::REMOVE_FORBIDDEN_BUS_LANE, LaneChangeDirection::RIGHT);
        MFF_LOG_INFO("Exit HNP, REMOVE_FORBIDDEN_BUS_LANE");
        MREG_VALMEM_GET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited) = false;
    }

}

void OvrdStateUNPActive::Init(){
    MFF_MCORE::StateUNPActive::Init();
    actor_remove("RoutineTask");
    actor_cond_add(100, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(RoutineTask();));

    actor_cond_add(12, "HMO_Mode", SMCOND_TRUE,
                BUILD_ACTION(SetAIPilotSysStsInHMO(FunctionMode::UNP);));
}

void OvrdStateUNPActive::on_enter() {
    MFF_MCORE::StateUNPActive::on_enter();
     MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                90);
    // MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 13);                  
    // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 13    );     
    MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) = CM(IsCurrentDrivingOnHighway)() ? 7 : 13;                  
    MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) = CM(IsCurrentDrivingOnHighway)() ? 7 : 13;       

    SetAIPilotSysStsInHMO(FunctionMode::UNP);
    MREG_VAL_SET(confirm_lane_change_approved, false);
    MREG_VAL_SET(confirm_lane_change_warning, false);
    MREG_VAL_SET(last_lanechange_cancel_time_ms, 0);
    MREG_VAL_SET(last_lanechange_double_cancellation_time_ms, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum, 0);

    MREG_VAL_GET(ddld_unp_lane_change_missed_inhibit_flag) = false;
    MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag) = false;
    SetMFFConfigSwitchToPlanning();
    SetActiveRearWheelSwitchToPlanning();
    SendETCSwitchToPlanning();

    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_flag) = false;
    MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_mrc_flag) = false;
}

void OvrdStateUNPActive::on_exit() {
    MFF_MCORE::StateUNPActive::on_exit();
    // MREG_VAL_SET(last_map_speed, 0);
    MREG_VAL_SET(previous_state, this);
    MREG_VAL_SET(unp_last_ce_level, MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat));  // 保留最后一帧置信度等级用来给unpfake显示


    MREG_VAL_SET(odd_timeout_exit_unp_flag,false);
    MREG_VAL_SET(odd_timeout_warning_flag,false);
    MREG_VAL_SET(confirm_lane_change_approved, false);
    MREG_VAL_SET(confirm_lane_change_warning, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum, 0);
    MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
    MREG_VALMEM_SET(double_confirm, off_route_type, static_cast<uint8_t>(MFF_MCORE::OffRouteType::UNKNOWN));
    const auto &info = MREG_VAL_GET(unp_planning_info);
    if(CM(IsDuringNPLaneChange)() || (info.merge_split_turn_signal == 1) ||
        (info.merge_split_turn_signal == 2)){
        MREG_VAL_SET(hnp_quit_during_lanechange_time_ns, MREG_VAL_GET(current_timestamp_ns));
        MFF_LOG_INFO("HNP quit during lane changing at %lu ns",
                     MREG_VAL_GET(hnp_quit_during_lanechange_time_ns));
    }

    SendImFilterInfo("NPToOFF");

    // 退出UNP清除停止线 斑马线 禁停区 路沿 车道线数据
    MREG_VAL_GET(stop_line_report).clear();
    MREG_VAL_GET(lane_center_report).clear();
    MREG_VAL_GET(no_parking_report).clear();
    MREG_VAL_GET(cross_walk_report).clear();
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList.clear();
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.traffic_line_struct.LanepointStruct.LanepointList.clear();
    MREG_VAL_GET(lane_boundary_arrary).LanepointList.clear();
    MREG_VAL_GET(lane_center_arrary).LanepointList.clear();

    // 重置最晚换道点提醒
    MREG_VAL_GET(unp_planning_info).lc_need_warning = false;

    // 记录UNP降级时间
    MREG_VAL_SET(exit_unpactive_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));

    if(CM(IsLidarFailsafeError)()){
       MREG_VAL_GET(is_trigger_lidar_warning) = true; 
    }

    MFF_LOG_INFO("unpactive::onexit IsLidarFailsafeError IS %d, is_trigger_lidar_warning is %d", static_cast<bool>(CM(IsLidarFailsafeError)()), MREG_VAL_GET(is_trigger_lidar_warning));

    // 重置接近服务区ODD
    MREG_VAL_GET(is_near_service_area_odd) = false;
    MREG_VAL_GET(RoadProfileFlag) = 0;
    MREG_VALMEM_SET(warning_report, is_7V4R_error_flag, false);
    MREG_VALMEM_SET(warning_report, is_7V4R_error_time_count, 0);
    MREG_VAL_GET(np_set_speed_flag) = false;
    MREG_VAL_GET(new_speed_limit_flag) = false;
    if(CM(IsLatestLaneChangePointDowngradeDelayTime)() || CM(IsMissingRampDowngradeDelayTime)()){
        MREG_VAL_SET(is_latest_lane_change_point_downgrade, true);
    }

    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_acc_time_ms,0.0);
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_mrc_time_ms,0.0);
    MREG_VALMEM_SET(mff_downgrade_info,downgrade_to_manual_time_ms,0.0);

    if(CM(IsDownGradeToACCInHmo)()){
       MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag) = true; 
    }

}

void OvrdStateUNPActive::RoutineTask() {
    MFF_MCORE::StateUNPActive::RoutineTask();
    if(CM(IsCurrentInUNPActiveState)()){
        auto& info = MREG_VAL_GET(unp_planning_info);
        MFF_LOG_DEBUG("UNP_Warning_Msg: last_npp_lanechange_status% d, lane_change_status%d , stop_flag %d , stop_distance %f ,traffic_light_status %d, b_stop_over_stop_line %d", 
                    MREG_VAL_GET(last_npp_lanechange_status),info.lane_change_status,info.stop_flag,info.time_distance_to_stop_line,
                    info.traffic_light_info_traffic_light_status,info.traffic_light_info_b_stop_over_stopline);
        
        static uint8_t lane_change_status_flag = 0 ;
        if(MREG_VAL_GET(last_npp_lanechange_status) == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && 
            info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) {
            lane_change_status_flag = 1;
        }
        //移植原AIPilotMsgIndcr_43
        if(lane_change_status_flag == 1 && MREG_VAL_GET(unp_function_lane_change_return).DurationForValid(info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN,200)){
            // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({161, MSG_PRIOR.at(161)});
            MFF_LOG_INFO("UNP_Warning_Msg: lane_change_status return, send msg 161.");
        }
        if(info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN){
            lane_change_status_flag = 0;
        }

        if(CM(IsCancelLaneChangeStage)()){
            // MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({162, MSG_PRIOR.at(162)});
            MFF_LOG_INFO("UNP_Warning_Msg: lane_change_cancel, send msg 162.");
        }
        
        if(MREG_VAL_GET(unp_function_slow_down).DurationForValid(static_cast<bool>(CM(IsPlanningUNPBeforeTrafficLightWarning)()),200)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({165, MSG_PRIOR.at(165)});
            MFF_LOG_INFO("UNP_Warning_Msg: slow down, send msg 165.");
        }
        
        if(MREG_VAL_GET(unp_function_green_light).DurationForValid(static_cast<bool>(CM(IsPlanningUNPGreenLight)()),1 * SEC_TO_MS)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({205, MSG_PRIOR.at(205)});
            MFF_LOG_INFO("UNP_Warning_Msg: GreenLight Pass, send msg 205.");
        }

        if(static_cast<bool>(CM(IsPlanningUNPRedLightStop)())){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({206, MSG_PRIOR.at(206)});
            MFF_LOG_INFO("UNP_Warning_Msg: RedLight Stop, send msg 206.");
        }
        bool unp_function_red_light_not_stop_flag = MREG_VAL_GET(unp_function_red_light_not_stop).DurationForValid(static_cast<bool>(CM(IsPlanningUNPRedLightNotStop)()),1 * SEC_TO_MS);
        if(MREG_VAL_GET(unp_function_red_light_not_stop_cooling).SendWithCoolDown(unp_function_red_light_not_stop_flag,15*SEC_TO_MS)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({112, MSG_PRIOR.at(112)});
            MFF_LOG_INFO("UNP_Warning_Msg: RedLight not Stop, send msg 112.");
        }
        if(MREG_VAL_GET(debounce_strategy_manager)["UNP_Uturn_Disable_Warning"]){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({174, MSG_PRIOR.at(174)});
            MFF_LOG_INFO("UNP_Warning_Msg:  not uturn , send msg 174.");
        }
        if(MREG_VAL_GET(debounce_strategy_manager)["UNP_Turn_tnproceted_Warning_Keep"]  && !MREG_VAL_GET(debounce_strategy_manager)["UNP_Turn_tnproceted_Warning_Cooling"]){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({109, MSG_PRIOR.at(109)});
            MFF_LOG_INFO("UNP_Warning_Msg:  turn no light  , send msg 109.");
        }
        if(CM(IsLidarFailsafeWarn)() && CM(IsUNPDrivingOnUrban)()){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({92, MSG_PRIOR.at(92)});
            MFF_LOG_INFO("IsLidarFailsafeWarn: send msg 92.");
        }

        if (!MREG_VALMEM_GET(suppress_reroute_info, cached_route).empty() &&!CM(IsInHighRistArea)()) {
            auto route_id = MREG_VALMEM_GET(suppress_reroute_info, cached_route_id);
            mff::utils::ignore_unused(MFF_MCORE::SendNavigationRoute(route_id));
            MREG_VALMEM_SET(suppress_reroute_info, is_suppress_reroute, false);
            MREG_VALMEM_SET(suppress_reroute_info, cached_route_id, {});
            MREG_VALMEM_SET(suppress_reroute_info, cached_route, {});
        }
    }
    MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt) = CM(IsCurrentDrivingOnHighway)() ? 7 : 13;                  
    MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) = CM(IsCurrentDrivingOnHighway)() ? 7 : 13;    
}

void OvrdStateHNPActive::RoutineTask() {
    MFF_MCORE::StateHNPActive::RoutineTask();
    mff::ep33l::main::ProcessConfirmLaneChangeStatus();

    if(CM(IsDdldHnpRetainLaneChangePointMissedOnce)()){
        lane_change_missed_count_++;
        if(lane_change_missed_count_ >= 5){
            MREG_VAL_SET(lane_change_missed_flag, true);
            lane_change_missed_count_ = 0;
        }
    }else{
        lane_change_missed_count_ = 0;
        MREG_VAL_SET(lane_change_missed_flag, false);
    }

    if (CM(IsHNPDiagFaultNeedReminder)()){
        MREG_VALMEM_SET(mpilot_report, hnp_diagfault_remind, true);
        MFF_LOG_INFO("HNP quit because diagfault and fault_type == 7");
    }

    //ProcessHNPSaftyNvaiMode();

}

void OvrdStateHDMAPHNPActive::Init() {
    MFF_MCORE::StateHDMAPHNPActive::Init();
}

void OvrdStateHDMAPHNPActive::on_enter() {
    MFF_MCORE::StateHDMAPHNPActive::on_enter();
}

void OvrdStateHDMAPHNPActive::on_exit() {
    MFF_MCORE::StateHDMAPHNPActive::on_exit();
}

void OvrdStateHDMAPHNPActive::RoutineTask() {
    ProcessHDMAPMapSpeed(true);
}

void OvrdStateDDLDHNPActive::Init() {
    MFF_MCORE::StateDDLDHNPActive::Init();
}

void OvrdStateDDLDHNPActive::on_exit() {
    MFF_MCORE::StateDDLDHNPActive::on_exit();
    
}

void OvrdStateDDLDHNPActive::RoutineTask() {
    ProcessDDLDMapSpeed(true);
}

void OvrdStateHDMAPUNPActive::Init() {
    MFF_MCORE::StateHDMAPUNPActive::Init();
}
void OvrdStateHDMAPUNPActive::on_enter() {
    MFF_MCORE::StateHDMAPUNPActive::on_enter();
}
void OvrdStateHDMAPUNPActive::on_exit() {
    MFF_MCORE::StateHDMAPUNPActive::on_exit();
}
void OvrdStateHDMAPUNPActive::RoutineTask() {
    MFF_MCORE::StateHDMAPUNPActive::RoutineTask();
    ProcessHDMAPMapSpeed(false);
}

void OvrdStateDDLDUNPActive::Init() {
    MFF_MCORE::StateDDLDUNPActive::Init();
}
void OvrdStateDDLDUNPActive::on_enter() {
    MFF_MCORE::StateDDLDUNPActive::on_enter();
}
void OvrdStateDDLDUNPActive::on_exit() {
    MFF_MCORE::StateDDLDUNPActive::on_exit();
    if(MREG_VAL_GET(HNPSaftyNvaiMode) != 3){
       MREG_VAL_GET(HNPSaftyNvaiMode) = 0;
    }
    MREG_VAL_GET(HNPSaftyNvaiModeActiveflag) = 0;
}
void OvrdStateDDLDUNPActive::RoutineTask() {
    MFF_MCORE::StateDDLDUNPActive::RoutineTask();

    static bool is_last_in_highway = false;
    static uint64_t switch_odd_timestamp_ms = 0;
    if(is_last_in_highway && !CM(IsCurrentDrivingOnHighway)()){
        switch_odd_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        
        MFF_LOG_WARN("[sdnp] odd 202 TO !202!!");
    }

    is_last_in_highway = static_cast<bool>(CM(IsCurrentDrivingOnHighway)());

    if(MREG_VAL_GET(current_timestamp_ms) > switch_odd_timestamp_ms + 5 * SEC_TO_MS){
        ProcessDDLDMapSpeed(false);
    }

    //动态施工限速
    MFF_LOG_DEBUG("[0319 TEST]DynamicConstruction. ");
    
    const auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Delay"] && !MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn &&
        !MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn){
        MREG_VAL_GET(cruise_speed) = -1;
        const int target_speed_last = MREG_VAL_GET(target_speed_last);
        int target_speed = 100;
        MFF_LOG_INFO("IsDynamicConstruction daylight is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
        
    }
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Delay"] && (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn ||
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn)){
        MREG_VAL_GET(cruise_speed) = -1;
        const int target_speed_last = MREG_VAL_GET(target_speed_last);
        int target_speed = 80;
        MFF_LOG_INFO("IsDynamicConstruction night is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
    }

    //动态施工恢复 NP_No_Dynamic_Occupation_Warning_Delay
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_No_Dynamic_Occupation_Warning_Delay"]) {
        MREG_VAL_GET(cruise_speed) = -1;
        SendCruiseSpeedAndTimeDistance(MREG_VAL_GET(last_ddld_map_speed), current_cruise_time_distance);
        MREG_VAL_GET(last_dynamic_occupation_flag) = false;
        MFF_LOG_INFO("驶出施工路断后,重新计算一次限速. last_ddld_map_speed: %ld",MREG_VAL_GET(last_ddld_map_speed));
    }

    //HNP柔和调速
    MFF_LOG_DEBUG("HNP rou he set speed , drive_style_val:%d ,IsUNPDrivingOnHighway is %d,(np_set_speed_flag) : %d",
                    MREG_VAL_GET(drive_style_val), (bool)CM(IsUNPDrivingOnHighway)(), MREG_VAL_GET(np_set_speed_flag) );

    if(MREG_VAL_GET(l3_vehicle_infor_decelerate) && CM(IsUNPDrivingOnHighway)() && 1 == MREG_VAL_GET(drive_style_val) && 
        !MREG_VAL_GET(np_set_speed_flag) ){

        if(MREG_VAL_GET(debounce_strategy_manager)["HNP_Fog_Set_Speed_Delay"] && MREG_VAL_GET(target_speed_last) > 80){
            MREG_VAL_GET(cruise_speed) = -1;
            const int target_speed_last = MREG_VAL_GET(target_speed_last);
            int target_speed = 80;
            MFF_LOG_INFO("HNP_Fog_Set_Speed_Delay is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
            SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

        } else if(MREG_VAL_GET(debounce_strategy_manager)["HNP_Wiper_Set_Speed_Delay"] && MREG_VAL_GET(target_speed_last) > 110){
            MREG_VAL_GET(cruise_speed) = -1;
            const int target_speed_last = MREG_VAL_GET(target_speed_last);
            int target_speed = 110;
            MFF_LOG_INFO("HNP_Wiper_Set_Speed_Delay is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
            SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

        } else if(MREG_VAL_GET(debounce_strategy_manager)["HNP_Beam_Set_Speed_Delay"] && MREG_VAL_GET(target_speed_last) > 110){
            MREG_VAL_GET(cruise_speed) = -1;
            const int target_speed_last = MREG_VAL_GET(target_speed_last);
            int target_speed = 110;
            MFF_LOG_INFO("HNP_Beam_Set_Speed_Delay is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
            SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);

        }

    }

    //交通拥堵降速
    MFF_LOG_DEBUG("[0331 TEST] NP_Traffic_Jam_Delay ");
    // static bool last_traffic_jam_timing = false;
    
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Delay"] && !MREG_VAL_GET(new_speed_limit_flag)){
        MREG_VAL_GET(cruise_speed) = -1;
        const int target_speed_last = MREG_VAL_GET(target_speed_last);
        int target_speed = 55;
        if(target_speed_last <= 70) {
            target_speed = 60;
        } else {
            target_speed = target_speed_last - 10;
        }
        // int target_speed = std::min<uint8_t>(std::max<uint8_t>(target_speed_last - 10, 60), target_speed_last);
        MFF_LOG_INFO("NP traffic jam bad is trigger, target_speed_last %d target_speed:%d ",target_speed_last, target_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
        SetNaviModeCmd(2);
        MREG_VAL_GET(new_speed_limit_flag) = true;
    }
    // last_traffic_jam_timing = MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Delay"];
    //交通拥堵恢复 NP_No_TrafficJamBad_Warning_Delay
    if(MREG_VAL_GET(debounce_strategy_manager)["NP_No_TrafficJamBad_Warning_Delay"]) {
        MREG_VAL_GET(cruise_speed) = -1;
        SendCruiseSpeedAndTimeDistance(MREG_VAL_GET(last_ddld_map_speed), current_cruise_time_distance);
        MREG_VAL_GET(last_trafficjam_sts_flag) = false;
        MFF_LOG_INFO("交通拥堵恢复后,重新计算一次限速. last_ddld_map_speed: %ld",MREG_VAL_GET(last_ddld_map_speed));
    }
    
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
