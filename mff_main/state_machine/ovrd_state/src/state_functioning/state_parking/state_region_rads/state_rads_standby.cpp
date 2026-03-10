#include "core_mlog_macro.h"

#include "ovrd_state/state_rads_standby.h"
#include "const_define.h"
#include "core_utils_common.hpp"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {


OvrdStateRADSStandby::OvrdStateRADSStandby(const std::string& name): MFF_MCORE::StateRADSStandby(name) {}

void OvrdStateRADSStandby::on_enter(){
    // MREG_VAL_SET(current_state, this);
    if(CFG_GET(parking.rads.switch_planning_mode_on_enter)){
        MFF_MCORE::SwitchPlanningMode(FunctionMode::APA); // switch to apa planning
    }
    MREG_VALMEM_SET(rads_info, is_rads_func_enabled, false);
    // MREG_VAL_SET(is_rads_enter_parking_with_brake, false);
    MREG_VAL_SET(current_rads_traj_length, 0);
    MFF_LOG_INFO("[MFF] => Entered StateRADSStandby...\n");
    pre_odd_check_ = false;

    MREG_VAL_GET(rads_info).current_state = this;
    MREG_VALMEM_SET(apa_time_counter, rads_standby_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                        0.0);
    MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VAL_SET(stopping_triggerby_epa_flag, false);
    //reset reserved[2] into 0
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[2], 0);
}

void OvrdStateRADSStandby::on_exit(){
    MFF_MCORE::StateRADSStandby::on_exit();
    MREG_VAL_GET(rads_info).previous_state = this;
}

void OvrdStateRADSStandby::Init() {
    MFF_MCORE::StateRADSStandby::Init();
    actor_cond_add(1, "UpdateLocation", BUILD_CONDITION(CM(IsInRadsConfirming)() || CM(IsTrajectoryNeedRecordedInLPNP)()), 
        BUILD_ACTION(mff::utils::TrajectoryRecorder::instance().UpdateLocation(MREG_VAL_GET(current_mla_location), (static_cast<bool>(CM(IsGearDriveApplied)()) || static_cast<bool>(CM(IsGearNeutralApplied)())), 0.0);
                    MFF_LOG_INFO("OvrdStateRADSStandby TRAJ LENGTH IS %f", mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength());));
    
    actor_cond_add(100, MFF_MCORE::CON_RoutineTask, SMCOND_TRUE, 
                    BUILD_ACTION(RoutineTask();));
    actor_evt_add(
        100, "CancelCmdFromRads", BUILD_CONDITION(CM(IsInRadsConfirming)()),
        BUILD_ACTION(MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));));
    actor_evt_add(
        100, MFF_MCORE::EVT_EnableRADS, BUILD_CONDITION(CM(ConditionEnterRADS)()),
        BUILD_ACTION(MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE));));             
}



void OvrdStateRADSStandby::RoutineTask(){
   if(CM(IsInRadsConfirming)()){
        if(CM(IsDoorClosed)() && CM(IsVehicleStationary)() && CM(IsDriverPresent)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_93_RADS_START_CRUISING));
        // }else if(CM(IsDriverBraking)()){
        //     MREG_VALMEM_SET(
        //         apa_report, ai_parking_warning,
        //         static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
        }else if((!CM(IsGearReverseApplied)() 
                && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 <= 25.0 
                && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 > 0.0) 
                || 
                (CM(IsGearReverseApplied)() 
                && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 <= 8.0 
                && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3.6 > 0.0)){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_29_ENVIRONMENT_IS_ABNORMAL_TAKE_OVER_PLEASE));
        }else if(CM(IsDoorOpenNeedToReminder)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
        }else if(!CM(IsHoodClosed)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
        }else if(!CM(IsTrunkClosed)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
        }else if(!CM(IsDriverPresent)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
        }

        // output mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength() to HMI
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI, mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength());
        

    }
    // 发送循迹按钮高亮与否 0x2-高亮；0x1-不高亮
    if (CM(IsOnHighVoltage)() && CM(IsExecutorECUOK)(FunctionMode::APA, true) && 
            CM(IsIPDStatusOK)()  && CM(IsAvailableRouteExist)()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.rvrs_trckng_btn_dsp = 0x2;
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.rvrs_trckng_btn_dsp = 0x1;
    }
    
    if(!CM(IsVehicleStationary)()){
        MREG_VAL_GET(rads_vehicle_stop_timestamp_ms) = NOW_MS;
    }
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff


