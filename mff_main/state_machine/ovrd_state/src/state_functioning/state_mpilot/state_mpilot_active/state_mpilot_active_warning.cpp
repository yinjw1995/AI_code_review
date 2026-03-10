#include "core_mlog_macro.h"
#include "ovrd_state/state_mpilot_active_warning.h"
#include "utils/core_common_api.h"
#include "const_define.h"
#include "utils/core_factory.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMPilotActiveWarning::Init() {    
    MFF_MCORE::StateMPilotActiveWarning::Init();
    auto state_no_warning{substate_get(MFF_MCORE::NAME_STATE_NOWARNING)};
    auto state_warning_level_a{substate_get(MFF_MCORE::NAME_STATE_WARNING_LEVELA)};
    auto state_warning_level_b{substate_get(MFF_MCORE::NAME_STATE_WARNING_LEVELB)};
    auto state_warning_level_c{substate_get(MFF_MCORE::NAME_STATE_WARNING_LEVELC)};

    trans_remove(MFF_MCORE::NAME_STATE_MPILOT_ACTIVE_WARNING, MFF_MCORE::NAME_STATE_WARNING_LEVELC,
                 MFF_MCORE::EVT_ACTIVEWARNING_TORTriggered);

    trans_evt_add(state_warning_level_a, state_no_warning, 20,
                  "HandsOnByCruiseButton,HandsOnBySteeringIntervene",
                  BUILD_CONDITION(MREG_VALMEM_GET(warning_report, warning_reason) == 1), nullptr);

    trans_evt_add(state_warning_level_b, state_no_warning, 20,
                  "HandsOnByCruiseButton,HandsOnBySteeringIntervene",
                  BUILD_CONDITION(MREG_VALMEM_GET(warning_report, warning_reason) == 1), nullptr);

    trans_evt_add(state_warning_level_c, state_no_warning, 20,
                  "HandsOnByCruiseButton,HandsOnBySteeringIntervene",
                  BUILD_CONDITION(MREG_VALMEM_GET(warning_report, warning_reason) == 1), nullptr);

}

void OvrdStateMPilotActiveWarning::RoutineTask() {
    MFF_MCORE::CalculateErrorCWarning();
    // MFF_MCORE::CalculateHODWarning();
    CalculateHandsOffWarning();
    if (!CM(IsHandsOn)() || CM(IsHODErrorNeedToWarn)()) {
        MFF_LOG_INFO(
            "[MFF]>>HMI>>CurrentWarning:%s,hands-off-counter:%lf,hod-error-"
            "counter:%lf",
            (MREG_VAL_GET(current_warning_level)
                 ? MREG_VAL_GET(current_warning_level)->name_get().c_str()
                 : "no_state"),
            MREG_VALMEM_GET(warning_report, hands_off_time_counter),
            MREG_VALMEM_GET(warning_report, hod_error_time_counter));
    }
    // UNP降级监控脱手信号
    auto unpquittimer = MREG_VAL_GET(unp_quit_timer);
    auto handoff_warning_timeout_ms = MREG_VALMEM_GET(mff_config, handoff_warning_timeout_ms);
    if(((CM(IsHandsOn)() && MREG_VAL_GET(current_timestamp_ms)-unpquittimer < handoff_warning_timeout_ms + 3000) || (MREG_VAL_GET(current_timestamp_ms)-unpquittimer > handoff_warning_timeout_ms + 3000)) && !MREG_VAL_GET(handoff_warning_flag)) 
    {
        MREG_VAL_SET(handoff_warning_flag,true);
        MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }
    if(!CM(IsHandsOn)() && !MREG_VAL_GET(handoff_warning_flag)){
        if(MREG_VAL_GET(current_timestamp_ms)-unpquittimer > handoff_warning_timeout_ms && MREG_VAL_GET(current_timestamp_ms)-unpquittimer < handoff_warning_timeout_ms + 3000){
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 98);
            MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);
            MFF_LOG_INFO(" send handoffwarning 98  warninglevel3");
        }
    }
    // ODD超时3s兜底措施
    static double odd_timeout_warning_time = 0;
    if (CM(IsCurrentInUNPActiveState)() &&  CM(IsUNPOddDistanceAndValiderror)() && !MREG_VAL_GET(odd_timeout_exit_unp_flag)){
        MREG_VALMEM_SET(mpilot_report, hmi_warning, 98);
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
        if(!MREG_VAL_GET(odd_timeout_warning_flag)){
             odd_timeout_warning_time = MREG_VAL_GET(current_timestamp_ms);
        }
        MREG_VAL_SET(odd_timeout_warning_flag,true);
        MFF_LOG_INFO(" send handoffwarning 98  warninglevel2");
    }
    if (CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(current_timestamp_ms) - odd_timeout_warning_time > 3000 && !MREG_VAL_GET(odd_timeout_exit_unp_flag) && MREG_VAL_GET(current_timestamp_ms) - odd_timeout_warning_time < 5000)
    {   
        MREG_VAL_SET(odd_timeout_exit_unp_flag,true);
        MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
        MFF_LOG_INFO(" set odd_timeout_exit_unp_flag true");
        MFF_LOG_INFO(" clear handoff warning");
    }
    
}

// current_warning_level: 0-1-2-3-4
// warning_reason:0(default)-1(hands off)-2(eyes-off)-3(hod/dms error)-4(error c)-5(l3 tor)-6(l2 tor)-7(dms)-8(belt unfastened)-9(md in lane brake)
void OvrdStateMPilotActiveWarning::SetWarningMsg(uint8_t warning_level, uint8_t warning_reason) {
    if((4 == warning_level) && (1 == warning_reason)){
        MREG_VAL_SET(hands_off_leave_warningLevelC_flag, true);
        MREG_VAL_SET(leave_warningLevelC_timestamp_s,  MREG_VAL_GET(current_timestamp_s));
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 3);  // 声音报警    
    }
    else{
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, warning_level);  // 声音报警
    }

    uint8_t pre_warning_reason = MREG_VAL_GET(warning_report).warning_reason;
    // update the warning_reason
    MREG_VAL_GET(warning_report).warning_reason = warning_reason;
    //弹窗报警
    if (warning_level == 0) {
        MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
        // hod error needs to quit when takeover and trans to no_warning
        if (pre_warning_reason == 3) {
            MREG_VALMEM_SET(mrm_report, is_hod_error_released, true);
        } else {
            MREG_VALMEM_SET(mrm_report, is_hod_error_released, false);
        }
    } else if (warning_level == 1) {
        if (warning_reason == 1) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 88);
        } else if (warning_reason == 2) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 99);
        }
    } else if (warning_level == 2) {
        if (warning_reason == 1 || warning_reason == 2) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 89);
        } else if (warning_reason == 3) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 93);
        }
    } else if (warning_level == 3) {
        if (warning_reason == 3) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 94);
        } else {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 98);
        }
    } else if (warning_level == 4) {
        if (warning_reason == 1) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 90);
            MREG_VALMEM_SET(mrm_report, is_level_a_warning_triggered, true);
        } else if (warning_reason == 3 || warning_reason == 4) {
            MREG_VALMEM_SET(mpilot_report, hmi_warning, 100);
        }
        MREG_VALMEM_SET(mrm_report, is_mrm_triggered, true);
    }
}


void OvrdStateMPilotActiveWarning::on_exit(){
    if(false == MREG_VAL_GET(hands_off_leave_warningLevelC_flag)){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    }
    MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
    MREG_VALMEM_SET(warning_report, warning_reason, 0);
    ResetReportTimeCounter();
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
