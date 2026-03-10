#include "core_mlog_macro.h"
#include "ovrd_state/state_mrm.h"
#include "utils/core_common_api.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMRM::Init() {

    MFF_MCORE::StateMRM::Init();
    actor_cond_add(100, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(RoutineTask();));
}

void OvrdStateMRM::on_enter() {
    StateMRM::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 9);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 2);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 9);
    MREG_VAL_SET(mrm_hands_on_timestamp_ms, NOW_MS);
}
void OvrdStateMRM::on_exit() {
    StateMRM::on_exit();
    MREG_VAL_SET(mrm_hands_on_count, 0);
    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
    MREG_VALMEM_SET(mpilot_report, hmi_warning, 0);
    MREG_VALMEM_GET(mrm_report, is_special_scene_to_mrm_triggered) = false;
}

void OvrdStateMRM::RoutineTask(){
    // static bool mrm_hands_on_flag = false;
    // static bool mrm_hands_off_flag = true;
    if (!CM(IsHandsOn)()) {
        MREG_VAL_SET(mrm_hands_on_timestamp_ms, NOW_MS);
    }
    if(MREG_VALMEM_GET(mrm_report, is_special_scene_to_mrm_triggered)){
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
    } else {
        MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 4);
    }
    MREG_VALMEM_SET(mpilot_report, hmi_warning, 90);
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff