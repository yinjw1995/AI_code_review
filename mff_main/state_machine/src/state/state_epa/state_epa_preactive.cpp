#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_preactive.h"
#include "utils_common.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAPreActive::StateEPAPreActive(const std::string& name)
    : MFFState(name), process_finished_(false), activation_ok_(false) {
    activate_.connect(this, &StateEPAPreActive::ActivateFunction, EventLoop::Policy::async);
}

StateEPAPreActive& StateEPAPreActive::instance() {
    static StateEPAPreActive instance{"StateEPAPreActive"};
    return instance;
}

void StateEPAPreActive::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("Enter EPAPreActive");
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);    
    process_finished_ = false;
    activation_ok_ = false;
}
void StateEPAPreActive::on_exit() {}

void StateEPAPreActive::ActivateFunction(){
    const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);
    uint32_t cmd_id{0};

    // set function mode
    {
        SM_LOCKGUARD();
        cmd_id = mff::ep33l::main::SetEPAFunctionMode();
    }

    if(!MREG_VAL_GET(mff_ct_flag)){
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: Set function mode failed.", __FUNCTION__);
            activation_ok_ = false;
            process_finished_ = true;
            SendImFilterInfo("EPASetfunctionModeFailed",0,cmd_id);
            return;
        }
    }


    // switch planning mode
    // {
    //     SM_LOCKGUARD();
    //     cmd_id = SwitchPlanningMode(FunctionMode::APA);
    // }
    // if(!MREG_VAL_GET(mff_ct_flag)){
    //     if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
    //         MFF_LOG_ERROR("%s: Switch planning mode failed.", __FUNCTION__);
    //         activation_ok_ = false;
    //         process_finished_ = true;
    //         SendImFilterInfo("APASwitchPlanningModeFailed",0,cmd_id);
    //         return;
    //     }
    // }
    // change planning mode
    {
        SM_LOCKGUARD();
        cmd_id = SendEPARequestToPlanning(
        (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CHANGE_MODE);
    }
    if(!MREG_VAL_GET(mff_ct_flag)){
        if (cmd_id == 0 || !CM(IsIMCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: Set PLANNING_CHANGE_MODE failed.", __FUNCTION__);
            activation_ok_ = false;
            process_finished_ = true;
            SendImFilterInfo("EPASetPlanningChangeModeFailed",0,cmd_id);
            return;
        }
    }

    // send horizonal distance
    SendSystemManagerInfoParking(MREG_VAL_GET(apa_status),0);
    MREG_PUBLISH(EPA_CacheFusionAPA, MREG_VAL_GET(EPA_CacheFusionAPA));
    if (CM(IsFastAPAFromFicm)()) {
        cmd_id = SendEPARequestToPlanning(
            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
            MREG_VAL_GET(ego_parking_slot_id));
    } else {
        // send to planning
        if (MREG_VAL_GET(chosen_parking_slot_code)) {
            cmd_id = SendEPARequestToPlanning(
                (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                MREG_VAL_GET(chosen_parking_slot_id));
        } else {
            cmd_id = SendEPARequestToPlanning(
                (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                MREG_VAL_GET(suggested_parking_slot_id));
        }
    }

    // enable autodrive
    {
        SM_LOCKGUARD();
        cmd_id = EnableIMAutoDrive(true);
    }
    activation_ok_ = true;
    process_finished_ = true;
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff