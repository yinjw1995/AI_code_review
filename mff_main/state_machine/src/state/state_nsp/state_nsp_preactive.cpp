#include "core_mlog_macro.h"
#include "state/state_nsp/state_nsp_preactive.hpp"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateNSPPreActive::StateNSPPreActive(const std::string& name) 
    : MFFState(name), process_finished_(false), activation_ok_(false) {
        activate_.connect(this, &StateNSPPreActive::ActivateFunction, EventLoop::Policy::async);
    }

StateNSPPreActive& StateNSPPreActive::instance() {
    static StateNSPPreActive instance{"StateNSPPreActive"};
    return instance;
}

// void StateNSPPreActive::Init(){
//     activate_.connect(this, &StateNSPPreActive::ActivateFunction, EventLoop::Policy::async);
// }
void StateNSPPreActive::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);
    process_finished_ = false;
    activation_ok_ = false;
    StartActivation();
}

void StateNSPPreActive::ActivateFunction() {
    const static uint64_t timeout_ms =
        static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, max_response_wait_time_ms));
    uint32_t cmd_id{0};

    // switch planning mode
    {
        SM_LOCKGUARD();
        cmd_id = mff::ep33l::main::SwitchPlanningMode(FunctionMode::PNP);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("[MFF] => %s: Switch planning mode failed.", __FUNCTION__);
        activation_ok_ = false;
        process_finished_ = true;
        return;
    }

    // set function mode
    {
        SM_LOCKGUARD();
        cmd_id = mff::ep33l::main::SetFunctionMode(FunctionMode::NRP);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("[MFF] => %s: SetFunctionMode failed", __FUNCTION__);
        activation_ok_ = false;
        process_finished_ = true;
        return;
    }

    // enable auto drive
    {
        SM_LOCKGUARD();
        cmd_id = EnableAutoDrive(true);
    }

    // if (cmd_id == 0 || !CM(IsAutoDriveEnabled)(FunctionMode::PNP, timeout_ms)) {
    //     MFF_LOG_ERROR("%s: Enable autodrive failed.", __FUNCTION__);
    //     activation_ok_ = false;
    //     process_finished_ = true;
    //     return;
    // }

    activation_ok_ = true;
    process_finished_ = true;
}

void StateNSPPreActive::on_exit() {}
}  // namespace main
}  // namespace ep33l
}  // namespace mff