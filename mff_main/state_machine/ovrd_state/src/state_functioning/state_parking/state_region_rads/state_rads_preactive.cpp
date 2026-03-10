#include "core_mlog_macro.h"

#include "ovrd_state/state_rads_preactive.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {
using namespace mff::core::main;


OvrdStateRADSPreActive::OvrdStateRADSPreActive(const std::string& name): MFF_MCORE::StateRADSPreActive(name) {}

void OvrdStateRADSPreActive::Init(){
    MFF_MCORE::StateRADSPreActive::Init();
    
}
void OvrdStateRADSPreActive::on_enter(){
    // MREG_VAL_SET(current_state, this);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);
    MFF_MCORE::StateRADSPreActive::on_enter();
    MREG_VAL_GET(rads_info).current_state = this;
}

void OvrdStateRADSPreActive::on_exit(){
    MFF_MCORE::StateRADSPreActive::on_exit();
    MREG_VAL_GET(rads_info).previous_state = this;
}

void OvrdStateRADSPreActive::ActivateFunction() {
    const static uint64_t timeout_ms =
        static_cast<uint64_t>(CFG_GET(max_response_wait_time_ms));
    uint32_t cmd_id{0};
    if(MREG_VAL_GET(current_running_mode) == RunningMode::PARKING_LPNP){
        MFF_LOG_INFO("current in LPNP runningmode, not send rads runningmode.");
    }else{
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SetRunningMode(RunningMode::RADS);
            MREG_VAL_SET(need_empty_route_id, true);
        }
        if(!MREG_VAL_GET(mff_ct_flag)){
            if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
                MFF_LOG_ERROR("%s: RADS SetRunningMode failed.", __FUNCTION__);
                activation_OK_ = false;
                process_finished_ = true;

                // std::unordered_set<std::string> reasons = GetSetFunctionModeFailedReasons(cmd_id);
                // MREG_VAL_GET(rads_preactive_failed_reasons).insert(reasons.begin(), reasons.end());
                return;
            }
        }
        
    }
    {
        SM_LOCKGUARD();
        cmd_id = MFF_MCORE::SwitchPlanningMode(FunctionMode::PNP);
    }
    if(!MREG_VAL_GET(mff_ct_flag)){
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: RADS SwitchPlanningMode failed.", __FUNCTION__);
            activation_OK_ = false;
            process_finished_ = true;
            // MREG_VAL_GET(rads_preactive_failed_reasons).insert(REASON_SWITCH_PLANNING_MODE_FAILED);
            return;
        }
    }
    
    {
        SM_LOCKGUARD();
        cmd_id = MFF_MCORE::SetFunctionMode(FunctionMode::RADS);
    }
    if(!MREG_VAL_GET(mff_ct_flag)){
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: RADS SetFunctionMode failed.", __FUNCTION__);
            activation_OK_ = false;
            process_finished_ = true;

            // std::unordered_set<std::string> reasons = GetSetFunctionModeFailedReasons(cmd_id);
            // MREG_VAL_GET(rads_preactive_failed_reasons).insert(reasons.begin(), reasons.end());
            return;
        }
    }
    
    {
        SM_LOCKGUARD();
        cmd_id = SendRADSPlanningRequest(mff::utils::TrajectoryRecorder::instance().GetTrajectory());
    }
    if(!MREG_VAL_GET(mff_ct_flag)){
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: RADS SendRADSPlanningRequest failed.", __FUNCTION__);
            activation_OK_ = false;
            process_finished_ = true;
            // MREG_VAL_GET(rads_preactive_failed_reasons).insert(REASON_SEND_TRAJECTORY_TO_PLANNING_FAILED);
            return;
        }
    }
    

    // enable autodrive
    {
        SM_LOCKGUARD();
        cmd_id = EnableAutoDrive(true);
    }
    // if (cmd_id == 0 || !CM(IsAutoDriveEnabled)(FunctionMode::RADS, timeout_ms)) {
    //     MFF_LOG_ERROR("%s: Enable RADS autodrive failed.", __FUNCTION__);

    //     /// 回滚退自动
    //     SM_LOCKGUARD();
    //     cmd_id = EnableAutoDrive(false);
    //     activation_OK_ = false;
    //     process_finished_ = true;
        // std::unordered_set<std::string> reasons = GetEnableAutodriveFailedReasons(FunctionMode::RADS);
        // MREG_VAL_GET(rads_preactive_failed_reasons).insert(reasons.begin(), reasons.end());
    //     return;
    // }
    if(!MREG_VAL_GET(mff_ct_flag)){
        if(!CM(IsRADSPreActiveCheckPNPPlanningOkSuccess)(timeout_ms)){
            /// 回滚退自动
            // SM_LOCKGUARD();
            // 移到preactive->standby的action中
            // cmd_id = EnableAutoDrive(false);
            activation_OK_ = false;
            process_finished_ = true;
            MFF_LOG_ERROR("%s: CheckPNPPlanningOk  preactive RADS autodrive failed.", __FUNCTION__);
            // MREG_VAL_GET(rads_preactive_failed_reasons).insert(REASON_PLANNING_TIMEOUT);
            return;
        }
    }
    

    activation_OK_ = true;
    process_finished_ = true;
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff


