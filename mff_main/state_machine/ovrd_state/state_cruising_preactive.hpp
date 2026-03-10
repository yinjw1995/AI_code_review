#pragma once

#include "state_core/state_cruising_preactive.h"
#include "const_define.h"
#include "utils/common_api.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingPreActive : public MFF_MCORE::StateCruisingPreActive {
   public:
    OvrdStateCruisingPreActive(const std::string& name) : MFF_MCORE::StateCruisingPreActive(name) {}

    void on_enter() override{
        MFF_MCORE::StateCruisingPreActive::on_enter();
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);
        auto& parking_space_code = MREG_VAL_GET(lpnp_map_parking_space_code);
        if(parking_space_code > 0 && parking_space_code != INT32_MAX){
            MREG_VALMEM_GET(lpnp_report,is_target_parking_space) = true;
        }
    }

   protected:
    void ActivateFunction() override {
        const static uint64_t timeout_ms =
            static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, max_response_wait_time_ms));
        uint32_t cmd_id{0};

        // if(MREG_VALMEM_GET(mff_config, parking).lpnp.debug){
        //     MFF_LOG_INFO("debug lpnp, %s.", __FUNCTION__);
        //     activation_OK_ = true;
        //     process_finished_ = true;
        //     return; 
        // } 


        // switch planning mode
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SwitchPlanningMode(FunctionMode::PNP);
        }
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("[MFF] => %s: Switch planning mode failed.", __FUNCTION__);
            MREG_VAL_GET(lpnp_cruising_exit_reason) = "SwitchPlanningModeFailed";
            activation_OK_ = false;
            process_finished_ = true;
            return;
        }

        // set function mode
        {
            SM_LOCKGUARD();
            cmd_id = MFF_MCORE::SetFunctionMode(FunctionMode::PNP);
        }
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("[MFF] => %s: Set function mode failed.", __FUNCTION__);
            MREG_VAL_GET(lpnp_cruising_exit_reason) = "SetFunctionModeFailed";
            activation_OK_ = false;
            process_finished_ = true;
            return;
        }

        // change planning mode
        {
            SM_LOCKGUARD();
            cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CHANGE_MODE, 0, 0, 0,
                ParkingPlanningMode::PLANNING_LVP);
        }
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
            MFF_LOG_ERROR("%s: Change planning mode failed.", __FUNCTION__);
            activation_OK_ = false;
            process_finished_ = true;
            return;
        }

        // enable autodrive
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::EnableAutoDrive(true);
        }

        activation_OK_ = true;
        process_finished_ = true;
    }
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff