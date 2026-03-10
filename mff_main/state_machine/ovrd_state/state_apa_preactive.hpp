#pragma once

#include "const_define.h"
#include "state_core/state_apa_preactive.h"
#include "utils/common_api.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAPreActive : public MFF_MCORE::StateAPAPreActive {
public:
    OvrdStateAPAPreActive(const std::string& name) : MFF_MCORE::StateAPAPreActive(name) {}
    virtual ~OvrdStateAPAPreActive() = default;
    void on_enter() {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 1);
        MFF_MCORE::StateAPAPreActive::on_enter();
        MREG_VALMEM_GET(lpnp_report, cruising_parkingslot_mapid) = 0;

        process_finished_ = false;
        activation_OK_ = false;
    }

    void on_exit(){
        MREG_VALMEM_GET(lpnp_report, near_target_slot) = false;
        MFF_LOG_INFO("Exit OvrdStateAPAPreActive");
    }

    void ActivateFunction(){
        const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);
        uint32_t cmd_id{0};

        // set function mode
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SetFunctionMode(FunctionMode::APA);
        }

        if(!MREG_VAL_GET(mff_ct_flag)){
            if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
                MFF_LOG_ERROR("%s: Set function mode failed.", __FUNCTION__);
                activation_OK_ = false;
                process_finished_ = true;
                SendImFilterInfo("APASetfunctionModeFailed",0,cmd_id);
                return;
            }
        }
        // switch planning mode
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::SwitchPlanningMode(FunctionMode::APA);
        }
        if(!MREG_VAL_GET(mff_ct_flag)){
            if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
                MFF_LOG_ERROR("%s: Switch planning mode failed.", __FUNCTION__);
                activation_OK_ = false;
                process_finished_ = true;
                SendImFilterInfo("APASwitchPlanningModeFailed",0,cmd_id);
                return;
            }
        }

        // change planning mode
        if (CM(IsCurrentInLPNPCruisingComplete)()) {
            {
                SM_LOCKGUARD();
                cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                    (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CHANGE_MODE, 0, 0, 0,
                    ParkingPlanningMode::PLANNING_LVP);
            }
        } else {
            {
                SM_LOCKGUARD();
                cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                    (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_CHANGE_MODE, 0, 0, 0,
                    ParkingPlanningMode::PLANNING_APA);
            }
        }
        if(!MREG_VAL_GET(mff_ct_flag)){
            if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
                MFF_LOG_ERROR("%s: Set PLANNING_CHANGE_MODE failed.", __FUNCTION__);
                activation_OK_ = false;
                process_finished_ = true;
                SendImFilterInfo("APASetPlanningChangeModeFailed",0,cmd_id);
                return;
            }
        }
        
            // send to fusion
        cmd_id = SendParkingStatusToFusion();
        const CmResult set_fusion_mode_failed = !CM(PreActiveSetFusionModeSuccess)(cmd_id, timeout_ms);
        // TODO@zot 为了兼容fusion不支持的版本，暂时不做判断,后面支持了需要去掉
        if (ENABLE(parking.mff_fusion_request)) {
            if (set_fusion_mode_failed) {
                MFF_LOG_ERROR("%s: Send Parking status to fusion failed.", __FUNCTION__);
                // MREG_VAL_GET(apa_parking_exit_reason) = "SendParkingStatusToFusionFailed";
                // preactive_failed_cm_result_ = set_fusion_mode_failed;

                activation_OK_ = false;
                process_finished_ = true;
                return;
            }
        }
        {
           SM_LOCKGUARD();
            //apa park out
            if(CM(IsApaModeApaOut)() || CM(IsApaModeRpaOut)()){
                cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                    (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PARKOUT, 0,
                    MREG_VAL_GET(chosen_parking_out_direction));
                MFF_LOG_INFO("parking out SendParkingRequestToPlanning  cmd:%u, park_out_direction:%u",(uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PARKOUT , MREG_VAL_GET(chosen_parking_out_direction));
                // clear rads trajectory
                mff::utils::TrajectoryRecorder::instance().ClearTrajectory();

            //apa park in
            }else{
                if (CM(IsFastAPAFromFicm)()) {
                    cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                        (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                        MREG_VAL_GET(ego_parking_slot_id));
                } else if((CM(IsApaModeRpaOut)() || CM(IsInRPAStraightInOut)()) && MREG_VAL_GET(chosen_parking_out_direction) == UINT32_MAX){
                    cmd_id = MFF_MCORE::SendParkingRequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_RPA_STANDBY);
                } else if (CM(IsApaModeDiyAVP)()){
                    cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                            MREG_VAL_GET(chosen_parking_slot_id));
                        MREG_VAL_GET(send_to_planning_slot_id) = MREG_VAL_GET(chosen_parking_slot_id);
                        MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN);
                        MFF_LOG_INFO("Use DIY chosen_parking_slot_id");
                }
                else {
                    // send to planning
                    if (MREG_VAL_GET(chosen_parking_slot_code)) {
                        cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                            MREG_VAL_GET(chosen_parking_slot_id));
                        MREG_VAL_GET(send_to_planning_slot_id) = MREG_VAL_GET(chosen_parking_slot_id);
                        MFF_LOG_INFO("Use chosen_parking_slot_id");
                    } else if((MREG_VAL_GET(lpnp_mapping_parking_space_id) > 0) && 
                              (LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED == MREG_VAL_GET(parking_report).parking_space_status) &&
                              (CM(IsCurrentInLPNPCruisingComplete)() || MREG_VALMEM_GET(lpnp_report, near_target_slot))) {
                        cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                            MREG_VAL_GET(lpnp_mapping_parking_space_id));
                            MREG_VAL_GET(send_to_planning_slot_id) = MREG_VAL_GET(lpnp_mapping_parking_space_id);
                        MFF_LOG_INFO("Use lpnp_mapping_parking_space_id");
                    } else {
                        cmd_id = MFF_MCORE::SendParkingRequestToPlanning(
                            (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_DESIGNATE_PARKIN,
                            MREG_VAL_GET(suggested_parking_slot_id));
                        MREG_VAL_GET(send_to_planning_slot_id) = MREG_VAL_GET(suggested_parking_slot_id);
                        MFF_LOG_INFO("Use suggested_parking_slot_id");
                    }
                }
                MREG_VAL_SET(enter_apa_preactive_flag, true);
            }
        }

        // enable autodrive
        {
            SM_LOCKGUARD();
            cmd_id = mff::ep33l::main::EnableAutoDrive(true);
        }
        // if (cmd_id == 0 || !CM(IsAutoDriveEnabled)(FunctionMode::APA, timeout_ms)) {
        //     MFF_LOG_ERROR("%s: Enable autodrive failed.", __FUNCTION__);
        //     activation_OK_ = false;
        //     process_finished_ = true;
        //     return;
        // }

        // 给control发指令，开锁，折叠后视镜
        {
            SM_LOCKGUARD();
            if((CM(IsApaModeRpaOut)() || CM(IsInRPAStraightInOut)()) && MREG_VAL_GET(chosen_parking_out_direction) == UINT32_MAX){
                cmd_id = MFF_MCORE::SendControlRequest(maf_system_manager::SystemCmdTypeEnum::CONTROLLER_ENTER_STRAIGHT, maf_system_manager::FunctionModeEnum::APA);
            }
        }
        // if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        //     MFF_LOG_ERROR("%s: Set PLANNING_CHANGE_MODE failed.", __FUNCTION__);
        //     activation_OK_ = false;
        //     process_finished_ = true;
        //     return;
        // }

        activation_OK_ = true;
        process_finished_ = true;
    }
};
}  // namespace main
}  // namespace ep33l
}  // namespace mff