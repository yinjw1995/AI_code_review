#include "core_mlog_macro.h"
#include "ovrd_state/state_mpilot_standby.h"
#include "utils/core_factory.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {


void OvrdMPilotStandby::Init(){
    StateMPilotStandby::Init();
    actor_remove("SetRunningModeForMSP");
    actor_cond_add(50, "SetFollowCarState", SMCOND_TRUE,
                   BUILD_ACTION(SetFollowCarState();));
    // actor_cond_add(20, "SetUNPFunctionMode", SMCOND_TRUE,
    //     BUILD_ACTION(ActToSetUNPFunctionMode();));
}

void OvrdMPilotStandby::on_enter() {
    StateMPilotStandby::on_enter();
    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
     MREG_VAL_GET(cipv_lost_need_warning) = false;
    MREG_VAL_SET(in_force_stop_standstill_wait, false);
    MREG_VAL_GET(cipv_lost_need_warning) = false;
    MREG_VAL_SET(in_force_stop_standstill_wait, false);
    MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = false;
    if(MREG_VALMEM_GET(abnormal_downgrade_warning, is_exit_from_active)){
        
        if(!(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw < 0x1                                  // 关开关
        || MREG_VAL_GET(vehicleservice_info).brake != 0                                                  // 踩刹车
        || CM(IsQuitCmdRecived)())){                                                                      // 反向重拨
            MREG_VALMEM_GET(abnormal_downgrade_warning, warning_msg_start_timestamp_ms) = MREG_VAL_GET(current_timestamp_ms);
            MFF_LOG_INFO("OvrdMPilotStandby AbnormalDowngrade warning_msg_start_timestamp_ms IS %f", MREG_VALMEM_GET(abnormal_downgrade_warning, warning_msg_start_timestamp_ms));
        }
        MREG_VALMEM_GET(abnormal_downgrade_warning, is_exit_from_active) = false;
    }
    MREG_VAL_GET(FollowCPReport).follow_car_active = false;
    MREG_VAL_GET(is_set_unp_shaow_mode_flag) = false;
    MREG_VAL_GET(is_set_cp_shaow_mode_flag) = false;

    MREG_VAL_SET(is_latest_lane_change_point_downgrade, false);
    MREG_VAL_GET(hands_off_gear_park_flag) = false;
    MFF_LOG_INFO("clear hands_off_gear_park_flag");
}

void OvrdMPilotStandby::SetFollowCarState(){
    if(CM(IsOdFollowable)() && CM(IsFollowCpSwitchON)()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x0;
    }
    else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x1;
    }
}

void OvrdMPilotStandby::ActToSetUNPFunctionMode(){
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;
     if (ENABLE(pilot, manual_with_unpp_running_normal)  && lidar_num >=1 
     && MREG_VAL_GET(is_set_unp_shaow_mode_flag) == false) {
        if (IsUNPPlanningShadowModeReady()) {
            MFF_MCORE::SetFunctionMode(FunctionMode::MANUAL_WITH_UNPP);
            MREG_VAL_GET(is_set_unp_shaow_mode_flag) = true;
            MREG_VAL_GET(is_set_cp_shaow_mode_flag) = false;
        }
    } else if (ENABLE(pilot, manual_with_cpp_running_normal) && lidar_num >=1 && MREG_VAL_GET(is_set_cp_shaow_mode_flag) == false){
        if (IsCPPlanningNotPending()) {
            MFF_MCORE::SetFunctionMode(FunctionMode::MANUAL_WITH_CPP);
            MREG_VAL_GET(is_set_unp_shaow_mode_flag) = false;
            MREG_VAL_GET(is_set_cp_shaow_mode_flag) = true;
        }
    } 
}

void OvrdStateMPilotNA::Init() {
    StateMPilotNA::Init();
}

void OvrdStateMPilotNA::on_enter() {
    StateMPilotNA::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 0);
}

bool OvrdStateMPilotNA::IsNeedToSetSecondRunningMode(){
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_CP;
    if (MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, FucScopeRpt) > 0 &&
        (reports.find(node_type) != reports.end() &&
        (reports.at(node_type).status == node_status::Status::PENDING   ||
            reports.at(node_type).running_mode.value  != 
                (uint8_t)maf_system_manager::RunningModeEnum::PILOT))) {
        return true;
    }
    return false;
}

void OvrdStateMPilotNA::SetAnotherRunnningMode(){
    MFF_LOG_DEBUG("planning_pending_counter_ is %d", planning_pending_counter_);
    // retry set running mode every 5s
    if(planning_pending_counter_ % 50 == 0){
        if (CM(IsSlientSearchingEnable)()) {
            mff::ep33l::main::SetRunningMode(RunningMode::PILOT_WITH_PSD);
            if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
                MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
            }
        } else {
            mff::ep33l::main::SetRunningMode(RunningMode::PILOT);
            if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
                MREG_VAL_SET(apa_status, "idle");        SendStatusToParkingFusion(ParkingFusionRequestStatus::IDLE);
            }
        }
        MFF_LOG_INFO("[MFF] => Set second running mode because planning is pending while the ODD is ready!!!\n");
    }
    // retry 5 times at most 
    if(planning_pending_counter_ <= 200){
        planning_pending_counter_++;
    }
}

void OvrdStateMPilotNA::on_exit() { 
    StateMPilotNA::on_exit();
    // if EXIT MpilotNA and ENTER the xxStandby, the planning should be already normal
    planning_pending_counter_ = 0; 
}

void OvrdACCStandby::on_enter() {
    StateACCStandby::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 1);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 1);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 1);
}

void OvrdCPStandby::on_enter() {
    StateCPStandby::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 2);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 1);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 2);
}

void OvrdHNPStandby::on_enter() {
    StateHNPStandby::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 11);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 1);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 11);
}

void OvrdUNPStandby::on_enter() {
    StateUNPStandby::on_enter();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 12);      // shiq: hack for unp
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 1);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 12);  // shiq: hack for unp
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff