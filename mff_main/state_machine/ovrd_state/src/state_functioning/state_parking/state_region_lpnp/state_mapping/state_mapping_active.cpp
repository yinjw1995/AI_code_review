#include "core_mlog_macro.h"
#include "ovrd_state/state_mapping_active.h"
#include "const_define.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMappingActive::Init() {
    MFF_MCORE::StateMappingActive::Init();
    actor_cond_add(100, "MappingRoutineTask", SMCOND_TRUE, BUILD_ACTION(MappingRoutineTask();));

    actor_cond_add(1, "StateChangeFrom_5",
                   BUILD_CONDITION(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING)),
                   BUILD_ACTION(StateChangeFrom_5();));

    actor_cond_add(1, "StateChangeFrom_6",
                   BUILD_CONDITION(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(
                                       AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING)),
                   BUILD_ACTION(StateChangeFrom_6();));

    actor_cond_add(1, "StateChangeFrom_61",
                   BUILD_CONDITION(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK)),
                   BUILD_ACTION(StateChangeFrom_61();));
}

void OvrdStateMappingActive::on_enter() {
    MFF_MCORE::StateMappingActive::on_enter();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING));
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING));
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::LPNP_MAPPING_Mode);
    MREG_VALMEM_GET(lpnp_report, is_mapping_can_exit) = false;
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_check_start_timestamp_ns = NOW_NS;
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_without_driver_start_timestamp_ns =
        NOW_NS;
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_pgear_without_driver_start_timestamp_ns = NOW_NS;
    enter_mapping_with_brake = true;
    ResetButton();
    MREG_VALMEM_GET(lpnp_report, exit_parkinglot_during_mapping_phase) = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts2 = 0;
    learning_distance_threshold = MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_learning_distance;
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    MREG_VALMEM_GET(lpnp_report, user_collect_parking_spaces) = false;
    MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) = -1;

}

void OvrdStateMappingActive::on_exit() {
    MFF_MCORE::StateMappingActive::on_exit();
    ResetButton();
    if (CM(IsCurrentInAPASearchingout)()) {
        TriggerEvent("LPNPMappingfinish");
        MFF_LOG_INFO("Exit Searchingout when finish mapping.");
    }
    MREG_VALMEM_GET(lpnp_report, sent_mapping_finsh_cmd) = false;
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status13.ReservedSubElement_u32 = 0;
    MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) = -1;
}

void OvrdStateMappingActive::ProcessButton() {
    // APAOUT Button
    if (MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 >
        0x0) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 =
            0x0;  // apa in
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u16 =
            0x0;  // rads
        return;
    }

    // APAIN Button 用户选择车位时透出自动泊入按钮
    if (CM(IsDoorClosed)() && CM(IsDriverPresent)() && CM(IsHighlighParkButton)()&&
        (CM(IsAutoHoldActive)() || CM(IsGearParkApplied)() || (CM(IsVehicleStationary)()))) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 = 0x2;
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 = 0x0;
    }
    // 发送循迹按钮高亮与否 0x2-高亮；0x1-不高亮
    if (CM(IsOnHighVoltage)() && CM(IsExecutorECUOK)(FunctionMode::APA, true) &&
        CM(IsIPDStatusOK)() && CM(IsAvailableRouteExist)()) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u16 =
            0x2;
    } else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u16 =
            0x1;
    }
}

void OvrdStateMappingActive::ResetButton() {
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u8 =
        0x0;  // apa in
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u16 =
        0x0;  // rads
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 =
        0x0;  // apa out
}

void OvrdStateMappingActive::MappingRoutineTask() {
    if (!CM(IsDriverBraking)() && !CM(IsGearParkApplied)() && enter_mapping_with_brake) {
        enter_mapping_with_brake = false;
    }
    learning_distance = MREG_VALMEM_GET(lpnp_mapping_info, learning_distance);
    
    if ((CM(IsGearParkApplied)() &&
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING)) ||
        (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK))) {
        // 高亮完成建图按钮
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts1 = 2;
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts1 = 1;
    }

    auto without_driver = (!CM(IsGearParkApplied)() && !CM(IsDriverPresent)());
    SetConditionStartTimestamp(
        static_cast<bool>(without_driver),
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_without_driver_start_timestamp_ns);

    auto pgear_without_driver = (CM(IsGearParkApplied)() && !CM(IsDriverPresent)());
    SetConditionStartTimestamp(
        static_cast<bool>(pgear_without_driver),
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_pgear_without_driver_start_timestamp_ns);

    if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) !=
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK)){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter). mapping_check_start_timestamp_ns = NOW_NS;
    }

     if(MREG_VAL_GET(ego_parking_slot_id) > 0){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status13.ReservedSubElement_u32 =  static_cast<uint32_t>(MREG_VAL_GET(ego_parking_slot_id));
        MFF_LOG_INFO("%s,Default collection parking spot,ego_parking_slot_id = %d",__FUNCTION__,MREG_VAL_GET(ego_parking_slot_id));
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status13.ReservedSubElement_u32 = 0;
    }

}

void OvrdStateMappingActive::StateChangeFrom_5() {
    ResetButton();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x0);
    if(CM(IsOtherFunctionActiveInMapping)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6D_THE_PARKING_IN_MAP_HAS_FAILED_AND_THE_PARKING_OUT_MAP_HAS_SUCCEED));
            MFF_LOG_INFO("Mapping,warning:0x6D,the parking in map has failled and the parking out map has succeed");
    }else{
        if (!CM(IsGearParkApplied)()) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_89_RESERVED));
            // MFF_LOG_INFO("Mapping,warning:0x89,Not in P gear");
        }
        if(CM(IsAPARequestedFromFicm)()||CM(IsAPAOutRequestedFromFicm)()||CM(IsRADSConfirmingCmdRecived)()||CM(IsEPARequestFromFicm)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6D_THE_PARKING_IN_MAP_HAS_FAILED_AND_THE_PARKING_OUT_MAP_HAS_SUCCEED));
            MFF_LOG_INFO("Mapping,warning:0x6D,the parking in map has failled and the parking out map has succeed");

        }else if(CM(IsLPNPRetainMappingSlopeOverLimit)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_A1_RESERVED));
            MFF_LOG_INFO("Mapping,warning:0xA1,Slope over limit.");
        }else if (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 25.0) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_3E_STEERING_WHEEL_TURNED_ARTIFICIALLY_TAKE_OVER));
            MFF_LOG_INFO("Mapping,warning:0x3E,steering wheel turned artificially take over");
        }
        if (learning_distance_threshold - learning_distance < 10.0) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_72_PLS_CHANGE_OTH_SPC));
            MFF_LOG_INFO("Mapping5,warning:0x72,remaining learning_distance is smaller than 10m,learning distance:%lf",learning_distance);
        }else if (learning_distance_threshold - learning_distance < 50.0) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_71_PLS_CHANGE_OTH_SPC));
            MFF_LOG_INFO("Mapping5,warning:0x71,remaining learning_distance is smaller than 50m,,learning distance:%lf",learning_distance);
        }else if (learning_distance_threshold - learning_distance < 100.0) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_48_THERE_AREXXXLEFT_PATH_LEARNING_DISTANCE));
            MFF_LOG_INFO("Mapping5,warning:0x48,remaining learning_distance is smaller than 100m,,learning distance:%lf",learning_distance);
        }
    }

    if (!CM(IsOtherFunctionActiveInMapping)()) {
        if ((CM(IsDriverBraking)() || CM(IsGearParkApplied)()) && CM(IsVehicleStationary)() &&
            !CM(IsLPNPMappingChecking)() && !enter_mapping_with_brake) {
            MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
        }
        if (CM(IsLPNPMappingChecking)() || CM(IsLPNPFinishMappingCmd)()) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK));
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK));
        }
    }

    MREG_VAL_GET(chosen_parking_slot_code) = 0;
}

void OvrdStateMappingActive::StateChangeFrom_6() {
    ProcessButton();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x0);

    if(!CM(IsGearParkApplied)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_89_RESERVED));
        MFF_LOG_INFO("Mapping6,warning:0x89,Not in P gear");
    }
    if (learning_distance_threshold - learning_distance < 10.0) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_72_PLS_CHANGE_OTH_SPC));
        MFF_LOG_INFO("Mapping6,warning:0x72,remaining learning_distance is smaller than 10m,learning distance:%lf",learning_distance);
    }else if (learning_distance_threshold - learning_distance < 50.0) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_71_PLS_CHANGE_OTH_SPC));
        MFF_LOG_INFO("Mapping6,warning:0x71,remaining learning_distance is smaller than 50m,,learning distance:%lf",learning_distance);
    }else if (learning_distance_threshold - learning_distance < 100.0) {
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_48_THERE_AREXXXLEFT_PATH_LEARNING_DISTANCE));
        MFF_LOG_INFO("Mapping6,warning:0x48,remaining learning_distance is smaller than 100m,,learning distance:%lf",learning_distance);
    }
    if(CM(IsGearParkApplied)()){
        if(!CM(IsDriverBeltOk)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x9D);
            MFF_LOG_INFO("Mapping,warning:0x9D,The seat belt has been unfastened.");
        }else if(CM(IsAPAParkingOutAvailable)() || MREG_VALMEM_GET(lpnp_report, user_collect_parking_spaces)){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0xBA);
            MFF_LOG_INFO("Mapping,warning:0xBA,Parking spaces have been collected.");
        }else{//自车未在库位 && 用户未收藏车位 && 当前档位为P
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0xB9);
            MFF_LOG_INFO("Mapping,warning:0xB9,No parking spaces have been collected.");
        }
    }
    
    if (!CM(IsOtherFunctionActiveInMapping)()) {
        // 车速不为0
        if(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING));
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING));
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x0;
            MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) = -1;
        }

        if (CM(IsLPNPMappingChecking)() || CM(IsLPNPFinishMappingCmd)()) {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK));
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK));
        }
    }
}

void OvrdStateMappingActive::StateChangeFrom_61() { 
    ResetButton();
    //验图过程中提示
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x0);
    if(!CM(IsOtherFunctionActiveInMapping)()&& CM(IsLPNPMappingChecking)()){
        if(learning_distance_threshold - learning_distance <= 0.0){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x49);
                MFF_LOG_INFO("Mapping,warning:0x49.The mapping route exceeds 3000m.");
        }else if(CM(IsLPNPMappingActiveOvertime)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x66);
                MFF_LOG_INFO("Mapping,warning:0x66.The mapping time exceeds 30 minutes.");
        }else{
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_4C_INTELLIGENT_MAP_ESTABLISHING));
            MFF_LOG_INFO("Mapping,warning:0x4C,intelligent map setablishing.");
        }
        
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff