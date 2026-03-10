#pragma once

#include "const_define.h"
#include "state_core/state_apa_searching_out.h"

namespace mff {
namespace ep33l {
namespace main {
class OvrdStateAPASearchingOut : public MFF_MCORE::StateAPASearchingOut {
public:
    OvrdStateAPASearchingOut(const std::string& name) : MFF_MCORE::StateAPASearchingOut(name) {}
    virtual ~OvrdStateAPASearchingOut() = default;

    void Init() override {
        actor_cond_add(1, "searchout_routine_task", SMCOND_TRUE,
                BUILD_ACTION(RoutineTask();));

        actor_cond_add(2, "CON_RetryPlanningReq_IM",
                BUILD_CONDITION(
                    !MREG_VALMEM_GET(apa_one_click_parking_out, is_trigger)),
                BUILD_ACTION(MFF_MCORE::StateAPASearchingOut::RetryPlanningReq();));
    }

    void on_enter() {
        MFF_MCORE::StateAPASearchingOut::on_enter();
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE));

        MREG_VAL_SET(apa_planning_is_ok, false);
        MREG_VAL_SET(apa_planning_is_ok_with_brake, true);
        MREG_VAL_SET(send_planning_wait_out_flag, false);
        MREG_VALMEM_SET(apa_time_counter, apa_searching_out_start_timestamp_ns, NOW_NS);
        MREG_VAL_SET(apa_status, "apa_wait_out");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_OUT);

        if(CM(IsCurrentInMappingActiveState)()){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 = 0x2;
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
        }
        // MREG_VALMEM_SET(apa_time_counter, apa_searching_out_start_timestamp_ns,
        //                 MREG_VAL_GET(current_timestamp_ns));

    }

    void on_exit() {
        MFF_MCORE::StateAPASearchingOut::on_exit();
        MREG_VALMEM_GET(apa_time_counter, apa_searching_out_start_timestamp_ns) = 0;
        MREG_VAL_SET(send_planning_wait_out_flag, false);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 = 0x0;
    }

protected:

    void RoutineTask() override{
        SetAiParkingState();
        SetAiParkingWarning();
        AdaptorRoutineTask();

    }

    void SetAiParkingState() {
        MREG_VALMEM_SET(apa_report, ai_parking_state,
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE));
    }

    void SetAiParkingWarning() {
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6E_THE_MAP_IS_BEING_GENERATED_THE_USER_CAN_LEAVE_NORMALLY_AND_THE_POWER_WILL_BE_AUTOMATICALLY_POWERED_OFF_AFTER_COMPLETION));

        if (!CM(IsDoorClosed)()) {
            if(CM(IsApaModeRpaOut)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
                    
            }else if(CM(IsDoorOpenNeedToReminder)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            }
            if (CM(IsBonnetOpen)()) {
                MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
            }
            if (CM(IsTrunkOpen)()) {
                MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
            }
        }
        //无推荐方向
        if(MREG_VALMEM_GET(cp_apa_planning_info, available_park_out_direction) == 1024) {
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_84_ODD_ENV_NOT_ENABLE));
        }        

        if(!CM(IsDriverPresent)() && CM(IsApaModeApaOut)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
        }

    }

    void AdaptorRoutineTask() {
        // if((MREG_VAL_GET(apa_status) == "apa_wait_out") && 
        // (MREG_VAL_GET(send_planning_wait_out_flag) == false) && 
        // MREG_VALMEM_GET(apa_time_counter, apa_searching_out_start_timestamp_ns) != 0 &&
        // ((NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_searching_out_start_timestamp_ns)) >
        //     static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, parking).max_search_out_wait_overtime_time_sec * SEC_TO_NS))){
        //     auto seq = MFF_MCORE::SendParkingRequestToPlanning(
        //         (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PARKOUT_STANDBY);
        //     MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail, return seq is 0");
        //     MREG_VAL_SET(send_planning_wait_out_flag, true);
        // }

        if(CM(IsCurrentInMappingActiveState)() && CM(IsParkingOutStartAproved)()){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 = 0x1;
            MFF_LOG_INFO("Parkingout is ready in mapping.");
        }else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_parkin.ReservedSubElement_u32 = 0x2;
        }
        //RPA OUT mode
        if(CM(IsApaModeRpaOut)()){
            SetBits(4, MREG_VAL_GET(apaout_slot_type), MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).system_state_info.soft_switch_info[0] = 1; 
        }

    }


};

}  // namespace main
}  // namespace ep33l
}  // namespace mff