#pragma once

#include "const_define.h"
#include "state_core/state_apa_standby.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAStandby : public MFF_MCORE::StateAPAStandby {
public:
    OvrdStateAPAStandby(const std::string& name) : MFF_MCORE::StateAPAStandby(name) {}
    virtual ~OvrdStateAPAStandby() = default;

    void Init() override{
        MFF_MCORE::StateAPAStandby::Init();
        actor_remove(MFF_MCORE::CON_RetryPlanningReq);
        // actor_cond_add(1, "LPNPMappingParkingOut", 
        //                BUILD_CONDITION(CM(IsCurrentInMappingActiveState)() && CM(IsAPAParkingOutAvailable)()&&
        //                                CM(IsApaSearchingOutCanBeActivated)()),
        //                BUILD_ACTION(MFF_LOG_INFO("Finish Parking and Trigger searchingout when just enter apastandby.");
        //                                 TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingOut);));
                                        
    }

    void on_enter() {
        // // reset all parking slot related data
        // MREG_VAL_GET(using_parking_slot_code_map).clear();
        // // reset the parking slot coding start value
        // MREG_VAL_SET(last_used_code, 0);
        // MREG_VAL_SET(suggested_parking_slot_id, 0);
        // MREG_VAL_SET(chosen_parking_slot_code, 0);
        // MREG_VAL_SET(chosen_parking_slot_id, 0);
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        MREG_VAL_GET(parking_slot_type_map).clear();
        MREG_VAL_SET(stopping_triggerby_rads_flag, false);
        MREG_VAL_SET(quit_from_confirming_flag, false);
        MREG_VAL_SET(enter_apa_preactive_flag, false);
        MREG_VAL_SET(send_to_planning_slot_id, 0);
        MREG_VAL_SET(ego_parking_slot_id, 0);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID = 0;
        MREG_VAL_SET(diy_parking_mode, false);
        
        MREG_VALMEM_SET(apa_time_counter, apa_standby_start_timestamp_ns,
                        MREG_VAL_GET(current_timestamp_ns));
        MREG_VAL_SET(apa_override_quit_flag, false);
        MFF_MCORE::StateAPAStandby::on_enter();
        //初始化RPA泊出标志
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).system_state_info.soft_switch_info[0] = 0; 
        //slot type
        SetBits(4, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        SetBits(5, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        SetBits(6, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
    //reset reserved[2] into 0
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[2], 0);
        //取消授权
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
        MREG_VAL_GET(parking_style_param).parking_style = 0;
    }

    void on_exit(){
        MFF_MCORE::StateAPAStandby::on_exit();
        //防止在action中覆盖on_enter中的清零
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[2], 0);
    }
    void SendSaveAndResetCmdToParkingFusion(uint32_t cmd) override {};
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff