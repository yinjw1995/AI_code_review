#include "core_mlog_macro.h"

#include "ovrd_state/state_rads_paused.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {


OvrdStateRADSPaused::OvrdStateRADSPaused(const std::string& name): MFF_MCORE::StateRADSPaused(name) {}

void OvrdStateRADSPaused::Init(){
    MFF_MCORE::StateRADSPaused::Init();
    actor_cond_add(100, MFF_MCORE::CON_RoutineTask, SMCOND_TRUE, BUILD_ACTION(this->RoutineTask();));

}

void OvrdStateRADSPaused::on_enter(){
    MFF_MCORE::StateRADSPaused::on_enter();
    MREG_VAL_GET(rads_info).pause_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
    MREG_VAL_GET(rads_info).current_state = this;
    MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VAL_SET(rads_pause_timeout, false);


}

void OvrdStateRADSPaused::on_exit(){
    MFF_MCORE::StateRADSPaused::on_exit();
    
    MREG_VAL_GET(rads_info).previous_state = this;
}



void OvrdStateRADSPaused::RoutineTask(){
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_38_AVPARK_PAUSING) && 
        (CM(IsDriverBraking)() || 
        (!CM(IsHoodClosed)() || !CM(IsCabinDoorClosed)() ) || 
        (!CM(IsTrunkClosed)()) || 
        !CM(IsDriverPresent)())){
        
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND));
        if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_50_MANUAL_DRIVING))
        }
        if((!CM(IsHoodClosed)() || !CM(IsCabinDoorClosed)() ) || (!CM(IsGearParkApplied)() && !CM(IsTrunkClosed)())){
            // TODO(dutch): waiting for MAF 3.2 update
            // use 0x00a0011(655377) mock maf_system_manager::SystemCmdTypeEnum::PLANNING_EMERGENCY_PAUSE
            MFF_MCORE::SendRADSPlanningRequest((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P);
        }
        MREG_VAL_GET(rads_info).pause_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);

        if(CM(IsDriverBraking)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused],warning:0x25 DriverBraking is trigger!!");
        }
        if(!CM(IsHoodClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused],warning:0x2C, Hood is open!!");
        }
        if(!CM(IsCabinDoorClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused],warning:0x2C, CabinDoor is open!!");
        }
        if(!CM(IsGearParkApplied)()){
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused] Gear is not in park!!");
        }
        if(!CM(IsTrunkClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused],warning:0x2C, Trunk is open!!");
        }
        if(!CM(IsDriverPresent)()){
            MFF_LOG_INFO("[MFF][OvrdStateRADSPaused] Driver is not present!!");
        }

    }else if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND) &&
             CM(IsDoorClosed)() && 
             !CM(IsDriverBraking)() && CM(IsDriverPresent)()){
        
        MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_38_AVPARK_PAUSING));
        if (CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 80);
        }
        MREG_VAL_GET(rads_info).pause_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        
    }

    if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_38_AVPARK_PAUSING)){
        if(CM(IsRADSObstacleAhead)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
        }else{
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
        }
    }else if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND)){
        if(!CM(IsCabinDoorClosed)()){
            MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
        }else if(!CM(IsHoodClosed)()){
            MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
        }else if(!CM(IsTrunkClosed)()){
            MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
        }else if(CM(IsDriverBraking)()){
            MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
        }else if(!CM(IsDriverPresent)()){
            MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
        }
    }

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                        MREG_VAL_GET(pnp_planning_info).distance_to_destination);

    if (!CM(IsDoorClosed)()) {
        if (!rads_need_to_set_gear_p) {
            // set cmd to set the Gear P
            MFF_MCORE::SendRADSPlanningRequest((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P);
            rads_need_to_set_gear_p = true;
        } else if (!CM(IsGearParkApplied)() && rads_need_to_set_gear_p) {
            // add extra gear-p cmd
            MFF_MCORE::SendRADSPlanningRequest((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P);
        }
    } else {
        rads_need_to_set_gear_p = false;
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff






