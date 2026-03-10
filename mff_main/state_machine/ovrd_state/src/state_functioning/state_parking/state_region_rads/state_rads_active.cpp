
#include "core_mlog_macro.h"
#include "ovrd_state/state_rads_active.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
namespace mff {
namespace ep33l {
namespace main {


OvrdStateRADSActive::OvrdStateRADSActive(const std::string& name): MFF_MCORE::StateRADSActive(name) {}

void OvrdStateRADSActive::Init(){
    MFF_MCORE::StateRADSActive::Init();
    actor_remove(MFF_MCORE::CON_CheckReleaseBrake);
    actor_cond_add(100, MFF_MCORE::CON_RoutineTask, SMCOND_TRUE, BUILD_ACTION(this->RoutineTask();));

}

void OvrdStateRADSActive::on_enter() {
    // MREG_VAL_SET(current_state, this);
    MFF_MCORE::StateRADSActive::on_enter();
    MREG_VAL_GET(rads_info).current_state = this;
    MREG_VAL_GET(is_rads_enter_parking_with_brake) = true;
    MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VAL_GET(rads_vehicle_stop_timestamp_ms) = NOW_MS;
    MREG_VAL_GET(enter_parking_in_count) = 0;
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    MREG_VAL_SET(stopping_triggerby_rads_enable_flag, false);
    MREG_VALMEM_SET(apa_time_counter, rads_obstacle_exist_start_timestamp_ms, NOW_MS);
    MREG_VALMEM_SET(apa_time_counter, rads_obstacle_disappear_start_timestamp_ms, NOW_MS);
    MREG_VALMEM_SET(apa_time_counter, parking_real_active_timestamp_ns, NOW_NS);
}

void OvrdStateRADSActive::on_exit() {
    MFF_MCORE::StateRADSActive::on_exit();
    MREG_VAL_GET(is_rads_enter_parking_with_brake) = true;

    MREG_VAL_GET(rads_info).previous_state = this;
    MREG_VAL_GET(enter_parking_in_count) = 0;
}


void OvrdStateRADSActive::RoutineTask(){
    if(!CM(IsAutoDriveReady)()){
        EnableAutoDrive(true);
        MREG_VALMEM_SET(apa_time_counter, parking_real_active_timestamp_ns, NOW_NS);
    }
    if(CM(IsDriverBraking)()){
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
    }else{
        if(CM(IsAutoDriveReady)() || NOW_MUNIT > MREG_VAL_GET(rads_info).active_timestamp + mff::utils::ms(1000)){
            MREG_VAL_GET(is_rads_enter_parking_with_brake) = false;
        }
    }

    if(!CM(IsRADSEnterParkingWithBrake)()){
        if(MREG_VAL_GET(enter_parking_in_count) < 5)  MREG_VAL_GET(enter_parking_in_count)++;
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_37_AVPARKING));
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_92_RADS_PARKING_IN));
    
        if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 79);
        }
        
    }else{
        if(!CM(IsDriverPresent)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
        }
    }

    if (!CM(IsVehicleStationary)()){
        MREG_VAL_GET(rads_vehicle_stop_timestamp_ms) = NOW_MS;
    } 
    
    // if(MREG_VAL_GET(rads_obstacle_is_detected)){
    //     MREG_VALMEM_SET(
    //             apa_report, ai_parking_warning,
    //             static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2D_POWER_BUTTON_IS_PRESSED_AUTO_PARKING_CANCEL));
    //     MFF_LOG_INFO("[MFF]-> RADS Obstacle is Deteced");
    // }

    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                        MREG_VAL_GET(pnp_planning_info).distance_to_destination);
}



}  // namespace main
}  // namespace ep33l
}  // namespace mff



