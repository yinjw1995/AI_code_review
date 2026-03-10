#pragma once

#include "const_define.h"
#include "state_core/state_apa_parking_out.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingOut : public MFF_MCORE::StateAPAParkingOut {
public:
    OvrdStateAPAParkingOut(const std::string& name) : MFF_MCORE::StateAPAParkingOut(name) {}
    virtual ~OvrdStateAPAParkingOut() = default;

    void Init() override{
        actor_cond_add(1, "parkout_routine_task", SMCOND_TRUE,
                    BUILD_ACTION(RoutineTask();));
    }

    void on_enter(){
        MFF_MCORE::StateAPAParkingOut::on_enter();
        MREG_VAL_GET(enter_parking_in_count) = 0;
        MREG_VALMEM_SET(apa_time_counter, parking_real_active_timestamp_ns, NOW_NS);
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    }

    void on_exit() {
        MREG_VAL_SET(apa_enter_braking_overtime, false);
        MREG_VAL_SET(apa_parkout_braking_overtime, false);
        MREG_VALMEM_SET(apa_time_counter, apa_plan_ok_start_timestamp_ns, 0);
        MREG_VALMEM_SET(apa_time_counter, apa_parkout_start_withbrake_timestamp_ns, 0);
        MREG_VAL_GET(enter_parking_in_count) = 0;
    }

protected:

    void RoutineTask(){
        SetAiParkingState();
        SetAiParkingWarning();
        AdaptorRoutineTask();
    }


    void SetAiParkingState() {
        if (!CM(IsAPAEnterParkingWithBrake)()) {
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM));

            if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 81);
            }
            if(CM(IsLpnpParkingModeCruising)() && CM(IsCurrentInLPNPCruisingInWaiting)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_15_REMEMBER_PARKING_OUT));
            }
        }

    }

    void SetAiParkingWarning() {
        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE)){
            if (CM(IsDriverBraking)()) {
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
                MFF_LOG_INFO("StateAPAParkingOut,0x25,The user steps on the brake to cruisingparkout");
            }
        }

        if (MREG_VAL_GET(apa_planning_is_ok) && CM(IsDriverBraking)()) {
            const auto& config = CFG_GET(parking);
            if ((MREG_VALMEM_GET(controller_info, eps_parking_resp) == 1) ||
                (MREG_VALMEM_GET(controller_info, ibs_parking_resp) == 1) ||
                ((NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_plan_ok_start_timestamp_ns)) >
                static_cast<uint64_t>(config.max_handshake_wait_time_sec * SEC_TO_NS))) {
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
            }
        }

        if (!CM(IsAPAEnterParkingWithBrake)()) {
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_79_PAY_ATTENTION_TO_THE_COLLISIONRISK_PLEASE));

            // if(CM(IsBlockByObstacle)()){
            //     MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x2d);
            // }
            if(CM(IsAPAParkingOutCanBeTakeover)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xBE);
            }
        }

        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_15_REMEMBER_PARKING_OUT)){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_79_PAY_ATTENTION_TO_THE_COLLISIONRISK_PLEASE));
            MFF_LOG_INFO("apaparkingout,warning,0x79,current in parkingout");
        }

    }

    void AdaptorRoutineTask() {
        const auto& config = CFG_GET(parking);
        if(!CM(IsAutoDriveReady)()){
            EnableAutoDrive(true);
            MREG_VALMEM_SET(apa_time_counter, parking_real_active_timestamp_ns, NOW_NS);
        }

        if (CM(IsAPAPlanningOk)() && !CM(IsAPAEnterParkingPlanningOK)()) {
            MREG_VALMEM_SET(apa_time_counter, apa_plan_ok_start_timestamp_ns, NOW_NS);
            MREG_VAL_SET(apa_planning_is_ok, true);
        }

        if (MREG_VAL_GET(apa_planning_is_ok)) {
            // planning ok
            if (CM(IsDriverBraking)()) {
                if(MREG_VALMEM_GET(apa_time_counter, apa_parkout_start_withbrake_timestamp_ns) == 0){
                    MREG_VALMEM_SET(apa_time_counter, apa_parkout_start_withbrake_timestamp_ns, NOW_NS);
                }
                else if(NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_parkout_start_withbrake_timestamp_ns) >
                static_cast<uint64_t>(config.max_apa_brake_wait_overtime_time_sec * SEC_TO_NS) ){
                    MREG_VAL_SET(apa_enter_braking_overtime, true);
                }
            } else {
                if (CM(IsAutoDriveReady)() ||
                ((NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_plan_ok_start_timestamp_ns)) >
                static_cast<uint64_t>(config.max_handshake_wait_time_sec * SEC_TO_NS))) {
                    MREG_VAL_SET(apa_planning_is_ok_with_brake, false);
                }
            }
        }

        if (!CM(IsAPAEnterParkingWithBrake)() && MREG_VAL_GET(enter_parking_in_count) < 5) {
             MREG_VAL_GET(enter_parking_in_count)++;
        }

    }

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff