#pragma once

#include "const_define.h"
#include "state_core/state_apa_parking_in.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingIn : public MFF_MCORE::StateAPAParkingIn {
public:
    OvrdStateAPAParkingIn(const std::string& name) : MFF_MCORE::StateAPAParkingIn(name) {}
    virtual ~OvrdStateAPAParkingIn() = default;

    void Init() override{
        actor_cond_add(1, "parkin_routine_task", 
                    SMCOND_TRUE,
                    BUILD_ACTION(RoutineTask();));
    }

    void on_enter(){
        MFF_MCORE::StateAPAParkingIn::on_enter();
        MREG_VAL_GET(enter_parking_in_count) = 0;
        MREG_VALMEM_SET(apa_time_counter, parking_real_active_timestamp_ns, NOW_NS);
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_apa_parking_warning_timestamp_ns = NOW_NS;
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    }

    void on_exit() {
        MREG_VAL_GET(enter_parking_in_count) = 0;
        MREG_VAL_SET(apa_enter_braking_overtime, false);
        MREG_VALMEM_SET(apa_time_counter, apa_plan_ok_start_timestamp_ns, 0);
        MREG_VALMEM_SET(apa_time_counter, apa_parkin_start_withbrake_timestamp_ns, 0);
    }
    
protected:

    void RoutineTask(){
        SetAiParkingState();
        SetAiParkingWarning();
        AdaptorRoutineTask();
    }
    void SetAiParkingState() {
        if (!CM(IsAPAEnterParkingWithBrake)()) {            
            //RPA from APP
            if(CM(IsApaModeRpaIn)() || CM(IsApaModeAvpIn)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP));
            }else{
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM));
            }
            if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_9_REMEMBER_PARKING_IN));
               
            }else if(CM(IsLpnpParkingModeCruising)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN));  
            }
        }

    }

    void SetAiParkingWarning() {
        if (MREG_VAL_GET(apa_planning_is_ok) && CM(IsDriverBraking)()) {
            const auto& config = CFG_GET(parking);
            if ((MREG_VALMEM_GET(controller_info, eps_parking_resp) == 1) ||
                (MREG_VALMEM_GET(controller_info, ibs_parking_resp) == 1) ||
                ((NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_plan_ok_start_timestamp_ns)) >
                static_cast<uint64_t>(config.max_handshake_wait_time_sec * SEC_TO_NS))) {
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
                MFF_LOG_INFO("apaparking,warning:0x25,release brake pedal and auto parking continue."); 
                if(!CM(IsLpnpParkingModeNone)()){
                    SyncAPAMsgtoLPNP();
                }
            }
        }

        if (!CM(IsAPAEnterParkingWithBrake)()) {
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_24_INTELLIGENT_PARKING_SURROUNDING_ENVIRONMENT_CAREFULLY));

            if (CM(IsWLCWiFiConnected)() &&
                MREG_VALMEM_GET(wlc_report, wlc_parking_counter) > 0 &&
                (MREG_VALMEM_GET(wlc_report, is_wlc_selected) || CM(IsAPAPlanningParkingWLC)())) {
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_B_FAILED_TO_CANCEL_AUTO_PARKING_TRY_AGAIN_OR_TAKE_OVER));
            }

            if(CM(IsLpnpParkingModeMapping)()){
                SyncAPAMsgtoLPNP();
            }else if(CM(IsLpnpParkingModeCruising)() &&
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_apa_parking_warning_timestamp_ns + 3 * SEC_TO_NS > NOW_NS){
                if(MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_BUT_OTHER_PARKING_SPACES_AVAILABLE
                ||(MREG_VALMEM_GET(lpnp_report,is_target_parking_space) &&
                ((MREG_VALMEM_GET(lpnp_report, distance_to_target_park)< MREG_VALMEM_GET(mff_config, near_target_parking)&&MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_NOT_JUDGE)||
                MREG_VAL_GET(lpnp_map_parking_space_code) == INT32_MAX)))
                {
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_54_AVPPARKING_LOT_EXISTING_AROUND_THE_DESTINATION));
                    MFF_LOG_INFO("stateApaParkingIn,warning:0x54.AVP Parking Lot Existing Around The Destination.");
                }else{
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_65_THE_INTERNET_DISABLE));
                    MFF_LOG_INFO("stateApaParkingIn,warning:0x65.");
                }
            }
        }

        // if(CM(IsBlockByObstacle)()){
        //     MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x2d);
        // }
        if(CM(IsMirrorNeedWarning)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x8f);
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
            if (CM(IsDriverBraking)()) {
                if(MREG_VALMEM_GET(apa_time_counter, apa_parkin_start_withbrake_timestamp_ns) == 0){
                    MREG_VALMEM_SET(apa_time_counter, apa_parkin_start_withbrake_timestamp_ns, NOW_NS);
                    
                }else if(NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_parkin_start_withbrake_timestamp_ns) >
                    static_cast<uint64_t>(config.max_apa_brake_wait_overtime_time_sec * SEC_TO_NS) ){
                        MREG_VAL_SET(apa_enter_braking_overtime, true);
                }
            }else if (CM(IsAutoDriveReady)() ||
            ((NOW_NS - MREG_VALMEM_GET(apa_time_counter, apa_plan_ok_start_timestamp_ns)) >
            static_cast<uint64_t>(config.max_handshake_wait_time_sec * SEC_TO_NS))) {
                    MREG_VAL_SET(apa_planning_is_ok_with_brake, false);    
            }
            
            if (!CM(IsAPAEnterParkingWithBrake)()) {    
                if(MREG_VAL_GET(enter_parking_in_count) < 5)  MREG_VAL_GET(enter_parking_in_count)++;      
                if(CM(IsApaModeRpaIn)() || CM(IsApaModeAvpIn)()){
                    SetTargetSlotCenterPosToCAN();
                }
            }
        }

    }
    

};


}  // namespace main
}  // namespace ep33l
}  // namespace mff