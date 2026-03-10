#pragma once

#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingPausedIn: public MFF_MCORE::MFFState {
public:

    OvrdStateAPAParkingPausedIn(const std::string& name) : MFF_MCORE::MFFState(name) {
        actor_cond_add(1, "parkpausedin_routine_task", SMCOND_TRUE,
                    BUILD_ACTION(OvrdStateAPAParkingPausedIn::RoutineTask()));

        //receive pausing RPA confirm from app
        actor_evt_add(100, "RPAConfirmingFromAppCmd", BUILD_CONDITION(((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP)) || 
                    (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP))) && MREG_VAL_GET(switch_to_rpa_mode_flag)), 
                    BUILD_ACTION(OvrdStateAPAParkingPausedIn::ActionRPAConfirming()));


        //Lite AVP related
        actor_evt_add(100, "LiteAVPConfirmingFromPause", BUILD_CONDITION((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)) || 
                    (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND))), 
                    BUILD_ACTION(OvrdStateAPAParkingPausedIn::ActionEnterLiteAVPPausing()));


        actor_evt_add(100, "MobileConfirming", BUILD_CONDITION((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)) || 
                    (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND))), 
                    BUILD_ACTION(OvrdStateAPAParkingPausedIn::ActionEnterRPAPausing()));


        actor_cond_add(100, "LPNPCruisingIntoRpa", 
                    BUILD_CONDITION(MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) && 
                                    (MREG_VAL_GET(current_timestamp_ns) >
                                        MREG_VALMEM_GET(apa_time_counter, apa_pause_start_timestamp_ns) + 0.05 * SEC_TO_NS)), 
                    BUILD_ACTION(MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = false;
                                    OvrdStateAPAParkingPausedIn::ActionEnterRPAPausing()));

    }
    
    virtual ~OvrdStateAPAParkingPausedIn() = default;

    void on_enter() {
        MREG_VAL_SET(current_apa_state, this);
    }

    void on_exit() {}

    static OvrdStateAPAParkingPausedIn& instance(){
        static OvrdStateAPAParkingPausedIn instance{"StateAPAParkingPausedIn"};
        return instance;
    }

protected:


    void ActionEnterLiteAVPPausing(){
        MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::AVP_IN);
        if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND))){
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP));
        }
        else{
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP));
            }
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x2;
    }


    void ActionEnterRPAPausing(){
        MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
        if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND))){
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP));
            if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND) &&
            CM(IsRPAConfirmingFromFicmAvailable)() &&
            !CM(IsRPAConfirmingFromAppAvailable)()){
                MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) = NOW_NS;
                MFF_LOG_INFO("%s,42,rpa_warning_83 time_ns",__FUNCTION__);
            }
        }
        else{
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP));

                if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN)||
                MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING)){
                    if(CM(IsRPAConfirmingFromFicmAvailable)() &&
                        !CM(IsRPAConfirmingFromAppAvailable)()){
                            MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) = NOW_NS;
                            MFF_LOG_INFO("%s,69,14,rpa_warning_83 time_ns",__FUNCTION__);
                    }
                }
            }
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x2;
        if(CM(IsLpnpParkingModeCruising)()){
            MREG_VAL_SET(rpa_need_gear_p, true);
            TriggerEvent("QuitCruisingFromRPA");
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
            MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
            MFF_LOG_INFO("Quit lpnp cruising from rpa.");
        }
    }

    void ActionRPAConfirming(){
        if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP))){
            if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) + 0.5* SEC_TO_NS > NOW_NS){
                MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag) = true;
            }
            if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag)){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,0x83);
                MFF_LOG_INFO("RPAConfirmingFromAppCmd set warning 0x83");
            }else{
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
                MFF_LOG_INFO("RPAConfirmingFromAppCmd set warning 0x42");
            }
            MFF_MCORE::SendParkingRequestToPlanning((uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE);
        }
        else{
            MREG_VAL_GET(switch_to_rpa_mode_flag) = false;
        }
    }

    void RoutineTask(){
        if(CM(IsApaModeAvpIn)()){
            static mff::utils::CmResult isLastDoorClose = false;
            if(static_cast<bool>(CM(IsDoorClosed)()) != static_cast<bool>(isLastDoorClose)){
                if(static_cast<bool>(isLastDoorClose) == false){
                    MREG_VALMEM_SET(apa_time_counter, liteAVP_resume_start_timestamp_ns, NOW_NS);
                }else{
                    MREG_VALMEM_SET(apa_time_counter, liteAVP_resume_start_timestamp_ns, 0);
                }
                isLastDoorClose = CM(IsDoorClosed)(); 
            }
            // if(MREG_VALMEM_GET(apa_time_counter, liteAVP_resume_start_timestamp_ns) != 0 && 
            //         (NOW_NS - MREG_VALMEM_GET(apa_time_counter, liteAVP_resume_start_timestamp_ns) > 3 * SEC_TO_NS)){
            //     TriggerEvent("EVT_LiteAVP_Resume");
            //     MFF_LOG_INFO("EVT_LiteAVP_Resume TRIGGERRED.");
            // }
        }

        if(!CM(IsApaModeAvpIn)() &&
            (CM(IsDriverBraking)() || !CM(IsDoorClosed)() || (CM(IsDriverAbsentOvertime)() && CM(IsApaModeApaIn)()))){
            if(CM(IsApaModeRpaInOnly)() && 
            ((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP)) || 
            (MREG_VALMEM_GET(apa_report, ai_parking_state) ==  
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP)))){
                
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP));
                if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND)&&
                CM(IsRPAConfirmingFromFicmAvailable)() &&
                !CM(IsRPAConfirmingFromAppAvailable)()){
                    MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) = NOW_NS;
                    MFF_LOG_INFO("%s,rpa_warning_83 time_ns,23,75",__FUNCTION__);
                }
            }
            else if(!CM(IsApaModeRpaInOnly)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND));
            }

        }else{
            if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP)) ||
                MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP)){
                if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP)){
                    if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) + 0.5* SEC_TO_NS > NOW_NS){
                        MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag) = true;
                    }
                    if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag)){
                        MREG_VALMEM_SET(apa_report, ai_parking_warning,0x83);
                        MFF_LOG_INFO("state76 set warning 0x83");
                    }else{
                        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
                        MFF_LOG_INFO("state76 set warning 0x42");
                        
                    }
                }

                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP));
                
                if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN)||
                MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING)){
                    if(CM(IsRPAConfirmingFromFicmAvailable)() &&
                    !CM(IsRPAConfirmingFromAppAvailable)()){
                        MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns)  = NOW_NS;
                        MFF_LOG_INFO("%s,23,76,rpa_warning_83 time_ns",__FUNCTION__);
                    }
                }
                
                // //from HMI pause to app pause
                // if(ApaMode::RPA_IN != MREG_VALMEM_GET(parking_report, apa_mode)){
                //     MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
                //     MREG_VAL_GET(switch_to_rpa_mode_flag) = true;
                //     MREG_VALMEM_SET(apa_report, ai_parking_warning,  0x83);
                // }

                // if(CM(IsApaModeRpaIn)() && !MREG_VAL_GET(switch_to_rpa_mode_flag)){
                //     MREG_VALMEM_SET(
                //         apa_report, ai_parking_warning,
                //         static_cast<uint32_t>(
                //         AIParkngWarningMsg::
                //             AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
                // }
            }else if ((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM)) ||
                (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND))){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING));
            }
        }
        
        uint64_t current_warning_time_ns = MREG_VAL_GET(current_timestamp_ns) - MREG_VAL_GET(apapaused_obstacle_warning_timestamp_ns);
        if((CM(IsAPAParkinFromFicm)() || CM(IsRPAResumeParkinFromAPP)() || CM(IsRPAParkinFromAPP)()) &&
         (CM(IsObstacleAhead)() || CM(IsNeedPauseByPlanning)())){
            if (current_warning_time_ns >
                static_cast<uint64_t>(CFG_GET(parking.max_obstacle_warning_time_sec) * SEC_TO_NS)) {
                MREG_VAL_GET(apapaused_obstacle_warning_timestamp_ns) = MREG_VAL_GET(current_timestamp_ns);
                current_warning_time_ns = 0;
            }
            if (MREG_VAL_GET(apapaused_obstacle_warning_timestamp_ns) > 0 &&
                current_warning_time_ns <=static_cast<uint64_t>(CFG_GET(parking.max_obstacle_warning_time_sec) *SEC_TO_NS)) {
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
            }
        }

        if(MREG_VALMEM_GET(apa_report, ai_parking_state) != MREG_VAL_GET(previous_pause_status)){
            if((MREG_VAL_GET(previous_pause_status) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP) ||
                MREG_VAL_GET(previous_pause_status) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP)) &&
            MREG_VAL_GET(switch_to_rpa_mode_flag) == true){
                MREG_VAL_SET(switch_to_rpa_mode_flag, false);
            }
        }

        if(CM(IsLpnpParkingModeMapping)()){
            if(!(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || CM(IsDriverAbsentOvertime)()) && CM(IsApaModeApaIn)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_62_PARKING_MAP_BUILDING_COMPLETE));
            }
        }else if(CM(IsLpnpParkingModeCruising)()){
            if(CM(IsApaModeApaIn)()){
                if(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || CM(IsDriverAbsentOvertime)()){
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND));
                }else{
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING));           
                }
            }
        }

        if(CM(IsLpnpParkingModeMapping)()||CM(IsLpnpParkingModeCruising)()){
            SyncAPAMsgtoLPNP();
        }
        
    }


};

}  // namespace main
}  // namespace core
}  // namespace mff
