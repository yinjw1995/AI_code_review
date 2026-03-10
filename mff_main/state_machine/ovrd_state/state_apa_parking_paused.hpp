#pragma once

#include "const_define.h"
#include "state_core/state_apa_parking_paused.h"
#include "ovrd_state/state_apa_parking_paused_in.hpp"
#include "ovrd_state/state_apa_parking_paused_out.hpp"
#include "ovrd_state/state_apa_parking_paused_default.hpp"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingPaused : public MFF_MCORE::StateAPAParkingPaused {
public:
    OvrdStateAPAParkingPaused(const std::string& name) : MFF_MCORE::StateAPAParkingPaused(name) {}
    virtual ~OvrdStateAPAParkingPaused() = default;

    void Init() override{
        
        MFF_MCORE::StateAPAParkingPaused::Init();
        substate_add(&OvrdStateAPAParkingPausedIn::instance());
        substate_add(&OvrdStateAPAParkingPausedOut::instance());
        substate_add(&OvrdStateAPAParkingPausedDefault::instance());
        default_substate_set(&OvrdStateAPAParkingPausedDefault::instance());

        if(ENABLE(parking, apa, rpa_straight_in_out, pause_parking, need_remove_obstacle_before_resume)){
            actor_remove(MFF_MCORE::EVT_ResumeStraightInOutFromApp);
        }

        // 收到激活指令（前进/后退），如有障碍物，则进行二次确认，确认过后删除侧向点
        actor_evt_add(100, MFF_MCORE::EVT_ResumeStraightInOutFromApp, BUILD_CONDITION(CM(IsStraightInOutObstacleExist)()), BUILD_ACTION(
            MFF_LOG_INFO("Has obstacle! Delete the side uss points!");
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::
                                    AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
            MFF_MCORE::SendParkingRequestToPlanning(655391);// maf_system_manager::SystemCmdTypeEnum::PLANNING_REMOVE_OBSTACLE_POINTS
            MFF_MCORE::SendControlRequest(0x000b0004, maf_system_manager::FunctionModeEnum::APA);// maf_system_manager::SystemCmdTypeEnum::CONTROL_REMOVE_OBSTACLE_POINTS
        ));

        trans_cond_add(this, &OvrdStateAPAParkingPausedOut::instance(), 10, "TransToPausedOut",
                    BUILD_CONDITION(CM(IsApaModeApaOut)()||CM(IsApaModeRpaOut)()),
                   nullptr);
        
        trans_cond_add(this, &OvrdStateAPAParkingPausedIn::instance(), 10, "TransToPausedIn",
                    BUILD_CONDITION(CM(IsApaModeRpaIn)() || CM(IsApaModeAvpIn)() || CM(IsApaModeApaIn)()),
                   nullptr);
    }

    void on_enter() {
        MREG_VALMEM_SET(apa_time_counter, apa_pause_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
        MFF_MCORE::StateAPAParkingPaused::on_enter();
        if (CM(IsObstacleAhead)()) {
            MREG_VAL_GET(apapaused_obstacle_warning_timestamp_ns) = MREG_VAL_GET(current_timestamp_ns);
        }
        if(CM(IsInRPAStraightInOut)()){
            MREG_VALMEM_SET(apa_time_counter, straight_in_out_obstacle_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
            MREG_VALMEM_SET(apa_time_counter, straight_in_out_last_operating_time_ms, MREG_VAL_GET(current_timestamp_ms)); 
        }
        MREG_VALMEM_SET(wlc_report, wlc_press_continue_counter, 0);
        
        MREG_VAL_SET(have_set_standby_to_planning, false);
        MREG_VAL_GET(switch_to_rpa_mode_flag) = false;

        MREG_VAL_SET(rpa_need_gear_p, false);
        MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag) = false;
        MREG_VALMEM_SET(apa_time_counter, liteAVP_resume_start_timestamp_ns, 0);
    }

    void on_exit() {
        MFF_MCORE::StateAPAParkingPaused::on_exit();
        MREG_VAL_SET(apapaused_obstacle_warning_timestamp_ns, 0);
        MREG_VALMEM_SET(wlc_report, wlc_press_continue_counter, 0);
        MREG_VAL_GET(switch_to_rpa_mode_flag) = false;
        MREG_VAL_SET(rpa_need_gear_p, false);
        MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = false;
        MREG_VALMEM_SET(apa_time_counter, liteAVP_resume_start_timestamp_ns, 0);
        
        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_warning) == 0x42 || 
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_warning) == 0x83)
        {
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
            MFF_LOG_INFO("apaparkingpaused,lpnp_parking_warning,0x0,clean");
        }
    }

protected:


    void CheckGearP(SMEventPtrT event,SMTransPtrT trans) override{
        if(!MREG_VAL_GET(rpa_need_gear_p)){
            StateAPAParkingPaused::CheckGearP(event,trans);
        }else{
            if (!set_gear_p) {
                // 暂停过程中开主驾门，需要挂P档，如果已经挂上P档则不再发
                MFF_MCORE::SendParkingRequestToPlanning(static_cast<uint32_t>(maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P));
                set_gear_p = true;
                gear_p_starttime_ms = MREG_VAL_GET(current_timestamp_ms);
            } else if (!CM(IsGearParkApplied)() && set_gear_p) {
                // add extra gear-p cmd
                MFF_MCORE::SendParkingRequestToPlanning(static_cast<uint32_t>(maf_system_manager::SystemCmdTypeEnum::PLANNING_PAUSE_GEAR_P));
                gear_p_starttime_ms = MREG_VAL_GET(current_timestamp_ms);
            }
        }                    
    }

    void RemoveObstaclePoints(SMEventPtrT event, SMTransPtrT trans){
        MFF_MCORE::StateAPAParkingPaused::RemoveObstaclePoints(event, trans);
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::
                                AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
    }


    void PausedAction(SMEventPtrT event, SMTransPtrT trans) {
        // hmi
        // 直入直出部分HMI在 active->pause 的action中处理
        if (CM(IsApaModeApaIn)() ||CM(IsApaModeRpaIn)()||CM(IsApaModeApaOut)()||CM(IsApaModeRpaOut)()||CM(IsApaModeAvpIn)()){
            if((CM(IsDriverBraking)() || !CM(IsDoorClosed)() || 
                (CM(IsDriverAbsentOvertime)() && (CM(IsApaModeApaOut)() || CM(IsApaModeApaIn)()))) && 
                    !CM(IsApaModeAvpIn)()){
                if (CM(IsDriverBraking)() && !MREG_VAL_GET(switch_to_rpa_mode_flag)) {
                    MFF_LOG_INFO("MFF => APA: braking!");
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
                } else if (!CM(IsDoorClosed)() && !MREG_VAL_GET(switch_to_rpa_mode_flag)) {
                    MFF_LOG_INFO("MFF => APA: door is open!");
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
                    if (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BntOpenSts != 0) {
                        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
                    }
                    if (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LdspcOpenSts != 0) {
                        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
                    }
                } else if (CM(IsDriverAbsentOvertime)() && (CM(IsApaModeApaIn)()|| CM(IsApaModeApaOut)())) {
                    MFF_LOG_INFO("MFF => APA: no driver!");
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
                }
            }else {
                if (CM(IsAPAPlanningParkingWLC)() && CM(IsWLCWiFiConnected)() && CM(IsWLCDetectedObjects)()) {
                    MFF_LOG_INFO("MFF => APA: Detected objects when parking WLC slot!");
                    // set warning about wlc object
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
                    if(CM(IsResumeCmdFromFicm)()){
                        auto& press_continue_counter = MREG_VALMEM_GET(wlc_report, wlc_press_continue_counter);
                        ++press_continue_counter;
                        if (CM(IsLpnpParkingModeMapping)()){
                            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_62_PARKING_MAP_BUILDING_COMPLETE));
                        }
                    }
                } else if (CM(IsAPAPlanningParkingWLC)() && CM(IsWLCWiFiConnected)() && CM(IsWLCResultsNeedsToRefine)() &&
                    MREG_VALMEM_GET(wlc_report, wlc_parking_counter) > 0) {
                    MFF_LOG_INFO("MFF => APA: Press Continue to use WLC!");
                    // set display info to remind user to use WLC
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_12_GAS_PEDAL_IS_PRESSED_AUTO_PARKING_CANCEL));
                }else if(CM(IsNeedPauseByPlanning)() || CM(IsObstacleAheadOvertime)()){
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
                } else if (!CM(IsDriverBraking)() && CM(IsDoorClosed)() && CM(IsDriverPresent)()) {
                    if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_time_ns) + 0.5* SEC_TO_NS > NOW_NS){
                        MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag) = true;
                    }
                    if(MREG_VALMEM_GET(lpnp_report, rpa_warning_83_flag)){
                        MREG_VALMEM_SET(apa_report, ai_parking_warning,0x83);
                        MFF_LOG_INFO("other, set warning 0x83");
                    }else{
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
                        MFF_LOG_INFO("other, set warning 0x42");
                    }
                }
            }
            
          //if previous state change , update pausing start timestamp
          if(MREG_VALMEM_GET(apa_report, ai_parking_state) != MREG_VAL_GET(previous_pause_status)){
             MREG_VALMEM_SET(apa_time_counter, apa_pause_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
          }
          MREG_VAL_GET(previous_pause_status) = MREG_VALMEM_GET(apa_report, ai_parking_state);
        }  

        if(CM(IsLpnpParkingModeMapping)()){
            if(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || CM(IsDriverAbsentOvertime)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_50_MANUAL_DRIVING));
                SyncAPAMsgtoLPNP();
            }
            if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>( AiParkingSts::AIPARKNG_STS_62_PARKING_MAP_BUILDING_COMPLETE)||
            MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == 80||
            MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == 82){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                    static_cast<uint32_t>( AIParkngWarningMsg::AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE));
                        MFF_LOG_INFO("apaParkingPaused,warning:0x42,Parking pause.");
                if(CM(IsDriverAbsentOvertime)()){
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
                        MFF_LOG_INFO("apaParkingPaused,warning:0x6,IsDriverAbsentOvertime");
                }else if(CM(IsStraightInOutObstacleExist)()){
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
                        MFF_LOG_INFO("apaParkingPaused,warning:0x32,IsStraightInOutObstacleExist");
                }
            }
        }
        //mirror fold warning
        if(CM(IsMirrorNeedWarning)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x8f);
        }       
    }

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff