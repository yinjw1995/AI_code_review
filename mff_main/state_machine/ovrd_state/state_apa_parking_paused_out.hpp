#pragma once

#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingPausedOut: public MFF_MCORE::MFFState {
   public:
    OvrdStateAPAParkingPausedOut(const std::string& name) : MFF_MCORE::MFFState(name) {
        actor_cond_add(1, "parkpausedout_routine_task", SMCOND_TRUE,
            BUILD_ACTION(RoutineTask();));
    }
    virtual ~OvrdStateAPAParkingPausedOut() = default;

    void on_enter() {
        MREG_VAL_SET(current_apa_state, this);
    }

    void on_exit() {}

    static OvrdStateAPAParkingPausedOut& instance(){
        static OvrdStateAPAParkingPausedOut instance{"StateAPAParkingPausedOut"};
        return instance;
    }


protected:

    void RoutineTask(){
        SetAiParkingState();
        SetAiParkingWarning();
        AdaptorRoutineTask();
    }


    void SetAiParkingState() {
        if(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || (CM(IsDriverAbsentOvertime)() && CM(IsApaModeApaOut)())){
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND));
        }else{ 
            if(CM(IsApaModeApaOut)() || CM(IsApaModeRpaOut)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING));
            }
            if(!(CM(IsAPAPlanningParkingWLC)() && CM(IsWLCWiFiConnected)() && CM(IsWLCDetectedObjects)()) && CM(IsApaModeApaOut)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING));
                if (CM(IsLpnpParkingModeMapping)()){
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 82);
                }
            }
        }

        if(CM(IsLpnpParkingModeMapping)()){
            if(!(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || CM(IsDriverAbsentOvertime)()) && CM(IsApaModeApaOut)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 82);
            }
        }else if(CM(IsLpnpParkingModeCruising)()){
            if(CM(IsApaModeApaOut)() && CM(IsCurrentInLPNPCruisingInWaiting)()){
                if(CM(IsDriverBraking)() || !CM(IsDoorClosed)() || CM(IsDriverAbsentOvertime)()){
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_57_LVP_SUSPEND));
                }else{
                    MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_17_REMEMBER_PARK_OUT_PAUSING));          
                }
            }                 
        } 

    }

    void SetAiParkingWarning() {
        uint64_t current_warning_time_ns = MREG_VAL_GET(current_timestamp_ns) - MREG_VAL_GET(apapaused_obstacle_warning_timestamp_ns);
        if((CM(IsAPAParkOutFromFicm)() || CM(IsRPAOutRequestedFromApp)()|| CM(IsRPAResumeParkoutFromAPP)()) && 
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

        if(CM(IsLpnpParkingModeMapping)() || CM(IsLpnpParkingModeCruising)()){
            SyncAPAMsgtoLPNP();  
        }
        
    }

    void AdaptorRoutineTask() {}


};

}  // namespace main
}  // namespace core
}  // namespace mff
