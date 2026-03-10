#pragma once

#include "const_define.h"
#include "state_core/state_apa_parking_stopping.h"
#include "utils/common_api.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateAPAParkingStopping : public MFF_MCORE::StateAPAParkingStopping {
public:
    OvrdStateAPAParkingStopping(const std::string& name) : MFF_MCORE::StateAPAParkingStopping(name) {}
    virtual ~OvrdStateAPAParkingStopping() = default;

    bool sent_sysm_cmd = false;

    void Init(){
        MFF_MCORE::StateAPAParkingStopping::Init();
        actor_cond_add(100, "ExitLiteAVPParkingStopping",
                    BUILD_CONDITION((CM(IsApaModeAvpIn)() && 
                                    (MREG_VAL_GET(current_timestamp_ns) >parking_stopping_start_time_ + 180.0 * SEC_TO_NS))),
                    BUILD_ACTION(OvrdStateAPAParkingStopping::RPAActExitParkingStopping()));

        actor_cond_add(100, "ExitLiteAVPParkingStoppingWhenDoorOpen",
                    BUILD_CONDITION((CM(IsApaModeAvpIn)() && !CM(IsCabinDoorClosed)()) && 
                                    (MREG_VAL_GET(current_timestamp_ns) > parking_stopping_start_time_ + 3 * SEC_TO_NS) ),
                    BUILD_ACTION(OvrdStateAPAParkingStopping::RPAActExitParkingStoppingWhenDoorOpen()));

        // actor_cond_add(100, "SendAVPParkingCmdWhenSuccess",
        //             BUILD_CONDITION( CM(IsApaModeAvpIn)() && !sent_sysm_cmd && CM(IsGearParkAppliedfromTrshft)() &&
        //                              (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING))),
        //             BUILD_ACTION(MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[2], 2);
        //                          sent_sysm_cmd = true;
        //                          MFF_LOG_INFO("Finish lite avp, send system manager 2.");));
    }

    void RPAActExitParkingStopping(){
        MFF_LOG_INFO("in disable 3 minutes and lock car.");
        static uint8_t lock_debounce_counter = 0;
        SetBits(1, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
        SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
        if(lock_debounce_counter > 2){
            lock_debounce_counter = 0;
            TriggerEvent(MFF_MCORE::EVT_QuitParkingFromStopping);
        }else{
            lock_debounce_counter++;
        }
    }

    void RPAActExitParkingStoppingWhenDoorOpen(){
        static uint8_t light_debounce_counter = 0;
        MFF_LOG_INFO("in disable 3 minutes door open. ");
        SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
        if(light_debounce_counter > 2){
            light_debounce_counter = 0;
            TriggerEvent(MFF_MCORE::EVT_QuitParkingFromStopping);       
        }else{
            light_debounce_counter++; 
        }
    }

    void on_enter() {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID = 0;
        MREG_VALMEM_SET(apa_time_counter, apa_stopping_start_timestamp_ns,MREG_VAL_GET(current_timestamp_ns));
        MFF_MCORE::StateAPAParkingStopping::on_enter();

        if(CM(IsCurrentInLPNPCruisingInWaiting)()){
            // if(CM(IsAPAPlanningCompleteOk)() && CM(IsApaModeApaOut)() && CM(IsLPNPCruisingCanBeActivated)()){
            //     MFF_LOG_INFO("[MFF] => LPNP_IN %s: parking out complete, start cruising in", __FUNCTION__);
            //     TriggerEvent("ParkingOutRequestCruisingIn");
            //     TriggerEvent("CruisingInParkingoutFinish");
            // }
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE));
            CruisingFailureWarning();
        }
    }

    void on_exit() {
        MREG_VALMEM_SET(lpnp_report, from_parking_nearby_to_parkingin, false);
        ResetAiparkingState();
        sent_sysm_cmd = false;
        if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
            MFF_LOG_INFO("back to mapconfirming");
        }
        if(CM(IsLpnpParkingModeCruising)()){
            if(CM(IsApaModeApaIn)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
                MFF_LOG_INFO("finish cruising.");
            }else if(CM(IsApaModeApaOut)() && CM(IsCurrentInLPNPCruisingInWaiting)()){
                MFF_LOG_INFO("[MFF] => LPNP_In %s:, can not start cruising in", __FUNCTION__);
                TriggerEvent("QuitCruisingInWaiting");
            }
        }
        MFF_LOG_INFO("Exit apa stopping.");
    }


protected:
    CmResult CondExitParkingStopping(SMEventPtrT event, SMTransPtrT trans) { 
        if(CM(IsApaModeAvpIn)() && 
        (MREG_VALMEM_GET(apa_report, ai_parking_state) != static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING)) && 
        !MREG_VAL_GET(apa_override_quit_flag) && !MREG_VAL_GET(quit_from_confirming_flag)){
            return false;
        } 
        const auto& config = MREG_VALMEM_GET(mff_config, parking);
        double min_wait_time_sec =   MREG_VAL_GET(quit_from_confirming_flag) ? 
                MREG_VALMEM_GET(mff_config, enable_autodrive_debounce_ms) : config.min_park_disable_wait_time_sec;
        // if(!MREG_VAL_GET(stopping_triggerby_rads_flag)){
            return (((!CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)()) &&
             (MREG_VAL_GET(current_timestamp_ns) >
                            parking_stopping_start_time_ +
                        static_cast<uint64_t>(min_wait_time_sec * SEC_TO_NS))) ||
                        (MREG_VAL_GET(current_timestamp_ns) >
                            parking_stopping_start_time_ +
                        static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS)));
        // }
        // else{
        //     return !CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)() ||
        //                 (MREG_VAL_GET(current_timestamp_ns) >
        //                     parking_stopping_start_time_ +
        //                 static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, enable_autodrive_debounce_ms) * MS_TO_NS));
        // }
     }
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff