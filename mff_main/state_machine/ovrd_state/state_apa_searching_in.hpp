#pragma once

#include "const_define.h"
#include "state_core/state_apa_searching_in.h"

namespace mff {
namespace ep33l {
namespace main {
    
class OvrdStateAPASearchingIn : public MFF_MCORE::StateAPASearchingIn {
public:
    OvrdStateAPASearchingIn(const std::string& name) : MFF_MCORE::StateAPASearchingIn(name) {}
    virtual ~OvrdStateAPASearchingIn() = default;

    uint8_t from_rpa_to_apa_confirming_count = 0;

    void Init() override{
        MFF_MCORE::StateAPASearchingIn::Init();
        // 43 -> 44
        actor_evt_add(100, "ManualMobileConfirming", BUILD_CONDITION(CM(IsDoorClosed)()  &&
        CM(IsSuggestedSlotExist)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING))), BUILD_ACTION(
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE));
            MREG_VAL_GET(app_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
            MREG_VAL_GET(previous_suggested_slot_id) = MREG_VAL_GET(suggested_parking_slot_id);
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
        ));
        // 97 -> 44
        actor_evt_add(102, "DIYMobileConfirming", BUILD_CONDITION((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming))), BUILD_ACTION(
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE));
            MREG_VAL_SET(diy_parking_mode, true);
            MREG_VAL_GET(app_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
            MREG_VAL_GET(previous_suggested_slot_id) = MREG_VAL_GET(suggested_parking_slot_id);
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserve_sts7 = 0x2;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ParkingOutButton = 0x0;
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
            MFF_LOG_INFO("AiParkingSts from AIPARKNG_STS_97_DIY_Confirming to 44");
        ));

        actor_evt_add(101, "LiteAVPConfirming", BUILD_CONDITION(CM(IsDoorClosed)()  &&
        CM(IsSuggestedSlotExist)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING))), BUILD_ACTION(
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 199);
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE));
            MREG_VAL_GET(app_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
            MREG_VAL_GET(previous_suggested_slot_id) = MREG_VAL_GET(suggested_parking_slot_id);
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::AVP_IN);
        ));
    }


    void on_enter() {
        MFF_MCORE::StateAPASearchingIn::on_enter();
        MREG_VALMEM_SET(wlc_report, is_wlc_selected, false);
        if(!MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa)){
            MREG_VALMEM_SET(apa_time_counter, apa_requested_start_timestamp_ns, NOW_NS);
        }else{
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING));
        }
        MREG_VAL_SET(apa_planning_is_ok, false);
        MREG_VAL_SET(apa_planning_is_ok_with_brake, true);
        MREG_VAL_SET(confirm_to_scanning_flag, false);
        MREG_VAL_SET(app_confirm_chosen_slot_id, 0);
        MREG_VAL_SET(previous_suggested_slot_id, 0);
        MREG_VALMEM_SET(apa_time_counter, rpa_confiming_start_timestamp_ms, NOW_MS);
        MREG_VALMEM_SET(apa_time_counter, liteAVP_wait_start_timestamp_ns, 0);
        MREG_VALMEM_SET(apa_time_counter, liteAVP_confirm_start_timestamp_ns, 0);
        from_rpa_to_apa_confirming_count = 0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus19.ReservedSubElement_u8 = 4;
        MREG_VAL_GET(parking_style_param).parking_style = 0;
    }

    void on_exit() {
        MREG_VAL_SET(confirm_to_scanning_flag, false);
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x0;
        MREG_VALMEM_SET(apa_time_counter, rpa_confiming_start_timestamp_ms, NOW_MS);
        MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = false;
        MREG_VALMEM_SET(apa_time_counter, liteAVP_wait_start_timestamp_ns, 0);
        MREG_VALMEM_SET(apa_time_counter, liteAVP_confirm_start_timestamp_ns, 0);
        from_rpa_to_apa_confirming_count = 0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus19.ReservedSubElement_u8 = 4;
    }


protected:
    double free_wheeling_warning_starttime_ = 0.0;

    void RoutineTask(SMEventPtrT event, SMTransPtrT trans) override{
        // todo  加个开关？
        // RetrySetRunningMode(RunningMode::PARKING_APA);
        SetAiParkingState();
        SetAiParkingWarning();
        AdaptorRoutineTask();
    }    

    void AdaptorRoutineTask() {
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
        //挂上P档后退自动，防止库位跳变溜车
        if(MREG_VAL_GET(suggest_slot_lost_flag ) && (CM(IsGearParkApplied)() || CM(IsWaitGearPOvertime)())){
            mff::ep33l::main::EnableAutoDrive(false); 
            // 授权
            MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
            MREG_VAL_SET(suggest_slot_lost_flag, false);
            MFF_LOG_INFO("set concel flag true, IsGearParkApplied:%d, IsWaitGearPOvertime:%d", 
                    static_cast<bool>(CM(IsGearParkApplied)()), static_cast<bool>(CM(IsWaitGearPOvertime)()));
        }
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
            if(CM(IsApaModeAvpIn)() ){
                if(!CM(IsDriverPresent)()){
                    if(MREG_VALMEM_GET(apa_time_counter, liteAVP_confirm_start_timestamp_ns) == 0){
                        MREG_VALMEM_GET(apa_time_counter, liteAVP_confirm_start_timestamp_ns) = NOW_NS;
                    }
                }else{
                    MREG_VALMEM_GET(apa_time_counter, liteAVP_confirm_start_timestamp_ns) = 0;
                }
            }
            else if(!CM(IsDoorClosed)() || CM(IsDriverPresent)()){
                 MREG_VALMEM_SET(apa_time_counter, rpa_confiming_start_timestamp_ms, NOW_MS);
            }
        }
        else{
            MREG_VALMEM_SET(apa_time_counter, rpa_confiming_start_timestamp_ms, NOW_MS);
        }
        //Lite AVP related
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
            if(CM(IsApaModeAvpIn)()){
                if(!CM(IsDriverDoorOpen)() && !CM(IsDriverPresent)() && CM(IsGearParkApplied)()){
                    SetBits(3, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
                }else if(CM(IsDriverDoorOpen)()){
                    SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
                }
            }
        }

        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)){
                if (MREG_VAL_GET(diy_parking_mode) == true && (MREG_VAL_GET(diy_confirm_chosen_slot_id) != MREG_VAL_GET(target_parking_slot_id))){
                    SendLiteAVPInfoToPlanning();
                    MREG_VAL_GET(diy_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
                    MFF_LOG_INFO("Send DIY Info To Planning");
                }else if(MREG_VAL_GET(ficm_confirm_chosen_slot_id) != MREG_VAL_GET(target_parking_slot_id)){
                    SendLiteAVPInfoToPlanning();
                    MREG_VAL_GET(ficm_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
                }
                //parkingstyle related
                if((MREG_VAL_GET(parking_style_param).target_recommendation_show_backin == 1) && (GetTargetSlotType() != 2) &&
                        ((MREG_VAL_GET(summary_park_conf) & 0x1) == 0x1)){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus19.ReservedSubElement_u8 = 
                        MREG_VAL_GET(parking_style_param).parking_style == 0 ? 1 : static_cast<uint8_t>(MREG_VAL_GET(parking_style_param).parking_style);
                }else{
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus19.ReservedSubElement_u8 = 4;
                }
        }else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus19.ReservedSubElement_u8 = 4;
        }

    }

    void SetAiParkingState() {
        // 10 -> 43
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM)) && 
            CM(IsSuggestedSlotExist)() && (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 0.5)) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING));
            MREG_VAL_GET(ficm_confirm_chosen_slot_id) = MREG_VAL_GET(target_parking_slot_id);
            SendLiteAVPInfoToPlanning();
        // 33(not be used)
        } else if (CM(IsAPARequestedForWLC)() || CM(IsFastAPAFromFicm)()) {
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_33_AVPMAP_LOADING));
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        // 44 -> 43
        } else if((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)) && 
                   CM(IsVehicleStationary)() && CM(IsSuggestedSlotExist)() && 
                  (( CM(IsUserChooseTargetSlot)() && MREG_VAL_GET(app_confirm_chosen_slot_id) != MREG_VAL_GET(target_parking_slot_id)) ||
                    !CM(IsGearParkApplied)()  || CM(IsCancelRPARequestedFromFicm)())){ 
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING));
            if(CM(IsCancelRPARequestedFromFicm)()){
                from_rpa_to_apa_confirming_count ++;
            }
            //for avp protect
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN);
            //auto to normal
            SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
        // 43 -> 10
        } else if((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) && 
            (!CM(IsSuggestedSlotExist)() || (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.6))){
            MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(
                    AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM));
            // SendRequestToParkingFusion(ParkFusionReqType::RECOVER_LOCK_SLOT);
            // clear rads trajectory
            mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
            MREG_VAL_SET(confirm_to_scanning_flag, true);
        }

        //10/43/44->96
        const auto config = MREG_VAL_GET(mff_config);
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM)) ||
        (MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
        (MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)))
        {
            if(CM(IsDIYConfirmingFromFicmRecived)() && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 20)
            {
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning));
                MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::DIY_AVP);
                // MFF_LOG_INFO("click DIY start button");
                MREG_VAL_SET(diy_parking_mode, true);
                MREG_VAL_GET(diy_confirm_chosen_slot_id) = 0;
            }
            if((bool)MREG_VAL_GET(diy_parkingslot_switch) == true && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 20){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo = 0x2;
            }
            else if((bool)MREG_VAL_GET(diy_parkingslot_switch) == true && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 20){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo = 0x1;
            }
            else if((bool)MREG_VAL_GET(diy_parkingslot_switch) == false){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo = 0x0;
            }
            // MFF_LOG_INFO("IntllgntParkngBtnDspInfo:%d",static_cast<uint8_t>(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo));
        }
        else{
            if ((bool)MREG_VAL_GET(diy_parkingslot_switch) == false){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo = 0x0;
            }
            else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.IntllgntParkngBtnDspInfo = 0x1;
            }
        }
        //96->10
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning))){
            // MFF_LOG_INFO("AiParkingSts is AIPARKNG_STS_96_DIY_Scaning");
          
            if (CM(IsExitDIY)() || MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 20){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM));
                // MFF_LOG_INFO("click exit DIY button");
                MREG_VAL_SET(diy_parking_mode, false);
                MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN);
            
            }
            //96->97
            else if(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 == 0x1 &&
                    MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 0.1 && CM(IsDoorAndTrunkClosed)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming));
                MREG_VAL_SET(diy_parking_mode, true);
               
                MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::DIY_AVP);
                // MFF_LOG_INFO("DIY space is available,ReservedSubElement_u8:%d",MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8);
               
            }else if(CM(IsParkingQuitCmdFromFicm)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
                MREG_VAL_SET(diy_parking_mode, false);
              
            }
            //文言
            
            if(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_C0_RESERVED));
            }else if (MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 != 0x1){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_C1_RESERVED));
            }else{
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
            }
           
        }

        //97->96/10/22/44/54
        if ((MREG_VALMEM_GET(apa_report, ai_parking_state) == 
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming))){
            // MFF_LOG_INFO("AiParkingSts is AIPARKNG_STS_97_DIY_Confirming");
           
            if (MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 != 0x1 ||
                MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1 || !CM(IsDoorAndTrunkClosed)()){
                    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning));
                MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::DIY_AVP);
                
            }
            else if(CM(IsExitDIY)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM));
                MREG_VAL_SET(diy_parking_mode, false);
                MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN); 
                    
            }else if(CM(IsParkingQuitCmdFromFicm)()){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
                MREG_VAL_SET(diy_parking_mode, false);
               
            }
           
        }

    }

    void SetAiParkingWarning() {
        if (MREG_VALMEM_GET(wlc_report, is_wlc_selected) && CM(IsWLCWiFiConnected)()) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::
                        AIPARKNG_DSP_E_WIRELESS_CHARGINGLOCATION_IS_SELECTED__PLEASE_SLOW_DOWN_AND_STOP));
        }
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == 
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)){
                static bool previous_stationary = false;
                if(previous_stationary != static_cast<bool>(CM(IsVehicleStationary)())   && !previous_stationary){
                    SendLiteAVPInfoToPlanning();
                }
                previous_stationary = static_cast<bool>(CM(IsVehicleStationary)());
                
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::
                        AIPARKNG_DSP_1D_PRESS_TO_START_PARKING_OR_GET_OFF_INPGEAR_TO_SELECTAPPOR_KEY_TO_CONTINUE_PARKING_IN));
            if(!CM(IsDriverPresent)()){
                    MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
            }
            if((from_rpa_to_apa_confirming_count < 5) && 
               (from_rpa_to_apa_confirming_count > 0)){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 198);
                from_rpa_to_apa_confirming_count ++ ;
                MFF_LOG_INFO("cancel rpa from icm and send ai_parking_msg: 198");
            }else if(from_rpa_to_apa_confirming_count >= 5){
                from_rpa_to_apa_confirming_count = 0;
            }
        }
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == 
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM)){
            MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::
                            AIPARKNG_DSP_1F_SEARCH_FOR_PARKING_SPACE_SURROUNDING_ENVIRONMENT_CAREFULLY));
            if (CM(IsSuggestedSlotExist)()) {
                MREG_VALMEM_SET(
                    apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::
                            AIPARKNG_DSP_1C_APARKING_SPACE_IS_FOUND_SELECT_ONE_OR_STOP_PLEASE));
            }
            // if(CM(IsDoorOpenNeedToReminder)()){
            //     MREG_VALMEM_SET(apa_report, ai_parking_warning,
            //                 static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            // }
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x0;
        }
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.AIScnEngn = 0x2;
            if(!CM(IsApaModeAvpIn)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x83);
            }
            if(CM(IsSteeringOverride)()){
                MREG_VALMEM_SET(
                        apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_3C_LONG_PRESS_AND_SEARCHING));
            }
            if(CM(IsGearIntervened)()){
                MREG_VALMEM_SET(
                        apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
            }
            if(!CM(IsSuggestedSlotExist)()){
                MREG_VALMEM_SET(apa_report, ai_parking_warning,  0x8b);
            }
            SetTargetSlotCenterPosToCAN();
        }
        // 要放在state的默认值后面，防止被覆盖掉
        if (!CM(IsDoorClosed)()) {
            if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)) {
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
        //改由使用表显速度,并将阈值由15km/h改为20km/h
        if (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd >
                CFG_GET(parking.searching_in_warning_speed_kph)) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::
                        AIPARKNG_DSP_17_AUTO_PARKING_RESPONDS_TO_ACCELERATION_DECELERATE_TOBELOW15KPH));
        }

        if(true == MREG_VAL_GET(confirm_to_scanning_flag)){
            if(CM(IsVehicleStationary)()){
                MREG_VAL_SET(car_slipWarning_start_timestamp_us, NOW_US);
            }else if(MREG_VAL_GET(current_timestamp_us) > MREG_VAL_GET(car_slipWarning_start_timestamp_us) + 0.7 * SEC_TO_US){
                if( !MREG_VALMEM_GET(vehicleservice_info, brake) && !MREG_VALMEM_GET(vehicleservice_info, throttle)){
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_85_SLIP_WARNING));
                }
                else{
                    MREG_VAL_SET(confirm_to_scanning_flag, false);
                    MFF_LOG_INFO(" driver takeover, stop slip warning, brake:%d, throttle: %d ",
                           MREG_VALMEM_GET(vehicleservice_info, brake),  MREG_VALMEM_GET(vehicleservice_info, throttle));
                }
            }else if( MREG_VALMEM_GET(vehicleservice_info, brake) || MREG_VALMEM_GET(vehicleservice_info, throttle)){
                    MREG_VAL_SET(confirm_to_scanning_flag, false);
                    MFF_LOG_INFO(" slip less than 0.7 second brake or throttle override========== ");
            }
        }
    }


};

}  // namespace main
}  // namespace ep33l
}  // namespace mff