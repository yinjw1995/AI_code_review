#include "core_mlog_macro.h"
#include "core_macro.h"
#include "ovrd_state/state_region_apa.h"
#include "ovrd_state/state_apa_preactive.hpp"
#include "ovrd_state/state_apa_parking_in.hpp"
#include "ovrd_state/state_apa_searching_in.hpp"
#include "ovrd_state/state_functioning.h"
#include "ovrd_state/state_apa_searching_out.hpp"
#include "ovrd_state/state_apa_parking_paused.hpp"
#include "utils/core_factory.h"
#include "utils_common.h"
#include "const_define.h"
#include "state/state_epa.h"
#include "state/state_nsp.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateRegionAPA::Init() {
    MFF_MCORE::StateRegionAPA::Init();
    substate_add(&StateNSP::instance());
    substate_add(&StateEPA::instance());

    auto state_apa_preactive{substate_get(MFF_MCORE::NAME_STATE_APA_PREACTIVE)};
    auto state_apa_searchingin{substate_get(MFF_MCORE::NAME_STATE_APA_SEARCHINGIN)};
    auto state_apa_searchingout{substate_get(MFF_MCORE::NAME_STATE_APA_SEARCHINGOUT)};
    auto state_apa_standby{substate_get(MFF_MCORE::NAME_STATE_APA_STANDBY)};
    auto state_apa_parkingin{substate_get(MFF_MCORE::NAME_STATE_APA_PARKINGIN)};
    auto state_apa_parkingout{substate_get(MFF_MCORE::NAME_STATE_APA_PARKINGOUT)};
    auto state_apa_parkingstopping{substate_get(MFF_MCORE::NAME_STATE_APA_PARKINGSTOPPING)};
    auto state_apa_parkingpaused{substate_get(MFF_MCORE::NAME_STATE_APA_PARKINGPAUSED)};

    // //激活失败跳到stopping
    // trans_remove(MFF_MCORE::NAME_STATE_APA_PREACTIVE, MFF_MCORE::NAME_STATE_APA_SEARCHINGIN,
    //                  MFF_MCORE::CON_APA_PreActiveToSearchingIn);
    // trans_remove(MFF_MCORE::NAME_STATE_APA_PREACTIVE, MFF_MCORE::NAME_STATE_APA_SEARCHINGIN,
    //                  MFF_MCORE::CON_RPA_PreActiveToSearchingIn);
    // trans_remove(MFF_MCORE::NAME_STATE_APA_PREACTIVE, MFF_MCORE::NAME_STATE_APA_SEARCHINGOUT,
    //                  MFF_MCORE::CON_PreActiveToSearchingOut);

    trans_remove(MFF_MCORE::NAME_STATE_APA_SEARCHINGIN, MFF_MCORE::NAME_STATE_APA_SEARCHINGOUT,
                 MFF_MCORE::EVT_RequestAPASearchingOut);
    if (ENABLE(parking, pnp, lpnp_in)) {
        trans_remove(MFF_MCORE::NAME_STATE_APA_SEARCHINGIN,MFF_MCORE::NAME_STATE_APA_PREACTIVE,MFF_MCORE::EVT_RequestAPAParkingInFromLPNP);
    }
            
    trans_remove(MFF_MCORE::NAME_STATE_APA_STANDBY,MFF_MCORE::NAME_STATE_APA_SEARCHINGIN,MFF_MCORE::EVT_APAStandbyToSearchingIn);
            
// //add for after apaparkin success,  from searching in to searchingout
//     trans_evt_add(state_apa_searchingin, state_apa_searchingout, 1,
//                     MFF_MCORE::EVT_RequestAPASearchingOut,
//                     BUILD_CONDITION(CM(IsApaSearchingOutCanBeActivated)() && 
//                     (MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
//                         static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM))),
//                     nullptr);
    
    //add searchingout to standby, when enable rads event triggerred
    trans_evt_add(state_apa_searchingin, state_apa_standby, 1, "ExitParking",
                      BUILD_CONDITION(MREG_VALMEM_GET( apa_report, ai_parking_state ) != 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingCancelToStandby, this));
    
    trans_evt_add(state_apa_searchingin, state_apa_parkingstopping, 2, "ExitParking",
                      BUILD_CONDITION(MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingCancelToStandby, this));

    trans_evt_add(state_apa_searchingin, state_apa_standby, 1, "IsAPAInExitFromOtherFunction",
                      SMCOND_TRUE, 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingInToStandby, this));

    trans_cond_add(state_apa_searchingin, state_apa_parkingstopping, 1, "RPAConfirmingOverTime",
                      BUILD_CONDITION((CM(IsRPAConfirmingOverTime)() && MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE))), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingCancelToStandby, this));

    trans_cond_add(state_apa_searchingin, state_apa_parkingstopping, 1, "AVPConfirmingOverTime",
                      BUILD_CONDITION((CM(IsLiteAVPConfirmingOverTime)() && MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE))), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActAVPConfirmToStandby, this));

    trans_evt_add(state_apa_searchingout, state_apa_standby, 1,MFF_MCORE::EVT_RequestAPAStopFromApp,
                    BUILD_CONDITION(CM(IsApaModeRpaOut)()), 
                    SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingCancelToStandby, this));
    
    trans_evt_add(state_apa_searchingout, state_apa_standby, 1, "ExitSearchingOutFromICM,APAOutExitFromOtherFunction",
                     BUILD_CONDITION(CM(IsApaModeApaOut)()), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingOutToStandby, this));

    trans_evt_add(state_apa_searchingout, state_apa_standby, 1, "ExitParking",
                     BUILD_CONDITION(CM(IsApaModeApaOut)()), 
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingCancelToStandby, this));
    
    //enter state apa parking in or apa parkout with brake, not actually enter active state, when enable rads event triggerred
    // trans_evt_add(state_apa_parkingin, state_apa_parkingstopping, 1, "ExitParking",
    //                   BUILD_CONDITION((MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
    //                     static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
    //                     (MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
    //                     static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE))),
    //                   SM_BUILD_ACTION(&OvrdStateAPA::ActAPAPreactiveToStopping, this));
    
    trans_evt_add(state_apa_parkingout, state_apa_parkingstopping, 1, "APAOutExitFromOtherFunction",
                    BUILD_CONDITION(MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE) && CM(IsApaModeApaOut)()),
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingToStopping, this));
    
    // trans_cond_add(state_apa_preactive, state_apa_parkingstopping, 2, MFF_MCORE::CON_PreActiveToStopping,
    //                BUILD_CONDITION((!CM(IsInRPAStraightInOut)()) &&
    //                                GET_SUB_STATE_PTR(NAME_STATE_APA_PREACTIVE)->ActivationFailed()),
    //                SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingToStopping, this));

    //enter state apa parking in or apa parkout with brake, not actually enter active state, when enable rads event triggerred
    trans_evt_add(state_apa_parkingin, state_apa_parkingstopping, 1, "IsAPAInExitFromOtherFunction",
                      BUILD_CONDITION((MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
                        (MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE))),
                      SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingToStopping, this));
    
    // trans_cond_add(state_apa_preactive, state_apa_parkingstopping, 2, MFF_MCORE::CON_PreActiveToStopping,
    //                BUILD_CONDITION((!CM(IsInRPAStraightInOut)()) &&
    //                                GET_SUB_STATE_PTR(NAME_STATE_APA_PREACTIVE)->ActivationFailed()),
    //                SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingToStopping, this));


    // 刹车超过1min，L-sysm回到寻库状态，MFF需同步退回寻库状态
    // 刹车超过1min，WLC快捷泊车功能下，L-sysm回到静默状态，MFF需同步退回静默状态
    trans_cond_add(
        state_apa_parkingin, state_apa_searchingin, 1,
        "parking_in_to_searching_in",
        BUILD_CONDITION(
            (!CM(IsSuggestedSlotExist)() &&
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
            (CM(IsAPARequestedForWLC)() &&
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_33_AVPMAP_LOADING) )     
            ),
        BUILD_ACTION( MFF_MCORE::SendParkingRequestToPlanning(
                         (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
                         MREG_VAL_SET(wait_gearP_start_timestamp_us, NOW_US);
                         MREG_VAL_SET(suggest_slot_lost_flag, true))
                         );

    if (ENABLE(parking, apa, rpa_straight_in_out)) {
        //遥控移车过渡阶段出现抑制条件，直接退出
        trans_cond_add(
            state_apa_searchingout, state_apa_standby, 1, "searchingout_to_standby",
            BUILD_CONDITION(
                (!CM(IsRpaSearchingStraightCanBeActivated)() || CM(IsRPAQuitFromAPP)() || CM(IsInParkingStandby)() || CM(IsInParkingOff)()) &&
                MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING)    
                ),
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActSearchingOutToStandby, this));
    }
    
    trans_evt_add(
                state_apa_standby, state_apa_searchingin, 2,
                "SilentToSearchingin",
                BUILD_CONDITION(CM(IsInSilentParking)() && CM(IsApaSearchingInCanBeActivated)()),
                SM_BUILD_ACTION(&OvrdStateRegionAPA::ActAPAStandbyToSearchingIn,
                                this));
    
    trans_evt_add(
            state_apa_standby, state_apa_preactive, 1, "RequestAPAParkingInFromStandby, RequestAPAParkingInFromStandbyNearbyTargetParkingslots, RequestAPAParkingFromCruisingParkingNearby,RequestAPAParkingInFromLPNP",
            BUILD_CONDITION(CM(IsApaParkingInCanBeActivated)()),
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActAPAStandbyToParkInPreactive, this));

    trans_evt_add(state_apa_searchingout, state_apa_standby, 1,
                      "LPNPMappingfinish", SMCOND_TRUE,
                      BUILD_ACTION(MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);));

    trans_cond_add(
            state_apa_parkingout, state_apa_standby, 11,
            "ParkingOutToCruisingIn",
            BUILD_CONDITION(CM(IsCurrentInLPNPCruisingInWaiting)() &&
                            MREG_VALMEM_GET(cp_apa_planning_info, get_take_over_point) &&
                            CM(IsLPNPCruisingCanBeActivated)()),
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingOutToCruisingIn, this));

    trans_evt_add(state_apa_parkingout, state_apa_parkingstopping, 12, MFF_MCORE::EVT_ThrottleOverride,
                      BUILD_CONDITION(CM(IsAPAParkingOutCanBeTakeover)() && CM(IsGearDriveApplied)()),
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingTakeOverToStopping, this));
    
    trans_evt_add(state_apa_parkingout, state_apa_parkingstopping, 12, MFF_MCORE::EVT_SteeringOverride,
                      BUILD_CONDITION(CM(IsAPAParkingOutCanBeTakeover)() && CM(IsGearDriveApplied)()),
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingTakeOverToStopping, this));

    actor_cond_add(1, MFF_MCORE::CON_RoutineTask, 
                      BUILD_CONDITION(CM(IsCurrentInAPAStandby)() && CM(IsCurrentInRADSStandby)() && (CM(IsCurrentInLPNPStandby)() || CM(IsCurrentInLPNPPassive)())), 
                      BUILD_ACTION(SetAiParkingState();));
    //nsp related
    trans_evt_add(state_apa_standby, &StateNSP::instance(), 2, "EVT_RequestNSP",
                BUILD_CONDITION(CM(IsNSPStandbyCanBeActivated)()),
                nullptr);
               
    trans_evt_add(&StateNSPStandby::instance(), state_apa_standby, 2, "ExitParking",
                  SMCOND_TRUE,
                  BUILD_ACTION(ActNSPStandbyToStandby();));
    
    //cancel conditon IsNSPODDReady or IsAPAOutButtonLightUp to scanning_ipk&rads
    // trans_cond_add(&StateNSPStandby::instance(), state_apa_standby, 2, "Con_QuitNspStandby",
    //               BUILD_CONDITION(!CM(IsNSPODDReady)() || CM(IsAPAOutButtonLightUp)()),
    //               BUILD_ACTION(ActNSPStandbyToStandby();));

    trans_evt_add(&StateNSPStopping::instance(), state_apa_standby, 1,
                    "EVT_QuitNSPStopping",
                    SMCOND_TRUE, 
                    BUILD_ACTION(ActNSPStoppingToStandby()));
    //epa related
    trans_evt_add(
        state_apa_standby, &StateEPA::instance(), 1, "RequestEPA",
        BUILD_CONDITION(ConditionEnterEpa()),
        BUILD_ACTION(ActionEnterEPA();));

    // Confirming_EPA->Confirming_RADS
    trans_evt_add(
        &StateEPAStandby::instance(), state_apa_standby, 1, MFF_MCORE::EVT_EnableRADS,
        SMCOND_TRUE,
        BUILD_ACTION(ActionEPAToRADSConfirming();));

    trans_evt_add(
        &StateEPAStandby::instance(), state_apa_standby, 1, "ExitParking",
        SMCOND_TRUE,
        BUILD_ACTION(ActionEPAToRADSScanning();));
    trans_evt_add(
        &StateEPAStopping::instance(), state_apa_standby, 1, "ExitEPAPreactive",
        SMCOND_TRUE,
        BUILD_ACTION(ActionEPAToRADSScanning();));

    trans_cond_add(&StateEPAJudging::instance(), state_apa_standby, 1,
                   "epajudging_to_radsscanning",
                   BUILD_CONDITION(ConditionEpaJudgingtoAPAStandby()),
                   BUILD_ACTION(ActionEPAToRADSScanning();));

    trans_evt_add(&StateEPAStopping::instance(), state_apa_standby, 2, "ExitEPA",
                  SMCOND_TRUE,
                  BUILD_ACTION(ActionExitEPA();));     

    actor_cond_add(1, "send_cp_planning_info", BUILD_CONDITION(ConditionResetDisable()), 
                    BUILD_ACTION(ActionResetDisable();));

    trans_evt_add(this, state_apa_standby, 1, "CruisingCompleteBackToAPAStandby,CruisingInParkingoutFinish",
                    SMCOND_TRUE,
                    nullptr);       

    //lite avp related, move from 5.0 core
    trans_evt_add(
        state_apa_searchingin, state_apa_preactive, 1, "EVT_ActiveLiteAVP",
        BUILD_CONDITION(CM(IsLiteAVPCanBeActivated)()),
        SM_BUILD_ACTION(&OvrdStateRegionAPA::ActLiteAVPRrequestParkingin, this));

    trans_cond_add(
        state_apa_parkingin, state_apa_parkingpaused, 3, "Cond_AVP_PAUSE",
        BUILD_CONDITION(
            !CM(IsDoorClosed)() &&
            !CM(IsAPAEnterParkingWithBrake)() && CM(IsApaModeAvpIn)()),            
            SM_BUILD_ACTION(&OvrdStateRegionAPA::ActToParkingPaused, this));
        
    trans_evt_add(
    state_apa_parkingpaused, state_apa_parkingin, 3,
    "EVT_ActiveLiteAVP",
    BUILD_CONDITION(CM(IsApaModeAvpIn)() && CM(IsDoorClosed)() && CM(IsAVPPowerModeOn)()),
    SM_BUILD_ACTION(&OvrdStateRegionAPA::ActParkingPausedToParkingIn,
                    this));
        
}

void OvrdStateRegionAPA::on_enter() {
    MFF_MCORE::StateRegionAPA::on_enter();
    MREG_VAL_SET(ego_parking_slot_id, 0);
    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
   
    // 随心跟车状态清0
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x2;
    if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
        MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    }
}
void OvrdStateRegionAPA::on_exit() {
    MFF_MCORE::StateRegionAPA::on_exit();
    ResetAiparkingState();
    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VALMEM_SET(apa_report, searchingin_to_standby, false);
    MREG_VAL_SET(current_apa_state, this);
}

bool OvrdStateRegionAPA::ConditionEnterScanningRADS() {
    if (CM(IsGearDriveApplied)() && CM(IsAutoHoldActive)()) {
        return true;
    }
    return false;
}

CmResult OvrdStateRegionAPA::ConditionEpaJudgingtoAPAStandby(){
    uint64_t juding_time_counter = 
        MREG_VAL_GET(current_timestamp_ns) - MREG_VALMEM_GET(epa_info, epa_judging_start_timestamp_ns);
    if ((MREG_VALMEM_GET(epa_info, epa_judging_start_timestamp_ns) > 0) &&
        (((juding_time_counter > 3.0 * SEC_TO_NS) && CM(IsGearParkApplied)())
        || (juding_time_counter > 10.0 * SEC_TO_NS)) && 
        (MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis == 0x2)) {
        return true;
    }
    return false;
}


void OvrdStateRegionAPA::ActAPAStandbyToSearchingIn(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::SwitchPlanningMode(FunctionMode::APA); // switch to apa planning
    mff::ep33l::main::SetRunningMode(RunningMode::PARKING_APA);
     MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(
                        AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM));
    if(MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa)){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(
                        AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING));
    }
    MREG_VALMEM_SET(
        apa_report, ai_parking_warning,
        static_cast<uint32_t>(
            AIParkngWarningMsg::
                AIPARKNG_DSP_1F_SEARCH_FOR_PARKING_SPACE_SURROUNDING_ENVIRONMENT_CAREFULLY));
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
    if(MREG_VAL_GET(current_running_mode) == RunningMode::PARKING_LPNP){
        MFF_LOG_INFO("current in LPNP runningmode, not send apa runningmode.");
    }else{
        mff::ep33l::main::SetRunningMode(RunningMode::PARKING_APA);
    }
    MREG_VAL_SET(need_empty_route_id, true);
    mff::ep33l::main::SwitchPlanningMode(FunctionMode::APA);
    MFF_MCORE::StateRegionAPA::ActAPAStandbyToSearchingIn(event, trans);
}

void OvrdStateRegionAPA::ActAPAStandbyToSearchingOut(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::SwitchPlanningMode(FunctionMode::APA); // switch to apa planning
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    MFF_MCORE::StateRegionAPA::ActAPAStandbyToSearchingOut(event, trans);
     if(MREG_VAL_GET(current_running_mode) == RunningMode::PARKING_LPNP){
        MFF_LOG_INFO("current in LPNP runningmode, not send apa runningmode.");
    }else{
        MFF_LOG_IF(ERROR, 0 == mff::ep33l::main::SetRunningMode(RunningMode::PARKING_APA),
               "set running mode to parking apa fail");
        }
    if(event && event->id() == MFF_MCORE::EVT_EnterStraightInOutFromApp){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
            static_cast<uint8_t>(
                AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING));
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    }
    MREG_VAL_SET(need_empty_route_id, true);
}

void OvrdStateRegionAPA::ActPreactiveToSearchingIn(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateRegionAPA::ActPreactiveToSearchingIn(event, trans);
    // mff::ep33l::main::EnableAutoDrive(false);
    MREG_VAL_SET(wait_gearP_start_timestamp_us, NOW_US);
    MREG_VAL_SET(suggest_slot_lost_flag, true);
}

void OvrdStateRegionAPA::ActPreactiveToSearchingOut(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateRegionAPA::ActPreactiveToSearchingOut(event, trans);
    EnableAutoDrive(false);
}

void OvrdStateRegionAPA::ActPreActiveToParkingIn(SMEventPtrT event, SMTransPtrT trans) {
    if (CM(IsCurrentInLPNPCrusingParkingNearby)()) {
        MREG_VALMEM_SET(lpnp_report, from_parking_nearby_to_parkingin, true);
    }
    MFF_MCORE::StateRegionAPA::ActPreActiveToParkingIn(event, trans);
    MREG_VALMEM_SET(apa_time_counter, apa_park_in_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_GET(target_parking_slot_type) = GetTargetSlotType();
    if(CM(IsLpnpParkingModeCruising)()){
        uint32_t parkingin_track_id = 0;
        const auto during_cruising_parking_lot_map = MREG_VALMEM_GET(lpnp_report, during_cruising_parking_lot_map);
        if (MREG_VAL_GET(chosen_parking_slot_code)) {
            parkingin_track_id = MREG_VAL_GET(chosen_parking_slot_id);
        } else if (MREG_VAL_GET(lpnp_mapping_parking_space_id) > 0 && (CM(IsCurrentInLPNPCruisingComplete)())) {
            parkingin_track_id = MREG_VAL_GET(lpnp_mapping_parking_space_id);
        } else {
            parkingin_track_id = MREG_VAL_GET(suggested_parking_slot_id);
        }
        MFF_LOG_INFO("Record parking_space_track_id:%d.", parkingin_track_id);
        if(parkingin_track_id == MREG_VAL_GET(lpnp_mapping_parking_space_id)){
            MREG_VALMEM_GET(lpnp_report, cruising_parkingslot_mapid) = MREG_VAL_GET(lpnp_map_parking_space_code);
        }else{
            if(during_cruising_parking_lot_map.find(parkingin_track_id) != during_cruising_parking_lot_map.end()){
                MREG_VALMEM_GET(lpnp_report, cruising_parkingslot_mapid) = during_cruising_parking_lot_map.at(parkingin_track_id);
            }
        }
        MFF_LOG_INFO("Record parking_space_id in map:%d.", MREG_VALMEM_GET(lpnp_report, cruising_parkingslot_mapid));
        
    }
}
void OvrdStateRegionAPA::ActPreActiveToParkingOut(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateRegionAPA::ActPreActiveToParkingOut(event,trans);
    MREG_VALMEM_SET(apa_time_counter, apa_park_out_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
}

void OvrdStateRegionAPA::ActToParkingPaused(SMEventPtrT event, SMTransPtrT trans) {
    MFF_LOG_DEBUG("ActToParkingPaused: cm_result: %s",CMReg::srlz().c_str());
     SendImFilterInfo("APAParkingInToPaused");
    if (CM(IsInRPAStraightInOut)()) {
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING));
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        if(CM(IsAPAPlanningCompleteOk)()){
            //要在 发送pause指令 前判断，planning进了pause后可能无法维持complete success状态
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                    static_cast<uint32_t>(
                                        AIParkngWarningMsg::
                                            AIPARKNG_DSP_15_PARKING_DISTANCE_IS_BEYOND_LIMITATION_AUTO_PARKING_CANCEL));
        }else if(CM(IsStraightInOutObstacleExist)()){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(
                                    AIParkngWarningMsg::
                                        AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE));
        }
    }    

    if(event != nullptr && event->id() == MFF_MCORE::EVT_RequestAPAParkingPausedFromApp && 
            (CM(IsApaModeApaIn)() || CM(IsApaModeAvpIn)())){
         MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
     }
    MFF_MCORE::StateRegionAPA::ActToParkingPaused(event, trans);
}


void OvrdStateRegionAPA::ActResumeStraightInOut(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateRegionAPA::ActResumeStraightInOut(event, trans);
    if(ENABLE(parking, apa, rpa_straight_in_out, pause_parking, need_reset_direction)){
        MREG_VAL_SET(apa_planning_is_ok_with_brake, true);
    }
}


void OvrdStateRegionAPA::ActSearchingInToStandby(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("APAToOFF");
    SendImFilterInfo("APAToOFF");   
    if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
        MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    }
    MREG_VALMEM_SET(apa_report, searchingin_to_standby, true);
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    if (MREG_VAL_GET(apa_speed_high)) {
        MREG_VAL_GET(apa_speed_high) = false;
        MFF_LOG_INFO("MFF => APA: vehicle speed over limit!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(
                AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
    } else if (!CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || !CM(IsExecutorECUOK)(FunctionMode::APA, true) ||
               !CM(IsActiveSafetyFunctionsOff)() || !CM(IsIPDStatusOK)() || !CM(IsHDCAPAOFF)() ||
               CM(IsAPAMafErrorTriggered)() || CM(IsDCFunctionalSafetyTriggered)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()||
               MREG_VALMEM_GET(apa_report, from_confirming_exit) || !CM(IsOnHighVoltage)() || CM(IsChargingConnect)()
               || CM(IsGearParkFail)() || CM(IsSearchingInNeedQuitExtension)() || CM(IsAPAInExitFromOtherFunction)()
               || !CM(IsMDCanRetainApaSearching)()) {
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
        if (!CM(IsSurrCameraOK)()) {
            MFF_LOG_INFO("MFF => APA: surround cameras failure!");
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_28_CAMERA_IS_BLOCKED_TAKE_OVER_PLEASE));
        }
        if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
            MFF_LOG_INFO("MFF => APA: executor failure!");
        }
        if (!CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)()) {
            MFF_LOG_INFO("MFF => APA: other safety functions activated!");
        }
        if (!CM(IsIPDStatusOK)()) {
            MFF_LOG_INFO("MFF => APA: IPD software error activated!");
        }
        if(!CM(IsOnHighVoltage)()){
            MFF_LOG_INFO("MFF => APA: not on high voltage!");
        }
        if(CM(IsChargingConnect)()){
            MFF_LOG_INFO("MFF => APA: charging is connect");
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
        }
        if (CM(IsAPAMafErrorTriggered)()) {
            MFF_LOG_INFO("MFF => APA: MAF error triggered!");
            MFF_LOG_IF(INFO, CM(IsFTPEgoposeErrorTriggered)(), " FTP egopose error!");
            MFF_LOG_IF(INFO, CM(IsControlEgoposeErrorTriggered)(), " Control egopose error!");
            MFF_LOG_IF(INFO, CM(IsPlanningEgoposeErrorTriggered)(), " Planning egopose error!");
            MFF_LOG_IF(INFO, CM(IsControlPlanningMsgErrorTriggered)(), " Control planningmsg error!");
            MFF_LOG_IF(INFO, CM(IsUSSSequenceError)(), " USS order is wrong!");
            MFF_LOG_IF(INFO, CM(IsParkingFusionNOK)(), " Parking fusion error! detail status: %d.",
                    static_cast<int>(MREG_VAL_GET(all_nodes_report)
                                        .at(node_status::NodeType::MODULE_PARKING_FUSION)
                                        .detail_status));
            MFF_LOG_IF(INFO, CM(IsDDParkingFusionNOK)(),
                    " DD Parking fusion error! detail status: %d.",
                    static_cast<int>(MREG_VAL_GET(all_nodes_report)
                                        .at(node_status::NodeType::MODULE_DD_PARKING_FUSION)
                                        .detail_status));
            MFF_LOG_IF(INFO, CM(IsParkingFusionHeartBeatError)(), " Parking fusion heartbeat error!");
            MFF_LOG_IF(INFO, CM(IsDDParkingFusionHeartBeatError)(), " DD Parking fusion heartbeat error!");
        }
        if (CM(IsDCFunctionalSafetyTriggered)()) {
            MFF_LOG_INFO("MFF => APA: Functional Safety triggered!");
        }
        if (MREG_VALMEM_GET(apa_report, from_confirming_exit)){
            MFF_LOG_INFO("MFF => APA: searching state exit triggered!");
        }
    }  else {
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    }
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
    MREG_VALMEM_SET(apa_report, from_confirming_exit, false);
    //close light
    SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    //auto to normal
    SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
}

void OvrdStateRegionAPA::ActParkingToStopping(SMEventPtrT event, SMTransPtrT trans) {
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();

    if(CM(IsInRPAStraightInOut)()){
        MFF_MCORE::SendControlRequest(maf_system_manager::SystemCmdTypeEnum::CONTROLLER_EXIT_STRAIGHT, maf_system_manager::FunctionModeEnum::APA);
        UpdataHMIForStraightInOut(event, trans);
    }
    else{
        if ((event != nullptr && event->id() == MFF_MCORE::EVT_SteeringOverride) || CM(IsSteeringOverride)()) {
            SetInfoForCFDI("APAToOFF", 4);
        } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_GearOverride) || CM(IsGearIntervened)()) {
            SetInfoForCFDI("APAToOFF", 5);
        } else {
            SetInfoForCFDI("APAToOFF");        }   
        MREG_VAL_SET(apa_status, "apa_wait");
        UpdataHMIForApa(event, trans);
    }
    // if(CM(IsApaModeApaIn)()){
    //     SendRequestToParkingFusion(ParkFusionReqType::RECOVER_LOCK_SLOT);
    // }
    SendImFilterInfo("APAToOFF");
    MFF_MCORE::StateRegionAPA::ActParkingToStopping(event, trans);
}
void OvrdStateRegionAPA::UpdataHMIForApa(SMEventPtrT event, SMTransPtrT trans){
    const auto src = trans->src_get();
    //hack, for test, need to delete befor sop
    MFF_LOG_DEBUG("ActParkingToStopping: cm_result: %s",CMReg::srlz().c_str());

    auto &slot_type_map = MREG_VAL_GET(parking_slot_type_map);
    const auto target_slot_id = MREG_VAL_GET(ego_parking_slot_id);
    
    if ((CM(IsAPAPlanningCompleteOk)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) == 
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM) ||
                MREG_VALMEM_GET(apa_report, ai_parking_state) == 
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP) ||
                MREG_VALMEM_GET(apa_report, ai_parking_state) == 
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM))) ||
        (CM(IsWLCWiFiConnected)() && CM(IsEnteringParkingSlot)() &&
         (CM(IsWLCResultsOK)() ||
          (CM(IsWLCResultsCannotRefine)() && !CM(IsWLCParkingCounterOverLimit)()))) ||
        (!CM(IsWLCWiFiConnected)() && CM(IsEnteringParkingSlot)())) {
        //if apamode is apa in, send save environment
        if(CM(IsAPAPlanningCompleteOk)() && (CM(IsApaModeApaIn)() || CM(IsApaModeRpaIn)())){
                if(IsValidSlotType(MREG_VAL_GET(target_parking_slot_type))){
                                SendSaveEnviromentInfoRequst();
                  }
                else{
                    MREG_VAL_SET(send_reset_flag, true);
                    MREG_VAL_GET(enter_reset_flag_odo) = MREG_VAL_GET(pose_info).current_odometry;
                    MFF_LOG_INFO(" parkin slot type is not parallel, current parkin slot type is :%d",  MREG_VAL_GET(target_parking_slot_type));
                }
        }

        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING));
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_21_AUTO_PARKING_FINISH));
            MFF_LOG_INFO("StateRegionAPA,warning:0x21,auto parking finished");
        if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_52_SVP_COMPLETE));
            SyncAPAMsgtoLPNP();
                            
        }else if(CM(IsLpnpParkingModeCruising)()){
            if(CM(IsApaModeApaIn)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_58_LVP_COMPLETE));   
                MREG_VALMEM_SET(
                        lpnp_report, lpnp_parking_warning,
                        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_62_AVP_FUNCTION_FINISHED)); 
                MFF_LOG_INFO("LVPComplete, AVPFunctionFinished.");

                // parking_space_id
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status14.ReservedSubElement_u32_2 = 
                                                static_cast<uint32_t>(MREG_VALMEM_GET(lpnp_report, cruising_parkingslot_mapid));

                //map_id
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status14.ReservedSubElement_u32_1 = 
                                                static_cast<uint32_t>(MREG_VAL_GET(lpnp_parking_lot_id));

                MFF_LOG_INFO("Finish Cruising, map_id:%d. parking_space_id:%d.", 
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status14.ReservedSubElement_u32_1, 
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status14.ReservedSubElement_u32_2);
            }            
        }
        //Lite AVP related
        if(CM(IsApaModeAvpIn)()){
            //lock car
            SetBits(1, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts = 1;
            // MFF_LOG_INFO("Finish lite avp, send system manager 2.");
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 196);
        }
    } else {
        // clear rads trajectory
        mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
        if (MREG_VAL_GET(apa_speed_high)) {
            MREG_VAL_GET(apa_speed_high) = false;
            MFF_LOG_INFO("MFF => APA: vehicle speed over limit!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
        } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_SteeringOverride) || CM(IsSteeringOverride)()) {
            MFF_LOG_INFO("MFF => APA: driver steering!");
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::
                                    AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));
            MREG_VAL_SET(apa_override_quit_flag, true);
        } else if ((event != nullptr && event->id() == MFF_MCORE::EVT_GearOverride) || CM(IsGearIntervened)()) {
            MFF_LOG_INFO("MFF => APA: gear override!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
            MREG_VAL_SET(apa_override_quit_flag, true);
        } else if (CM(IsParkingQuitCmdFromFicm)() || CM(IsRPAQuitFromAPP)()) {
            if (MREG_VALMEM_GET(apa_report, from_confirming_exit)){
                MFF_LOG_INFO("MFF => APA: confirming exit triggered!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
            }else{
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
            }
            MREG_VAL_SET(apa_override_quit_flag, true);
        }  else if (CM(IsAPAPlanningCompleteFail)()) {
            MFF_LOG_INFO("MFF => APA: maf planning failure!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_3D_ABNORMAL_ENVIRONMENT__FUNCTION_EXIT));
        } else if (CM(IsPauseOvertime)() && src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_APA_PARKINGPAUSED) {
            MFF_LOG_INFO("MFF => APA: pause overtime!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
        } else if (CM(IsParkOvertime)()) {
            MFF_LOG_INFO("MFF => APA: park in overtime!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
        }else if (CM(IsAPAEnterBrakeOvertime)()) {
            MFF_LOG_INFO("MFF => APA: IsAPAEnterBrakeOvertime !");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
        } else if (CM(IsWLCWiFiConnected)() && CM(IsEnteringParkingSlot)() &&
                   !CM(IsWLCResultsOK)() &&
                   CM(IsWLCParkingCounterOverLimit)()) {
            MFF_LOG_INFO("MFF => APA-WLC: wlc_parking_counter over limit!");
            // set warning to stop wlc
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::
                                    AIPARKNG_DSP_14_FINDA_PARKING_SPACE_DECELERATE_TO_STOP_PLEASE));
        } else {
            MFF_LOG_INFO("MFF => APA: system failure!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
            if (CM(IsAPASlopeOverLimit)()) {
                MFF_LOG_INFO("MFF => APA: slope is over limit!");
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
                MFF_LOG_INFO("MFF => APA: executor ECU failure!");
            }
            if (!CM(IsAutoDriveReady)()) {
                MFF_LOG_INFO("MFF => APA: endpoint not in auto mode!");
            }
            if (!CM(IsSurrCameraOK)()) {
                MFF_LOG_INFO("MFF => APA: surround camera failure!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_28_CAMERA_IS_BLOCKED_TAKE_OVER_PLEASE));
            }
            if (!CM(IsOnHighVoltage)()) {
                MFF_LOG_INFO("MFF => APA: not on high voltage!");
            }
            if(CM(IsChargingConnect)()){
                    MFF_LOG_INFO("MFF => APA: charging is connect");
                    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
            }            
            if (CM(IsAPAMafErrorTriggered)()) {
                MFF_LOG_INFO("MFF => APA: MAF error triggered!");
                MFF_LOG_IF(INFO, CM(IsFTPEgoposeErrorTriggered)(), " FTP egopose error!");
                MFF_LOG_IF(INFO, CM(IsControlEgoposeErrorTriggered)(), " Control egopose error!");
                MFF_LOG_IF(INFO, CM(IsPlanningEgoposeErrorTriggered)(), " Planning egopose error!");
                MFF_LOG_IF(INFO, CM(IsControlPlanningMsgErrorTriggered)(), " Control planningmsg error!");
                MFF_LOG_IF(INFO, CM(IsUSSSequenceError)(), " USS order is wrong!");
                MFF_LOG_IF(INFO, CM(IsParkingFusionNOK)(), " Parking fusion error! detail status: %d.",
                        static_cast<int>(MREG_VAL_GET(all_nodes_report)
                                                .at(node_status::NodeType::MODULE_PARKING_FUSION)
                                                .detail_status));
                MFF_LOG_IF(INFO, CM(IsDDParkingFusionNOK)(),
                        " DD Parking fusion error! detail status: %d.",
                        static_cast<int>(MREG_VAL_GET(all_nodes_report)
                                                .at(node_status::NodeType::MODULE_DD_PARKING_FUSION)
                                                .detail_status));
                MFF_LOG_IF(INFO, CM(IsParkingFusionHeartBeatError)(), " Parking fusion heartbeat error!");
                MFF_LOG_IF(INFO, CM(IsDDParkingFusionHeartBeatError)(), " DD Parking fusion heartbeat error!");
            }
        }
        
        if(CM(IsApaModeAvpIn)() && MREG_VAL_GET(apa_override_quit_flag)){
            SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
            MFF_LOG_INFO("Set reserved2 close light, because of override quit");   
        }
        //quit from 44
        if(!MREG_VAL_GET(quit_from_confirming_flag)){
                MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
        }
        
         //if apa in fail, send reset to fusion
         if(CM(IsApaModeApaIn)() || CM(IsApaModeRpaIn)() || CM(IsApaModeAvpIn)()){
            MREG_VAL_SET(send_reset_flag, true);
            MREG_VAL_GET(enter_reset_flag_odo) = MREG_VAL_GET(pose_info).current_odometry;
            SetBits(0, 0b00, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
         }
        if (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_33_AVPMAP_LOADING)){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        }
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));

        if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_47_SVP_FAILURE));
            SyncAPAMsgtoLPNP();                
        }else if(CM(IsLpnpParkingModeCruising)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_66_LVP_FAILURE));
            SyncAPAMsgtoLPNP();             
        }
        //Lite AVP related
        //Lite AVP related
        if(CM(IsApaModeAvpIn)()){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts = 2;
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 197);
        }
    }
    MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
    MREG_VALMEM_SET(apa_report, from_confirming_exit, false);
    //auto to normal
    SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
}
void OvrdStateRegionAPA::UpdataHMIForStraightInOut(SMEventPtrT event, SMTransPtrT trans){
    MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_65_SVP_FAILURE));
    if (!CM(IsDoorClosed)()) {
        MFF_LOG_INFO("MFF => APA: door is open!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
        if (CM(IsBonnetOpen)()) {
            MFF_LOG_INFO("MFF => APA: hood is open!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
        }else if (CM(IsTrunkOpen)()) {
            MFF_LOG_INFO("MFF => APA: trunk is open!");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
        }
    }else if(CM(IsSteeringOverride)() || (event && event->id()=="SteeringOverride")){
        MFF_LOG_INFO("MFF => APA: SteeringOverride!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
    }else if(CM(IsBrakeOverride)() || (event && event->id()=="BrakeOverride")){
        MFF_LOG_INFO("MFF => APA: BrakeOverride!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
    }else if(CM(IsGearIntervened)() || (event && event->id()=="GearOverride")){
        MFF_LOG_INFO("MFF => APA: GearOverride!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
    }else if(CM(IsRPAQuitFromAPP)() || (event && event->id()=="RequestAPAStopFromApp")){
        MFF_LOG_INFO("MFF => APA: user stop!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    }else if(!CM(IsOnHighVoltage)()){
        MFF_LOG_INFO("MFF => APA: not in high voltage!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
    }else if(CM(IsStraightInOutNoOperationOvertime)()){
        MFF_LOG_INFO("MFF => APA: no operation overtime!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
    }else if(CM(IsStraightInOutObstacleExistOvertime)()){
        MFF_LOG_INFO("MFF => APA: obstacle overtime!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
    }else if(CM(IsAPASlopeOverLimit)()){
        MFF_LOG_INFO("MFF => APA: over limit!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_56_PLEASE_PUT_INTO_GEARPAND_GET_DOWN));
    }else if(CM(IsStraightInOutOverSpeed)()){
        MFF_LOG_INFO("MFF => APA: speed is high!");
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
    }else{
        MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
        MFF_LOG_IF(INFO, !CM(IsExecutorECUOK)(FunctionMode::APA, false), "MFF => APA: executor error!");
        MFF_LOG_IF(INFO, !CM(IsBluetoothConnectSuccess)(), "MFF => APA: bluetooth disconnect!");
        MFF_LOG_IF(INFO, !CM(IsUSSOK)(), "MFF => APA: uss error!");
        MFF_LOG_IF(INFO, !CM(IsBPEPSOk)(), "MFF => APA: bpeps error!");
        MFF_LOG_IF(INFO, !CM(IsIPDStatusOK)(), "MFF => APA: ipd error!");
        MFF_LOG_IF(INFO, !CM(IsActiveSafetyFunctionsOff)(), "MFF => APA: safety function activate!");
        MFF_LOG_IF(INFO, CM(IsAPAMafErrorTriggered)(), "MFF => APA: maf error!");
        MFF_LOG_IF(INFO, CM(IsDCFunctionalSafetyTriggered)(), "MFF => APA: functional safety triggered!");
        MFF_LOG_IF(INFO, CM(IsAPAPlanningCompleteFail)(), "MFF => APA: planning fail!");
    }
}


void OvrdStateRegionAPA::ActParkingPausedToParkingIn(SMEventPtrT event, SMTransPtrT trans) {
    //judge cmd if from app or HMI
    if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) ){
        MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN);
    }else if(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 ){
        MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
    }
    MFF_MCORE::StateRegionAPA::ActParkingPausedToParkingIn(event, trans);
}

void OvrdStateRegionAPA::ActParkingOutToStandby(SMEventPtrT event, SMTransPtrT trans) {
    ActParkingToStopping(event, trans);
}


void OvrdStateRegionAPA::ActSearchingOutToStandby(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_SET(apa_report, searchingin_to_standby, true);
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING)){
        //rpa 直入直出过渡状态退出
        UpdataHMIForStraightInOut(event, trans);
    }else{
        // clear rads trajectory
        mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
        
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));

        if (!CM(IsSurrCameraOK)() || !CM(IsUSSOK)() || !CM(IsExecutorECUOK)(FunctionMode::APA, true) ||
                   !CM(IsActiveSafetyFunctionsOff)() || !CM(IsIPDStatusOK)() || !CM(IsHDCAPAOFF)() ||
                   CM(IsAPAMafErrorTriggered)() || CM(IsDCFunctionalSafetyTriggered)() || CM(IsSCMActivated)() || CM(IsAirSuspensionAdjusting)()||
                   CM(IsSearchingOutNeedQuitExtension)() || CM(IsAPAOutExitFromOtherFunction)() || !CM(IsOnHighVoltage)() || CM(IsChargingConnect)()) {
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL));
            if (!CM(IsSurrCameraOK)()) {
                MFF_LOG_INFO("MFF => APA: surround cameras failure!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_28_CAMERA_IS_BLOCKED_TAKE_OVER_PLEASE));
            }
            if(!CM(IsOnHighVoltage)()){
                MFF_LOG_INFO("MFF => APA: not on high voltage!");
            }
            if(CM(IsChargingConnect)()){
                MFF_LOG_INFO("MFF => APA: charging is connect");
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(
                                AIParkngWarningMsg::AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE));
            }
            if (!CM(IsExecutorECUOK)(FunctionMode::APA, true)) {
                MFF_LOG_INFO("MFF => APA: executor failure!");
            }
            if (!CM(IsActiveSafetyFunctionsOff)() || !CM(IsHDCAPAOFF)()) {
                MFF_LOG_INFO("MFF => APA: other safety functions activated!");
            }
            if (!CM(IsIPDStatusOK)()) {
                MFF_LOG_INFO("MFF => APA: IPD software error activated!");
            }
            if (CM(IsAPAMafErrorTriggered)()) {
                MFF_LOG_INFO("MFF => APA: Egopose error triggered!");
            }
            if (CM(IsDCFunctionalSafetyTriggered)()) {
                MFF_LOG_INFO("MFF => APA: Functional Safety triggered!");
            }
            if(CM(IsSearchingOutNeedQuitExtension)()){
                MFF_LOG_INFO("MFF => APA: IsSearchingOutNeedQuitExtension  triggered!");
            }
            if(CM(IsAPAOutExitFromOtherFunction)()){
                MFF_LOG_INFO("MFF => APA: IsAPAOutExitFromOtherFunction  triggered!");
            }
        } else {
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        }
        MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
    }
    if(CM(IsCurrentInLPNPCruisingInWaiting)()){
        MFF_LOG_INFO("[MFF] => LPNP_In %s:, can not start cruising in", __FUNCTION__);
        TriggerEvent("QuitCruisingInWaitingWithoutActive");
    }
}

void OvrdStateRegionAPA::ActSearchingCancelToStandby(SMEventPtrT event, SMTransPtrT trans){
    if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
        MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    }
    if(MREG_VALMEM_GET( apa_report, ai_parking_state ) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
                    MREG_VAL_SET(quit_from_confirming_flag, true);
                    //close light
                    SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    }

    if(event != nullptr && event->id() == "RPAConfirmingOverTime"){
        SetBits(0, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    }
    
    //auto to normal
    SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
     MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    // SendRequestToParkingFusion(ParkFusionReqType::RECOVER_LOCK_SLOT);
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
    if(CM(IsCurrentInLPNPCruisingInWaiting)()){
        MFF_LOG_INFO("[MFF] => LPNP_In %s:, can not start cruising in", __FUNCTION__);
        TriggerEvent("QuitCruisingInWaitingWithoutActive");
    }
}

void OvrdStateRegionAPA::ActAVPConfirmToStandby(SMEventPtrT event, SMTransPtrT trans){
    if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
        MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    }
    SetBits(2, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    SetBits(3, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    if(!CM(IsDriverPresent)() && CM(IsDoorClosed)() && CM(IsGearParkApplied)()){
        SetBits(1, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]));
    }
     MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.fast_parking_sts = 2;
    // SendRequestToParkingFusion(ParkFusionReqType::RECOVER_LOCK_SLOT);
    MREG_VAL_SET(quit_from_confirming_flag, true);
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    MREG_VALMEM_SET(wlc_report, wlc_parking_counter, 0);
}

void OvrdStateRegionAPA::ActAPAPreactiveToStopping(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    // MREG_VALMEM_SET(apa_report, ai_parking_state,
    //                     static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    MFF_MCORE::StateRegionAPA::SendAPAStopRequest();
    MREG_VAL_SET(stopping_triggerby_rads_flag, true);
}
void OvrdStateRegionAPA::RoutineTask(SMEventPtrT event, SMTransPtrT trans) {
    //process speed
    MREG_VAL_GET(apa_speed_high) = false;
    const auto& config = CFG_GET(parking);
    if (CM(IsCurrentInAPASearchingin)()) {
        if ((MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE &&
             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()>
                 config.max_slot_searching_speed_kph_in_gear_d) ||
            (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE &&
             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()>
                 config.max_slot_searching_speed_kph_in_gear_r)) {
            MREG_VAL_GET(apa_speed_high) = true;
        }
    }
    if (CM(IsCurrentInAPAParkingActive)() && !CM(IsAPAEnterParkingWithBrake)()) {
        if (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()>
            config.max_auto_parking_speed_kph) {
            MREG_VAL_GET(apa_speed_high) = true;
        }
    }    

    //process obstacle
    if(!CM(IsStraightInOutObstacleExist)()){
        //对应方向上无障碍物，则实时更新
        MREG_VALMEM_SET(apa_time_counter, straight_in_out_obstacle_start_timestamp_ms, MREG_VAL_GET(current_timestamp_ms));
    }
    if (CM(IsUserKeepPressingAPP)()){
        //没有操作，则实时更新
        MREG_VALMEM_SET(apa_time_counter, straight_in_out_last_operating_time_ms,MREG_VAL_GET(current_timestamp_ms)); 
    }
    if(!CM(IsAPAEnterParkingWithBrake)() && (CM(IsRearviewMirrorClosed)() || CM(IsRearviewMirrorClosing)()) &&
             MREG_VAL_GET(mirror_warning_starttime_ns) == 0){
                MREG_VAL_GET(mirror_warning_starttime_ns) = NOW_NS;
                MFF_LOG_INFO("enter start mirror warning timestamp");
    }else if( MREG_VAL_GET(mirror_warning_starttime_ns) != 0 && 
        (CM(IsAPAEnterParkingWithBrake)() || !(CM(IsRearviewMirrorClosed)() || CM(IsRearviewMirrorClosing)()))){
                MREG_VAL_GET(mirror_warning_starttime_ns) = 0;
    }
}

void OvrdStateRegionAPA::ActAPAStandbyToParkInPreactive(SMEventPtrT event, SMTransPtrT trans){
    if (event != nullptr && event->id() == "RequestAPAParkingInFromStandbyNearbyTargetParkingslots"){
        MREG_VALMEM_GET(lpnp_report, near_target_slot) = true;
    }
    if(event != nullptr && event->id() == "RequestAPAParkingFromCruisingParkingNearby"){
        TriggerEvent(MFF_MCORE::EVT_CompleteCruising);
        MFF_LOG_INFO("%s:Trigger Complete Cruising.",__FUNCTION__);
    }
    if (ENABLE(parking, pnp, lpnp_in, cruising, cruising_parking_nearby)) {
        if (CM(IsCurrentInLPNPCrusingParkingNearby)()) {
            TriggerEvent(MFF_MCORE::EVT_CompleteCruising);
            MREG_VALMEM_SET(lpnp_report, from_parking_nearby_to_parkingin, true);
        }
    }
    MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::APA_IN);
    MREG_VAL_SET(apa_planning_is_ok_with_brake, true);
    
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);

    MREG_VAL_SET(need_empty_route_id, true);
    mff::ep33l::main::SwitchPlanningMode(FunctionMode::APA);

    if(!CM(IsCurrentInMappingActiveState)() && !CM(IsCurrentInLPNPCruisingComplete)() &&
       !CM(IsCurrentInLPNPCrusingParkingNearby)()){
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_mode) = LPNP_ParkingMode::LPNP_CRUISE_IN;
        MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    }

    GET_SUB_STATE_PTR(NAME_STATE_APA_PREACTIVE)->StartActivation();
}


// void OvrdStateRegionAPA::ActNSPStoppingToStandby(){
//      SendNSPRequestToPlanning(NSPReqCmdEnum::CLOSE);
//      uint32_t seq = EnableAutoDrive(false);
//     MFF_LOG_IF(ERROR, seq == 0, "enable auto drive fail, return seq 0");
//     MREG_VALMEM_SET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns, 0);
//     MREG_VALMEM_SET(apa_time_counter, nsp_active_standstill_start_timestamp_ns, 0);
//     MREG_VALMEM_SET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns, 0);
// }

// void OvrdStateRegionAPA::ActNSPStandbyToStandby(){
//      SendNSPRequestToPlanning(NSPReqCmdEnum::CLOSE);
//      MREG_VALMEM_SET(apa_report, ai_parking_state,
//                     static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
// }

void OvrdStateRegionAPA::ActParkingOutToCruisingIn(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);

    // TODO@zot20240118 whether need to send planning stop for reset apa planning
    uint32_t seq = MFF_MCORE::SendParkingRequestToPlanning(
        (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");

    MFF_LOG_INFO("[MFF] => LPNP_IN %s: moor out of the takeover point, enter cruisingout", __FUNCTION__);
    TriggerEvent("ParkingOutRequestCruisingIn");
}

void OvrdStateRegionAPA::ActParkingTakeOverToStopping(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING));
        MREG_VALMEM_SET(apa_report, ai_parking_warning,0xBF);
    SendAPATakeOverStopReq();
}


void OvrdStateRegionAPA::ActNSPStoppingToStandby(){
    uint32_t seq = EnableAutoDrive(false);
    MFF_LOG_IF(ERROR, seq == 0, "enable auto drive fail, return seq 0");
    MREG_VALMEM_SET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns, 0);
    MREG_VALMEM_SET(apa_time_counter, nsp_active_standstill_start_timestamp_ns, 0);
    MREG_VALMEM_SET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns, 0);
}

void OvrdStateRegionAPA::ActNSPStandbyToStandby(){
     MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
}


CmResult OvrdStateRegionAPA::ConditionEnterEpa() {
    //hack for test
    // return true;
    if (CM(IsExecutorECUOK)(FunctionMode::APA, true) && CM(IsIPDStatusOK)() &&
        CM(IsSurrCameraOK)() && CM(IsUSSOK)() && CM(IsOnHighVoltage)() && !CM(IsInSuperECOMode)() &&
        !CM(IsSCMActivated)() &&!CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && 
        (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 0.5)
        /*CM(IsVehicleStationary)()*/ && !CM(IsEPASlopeOverLimit)() && !CM(IsInCampMode)() &&
        CM(IsActiveSafetyFunctionsOff)() &&
        CM(IsInSilentStateForEPA)() && !CM(IsInExtremeDriveState)()){
        return true;
    }
    return false;
}

bool OvrdStateRegionAPA::ConditionResetDisable() {
    //hack for test
    // return true;
    if (CM(IsRadsCanExit)() && CM(IsAPACanExit)() && !CM(IsLPNPCanExit)() && CM(IsLpnpParkingModeNone)() && 
       (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE))){
        return true;
    }
    return false;
}

void OvrdStateRegionAPA::ActionResetDisable(){
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MFF_LOG_INFO("reset aiparking_state from 1 to 0.");
}

//lite avp related
void OvrdStateRegionAPA::ActLiteAVPRrequestParkingin(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::AVP_IN);
    GET_SUB_STATE_PTR(NAME_STATE_APA_PREACTIVE)->StartActivation();
}

void OvrdStateRegionAPA::SendAPAStopRequest(){
    maf_system_manager::SystemCmdChildType stop_ccmd{};
    stop_ccmd.steering_req.value = maf_system_manager::SteeringReq::STEERING_RESET;
    stop_ccmd.gear_req.value = maf_system_manager::GearReq::GEAR_P;
    stop_ccmd.brake_req.value = maf_system_manager::BrakeReq::NO_REQ;  // normal brake
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) == 1 && 
        CM(IsApaModeAvpIn)()){
            stop_ccmd.light_req.value = maf_system_manager::LightReq::NO_REQ;
            MFF_LOG_INFO("send apa stop liteAVP mode lightreq:NO_REQ");
        }else{
            stop_ccmd.light_req.value = maf_system_manager::LightReq::TURN_OFF;
    }

    uint32_t seq =
        MFF_MCORE::SendParkingRequestToPlanning(static_cast<uint32_t>(maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP),
                                     0, 0, 0, MFF_MCORE::ParkingPlanningMode::PLANNING_APA, stop_ccmd);
    MFF_LOG_IF(ERROR, 0 == seq, "send request to planning fail");
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff