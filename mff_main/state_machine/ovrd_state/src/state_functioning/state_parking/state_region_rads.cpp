#include "core_mlog_macro.h"
#include "utils/core_common_api.h"

#include "ovrd_state/state_rads_preactive.h"
#include "ovrd_state/state_rads_active.h"
#include "ovrd_state/state_region_rads.h"
// #include "state_core/state_rads_preactive.h"
#include "state_core/state_rads_standby.h"
#include "state_core/state_rads_paused.h"
#include "const_define.h"
#include "core_utils_common.hpp"

#include "utils/core_factory.h"
#include "utils_common.h"
namespace mff {
namespace ep33l {
namespace main {


OvrdStateRegionRADS::OvrdStateRegionRADS(const std::string& name): MFF_MCORE::StateRegionRADS(name) {}

void OvrdStateRegionRADS::Init() {
    MFF_MCORE::StateRegionRADS::Init();
    trans_remove(MFF_MCORE::NAME_STATE_RADS_PREACTIVE, MFF_MCORE::NAME_STATE_RADS_STANDBY,
                     MFF_MCORE::CON_RADSPreActiveToStandby);
    trans_remove(MFF_MCORE::NAME_STATE_RADS_STANDBY, MFF_MCORE::NAME_STATE_RADS_PASSIVE,
                     MFF_MCORE::CON_RADSStandbyToPassive);
    trans_remove(MFF_MCORE::NAME_STATE_RADS_PASSIVE, MFF_MCORE::NAME_STATE_RADS_STANDBY,
                     MFF_MCORE::CON_RADSPassiveToStandby);            
    
    auto state_rads_standby{substate_get(MFF_MCORE::NAME_STATE_RADS_STANDBY)};
    auto state_rads_preactive{substate_get(MFF_MCORE::NAME_STATE_RADS_PREACTIVE)};
    auto state_rads_paused{substate_get(MFF_MCORE::NAME_STATE_RADS_PAUSED)};
    auto state_rads_active{substate_get(MFF_MCORE::NAME_STATE_RADS_ACTIVE)};
    // auto state_rads_passive{substate_get(MFF_MCORE::NAME_STATE_RADS_PASSIVE)};
    auto state_rads_stopping{substate_get(MFF_MCORE::NAME_STATE_RADS_STOPPING)};


    trans_evt_add(state_rads_standby, state_rads_stopping, 100, "IsRadsExitFromOtherFunction", 
                BUILD_CONDITION(CM(IsInRadsConfirming)()),
                      SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionStandbyToStopping, this));

    // // From state **StateRADSPreActive** to other states.
    trans_cond_add(state_rads_preactive, state_rads_stopping, 50, MFF_MCORE::CON_RADSPreActiveToStandby,
                    BUILD_CONDITION(GET_SUB_STATE_PTR(NAME_STATE_RADS_PREACTIVE)->ActivationFailed()),
                    SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionPreActiveToStandby, this));
    
    trans_cond_add(state_rads_standby, state_rads_stopping, 50, MFF_MCORE::CON_RADSStandbyToPassive,
                    BUILD_CONDITION((CM(IsInRadsConfirming)() && (CM(IsSystemError)() || CM(IsControlUnitError)() || CM(IsRCTBActivated)() || CM(IsAEBActivated)() ||
                                    CM(IsRADSSpeedHigh)() || !CM(IsHDCAPAOFF)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| CM(IsInWadeMode)() || CM(IsInTraceMode)() || 
                                    CM(IsInCampMode)() || !CM(IsActiveSafetyFunctionsOff)()))), 
                    SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionStandbyToStopping, this)); 
    
    // trans_cond_add(state_rads_stopping, state_rads_standby, 50, MFF_MCORE::CON_RADSDisabledToStandby,
    //                 BUILD_CONDITION(!CM(IsSystemError)() && !CM(IsControlUnitError)() && CM(IsVehicleSpeedSatisfiedRADS)()), 
    //                 nullptr);

    // From state **StateRADSActive** to other states.
    trans_evt_add(state_rads_active, state_rads_stopping, 100, "ExitParking", SMCOND_TRUE,
                    SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionActiveToStopping, this));

    trans_evt_add(state_rads_active, state_rads_stopping, 90, MFF_MCORE::EVT_SteeringOverride, SMCOND_TRUE,
                      SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionActiveToStopping, this));

    trans_evt_add(state_rads_active, state_rads_stopping, 90, "CancelCmdFromRads,IsRadsExitFromOtherFunction", 
                    BUILD_CONDITION(CM(IsInRadsConfirming)()),
                    SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionActiveToStopping, this));
     //enter state apa parking in or apa parkout with brake, not actually enter active state, when enable rads event triggerred
    trans_evt_add(state_rads_active, state_rads_stopping, 80, "RequestEPA",
                      BUILD_CONDITION(CM(IsInRadsConfirming)()),
                      SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionPreActiveToStopping, this));
    
    // From state **StateRADSPaused** to other states.
    trans_evt_add(state_rads_paused, state_rads_stopping, 100, "ExitParking", SMCOND_TRUE,
                      SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionPausedToStopping, this));

    trans_evt_add(state_rads_paused, state_rads_stopping, 90, MFF_MCORE::EVT_SteeringOverride, SMCOND_TRUE,
                      SM_BUILD_ACTION(&OvrdStateRegionRADS::ActionPausedToStopping, this));
    
    actor_cond_add(100, MFF_MCORE::CON_RoutineTask, SMCOND_TRUE, BUILD_ACTION(RoutineTask();));
}


void OvrdStateRegionRADS::RoutineTask(){
    MREG_VAL_GET(rads_speed_high) = false;
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    if ((CM(IsCurrentInRADSActive)() && !CM(IsRADSEnterParkingWithBrake)() && 
        (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() > MREG_VALMEM_GET(mff_config, parking.rads.max_cruising_speed_mps))) ||
        (CM(IsCurrentInRADSStandby)() && CM(IsSilentParkingSpeedHigh)())) {
        MREG_VAL_GET(rads_speed_high) = true;
        }
}

void OvrdStateRegionRADS::ActionStandbyToStopping(SMEventPtrT event, SMTransPtrT trans){
    if(CM(IsRADSSpeedHigh)()){ 
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
            MFF_LOG_INFO("%s,SpeedOverLimit from User,warning coding:0x18",__FUNCTION__);       
    }
    else{
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
            MFF_LOG_INFO("%s,warning coding:0x96",__FUNCTION__);       
    }
    MREG_VALMEM_SET(apa_report, ai_parking_state,
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)); 
    SendImFilterInfo("RADSToOFF");
}
void OvrdStateRegionRADS::ActionStandbyToPassive(SMEventPtrT event, SMTransPtrT trans){
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE)){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
        if(!CM(IsOtherParkingFuncActive)() && !CM(IsVehicleSpeedSatisfiedRADS)()) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
        }else{
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
        } 
    }else{
        // 54状态为静默寻库状态，退出时不弹文言
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
    }
    MREG_VALMEM_SET(apa_report, ai_parking_state,
        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)); 
    SendImFilterInfo("RADSToOFF");
}

void OvrdStateRegionRADS::ActionActiveToStopping(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateRegionRADS::ActionActiveToStopping(event, trans);

     const auto& cm = CFG_GET(parking.rads.exit_autodrive.cm);
    MFF_LOG_INFO("[CON_RADSActiveToStopping] IsSystemError:%d,IsControlUnitError:%d,IsEPBInterfered:%d,IsVehicleSpeedTooHigh:%d,IsRADSFuncActiveTimeout:%d,IsVehicleStationaryTimeout:%d,IsPNPPlanningCompleteOk:%d,enter_parking_in_count) > 2:%d,IsPNPPlanningRunningError:%d,!IsExecutorShakeHandsOK:%d,!IsRADSEnterParkingWithBrake:%d,IsEPSRespError:%d,!IsRADSEnterParkingWithBrake:%d,IsSCURespErrorNeedQuit:%d,IsGearReverseApplied:%d,IsGearIntervened:%d,IsSteeringOverride:%d,IsRADSSpeedHigh:%d,IsParkingFunctionalSafetyTriggered:%d,IsRCTBActivated:%d,IsAEBActivated:%d,!IsHDCAPAOFF:%d,IsSCMActivated:%d,!IsABSOFF:%d,!IsTCSOFF:%d,!IsMSROFF:%d,!IsEBDOFF:%d,!IsVDCOFF:%d,IsInCampMode:%d,IsInWadeMode:%d,IsInTraceMode:%d,IsAPASlopeOverLimit:%d.",
    (bool)CM(IsSystemError)(),(bool)CM(IsControlUnitError)(),(bool)CM_ENABLE(IsEPBInterfered, cm)() ,(bool)CM_ENABLE(IsVehicleSpeedTooHigh, cm)(),(bool)CM_ENABLE(IsRADSFuncActiveTimeout, cm)(),(bool)CM_ENABLE(IsVehicleStationaryTimeout, cm)(),(bool)(CM_ENABLE(IsPNPPlanningCompleteOk, cm)()),(MREG_VAL_GET(enter_parking_in_count) > 2),
    (bool)CM_ENABLE(IsPNPPlanningRunningError, cm)(),(bool)(!CM(IsExecutorShakeHandsOK)(FunctionMode::APA)),(bool)(!CM(IsRADSEnterParkingWithBrake)()),(bool)CM(IsEPSRespError)(),(bool)(!CM(IsRADSEnterParkingWithBrake)()),(bool)CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)),(bool)CM(IsGearReverseApplied)(),(bool)CM(IsGearIntervened)(),(bool)CM(IsSteeringOverride)(),(bool)CM(IsRADSSpeedHigh)(),(bool)CM(IsParkingFunctionalSafetyTriggered)(),(bool)CM(IsRCTBActivated)(),(bool)CM(IsAEBActivated)(),(bool)(!CM(IsHDCAPAOFF)()),(bool)CM(IsSCMActivated)(),(bool)(!CM(IsABSOFF)()),(bool)(!CM(IsTCSOFF)()),(bool)(!CM(IsMSROFF)()),(bool)(!CM(IsEBDOFF)()),(bool)(!CM(IsVDCOFF)()),(bool)CM(IsInCampMode)(),(bool)CM(IsInWadeMode)(),(bool)CM(IsInTraceMode)(),(bool)CM(IsAPASlopeOverLimit)());
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();

    MFF_LOG_INFO("========================= CM(IsInRadsConfirming)() is %d, event != nullptr %s,", static_cast<bool>(CM(IsInRadsConfirming)()), event != nullptr ? "true":"false");
    if(CM(IsInRadsConfirming)()){
        MFF_LOG_INFO("====================== CM(IsInRadsConfirming)() is true!");
    }
    
    if(event != nullptr){
        MFF_LOG_INFO("=================event id %s", event->id().c_str());
    }else{
        MFF_LOG_INFO("=================event is nullptr!!!");
    }

    
    if (CM(IsInRadsConfirming)() &&
            event != nullptr ){
        if(event->id() == "IsRadsExitFromOtherFunction"){
            // clear rads trajectory
            mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
            MFF_LOG_INFO("Receive IsRadsExitFromOtherFunction command from User");
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
            if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_47_SVP_FAILURE)); 
                SyncAPAMsgtoLPNP();                      
            }
        }
        
    } else if (CM(IsInRadsConfirming)() && event != nullptr 
            ){
        if((event != nullptr && event->id() == "CancelCmdFromRads")){
            MFF_LOG_INFO("Receive CancelCmdFromRads command from User");
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
            MREG_VAL_SET(stopping_triggerby_rads_enable_flag, true);
        }
        
    }else if(CM(IsPNPPlanningCompleteOk)() && (MREG_VALMEM_GET(apa_report, ai_parking_state)
            == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_37_AVPARKING))){
        MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING));
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_95_RADS_FINISHED));
            MFF_LOG_INFO("regionrads,warning:0x95,rads finished");
        if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_52_SVP_COMPLETE));
            SyncAPAMsgtoLPNP();
        }
        // clear rads trajectory
        mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    } else {
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
        if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_47_SVP_FAILURE));
            SyncAPAMsgtoLPNP();             
        }
        // clear rads trajectory
        mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
        
    }

    SendImFilterInfo("RADSToOFF");
    UpdataHMIForRads(event, trans);
    SyncAPAMsgtoLPNP(); 
    
    if(CM(IsSystemError)()){
        MFF_LOG_WARN("IsSystemError check turns true.");
    }
    else if(CM(IsControlUnitError)()){
        MFF_LOG_WARN("IsControlUnitError check turns true.");
    }
    else if(CM(IsRADSSpeedHigh)()){
        MFF_LOG_WARN("IsRADSSpeedHigh check turns true.");
    }
    else if(CM(IsPNPPlanningCompleteOk)()){
        MFF_LOG_WARN("IsPNPPlanningCompleteOk check turns true.");
    }
    else if(CM(IsPNPPlanningRunningError)()){
        MFF_LOG_WARN("IsPNPPlanningRunningError check turns true.");
    }
    else if((!CM(IsExecutorShakeHandsOK)(FunctionMode::APA) && !CM(IsRADSEnterParkingWithBrake)())){
        MFF_LOG_WARN("executorshakehandsok is false and is enteractivewithoutbrake");
    }
    else if(!CM(IsAutoDriveReady)() && !CM(IsRADSEnterParkingWithBrake)()){
        MFF_LOG_WARN("IsAutoDriveReady is false and is enteractivewithoutbrake");
    }
    else if(!CM(IsHDCAPAOFF)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| 
                        CM(IsInWadeMode)() || CM(IsInTraceMode)() || CM(IsAPASlopeOverLimit)()){
        MFF_LOG_WARN("other functions is triggerred to stop");
    }
    
}

void OvrdStateRegionRADS::ActionPreActiveToStopping(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateRegionRADS::SendRadsStopRequest();
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    MREG_VAL_SET(stopping_triggerby_epa_flag, true);
    SendImFilterInfo("RADSToOFF");
}

void OvrdStateRegionRADS::ActionPreActiveToStandby(SMEventPtrT event, SMTransPtrT trans){
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
    UpdataHMIForRads(event, trans);
    SendImFilterInfo("RADSToOFF");
    if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_47_SVP_FAILURE));  
        SyncAPAMsgtoLPNP();                  
    }
}

void OvrdStateRegionRADS::ActionPausedToStopping(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateRegionRADS::ActionPausedToStopping(event,trans);
    MFF_MCORE::SendRADSPlanningRequest(maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE));
    // clear rads trajectory
    mff::utils::TrajectoryRecorder::instance().ClearTrajectory();

    UpdataHMIForRads(event, trans);
    SendImFilterInfo("RADSToOFF");
    if(CM(IsLpnpParkingModeMapping)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_47_SVP_FAILURE));  
        SyncAPAMsgtoLPNP();                  
    }
}

void OvrdStateRegionRADS::ActionActiveToPaused(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateRegionRADS::ActionActiveToPaused(event,trans);

    if(CM(IsDriverBraking)() || 
        (!CM(IsHoodClosed)() || !CM(IsCabinDoorClosed)() ) || 
        (!CM(IsTrunkClosed)()) || 
        !CM(IsDriverPresent)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND));
        if(CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_50_MANUAL_DRIVING))
        }
        if(CM(IsDriverBraking)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
            MFF_LOG_INFO("[MFF][ActionActiveToPaused],warning:0x25 DriverBraking is trigger!!");
        }
        if(!CM(IsHoodClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][ActionActiveToPaused],warning:0x2C, Hood is open!!");
        }
        if(!CM(IsCabinDoorClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][ActionActiveToPaused],warning:0x2C, CabinDoor is open!!");
        }
        if(!CM(IsGearParkApplied)()){
            MFF_LOG_INFO("[MFF][ActionActiveToPaused] Gear is not in park!!");
        }
        if(!CM(IsTrunkClosed)()){
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
            MFF_LOG_INFO("[MFF][ActionActiveToPaused],warning:0x2C, Trunk is open!!");
        }
        if(!CM(IsDriverPresent)()){
            MFF_LOG_INFO("[MFF][ActionActiveToPaused] Driver is not present!!");
        }
    }else{
        MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_38_AVPARK_PAUSING));
        if (CM(IsLpnpParkingModeMapping)()){
                MREG_VALMEM_SET(lpnp_report, lpnp_parking_state, 80);
        }
    }
}

void OvrdStateRegionRADS::on_enter() {
    MFF_LOG_INFO("[MFF] => Entered StateRegionRADS...\n");
}

void OvrdStateRegionRADS::on_exit() {
    MREG_VAL_GET(rads_info).current_state = this;
    if (CM(IsInRADSScanningState)() || MREG_VAL_GET(epa_enter_rads_scanning)){
        MFF_LOG_INFO("[MFF] => Rads Enter Scanning...\n");
    }
    else{
        // clear rads trajectory
        // mff::utils::TrajectoryRecorder::instance().ClearTrajectory();
        MFF_LOG_INFO("[MFF] => Exit StateRegionRADS...\n");
    }
    
    MREG_VAL_GET(rads_speed_high) = false;
}

void OvrdStateRegionRADS::UpdataHMIForRads(SMEventPtrT event, SMTransPtrT trans) {
    const auto src = trans->src_get();
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) && CM(IsCurrentInAPAStandby)()){
        if(CM(IsAPASlopeOverLimit)()          // 坡度大于5度
        || !CM(IsHDCAPAOFF)() || CM(IsSCMActivated)() || CM(IsAirSuspensionAdjusting)()||CM(IsRCTBActivated)() || CM(IsAEBActivated)()
        || CM(IsInWadeMode)() || CM(IsInTraceMode)() 
        || CM(IsInCampMode)() || !CM(IsActiveSafetyFunctionsOff)()
        || CM(IsSystemError)() || CM(IsControlUnitError)() || CM(IsEPSRespError)()
        || CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)) || !CM(IsOnHighVoltage)()
        || (src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_RADS_PREACTIVE && GET_SUB_STATE_PTR(NAME_STATE_RADS_PREACTIVE)->ActivationFailed()) // 激活失败发0x96
        ){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_96_RADS_FAILED));
            if(CM(IsAPASlopeOverLimit)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsAPASlopeOverLimit is trigger!!!")
            }
            if(!CM(IsHDCAPAOFF)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: !IsHDCAPAOFF is trigger!!!")
            }
            if(CM(IsSCMActivated)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsSCMActivated is trigger!!!")
            }
            if(CM(IsAirSuspensionAdjusting)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsAirSuspensionAdjusting is trigger!!!")
            }
            if(CM(IsInWadeMode)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsInWadeMode is trigger!!!")
            }
            if(CM(IsInTraceMode)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsInTraceMode is trigger!!!")
            }
            if(!CM(IsOnHighVoltage)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: NotOnHighVoltage is trigger!!!")
            }
            if(CM(IsParkingFunctionalSafetyTriggered)()){
                MFF_LOG_INFO("[MFF][OvrdStateRADSStandby]: IsParkingFunctionalSafetyTriggered is trigger!!!")
            }

        }else if(((src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_RADS_ACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_RADS_PREACTIVE)) && !CM(IsPNPPlanningReady)()) || 
                CM(IsPNPPlanningRunningError)() || 
                (src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_RADS_ACTIVE && CM(IsVehicleStationaryTimeout)())){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_3D_ABNORMAL_ENVIRONMENT__FUNCTION_EXIT));            
        }else if((src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_RADS_PAUSED || src->name_get() == MFF_MCORE::NAME_STATE_RADS_ACTIVE) && CM(IsRADSFuncActiveTimeout)()) || 
                (src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_RADS_PAUSED && CM(IsRADSFuncPauseTimeout)())){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL));
        }else if(CM(IsSteeringOverride)() || (event != nullptr && event->id() == MFF_MCORE::EVT_SteeringOverride)){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL));
        }else if(CM(IsGearIntervened)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL));
        }else if(CM(IsRADSSpeedHigh)()){
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL));
        }
        else{
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        }
    
    }

}



}  // namespace main
}  // namespace ep33l
}  // namespace mff


