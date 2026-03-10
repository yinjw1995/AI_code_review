#include "core_mlog_macro.h"
#include "ovrd_state/state_functioning.h"
#include "utils/core_factory.h"
#include "common_type.h"
#include "utils/core_common_api.h"

#include "state/state_epa.h"
#include "utils_common.h"
#include "state/state_nsp.h"
#include "ovrd_state/state_lpnp_passive.h"
namespace mff {
namespace ep33l {
namespace main {

OvrdFunctioning::OvrdFunctioning(const std::string& name)
    : MFF_MCORE::StateFunctioning(name),
      is_updating_calib_results_(false),
      process_finished_(false),
      ace_started_ok_(true) {}

void OvrdFunctioning::Init() {
    MFF_MCORE::StateFunctioning::Init();


    if (ENABLE(parking, pnp, lpnp_in, lpnp_cold_start)) {
        actor_remove("SetDefaultEnterLpnp");
    }

    SMStatePtrT state_manualdrive{substate_get(MFF_MCORE::NAME_STATE_MANUALDRIVE)};
    SMStatePtrT state_mpilot{substate_get(MFF_MCORE::NAME_STATE_MPILOT)};
    SMStatePtrT state_apa_searchingin{substate_get(MFF_MCORE::NAME_STATE_APA_SEARCHINGIN)};
    SMStatePtrT state_apa_standby{substate_get(MFF_MCORE::NAME_STATE_APA_STANDBY)};
    SMStatePtrT state_apa_searching_in{substate_get(MFF_MCORE::NAME_STATE_APA_SEARCHINGIN)};
    // auto state_nsp_standby{&StateNSPStandby::instance()};

    trans_evt_add(state_manualdrive, &StateEPA::instance(), 1, "RequestEPA",
                  BUILD_CONDITION(ConditionEnterEpa()),
                  BUILD_ACTION(ActionEnterEPA()));

    trans_evt_add(state_mpilot, &StateEPA::instance(), 2, "RequestEPA",
                  BUILD_CONDITION(ConditionEnterEpa()),
                  BUILD_ACTION(ActionEnterEPA()));
    
    trans_evt_add(state_manualdrive, &StateNSPStandby::instance(), 1, "EVT_RequestNSP",
                BUILD_CONDITION(CM(IsNSPStandbyCanBeActivated)()),
                nullptr);

    trans_evt_add(state_mpilot, &StateNSPStandby::instance(), 1, "EVT_RequestNSP",
                BUILD_CONDITION(CM(IsNSPStandbyCanBeActivated)()),
                nullptr);

    if (ENABLE(parking, apa, wlc, manual_wlc, fast_park_in)) {
        //wlc快捷泊车激活失败或超时，从过渡状态(searching in)退回静默寻库状态
        trans_cond_add(
            state_apa_searchingin, state_manualdrive, 1, "ExitWLCFastParkIn",
            BUILD_CONDITION(CM(IsInSilentParking)() && 
                        (CM(IsAPARequestedFromIpk)() || CM(IsInRADSScanningState)())),
            nullptr);
    }

    // RADS transition
    if (ENABLE(parking, rads)) {
        trans_remove(MFF_MCORE::NAME_STATE_MANUALDRIVE, MFF_MCORE::NAME_STATE_REGIONRADS,
                    MFF_MCORE::EVT_EnableRADS);
        trans_remove(MFF_MCORE::NAME_STATE_MPILOT, MFF_MCORE::NAME_STATE_REGIONRADS,
                    MFF_MCORE::EVT_EnableRADS);
        // trans_remove(MFF_MCORE::NAME_STATE_REGIONRADS, MFF_MCORE::NAME_STATE_MANUALDRIVE,
        //             "ExitParking");

        SMStatePtrT state_region_rads{substate_get(MFF_MCORE::NAME_STATE_REGIONRADS)};
        SMStatePtrT state_rads_standby{substate_get(MFF_MCORE::NAME_STATE_RADS_STANDBY)};
        trans_evt_add(state_manualdrive, state_region_rads, 1, MFF_MCORE::EVT_EnableRADS,
                      BUILD_CONDITION(CM(ConditionEnterRADS)()), BUILD_ACTION(
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE));));
        trans_evt_add(state_mpilot, state_region_rads, 1, MFF_MCORE::EVT_EnableRADS,
                      BUILD_CONDITION(CM(ConditionEnterRADS)()), BUILD_ACTION(
            MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE));));
        // trans_evt_add(state_rads_standby, state_manualdrive, 1, "CancelCmdFromRads",
        //                BUILD_CONDITION(CM(IsInRadsConfirming)()), SM_BUILD_ACTION(&OvrdFunctioning::ActionExitApa, this));
        actor_cond_add(1, "RADSRoutineTask", BUILD_CONDITION(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE)), 
                    SM_BUILD_ACTION(&OvrdFunctioning::RadsRoutineTask, this));
        // actor_cond_add(1, "UpdateLocation", SM_BUILD_COND(&OvrdFunctioning::ConditionEnterRADSFunc, this),
        //               SM_BUILD_ACTION(&OvrdFunctioning::ActionScanningRADS, this));

    }

    trans_evt_add(
                state_manualdrive, state_apa_searching_in, 2,
                "SilentToSearchingin",
                BUILD_CONDITION(CM(IsInSilentParking)() && CM(IsApaSearchingInCanBeActivated)()),
                SM_BUILD_ACTION(&OvrdFunctioning::ActionEnterApaSearchingIn,
                                this));

    trans_evt_add(
                state_mpilot, state_apa_searching_in, 2,
                "SilentToSearchingin",
                BUILD_CONDITION(CM(IsInSilentParking)() && CM(IsApaSearchingInCanBeActivated)()),
                SM_BUILD_ACTION(&OvrdFunctioning::ActionEnterApaSearchingIn,
                                this));

    
    if (ENABLE(parking, pnp, lpnp_in, lpnp_cold_start)) {
        // lpnp冷启动
        actor_cond_add(40, "QueryMapProviderWhenColdStart", 
                    BUILD_CONDITION(CM(IsMapproviderCanbequeryed)()),
                    BUILD_ACTION(OvrdFunctioning::QueryMapProviderWhenColdStart();));

        actor_cond_add(40, "CannotQueryMapProvider", 
                    BUILD_CONDITION(CM(IsMapproviderCannotbequeryed)()),
                    BUILD_ACTION(OvrdFunctioning::CannotQueryMapProviderWhenColdStart();));

    }

    
    start_ace_.connect(this, &OvrdFunctioning::StartOnlineCalibration, EventLoop::Policy::async);
    update_calib_results_.connect(this, &OvrdFunctioning::RequestUpdateCalibResults,
                                  EventLoop::Policy::async);

    start_lidar_ace_.connect(this, &OvrdFunctioning::StartLidarOnlineCalibration, EventLoop::Policy::async);
    request_lidar_ace_result_.connect(this, &OvrdFunctioning::RequestLidarOnlineResult, EventLoop::Policy::async);

    actor_cond_add(40, "SetSecondRunningModeToParkingFusion", BUILD_CONDITION(!MREG_VAL_GET(sentry_info_report).sentry_switch_flag && 
            IsNeedToSetSecondRunningModeToParkingFusion()),
                   BUILD_ACTION(SetSilentRunnningMode();));
    
    actor_cond_add(41, "InitSetSilentRunnningMode", BUILD_CONDITION(!MREG_VAL_GET(sentry_info_report).sentry_switch_flag && 
                CM(ODStatusOK)() && !CM(IsCurrentInParkingState)() &&
            CM(IsSlientSearchingEnable)() && !MREG_VAL_GET(init_setting_silentmode)),
                   BUILD_ACTION(InitSetSilentRunnningMode();));          
    
}

CmResult OvrdFunctioning::IsNeedToSetSecondRunningModeToParkingFusion(){
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = static_cast<node_status::NodeType>(29);
    if ((reports.find(node_type) != reports.end() &&
        reports.at(node_type).status == node_status::Status::STOP) &&
        CM(IsNeedToSendSilentParkingCommand)()) {
        return true;
    }
    return false;
}

void OvrdFunctioning::ActionManualToPilot(SMEventPtrT event, SMTransPtrT trans) {
    if (CM(IsSlientSearchingEnable)()) {
        mff::ep33l::main::SetRunningMode(RunningMode::PILOT_WITH_PSD);
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
    } else {
        mff::ep33l::main::SetRunningMode(RunningMode::PILOT);
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "idle");SendStatusToParkingFusion(ParkingFusionRequestStatus::IDLE);
        }
    }
}

void OvrdFunctioning::SetSilentRunnningMode(){
    MFF_LOG_DEBUG("parkingfusion_pending_counter_ is %d", parkingfusion_pending_counter_);
    // retry set running mode every 5s
    if(parkingfusion_pending_counter_ % 50 == 0){
        if (CM(IsSlientSearchingEnable)()) {
            mff::ep33l::main::SetRunningMode(RunningMode::PILOT_WITH_PSD);
            if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
                MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
            }
            MFF_LOG_INFO("[MFF] => Set second running mode because parkingfusion is stopping!!!\n");
        } else {
            mff::ep33l::main::SetRunningMode(RunningMode::PILOT);
            if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
                MREG_VAL_SET(apa_status, "idle");SendStatusToParkingFusion(ParkingFusionRequestStatus::IDLE);
            }
        }
    }
    // retry 5 times at most 
    if(parkingfusion_pending_counter_ <= 200){
        parkingfusion_pending_counter_++;
    }
}

void OvrdFunctioning::InitSetSilentRunnningMode(){
        mff::ep33l::main::SetRunningMode(RunningMode::PILOT_WITH_PSD);
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
        MFF_LOG_INFO("[MFF] => InitSetSilentRunnningMode when od is ready, set PILOT_WITH_PSD");
        MREG_VAL_SET(init_setting_silentmode, true);
}
CmResult OvrdFunctioning::ConditionEnterEpa() {
    //hack for epa test
    // return true;
    if (CM(IsExecutorECUOK)(FunctionMode::APA, true) && CM(IsIPDStatusOK)() &&
        CM(IsSurrCameraOK)() && CM(IsUSSOK)() && CM(IsOnHighVoltage)() && !CM(IsInSuperECOMode)() &&
        !CM(IsSCMActivated)() &&!CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && 
        (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 0.5)
        /*CM(IsVehicleStationary)()*/ && !CM(IsEPASlopeOverLimit)() && !CM(IsInCampMode)() &&
        CM(IsActiveSafetyFunctionsOff)() &&
        CM(IsInSilentStateForEPA)()){
        return true;
    }
    return false;
}

CmResult OvrdFunctioning::ConditionEnterSilentParking() {
    if ((CM(IsGearNeutralApplied)() || CM(IsGearReverseApplied)())) {
        return true;
    }
    return false;
}

bool OvrdFunctioning::ConditionEnterScanningRADS() {
    if (CM(IsGearDriveApplied)()) {
        return true;
    }
    return false;
}


void OvrdFunctioning::on_enter() {
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[3], 1);
    MREG_VAL_SET(current_state, this);
    if (persistent_log_.is_open()) {
        MFF_LOG_INFO("StateFunctioning: persistent log file handler was opened before.");
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void OvrdFunctioning::on_exit() {
    if (persistent_log_.is_open()) {
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void OvrdFunctioning::RadsRoutineTask(SMEventPtrT event, SMTransPtrT trans){
    // 记录轨迹
    mff::utils::TrajectoryRecorder::instance().UpdateLocation(MREG_VAL_GET(current_mla_location), ((bool)CM(IsGearDriveApplied)() || (bool)CM(IsGearNeutralApplied)()), 0.0);
    MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag && !CM(IsGearParkApplied)(),"[RADS] OvrdStateRADSStandby TRAJ LENGTH IS %f", mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength());

    // 发送循迹按钮高亮与否 0x2-高亮；0x1-不高亮
    if (CM(IsOnHighVoltage)() && CM(IsExecutorECUOK)(FunctionMode::APA, true) && 
            CM(IsIPDStatusOK)()  && CM(IsAvailableRouteExist)()){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.rvrs_trckng_btn_dsp = 0x2;
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.rvrs_trckng_btn_dsp = 0x1;
    }
}

void OvrdFunctioning::RoutineTask(SMEventPtrT event, SMTransPtrT trans) {
    MFF_LOG_DEBUG("@@@@@@@@@@@enable:%d.", MREG_VALMEM_GET(accautotocp,enable_accautotocp));
    MFF_LOG_DEBUG("[OD] init_timestamp_us:%lu,od_filter_sent:%d,od_filter_sent_count:%d.",
            MREG_VAL_GET(init_timestamp_us), MREG_VAL_GET(od_filter_sent), MREG_VAL_GET(od_filter_sent_count));
    // MFF_LOG_INFO("Is2VFailSafeNeedWarning:%d.", CM(Is2VFailSafeNeedWarning)());
    MFF_LOG_DEBUG("current_cruise_speed:%d.", MREG_VAL_GET(cruise_speed));
    MFF_MCORE::StateFunctioning::RoutineTask(event, trans);
    //for slif
    ClearSpeedLimitOnTurnOrUturn();
    if(CM(IsTrafficlightStartStopFunctionOn)() && CM(IsCurrentInPilotActiveState)()){
        MFF_LOG_DEBUG("start_stop: planning_direction:%d. warning_type:%d. aurix_switch:%d.",
                MREG_VALMEM_GET(start_stop_reminder_report, planning_direction),
                MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TrfcLghtFuctionSw);
    }
    if (ENABLE(parking, apa, wlc)) {
        ProcessWlcReadySignal();
    }
    ProcessLidarOnlineCalib();
    if(!MREG_VAL_GET(lidar_online_calibration_is_starting)) ProcessOnlineCalib();
    SendCancelAuthorizationToSysM();
    ProcessFCTA();
    ProcessRoadProfile();
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Rebuild_Parking_StateMachine[31]) > 0){
        SendSysMToMFF();
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[31] & 0x01) == 0x01) SendToLDM();
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[31] & 0x02) == 0x02) SendToLSysM();
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[31] & 0x04) == 0x04) 
    {
        uint64_t dmz_reserved = 0;
        MFF_FOR_START (int i = 1; i <= 6; i++)
        {
            const uint8_t dm_info = MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[i];
            dmz_reserved += dm_info;
            dmz_reserved = dmz_reserved << 8;
            MFF_FOR_END
        }
        dmz_reserved += MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[12];
        if(dmz_reserved != 0){
            MREG_VAL_SET(dmz_diag,dmz_reserved);
            SetInfoForCFDI("CPActivateErrorByLDM");
            MFF_LOG_INFO("SendLDMToCFDI_CP,FuncDiagSts.reserved:%lu.",dmz_reserved);
        }       
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[31] & 0x08) == 0x08) 
    {
        uint64_t dmz_reserved = 0;
        MFF_FOR_START (int i = 1; i <= 6; i++)
        {
            const uint8_t dm_info = MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[i];
            dmz_reserved += dm_info;
            dmz_reserved = dmz_reserved << 8;
            MFF_FOR_END
        }
        dmz_reserved += MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[12];
        if(dmz_reserved != 0){
            MREG_VAL_SET(dmz_diag,dmz_reserved);
            SetInfoForCFDI("APAActivateErrorByLDM");
            MFF_LOG_INFO("SendLDMToCFDI_APA,FuncDiagSts.reserved:%lu.",dmz_reserved);
        }
    }

    bool cpstandby = MFF_MCORE::IsStateCpStandby(MREG_VAL_GET(current_state));
    bool accstandby = MFF_MCORE::IsStateAccStandby(MREG_VAL_GET(current_state));
    bool hnpstandby = MFF_MCORE::IsStateHnpStandby(MREG_VAL_GET(current_state));
    bool unpstandby = MFF_MCORE::IsStateUnpStandby(MREG_VAL_GET(current_state));
    bool preactive = MFF_MCORE::IsMpilotPreActiveState(MREG_VAL_GET(current_state));
    bool result_cp = (!(cpstandby || preactive));
    bool result_acc = (!(accstandby || preactive));
    bool result_hnp = (!(hnpstandby || preactive));
    bool result_unp = (!(unpstandby || preactive));
    // MFF_LOG_INFO("cpstandby:%d,preactive:%d. result:%d.", cpstandby, preactive, result);
    if(CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
        if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[2] == 1) && (result_acc)){
            SendImFilterInfo("CannotEnterACC");
        }
    }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
        if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[2] == 1) &&
        ((result_cp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state)))){
            SendImFilterInfo("CannotEnterCP");
        }
    }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
        if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[2] == 1) &&
        ((result_hnp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
            SendImFilterInfo("CannotEnterNP");
        }
    }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && CM(IsUNPSwitchOn)()){
        if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[2] == 1) &&
        ((result_unp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
            SendImFilterInfo("CannotEnterNP");
        }
    }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && CM(IsHNPSwitchOn)() && CM(IsUNPSwitchOn)()){
        if((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[2] == 1) &&
        ((result_hnp) || (result_unp) ||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
            SendImFilterInfo("CannotEnterNP");
        }
    }


    if(CM(IsAPARequestedFromFicm)()){
        SendImFilterInfo("TrytoEnterAPA");
    }

    if(MREG_VAL_GET(mff_ct_flag)){
        bool ct_accactive = MFF_MCORE::IsStateAccActive(MREG_VAL_GET(current_state));
        bool ct_cpactive = MFF_MCORE::IsStateCpActive(MREG_VAL_GET(current_state));
        auto ct_hnpactive = static_cast<bool>(CM(IsCurrentInHNPActiveState)());
        auto ct_unpactive = static_cast<bool>(CM(IsCurrentInUNPActiveState)());
        auto ct_result_acc = (!(accstandby || ct_accactive));
        auto ct_result_cp = (!(cpstandby || ct_cpactive));
        auto ct_result_hnp = (!(hnpstandby || ct_hnpactive));
        auto ct_result_unp = (!(unpstandby || ct_unpactive));
        if(CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
            if((CM(IsActiveCmdRecived)()) && (ct_result_acc)){
                MFF_LOG_INFO("IM_Filter_CT, CannotEnterACC.")
                SendImFilterInfo("CannotEnterACC");
            }
        }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
            if((CM(IsActiveCmdRecived)()) && ((ct_result_cp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state)))){
                MFF_LOG_INFO("IM_Filter_CT, CannotEnterCP.")
                SendImFilterInfo("CannotEnterCP");
            }
        }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && CM(IsHNPSwitchOn)() && !CM(IsUNPSwitchOn)()){
            if((CM(IsActiveCmdRecived)()) && ((ct_result_hnp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
                SendImFilterInfo("CannotEnterNP");
            }
        }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && !CM(IsHNPSwitchOn)() && CM(IsUNPSwitchOn)()){
            if((CM(IsActiveCmdRecived)()) && ((ct_result_unp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
                SendImFilterInfo("CannotEnterNP");
            }
        }else if(CM(IsACCSwitchOn)() && CM(IsCPSwitchOn)() && CM(IsHNPSwitchOn)() && CM(IsUNPSwitchOn)()){
            if((CM(IsActiveCmdRecived)()) && ((ct_result_hnp) || (ct_result_unp)||MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))||MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)))){
                SendImFilterInfo("CannotEnterNP");
            }
        }
    }

    // if((MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms) < 0.1) &&
    //     CM(IsNeedToSendSilentParkingCommand)()){
    //     SetRunningMode(RunningMode::HIGHWAY);
    //     MFF_LOG_INFO("SetRunningMode repeated HIGHWAY.");
    // }

    //if (MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved[0] == 0x01) SendToLDC();
    
    MFF_LOG_DEBUG("last parking_fusion time: %f.",
        MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms));
    
    // AipilotSysFaultSts
    if (!CM(IsKeepErrorLightOff)(FunctionMode::ACC)) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysFltSts, 0x1);
    } else {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysFltSts, 0x0);
    }

    
    
}

void OvrdFunctioning::ProcessWlcReadySignal() {
    if (CM(IsGearParkApplied)() && (CM(IsWLCDetectedResultsNOK)() || CM(IsWLCResultsNeedsToRefine)())) {
        //驶离抑制, 若刚上电车辆就偏离充电板, 不做推荐
        if (CM(IsEgoSlotExist)() && MREG_VAL_GET(pose_info).current_odometry > 5.0) {
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.AIScnEngn, 1);
            MFF_LOG_INFO("[MFF] APA: Recommend the WLC, AIScnEngn:%d, ego_parking_slot:%d",
                         MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.AIScnEngn),
                         (int)MREG_VAL_GET(ego_parking_slot_id));
        } else {
            MFF_LOG_INFO(
                "[MFF] APA: Parking-In ODD is not satisfied, ego_parking_slot:%d, odometry:%f",
                (int)MREG_VAL_GET(ego_parking_slot_id),MREG_VAL_GET(pose_info).current_odometry);
        }
    }
}

void OvrdFunctioning::ActionEnterApaSearchingIn(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateFunctioning::ActionEnterApaSearchingIn(event, trans);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(
                        AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM));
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
}
// bool OvrdFunctioning::ConditionEnterApa(SMEventPtrT event, SMStatePtrT src, SMStatePtrT tgt) {
//     if (!CM(IsFunctionSuppressed)()  /*&& CM(IsChargerUnplugged)()*/
//         && CM(IsDoorClosed)() && CM(IsDriverPresent)() && !CM(IsAEBActive)() &&
//         CM(IsSurrCameraOK)() && CM(IsUSSOK)() && !CM(IsFTPEgoposeErrorTriggered)() &&
//         !CM(IsDCFunctionalSafetyTriggered)()) {
//         return true;
//     }
//     return false;
// }

// bool OvrdFunctioning::ConditionExitApa(SMEventPtrT event, SMStatePtrT src, SMStatePtrT tgt) {
//     const auto& config = MREG_VALMEM_GET(mff_config, parking);
//     uint64_t apa_exit_costtime =
//         std::max((MREG_VAL_GET(current_timestamp_ns) -
//                   MREG_VALMEM_GET(apa_time_counter, apa_stopping_start_timestamp_ns)),
//                  (MREG_VAL_GET(current_timestamp_ns) -
//                   MREG_VALMEM_GET(apa_time_counter, apa_standby_start_timestamp_ns)));
//     if ((CM(IsInParkingStandby)() || CM(IsInParkingOff)()) &&
//         (!CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)() ||
//          (apa_exit_costtime >
//           static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS)))) {
//         return true;
//     }
//     return false;
// }

CmResult OvrdFunctioning::ConditionEnterRADSFunc(SMEventPtrT event, SMTransPtrT trans) {
    if (!CM(IsCurrentInActiveState)() && !CM(IsCurrentInMRMActiveState)() && !CM(IsCurrentInStateForbidden)()) {
        return true;
    }
    return false;
}
bool OvrdFunctioning::ConditionEventExitRADS(SMEventPtrT event, SMTransPtrT trans) {
    if (CM(IsGearDriveApplied)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd < 30.0) {
        return true;
    }
    return false;
}

CmResult OvrdFunctioning::ConditionExitRADS(SMEventPtrT event, SMTransPtrT trans) {
    return false;
}

void OvrdFunctioning::ActionEnterApaWLCSearchingIn(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateFunctioning::ActionEnterApaWLCSearchingIn(event, trans);
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);

    mff::ep33l::main::SetRunningMode(RunningMode::PARKING_APA);
    MREG_VAL_SET(need_empty_route_id, true);
}

void OvrdFunctioning::ActionEnterRpaStraightInOut(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateFunctioning::ActionEnterRpaStraightInOut(event, trans);
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(
                        AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING));
    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(
                        AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
}

void OvrdFunctioning::ActionEnterRADS(SMEventPtrT event, SMTransPtrT trans) {
    MFF_MCORE::StateFunctioning::ActionEnterRADS(event, trans);

    MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
}

void OvrdFunctioning::ActionExitApa(SMEventPtrT event, SMTransPtrT trans) {
    if (event != nullptr && event->id() == "CancelCmdFromRads"){
        MFF_LOG_INFO("Receive CancelCmdFromRads command from User or NO TRAJ");
    }
    if (CM(IsLSysManagerInStandby)()){
        MREG_VALMEM_SET(apa_report, ai_parking_state,
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    }
    ResetAiparkingState();
    
    MREG_VALMEM_SET(apa_report, ai_parking_warning,
                    static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    EnableAutoDrive(false);
    // mff::ep33l::main::SetRunningMode(RunningMode::MANUAL_DRIVING);

    MREG_VAL_GET(epa_enter_rads_scanning) = false;
}

void OvrdFunctioning::ActionExitRADS(SMEventPtrT event, SMTransPtrT trans){}

void OvrdFunctioning::ActionEnterApaSearchingOut(SMEventPtrT event, SMTransPtrT trans) {
    //Stop Online Calibration when online calibration running before entering apa
    EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
    MREG_VAL_SET(online_calibration_is_starting,false);
    StopLidarCalibrationModule();
    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
    MFF_MCORE::StateFunctioning::ActionEnterApaSearchingOut(event, trans);
    if(CM(IsApaModeRpaOut)()){
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).system_state_info.soft_switch_info[0] = 1; 
    }
}

void OvrdFunctioning::ActionExitParking(SMEventPtrT event, SMTransPtrT trans) {
    ActionExitApa(event, trans);
}

double OvrdFunctioning::CalculateLimitDuration(uint8_t limit) {
    const auto& slif_config = CFG_GET(slif);
    if(limit < slif_config.speed_limit_section_km) {
        return slif_config.min_duration_times_s * SEC_TO_MS;
    } else {
        return slif_config.max_duration_times_s * SEC_TO_MS;
    }
}

// SLIFSts:
//   SLIF_OFF = 0x0,
//   SLIF_ACTIVE = 0x01,
//   SLIF_ACTIVE_WARING = 0x02,
//   SLIF_STANDBY = 0x03,
//   SLIF_FAILURE = 0x04,
//   SLIF_INI = 0x05,
// SpdLmtMdlSw:
//     SPD_LMT_MD_RESP_0_UNAVAILABLE = 0,
//     SPD_LMT_MD_RESP_1_OFF = 1,
//     SPD_LMT_MD_RESP_2_SLIF = 2,
//     SPD_LMT_MD_RESP_3_ISA = 3,
void OvrdFunctioning::ProcessSLIF() {
    static uint8_t slif_switch_status = 0x01;
    // when starting up, MFF needs to send a default value other than 0x00 to enable the switch
    // after that, MFF needs to change only when value changes
    uint8_t slif_status_from_sysmgr = MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->SpdLmtMdlSw;
    if (slif_status_from_sysmgr >= 0x01 && slif_status_from_sysmgr <= 0x03 &&
        slif_status_from_sysmgr != slif_switch_status) {
        MFF_LOG_INFO("SLIF switch is turned from %d to %d.", slif_switch_status,
                     slif_status_from_sysmgr);
        slif_switch_status = slif_status_from_sysmgr;
    }
    // respond the switch back so ICM can 'activate' the switch button
    auto& to_sysmgr = MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal);
    to_sysmgr.SpdLmtMdlSwRpt = slif_switch_status;
    auto& hmi_info = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info;
    hmi_info.SpdLmtMdResp = slif_switch_status;
    // if the switch is off, set the status to off
    if (slif_switch_status == 0x01 || (slif_switch_status != 0x01 && (!CM(IsGearDriveApplied)() || !CM(IsOnHighVoltage)()))) {
        hmi_info.SpdAstSysTrgtSpd = 0;
        hmi_info.SLIFSts = 0x00;
        return;
    }

    // by default SLIF is standby if switch is on
    hmi_info.SLIFSts = 0x03;

    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    const auto& cur_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
    static bool has_been_displayed = false;
    bool navi_limit_exist = false;
    bool is_limit_update = false;

    uint8_t found_limit{0};
    // get speed limit from HD Map in first priority disable HD MAP 
    // auto& limit_from_hdmap = MREG_VAL_GET(speed_limits).at(SpeedLimitSource::HD_MAP);
    // if (limit_from_hdmap.speed_limit > 0) {
    //     found_limit = limit_from_hdmap.speed_limit;
    //     found_hd_limit = true;
    //     is_duration = true;
    //     MFF_LOG_INFO("HD Map speed limit(%d) is accepted.", found_limit);
    // } else {
    //     found_hd_limit = false;
    // }

    auto& limit_from_navi = MREG_VAL_GET(speed_limits).at(SpeedLimitSource::SD_MAP);
    if (found_limit == 0 && limit_from_navi.speed_limit > 0) {
        if (limit_from_navi.start_position - limit_from_navi.start_offset <= cur_odo &&
            limit_from_navi.end_position > cur_odo) {
            found_limit = limit_from_navi.speed_limit;
            navi_limit_exist = true;
            MFF_LOG_INFO("[SLIF] Navigation speed limit(%d) is accepted,limit is new (%d).", 
                limit_from_navi.speed_limit, limit_from_navi.is_new);
            if (limit_from_navi.is_new) {
                is_limit_update = true;
                has_been_displayed = false;
                limit_from_navi.is_new = false;
                MFF_LOG_INFO("SLIF,navi_info.");
            }
        } else if (limit_from_navi.end_position <= cur_odo) {
            // if the limit is too far behind reset the value
            MREG_VAL_GET(speed_limits)[SpeedLimitSource::SD_MAP] = {};
            MFF_LOG_INFO("[SLIF] Navigation speed limit is behind, need to reset the value");
        } else {
            navi_limit_exist = true;
            static uint8_t navi_speed_limit = 0;
            if (navi_speed_limit != limit_from_navi.speed_limit)
            {
                MFF_LOG_INFO("[SLIF] Navigation speed limit(%d) is yet to be accepted(%f - (%f - %f)).",
                         limit_from_navi.speed_limit, cur_odo, limit_from_navi.start_position,
                         limit_from_navi.start_offset);
            }
            navi_speed_limit = limit_from_navi.speed_limit;
        }
    }

    auto& limit_from_perception = MREG_VAL_GET(speed_limits).at(SpeedLimitSource::PERCEPTION);
    if (limit_from_perception.speed_limit > 0) {
        if (limit_from_perception.start_position - limit_from_perception.start_offset <= cur_odo &&
            limit_from_perception.end_position > cur_odo) {
            // On highway, we suppress a speed limit less or equal than 70, except:
            // 1. vehicle is on the ramp (0x03, 0x06, 0x08?);
            // 2. vehicle is in a service area (0x05, 0x35, 0x38, 0x3A);
            // 3. last used speed limit is valid and less or equal than 80
            // 4. vehicle is near construction site, tunnel or toll station
            bool valid =
                (MREG_VAL_GET(current_road_class) != MFF_MCORE::RoadClass::ROAD_CLASS_UNKNOWN ||
                 limit_from_perception.speed_limit >= 80 ||
                 (hmi_info.SpdAstSysTrgtSpd > 0 && hmi_info.SpdAstSysTrgtSpd <= 80) ||
                 MREG_VAL_GET(close_to_construction_site) || MREG_VAL_GET(close_to_toll_station) ||
                 MREG_VAL_GET(close_to_tunnel) || MREG_VAL_GET(L_current_road_form) == 0x03 ||
                 MREG_VAL_GET(L_current_road_form) == 0x06 ||
                 MREG_VAL_GET(L_current_road_form) == 0x08 ||
                 MREG_VAL_GET(L_current_road_form) == 0x05 ||
                 MREG_VAL_GET(L_current_road_form) == 0x35 ||
                 MREG_VAL_GET(L_current_road_form) == 0x38 ||
                 MREG_VAL_GET(L_current_road_form) == 0x3A);

            if (valid) {
                double pos_gap = 0;
                if (navi_limit_exist && limit_from_navi.start_position != 0) {
                    pos_gap = limit_from_navi.start_position - limit_from_perception.start_position;
                }
                // Use the result from perception when
                // 1. no limit reported by navigation
                // 2. limit from navi is not effective yet and detected limit is far ahead
                // 3. same with 2, but close-by detected limit (within 150m) shares the same value


                if ((found_limit == 0 && (!navi_limit_exist || pos_gap > 100.0))) {
                    if (std::fabs(pos_gap) > 0.0) {
                        MFF_LOG_INFO("[SLIF] Percepted speed limit(%d) is accepted(%f - %d).",
                                     limit_from_perception.speed_limit, pos_gap,
                                     limit_from_perception.is_new);
                    }
                    found_limit = limit_from_perception.speed_limit;
                    if (limit_from_perception.is_new) {
                        is_limit_update = true;
                        has_been_displayed = false;
                        limit_from_perception.is_new = false;
                    }
                } else if (found_limit == 0 && navi_limit_exist && pos_gap <= 100.0 &&
                           pos_gap >= -50.0 &&
                           limit_from_perception.speed_limit == limit_from_navi.speed_limit) {
                    // 100m gap below is the possible farest perception distance
                    // -50m gap is a tolerance for possible position error in map
                    MFF_LOG_INFO(
                        "[SLIF] Percepted speed limit(%d) activates limit from navigation beforehand(%f - %d).",
                        limit_from_perception.speed_limit, pos_gap, limit_from_navi.is_new);
                    found_limit = limit_from_navi.speed_limit;
                    if (limit_from_navi.is_new) {
                        is_limit_update = true;
                        has_been_displayed = false;
                        limit_from_navi.is_new = false;
                    }
                }
            }
        } else if (limit_from_perception.end_position <= cur_odo) {
            MREG_VAL_GET(speed_limits)[SpeedLimitSource::PERCEPTION] = {};
        }
    }
    uint8_t cruise_speed = found_limit;

    PersonalizedRegulaSpeed(cruise_speed);

    auto cp_regula_active =(CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)()) && 
            hmi_info.SpdLmtMdResp == 0x02 && found_limit >0 && MREG_VAL_GET(regula_speed_status) && abs(cur_speed - cruise_speed) <= 60;
    static bool reserved_active =true;
    auto activation = (cp_regula_active && MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[1] == 1);
            
    if(activation && reserved_active){
        reserved_active = false;
        auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
        auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
        auto& highway_config = CFG_GET(pilot);
        // sanity check just in case
        if (cruise_speed < highway_config.min_cruise_speed_kph)
            cruise_speed = highway_config.min_cruise_speed_kph;
        if (cruise_speed > highway_config.max_cruise_speed_kph)
            cruise_speed = highway_config.max_cruise_speed_kph;
        current_cruise_speed = cruise_speed;
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                        current_cruise_speed);
        SendCruiseSpeedAndTimeDistance(cruise_speed, current_cruise_time_distance);
        MFF_LOG_INFO("ACC_or_Pilot SLIF: regula speed value(%d),active(%d),activation(%d).", cruise_speed,MREG_VAL_GET(personlized_active),static_cast<bool>(activation));
    }else if(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[1] != 1){
        reserved_active =true;
        MFF_LOG_INFO(
            "ACC_or_Pilot SLIF: "
            "CM(IsCurrentInPilotActiveState)(%d),CM(IsCurrentInACCActiveState)(%d),hmi_info.SpdLmtMdResp(%"
            "d),found_limit(%d),regula_speed_status(%d)[cur_speed - "
            "cruise_speed](%d),reserved[7](%d).",
            (bool)CM(IsCurrentInPilotActiveState)(), (bool)CM(IsCurrentInACCActiveState)(),
            hmi_info.SpdLmtMdResp, found_limit, MREG_VAL_GET(regula_speed_status),
            abs(cur_speed - cruise_speed),
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[7]);
    }

    bool warn_slif_active = MREG_VAL_GET(regula_speed_status) && hmi_info.SpdLmtMdResp == 0x02 && hmi_info.SpdAstSysTrgtSpd >0;
    uint8_t warn_cruise_speed = 0;
    if(cruise_speed > found_limit && warn_slif_active){
        warn_cruise_speed = cruise_speed;
    }

    //If the display time is less than 10, the display and alarm logic will be closed
    if (found_limit == 0 || has_been_displayed) {
        if (hmi_info.SpdAstSysTrgtSpd > 0) hmi_info.SpdAstSysTrgtSpd = 0;
        return;
    }

    //When a new speed limit is obtained, update the display and alarm time starting point
    if (hmi_info.SpdAstSysTrgtSpd != found_limit || is_limit_update) {
        MREG_VAL_SET(slif_display_start_timestamp, MREG_VAL_GET(current_timestamp_ms));
        MREG_VAL_SET(slif_warning_start_timestamp, MREG_VAL_GET(current_timestamp_ms));
    }

    if ((warn_slif_active && cur_speed > warn_cruise_speed && warn_cruise_speed > 0) || 
        (!(warn_slif_active && warn_cruise_speed > 0) && cur_speed > hmi_info.SpdAstSysTrgtSpd)) {
        MREG_VAL_SET(slif_display_start_timestamp, MREG_VAL_GET(current_timestamp_ms));
    } else {
        MREG_VAL_SET(slif_warning_start_timestamp, MREG_VAL_GET(current_timestamp_ms));
    }

    // MFF_LOG_DEBUG("ACC_or_Pilot SLIF: regula speed value(%d).", cruise_speed);
    
    //if speed is exceeding the limit or display time is less than 10s
    if (cur_speed > hmi_info.SpdAstSysTrgtSpd ||
        ((MREG_VAL_GET(current_timestamp_ms) <
        MREG_VAL_GET(slif_display_start_timestamp) + CalculateLimitDuration(found_limit)))) {
        MFF_LOG_INFO("[SLIF] Adopted speed limit %d (%f).", found_limit, cur_odo);
        hmi_info.SLIFSts = 0x01;
        hmi_info.SpdAstSysTrgtSpd = found_limit >= 120 ? 120 : found_limit;
    } else {
        // one speed-limit only display at most 10s once
        has_been_displayed = true;
    }

    // if speed is exceeding the limit, set status to active with warning and last for 10s
    if (((warn_slif_active && cur_speed > warn_cruise_speed && warn_cruise_speed > 0) || 
        (!(warn_slif_active && warn_cruise_speed > 0) && cur_speed > hmi_info.SpdAstSysTrgtSpd)) &&
       (MREG_VAL_GET(current_timestamp_ms) <
        MREG_VAL_GET(slif_warning_start_timestamp) +
        CFG_GET(slif.max_warning_time_ms))) {
        hmi_info.SLIFSts = 0x02;
    }
    MFF_LOG_INFO(
        "[SLIF] cur_stamp:%f, display_starttime:%f, warn_starttime:%f, SLIFSts:%d, "
        "SpdAstSysTrgtSpd:%d, found_limit:%d, is_limit_update:%d,"
        "has_been_displayed:%d",
        MREG_VAL_GET(current_timestamp_ms), MREG_VAL_GET(slif_display_start_timestamp),
        MREG_VAL_GET(slif_warning_start_timestamp), (int)hmi_info.SLIFSts,
        (int)hmi_info.SpdAstSysTrgtSpd, (int)found_limit, (int)is_limit_update,
        (int)has_been_displayed);
}

void OvrdFunctioning::ProcessFCTA(){
    static double fcta_active_time =0.0;
    static double fcta_warning_end_time =0.0;
    static double maf_fcta_no_warning_time = 0.0;
    static auto maf_fcta_no_warning_flag = 1;
    
    static uint8_t fcta_warn = 0 ;

    if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.fcta_switch_req != MREG_VAL_GET(cur_fcta_sts) && MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.fcta_switch_req != 0){
        MREG_VAL_GET(cur_fcta_sts) = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.fcta_switch_req;
        TriggerEvent("WriteFctaSts");
        MFF_LOG_INFO("fcta cur_status %d" ,MREG_VAL_GET(cur_fcta_sts));
    }
    
    if(MREG_VAL_GET(cur_fcta_sts) == 2){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.fct_sys_sel_sts,0);
    } else {
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.fct_sys_sel_sts,1);
    }
    if(MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.reserved_infos.size() < 7) return;
    try{
        const char* fcta_warn_str;
        fcta_warn_str = MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.reserved_infos[6].c_str();
        fcta_warn = std::stoi(fcta_warn_str);
    } catch(const std::invalid_argument& ia){
        MFF_LOG_INFO("fcta_warn error %s",MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.reserved_infos[6].c_str());
    }


    if(fcta_warn == 1 || fcta_warn == 2 || fcta_warn ==3 || fcta_warn == 4){
        if(!MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data.empty()){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODType = MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data[0].type_info.vru_sub_type.value;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODPosition.x_f = MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data[0].relative_position.x;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODPosition.y_f = MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.perception_fusion_aeb_objects_data[0].relative_position.y;        
        }
    } else if (MREG_VAL_GET(debounce_strategy_manager)["FCTA_Warn_Type_Delay"]){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODType = 0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODPosition.x_f = 0.0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.ODPosition.y_f = 0.0;
    }
    

    
    if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch2 == 1){
        const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
        if(pdu->VehSpdAvg <= 40){
            static double dlp_light_time = 0.0;
            if(fcta_warn == 1 || fcta_warn == 3){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.LeftFCTADLPWarning = 1;
                dlp_light_time = MREG_VAL_GET(current_timestamp_ms);
            }  else if (fcta_warn == 2 || fcta_warn == 4){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.RightFCTADLPWarning = 1;
            dlp_light_time = MREG_VAL_GET(current_timestamp_ms);
            }  else if (MREG_VAL_GET(current_timestamp_ms) - dlp_light_time > 200 && fcta_warn == 0){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.RightFCTADLPWarning = 0;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.LeftFCTADLPWarning = 0;
            }  
        }
    } else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.RightFCTADLPWarning = 0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.fcta_to_dlp_struct.LeftFCTADLPWarning = 0;
    }

    if(MREG_VAL_GET(fcta_fun_switch) == true){
        if(MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.fct_sys_sel_sts) == 0){
            if(!CM(IsFrontCameraHardwareOK)()){
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.fcta_sys_flt_sts,1);
                MFF_LOG_INFO("FCTA: send frontcamera error");
            }
            if(CM(IsGearDriveApplied)() && CM(IsIPDStatusOK)() && CM(IsOnHighVoltage)() && CM(IsFrontCameraHardwareOK)()){
                const auto &FCTA_active_timeout = MREG_VALMEM_GET(mff_config, FCTA_active_time);
                if(CM(IsFCTAActive)())
                {   
                    MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.reserved_status21.ReservedSubElement_u8,2);
                    if (fcta_warn == 0 && (MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng) != 0 || MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng) != 0  )&& maf_fcta_no_warning_flag == 1 ){
                    maf_fcta_no_warning_time =  MREG_VAL_GET(current_timestamp_ms);
                    maf_fcta_no_warning_flag = 0;
                    }
                    if (((MREG_VAL_GET(current_timestamp_ms) - maf_fcta_no_warning_time > 300) && ((MREG_VAL_GET(current_timestamp_ms) - maf_fcta_no_warning_time < 500)))|| (((MREG_VAL_GET(current_timestamp_ms) - fcta_active_time) > FCTA_active_timeout * 1000) && ((MREG_VAL_GET(current_timestamp_ms) - fcta_active_time) < (FCTA_active_timeout + 0.5) * 1000))){
                        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,0);
                        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,0);
                        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,0);
                        fcta_warning_end_time = MREG_VAL_GET(current_timestamp_ms);
                        MFF_LOG_INFO("update fcta_warning_end_time1 %f",fcta_warning_end_time);
                        MFF_LOG_INFO("timeout close fcta warning flag");
                    }
                    if (fcta_warn != 0)
                    {   
                        maf_fcta_no_warning_flag = 1;
                        if(MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng) == 0 && MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng) == 0){
                            fcta_active_time = MREG_VAL_GET(current_timestamp_ms);
                            MFF_LOG_INFO("update fcta_active_time %f",fcta_active_time);
                        }
                        if(fcta_warn == 1){
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,2);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,2);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,follow_car_info.FollowCarBrkRamp,0);
                            fcta_warning_end_time = 0 ;
                        } else if (fcta_warn == 2){
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,2);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,2);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,follow_car_info.FollowCarBrkRamp,1);
                            fcta_warning_end_time = 0 ;
                        } else if (fcta_warn == 3){
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,1);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,1);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,follow_car_info.FollowCarBrkRamp,0);
                            fcta_warning_end_time = 0 ;
                        } else if (fcta_warn == 4){
                            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,1);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,1);
                            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,follow_car_info.FollowCarBrkRamp,1);
                            fcta_warning_end_time = 0 ;
                        }


                    }     
                }
                else{
                    if (MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng) != 0){
                        fcta_warning_end_time = MREG_VAL_GET(current_timestamp_ms);
                    }
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,0);
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,0);
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,0);
                fcta_active_time = 0;
                }
        
            }
            else {
                if (MREG_VALMEM_GET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng) != 0){
                    fcta_warning_end_time = MREG_VAL_GET(current_timestamp_ms);
                }
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,0);
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,0);
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,view_info.RainyWthrPtrn,0);
                fcta_active_time = 0;
                MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.reserved_status21.ReservedSubElement_u8,1);
            }
    
        } else {
            MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.reserved_status21.ReservedSubElement_u8,1);
        }
    } else {
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.fct_sys_sel_sts,1);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.reserved_status21.ReservedSubElement_u8,1);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.lfcta_wrnng,0);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.rfcta_wrnng,0);
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,drvi_assist.fcta_sys_flt_sts,2);
    }
    
}

void OvrdFunctioning::ProcessRoadProfile(){
    static auto RoadProfileActiveTimer = 0;
    static auto RoadProfileSuppressionTimer = 0;
    static auto RoadProfileSuppressionFlag = 0;
    static auto Radius_Current = 0;
    static auto Radius_Prediction = 0;
    static auto target_speed_index = 0;
    static auto Radius_Criterion =0 ;
    const auto& road_profile_target_speed_list = MREG_VALMEM_GET(mff_config, pilot.road_profile.target_speed_list);
    const auto& Radius_Criterion_list = MREG_VALMEM_GET(mff_config, pilot.road_profile.Radius_Criterion_list);
    SimplifiedData cur_simplifieddata;
    SimplifiedData next_simplifieddata;
    uint64_t road_index =0;
    auto next_road_id_index = 0;
    double road_length_sum = 0.0;
    auto next_road_length_sum = 0;
    auto curvature_list_value_avg = 0.0;
    if(CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()){
        if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->icmwarnType1_Rsrv03 != 1 ||  MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts != 0){
            //SetLaneChangeCmd(LaneChangeType::REMOVE_FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
            MREG_VAL_GET(RoadProfileFlag) = 0;
            MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 0;
        } else if(MREG_VAL_GET(RoadProfileFlag) != 1 && MREG_VAL_GET(RoadProfileFlag) != 2 && MREG_VAL_GET(RoadProfileFlag) != 3){
            MREG_VAL_GET(RoadProfileFlag) = 1;
            MFF_LOG_INFO("set RoadProfileFlag 1 ");
        }
        if (CM(IsRoadProfileReady)()){
            

            if(Radius_Prediction < 0 && std::fabs(Radius_Prediction)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 3;
                MREG_VAL_GET(RoadProfileFlag) = 2;
                MFF_LOG_INFO("set RoadProfileFlag 2 ");
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
            } else if (Radius_Prediction > 0 && std::fabs(Radius_Prediction)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 1;         
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
                MREG_VAL_GET(RoadProfileFlag) = 2;
                MFF_LOG_INFO("set RoadProfileFlag 2 ");
            }

            if(MREG_VAL_GET(RoadProfileFlag) == 2){
                RoadProfileActiveTimer = MREG_VAL_GET(current_timestamp_s);
            }
        } 

        if(MREG_VAL_GET(RoadProfileFlag) == 2 || MREG_VAL_GET(RoadProfileFlag) == 1){
            if(MREG_VAL_GET(egopose_link_offset_info_status) == 1){
                //曲率计算
                const auto& simplified_data = MREG_VAL_GET(simplified_data_report);
                MFF_FOR_START(size_t i= 0; i<simplified_data.size();i++){
                    if(simplified_data[i].id == MREG_VAL_GET(egopose_link_offset_info_roadid)){
                        cur_simplifieddata = simplified_data[i];
                        road_index = i;
                        MFF_LOG_INFO(" ID 匹配成功%ld",simplified_data[i].id);
                        break;             
                    }
                    //MFF_LOG_INFO("GET ROAD ID simplified_data id %ld,egopose_link_offset_info_roadid %ld",simplified_data[i].id,MREG_VAL_GET(egopose_link_offset_info_roadid));
                    MFF_FOR_END
                }
                if(simplified_data.empty()){
                    MFF_LOG_INFO("simplified_data is empty");
                    return;
                }
                double cur_start_offset_sum = 0.0;
                double next_start_offset_sum = 0.0;
                if(cur_simplifieddata.length_value > (MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis))){
                
                    if(cur_simplifieddata.curvature_list.size()>1){
                        MFF_FOR_START(size_t i=0;i<cur_simplifieddata.curvature_list.size()-1;i++){
                        cur_start_offset_sum = cur_simplifieddata.curvature_list[i] + cur_start_offset_sum;
                        next_start_offset_sum = cur_simplifieddata.curvature_list[i+1] + cur_start_offset_sum;

                        //MFF_LOG_INFO("cur_start_offset_sum %f,next_start_offset_sum %f,",cur_start_offset_sum,next_start_offset_sum);
                        if((cur_start_offset_sum <= (MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis))) 
                            && (next_start_offset_sum >=(MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis)))){
                            if(cur_simplifieddata.curvature_list_value[i] !=0){
                                Radius_Current = 1/cur_simplifieddata.curvature_list_value[i];
                            } else {
                                Radius_Current = 1/0.0005;
                            }
                        }
                        break;
                        MFF_FOR_END
                        }
                    }else{
                        if(!cur_simplifieddata.curvature_list_value.empty()){
                                    if(cur_simplifieddata.curvature_list_value[0] !=0){
                                        Radius_Current = 1/cur_simplifieddata.curvature_list_value[0];
                                    }
                        } else {
                            Radius_Current = 1/0.0005;
                        }
                    }   
                } else if (simplified_data.size() - 1 > road_index){
                    road_length_sum = cur_simplifieddata.length_value;
                    MFF_FOR_START(size_t j= road_index; j<simplified_data.size()-1;j++){
                    if(simplified_data[j].id != MREG_VAL_GET(egopose_link_offset_info_roadid)){
                        road_length_sum = road_length_sum + simplified_data[j].length_value;
                        //next_road_length_sum = road_length_sum + simplified_data[j+1].length_value;
                        //MFF_LOG_INFO("nextroadid %ld,road_length_sum %d,next_road_length_sum%d,egopose_link_offset_info_offset %f,MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)%f,",simplified_data[j].id,road_length_sum,next_road_length_sum,MREG_VAL_GET(egopose_link_offset_info_offset),MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI));
                        if(road_length_sum > (MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis))){
                            if(simplified_data[j].curvature_list.size()>1){
                                MFF_FOR_START(size_t i=0;i<simplified_data[j].curvature_list.size()-1;i++){
                                    cur_start_offset_sum = simplified_data[j].curvature_list[i] + cur_start_offset_sum;
                                    next_start_offset_sum = simplified_data[j].curvature_list[i+1] + cur_start_offset_sum;
                                    //curvature_list_value_avg = (simplified_data[j].curvature_list[i] + curvature_list_value_avg)/(i+1);
                                    //MFF_LOG_INFO("cur_start_offset_sum22 %f,next_start_offset_sum22 %f,",cur_start_offset_sum,next_start_offset_sum);
                                    if(((cur_start_offset_sum + road_length_sum - simplified_data[j].length_value) <= (MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis))) 
                                    && ((next_start_offset_sum + road_length_sum - simplified_data[j].length_value)) >=(MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis))){
                                        if(simplified_data[j].curvature_list_value[i] !=0){
                                            Radius_Current = 1/simplified_data[j].curvature_list_value[i]; 
                                        } else {
                                            Radius_Current = 1/0.0005;
                                        }
            
                                    }
                                    MFF_FOR_END
                                }
                            } else {
                                if(!simplified_data[j].curvature_list_value.empty()){
                                    if(simplified_data[j].curvature_list_value[0] !=0){
                                        Radius_Current = 1/simplified_data[j].curvature_list_value[0];
                                    }
                                } else {
                                    Radius_Current = 1/0.0005;
                                }
                                
                            }
                            break;
                        }
                    }
                    MFF_FOR_END
                }
            }
            if(cur_simplifieddata.length_value > (MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)/3.6)* MREG_VALMEM_GET(mff_config,pilot.road_profile.ASU_Adjust_Time))){
                if(cur_simplifieddata.curvature_list.size()>1){
                    MFF_FOR_START(size_t i=0;i<cur_simplifieddata.curvature_list.size()-1;i++){
                    cur_start_offset_sum = cur_simplifieddata.curvature_list[i] + cur_start_offset_sum;
                    next_start_offset_sum = cur_simplifieddata.curvature_list[i+1] + cur_start_offset_sum;
                    if(cur_simplifieddata.length_value > MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI/3.6)* MREG_VALMEM_GET(mff_config, pilot.road_profile.ASU_Adjust_Time)){
                        if((cur_start_offset_sum <= (MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI/3.6)* MREG_VALMEM_GET(mff_config, pilot.road_profile.ASU_Adjust_Time)))
                            &&(next_start_offset_sum >= MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI/3.6)* MREG_VALMEM_GET(mff_config, pilot.road_profile.ASU_Adjust_Time))){
                            if(cur_simplifieddata.curvature_list_value[i] !=0){
                                Radius_Prediction = 1/cur_simplifieddata.curvature_list_value[i];
                            } else {
                                Radius_Prediction = 1/0.0005;
                            }
                        }
                    }
                    MFF_FOR_END
                    }
                } else {
                    if(!cur_simplifieddata.curvature_list_value.empty()){
                        if(cur_simplifieddata.curvature_list_value[0] !=0){
                            Radius_Prediction = 1/cur_simplifieddata.curvature_list_value[0];
                        }
                    } else {
                        Radius_Prediction = 1/0.0005;
                    }
                }
            }else if (simplified_data.size() - 1 > road_index){
                road_length_sum = cur_simplifieddata.length_value;
                MFF_FOR_START(size_t j= road_index; j<simplified_data.size()-1;j++){
                    if(simplified_data[j].id != MREG_VAL_GET(egopose_link_offset_info_roadid)){
                        road_length_sum = road_length_sum + simplified_data[j].length_value;
                        if(road_length_sum > (MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis) + (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)/3.6)* MREG_VALMEM_GET(mff_config,pilot.road_profile.ASU_Adjust_Time))){
                                //if((cur_start_offset_sum <= (MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + MREG_VAL_GET(cruise_speed)* MREG_VALMEM_GET(mff_config, pilot.road_profile.ASU_Adjust_Time)))
                                //    &&(next_start_offset_sum >= MREG_VAL_GET(egopose_link_offset_info_offset) + MREG_VALMEM_GET(mff_config, pilot.road_profile.meanCurvDis) + MREG_VAL_GET(cruise_speed)* MREG_VALMEM_GET(mff_config, pilot.road_profile.ASU_Adjust_Time))){
                                    if(simplified_data[j].curvature_list.size()>1){
                                        MFF_FOR_START(size_t i=0;i<simplified_data[j].curvature_list.size()-1;i++){
                                        cur_start_offset_sum = simplified_data[j].curvature_list[i] + cur_start_offset_sum;
                                        next_start_offset_sum = simplified_data[j].curvature_list[i+1] + cur_start_offset_sum;
                                        //MFF_LOG_INFO("cur_start_offset_sum %f, next_start_offset_sum %f, road_length_sum %f,simplified_data[j].length_value%f",cur_start_offset_sum,next_start_offset_sum,road_length_sum,simplified_data[j].length_value);
                                            if(((cur_start_offset_sum + road_length_sum - simplified_data[j].length_value) <= ((double)MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis)+ (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)/3.6)* MREG_VALMEM_GET(mff_config,pilot.road_profile.ASU_Adjust_Time))) 
                                                && ((next_start_offset_sum + road_length_sum - simplified_data[j].length_value)) >=((double)MREG_VAL_GET(egopose_link_offset_info_offset)+  MREG_VALMEM_GET(mff_config,pilot.road_profile.meanCurvDis)+ (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)/3.6)* MREG_VALMEM_GET(mff_config,pilot.road_profile.ASU_Adjust_Time))){
                                                if(simplified_data[j].curvature_list_value[i] !=0){
                                                    Radius_Prediction = 1/simplified_data[j].curvature_list_value[i];
                                                } else {
                                                    Radius_Prediction = 1/0.0005;
                                                }
                                            }
                                            MFF_FOR_END
                                        }
                                    } else {
                                        if(!simplified_data[j].curvature_list_value.empty()){
                                            if(simplified_data[j].curvature_list_value[0] !=0){
                                                Radius_Prediction = 1/simplified_data[j].curvature_list_value[0];
                                            }
                                        } else {
                                            Radius_Prediction = 1/0.0005;    
                                    }
                            }
                            break;
                        }
                    }
                MFF_FOR_END
            }
        }   
            //阈值查表
            auto it = std::find(road_profile_target_speed_list.begin(), road_profile_target_speed_list.end(),  static_cast<uint8_t>MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI)); 
            if (it != road_profile_target_speed_list.end()) {  
                target_speed_index = std::distance(road_profile_target_speed_list.begin(), it); 
                Radius_Criterion = Radius_Criterion_list[target_speed_index];
            }
            
        }
        MFF_LOG_INFO(" roadprofile  RoadProfileFlag %d, ICMwarnType1_Rsrv03: %d ,SCMSusLvlCtrlFlrSts %d ,IAIPilotDrvrSelTrgtSpd %f,Radius_Criterion%d,Radius_Current%d,Radius_Prediction%d,IRoadProfile_Shock_Level_L%d",
        MREG_VAL_GET(RoadProfileFlag),MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->icmwarnType1_Rsrv03,MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts,
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),Radius_Criterion,Radius_Current,Radius_Prediction,MREG_VAL_GET(IRoadProfile_Shock_Level_L));
    }

    if((((MREG_VAL_GET(current_timestamp_s) - RoadProfileActiveTimer) < 5)) && RoadProfileActiveTimer > 0  &&  MREG_VAL_GET(RoadProfileFlag) == 2){
        if(Radius_Prediction < 0 && std::fabs(Radius_Prediction)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 3;
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
        } else if (Radius_Prediction > 0 && std::fabs(Radius_Prediction)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 1;
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
        }
    } else if ((((MREG_VAL_GET(current_timestamp_s) - RoadProfileActiveTimer) > 5)) && RoadProfileActiveTimer > 0  &&  MREG_VAL_GET(RoadProfileFlag) == 2) {
        if(Radius_Current < 0 && std::fabs(Radius_Current)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 4;
        } else if (Radius_Current > 0 && std::fabs(Radius_Current)< Radius_Criterion){
                MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 2;
        }
    }
    
    if ((MREG_VAL_GET(RoadProfileFlag) == 2 )&& ((CM(IsRoadProfileSuppression)() || (((std::fabs(Radius_Current) > Radius_Criterion)) && (std::fabs(Radius_Prediction)> Radius_Criterion))) || (((MREG_VAL_GET(current_timestamp_s) - RoadProfileActiveTimer) > (MREG_VALMEM_GET(mff_config, pilot.road_profile.RoadProfileActiveTimeMax))) && RoadProfileActiveTimer > 0))){
        SetLaneChangeCmd(LaneChangeType::REMOVE_FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
        MREG_VAL_GET(RoadProfileFlag) = 3;
        MFF_LOG_INFO("set RoadProfileFlag 3 ");
        MREG_VAL_GET(IRoadProfile_Shock_Level_L) = 0;
        RoadProfileActiveTimer = 0;
    } 
    if (MREG_VAL_GET(RoadProfileFlag) == 3){
        if(MREG_VAL_GET(RoadProfileSuppressionFlag) == 0){
            RoadProfileSuppressionTimer = MREG_VAL_GET(current_timestamp_s);
            MREG_VAL_GET(RoadProfileSuppressionFlag) = 1;
        } 
        if (((MREG_VAL_GET(current_timestamp_s) - RoadProfileSuppressionTimer) > (MREG_VALMEM_GET(mff_config, pilot.road_profile.suppTime))) && RoadProfileSuppressionTimer > 0){
            MREG_VAL_GET(RoadProfileFlag) = 0;
            MFF_LOG_INFO("set RoadProfileFlag 0 ");
            MREG_VAL_GET(RoadProfileSuppressionFlag) = 0;
        }
    }
    }
    
}

void OvrdFunctioning::StartLidarOnlineCalibration() {
    lidar_process_finished_ = false;
    lidar_ace_started_ok_ = true;

    auto& log_file = MREG_VALMEM_GET(mff_config, calib.persistent_log);
    if (!persistent_log_.is_open() && !log_file.empty()) {
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("online_ACE start Persistent log file(%s) opened OK.", log_file.data());
        } else {
            MFF_LOG_INFO("online_ACE start Persistent log file opened not OK.");
        }
    }
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    // 更新当前的在线标定状态
    GetLidarOnlineCalibrationRunning();

    uint8_t lidar_id = 
                       CM(IsLidarOnlineCalibProcessing)(0) ? 0x1 :
                       CM(IsLidarOnlineCalibProcessing)(1) ? 0x2 :
                       CM(IsLidarNoCalib)(0) ? 0x1 :
                       CM(IsLidarNoCalib)(1) ? 0x2 :
                                               0x1 ; // todo(shiqiang): 获取当前需要标定的lidar id

    msf_lidar::LidarModeRequest lidar_request{};
    lidar_request.mode.value = msf_lidar::LidarMode::Online_Calibration_SubMode;
    lidar_request.id.value =
        lidar_id == 0x1 ? msf_lidar::LidarID::Middle_Left :
        lidar_id == 0x2 ? msf_lidar::LidarID::Middle_Right
                        : msf_lidar::LidarID::Middle_Left;
    lidar_request.scenario.value = 0x0;
    MREG_PUBLISH(MSF_LidarModeRequest, lidar_request);
    MFF_LOG_INFO("online_ACE start:LidarReq to LidarService: lidar id == (%d).", lidar_request.id.value);
    MREG_VAL_GET(calib_lidar_id) = lidar_id;
    bool step_check = false;
    uint32_t count = 0;
    // wait lidarservice response 1000ms
    while (++count <= 20) {
        {
            SM_LOCKGUARD();
            const auto& lidar_mode_response = MREG_VAL_GET(MSF_LidarModeResponse);
            if (lidar_mode_response->lidar_mode_resp.size() > 0) {
                step_check = true;
                MFF_LOG_INFO("online_ACE start Lidar Online Calib step_check TRUE");
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (step_check == true) {
        lidar_process_finished_ = true;
        lidar_ace_started_ok_ = true;
        MREG_VAL_SET(lidar_online_calibration_is_starting, true);
        MFF_LOG_INFO("online_ACE start Lidar Online Calib trigger succeed!!!");

        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("online_ACE start Persistent log file opened OK.");
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                        << " - Lidar Online Calib Start!!!" << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        } else {
            MFF_LOG_INFO("online_ACE start Persistent log file opened not OK.");
        }
    }else{
        lidar_process_finished_ = true;
        lidar_ace_started_ok_ = false;
        MREG_VAL_SET(lidar_online_calibration_is_starting, false);
        MFF_LOG_INFO("online_ACE start Lidar Online Calib trigger fail!!!");
    }
}


void OvrdFunctioning::RequestLidarOnlineResult() {
    msf_lidar::LidarCalibrationResultRequest lidar_calib_request{};
    auto& lidar_id = MREG_VAL_GET(calib_lidar_id);

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    lidar_calib_request.type.value = msf_lidar::LidarCalibrationType::Online_Calibration;
    lidar_calib_request.id.value =
        lidar_id == 1 ? msf_lidar::LidarID::Middle_Left
        : lidar_id == 2 ? msf_lidar::LidarID::Middle_Right
                        : msf_lidar::LidarID::Middle_Left;
    
    MFF_LOG_INFO("online_ACE %s request: LidarCalibReq to LidarService: type == (%d) lidar id == (%d).", __FUNCTION__, lidar_calib_request.type.value, lidar_id);
    MREG_PUBLISH(MSF_LidarCalibrationResultRequest, lidar_calib_request);

    bool step_check = false;
    uint32_t count = 0;
    // wait lidarservice response 500ms
    while (++count <= 10) {
        {
            SM_LOCKGUARD();
            const auto& lidar_calib_result = MREG_VAL_GET(MSF_LidarCalibrationResultResponse);
            if (lidar_calib_result->calib_result_res.size() == 2) {
                step_check = true;
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    uint8_t lidar_cali_result_left = -1;
    uint8_t lidar_horizont_result_left = 0;
    uint8_t lidar_rotation_result_left = 0;
    uint8_t lidar_cali_result_right = -1;
    uint8_t lidar_horizont_result_right = 0;
    uint8_t lidar_rotation_result_right = 0;

    if (step_check == true) {
        MFF_LOG_INFO("online_ACE request STEP CHECK IS TRUE");
        lidar_cali_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                        ->calib_result_res[0]
                                        .calib_result.value;

        lidar_horizont_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                ->calib_result_res[0]
                                .horizont_result.value; 

        lidar_rotation_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                            ->calib_result_res[0]
                                            .rotation_result.value;
        lidar_cali_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                            ->calib_result_res[1]
                                            .calib_result.value;

        lidar_horizont_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                ->calib_result_res[1]
                                .horizont_result.value;
        
        lidar_rotation_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                                ->calib_result_res[1]
                                                .rotation_result.value;

        // 打印上述变量
        MFF_LOG_INFO("online_ACE request Left-LidarCalibResult: %d, HorizontResult: %d, RotationResult: %d",
                    lidar_cali_result_left,
                    lidar_horizont_result_left,
                    lidar_rotation_result_left);
        MFF_LOG_INFO("online_ACE request Right-LidarCalibResult: %d, HorizontResult: %d, RotationResult: %d",
                    lidar_cali_result_right,
                    lidar_horizont_result_right,
                    lidar_rotation_result_right);

        if((1 == lidar_id && 5 == lidar_cali_result_left) || (2 == lidar_id && 5 == lidar_cali_result_right)){
            MREG_VAL_GET(lidar_online_calib_exceed_thre) = true;
        }else if((1 == lidar_id && 0 == lidar_cali_result_left) || (2 == lidar_id && 0 == lidar_cali_result_right)){
            MREG_VAL_GET(lidar_online_calib_exceed_thre) = false;
        } 
        
    
        // 如果标定成功（进度100 + calib_result == 0）或者失败（故障超差） 退出
        // lidar progress 
        uint8_t lidar_progress = 0;
        if (2 == MREG_VAL_GET(MSF_LidarStatusReport)->status.size()) {
            auto left_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[0].online_calib_progress;
            auto right_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[1].online_calib_progress;
            lidar_progress = lidar_id == 1 ? left_progress : right_progress;
        }
        // 打印进度
        MFF_LOG_INFO("online_ACE %s request, LidarProgress: %d", __FUNCTION__, lidar_progress);
        if(lidar_progress == 100 && ((1 == lidar_id && 0 == lidar_cali_result_left ) || (2 == lidar_id && 0 == lidar_cali_result_right))){
            MFF_LOG_INFO("online_ACE request current  Succeed!");
            MREG_VAL_GET(lidar_online_calibration_is_starting) = false;
            SendImFilterInfo("OnlineCalibResult", 1);

            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " -Lidar Online Calib Succeed "
                        << ", and Lidar Result: " 
                        << int(lidar_cali_result_left) << ", "
                        << int(lidar_horizont_result_left) << ", "
                        << int(lidar_rotation_result_left) << ", "
                        << int(lidar_cali_result_right) << ", "
                        << int(lidar_horizont_result_right) << ", "
                        << int(lidar_rotation_result_right) << ", "
                        << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
        }else if(lidar_progress != 100 && ((1 == lidar_id && 255 == lidar_cali_result_left) || (2 == lidar_id && 255 == lidar_cali_result_right))){
            MFF_LOG_INFO("online_ACE request Current in Calibration!");
        }else if(lidar_progress == 100 && ((1 == lidar_id && 255 != lidar_cali_result_left) || (2 == lidar_id && 255 != lidar_cali_result_right))){
            MFF_LOG_INFO("online_ACE request current Failed!");
            MREG_VAL_GET(lidar_online_calibration_is_starting) = false;
            if((1 == lidar_id && 5 == lidar_cali_result_left) || (2 == lidar_id && 5 == lidar_cali_result_right)){
                SendImFilterInfo("OnlineCalibResult", 2);
            }
            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " -Lidar Online Calib Failed "
                        << ", and Lidar Result: " 
                        << int(lidar_cali_result_left) << ", "
                        << int(lidar_horizont_result_left) << ", "
                        << int(lidar_rotation_result_left) << ", "
                        << int(lidar_cali_result_right) << ", "
                        << int(lidar_horizont_result_right) << ", "
                        << int(lidar_rotation_result_right) << ", "
                        << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
        }
    }else{
        MFF_LOG_INFO("online_ACE request STEP CHECK IS FALSE");
        MREG_VAL_SET(lidar_online_calibration_is_starting, false);
    }
}



void OvrdFunctioning::StartOnlineCalibration() {
    process_finished_ = false;
    ace_started_ok_ = true;
    const static uint64_t running_mode_timeout_ms =
        CFG_GET(calib.ace_running_mode_wait_time_ms);

    //pre-check
    if (!CM(IsCameraReadyForCalib)()){
        ace_started_ok_ = false;
        process_finished_ = true;
        MREG_VAL_SET(online_calibration_is_starting, false);
        return;
    }

    RequestCameraService(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_ONLINE_CALIBRATION_START);

    // first step: wake up ACE to work, then trigger the calibration request
    uint32_t cmd_id{0};
    {
        SM_LOCKGUARD();
        cmd_id = EnableCalibrationModule(RunningMode::ACE, ControlCmd::START);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, running_mode_timeout_ms)) {
        MFF_LOG_ERROR("Switch running mode for ACE failed.");
        ace_started_ok_ = false;
        process_finished_ = true;
        MREG_VAL_SET(online_calibration_is_starting, false);
        return;
    }

    const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);
    // second step: send START command to ACE with camera id.
    {
        SM_LOCKGUARD();
        cmd_id = RequestACE(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_ONLINE_CALIBRATION_START);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("Start ACE online calibration failed.");
        ace_started_ok_ = false;
        process_finished_ = true;
        MREG_VAL_SET(online_calibration_is_starting, false);
        return;
    }

    ace_started_ok_ = true;
    process_finished_ = true;
    MREG_VAL_SET(online_calibration_is_starting, true);
    
    auto& log_file = CFG_GET(calib.persistent_log);
    if (!persistent_log_.is_open() && !log_file.empty()) {
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("Persistent log file(%s) opened OK.", log_file.data());
        } else {
            MFF_LOG_INFO("Persistent log file opened not OK.");
        }
    }
}

void OvrdFunctioning::RequestUpdateCalibResults() {
    uint32_t cmd_id{0};

    const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);
    {
        SM_LOCKGUARD();
        cmd_id = RequestACE(maf_system_manager::SystemCmdTypeEnum::ACE_UPDATE_CALIB_RESULT);
        is_updating_calib_results_ = true;
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("Request ACE update calib results failed.");
        is_updating_calib_results_ = false;
        return;
    }

    is_updating_calib_results_ = false;

    MFF_LOG_INFO("ACE has updated the calib result.");
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString()
                        << " - ACE has updated the calib result: " << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }

    SendSOARequest("UpdateCalibResults");

    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString()
                        << " - Send updated calib results to ICM: " << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
    const auto& result = MREG_VAL_GET(MAF_AfterSalesACResult);
    if (result->error_code.value == 12 && result->camera_calib_report.available) {
        SetInfoForCFDI("OnlineCalibResult", 2);
    }else if (result->error_code.value == 13 && result->camera_calib_report.available) {
        SetInfoForCFDI("OnlineCalibResult", 3);
    }else if (result->error_code.value == 14 && result->camera_calib_report.available) {
        SetInfoForCFDI("OnlineCalibResult", 4);
    }
}

void OvrdFunctioning::ProcessLidarOnlineCalib() {
    static uint8_t trigger_counter = 0;
    static uint32_t start_counter = 0;
    static bool last_lidar_online_calibration_is_starting = false;
    // waiting for 5 mins in case of high cpu load
    if(start_counter < MREG_VALMEM_GET(mff_config, lidar_online_calib).power_on_wait_time_sec * 10){
        start_counter++;
        return;
    }
    if(last_lidar_online_calibration_is_starting && !MREG_VAL_GET(lidar_online_calibration_is_starting)){
        MFF_LOG_INFO("online_ACE %s, lidar online calib finished. reset trigger_counter", __FUNCTION__);
        trigger_counter = 0;
    }
    // try once every 10s
    if (++trigger_counter > MREG_VALMEM_GET(mff_config, lidar_online_calib).calib_cycle_trigger_sec * 10) {
        trigger_counter = 0;
        if (!CM(IsCurrentInMpilotActiveState)() && !CM(IsCurrentInParkingState)() &&
            CM(IsReadyForLidarCalib)() &&
            !MREG_VAL_GET(lidar_online_calibration_is_starting)) {  
            start_lidar_ace_.emit();
            MREG_VAL_SET(lidar_online_calibration_is_starting, true);
            lidar_process_finished_ = false;
            lidar_ace_started_ok_ = false;
            MFF_LOG_INFO("online_ACE %s start, lidar online calib is trigger", __FUNCTION__);
        }
    }
    MFF_LOG_IF(DEBUG, trigger_counter % 100 == 0, "online_ACE start lidar_process_finished_ is %d, lidar_ace_started_ok_ is %d", (int)lidar_process_finished_.load(), (int)lidar_ace_started_ok_.load());
    static uint64_t last_lidar_calib_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);  // try once every 10s
    if(lidar_process_finished_.load() && 
       lidar_ace_started_ok_.load() && 
       MREG_VAL_GET(lidar_online_calibration_is_starting) && 
       MREG_VAL_GET(current_timestamp_ms) > last_lidar_calib_timestamp_ms + 10000){
        request_lidar_ace_result_.emit();
        last_lidar_calib_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_INFO("online_ACE %s request, request lidar online calib result", __FUNCTION__);

        //Stop Online Calibration when lidar online calibration start
        EnableCalibrationModule(RunningMode::ACE, ControlCmd::STOP);
        MREG_VAL_SET(online_calibration_is_starting,false);
    }

    if(MREG_VAL_GET(lidar_online_calibration_is_starting) && CM(IsStopForLidarCalib)()){
        StopLidarCalibrationModule();
        MREG_VAL_SET(lidar_online_calibration_is_starting, false);
        MFF_LOG_INFO("online_ACE %s, stop lidar online calib module", __FUNCTION__);
    }
    

    last_lidar_online_calibration_is_starting = MREG_VAL_GET(lidar_online_calibration_is_starting);
}



void OvrdFunctioning::ProcessOnlineCalib() {
    static uint8_t trigger_counter = 0;
    static uint32_t start_counter = 0;
    // waiting for 7 mins in case of high cpu load
    if(start_counter < 4200){
        start_counter++;
        return;
    }
    // try once every 10s
    if (++trigger_counter > 100) {
        trigger_counter = 0;
        if (!CM(IsCurrentInActiveState)() && !CM(IsCurrentInAPAActiveState)() && 
            !CM(IsCurrentInPreactiveState)() && !CM(IsCurrentInRADSParkingActive)() && 
            !MREG_VAL_GET(online_calibration_is_starting) && !MREG_VAL_GET(sentry_info_report).sentry_switch_flag) {
            start_ace_.emit();
            MREG_VAL_SET(online_calibration_is_starting, true);
        }
    }
    if (ace_started_ok_.load() && process_finished_.load() && !is_updating_calib_results_.load() && 
        MREG_VAL_GET(ace_result_update)) {
        MREG_VAL_SET(ace_result_update, false);
        const auto& result = MREG_VAL_GET(MAF_AfterSalesACResult);
        const auto& report = result->camera_calib_report;
        // The new code not in maf interface yet
        // ACE_OK_NEED_TO_UPDATE_PARAM_WITHOUT_SUPRESS = 12,(case 2)
        // ACE_OK_NEED_TO_UPDATE_PARAM_WITH_SUPRESS = 13, (case 3)
        // ACE_OK_NEED_TO_UPDATE_PARAM_FORCE_AFTERSALE = 14, (case 4)
        if (result->error_code.value == 12 && report.available) {
            SendSOARequest("UpdateWeather");
            MFF_LOG_INFO("Case 2 is triggered. Request to update the calib result.");
            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - Error code ("
                                << result->error_code.value
                                << "), Case 2 is triggered. Request to update the calib result."
                                << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
            //update the calib result
            update_calib_results_.emit();
        } else if (result->error_code.value == 13 && report.available) {
            SendSOARequest("UpdateWeather");
            // //shadow mode: disable the action about camera status, did, dtc, dm
            // if (MREG_VAL_GET(turn_off_shadow_mode)) {
            //     MREG_VAL_SET(suppress_ai_function, true);
            // }
            MFF_LOG_INFO("Case 3 is triggered. Request to update the calib result.");
            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - Error code ("
                                << result->error_code.value
                                << "), Case 3 is triggered. Request to update the calib result."
                                << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
            update_calib_results_.emit();
        } else if (result->error_code.value == 14 && report.available) {
            SendSOARequest("UpdateWeather");
            //shadow mode: disable the action about camera status, did, dtc, dm
            // if (MREG_VAL_GET(turn_off_shadow_mode)) {
            //     const std::string current_mode = ReadCalibrationFlag();
            //     CalibrationStatus target_mode = GetCalibrationStatus();
            //     target_mode = (target_mode == CalibrationStatus::CALIBRATED)
            //                       ? CalibrationStatus::AFTERSALES_AC
            //                       : target_mode;
            //     if (RewriteCalibrationResult(target_mode) &&
            //         (GetCalibrationStatus() == target_mode)) {
            //         MFF_LOG_INFO("Case 4 is triggered, switch CALIB mode from %s to %d.",
            //                      current_mode.data(), static_cast<uint8_t>(target_mode));
            //         if (persistent_log_.is_open() && persistent_log_.good()) {
            //             persistent_log_ << MFF_MCORE::GetCurrentDateString()
            //                             << " - Error code (" << result->error_code.value
            //                             << "), Case 4 is triggered. switch CALIB mode from "
            //                             << current_mode.data() << " to "
            //                             << static_cast<uint8_t>(target_mode) << "." << std::endl;
            //             persistent_log_.flush();
            //             persistent_log_.sync();
            //         }
            //     } else {
            //         MFF_LOG_ERROR("Failed to write CALIB_STATUS file.");
            //         return;
            //     }
            //     MREG_VAL_SET(suppress_ai_function, true);

            //     MFF_FOR_START (const auto& info : report.camera_calib_data) {
            //         SetCameraCalibStatus(uint32_t(1 << info.camera_name.value),
            //                              CameraCalibStatusType::CALIBRATION_FAILED);
            //      MFF_FOR_END
            //     }
            //     SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            // }

            MFF_LOG_INFO("Case 4 is triggered. Request to update the calib result.");
            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - Error code ("
                                << result->error_code.value
                                << "), Case 4 is triggered. Request update the calib result."
                                << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
            // 20230526 hack，Calib Result is no need to update in case 4, but need to trigger cfdi
            {
                // update_calib_results_.emit();
                SetInfoForCFDI("OnlineCalibResult", 4);
            }
        }
    }
}

void OvrdFunctioning::SendSysMToMFF() {
    std::string sysm_to_mff{};
    sysm_to_mff = "To L-KM:[";
    MFF_FOR_START (int i = 0; i <= 31; i++) {
        sysm_to_mff += std::to_string(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Rebuild_Parking_StateMachine[i]);
        sysm_to_mff += ",";
        MFF_FOR_END
    }
    sysm_to_mff.pop_back();
    sysm_to_mff += "].";
    MFF_LOG_INFO("%s", sysm_to_mff.c_str());
}

void OvrdFunctioning::SendToLSysM() {
    std::string to_l_sysm{};
    to_l_sysm = "To L-Sysm:[";
    MFF_FOR_START (int i = 0; i <= 63; i++) {
        to_l_sysm += std::to_string(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->reserved[i]);
        to_l_sysm += ",";
        MFF_FOR_END
    }
    to_l_sysm.pop_back();
    to_l_sysm += "].";
    MFF_LOG_INFO("%s", to_l_sysm.c_str());
}
void OvrdFunctioning::SendToLDM() {
    std::string to_l_dm{};
    to_l_dm = "To L-DM reserved[1-30]:[";

    MFF_FOR_START (int i = 1; i <= 30; i++) {
        to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[i]);
        to_l_dm += ",";
        MFF_FOR_END
    }
    to_l_dm.pop_back();
    to_l_dm += "],DetailFbdRsn:[";

    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RAVCamrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RHAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.LHAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RAVMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SUSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.HODSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DMSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPMCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RBMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.LidarSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SubPwrSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ActSfSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DrvrOPSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.TPMSSts) + ",";
    to_l_dm += std::to_string(MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.PaddingGap8_1) + ",";
    to_l_dm += "reserved[";
    MFF_FOR_START (auto it : MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.reserved) {
        to_l_dm += std::to_string(it);
        to_l_dm += ",";
        MFF_FOR_END
    }
    to_l_dm.pop_back();
    to_l_dm += "]].";
    MFF_LOG_INFO("%s", to_l_dm.c_str());
}
void OvrdFunctioning::SendToLDC() {
    std::string to_l_dc{};
    // to_l_dc = "To L-DC:";
    // to_l_dc += std::to_string(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->AIPkSafeSts) + ",";
    // to_l_dc += std::to_string(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->AIPltSafeSts) + ",";
    // to_l_dc += std::to_string(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->PilotFucChoose) + ",";
    // to_l_dc += std::to_string(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->PrkingFucChoose) + ",";
    // to_l_dc += "reserved[0-15]:[";
    // MFF_FOR_START (int i = 0; i < 16; i++) {
    //     to_l_dc += std::to_string(MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved[i]);
    //     to_l_dc += ",";
    //      MFF_FOR_END
    // }
    // to_l_dc.pop_back();
    // to_l_dc += "].";
    // MFF_LOG_INFO("%s", to_l_dc.c_str());
}


void OvrdFunctioning::SendCancelAuthorizationToSysM(){
    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
       (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE) && !CM(IsCurrentInLPNPCruising)()) ||
       MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF)){
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[1], 0);
    }
}

void OvrdFunctioning::QueryMapProviderWhenColdStart(){
    const auto& config = MREG_VAL_GET(mff_config);
    const auto& current_gnss_location =
        MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global;
    // query all parking lot in 5km radius
    std::vector<uint32_t> parking_lot_id_list{};
    uint32_t seq = MFF_MCORE::SendRequestToMapProvider(
        maf_system_manager::SystemCmdTypeEnum::MAP_PROVIDER_QUERY_PARKING_LOT,
        current_gnss_location, config.parking.parking_lot_query_distance_for_init,
        maf_system_manager::ParkingLotTypeEnum::BOTH, 0, parking_lot_id_list);
    MREG_VAL_SET(lpnp_query_map_seq, seq);
    MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) = 1;
    MFF_LOG_INFO("\t %s cmd_id: (%u)", __FUNCTION__, MREG_VAL_GET(lpnp_query_map_seq));
}

void OvrdFunctioning::CannotQueryMapProviderWhenColdStart(){
    MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) = false;
    TriggerEvent("WriteLPNPColdStart");
    MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
    MFF_LOG_INFO("Record default_enter_lpnp OFF because mapprovider cannot be queried.");
}

void OvrdFunctioning::ActionEnterDefaultLPNP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_GET(parking_lot_judge_widget).set_in_parking_lot_status(true);
    MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp) = true;
    MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) = false;
    TriggerEvent("WriteLPNPColdStart");
    MFF_MCORE::StateLPNPPassive* state_lpnp_passive{GET_SUB_STATE_PTR(NAME_STATE_LPNP_PASSIVE)};
            state_lpnp_passive->ActionEnterLPNP(event, trans);
}

void OvrdFunctioning::ProcessSilentSearching(){
    MFF_MCORE::StateFunctioning::ProcessSilentSearching();

    if (!CM(IsSlientSearchingEnable)() && CM(IsInSlientSearchingMode)()) {
        SetDDPFRunningMode(RunningMode::PILOT);
    } else if (CM(IsSlientSearchingEnable)() && (RunningMode::PILOT == MREG_VAL_GET(current_running_mode))) {
        SetDDPFRunningMode(RunningMode::PILOT_WITH_PSD);
    }

    if(CM(IsCurrentInParkingState)()){
        if(CM(IsCurrentInRADSStandby)() &&
        CM(IsCurrentInAPAStandby)()){
            if(RunningMode::PILOT_WITH_PSD != MREG_VAL_GET(current_ddpf_running_mode)){
                SetDDPFRunningMode(RunningMode::PILOT_WITH_PSD);
                MFF_LOG_INFO("%s , set ddld running mode (%d)",__FUNCTION__,static_cast<int>(RunningMode::PILOT_WITH_PSD));
            }
        }else {
            if(RunningMode::PARKING_APA != MREG_VAL_GET(current_ddpf_running_mode)){
                SetDDPFRunningMode(RunningMode::PARKING_APA);
                MFF_LOG_INFO("%s , set ddld running mode (%d)",__FUNCTION__,static_cast<int>(RunningMode::PARKING_APA));          
            }

        }
    }
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff