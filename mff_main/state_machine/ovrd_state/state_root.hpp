#pragma once

#include "core_mlog_macro.h"
#include "utils_common.h"
#include "mff/utils.hpp"
#include "core_condition.h"
#include "state_core/state_root.h"
#include "const_define.h"
#include "utils/core_common_api.h"
#include "utils/core_factory.h"

#include "state_core/state_functioning.h"
#include "state/state_plac.h"
#include "state/state_aftersales_ac.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRoot : public MFF_MCORE::StateRoot {
   public:
    OvrdStateRoot(const std::string& name) : MFF_MCORE::StateRoot(name) {}
    /// @brief 生成子节点，加跳转功能，替换onenter等。
    void Init() {
        MFF_MCORE::StateRoot::Init();
        // auto* pStateFunctioning = PRODUCE_STATE(MFF_MCORE::NAME_STATE_FUNCTIONING);
        // substate_add(pStateFunctioning);
        rewrite_signal_.connect(this, &OvrdStateRoot::RewriteFile, EventLoop::Policy::async);
        resettable_signal_.connect(this, &OvrdStateRoot::RewriteResettableFile, EventLoop::Policy::async);
        check_response_signal_.connect(this, &OvrdStateRoot::CheckSentryResponse, EventLoop::Policy::async);

        substate_re_parent(&StatePLAC::instance());
        substate_re_parent(&StateAftersalesAC::instance());

        // trans_evt_add(this, pStateFunctioning, 100, MFF_MCORE::EVT_EnterSystemNormal, SMCOND_TRUE,
        //             nullptr);

        trans_evt_add(this, &StatePLAC::instance(), 100, MFF_MCORE::EVT_EnterSystemPLAC, SMCOND_TRUE, nullptr);

        trans_evt_add(this, &StateAftersalesAC::instance(), 100, MFF_MCORE::EVT_EnterSystemAftersalesAC, SMCOND_TRUE,
                    nullptr);

        // Only process 01 request here
        actor_evt_add(100, MFF_MCORE::EVT_5A01Request, SMCOND_TRUE,
                    BUILD_ACTION(StatePLAC::instance().RespondTo5A01();));
        actor_evt_add(100, MFF_MCORE::EVT_6A01Request, SMCOND_TRUE,
                    BUILD_ACTION(StateAftersalesAC::instance().RespondTo6A01();));

        actor_evt_add(100, "6A04Request", SMCOND_TRUE,
                    BUILD_ACTION(
                    MFF_LOG_INFO("StateAftersalesAC 6A04Request is trigger!!!");
                    StopLidarCalibrationModule();
                    MREG_VAL_SET(lidar_online_calibration_is_starting, false);
                    StateAftersalesAC::instance().RespondTo6A04();));

        actor_evt_add(1, "WriteTimeDistance", SMCOND_TRUE, BUILD_ACTION(resettable_signal_.emit(1);));
        actor_evt_add(1, "WriteRegularSpeed", SMCOND_TRUE, BUILD_ACTION(resettable_signal_.emit(2);));
         actor_evt_add(1, "WriteFctaSts", SMCOND_TRUE, BUILD_ACTION(resettable_signal_.emit(3);));
        actor_evt_add(1, "WriteLPNPColdStart", SMCOND_TRUE, BUILD_ACTION(resettable_signal_.emit(4);));
        // pub mff info
       actor_cond_add(1, "pub_parking_info", SMCOND_TRUE, BUILD_ACTION(SendParkingInfo();));
        // send start msg at traffic light
       actor_cond_add(2, "send_start_msg", SMCOND_TRUE, BUILD_ACTION(SendStartMsg();));
    //check rewrite case
       actor_cond_add(1, "emit rewrite case", BUILD_CONDITION(MREG_VAL_GET(rewrite_case) != 0), BUILD_ACTION(EmitRewriteCase();));

       //send trafficlightswssts to planning
       actor_cond_add(1, "send_cp_planning_info", BUILD_CONDITION(CM(IsCPPNodeReady)()), BUILD_ACTION(SendCPPlanningInfo();));

       actor_cond_add(1, "send_hmi_msg", SMCOND_TRUE, BUILD_ACTION(SendHMIMsg();));
       //send sentrymode request to modulse, until received all response
       actor_cond_add(1, "send_sentry_request", BUILD_CONDITION(MREG_VAL_GET(sentry_info_report).sentry_status == 1 &&
            MREG_VAL_GET(ssm_current_state) == maf_system_manager::SsmState::SENTINEL && MREG_VAL_GET(sentry_info_report).sentry_response == false && !CM(IsSentryResponseOvertime)()), 
                BUILD_ACTION(SendSentryRequest();));
        //IBS request
       actor_cond_add(1, "send_ibs_request", SMCOND_TRUE, BUILD_ACTION(SendIBSRequest();));
    }

    void on_enter() { 
        MREG_VAL_SET(current_state, this); 
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.HD_Status = 1;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.Lane_ID = ~0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.Road_ID = ~0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.MapVer = ~0;
    }

    void on_exit() {}
    bool RewriteFile(uint8_t flag){
        return RewriteSaveEnvFlag(flag);
    }

    void EmitRewriteCase(){
        uint8_t rewriteCase = MREG_VAL_GET(rewrite_case);
        switch (rewriteCase){
            case 1:
            if(1 != MREG_VAL_GET(current_save_env_status)){
                rewrite_signal_.emit(1);
            }
            MREG_VAL_SET(rewrite_case, 0);
            break;
            case 2:
            if(0 != MREG_VAL_GET(current_save_env_status)){
                rewrite_signal_.emit(0);
            }
            MREG_VAL_SET(rewrite_case, 0);
            break;
            default:
            break;
        }
    }

    void SendSentryRequest(){
        static uint32_t counter = 0;
        if(MREG_VAL_GET(sentry_info_report).send_sentry_request_start_timestamp_ns == 0){
            MREG_VAL_GET(sentry_info_report).send_sentry_request_start_timestamp_ns = NOW_NS;
        }
        if(counter++ % 30 == 0){
            uint32_t cmd_seq = SetSentryMode();
            check_response_signal_.emit(cmd_seq);
        }else{
            return;
        }       
    }

    void CheckSentryResponse(uint32_t cmd_seq){
         //wait for 3s response
        if(CM(IsCommandExecutedOK)(cmd_seq, static_cast<uint64_t>(3000))){
            MREG_VAL_GET(sentry_info_report).sentry_response = true;
            MFF_LOG_INFO("get all sentry response");
            MREG_VAL_GET(sentry_info_report).send_sentry_request_start_timestamp_ns = 0;
        }
    }

    void RewriteResettableFile(uint8_t writecase){
        switch (writecase){
            case 1:
                MFF_MCORE::UpdateResettableConfigFile(std::string("time_distance"), std::to_string(MREG_VAL_GET(cruise_time_distance)));
            break;
            case 2:
                UpdateRegularSpeedFile(MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed,MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per,MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode);
            break;
            case 3:
                MFF_MCORE::UpdateResettableConfigFile(std::string("fcta_sts"), std::to_string(MREG_VAL_GET(cur_fcta_sts)));
            case 4:
                MFF_MCORE::UpdateResettableConfigFile(std::string("default_enter_lpnp"), 
                                                      MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) ? "ON": "OFF");
                if(MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config)){
                    SetParkingLotReferencePointWithJson(MREG_VAL_GET(lpnp_mapping_reference_point));
                }
            default:
            break;
        }
    }
protected:
        ::mff::utils::MSignal<bool(uint8_t)> rewrite_signal_;
        ::mff::utils::MSignal<void(uint8_t)> resettable_signal_;
        ::mff::utils::MSignal<void(uint32_t)> check_response_signal_;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff


