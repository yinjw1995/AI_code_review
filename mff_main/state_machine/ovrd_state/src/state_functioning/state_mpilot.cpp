// #include "mlog_macro.h"
// #include "state/state_ldwp.h"
// #include "state/state_mpilot.h"
// #include "utils_common.h"
// #include "mtime_core/mtime.h"
// #include <string>  //std::to_string


#include "core_mlog_macro.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
#include "ovrd_state/state_mpilot.h"
#include "ovrd_state/state_mpilot_active.h"
// #include "ovrd_state/state_ldwp.h"
#include "ovrd_state/state_mpilot_preactive.hpp"
#include "ovrd_state/state_mpilot_active.h"
#include "const_define.h"
#include "utils_common.h"
#include <algorithm>  // std::fill

#include <chrono>
#include <thread>
namespace mff {
namespace ep33l {
namespace main {

OvrdStateMPilotRegion::OvrdStateMPilotRegion(const std::string& name)
    : MFF_MCORE::StateMPilotRegion(name) {}

void OvrdStateMPilotRegion::Init() {
    auto* state_mpilot = PRODUCE_REGION(MFF_MCORE::NAME_STATE_MPILOT);
    // auto* state_ldwp = PRODUCE_REGION(MFF_MCORE::NAME_STATE_LDWP);
    auto* state_ihc = PRODUCE_REGION(MFF_MCORE::NAME_STATE_IHC);
    auto* state_daa = PRODUCE_REGION(MFF_MCORE::NAME_STATE_REGIONDAA);
    region_add(state_mpilot);
    // region_add(state_ldwp);
    region_add(state_ihc);
    region_add(state_daa);
}

OvrdStateMPilot::OvrdStateMPilot(const std::string& name) : MFF_MCORE::StateMPilot(name) {}

void OvrdStateMPilot::Init() {
    MFF_MCORE::StateMPilot::Init();

    auto state_mpilot_standby{substate_get(MFF_MCORE::NAME_STATE_MPILOTSTANDBY)};
    auto state_mpilot_preactive{substate_get(MFF_MCORE::NAME_STATE_MPILOTPREACTIVE)};
    auto state_hnp_active{substate_get(MFF_MCORE::NAME_STATE_HNPACTIVE)};
    auto state_unp_active{substate_get(MFF_MCORE::NAME_STATE_UNPACTIVE)};
    auto state_hdmap_unp_active{substate_get(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE)};
    auto state_ddld_unp_active{substate_get(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE)};
    auto state_hdmap_hnp_active{substate_get(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE)};
    auto state_ddld_hnp_active{substate_get(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE)};
    auto state_cp{substate_get(MFF_MCORE::NAME_STATE_STATECP)};
    auto state_mrm{substate_get(MFF_MCORE::NAME_STATE_MRM)};
    auto state_forbidden{substate_get(MFF_MCORE::NAME_STATE_FORBIDDEN)};
    auto state_acc_active{substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE)};
    auto state_cp_active{substate_get(MFF_MCORE::NAME_STATE_CPACTIVE)};

     // SDNP抑制超车变道和避让汇流区变道
    if (ENABLE(pilot, unp, inhibit_lane_change, auto_change)) {
        actor_cond_add(
            100, CON_HNPInhibitOverTakingLaneChange,
            BUILD_CONDITION(!CM(IsUNPOvertakingLaneChangeInhibited)() && IsUNPOvertakingLaneChangeInhibit()),
            BUILD_ACTION(
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
                MREG_VALMEM_SET(inhibit_lane_change_status, unp_overtaking_lane_change_has_inhibited,
                                true);));
    }

    // SDNP取消抑制超车变道和避让汇流区变道
    if (ENABLE(pilot, unp, inhibit_lane_change, auto_change)) {
        actor_cond_add(
            100, CON_HNPRemoveInhibitOverTakingLaneChange,
            BUILD_CONDITION(CM(IsUNPOvertakingLaneChangeInhibited)() && !IsUNPOvertakingLaneChangeInhibit()),
            BUILD_ACTION(
                SetLaneChangeCmd(LaneChangeType::REMOVE_FORBIDDEN_OverTaking, LaneChangeDirection::LEFT);
                MREG_VALMEM_SET(inhibit_lane_change_status, unp_overtaking_lane_change_has_inhibited,
                                false);));
    }

    if (ENABLE(pilot, mrm, unp_quit_auto)) {
        trans_cond_add(state_unp_active, state_mpilot_standby, 90, "QuitAutoByMRM",
                       BUILD_CONDITION(CM(IsMRMTriggered)()),
                       SM_BUILD_ACTION(&OvrdStateMPilot::ActionUNPToStandby, this));
    }

     if (ENABLE(pilot, forbidden, active, from_unp)) {
        trans_cond_add(state_unp_active, state_forbidden, 100, MFF_MCORE::CON_MPILOT_Fobidden,
                       BUILD_CONDITION(CM(IsMRMTriggeredByHandsOff)()),
                       SM_BUILD_ACTION(&OvrdStateMPilot::ActionUNPToForbidden, this));
    }
    // MRC to forbidden
    trans_evt_add(state_mrm, state_forbidden, 97, "HandsOnBySteeringIntervene,HandsOnByCruiseButton",
                  SMCOND_TRUE, SM_BUILD_ACTION(&OvrdStateMPilot::ActionMrmToForbidden, this));
    trans_cond_add(
        state_mrm, state_forbidden, 98, "HandsOn",
        BUILD_CONDITION(
            (MREG_VAL_GET(current_timestamp_ms) >
            MREG_VAL_GET(mrm_hands_on_timestamp_ms) +
                CFG_GET(pilot.warning.hand_off.mrm_to_forbidden_hands_on_time_sec) *
                    1000) && !MREG_VALMEM_GET(mrm_report, is_special_scene_to_mrm_triggered)),
        SM_BUILD_ACTION(&OvrdStateMPilot::ActionMrmToForbidden, this));
     // HNP request to acc
    trans_evt_add(
        state_hnp_active, state_mpilot_preactive, 81, "MPilotDownToAccRequest",
        BUILD_CONDITION(CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
        BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE));
                     MREG_VAL_SET(acc_request_by_user, true);
                     SendImFilterInfo("NOAToACC");
                     GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    // unp 退 acc
    trans_evt_add(state_unp_active, state_mpilot_preactive, 81, "MPilotDownToAccRequest",
                    BUILD_CONDITION(CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP)),
                    BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE));
                    MREG_VAL_SET(acc_request_by_user, true);
                    SendImFilterInfo("NPToACC");
                    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));


    // HNP crossing lane
    // trans_cond_add(
    //     state_hnp_active, state_mpilot_preactive, 3, MFF_MCORE::CON_ACCActive,
    //     BUILD_CONDITION(CM(IsCrossingLane)(true) && CM(IsRetainAccSatisfied)() &&
    //                     CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
    //     BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE));
    //                  GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));
    // // HNP crossing lane when switch not ready
    // trans_cond_add(state_hnp_active, state_mpilot_standby, 4, MFF_MCORE::CON_HNPActiveToStandby,
    //                BUILD_CONDITION(CM(IsCrossingLane)(true) && !CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
    //                BUILD_ACTION(EnableAutoDrive(false); MREG_VAL_SET(brake_quit, false);
    //                             SetMPilotQuitReason();));

    // HNP request to acc failed
    trans_evt_add(state_hnp_active, state_mpilot_standby, 80, "MPilotDownToAccRequest",
                  BUILD_CONDITION(!CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
                  BUILD_ACTION(EnableAutoDrive(false); MREG_VAL_SET(brake_quit, false);
                               SendImFilterInfo("NOAToACC");SetMPilotQuitReason();));

    // UNP request to acc failed
    trans_evt_add(state_unp_active, state_mpilot_standby, 80, "MPilotDownToAccRequest",
                  BUILD_CONDITION(!CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP)),
                  BUILD_ACTION(EnableAutoDrive(false); MREG_VAL_SET(brake_quit, false);
                               SendImFilterInfo("NPToACC");SetMPilotQuitReason();));

    // if (ENABLE(pilot, cp, hnp_fake)) {
    //     auto state_hnp_fake_active{substate_get(MFF_MCORE::NAME_STATE_STATEHNP_FAKE)};

    //     // hnp fake to hnp active
    //     trans_cond_add(state_hnp_fake_active, state_mpilot_preactive, 20, MFF_MCORE::CON_HDMAP_HNPActive,
    //                 BUILD_CONDITION(CM(IsEnterHdmapHnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::HNP)),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
    //                             MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                                 planning_control.pla_con_ap_confidence_struct
    //                                     .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));
    //     trans_cond_add(state_hnp_fake_active, state_mpilot_preactive, 20, MFF_MCORE::CON_DDLD_HNPActive,
    //                 BUILD_CONDITION(CM(IsEnterDdldHnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::HNP)),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE));
    //                             MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                                 planning_control.pla_con_ap_confidence_struct
    //                                     .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // hnp active to hnp fake
    //     // trans_cond_add(
    //     //     state_hdmap_hnp_active, state_mpilot_preactive, 15, MFF_MCORE::CON_HNPFake,
    //     //     BUILD_CONDITION(CM(IsMapOddNeedToIgnore)() && CM(IsRetainHdmapHnpSatisfied)() &&
    //     //                     CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //     //     BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEHNP_FAKE));
    //     //                 MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //     //                         planning_control.pla_con_ap_confidence_struct
    //     //                             .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //     //                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));
    //     // trans_cond_add(
    //     //     state_ddld_hnp_active, state_mpilot_preactive, 15, MFF_MCORE::CON_HNPFake,
    //     //     BUILD_CONDITION(CM(IsMapOddNeedToIgnore)() && CM(IsRetainDdldHnpSatisfied)() &&
    //     //                     CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //     //     BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEHNP_FAKE));
    //     //                 MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //     //                                     planning_control.pla_con_ap_confidence_struct
    //     //                                         .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //     //                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // 重算路进入hnp-fake
    //     trans_evt_add(
    //         state_hnp_active, state_mpilot_preactive, 20, "NaviRerouting",
    //         BUILD_CONDITION(CM(IsEnterHNPFakeReady)() && CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP) &&
    //                         !CM(IsLaneChangeOnGoing)()),
    //         BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEHNP_FAKE));
    //                      MREG_VAL_SET(is_navigation_rerouting, true);
    //                      MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);
    //                      MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //                      GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // 切换备选路线进入hnp-fake
    //     trans_cond_add(
    //         state_hnp_active, state_mpilot_preactive, 19, "SwitchRoute",
    //         BUILD_CONDITION(!CM(IsRoutingComplete)() && CM(IsEnterHNPFakeReady)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //         BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEHNP_FAKE));
    //                      MREG_VAL_SET(is_navigation_rerouting, true);
    //                      MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);
    //                      MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(hnp_last_ce_level));
    //                      GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     trans_cond_add(state_mpilot_preactive, state_hnp_fake_active, 15, MFF_MCORE::CON_PreActiveToHNPFake,
    //                 BUILD_CONDITION(MREG_VAL_GET(target_state) == substate_get(MFF_MCORE::NAME_STATE_STATEHNP_FAKE) &&
    //                                 CM(PreActiveActiveSucceed)()),
    //                 nullptr);

    //     //hnp active to cp
    //     trans_cond_add(
    //         state_hdmap_hnp_active, state_mpilot_preactive, 12, MFF_MCORE::CON_STATE_CP,
    //         BUILD_CONDITION(!CM(IsRetainHdmapHnpSatisfied)() && CM(IsRetainCpSatisfied)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
    //         SM_BUILD_ACTION(&OvrdStateMPilot::ActionHNPToCP, this));

    //     trans_cond_add(
    //         state_ddld_hnp_active, state_mpilot_preactive, 12, MFF_MCORE::CON_STATE_CP,
    //         BUILD_CONDITION(!CM(IsRetainDdldHnpSatisfied)() && CM(IsRetainCpSatisfied)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::HNP, FunctionMode::CP)),
    //                         SM_BUILD_ACTION(&OvrdStateMPilot::ActionHNPToCP, this));

    //           //cp to hnp active  
    //     trans_cond_add(state_cp, state_mpilot_preactive, 20, MFF_MCORE::CON_HDMAP_HNPActive,
    //                 BUILD_CONDITION(CM(IsEnterHdmapHnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::HNP) && !CM(IsAbnormalDownInhibitAutoUp)() && !CM(IsHNPFailsafeInhibitAutoUp)() && 
    //                                 CM(IsNPPlanningDiagInfoFaultOvertime)()),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    //                                 MREG_VALMEM_SET(pilot_warning_report, up_down_warning,
    //                                      MFF_MCORE::PilotWarningReport::UpDownWarning::CP_TO_HNP);));
        
    //     trans_cond_add(state_cp, state_mpilot_preactive, 20, MFF_MCORE::CON_DDLD_HNPActive,
    //                 BUILD_CONDITION(CM(IsEnterDdldHnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::HNP) && !CM(IsAbnormalDownInhibitAutoUp)() && !CM(IsHNPFailsafeInhibitAutoUp)() && !CM(IsDDLDHNPLaneChangeMissedInhibit)() &&
    //                                 CM(IsNPPlanningDiagInfoFaultOvertime)()),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    //                                 MREG_VALMEM_SET(pilot_warning_report, up_down_warning,
    //                                      MFF_MCORE::PilotWarningReport::UpDownWarning::CP_TO_HNP);));
    //     trans_cond_add(state_hnp_fake_active, state_mpilot_standby, 0, "HNPFakeToStandby",
    //                     BUILD_CONDITION(CM(IsHNPDiagFaultCauseAutoExit)()),
    //                    nullptr);
    //     // //hnp fake to standby
    //     // trans_cond_add(state_hnp_fake_active, state_mpilot_standby, 85, MFF_MCORE::CON_HNPFakeToStandby,
    //     //            BUILD_CONDITION(CM(IsOddTollWithinThreshold)()),
    //     //            SM_BUILD_ACTION(&OvrdStateMPilot::ActionHNPToStandby, this));
    // }

    // if (ENABLE(pilot, cp, unp_fake)) {
    //     auto state_unp_fake_active{substate_get(MFF_MCORE::NAME_STATE_STATEUNP_FAKE)};

    //     // unp fake to hdmap unp active
    //     trans_cond_add(state_unp_fake_active, state_mpilot_preactive, 20, MFF_MCORE::CON_HDMAP_UNPActive,
    //                 BUILD_CONDITION(CM(IsEnterHdmapUnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::UNP)),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE));
    //                             MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                                 planning_control.pla_con_ap_confidence_struct
    //                                     .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // unp fake to ddld unp active
    //     trans_cond_add(state_unp_fake_active, state_mpilot_preactive, 20, MFF_MCORE::CON_DDLD_UNPActive,
    //                 BUILD_CONDITION(CM(IsEnterDdldUnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::UNP)),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE));
    //                             MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                                 planning_control.pla_con_ap_confidence_struct
    //                                     .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));


    //     // hdmap unp active to Unp fake
    //     // trans_cond_add(
    //     //     state_hdmap_unp_active, state_mpilot_preactive, 15, MFF_MCORE::CON_UNPFake,
    //     //     BUILD_CONDITION(CM(IsMapOddNeedToIgnore)() && CM(IsRetainHdmapUnpSatisfied)() &&
    //     //                     CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //     //     BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEUNP_FAKE));
    //     //                 MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //     //                         planning_control.pla_con_ap_confidence_struct
    //     //                             .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //     //                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // // ddld unp active to Unp fake
    //     // trans_cond_add(
    //     //     state_ddld_unp_active, state_mpilot_preactive, 15, MFF_MCORE::CON_UNPFake,
    //     //     BUILD_CONDITION(CM(IsMapOddNeedToIgnore)() && CM(IsRetainDdldUnpSatisfied)() &&
    //     //                     CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //     //     BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEUNP_FAKE));
    //     //                 MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //     //                         planning_control.pla_con_ap_confidence_struct
    //     //                             .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //     //                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // 重算路进入Unp-fake
    //     trans_evt_add(
    //         state_unp_active, state_mpilot_preactive, 20, "NaviRerouting",
    //         BUILD_CONDITION(CM(IsEnterUNPFakeReady)() && CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP) &&
    //                         !CM(IsLaneChangeOnGoing)()),
    //         BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEUNP_FAKE));
    //                      MREG_VAL_SET(is_navigation_rerouting, true);
    //                      MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);
    //                      MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //                      GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     // 切换备选路线进入unp-fake
    //     trans_cond_add(
    //         state_unp_active, state_mpilot_preactive, 19, "SwitchRoute",
    //         BUILD_CONDITION(!CM(IsRoutingComplete)() && CM(IsEnterUNPFakeReady)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP) && !CM(IsLaneChangeOnGoing)()),
    //         BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATEUNP_FAKE));
    //                      MREG_VAL_SET(is_navigation_rerouting, true);
    //                      MREG_VAL_SET(navigation_rerouting_time_us, NOW_US);
    //                      MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
    //                             planning_control.pla_con_ap_confidence_struct
    //                                 .APConfidenceInfoStruct_.APConfiRat, MREG_VAL_GET(unp_last_ce_level));
    //                      GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     trans_cond_add(state_mpilot_preactive, state_unp_fake_active, 15, CON_PreActiveToUNPFake,
    //                 BUILD_CONDITION(MREG_VAL_GET(target_state) == substate_get(MFF_MCORE::NAME_STATE_STATEUNP_FAKE) &&
    //                                 CM(PreActiveActiveSucceed)()),
    //                 nullptr);

    //     //hdmap unp active to cp
    //     trans_cond_add(
    //         state_hdmap_unp_active, state_mpilot_preactive, 12, MFF_MCORE::CON_STATE_CP,
    //         BUILD_CONDITION(!CM(IsRetainHdmapUnpSatisfied)() && CM(IsRetainCpSatisfied)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP)),
    //         SM_BUILD_ACTION(&OvrdStateMPilot::ActionUNPToCP, this));

    //     //ddld unp active to cp
    //     trans_cond_add(
    //         state_ddld_unp_active, state_mpilot_preactive, 12, MFF_MCORE::CON_STATE_CP,
    //         BUILD_CONDITION(!CM(IsRetainDdldUnpSatisfied)() && CM(IsRetainCpSatisfied)() &&
    //                         CM(IsPlanningSwitchReady)(FunctionMode::UNP, FunctionMode::CP)),
    //         SM_BUILD_ACTION(&OvrdStateMPilot::ActionUNPToCP, this));
            

    //     //cp to hdmap unp active
    //     trans_cond_add(state_cp, state_mpilot_preactive, 20, MFF_MCORE::CON_HDMAP_UNPActive,
    //                 BUILD_CONDITION(CM(IsEnterHdmapUnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::UNP) &&
    //                                 !CM(IsCurrentNearInteractionSupressAutoUpgrade)() && !CM(IsAbnormalDownInhibitAutoUp)() && MREG_VAL_GET(FollowCPReport).follow_car_active == false),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));

    //     //cp to ddld unp active
    //     trans_cond_add(state_cp, state_mpilot_preactive, 20, MFF_MCORE::CON_DDLD_UNPActive,
    //                 BUILD_CONDITION(CM(IsEnterDdldUnpSatisfied)() && CM(IsPlanningSwitchReady)(FunctionMode::CP, FunctionMode::UNP) && !CM(IsLaneChangeOnGoing)() && !CM(IsDDLDUNPLaneChangeMissedInhibit)() &&
    //                                 !CM(IsCurrentNearInteractionSupressAutoUpgrade)() && !CM(IsAbnormalDownInhibitAutoUp)() && MREG_VAL_GET(FollowCPReport).follow_car_active == false),
    //                 BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE));
    //                                 GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();));
    // }

    // if((ENABLE(pilot, cp, hnp_fake)) || (ENABLE(pilot, cp, unp_fake))){
    //     trans_cond_add(state_mpilot_preactive, state_cp, 15, MFF_MCORE::CON_PreActiveToCP,
    //                 BUILD_CONDITION(MREG_VAL_GET(target_state) == substate_get(MFF_MCORE::NAME_STATE_STATECP) &&
    //                                 CM(PreActiveActiveSucceed)()),
    //                 nullptr);
    // }

    // // cruise distance controlled by voice
    // actor_evt_add(100, "SetCruiseDistanceByVoice",
    //              BUILD_CONDITION(MREG_VAL_GET(current_state) != &StateMPilotNA::instance() &&
    //                              MREG_VAL_GET(current_state) != &StateForbidden::instance() &&
    //                              MREG_VAL_GET(current_state) != &StateMRM::instance()),
    //              BUILD_ACTION(SetCruiseDistanceByVoice(
    //                               MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl);
    //                           SetCruiseDisAndSpeedToCan();));

    actor_evt_add(100, "LaneChangeConfirmOpen", SMCOND_TRUE,
                  BUILD_ACTION(MFF_MCORE::SetLaneChangeConfirmMode(LaneChangeType::CONFIRM_MODE);
                               MREG_VAL_SET(confirm_lane_change_opened, true);
                               MFF_LOG_INFO("Lane Change Confirm Open In MPilot!!!!\n");));
    actor_evt_add(100, "LaneChangeConfirmClose", SMCOND_TRUE,
                  BUILD_ACTION(MFF_MCORE::SetLaneChangeConfirmMode(LaneChangeType::REMOVE_CONFIRM_MODE);
                               MREG_VAL_SET(confirm_lane_change_opened, false);
                               MFF_LOG_INFO("Lane Change Confirm Close In MPilot!!!!\n");));

    actor_cond_add(
            100, "InhibitBusLaneChange",
            BUILD_CONDITION(CM(IsNeedToForbidBusLaneChange)() && CM(IsCurrentInHNPActiveState)() &&
                            !MREG_VALMEM_GET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited)),
            BUILD_ACTION(
                SetLaneChangeCmd(LaneChangeType::FORBIDDEN_BUS_LANE, LaneChangeDirection::RIGHT);
                MREG_VALMEM_SET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited,
                                true);));

    actor_cond_add(
            100, "RemoveInhibitBusLaneChange",
            BUILD_CONDITION(!CM(IsNeedToForbidBusLaneChange)() && CM(IsCurrentInHNPActiveState)() &&
                            MREG_VALMEM_GET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited)),
            BUILD_ACTION(
                SetLaneChangeCmd(LaneChangeType::REMOVE_FORBIDDEN_BUS_LANE, LaneChangeDirection::RIGHT);
                MREG_VALMEM_SET(inhibit_lane_change_status, hnp_bus_lane_change_has_inhibited,
                                false);));
    // 随心跟车激活
     trans_evt_add(
            state_mpilot_standby, state_mpilot_preactive, 49, "FollowCPActive",
            SMCOND_TRUE,
            BUILD_ACTION(MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_CPACTIVE));
                         trigger_from_function_mode_control_ = false;
                         MREG_VAL_GET(FollowCPReport).follow_car_active = true;
                         GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
                         SetHMIforEnableAuto();
                        //  SetPilotStartAutoDriveTriggeredUnsatisfied(event);
                        //  SetPilotStartAutoDriveTriggeredStart();
                         ));
     // 进入 cpactive
    trans_cond_add(
        state_mpilot_preactive, &StateFollowCP::instance(), 100, "EnterFollowCP",
        BUILD_CONDITION((MREG_VAL_GET(FollowCPReport).follow_car_active == true) &&
                        CM(PreActiveActiveSucceed)()),
        BUILD_ACTION(//SetPilotStartAutoDriveTriggeredSucceeded();
                     ActionPreactiveToCPActive();));

}


void OvrdStateMPilot::on_enter() {
    StateMPilot::on_enter();
    if (CM(IsSlientSearchingEnable)()) {
        mff::ep33l::main::SetRunningMode(RunningMode::PILOT_WITH_PSD);
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
    } else {
        mff::ep33l::main::SetRunningMode(RunningMode::PILOT);
        if(MREG_VAL_GET(apa_status) != "manual_apa_parking_in"){
            MREG_VAL_SET(apa_status, "idle");        SendStatusToParkingFusion(ParkingFusionRequestStatus::IDLE);
        }
    }
    if(MREG_VAL_GET(need_empty_route_id)){
        MREG_VAL_SET(need_empty_route_id, false);
        MREG_VAL_SET(active_route_id, 0);
    }
}



void OvrdStateMPilot::on_exit() {
    StateMPilot::on_exit();
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 0);
}

void OvrdStateMPilot::RoutineTask() {
    StateMPilot::RoutineTask();
    SetHMIDisplayInMPilot();
    SetFucScope();
    SetL2HighestFuncLevel();
    SetCurrentFuncLevel();
    SetAiParkingState();
    //SetFollowCarState();
}

void OvrdStateMPilot::SetFollowCarState() {
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_follow_car.ReservedSubElement_u8 = 0x2;
}

// void OvrdStateMPilot::SetL2HighestFuncLevel() {
//     // 0:none; 1:acc; 2:pilot; 3:hnp
//     // 0:none; 1:acc; 2:pilot; 3:hnp
//     CmResult hnp_check_ok = CM(IsCurrentInHNPActiveState)() ?
//         (CM(IsRetainHdmapHnpSatisfied)() || CM(IsRetainDdldHnpSatisfied)()) :
//         (CM(IsEnterHdmapHnpSatisfied)() || CM(IsEnterDdldHnpSatisfied)());

//     CmResult cp_check_ok = CM(IsCurrentInPilotActiveState)() ?
//         CM(IsRetainCpSatisfied)() :
//         CM(IsEnterCpSatisfied)();

//     CmResult hnp_fake_check_ok = cp_check_ok && CM(IsCurrentInHnpFakeState)();

//     CmResult acc_check_ok = CM(IsCurrentInACCActiveState)() ?
//         CM(IsRetainAccSatisfied)() :
//         CM(IsEnterAccSatisfied)();

//     if (hnp_check_ok || hnp_fake_check_ok) {
//         MREG_VAL_SET(l2_highest_func_level, 3);
//     } else if (cp_check_ok) {
//         MREG_VAL_SET(l2_highest_func_level, 2);
//     } else if (acc_check_ok) {
//         MREG_VAL_SET(l2_highest_func_level, 1);
//     } else {
//         MREG_VAL_SET(l2_highest_func_level, 0);
//     }
// }


void OvrdStateMPilot::SetMPilotQuitReason() {
    MREG_VALMEM_SET(mpilot_report, need_wait, true);
    if (((MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_ACCACTIVE)) &&
         ((!CM(IsExecutorECUOK)(FunctionMode::ACC, true) && CM(IsIMUStatusOK)()) ||
          !CM(IsIPDStatusOK)())) ||
        !CM(IsIBSStatusOK)(RunningMode::PILOT) || CM(IsBackSlide)()) {
        // ACC：车辆后溜，控制不稳导致超速，前雷达，IMCU,IBS,EPS等失效，PILOT/NOA/SP：车辆后溜，控制不稳导致超速
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 1);
        MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 1.");
    } else if (CM(IsThrottleOverrideOvertime)()) {
        // 主动加速时间过长
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 17);
        MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 17. Quit by throttle override!");
    } else if (!CM(IsFrontRadarNormal)()) {
        // 雷达问题也不输出quit文言
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 12);
        MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 0. Quit by 2V1R fail!");
    } else if (!CM(IsExecutorECUOK)(FunctionMode::CP, true) || !CM(IsIPDStatusOK)() ||
               !CM(IsIMUStatusOK)() || !CM(IsHODStatusOK)()) {
        // 原C类异常(pilot/hnp)、IMU故障、HOD故障报警
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({100, MSG_PRIOR.at(100)});
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 0);
        MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 0. Quit by Error B/C!");
    } else if (!CM(IsAEBActive)()) {
        // 四门两盖打开、安全带打开、EPB拉起，MRC完成、ESP激活、掉头失败、ESP关闭、压线、变道失败、侧向加速度大、车速超过130
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 11);
        MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 11.");
    }                     
}

void OvrdStateMPilot::SetStandbyTargetState(bool is_resume) {
    if (!is_resume) {
        if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_ACCSTANDBY)) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_ACCACTIVE));
        } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_CPSTANDBY)) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_CPACTIVE));
        } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HNPSTANDBY)) {
            if (CM(IsEnterHdmapHnpSatisfied)()) {
                MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
            } else if (CM(IsEnterDdldHnpSatisfied)()) {
                MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE));
            } else {
                MFF_LOG_ERROR("Set hnp target state failed!")
                TriggerEvent(MFF_MCORE::EVT_MPilotQuitRequest);
            }
        } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_UNPSTANDBY)) {
            if (CM(IsEnterHdmapUnpSatisfied)()) {
                MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE));
            } else if (CM(IsEnterDdldUnpSatisfied)()) {
                MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE));
            } else {
                MFF_LOG_ERROR("Set unp target state failed!")
                TriggerEvent(MFF_MCORE::EVT_MPilotQuitRequest);
            }
        }
    } else {
        if (CM(IsEnterHdmapUnpSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE));
        } else if (CM(IsEnterDdldUnpSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE));
        } else if (CM(IsEnterHdmapHnpSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
        } else if (CM(IsEnterDdldHnpSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE));
        } else if (CM(IsEnterCpSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_CPACTIVE));
        } else if (CM(IsEnterAccSatisfied)()) {
            MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_ACCACTIVE));
        } else {
            MFF_LOG_ERROR("Set unp target state failed!")
            TriggerEvent(MFF_MCORE::EVT_MPilotQuitRequest);
        }
    }
}

void OvrdStateMPilot::SetCruiseDisAndSpeedToCan() {
    if (MREG_VAL_GET(current_state) != MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MPILOTNA) &&
        MREG_VAL_GET(current_state) != MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_FORBIDDEN) &&
        MREG_VAL_GET(current_state) != MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MRM)) {
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
                        MREG_VAL_GET(cruise_time_distance) + 1);
    }
    if (CM(IsCurrentInActiveState)()) {
        auto& cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
        auto& cruise_speed = MREG_VAL_GET(target_speed_last);
        SendCruiseSpeedAndTimeDistance(cruise_speed, cruise_time_distance);
        MFF_LOG_INFO("DisPressReleased in Active State, send speed and time distance to planning!");
    }
}

void OvrdStateMPilot::CalculateCruiseTimeDistance(bool Increase) {
    mff::ep33l::main::CalculateCruiseTimeDistance(Increase);
}

void OvrdStateMPilot::SetHMIDisplayInMPilot() {
    // RCW Status
    if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->RCWSelSw == 2 || !CM(IsBackCameraNormal)()) {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, RCWSelSwRpt, 0);
    } else if (MREG_VALMEM_GET(cp_apa_planning_info, rcw_is_triggered)) {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, RCWSelSwRpt, 2);
    } else {
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, RCWSelSwRpt, 1);
    }
}
void OvrdStateMPilot::SetFucScope() {
    uint8_t func_scope = 0;
    if (!CM(IsCurrentInActiveState)() && CM(IsBackSlide)()) {
        func_scope = 0;
    } else {
        if (CM(IsUNPReady)((bool)CM(IsCurrentInUNPActiveState)())) {
            func_scope |= 0x10;
        }
        if (CM(IsHNPReady)((bool)CM(IsCurrentInHNPActiveState)())) {         // hack for unp
            func_scope |= 0x08;
        }
        if (CM(IsPilotReady)((bool)CM(IsCurrentInPilotActiveState)())) {
            func_scope |= 0x02;
        }
        if (CM(IsACCReady)((bool)CM(IsCurrentInACCActiveState)())) {
            func_scope |= 0x01;
        }
    }
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, FucScopeRpt, func_scope);
}

// StateMPilot& StateMPilot::instance() {
//     static StateMPilot instance{"StateMPilot"};
//     return instance;
// }

void OvrdStateMPilot::SetCurrentFuncLevel() {
    MREG_VAL_SET(current_func_level,
                 MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt));
}

CmResult OvrdStateMPilot::IsHNPAutoLaneChangeInhibit() {
    static bool hnp_active = false;
    static mff::utils::Duration hnp_active_start_timestamp_ns = mff::utils::ns(0);
    if (!hnp_active && CM(IsCurrentInHNPActiveState)()) {
        hnp_active_start_timestamp_ns = MREG_VAL_GET(current_timestamp);
        hnp_active = true;
    }
    //退出hnp解除抑制所有变道,暂时不考虑CP场景
    if (hnp_active && !CM(IsCurrentInHNPActiveState)()) {
        hnp_active = false;
        return false;
    }
    //进入hnp抑制导航变道和主动变道
    if ((MREG_VAL_GET(current_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MPILOTPREACTIVE) &&
         MREG_VAL_GET(target_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE)) ||
        (CM(IsCurrentInHNPActiveState)() &&
         MREG_VAL_GET(current_timestamp) - hnp_active_start_timestamp_ns <=
             CFG_GET(pilot.inhibit_auto_lane_change_duration))) {
        return true;
    }

    // 取消变道后抑制
    if (MREG_VAL_GET(current_timestamp) - mff::utils::ms(MREG_VAL_GET(last_lanechange_cancel_time_ms)) <=
        CFG_GET(pilot.inhibit_auto_lane_change_duration)) {
        return true;
    }
    // 连续两次取消变道后长时间抑制
    if (MREG_VAL_GET(current_timestamp) -
            mff::utils::ms(MREG_VAL_GET(last_lanechange_double_cancellation_time_ms)) <=
        CFG_GET(pilot.inhibit_auto_lane_change_after_double_cancellation_duration)) {
        return true;
    }
    // 雨刮&大灯抑制自主变道，正在变道中(processing)时不抑制
    const auto &info = MREG_VAL_GET(hnp_planning_info);
    if (CM(IsAtRainyNight)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsCurrentInHNPActiveState)()) {
        return true;
    }
    // ODD终点前抑制自主变道
    if(CM(IsLanechangeInhibitedByOddDestination)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsCurrentInHNPActiveState)()){
        return true;
    }

    if(CM(IsLanechangeInhibitedByOddWithinDistance)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsCurrentInHNPActiveState)()){
        return true;
    }
    // image failsafe抑制自主变道, 正在变道中(processing)时不抑制
    if (!CM(Is6V5RSensorSetFullyOK)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsCurrentInHNPActiveState)()) {
        return true;
    }
    //md 抑制自主变道
    if(hnp_active && !CM(IsMDCanEnterAlcHnp)()){
        return true;
    }

    return false;
}

bool OvrdStateMPilot::IsUNPOvertakingLaneChangeInhibit() {
    static bool unp_active = false;
    if (!unp_active && CM(IsCurrentInUNPActiveState)()) {
        unp_active = true;
    }
    const auto &info = MREG_VAL_GET(unp_planning_info);
    // ODD终点前抑制超车变道和避让汇流区变道
    if(CM(IsOverTakingLanechangeInhibitedByOddWithinDistance)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING
        && CM(IsUNPDrivingOnHighway)()){
        return true;
    }
     //退出unp解除抑制所有变道,暂时不考虑CP场景
    if (unp_active && !CM(IsCurrentInUNPActiveState)()) {
        unp_active = false;
        return false;
    }
    return false;
}

CmResult OvrdStateMPilot::IsHNPNaviLaneChangeInhibit() {
    static bool hnp_active = false;
    static mff::utils::Duration hnp_active_start_timestamp_ns = mff::utils::ns(0);
    if (!hnp_active && CM(IsCurrentInHNPActiveState)()) {
        hnp_active_start_timestamp_ns = MREG_VAL_GET(current_timestamp);
        hnp_active = true;
    }
    //退出hnp解除抑制所有变道,暂时不考虑CP场景
    if (hnp_active && !CM(IsCurrentInHNPActiveState)()) {
        hnp_active = false;
        return false;
    }
    //进入hnp抑制导航变道和主动变道
    if ((MREG_VAL_GET(current_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MPILOTPREACTIVE) &&
         MREG_VAL_GET(target_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE)) ||
        (CM(IsCurrentInHNPActiveState)() &&
         MREG_VAL_GET(current_timestamp) - hnp_active_start_timestamp_ns <=
             CFG_GET(pilot.inhibit_navi_lane_change_duration))) {
        return true;
    }

    // 取消变道后抑制
    if (MREG_VAL_GET(current_timestamp) - mff::utils::ms(MREG_VAL_GET(last_lanechange_cancel_time_ms)) <=
        CFG_GET(pilot.inhibit_navi_lane_change_duration)) {
        return true;
    }
    //md 抑制导航变道
    if(hnp_active && !CM(IsMDCanEnterNlcHnp)()){
        return true;
    }
    return false;
}
CmResult OvrdStateMPilot::IsUNPAutoLaneChangeInhibit() {
    static bool unp_active = false;
    static uint64_t unp_active_start_timestamp_ns = 0;
    const int32_t inhibit_distance_threshold =
        static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_level_1_warning_distance_m) + MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m));
    if (!unp_active && CM(IsCurrentInUNPActiveState)()) {
        unp_active_start_timestamp_ns = MREG_VAL_GET(current_timestamp_ns);
        unp_active = true;
    }
    //进入unp抑制主动变道3s
    if ((MREG_VAL_GET(current_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MPILOTPREACTIVE) &&
         MREG_VAL_GET(target_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_UNPACTIVE)) ||
        (CM(IsCurrentInUNPActiveState)() &&
         MREG_VAL_GET(current_timestamp_ns) - unp_active_start_timestamp_ns <=
             MREG_VALMEM_GET(mff_config, pilot.unp.inhibit_active_auto_lane_change_duration_sec) *
                 SEC_TO_NS)) {
        return true;
    }

    if (NOW_MUNIT < MREG_VALMEM_GET(double_confirm, first_cancel_auto_lane_change_duration) +
                MREG_VALMEM_GET(mff_config, pilot.inhibit_auto_lane_change_duration)) {
        return true;
    }

    if (NOW_MUNIT < MREG_VALMEM_GET(double_confirm, second_cancel_auto_lane_change_duration) +
                MREG_VALMEM_GET(mff_config, pilot.inhibit_auto_lane_change_after_double_cancellation_duration)) {
        return true;
    }

    if((MREG_VAL_GET(ddld_unp_odd_distance_m) <=  inhibit_distance_threshold && CM(IsCurrentInDDLDUNPActiveState)() && CM(IsUNPDrivingOnUrban)()) || 
       (MREG_VAL_GET(hdmap_unp_odd_distance_m) <=  inhibit_distance_threshold && CM(IsCurrentInHDMAPUNPActiveState)() && CM(IsUNPDrivingOnUrban)())){
        return true;
    }

    // 雨刮&大灯抑制自主变道，正在变道中(processing)时不抑制
    const auto &info = MREG_VAL_GET(unp_planning_info);
    if (CM(IsAtRainyNight)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsUNPDrivingOnHighway)()) {
        return true;
    }

    // ODD终点前抑制自主变道
    if(CM(IsLanechangeInhibitedByOddDestination)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsUNPDrivingOnHighway)()){
        return true;
    }
    if(CM(IsLanechangeInhibitedByOddWithinDistance)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsUNPDrivingOnHighway)()){
        return true;
    }

    // image failsafe抑制自主变道, 正在变道中(processing)时不抑制
    if (!CM(Is6V5RSensorSetFullyOK)() && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && CM(IsUNPDrivingOnHighway)()) {
        return true;
    }

    // 胎压问题 抑制变道
    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){

        return true;
    }

    //退出unp解除抑制所有变道,暂时不考虑CP场景
    if (unp_active && !CM(IsCurrentInUNPActiveState)()) {
        unp_active = false;
        return false;
    }
    return false;
}

CmResult OvrdStateMPilot::IsUNPNaviLaneChangeInhibit() {
    static bool unp_active = false;
    static uint64_t unp_active_start_timestamp_ns = 0;
    if (!unp_active && CM(IsCurrentInUNPActiveState)()) {
        unp_active_start_timestamp_ns = MREG_VAL_GET(current_timestamp_ns);
        unp_active = true;
    }
    //进入unp抑制导航变道3s
    if ((MREG_VAL_GET(current_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MPILOTPREACTIVE) &&
         MREG_VAL_GET(target_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_UNPACTIVE)) ||
        (CM(IsCurrentInUNPActiveState)() &&
         MREG_VAL_GET(current_timestamp_ns) - unp_active_start_timestamp_ns <=
             MREG_VALMEM_GET(mff_config, pilot.unp.inhibit_active_navi_lane_change_duration_sec) *
                 SEC_TO_NS)) {
        return true;
    }

    if (MREG_VAL_GET(current_timestamp_ms) < MREG_VALMEM_GET(double_confirm, inhibit_navi_lane_change_timestamp_ms)+
                MREG_VALMEM_GET(mff_config, pilot.unp.inhibit_navi_lane_change_duration_sec) * SEC_TO_MS) {
        return true;
    }

    // 胎压问题 抑制变道
    if(MREG_VAL_GET(debounce_strategy_manager)["TPMS_Warning_Delay"]){
        return true;
    }

    //退出unp解除抑制所有变道,暂时不考虑CP场景
    if (unp_active && !CM(IsCurrentInUNPActiveState)()) {
        unp_active = false;
        return false;
    }

    return false;
}

void OvrdStateMPilot::ActionPreactiveToStandby(SMEventPtrT event, SMTransPtrT trans){
    SetInfoForCFDI("CPActivateErrorByM");
    EnableAutoDrive(false);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 11);
    MFF_LOG_INFO("AIPiloTIntervQuit_HMI: 11.");
}

void OvrdStateMPilot::ActionACCToCP(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_CPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    ResetACCAutoToCPTimer();
}

void OvrdStateMPilot::ActionACCToHNP(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    ResetACCAutoToCPTimer();
}

void OvrdStateMPilot::ActionACCToUNP(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_UNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    ResetACCAutoToCPTimer();
}

void OvrdStateMPilot::ActionHNPToStandby(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(is_safetymodule_active, static_cast<bool>(CM(IsSpeedOverSetSpeed)()));
    EnableAutoDrive(false);
    SendImFilterInfo("NOAToOFF");
    MREG_VAL_SET(brake_quit, MREG_VALMEM_GET(vehicleservice_info, brake) != 0);
    SetMPilotQuitReason();
}
void OvrdStateMPilot::ActionUNPToStandby(SMEventPtrT event, SMTransPtrT trans){
    EnableAutoDrive(false);
    SendImFilterInfo("NPToOFF");
    MREG_VAL_SET(brake_quit, MREG_VALMEM_GET(vehicleservice_info, brake) != 0);
    SetMPilotQuitReason();
    MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,planning_control.pla_con_ap_confidence_struct.APConfidenceInfoStruct_.APConfiRat,0);
}

void OvrdStateMPilot::ActionCPToStandby(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(is_safetymodule_active, static_cast<bool>(CM(IsSpeedOverSetSpeed)()));
    SetInfoForCFDI("CPToOFF");
    SendImFilterInfo("CPToOFF");
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, MREG_VALMEM_GET(vehicleservice_info, brake) != 0);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionACCToStandby(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(is_safetymodule_active, static_cast<bool>(CM(IsSpeedOverSetSpeed)()));
    SetInfoForCFDI("ACCToOFF");
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, MREG_VALMEM_GET(vehicleservice_info, brake) != 0);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionQuitRequest(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("ActiveToOFF");
    SendImFilterInfo("ActiveToOFF");
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, false);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionBrakeOverride(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("ActiveToOFF");
    SendImFilterInfo("ActiveToOFF");
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, true);
    SetMPilotQuitReason();
}
// bool StateMPilot::IsInteractiveLaneChangeInhibit() { return false; }

void OvrdStateMPilot::AbnormalDownGradeDecSpeed(SMEventPtrT event, SMTransPtrT trans){
    const auto src = trans->src_get();
    if(!(event != nullptr && event->id() == MFF_MCORE::EVT_SteeringOverride) &&
       !(event != nullptr && event->id() == EVT_MPilotDownToAccRequest) &&
       !(src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE && CM(IsDdldUnpMapOddNeedQuit)()) && 
       !(src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE && CM(IsHdmapUnpMapOddNeedQuit)()) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE) && CM(IsMapOddNeedQuit)()) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE) && CM(IsHMOActiveDuringInteraction)()) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE) && !CM(IsHNPSwitchOn)()) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE) && !CM(IsUNPSwitchOn)()) &&
       !(CM(IsPilotRetainCrossingLane)() && CM(IsInHMOMode)())      
       ){
            MREG_VAL_GET(downgrade_dec_cruise_speed_flag) = true;
            MREG_VAL_GET(downgrade_dec_cruise_speed_timestamp_ns) = MREG_VAL_GET(current_timestamp_ns);
            MFF_LOG_INFO("%s trigger, inhibit 5s cp/acc auto upgrade!", __FUNCTION__);
       }

    if(src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE && CM(IsDdldHnpRetainLaneChangePointMissed)()){
        MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag) = true;
        MFF_LOG_INFO("%s trigger, ddld_hnp_lane_change_missed_inhibit_flag is true!", __FUNCTION__);
        MREG_VAL_SET(lane_change_missed_flag, false); // 重置掉HNP 错过最晚换道点降级
    }
    
    if(src != nullptr && src->name_get() == MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE && (CM(IsUNPRetainLaneChangePointMissed)() || CM(IsDdldHnpRetainLaneChangePointMissed)())){
        MREG_VAL_GET(ddld_unp_lane_change_missed_inhibit_flag) = true;
        MFF_LOG_INFO("%s trigger, ddld_unp_lane_change_missed_inhibit_flag is true!", __FUNCTION__);
    }
    if(!(event != nullptr && event->id() == EVT_MPilotDownToAccRequest) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE) && !CM(IsHNPSwitchOn)()) &&
       !(src != nullptr && (src->name_get() == MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE || src->name_get() == MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE) && !CM(IsUNPSwitchOn)())
       ) {
            MREG_VAL_GET(abnormal_downgrade_acc_flag) = true;
            MFF_LOG_INFO("%s trigger, NP normal down grade acc!", __FUNCTION__);
    }
}

void OvrdStateMPilot::ActionUNPToACC(SMEventPtrT event, SMTransPtrT trans){
    if(CM(IsInHMOMode)()){
        MREG_VALMEM_GET(abnormal_downgrade_warning, warning_msg_start_timestamp_ms) = MREG_VAL_GET(current_timestamp_ms);
    }
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    if (MREG_VALMEM_GET(vehicleservice_info, steering) != 0) {
        SetACCAutoToCPTimer();
    }
    if (CM(IsHODErrorNeedQuitToACC)()){
        MREG_VALMEM_SET(accautotocp, enable_accautotocp, false);
        MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = false;
        MFF_LOG_WARN("Acc auto upgrade is inhibited by HOD Error!");
    }
    MREG_VAL_SET(unp_quit_timer, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_SET(handoff_warning_flag,false);
    SendImFilterInfo("NPToACC");
    // 非预期降级减速
    AbnormalDownGradeDecSpeed(event, trans);


    MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                0);
}

void OvrdStateMPilot::ActionUNPToCP(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_CPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    MREG_VAL_SET(unp_quit_timer, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_SET(handoff_warning_flag,false);
    SendImFilterInfo("NPToCP");
    // 非预期降级减速
    AbnormalDownGradeDecSpeed(event, trans);

    MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                0);
    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({248, MSG_PRIOR.at(248)});
    MFF_LOG_INFO("NPToCP Msg :Send msg248");
}

void OvrdStateMPilot::ActionHNPToACC(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_ACCACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    if (MREG_VALMEM_GET(vehicleservice_info, steering) != 0) {
        SetACCAutoToCPTimer();
    }
    if (CM(IsHODErrorNeedQuitToACC)()){
        MREG_VALMEM_SET(accautotocp, enable_accautotocp, false);
        MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = false;
        MFF_LOG_WARN("Acc auto upgrade is inhibited by HOD Error!");
    }
    SendImFilterInfo("NOAToACC");
    // 非预期降级减速
    AbnormalDownGradeDecSpeed(event, trans);

}

void OvrdStateMPilot::ActionHNPToCP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_SET(target_state, MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_STATECP));
    SendImFilterInfo("NOAToCP");
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
    MREG_VALMEM_SET(pilot_warning_report, up_down_warning,
        MFF_MCORE::PilotWarningReport::UpDownWarning::HNP_TO_CP);

    // // for /mff/info/v2
    // SetHnpDowngradeToCpTriggeredReason(event, trans);
    // 非预期降级减速
    AbnormalDownGradeDecSpeed(event, trans);

    // 红绿灯failsafe降级减速抑制升级
    if(CM(IsHNPDiagFaultCauseDegration)() && MREG_VAL_GET(hnp_planning_info).fault_diagnosis_info.fault_type == 12){
        MREG_VAL_GET(hnp_failsafe_downgrade_inhibit_flag) = true;
        MREG_VAL_GET(hnp_failsafe_downgrade_inhibit_odo) = MREG_VAL_GET(pose_info).current_odometry;
        MFF_LOG_INFO("[HNP Downgrade]hnp failsafe downgrade inhibit trigger, inhibit 500m cp/acc auto upgrade!");
    }
}

void OvrdStateMPilot::ActionCollisionHappened(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("ActiveToOFF");
    SendImFilterInfo("ActiveToOFF");
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, false);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionNanOverTimes(SMEventPtrT event, SMTransPtrT trans) {
    SetInfoForCFDI("ActiveToOFF", 31);
    SendImFilterInfo("ActiveToOFF",31);
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, false);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionCPToForbidden(SMEventPtrT event, SMTransPtrT trans){
    SetInfoForCFDI("CPToOFF");
    SendImFilterInfo("CPToOFF");   
    MFF_MCORE::StateMPilot::ActionCPToForbidden(event, trans);
}

void OvrdStateMPilot::ActionUNPToForbidden(SMEventPtrT event, SMTransPtrT trans) {
    EnableAutoDrive(false);
    MREG_VAL_SET(brake_quit, false);
    SetMPilotQuitReason();
}

void OvrdStateMPilot::ActionMrmToForbidden(SMEventPtrT event, SMTransPtrT trans){
    MFF_MCORE::StateMPilot::ActionMrmToForbidden(event,trans);
}

void OvrdStateMPilot::ActionUNPToHDMAPHNP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({178, MSG_PRIOR.at(178)});
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
}

void OvrdStateMPilot::ActionUNPToDDLDHNP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({178, MSG_PRIOR.at(178)});
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
}

void OvrdStateMPilot::ActionHNPToHDMAPUNP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
}

void OvrdStateMPilot::ActionHNPToDDLDUNP(SMEventPtrT event, SMTransPtrT trans) {
    MREG_VAL_SET(target_state, substate_get(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE));
    GET_SUB_STATE_PTR(NAME_STATE_MPILOTPREACTIVE)->StartActivation();
}

void OvrdStateMPilot::ActionPreactiveToCPActive() {
    /*
    if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_HNPACTIVE)) {
        // auto& info_function_downgrade = INFO_FUNC_GET(pilot, hnp, hdmap, function_downgrade);
        // info_function_downgrade.TriggeredSucceeded();
        MREG_VAL_GET(info_hdmap_hnp_downgrade_result)->SetTgtFunc(INFO_CP);
        info_function_downgrade.AddTriggeredResultData(MREG_VAL_GET(info_hdmap_hnp_downgrade_result));
    } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_HNPACTIVE)) {
        // auto& info_function_downgrade = INFO_FUNC_GET(pilot, hnp, ddld, function_downgrade);
        // info_function_downgrade.TriggeredSucceeded();
        MREG_VAL_GET(info_ddld_hnp_downgrade_result)->SetTgtFunc(INFO_CP);
        info_function_downgrade.AddTriggeredResultData(MREG_VAL_GET(info_ddld_hnp_downgrade_result));
    } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_HDMAP_UNPACTIVE)) {
        // auto& info_function_downgrade = INFO_FUNC_GET(pilot, unp, hdmap, function_downgrade);
        // info_function_downgrade.TriggeredSucceeded();
        MREG_VAL_GET(info_hdmap_unp_downgrade_result)->SetTgtFunc(INFO_CP);
        info_function_downgrade.AddTriggeredResultData(MREG_VAL_GET(info_hdmap_unp_downgrade_result));
    } else if (MREG_VAL_GET(previous_state) == MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_DDLD_UNPACTIVE)) {
        // auto& info_function_downgrade = INFO_FUNC_GET(pilot, unp, ddld, function_downgrade);
        // info_function_downgrade.TriggeredSucceeded();
        MREG_VAL_GET(info_ddld_unp_downgrade_result)->SetTgtFunc(INFO_CP);
        info_function_downgrade.AddTriggeredResultData(MREG_VAL_GET(info_ddld_unp_downgrade_result));
    }
        */
}
}  // namespace main
}  // namespace ep33l
}  // namespace mff