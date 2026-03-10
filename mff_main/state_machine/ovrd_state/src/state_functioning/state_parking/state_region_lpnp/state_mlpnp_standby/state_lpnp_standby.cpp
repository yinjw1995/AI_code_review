#include "core_mlog_macro.h"
#include "ovrd_state/state_lpnp_standby.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateLPNPStandby::Init(){
    MFF_MCORE::StateLPNPStandby::Init();
    actor_cond_add(100, "Routine_Task", SMCOND_TRUE, BUILD_ACTION(OvrdStateLPNPStandby::RoutineTask();));

    actor_cond_add(100, "SendMapproviderParkingOutRequest", SMCOND_TRUE, BUILD_ACTION(SendMapproviderRequest()));

    actor_cond_add(100, "RequestAvailableParkingoutDirection", 
                    BUILD_CONDITION(ConditionQueryAvailableParkoutDirection()), 
                    BUILD_ACTION(ActionQueryAvailableParkoutDirection();));

    actor_cond_add(100, "ResetRequestAvailableParkingoutDirection", 
                    BUILD_CONDITION(ConditionResetQueryAvailableParkoutDirection()), 
                    BUILD_ACTION(MREG_VAL_GET(apa_status) = pre_apa_status;
                                SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
                                 MFF_LOG_INFO("[Pre_LPNP_OUT]: reset apa status:%s", MREG_VAL_GET(apa_status).c_str());
                                 queried_parkingout_direction_phase = 5;));

    actor_cond_add(100, "reload_map", 
                BUILD_CONDITION(CM(IsUnderGround)() && !CM(IsCurParkingLotHasMap)() && CM(IsLPNPLocalizationValid)()), 
                BUILD_ACTION(ActionReloadMapFromLocalization();));
}

void OvrdStateLPNPStandby::on_enter() {
    MFF_MCORE::StateLPNPStandby::on_enter();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).lpnp_standby_start_timestamp_ns = NOW_NS;
    MREG_VALMEM_GET(lpnp_report, sent_parking_out_request) = false;
    MREG_VALMEM_GET(lpnp_report, is_target_parking_space) = false;
}

void OvrdStateLPNPStandby::on_exit() {
    MFF_MCORE::StateLPNPStandby::on_exit();
    MREG_VALMEM_GET(lpnp_report, recommend_mapping_card_enable) = false;
    if(queried_parkingout_direction_phase > 0){
        queried_parkingout_direction_phase = 0;
        MREG_VAL_GET(apa_status) = pre_apa_status;
        SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        MFF_LOG_INFO("exit lpnpstandby , reset apa status:%s",MREG_VAL_GET(apa_status).c_str());
    }
}

void OvrdStateLPNPStandby::ActionShutdownSave(){
    if (CM(IsLpnpLocalizationValid)() && CM(IsGearParkApplied)() && CM(IsEPBApplied)() && CM(IsAPAParkingOutAvailable)() &&
        MREG_VAL_GET(pose_info).current_odometry > 
        MREG_VALMEM_GET(mff_config, parking).max_lpnp_default_enter_odometry) {
        if (!MREG_VALMEM_GET(lpnp_data, default_enter_lpnp)) {
            MFF_MCORE::SendParkingInitRequestToLocalization(maf_system_manager::ModuleControlCmdEnum::RESUME,
                                                 MFF_MCORE::LocalizationInitSubCommand::SHUTDOWN_SAVING);
            MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) = true;
            TriggerEvent("WriteLPNPColdStart");
            MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, true);
            MFF_LOG_INFO("Record default_enter_lpnp ON");
        }
    } else {
        if (MREG_VALMEM_GET(lpnp_data, default_enter_lpnp)) {
            MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) = false;
            TriggerEvent("WriteLPNPColdStart");
            MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
            MFF_LOG_INFO("Record default_enter_lpnp OFF");
        }
    }
}


void OvrdStateLPNPStandby::RoutineTask(){
    if(CM(IsInSilentParking)() && CM(IsUnderGround)() && !CM(GetMapofParkingLot)() && CM(IsLPNPMappingCanBeActivated)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_8A_RESERVED));
            MFF_LOG_INFO("lpnpstandby,warning:0x8A.Can start mapping");
    }else{
        if(MREG_VALMEM_GET(apa_report, ai_parking_warning) == static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_8A_RESERVED)){
            MREG_VALMEM_SET(apa_report, ai_parking_warning,
                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
        }
    }
}

void OvrdStateLPNPStandby::SendMapproviderRequest(){
    if (CM(IsInSilentAvailableParkoutDirection)() && CM(IsLPNPLocalizationValid)() && CM(IsGearParkApplied)() && CM(IsCarInParkingSpace)()){
        if (!MREG_VALMEM_GET(lpnp_report, sent_parking_out_request)) {
            uint32_t seq = 0;
            seq = SendPNPRoutingRequest(INT32_MAX);
            MFF_LOG_IF(ERROR, 0 == seq, "[MFF] => send request to planning fail");
            MREG_VALMEM_GET(lpnp_report, sent_parking_out_request) = true;
            MFF_LOG_INFO("Send mapprovider parkingout request.");
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).sendparkingout_timestamp_ns = NOW_NS;
            MREG_VALMEM_GET(lpnp_report, available_park_out_direction) = 0;
            queried_parkingout_direction_phase = 1;
        }
    } else {
        if (MREG_VALMEM_GET(lpnp_report, sent_parking_out_request)) {
            MREG_VALMEM_GET(lpnp_report, sent_parking_out_request) = false;
            MFF_LOG_INFO("cancel Send mapprovider parkingout request.");
        }
    }
}

bool OvrdStateLPNPStandby::ConditionResetQueryAvailableParkoutDirection(){
    auto result = (queried_parkingout_direction_phase > 0) && (queried_parkingout_direction_phase < 5) &&
                  ((NOW_NS > MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).sendparkingout_timestamp_ns + 3.0 * SEC_TO_NS) ||
                  !CM(IsInSilentAvailableParkoutDirection)() || !CM(IsCurrentInAPAStandby)());
    
    return static_cast<bool>(result);
}

bool OvrdStateLPNPStandby::ConditionQueryAvailableParkoutDirection(){
    auto result = (NOW_NS < MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).sendparkingout_timestamp_ns + 3.0 * SEC_TO_NS) &&
                  CM(IsInSilentAvailableParkoutDirection)() && CM(IsCurrentInAPAStandby)();

    return static_cast<bool>(result);
}

void OvrdStateLPNPStandby::ActionQueryAvailableParkoutDirection(){
    if(MREG_VALMEM_GET(mff_config, recommend_parkout_direction_switch))
    {
        MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) = MREG_VALMEM_GET(pnp_planning_info,recommend_park_out_direction);
    }
    if(queried_parkingout_direction_phase == 1){
        MREG_VALMEM_SET(seq_searchingout, parking_request_seq, 0);
        MREG_VALMEM_SET(seq_searchingout, fusion_request_seq, 0);
        MREG_VALMEM_SET(seq_searchingout, is_parking_request_ok, false);
        MREG_VALMEM_SET(seq_searchingout, is_fusion_request_ok, false);
        MREG_VALMEM_SET(seq_searchingout, retry_count, 0);
        MREG_VALMEM_SET(seq_searchingout, last_send_time, 0);
    }
    static int retry_count = 0;
    uint64_t &last_send_time = MREG_VALMEM_GET(seq_searchingout, last_send_time);
    auto config_interval_ms = static_cast<uint64_t>(CFG_GET(parking.max_apa_searching_out_send_to_planing_repeat_interval_ms));
    auto& is_fusion_request_ok = MREG_VALMEM_GET(seq_searchingout, is_fusion_request_ok);
    if (ENABLE(parking.mff_fusion_request)) {
        if (!is_fusion_request_ok) {
            is_fusion_request_ok = CM(IsCommandExecutedOKWithoutWaiting)(
                MREG_VALMEM_GET(seq_searchingout, fusion_request_seq));
             // 立刻执行planning请求
            if (is_fusion_request_ok) {
                MREG_VALMEM_SET(seq_searchingout, last_send_time, 0);
            }
        }
    } else {
        is_fusion_request_ok = true;
    }
    if (!is_fusion_request_ok) {
        if (static_cast<uint64_t>(NOW_MS) < last_send_time + config_interval_ms) {
            return; // 重试间隔未到
        }
        uint32_t seq{};
        seq = SendStatusToParkingFusion(
                ParkingFusionRequestStatus::SEARCH_SLOT_OUT);
        MREG_VALMEM_SET(seq_searchingout, fusion_request_seq, seq);
        last_send_time = static_cast<uint64_t>(NOW_MS);
        retry_count++;
        queried_parkingout_direction_phase = 2;
        MFF_LOG_INFO(
            "[Pre_LPNP_OUT] SendStatusToParkingFusion searchingout retry_count:%d, is_fusion_request_ok:%d,%d\n",
            retry_count, MREG_VALMEM_GET(seq_searchingout, fusion_request_seq),
            static_cast<int>(is_fusion_request_ok.result()));
        return;
    }

    // parking request
    auto& is_parking_request_ok = MREG_VALMEM_GET(seq_searchingout, is_parking_request_ok);
    is_parking_request_ok = CM(IsCommandExecutedOKWithoutWaiting)(MREG_VALMEM_GET(seq_searchingout, parking_request_seq));
    if (!is_parking_request_ok && is_fusion_request_ok) {
        if ((static_cast<uint64_t>(NOW_MS) < last_send_time + config_interval_ms) && (queried_parkingout_direction_phase == 3)) {
            return; // 重试间隔未到
        }    
        uint32_t seq{};
        seq = MFF_MCORE::SendParkingRequestToPlanning(
                static_cast<uint32_t>(maf_system_manager::SystemCmdTypeEnum::PLANNING_PARKOUT_STANDBY));
        MREG_VALMEM_SET(seq_searchingout, parking_request_seq, seq);
        last_send_time = static_cast<uint64_t>(NOW_MS);
        queried_parkingout_direction_phase = 3;
        MFF_LOG_INFO("[Pre_LPNP_OUT]:SendParkingRequestToPlanning searchingout retry_count:%d, is_parking_request_ok:%d,%d\n", retry_count,
            MREG_VALMEM_GET(seq_searchingout, parking_request_seq), static_cast<int>(is_parking_request_ok.result()));
    }
    if(is_parking_request_ok){
        retry_count = 0;
        MREG_VALMEM_GET(lpnp_report, available_park_out_direction) = MREG_VALMEM_GET(cp_apa_planning_info, available_park_out_direction);
        MFF_LOG_INFO("[Pre_LPNP_OUT]: QueryAvailableParkoutDirection:[LPNP_OUT] => [Front:1 Left:2 Right:4 PARALLEL_LEFT_OUT:64 PARALLEL_RIGHT_OUT:256] Lpnp_Park_OUT_Direction : %u",
                    MREG_VALMEM_GET(lpnp_report, available_park_out_direction));
        queried_parkingout_direction_phase = 4;
    }
}

void OvrdStateLPNPStandby::ActionReloadMapFromLocalization(){
    MREG_VAL_GET(lpnp_parking_lot_id) = MREG_VAL_GET(current_mla_location).road_lane_id_info.road_id.map_id;
    MFF_LOG_INFO("ActionReloadMapFromLocalization:%d.", MREG_VAL_GET(lpnp_parking_lot_id));
    MREG_VAL_GET(cur_parking_lot_map_num) ++ ;
    const auto& load_parking_lot_id = MREG_VAL_GET(lpnp_parking_lot_id);
    maf_mla_localization::MLAPosGlobal position{};
    std::vector<uint32_t> load_parking_lot_lists{};
    MREG_VAL_GET(lpnp_load_map_seq) = MFF_MCORE::SendRequestToMapProvider(
            maf_system_manager::SystemCmdTypeEnum::
                MAP_PROVIDER_LOAD_PARKING_LOT,
            position, 0, maf_system_manager::ParkingLotTypeEnum::LPNP,
            load_parking_lot_id, load_parking_lot_lists);

    const auto &parking_lot_lists = MREG_VAL_GET(parking_lot_lists);
    for (size_t i = 0; i < parking_lot_lists.size(); ++i) {
        if (load_parking_lot_id == parking_lot_lists[i].id) {
            MREG_VAL_GET(nearest_parking_lot) = parking_lot_lists[i];
            if (maf_system_manager::ParkingLotTypeEnum::LPNP == parking_lot_lists[i].type.type) {
                MFF_LOG_INFO("%s: this parking lot map type is LPNP", __FUNCTION__);
                MREG_VALMEM_SET(parking_report, parking_lot_type, MFF_MCORE::ParkingLotType::LPNP);
            } else if (maf_system_manager::ParkingLotTypeEnum::PNP ==
                       parking_lot_lists[i].type.type) {
                MFF_LOG_INFO("%s: this parking lot map type is PNP", __FUNCTION__);
                MREG_VALMEM_SET(parking_report, parking_lot_type, MFF_MCORE::ParkingLotType::PNP);
            }

            // Registry assignment
            // TODO@cc 待项目上base都升级到v4.2.13后（地图新格式上线版本）后，取消该赋值
            auto& parking_space_code = MREG_VAL_GET(lpnp_map_parking_space_code);
            parking_space_code = parking_lot_lists[i].parking_space_id;

            MFF_LOG_INFO(
                "ActionReloadMapFromLocalization, dist: %.2lf, id: %u, parking_lot_position: (%.10lf, "
                "%.10lf, %.10lf), parking_space_id:%u",
                parking_lot_lists[i].dist, load_parking_lot_id,
                parking_lot_lists[i].position.latitude, parking_lot_lists[i].position.longitude,
                parking_lot_lists[i].position.altitude, parking_space_code);
            break;
        }
    }

    GetMapCoordinateTransformation(MREG_VAL_GET(nearest_parking_lot));
    SendICMMapProviderHMI(MREG_VAL_GET(nearest_parking_lot));
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff
