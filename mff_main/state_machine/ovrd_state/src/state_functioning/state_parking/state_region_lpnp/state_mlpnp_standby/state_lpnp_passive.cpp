#include "core_mlog_macro.h"
#include "ovrd_state/state_lpnp_passive.h"
#include "core_common_api.h"

#include <iomanip>

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateLPNPPassive::Init(){
    MFF_MCORE::StateLPNPPassive::Init();
}


void OvrdStateLPNPPassive::on_enter() {
    MFF_MCORE::StateLPNPPassive::on_enter();
    MREG_VALMEM_GET(lpnp_report, has_finished_actionenterlpnp) = false;
    MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) = LPNP_SilentMappingPhase::NONE;
    MREG_VALMEM_GET(lpnp_report, mapping_max_floor_number) = -1000.0;
    MREG_VALMEM_GET(lpnp_report, mapping_min_floor_number) = 1000.0;
    MREG_VALMEM_GET(lpnp_report, recommend_mapping_card_enable) = true; 
}

void OvrdStateLPNPPassive::on_exit() {
    MFF_MCORE::StateLPNPPassive::on_exit();
}

CmResult OvrdStateLPNPPassive::ConditionEnterLPNP(SMEventPtrT event, SMTransPtrT trans){
    if(MREG_VALMEM_GET(mff_config, lpnp_enable) && (MFF_MCORE::StateLPNPPassive::ConditionEnterLPNP(event, trans))){
        return true;
    }else{
        return false;
    }

}

void OvrdStateLPNPPassive::ActionEnterLPNP(SMEventPtrT event, SMTransPtrT trans){
    MREG_VAL_GET(parking_lot_judge_widget).set_in_parking_lot_status(true);
    MREG_VALMEM_GET(lpnp_report, write_lpnpdefault_config) = false;
    TriggerEvent("WriteLPNPColdStart");
    MFF_MCORE::StateLPNPPassive::ActionEnterLPNP(event, trans);
}

void OvrdStateLPNPPassive::ActionEnterLpnpStandby() {
    MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) = LPNP_SilentMappingPhase::QUERYING;
    bool enter_lpnp_flag = MREG_VALMEM_GET(lpnp_data, default_enter_lpnp);//防止状态机跳转后default_enter_lpnp被置false导致后续逻辑无法执行
    MFF_MCORE::StateLPNPPassive::ActionEnterLpnpStandby();
    
    const auto &parking_lot_lists = MREG_VAL_GET(parking_lot_lists);
    const auto &nearest_parking_lot_id = MREG_VAL_GET(lpnp_parking_lot_id);
    for (size_t i = 0; i < parking_lot_lists.size(); ++i) {
        if (nearest_parking_lot_id == parking_lot_lists[i].id) {
            MREG_VAL_GET(nearest_parking_lot) = parking_lot_lists[i];
            if (parking_lot_lists[i].dist >  MREG_VAL_GET(mff_config).parking.lpnp_query_parking_lot_distance_m) break;
            //修改为非明确的泊入算路请求都认为是泊出算路
            MREG_VAL_GET(lpnp_map_parking_space_code) = INT32_MAX;
        }
    }

    if ((MREG_VALMEM_GET(parking_report, parking_lot_type) ==
        MFF_MCORE::ParkingLotType::LPNP) ||
        (MREG_VALMEM_GET(parking_report, parking_lot_type) ==
        MFF_MCORE::ParkingLotType::NONE)) {
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).silent_map_start_timestamp_ns = NOW_NS;
            MFF_LOG_INFO("Silent Mapping has started.");
            MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) = LPNP_SilentMappingPhase::SILENT_MAPPING;
    }
    if ((MREG_VALMEM_GET(parking_report, parking_lot_type) ==
        MFF_MCORE::ParkingLotType::LPNP) ||
        (MREG_VALMEM_GET(parking_report, parking_lot_type) ==
        MFF_MCORE::ParkingLotType::PNP)) {
        GetMapCoordinateTransformation(MREG_VAL_GET(nearest_parking_lot));
        {
            SM_LOCKGUARD();
            SendICMMapProviderHMI(MREG_VAL_GET(nearest_parking_lot));
        }
    }
    if (enter_lpnp_flag) {
        uint32_t cmd_id{0};
        {
            // send map to parking location when code start
            SM_LOCKGUARD();
            enter_lpnp_flag = false;
            MREG_VAL_GET(lpnp_map_parking_space_code) = INT32_MAX; 
            cmd_id = SendPNPRoutingRequest(INT32_MAX);
            MFF_LOG_IF(ERROR, 0 == cmd_id, "%s: send request to map_provider fail", __FUNCTION__);
        }
    }
    MREG_VALMEM_GET(lpnp_report, has_finished_actionenterlpnp) = true;
    MREG_VALMEM_GET(lpnp_report, mapping_max_floor_number) = -1000.0;
    MREG_VALMEM_GET(lpnp_report, mapping_min_floor_number) = 1000.0;   
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff