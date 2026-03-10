#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_active.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingActive::Init() {
    MFF_MCORE::StateCruisingActive::Init();
    actor_cond_add(100, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(RoutineTask();));

    auto pCruisingIn{substate_get(MFF_MCORE::NAME_STATE_CRUISING_IN)};
    auto pCruisingParkingNearby{substate_get(MFF_MCORE::NAME_STATE_CRUISING_PARKING_NEARBY)};
       if(ENABLE(parking, pnp, lpnp_in, cruising, cruising_parking_nearby)) {
        trans_cond_add(pCruisingIn, pCruisingParkingNearby, 1, "CruisingInToCruisingParkingNearby",
            SM_BUILD_COND(&OvrdStateCruisingActive::CondCruisingInToCruisingParkingNearby, this), 
            SM_BUILD_ACTION(&OvrdStateCruisingActive::ActCruisingToCruisingParkingNearby, this));
    }

}

void OvrdStateCruisingActive::on_enter(){
    MFF_MCORE::StateCruisingActive::on_enter();
    MREG_VAL_GET(enter_parking_in_count) = 0;
    MREG_VALMEM_GET(lpnp_report, cruising_total_distance) = MREG_VALMEM_GET(pnp_planning_info, distance_to_destination);
    MFF_LOG_INFO("Whole cruising distance: %f.", MREG_VALMEM_GET(lpnp_report, cruising_total_distance));
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_active_warning_timestamp_ns = NOW_NS;
    pre_cruisingtype = 0;
    pre_lpnp_parking_warning_code = 0; 
}

void OvrdStateCruisingActive::on_exit(){
    MFF_MCORE::StateCruisingActive::on_exit();
    MREG_VAL_GET(enter_parking_in_count) = 0;
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    pre_cruisingtype = 0;
    pre_lpnp_parking_warning_code = 0; 
}


void OvrdStateCruisingActive::RoutineTask() {
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    
    if(!CM(IsAutoDriveReady)()){
        EnableAutoDrive(true);
    }
    if (CM(IsAutoDriveReady)() ||
        ((NOW_NS - MREG_VALMEM_GET(lpnp_report, lpnp_time_counter). cruisingin_start_timestamp_ns)) >
            static_cast<uint64_t>(1 * SEC_TO_NS)) {
        MREG_VALMEM_SET(lpnp_report, is_cruising_autodrive, true);
        // MFF_LOG_INFO("Cruising in auto. IsAutoDriveReady:%d.", CM(IsAutoDriveReady)());
    }

    if(CM(IsLPNPEnterCruisingWithBrake)()){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruisingin_user_release_brake_timestamp_ns = NOW_NS;
    }

    if(CM(IsLPNPEnterCruisingWithBrake)() && !CM(IsDriverBraking)()){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruisingin_user_release_brake_timestamp_ns = NOW_NS;
        MFF_LOG_INFO("User release braking pedal in cruising.");
    
    }else if (!CM(IsLPNPEnterCruisingWithBrake)() && !CM(IsCurrentInLPNPCrusingParkingNearby)()) {
            if(MREG_VAL_GET(enter_parking_in_count) < 5)  MREG_VAL_GET(enter_parking_in_count)++;
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::LPNP_CRUISE_IN);
            MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING));
            CruisingWarning();

    }else  if(CM(IsLPNPEnterCruisingWithBrake)() && 
    MREG_VAL_GET(chassis_report_widget)->GetBrakePedalInput() > MREG_VALMEM_GET(mff_config, parking).enter_cruising_with_brake_warning_degree){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
             static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE));
        MFF_LOG_INFO("Cruising,warning:0x25, Release Brake Pedal And Auto Parking Continue.");
    }else if(CM(IsCurrentInLPNPCrusingParkingNearby)() && 
                (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == 
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM))){
        CruisingWarning();
    }

}


bool OvrdStateCruisingActive::CondCruisingInToCruisingParkingNearby(SMEventPtrT event, SMTransPtrT trans){
    return false;
    bool has_no_suggested_parking_slot = (MREG_VAL_GET(suggested_parking_slot_id) <= 0) ||
                                         (MREG_VAL_GET(suggested_parking_slot_id) > 1000);
    if(MREG_VALMEM_GET(lpnp_report, distance_to_target_park) < MREG_VALMEM_GET(mff_config, min_park_enter_parkingnearby) && 
        MREG_VALMEM_GET(lpnp_report, distance_to_endpoint_of_map) > MREG_VALMEM_GET(mff_config, min_destination_enter_parkingnearby)  && 
        MREG_VAL_GET(lpnp_map_parking_space_code) != INT32_MAX &&
        ((MREG_VALMEM_GET(parking_report, parking_space_status) == 
                            LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_AND_NO_OTHER_PARKING_SPACES_AVAILABLE) ||
         ((MREG_VALMEM_GET(parking_report, parking_space_status) == 
                            LPNPParkingSpaceStatus::SPACE_NOT_JUDGE) && 
          has_no_suggested_parking_slot))){
        return true;
    }
    return false;
}


void OvrdStateCruisingActive::ActCruisingToCruisingParkingNearby(SMEventPtrT event, SMTransPtrT trans){
    if (CM(IsLpnpModeLpnpIn)()) {
        // When loading the LPNP parking lot, send the parking lot ID
        // and the parking lot longitude, latitude and height to
        // parkingFusion
        // TODO@szt20220506 暂未增加对ParkingFusion & MapProvider
        // 的返回值check
        MREG_VALMEM_SET(parking_report, parking_space_status,
                                    LPNPParkingSpaceStatus::SPACE_NOT_JUDGE);
        MFF_LOG_INFO(
            "[MFF] => %s:hack send to parkingfusion slot id and position before "
            "enter auto drive.",
            __FUNCTION__);
    }

    if(event != nullptr && event->id() == MFF_MCORE::EVT_RequestParkingNearby){
        MREG_VALMEM_SET(lpnp_report, enter_cruisingnearby_with_roaming,false);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus9 = 0x2;
        MFF_LOG_INFO("%s,set ReservedStatus9 0x2",__FUNCTION__);
    }else{
        uint32_t seq = SendPNPRoutingRequest(INT32_MAX);
        MFF_LOG_IF(ERROR, 0 == seq, "[MFF] => send request to planning fail");
        MREG_VALMEM_SET(lpnp_report, enter_cruisingnearby_with_roaming,true);
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus9 = 0x1;
        MFF_LOG_INFO("%s,set ReservedStatus9 0x1",__FUNCTION__);
    }
    StateCruisingActive::ActCruisingToCruisingParkingNearby( event,  trans);
}


void OvrdStateCruisingActive::CruisingWarning(){

    if (MREG_VALMEM_GET(lpnp_report, allow_turn) == true){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIParkngDsp_213__0xD5_Reserved));
        MFF_LOG_INFO("Cruising,warning:0xD5, allow turning.");
    } 
    else if(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruisingin_start_timestamp_ns + 3 * SEC_TO_NS > NOW_NS){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_3B_WHETHER_PARKING_IN_SELECTED_PARKING_SPACE));
    
    }//即将与被擦除的DDOBS发生碰撞
    else if(MREG_VALMEM_GET(pnp_planning_info, removed_ddobs_collision_count) >= MREG_VALMEM_GET(mff_config, min_removed_ddobs_collision_count) &&
        MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0xE8);
        MFF_LOG_INFO("Cruising,warning:0xE8, collide with the erased DDOBS.");
    }//巡航剩余距离小于20m
    else if(MREG_VALMEM_GET(lpnp_report, distance_to_target_park) <= 20.0 &&
    MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0xAD);
        MFF_LOG_INFO("Cruising,warning:0xAD, vehicle is avoid_vehicle.");

    }else if(MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_3A_FINDING_PARKING_SPACE_PLEASE_RELEASE_BUTTON));
        MFF_LOG_INFO("Cruising,warning:0x3A, Finding Parking Space Please Release Button.");

    }else if(MREG_VAL_GET(pnp_planning_info).yield_to_pedestrian &&
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).yield_to_pedestrian_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x7D);
        if(pre_lpnp_parking_warning_code != 0x7D){
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).yield_to_pedestrian_warning_timestamp_ns = NOW_NS;
        }
        MFF_LOG_INFO("Cruising,warning:0x7D, vehicle is yield_to_pedestrian.");

    }else if(MREG_VAL_GET(pnp_planning_info).wait_vehicle && 
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).wait_vehicle_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x7A);
        if(pre_lpnp_parking_warning_code != 0x7A){
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).wait_vehicle_warning_timestamp_ns = NOW_NS;
        }
        MFF_LOG_INFO("Cruising,warning:0x7A, Vehicles ahead are blocking and not allowed to pass.");

    }else if(MREG_VAL_GET(pnp_planning_info).avoid_obstacle &&
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).avoid_obstacle_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0xBB);
        if(pre_lpnp_parking_warning_code != 0xBB){
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).avoid_obstacle_warning_timestamp_ns = NOW_NS;
        }
        MFF_LOG_INFO("Cruising,warning:0xBB, Vehicles is avoid_obstacle.");

    }else if(MREG_VAL_GET(pnp_planning_info).avoid_vehicle &&
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).avoid_vehicle_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0xBC);
        if(pre_lpnp_parking_warning_code != 0xBC){
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).avoid_vehicle_warning_timestamp_ns = NOW_NS;
        }
        MFF_LOG_INFO("Cruising,warning:0xBC, vehicle is avoid_vehicle,Going around.");
   
    }else if(MREG_VAL_GET(pnp_planning_info).yield_to_obstacle &&
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).yield_to_obstacle_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_52_NO_ENOUGH_SPACE_AHEAD_ADJUSTING_CAR_AUTOMATICALLY));
        
        if(pre_lpnp_parking_warning_code != 0x52){
            MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).yield_to_obstacle_warning_timestamp_ns = NOW_NS;
        }
        MFF_LOG_INFO("Cruising,warning:0x52, vehicle is yield_to_obstacle.");
    
    }else if(MREG_VAL_GET(pnp_planning_info).cruising_type != pre_cruisingtype &&
    MREG_VAL_GET(pnp_planning_info).cruising_type == 3){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_44_EXECUTINGAPFUNCTION_BE_AWARE_OF_SURROUNDINGS));
        MFF_LOG_INFO("Cruising,warning:0x44, vehicle is crossing intersection.");

    }else if(MREG_VAL_GET(pnp_planning_info).cruising_type != pre_cruisingtype &&
    MREG_VAL_GET(pnp_planning_info).cruising_type == 1){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_4A_SHOWING_OBJECT_DURING_SPACE_SEARCHING));
        MFF_LOG_INFO("Cruising,warning:0x4A, There is left turning forward.");

    }else if(MREG_VAL_GET(pnp_planning_info).cruising_type != pre_cruisingtype &&
    MREG_VAL_GET(pnp_planning_info).cruising_type == 2){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_4B_SHOWING_SPACE_INFORMATION_DURING_SPACE_SEARCHING));
        MFF_LOG_INFO("Cruising,warning:0x4B, There is right turning forward.");

    }else if(CM(IsCruisingSlopeNeedWarning)() &&
    CM(IsEventWarningAvailable)(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_slope_warning_timestamp_ns)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint32_t>( AIParkngWarningMsg::AIPARKNG_DSP_6C_THE_PARKING_IN_MAP_HAS_SUCCEED_AND_THE_PARKING_OUT_MAP_HAS_FAILED));
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_slope_warning_timestamp_ns = NOW_NS;
        MFF_LOG_INFO("Cruising,warning:0x6C, The parking in map has succeed and the parking out map has failled.");

    }else if(!CM(IsDriverBeltOk)()){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_76_BELT_RLEASE_PLEASE_TAKE_OVER));
        MFF_LOG_INFO("Cruising,warning:0x76,Driverbelt is not ok.");
    //检测到停车场入口、出口。需求待确认，当前状态机下不存在这种情况
    //接口未找到;IPD检测到收费杆自动通过 ，IPD检测到收费杆刹停，IPD识别窄道 ，车辆在窄道通行，车辆超车
    }else if(MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_active_warning_timestamp_ns + 30 * SEC_TO_NS < NOW_NS &&
    MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_56_LVP_CRUISING)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 
        static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_78_BE_AWARE_OF_SURROUNDING));
        MFF_LOG_INFO("Cruising,warning:0x78, Be Aware Of Surroundings.");

    }else if(MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_AND_NO_OTHER_PARKING_SPACES_AVAILABLE && 
    MREG_VALMEM_GET(lpnp_report, distance_to_endpoint_of_map) > 2.0 && 
    MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x8F);    
        MFF_LOG_INFO("CruisingParkingNearby,warning: 0x8F");

    }
    else if(MREG_VALMEM_GET(lpnp_report, enter_cruisingnearby_with_roaming) && 
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_parking_nearby_start_timestamp_ns + 3 * SEC_TO_NS > NOW_NS &&
    MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM)){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning, 0x8D);    
        MFF_LOG_INFO("CruisingParkingNearby,warning: 0x8D ,Currently in cruising_parking_nearby.");
    }    

    if(MREG_VALMEM_GET(lpnp_report,lpnp_parking_warning) != 0x0 && MREG_VALMEM_GET(lpnp_report,lpnp_parking_warning) != 0x78){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).cruising_active_warning_timestamp_ns = NOW_NS;
    }

    pre_cruisingtype = MREG_VAL_GET(pnp_planning_info).cruising_type;
    pre_lpnp_parking_warning_code = MREG_VALMEM_GET(lpnp_report,lpnp_parking_warning);
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff