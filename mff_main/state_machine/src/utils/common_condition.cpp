
#include "core_mlog_macro.h"
#include "utils_common.h"
#include "core_common_macro.h"
#include "core_common_type.h"
#include "mff/utils.hpp"
#include "core_utils_common.hpp"
#include "utils_common.h"
#include "generated_registry.h"
#include "mtime_core/mtime.h"
#include "const_define.h"

#include <chrono>
#include <thread>
namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;
// new for lidar

CM_DEF(IsPlacOk, (), {
    CmResult check = true;
    const auto &camera_result = MREG_VAL_GET(MAF_PLACCameraResult)->calib_info;
    MFF_FOR_START (const auto &info : camera_result) {
        if (info.error_code.value != 0x00) {
            check = false;
            break;
        }
        MFF_FOR_END
    }

    if (check && MREG_VAL_GET(MAF_PLACIMUResult) != nullptr &&
        MREG_VAL_GET(MAF_PLACIMUResult)->calib_info.size() != 0 &&
        MREG_VAL_GET(MAF_PLACIMUResult)->calib_info.front().imu_error_code.value == 0x00) {
        check = true;
    }else{
        check = false;
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})



CM_DEF(IsCurrentInActiveState, (), {
    return CM(IsCurrentInACCActiveState)() || CM(IsCurrentInPilotActiveState)() ||
           CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)() ||
           CM(IsCurrentInRADSActiveState)() || CM(IsCurrentInRADSPausedState)();
})


CM_DEF(IsCurrentInMRMState, (), { return IsMrmActive(MREG_VAL_GET(current_state)); })
CM_DEF(IsCurrentInForbiddenState, (), { return IsForbiddenActive(MREG_VAL_GET(current_state)); })

CM_DEF(IsCurrentInMpilotActiveState, (), {
    return (MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_MPILOTACTIVE) ||
            CM(IsCurrentInMRMState)() || CM(IsCurrentInForbiddenState)()
            || CM(IsCurrentInPreactiveState)());
})

CM_DEF(IsTurningCorner, (), {
    const auto& drive_slide_window = MREG_VAL_GET(drive_slide_window);
    const auto& slif_config = MREG_VALMEM_GET(mff_config, slif);
    return std::fabs(drive_slide_window.total_yaw_change) / M_PI * 180.0 >= slif_config.min_corner_angle;
})

// // Because eps will sometimes spend 500ms to shake hands, expend the 500ms to 1s to increase the
// // rubustness when state machine trans from pilot standby to pilot active
// // But when in active, increase the threshold to 5s
// CM_DEF(IsAbnormalLane, (bool activated) , {
//     static bool result = false;
//     // return false;
//     const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
//     const auto &info = MREG_VAL_GET(lane_info);
//     const auto &planning =
//         CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(np_planning_info) : MREG_VAL_GET(planning_info);
//     const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd.abnormal_lane);

//     uint64_t debounce_time =
//         info.ttr_lane_width < config.level_2_min_ttr_width_m
//             ? (activated ? static_cast<uint64_t>(config.level_2_debounce_time_after_active_sec *
//                                                  SEC_TO_NS)
//                          : static_cast<uint64_t>(config.level_2_debounce_time_before_active_sec *
//                                                  SEC_TO_NS))
//             : (activated ? static_cast<uint64_t>(config.level_1_debounce_time_after_active_sec *
//                                                  SEC_TO_NS)
//                          : static_cast<uint64_t>(config.level_1_debounce_time_before_active_sec *
//                                                  SEC_TO_NS));
//     // ttc_width <= 1.0, 立刻退
//     // 1.0<ttc_width<2.0, debounce 1s
//     CmResult check = info.abnormal_lane &&
//                  info.abnormal_lane_accumulated_length > config.min_accumulated_length &&
//                  now_ns - info.abnormal_lane_start_timestamp_ns > debounce_time &&
//                  now_ns - planning.last_lane_change_timestamp_ns >
//                      static_cast<uint64_t>(config.time_buffer_after_lane_change_sec * SEC_TO_NS);
//     if (result != check) {
//         result = check;
//         if (result) {
//             MFF_LOG_WARN("%s check turns true: %d, %f, %lu.", __FUNCTION__, uint8_t(activated),
//                          info.ttr_lane_width, planning.last_lane_change_timestamp_ns);
//         } else {
//             MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
//         }
//     }
//     return result;
// })



CM_DEF( IsAbnormalWidth, (bool activated) , {

    const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
    const auto &info = MREG_VAL_GET(lane_info);
    const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd.abnormal_width);
    uint64_t timestamp_threshold =
        activated ? static_cast<uint64_t>(config.time_threshold_after_active_sec * SEC_TO_NS)
                  : static_cast<uint64_t>(config.time_threshold_before_active_sec * SEC_TO_NS);
    //防止低速场景下由于堵车等因素导致无法检测到车道线而降级
    double dis_threshold = activated ? config.distance_threshold_m : 0.0;

    CmResult check = !activated && info.abnormal_width &&
                 now_ns - info.abnormal_width_start_timestamp_ns > timestamp_threshold &&
                 info.abnormal_width_accumulated_length > dis_threshold;


    
    CM_TURN_TRUE(WARN, check, "%d, %lu, %f.", uint8_t(activated),
                         info.abnormal_width_start_timestamp_ns,
                         info.abnormal_width_accumulated_length);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHnpEnterLaneChangePointMissed, (), {
    return false;
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double inhibit_ttc_sec = config.hnp_lane_change_missing_inhibit_ttc_s;
    double inhibit_distance_m = config.hnp_lane_change_missing_inhibit_distance_m;
    const auto& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto& info = MREG_VAL_GET(unp_planning_info);

    CmResult check = IsUNPLaneChangePointMissedFunc(inhibit_ttc_sec, inhibit_distance_m) || 
                 info.lc_map_decision_offset < 4 * speed;
   
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHdmapHnpRetainLaneChangePointMissed, (), {
    return false;
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double quit_ttc_sec = config.hnp_lane_change_missing_quit_ttc_sec;
    double quit_distance_m = config.hnp_lane_change_missing_quit_distance_m;
    return IsUNPLaneChangePointMissedFunc(quit_ttc_sec, quit_distance_m) && MREG_VAL_GET(unp_planning_info).merge_split_turn_signal != 0;
})

CM_DEF(IsDdldHnpRetainLaneChangePointMissed, (), {
    return false;
    static bool result = false;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["HIGHWAY_CHANGE_POINT_QUIT"];
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDdldHnpRetainLaneChangePointMissedOnce, (), {
    return false;
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double quit_ttc_sec = config.hnp_lane_change_missing_quit_ttc_sec;
    double quit_distance_m = config.hnp_lane_change_missing_quit_distance_m;
    return IsUNPLaneChangePointMissedFunc(quit_ttc_sec, quit_distance_m) && (MREG_VAL_GET(unp_planning_info).split_merge_dist > 100.0) && 
        MREG_VAL_GET(unp_planning_info).distance_to_ramp_start < 300.0 && MREG_VAL_GET(unp_planning_info).distance_to_ramp_start > 0.0 && 
        MREG_VAL_GET(unp_planning_info).merge_split_turn_signal == 0;
})

CM_DEF(IsHnpLaneChangePointMissedTriggerWarning, (), {
    return false;
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double warning_ttc_s = config.hnp_lane_change_missing_warning_ttc_s;
    double warning_distance_m = config.hnp_lane_change_missing_warning_distance_m;
    return IsUNPLaneChangePointMissedFunc(warning_ttc_s, warning_distance_m)&& 
        MREG_VAL_GET(unp_planning_info).distance_to_ramp_start < 300.0 && MREG_VAL_GET(unp_planning_info).distance_to_ramp_start > 0.0 &&
        MREG_VAL_GET(unp_planning_info).lc_map_decision > 0 && MREG_VAL_GET(unp_planning_info).merge_split_turn_signal == 0;
})

//当前天马山实现的是IsAEBActive，但为了统一用IsAEBStateActive判定AEB激活状态
//此处实现IsAEBStateActive，调用IsAEBActive
CM_DEF(IsAEBStateActive, (), {
    return CM(IsAEBActive)();
})

CM_DEF(IsNavigationOn, () , {
    const auto &config = MREG_VAL_GET(mff_config);
    if (CM(IsSDRouteSourceFromPad)()) {
        return true;
    }  // TODO: hack for HNP test
    CmResult check = (MREG_VAL_GET(L_navigation_status) == 0x01 || MREG_VAL_GET(L_navigation_status) == 0x02);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHNPFakeNavigationOn, () , {
    const auto &config = MREG_VAL_GET(mff_config);
    if (CM(IsSDRouteSourceFromPad)()) {
        return true;
    }  // TODO: hack for HNP test
    CmResult check = (MREG_VAL_GET(L_navigation_status) == 0x01 || MREG_VAL_GET(L_navigation_status) == 0x02 ||
                  MREG_VAL_GET(L_navigation_status) == 0x03);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPFakeNavigationOn, () , {
    const auto &config = MREG_VAL_GET(mff_config);
    if (CM(IsSDRouteSourceFromPad)()) {
        return true;
    }  // TODO: hack for UNP test
    CmResult check = (MREG_VAL_GET(L_navigation_status) == 0x01 || MREG_VAL_GET(L_navigation_status) == 0x02 ||
                  MREG_VAL_GET(L_navigation_status) == 0x03);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNavigationOFF, () , {
    const auto &config = MREG_VAL_GET(mff_config);
    if (CM(IsSDRouteSourceFromPad)()) {
        return false;
    }  // TODO: hack for HNP test
    CmResult check = MREG_VAL_GET(L_navigation_status_off);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsMapOddWithinThreshold, (FunctionMode mode), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    const int32_t threshold =
        static_cast<int32_t>(CFG_GET(pilot.odd.hnp_odd_inhibit_distance_m));
    int32_t distance = 0;

    CmResult check = false;
    if (MREG_VAL_GET(current_timestamp_ns) - odd_info.header.stamp >
            static_cast<uint64_t>(config.max_heartbeat_wait_time_sec * SEC_TO_NS) ||
        !odd_info.odd_events.size()) {
        check = false;
    } else {
        for (const auto &odd : odd_info.odd_events) {
            if (odd.type.value == 201 || odd.type.value == 202 || odd.type.value == 203 ||
                odd.type.value == 204)
                continue;
            if (odd.distance < threshold) {
                distance = odd.distance;
                check = true;
                break;
            }
        }
    }

    CM_TURN_TRUE(WARN, check, "distance: %d", distance);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsMapOddValid, (), {
    CmResult check = true;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    if (MREG_VAL_GET(current_timestamp_ns) >
            odd_info.header.stamp +
                static_cast<uint64_t>(config.max_heartbeat_wait_time_sec * SEC_TO_NS) ||
        odd_info.odd_events.empty()) {
        check = false;
    }else{
        check = true;
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, " odd_info.header.stamp is %ld, odd_info.odd_events size is %ld", odd_info.header.stamp, odd_info.odd_events.size());
    return check;
})

CM_DEF(IsMapOddNeedToIgnore, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t distance_threshold =
        static_cast<int32_t>(CFG_GET(pilot.odd.hnp_odd_quit_distance_m));
    const int32_t ttc_threshold =
        static_cast<int32_t>(CFG_GET(pilot.odd.hnp_odd_quit_ttc_s) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);

    // 121类型ODD为不影响选路的ODD类型，降级到HNP fake
    CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [quit_threshold](auto odd) {
                     return odd.type.value == 121 && odd.distance < quit_threshold;
                 }) != odd_events.end();

    CM_TURN_TRUE(WARN, check, "threshold: %d", quit_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
// TODO：不一样
CM_DEF(IsMapOddNeedQuit, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t distance_threshold =
        static_cast<int32_t>(CM(IsCurrentInUNPActiveState)() ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m):(CM(IsCurrentInDDLDHNPActiveState)()
                                 ? MREG_VALMEM_GET(mff_config, pilot.odd.ddld_odd_quit_distance_m)
                                 : MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_quit_distance_m)));
    const int32_t ttc_threshold =
        static_cast<int32_t>((CM(IsCurrentInUNPActiveState)() ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_ttc_s):(CM(IsCurrentInDDLDHNPActiveState)()
                                  ? MREG_VALMEM_GET(mff_config, pilot.odd.ddld_odd_quit_ttc_s)
                                  : MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_quit_ttc_s))) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);

    const auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
    CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [quit_threshold, ignore_odd_close_type_list](auto odd) {
                    return (std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                            (odd.type.value != 106 && CM(IsCurrentInHNPActiveState)()) &&  // HNP下面不监控106掉头odd
                            odd.distance < quit_threshold;
                }) != odd_events.end();
    // CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [&](auto odd) {
    //                  return (odd.type.value != 121 && odd.type.value != 201 && odd.type.value != 106 &&  // HNP下面不监控106掉头odd
    //                         odd.type.value != 202 && odd.type.value != 203 &&
    //                         odd.type.value != 204 && odd.distance < quit_threshold);
    //              }) != odd_events.end();


    CM_TURN_TRUE(WARN, check, "threshold: %d", quit_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF(IsLanechangeInhibitedByOddDestination, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t threshold =
        static_cast<int32_t>((CM(IsCurrentInUNPActiveState)() ? CFG_GET(pilot.odd.unp_odd_destination_lc_inhibit_ttc): CFG_GET(pilot.odd.hnp_odd_destination_lc_inhibit_ttc)) * MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());

    // 102类型ODD表示终点
    CmResult check = (std::find_if(odd_events.begin(), odd_events.end(), [threshold](auto odd) {
                     return odd.type.value == 102 && odd.distance < threshold;
                 }) != odd_events.end()) && (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)());

    CM_TURN_TRUE(WARN, check, "threshold: %d.", threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLanechangeInhibitedByOddWithinDistance, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t threshold = 500;

    // 102类型ODD表示终点
    CmResult check = (std::find_if(odd_events.begin(), odd_events.end(), [threshold](auto odd) {
                     return odd.type.value == 102 && odd.distance < threshold;
                 }) != odd_events.end()) && CM(IsCurrentInHNPActiveState)();

    CM_TURN_TRUE(WARN, check, "threshold: %d", threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsOverTakingLanechangeInhibitedByOddWithinDistance, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t threshold = CFG_GET(pilot.odd.hnp_odd_inhibit_distance_m);

    // 102类型ODD表示终点
    const auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
    CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [threshold, ignore_odd_close_type_list](auto odd) {
                    return (std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                            (odd.type.value != 106 && CM(IsCurrentInHNPActiveState)()) &&  // HNP下面不监控106掉头odd
                            odd.distance < threshold;
                }) != odd_events.end();

    CM_TURN_TRUE(WARN, check, "threshold: %d", threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// IsOddTollWithinThreshold 合并到core中

CM_DEF(IsOutOfHDMap, (), {
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    CmResult check = false;
    MFF_FOR_START (const auto &odd : odd_info.odd_events) {
        // 120: 地图边界
        if (odd.type.value == 120 && odd.distance <= 0) {
            check = true;
            break;
        }
        MFF_FOR_END
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
// left : 0, right : 1
CM_DEF(IsTargetLaneChangeOffRoute, (TargetDirection direction), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    uint8_t lane_change_status = (direction == TargetDirection::LEFT ? info.left_lane_status : info.right_lane_status);

    CmResult check = CM(IsCurrentInUNPActiveState)() ? lane_change_status == 2 : false;


    CM_TURN_TRUE(WARN, check, "direction %d status %d.", static_cast<uint8_t>(direction), lane_change_status);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSDRouteSourceFromHmi, (), {
    return (MREG_VAL_GET(sd_route_source) == static_cast<uint8_t>(SDRouteSource::CAR_HMI));
})

CM_DEF(IsSDRouteSourceFromPad, (), {
    return (MREG_VAL_GET(sd_route_source) == static_cast<uint8_t>(SDRouteSource::DEV_PAD));
})

CM_DEF(IsRoutingComplete, (),{
    const auto &config = MREG_VAL_GET(mff_config);
    if (CM(IsSDRouteSourceFromPad)()) {
        return true;
    }  // TODO: hack for HNP test
    auto &routes = MREG_VAL_GET(all_routes);
    const auto &route_id = MREG_VAL_GET(active_route_id);
    CmResult check = (routes.find(route_id) != routes.end() && routes[route_id].response_processed);

    CM_TURN_TRUE(WARN, check, "route_id(%u)", route_id);
    CM_TURN_FALSE(INFO, check, "route_id(%u)", route_id);
    return check;
})

CM_DEF(IsHNPSwitchOn, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    if (config.pilot.odd.hnp_need_hack_icm_switch) {
        return true;
    }  // TODO: hack for HNP test
    return MREG_VAL_GET(hmi_widget)->IsHnpSwitchOn();
})

CM_DEF(IsAbnormalLatAcceleration,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x20) != 0;


    CM_TURN_TRUE(WARN, check, " %u",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVariableLaneChangeToLeft, (), {

     //left_lane_status - 0-正常 - 1-实线  2-off route 3-潮汐车道  4- 可变车道  5-公交车道
    CmResult check = (MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 3) || (MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 4);

    CM_TURN_TRUE(WARN, check, " lane_status %u", MREG_VALMEM_GET(unp_planning_info, left_lane_status));
    CM_TURN_FALSE(INFO, check, " lane_status %u", MREG_VALMEM_GET(unp_planning_info, left_lane_status));
    return check;
})

CM_DEF(IsVariableLaneChangeToRight, (), {

     //left_lane_status - 0-正常 - 1-实线  2-off route 3-潮汐车道  4- 可变车道  5-公交车道
    CmResult check = (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 3) || (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 4);

    CM_TURN_TRUE(WARN, check, " lane_status %u", MREG_VALMEM_GET(unp_planning_info, right_lane_status));
    CM_TURN_FALSE(INFO, check, " lane_status %u", MREG_VALMEM_GET(unp_planning_info, right_lane_status));
    return check;
})

CM_DEF(IsInHighwayforFollowCar, (), {
    static bool result = false;

    bool check = (MREG_VAL_GET(road_class) == 0 || MREG_VAL_GET(road_class) == 6) 
                  && MREG_VAL_GET(stop_line_report).empty() ;

    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false. RoadClass: %d, stop_line size: %ld,TrafficLightArray_ size%ld", __FUNCTION__,MREG_VAL_GET(road_class),
                    MREG_VAL_GET(stop_line_report).size(),MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_traffic_light.TrafficLightArray_.size());
        }
    }
    return result;
})

CM_DEF(IsVRUNeedWarning,(),{
    const auto &config = CFG_GET(pilot.warning.vru);
    const auto &report = MREG_VAL_GET(vru_warning_report);
    const auto now = MREG_VAL_GET(current_timestamp_ms);
    CmResult check =
        report.is_vru_nearby &&
        (now >= report.vru_nearby_start_time_ms + config.vru_warning_debounce_time_sec * 1000) &&
        (now >= report.warning_end_time_ms + config.vru_warning_cooldown_time_sec * 1000);

    CM_TURN_TRUE(WARN, check, "now: %lf, near_by_start_time: %lf, warning_end_time: %lf",
                 now, report.vru_nearby_start_time_ms, report.warning_end_time_ms);
    CM_TURN_FALSE(INFO, check, "now: %lf, near_by_start_time: %lf, warning_end_time: %lf",
                  now, report.vru_nearby_start_time_ms, report.warning_end_time_ms);
    return check;
})

CM_DEF(IsVRUWithinWarningDistance, (const maf_perception_interface::PerceptionFusionObjectData object), {
    if (object.type_info.type.value != maf_perception_interface::ObjectTypeEnum::OBJECT_TYPE_VRU)
        return false;
    const auto &config = CFG_GET(pilot.warning.vru);
    double speed = std::max(object.relative_velocity.x * (-1), 0.000); // 正代表OD快 相对速度为OD速度-自车速度 from weijie
    const auto &veh_config = MREG_VAL_GET(vehicle_param);
    const float origin_to_front_bumper =
        veh_config.vehicle_length - veh_config.distance_from_rear_bumper_to_rear_axle;
    const auto longitude_distance = std::max(config.vru_warning_longitude_distance_m,
                                             config.vru_warning_longitude_ttc_sec * speed);
    if (object.relative_position.x >= origin_to_front_bumper &&
        object.relative_position.x <= (origin_to_front_bumper + longitude_distance) &&
        std::fabs(object.relative_position.y) <= config.vru_warning_latitude_distance_m) {
        MFF_LOG_DEBUG("VRU is nearby:(id: %lu, position: (%lf, %lf)) longitude_distance %f!", object.track_id,
                     object.relative_position.x, object.relative_position.y, longitude_distance);
        return true;
    }
    return false;
})

CM_DEF(IsDuringCPLaneChangeTrafficLight, (), {
    const auto& info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : (CM(IsCurrentInUNPActiveState)()? MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info));
    CmResult check = (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) ||
                 (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCancelLaneChangeStage, (), {
    const auto& info =  MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInNPActiveState)() && (MREG_VALMEM_GET(double_confirm, cancel_lane_change_stage) == static_cast<uint8_t>(MFF_MCORE::CancelTurnAndLaneChangeStage::CANCEL_WITH_NO_CONFIM))
                && ((MREG_VAL_GET(last_npp_lanechange_status) == (uint8_t)MFF_MCORE::LaneChangeStatus::READY && info.lane_change_status == UINT8_MAX) || 
                (MREG_VAL_GET(last_npp_lanechange_status) == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT &&  info.lane_change_status == UINT8_MAX ) || 
                (MREG_VAL_GET(last_npp_lanechange_status) == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && 
                info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN));
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCrossingLane, (bool activated), {
    const auto &planning = CM(IsCurrentInHNPActiveState)()   ? MREG_VAL_GET(hnp_planning_info)
                           : CM(IsCurrentInUNPActiveState)() ? MREG_VAL_GET(unp_planning_info)
                                                             : MREG_VAL_GET(cp_apa_planning_info);
    const auto &config = CFG_GET(pilot.odd.crossing_lane);
    const auto &vehicle_config = MREG_VAL_GET(vehicle_param);
    const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
    const auto &info = MREG_VAL_GET(lane_info);
    auto check = false;

    uint64_t level_1_debounce_time =
        activated
            ? static_cast<uint64_t>(config.level_1_debounce_time_after_active_sec * SEC_TO_NS)
            : static_cast<uint64_t>(config.level_1_debounce_time_before_active_sec * SEC_TO_NS);
    uint64_t level_2_debounce_time =
        activated
            ? static_cast<uint64_t>(config.level_2_debounce_time_after_active_sec * SEC_TO_NS)
            : static_cast<uint64_t>(config.level_2_debounce_time_before_active_sec * SEC_TO_NS);

    // 激活前，立刻退(LHS同激活后)
    // 激活后，压线超过1/8车宽(LHS 1/5)，debounce 1s，压线超过1/3车宽，立刻退
    double crossing_dis_buffer =
        activated ? vehicle_config.vehicle_width * config.level_1_ratio_about_car_width :
                    vehicle_config.vehicle_width * config.level_1_ratio_about_car_width_before_active;

    uint64_t debounce_time =
        info.crossing_dis >= vehicle_config.vehicle_width * config.level_2_ratio_about_car_width
            ? level_2_debounce_time
            : level_1_debounce_time;
    if (info.crossing_lane) {
        if ((info.crossing_lane_type == LaneType::LANE_TYPE_DASHED) &&
            CM(IsCurrentInHNPActiveState)() && !CM(IsInHMOMode)()) {
            check = false;
        } else if (CM(IsCurrentInUNPActiveState)() && !CM(IsInHMOMode)()) {
            check = false;
        } else if (CM(IsCurrentInPilotActiveState)() && !CM(IsInHMOMode)()) {
            check = false;
        } else if (planning.can_through_intersection) {
            check = info.crossing_dis >= crossing_dis_buffer &&
                    now_ns > info.crossing_lane_start_timestamp_ns + debounce_time;
        } else {
            check =
                !planning.can_through_intersection &&
                now_ns >=
                    planning.last_intersection_follow_timestamp_ns +
                        static_cast<uint64_t>(
                            CFG_GET(pilot.odd.cp_intersection_follow_flag_buffer_time_sec) *
                            SEC_TO_NS) &&
                now_ns >= planning.last_lane_change_timestamp_ns +
                              static_cast<uint64_t>(config.time_buffer_after_lane_change_sec *
                                                    SEC_TO_NS) &&
                now_ns > MREG_VAL_GET(hnp_quit_during_lanechange_time_ns) +
                             static_cast<uint64_t>(config.time_buffer_after_lane_change_sec *
                                                   SEC_TO_NS) &&
                now_ns > planning.last_can_through_intersection_timestamp_ns +
                             static_cast<uint64_t>(MREG_VALMEM_GET(
                                 mff_config, pilot.odd.cp_can_through_intersection_buffer_time_sec *
                                                 SEC_TO_NS)) &&
                info.crossing_dis >= crossing_dis_buffer &&
                now_ns > info.crossing_lane_start_timestamp_ns + debounce_time;
        }
    }
    auto check_near_lane = false;
    {
        if(CM(IsInHMOMode)() && CM(IsNearLaneWithinThreshold)()){ // 未发生压线 人机共驾激活下，车头距离车道线小于0.2m debounce 2帧 降级
            check_near_lane = true;
        }
    }
    check = check || check_near_lane;

    CM_TURN_TRUE(WARN, check, "activated:%d, last_intersection_follow_timestamp_ns:%lu, last_lane_change_timestamp_ns:%lu, crossing_lane_type:%d, crossing_dis:%f, crossing_lane_start_timestamp_ns:%lu, last_can_through_intersection_timestamp_ns:%lu,check_near_lane:%d",
                 uint8_t(activated),
                 planning.last_intersection_follow_timestamp_ns,
                 planning.last_lane_change_timestamp_ns,
                 static_cast<int>(info.crossing_lane_type),
                 info.crossing_dis,
                 info.crossing_lane_start_timestamp_ns,
                 planning.last_can_through_intersection_timestamp_ns,
                 (int)check_near_lane);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDuringNPLaneChange, (), {
    const auto& info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : (CM(IsCurrentInUNPActiveState)()? MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info));
    CmResult check = CM(IsCurrentInNPActiveState)() &&
                ((1 == info.lane_change_status) || (2 == info.lane_change_status));
                //  ((0 == info.lane_change_status) || (1 == info.lane_change_status) ||
                //   (5 == info.lane_change_status) || (info.merge_split_turn_signal == 1) ||
                //   (info.merge_split_turn_signal == 2));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNPLaneChangeInhibitWarning, (), {
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info) : MREG_VAL_GET(unp_planning_info);
    // only processing will inhibit
    CmResult check = (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) &&
                 ((1 == info.lane_change_status) || (info.merge_split_turn_signal == 1) ||        // hack for unp
                  (info.merge_split_turn_signal == 2));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLaneChangeReturnWarningInhibited, (), {
    const auto &threshold_ms =
        CFG_GET(pilot.lanechange_return_warning_inhibit_time_sec) * 1000;
    CmResult check = MREG_VAL_GET(current_timestamp_ms) <
                 MREG_VAL_GET(last_lanechange_cancel_time_ms) + threshold_ms;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVehicleServiceBrakeOverride, (), {
    const auto &status_map = MREG_VAL_GET(all_module_status);
    return status_map.find(maf_framework_status::ModuleType::ENDPOINT) != status_map.end() &&
           status_map.at(maf_framework_status::ModuleType::ENDPOINT).detail_status ==
               maf_framework_status::ModuleStatus::RUNNING_TAKING_OVER &&
           status_map.at(maf_framework_status::ModuleType::ENDPOINT).message ==
               "ibspdu06 brake applied";
})

CM_DEF( IsSteeringAngleWithinThreshold, (FunctionMode flag), {

    const auto &config = MREG_VALMEM_GET(mff_config, pilot);
    uint16_t max_angle = config.max_acc_angle_degree_before_active;
    switch (flag) {
        case FunctionMode::ACC:
            max_angle = config.max_acc_angle_degree_before_active;
            break;
        case FunctionMode::CP:
            max_angle = config.max_cp_angle_degree_before_active;
            break;
        case FunctionMode::HNP:
            max_angle = config.max_hnp_angle_degree_before_active;
            break;
        case FunctionMode::UNP:
            max_angle = config.max_unp_angle_degree_before_active;
            break;
        default:
            max_angle = config.max_acc_angle_degree_before_active;
            break;
    }
    uint16_t steering_angle = static_cast<uint16_t>(
        std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()));

    return steering_angle <= max_angle;
})

// safety belt buckled
// Brake not Applied & EPB not applied
// Lateral acceleration less than 0.2g
// ESP activated
// Gear D
// not backslide

CM_DEF(IsEPBApplied, () , {
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    CmResult check = pdu->EPBSwSts == 0x2 || pdu->EPBSwStsV == 0x1 || pdu->EPBAppcnSts != 0x2;

    CM_TURN_TRUE(WARN, check, "%d, %d, %d", pdu->EPBSwSts, pdu->EPBSwStsV, pdu->EPBAppcnSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEspSwOn, (), {
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    CmResult check = pdu->VSEMd == 0x1 && pdu->TCSOpngMd == 0x1;

    CM_TURN_TRUE(WARN, check, "%d, %d", pdu->VSEMd, pdu->TCSOpngMd);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBackSlide, () , {
    // gear d;four wheel report direction is backfword and wheel speed !-0; speed != 0
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    CmResult check = pdu->TrShftLvrPos >= 4 && pdu->TrShftLvrPos <= 10 && !CM(IsVehicleStationary)() &&
                 pdu->LDrvnWhlRotlDircn == 2 && pdu->RDrvnWhlRotlDircn == 2 &&
                 pdu->LNonDrvnWhlRotlDircn == 2 && pdu->RNonDrvnWhlRotlDircn == 2;

    CM_TURN_TRUE(WARN, check, "%d, %f, %f, %d, %f, %d, %f, %d, %f, %d",
                 pdu->TrShftLvrPos,
                 pdu->VehSpdAvg,
                 pdu->WhlGndVelLDrvn,
                 pdu->LDrvnWhlRotlDircn,
                 pdu->WhlGndVelRDrvn,
                 pdu->RDrvnWhlRotlDircn,
                 pdu->WhlGndVelLNonDrvn,
                 pdu->LNonDrvnWhlRotlDircn,
                 pdu->WhlGndVelRNonDrvn,
                 pdu->RNonDrvnWhlRotlDircn);
    CM_TURN_FALSE(INFO, check, "");

    if (CM(IsCurrentInActiveState)()) return false;
    return check;
})

CM_DEF(IsLaneBoundaryMissingOverDis, (), {
    CmResult check = MREG_VAL_GET(lane_boundary_arrary_missing_dis) >= 140;

    CM_TURN_TRUE(WARN, check, ": %f.", MREG_VAL_GET(lane_boundary_arrary_missing_dis));
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsLaneBoundaryArraryMissingOvertime, (), {
    return MREG_VALMEM_GET(warning_report, lane_boundary_arrary_missing_time_count) > 3.0;
})

CM_DEF( IsABSOrTCSError,(), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x01) == 0x01) || //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x02) == 0x02)
                 ; 
    CM_TURN_TRUE(WARN, check, ": %d.", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsABSTCSErrorOvertime, (), {

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["ABS_TCS_ERROR_NEED_QUIT"];
    CM_TURN_TRUE(WARN, check, ": %d.", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsLaneChaneAIPilotMsgIndcr46,(), {
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : CM(IsCurrentInUNPActiveState)() ?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);  

    CmResult check = CM(IsUNPDrivingOnUrban)() && 
                    (10010 == info.hmi_lane_change_type || 
                    (20001 == info.hmi_lane_change_type && 16 == info.concrete_request_type));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "change type: %d, concrete type: %d",info.hmi_lane_change_type, info.concrete_request_type);
    return check;
})

CM_DEF(IsLaneChaneAIPilotMsgIndcr195,(), {
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : CM(IsCurrentInUNPActiveState)() ?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);

    CmResult check = CM(IsCurrentInUNPActiveState)() && (20004 == info.hmi_lane_change_type && 12 == info.concrete_request_type);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "change type: %d, concrete type: %d",info.hmi_lane_change_type, info.concrete_request_type);
    return check;
})

CM_DEF(IsErrorFuncDiagRWSSts,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts&1) == 1;
    CM_TURN_TRUE(WARN, check, "RWSSts: %d", MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsErrorFuncDiagRWSStsOvertime, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["RWS_Auto_DrivingFn_Status_Error_Timing"];
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSlipWay, () , {
    // 智驾下车辆溜车
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    //发送条件：1&2&3
    // 1.智驾激活ACC/Pilot/NUA/UNP
    // 2.车轮向后转：LNonDrvnWhlRotlDircn=0x2 Backward &
    // RNonDrvnWhlRotlDircn=0x2 Backward &
    // RDrvnWhlRotlDircn=0x2 Backward &
    // LDrvnWhlRotlDircn=0x2 Backward 
    // 3.轮速非零：
    // WhlGndVelLDrvn ≠0 &
    // WhlGndVelRDrvn ≠0 &
    // WhlGndVelLNonDrvn ≠0 &
    // WhlGndVelRNonDrvn ≠0
    CmResult check = (pdu->LDrvnWhlRotlDircn == 2 || pdu->RDrvnWhlRotlDircn == 2 ||
                 pdu->LNonDrvnWhlRotlDircn == 2 || pdu->RNonDrvnWhlRotlDircn == 2) && 
                 (pdu->LDrvnWhlRotlDircn != 1 && pdu->RDrvnWhlRotlDircn != 1 &&
                 pdu->LNonDrvnWhlRotlDircn != 1 && pdu->RNonDrvnWhlRotlDircn != 1) && 
                 (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)() || 
                 CM(IsCurrentInACCActiveState)() || CM(IsCurrentInPilotActiveState)()) && 
                 pdu->RDrvnWhlRotlDircn != 0 && pdu->WhlGndVelRDrvn != 0 &&
                 pdu->WhlGndVelLNonDrvn != 0 && pdu->WhlGndVelRNonDrvn != 0 && CM(IsGearDriveApplied)();


    CM_TURN_TRUE(WARN, check," :%d, %f, %f, %d, %f, %d, %f, %d, %f, %d.",
                pdu->TrShftLvrPos, pdu->VehSpdAvg, pdu->WhlGndVelLDrvn,
                pdu->LDrvnWhlRotlDircn, pdu->WhlGndVelRDrvn, pdu->RDrvnWhlRotlDircn,
                pdu->WhlGndVelLNonDrvn, pdu->LNonDrvnWhlRotlDircn, pdu->WhlGndVelRNonDrvn,
                pdu->RNonDrvnWhlRotlDircn);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsGearParkAppliedfromTrshft, () , {
    // gear d;four wheel report direction is backfword and wheel speed !-0; speed != 0
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    CmResult check = pdu->TrShftLvrPos == 1;


    CM_TURN_TRUE(WARN, check, ": %d.", pdu->TrShftLvrPos);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsAirSuspensionNormal, (), {
    const auto &vehicle_variant_config_11 = MREG_VALMEM_GET(vehvarconfig, CE_11);
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts == 0x0 &&
                 MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlHghtSts == 0x1 &&
                 MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlHghtSnsrCalCmpd) || vehicle_variant_config_11 != 1;

    CM_TURN_TRUE(WARN, check, "SCMSusLvlCtrlFlrSts == (%d), SCMSusLvlCtrlHghtSts == (%d), LvlCtrlHghtSnsrCalCmpd == (%d)",
            MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts,
            MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlHghtSts,
            static_cast<int>(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlHghtSnsrCalCmpd));
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

//check AirSuspension is calib
CM_DEF( IsAirSuspensionCalib, (), {
    const auto &vehicle_variant_config_11 = MREG_VALMEM_GET(vehvarconfig, CE_11);
    CmResult check = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts == 0x0 || vehicle_variant_config_11 != 1;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsDoorOpenForAPASuspend, () , {
    // static bool result = true;
    CmResult check =
        CM(IsBonnetOpen)() ||
        !CM(IsFourDoorsClosed)()||(CM(IsTrunkOpen)() && !CM(IsGearParkApplied)());

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

//check AirSuspension is success
CM_DEF( IsAirSuspensionSuccess, (), {
    const auto &vehicle_variant_config_11 = MREG_VALMEM_GET(vehvarconfig, CE_11);
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->LvlCtrlHghtSnsrCalCmpd || vehicle_variant_config_11 != 1;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF( IsFrontRadarNormal, () , {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsFrontRadarBlocked, () , {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) != 0x00;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsFrontRadarFault, () , {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) != 0x00;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsFrontCameraNormal, () , {
    using namespace maf_perception_interface;
    CmResult check =
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR].IsFullyOK() &&
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE].IsFullyOK();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsFrontCameraHardwareOK, () , {
    static bool result = true;
    using namespace maf_perception_interface;
    bool check =
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR].IsHardwareOK() &&
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE].IsHardwareOK();
    if (result != check) {
        result = check;
        if (!result) {
            MFF_LOG_WARN("%s check turns false.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsFrontCameraInFault, (), {
    using namespace maf_perception_interface;
    CmResult check =
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR].ToExternalCode() >=
            5 ||
        MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE].ToExternalCode() >=
            5;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsBackCameraNormal, () , {
    using namespace maf_perception_interface;
    CmResult check = MREG_VAL_GET(camera_status)[CameraSourceEnum::CAMERA_SOURCE_REAR_MID].IsFullyOK();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRWSActive, (), {
    CmResult check = MREG_VAL_GET(RWSGW_10ms_Group00_Reserve02) == 3  && (MREG_VAL_GET(chassis_report_widget)->GetSteeringRWSAngle() > 0.01 || MREG_VAL_GET(chassis_report_widget)->GetSteeringRWSAngle() < -0.01 );

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsFCTAActive, () , {
    static auto fcta_warn_flag = 1 ;
    const auto &FCTA_StrgWhlAngGrd = MREG_VALMEM_GET(mff_config, FCTA_StrgWhlAngGrd);
    const auto &FCTA_VehDynYawRate = MREG_VALMEM_GET(mff_config, FCTA_VehDynYawRate);
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    CmResult check = pdu->VehSpdAvg <= 30 && pdu->LNonDrvnWhlRotlDircn ==  1 && pdu->RNonDrvnWhlRotlDircn ==  1  && pdu->LDrvnWhlRotlDircn ==  1  && pdu->RDrvnWhlRotlDircn ==  1  &&
                std::abs(pdu->StrgWhlAngGrd) < FCTA_StrgWhlAngGrd  && pdu->EPTAccelActuPos < 85 && MREG_VAL_GET(VehDynYawRate) < FCTA_VehDynYawRate && !CM(IsRWSActive)();

    
    CM_TURN_TRUE(INFO, check, "pdu->VehSpdAvg:  %f, pdu->LNonDrvnWhlRotlDircn: %d ,pdu->RNonDrvnWhlRotlDircn: %d , pdu->LDrvnWhlRotlDircn : %d , pdu->RDrvnWhlRotlDircn : %d , pdu->StrgWhlAngGrd : %f  pdu->EPTAccelActuPos :%f ",
    pdu->VehSpdAvg,pdu->LNonDrvnWhlRotlDircn,pdu->RNonDrvnWhlRotlDircn,pdu->LDrvnWhlRotlDircn,pdu->RDrvnWhlRotlDircn,std::fabs(pdu->StrgWhlAngGrd),pdu->EPTAccelActuPos);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsFollowCPActiveWithCP, (), {
    CmResult check = MREG_VAL_GET(FollowCPReport).follow_car_active;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLatestLaneChangePointDowngradeWithCP, (), {
    CmResult check = MREG_VAL_GET(is_latest_lane_change_point_downgrade);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(Is2VFailSafeNeedWarning, (), {
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    CmResult check_front_far =
        (all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end()) &&
        (all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).failsafe_20_frameswarning == "fs_warning");
    CmResult check_front_wide =
        (all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end()) &&
        (all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).failsafe_20_frameswarning == "fs_warning");
    CmResult check = check_front_far || check_front_wide;

    CM_TURN_TRUE(WARN, check, "camera(front_far:%d, front_wide:%d)",
                 (bool)check_front_far, (bool)check_front_wide);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(Is4V4RSensorSetOK, (), {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsFullyOK() &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;

    
    if (result.result() != check.result()) {
        result = check;
        if (!(bool)result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns false.FSDRSts:%d,RSDRSts:%d,camera(right_rear:%lu, "
                    "left_rear:%lu, left_fisheye:%lu, right_fisheye:%lu).",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns false.FSDRStss:%d,RSDRSts:%d,camera_status_valid is "
                    "false.",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(Is6V5RSensorSetFullyOK, () , {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsFullyOK() &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    if (result.result() != check.result()) {
        result = check;
        if (!result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera(front_far:%lu,front_wide:"
                    "%lu,"
                    "right_rear:%lu,left_rear:%lu,left_fisheye:%lu,right_fisheye:%lu).",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera_status_valid is false.",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF( Is6V5RSensorSetOKForEnterHnp, () , {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsHardwareOK() &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    if (result.result() != check.result()) {
        result = check;
        if (!(bool)result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera(front_far:%lu,front_wide:"
                    "%lu,"
                    "right_rear:%lu,left_rear:%lu,left_fisheye:%lu,right_fisheye:%lu).",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera_status_valid is false.",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF( Is9V5RSensorSetOK, () , {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_MID) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsFullyOK() &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    if (result.result() != check.result()) {
        result = check;
        if (!(bool)result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera(front_far:%lu,front_wide:"
                    "%lu,right_front:%lu,left_front:%lu,right_rear:%lu,left_rear:%lu,rear_mid:%lu,"
                    "left_fisheye:%lu,right_fisheye:%lu).",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera_status_valid is false.",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF( Is7V4RSensorSetOK, () , {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_MID) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsFullyOK() && 
                 ((MREG_VAL_GET(rearmidcam_failspeed) && (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() <= 5.0))? true : all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).IsFullyOK())
                 &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsFullyOK() &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    if (result.result() != check.result()) {
        result = check;
        if (!(bool)result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FSDRFltSts:%d,FRDRFltSts:%d,camera("
                    "right_front:%lu,left_front:%lu,right_rear:%lu,left_rear:%lu,rear_mid:%lu,"
                    "left_fisheye:%lu,right_fisheye:%lu).",
                    __FUNCTION__,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FSDRFltSts:%d,FRDRFltSts:%d,camera_status_valid is false.",
                    __FUNCTION__,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF( Is6VSensorSetOK, () , {
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsHardwareOK();
    return check;
})

CM_DEF( Is5RSensorSetOK, () , {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    return check;
})

CM_DEF( Is6V5RSensorSetOK, () , {
    static CmResult result = true;
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFullyOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsHardwareOK() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsHardwareOK() &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts & 0x02) == 0x00;
    if (result.result() != check.result()) {
        result = check;
        if (!(bool)result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera(front_far:%lu,front_wide:"
                    "%lu, right_rear:%lu, left_rear:%lu, left_fisheye:%lu, right_fisheye:%lu).",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts,
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                    all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
            } else {
                MFF_LOG_WARN(
                    "%s check turns "
                    "false.FDRFltSts:%d,FSDRFltSts:%d,FRDRFltSts:%d,camera_status_valid is false.",
                    __FUNCTION__, MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FSDRSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RSDRSts);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsFTPEgoposeErrorTriggered, (), {
    CmResult check = MREG_VAL_GET(ftp_egopose_error);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsControlEgoposeErrorTriggered, (), {
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_CONTROLLER;
    CmResult check = reports.find(node_type) != reports.end() &&
        reports.at(node_type).status != node_status::Status::RUNNING &&
        reports.at(node_type).detail_status == static_cast<node_status::DetailStatus>(0xBA10);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsControlPlanningMsgErrorTriggered, (), {
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_CONTROLLER;
    CmResult check = reports.find(node_type) != reports.end() &&
        reports.at(node_type).status != node_status::Status::RUNNING &&
        reports.at(node_type).detail_status == static_cast<node_status::DetailStatus>(0xBA12);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsPlanningEgoposeErrorTriggered, (), {
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = static_cast<node_status::NodeType>(0x0021); // node_status::NodeType::MODULE_PLANNING_APA;
    CmResult check = reports.find(node_type) != reports.end() &&
        reports.at(node_type).status != node_status::Status::RUNNING &&
        reports.at(node_type).detail_status == static_cast<node_status::DetailStatus>(0xB110);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // 20220930 hack the result but record it by log until the planning checker is steady
    return false;
})

CM_DEF(IsNpLimitedMsg, (), {
    CmResult check = CM(IsCurrentInPilotActiveState)() && (CM(IsUNPSwitchOn)() || CM(IsHNPSwitchOn)())  && !CM(IsMapOddValid)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    
    return false;
})

CM_DEF(IsAPAMafErrorTriggered, (), {
    return CM(IsFTPEgoposeErrorTriggered)() ||
           CM(IsControlEgoposeErrorTriggered)() ||
           CM(IsPlanningEgoposeErrorTriggered)() ||
           CM(IsControlPlanningMsgErrorTriggered)() ||
           CM(IsUSSSequenceError)() ||
           CM(IsParkingFusionNOK)() ||
           CM(IsDDParkingFusionNOK)() ||
           CM(IsParkingFusionHeartBeatError)() ||
           CM(IsDDParkingFusionHeartBeatError)();
})

// NONE = 0, SHIFT_IN_PROGRESS = 1, OVERRIDE = 2, ROTARY_LOW = 3, ROTARY_PARK = 4, VEHICLE = 5,
CM_DEF(IsGearIntervened, () , {
    CmResult check = MREG_VAL_GET(current_timestamp_ns) <
                         MREG_VAL_GET(chassis_report_widget)->GetGearReportTimeStampNS() + SEC_TO_NS &&
                 MREG_VAL_GET(chassis_report_widget)->GetGearRejectValue() == 2;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsFunctionSuppressed, () , {
    // set suppress_ai_function true when the online calibration case 3/4 is triggered, ai function
    // is forbidden unless reset the ipd;
    CmResult check = MREG_VAL_GET(suppress_ai_function);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHNPNaviReroutingTimeout, (), {
    const auto &timeout_us =
        MREG_VALMEM_GET(mff_config, pilot.odd.hnp_navi_rerouting_wait_time_sec) * 1000000;
    CmResult check = MREG_VAL_GET(current_timestamp_us) >
                 MREG_VAL_GET(navigation_rerouting_time_us) + static_cast<uint64_t>(timeout_us);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPNaviReroutingTimeout, (), {
    const auto &timeout_us =
        MREG_VALMEM_GET(mff_config, pilot.odd.unp_navi_rerouting_wait_time_sec) * 1000000;
    CmResult check = MREG_VAL_GET(current_timestamp_us) >
                 MREG_VAL_GET(navigation_rerouting_time_us) + static_cast<uint64_t>(timeout_us);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsHNPFakeReady, (), {
    CmResult check = (!CM(IsHdmapHnpRetainLaneChangePointMissed)() || !CM(IsDdldHnpRetainLaneChangePointMissed)()) && 
                 CM(IsExecutorECUOK)(FunctionMode::HNP, true) &&
                 CM(Is4V4RSensorSetOK)() &&
                 //!CM(Is7V4RCameraErrorOvertime)() &&
                 !CM(IsMapOddWithinThreshold)(FunctionMode::HNP) &&
                 !CM(IsDistanceToSplitMergeWithinThreshold)() &&
                 !CM(IsLaneChangeOnGoing)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsHandsOffLevelAReset, (), {
    auto check = MREG_VALMEM_GET(warning_report, hands_on_time_counter) > 0.1;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHandsOffLevelBReset, (), {
    auto check = (MREG_VALMEM_GET(warning_report, warning_reason) != 3 &&
                        MREG_VALMEM_GET(warning_report, hands_on_time_counter) > 0.1) ||
                  (MREG_VALMEM_GET(warning_report, warning_reason) == 3 &&
                        (MREG_VALMEM_GET(warning_report, hands_on_time_counter) > 2.0 ||
                            CM(IsDriverOvertake)()));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHandsOffLevelCReset, (), {
    auto check = (MREG_VALMEM_GET(warning_report, warning_reason) != 3 &&
                    MREG_VALMEM_GET(warning_report, hands_on_time_counter) > 0.1) ||
                  (MREG_VALMEM_GET(warning_report, warning_reason) == 3 &&
                    (MREG_VALMEM_GET(warning_report, hands_on_time_counter) > 2.0 ||
                        CM(IsDriverOvertake)()));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsInStandStillWait, (), { return MREG_VAL_GET(in_standstill_wait) || MREG_VAL_GET(in_force_stop_standstill_wait); })

CM_DEF(IsInUNPAutoLaneChange, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    auto check = false;

    if (info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_CONE_BUCKET) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_VEHICLE) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_VRU) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AUTO) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_GAPS) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_RIGHTMOST_LANE) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::AVOID_BUS_LANE) ||
        info.hmi_lane_change_type == static_cast<uint32_t>(MFF_MCORE::NPPlanningHMILaneChangeType::OVERTAKING)) {
        check = true;
    }
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEnterDdldUnpSatisfied, (), {
    // if (ENABLE(pilot, sdnp)) {
    if(true){
        return ((CM(IsCurrentDrivingOnUrban)() && CM(IsUNPSwitchOn)() &&
                 CM(IsEnterSdNpOnUrbanReady)()) ||
                (CM(IsCurrentDrivingOnHighway)() && CM(IsHNPSwitchOn)() &&
                 CM(IsEnterSdNpOnHighwayReady)())) &&
               CM(IsNpQuickSwitchOn)() && CM(IsEnterSdNpCommonReady)();
    } else {
        return CM(IsUNPSwitchOn)() && CM(IsNpQuickSwitchOn)() && CM(IsEnterDdldUnpReady)();
    }
})



CM_DEF(IsEnterDdldUnpReady, (), {
    const auto& cm = CFG_GET(pilot.unp.ddld.active.cm);
    const auto &cm_feature_mode = CFG_GET(pilot.unp.ddld.active);
    auto check =
        !CM(FmDenyNP)() && 
        !CM_ENABLE(IsPilotEnterCrossingLane, cm)() &&
        !CM_ENABLE(IsBackSlide, cm)() &&
        !CM_ENABLE(IsEPBApplied, cm)() &&
        CM_ENABLE(IsDriverBeltOk, cm)() &&
        !CM_ENABLE(IsNonAPFunctionActivated, cm)() &&
        !CM_ENABLE(IsFTPEgoposeErrorTriggered, cm)() &&
        !CM_ENABLE(IsDuringCPLaneChange, cm)() &&
        !CM_ENABLE(IsInStandStillWait, cm)() &&
        !CM_ENABLE(IsPilotEnterAbnormalWidth, cm)() &&
        !CM_ENABLE(IsHazardLightOn, cm)() &&
        CM_ENABLE(IsNotDriverBraking, cm)() &&
        !CM_ENABLE(NeedWait, cm)() && 
        CM_ENABLE(IsHODStatusOK, cm)() &&
        CM_ENABLE(IsMapOddValid, cm)() &&
        !CM_ENABLE(IsAbnormalLatAcceleration, cm)() &&
        CM_ENABLE(IsGearDriveApplied, cm)() &&
        CM_ENABLE(IsEspSwOn, cm)() &&
        CM_ENABLE(IsFrontWiperOK, cm)() &&
        CM_ENABLE(IsDoorClosed, cm)() &&
        CM_ENABLE(IsDriverSteeringTorqueWithinThreshold, cm)() &&
        CM_ENABLE(IsNavigationOn, cm)() &&
        CM_ENABLE(IsRoutingComplete, cm)() &&
        !CM_ENABLE(IsFunctionSuppressed, cm)() &&
        !CM_ENABLE(IsDCFunctionalSafetyTriggered, cm)() &&
        CM_ENABLE(IsEPSResponseStatusOK, cm)() &&
        CM_ENABLE(IsIPDStatusOK, cm)() &&
        !CM_ENABLE(IsAutoHoldActive, cm)() &&
        CM_ENABLE(IsPilotIBSStatusOK, cm)() &&

        CM_ENABLE(IsUnpSteeringAngleWithinThreshold, cm)() &&
        CM_ENABLE(IsUnpActivationSpeedWithinThreshold, cm)() &&
        !CM_ENABLE(IsDdldUnpMapOddWithinThreshold, cm)() &&
        CM_ENABLE(IsSDUNPLocalizationOnMap, cm)() &&
        CM_ENABLE(IsUNPOnRoute, cm)() &&
        ((CM_ENABLE(IsCurrentDrivingOnUrban, cm)() &&!CM_ENABLE(IsBeyondUrbanBoundary, cm)()) ||
        (CM_ENABLE(IsNearRampStart, cm)() && !CM_ENABLE(IsHasExitedRamp, cm)())) &&
        !CM_ENABLE(IsUnpPlanningDiagInfoFault, cm)() &&
        CM_ENABLE(Is9V5RSensorSetOK, cm)() &&
        CM_ENABLE(IsLidarSensorSetOK, cm)() &&
        !CM_ENABLE(IsCurrentInInteraction, cm)() &&
        CM_ENABLE(IsActivationSpeedWithinThd, cm)(true, false) &&
        !CM_ENABLE(IsChargingConnect, cm)() &&
        CM_ENABLE(IsEcdTempStatusOk, cm)() &&
        CM_ENABLE(IsAirBagOk, cm)() &&
        CM_ENABLE(IsPilotDriveModeOk, cm)() &&
        !CM_ENABLE(IsMebActive, cm)() &&
        CM_ENABLE(IsBSDNormal, cm)() &&
        !CM_ENABLE(IsLssHarzardWarningLightsOn, cm)(LssTypeId::LDWP) &&
        !CM_ENABLE(IsCreepModeEnter, cm)() &&
        !CM_ENABLE(IsPilotEpsConfirmFault, cm)() &&
        CM_ENABLE(IsHNPFunctionEnable, cm)(false) &&
        CM_ENABLE(IsMDCanEnterFunction, cm)(FunctionMode::HNP) &&
        !CM_ENABLE(IsELKActive, cm)() &&
        CM_ENABLE(IsSteerRotateSpeedValid, cm)() &&
        !CM_ENABLE(IsLaneBoundaryMissingWithCPUnactivate, cm)() &&
        !CM_ENABLE(IsUNPEnterLaneChangePointMissed, cm)() &&
        !CM_ENABLE(IsDestinationWithinThreshold, cm)() &&
        CM_ENABLE(IsMirrorUnfold, cm)() &&
        CM_ENABLE(IsDriverNoDistractAndTired, cm)()&&
        !CM_ENABLE(IsCancelNaviLaneChangeSuccess, cm)() &&
        // !CM_ENABLE(IsPilotEnterAbnormalWidth, cm)() &&
        CM_ENABLE(IsMDCanEnterUnp, cm)() && !CM_ENABLE(FeatureModeDenyDDLDUnp, cm_feature_mode)() &&
        !CM_ENABLE(IsChangeToOffRouteLaneSuccess, cm)() &&
        !CM_ENABLE(IsCancelIntersectionTurnSuccess, cm)() &&
        !CM_ENABLE(IsUNPPlanningFaultDowngrade, cm)() &&
        CM_ENABLE(IsUNPDDLDAvailable, cm)() &&
        !CM_ENABLE(IsInTidalOrReversibleLane, cm)() &&
        !CM_ENABLE(FeatureModeDenyUnp, cm_feature_mode)() &&
        !CM_ENABLE(IsDDLDUNPUmatchInhibit, cm)() &&
        !CM_ENABLE(IsUNPLatJerkInhibitActive, cm)() &&
        !CM_ENABLE(IsUNPRouteDeparture, cm)() &&
        !CM_ENABLE(IsUNPNearNextGuidanceInhibitActive, cm)() &&
        CM(IsEnterUnpSatisfiedExtension)() && CM_ENABLE(IsHandsOn, cm)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsRetainDdldHnpReady, (), {
    const auto& cm = CFG_GET(pilot.hnp.ddld.deactive.cm);
    auto check =
        !CM_ENABLE(IsNavigationOFF, cm)() &&
        !CM_ENABLE(IsPilotRetainAbnormalWidth, cm)() &&
        CM_ENABLE(IsGearDriveApplied, cm)() &&
        !CM_ENABLE(IsEPBApplied, cm)() &&
        CM_ENABLE(IsEspSwOn, cm)() &&
        !CM_ENABLE(IsDriverBeltErrorOvertime, cm)() &&
        CM_ENABLE(IsDriverBeltOkForRetainPilot, cm)() &&
        CM_ENABLE(IsFrontWiperOK, cm)() &&
        !CM_ENABLE(IsNonAPFunctionActivated, cm)() &&
        CM_ENABLE(IsIPDStatusOK, cm)() &&
        CM_ENABLE(IsDoorStatusOK, cm)() &&
        !CM_ENABLE(IsTakeOverNeeded, cm)() &&
        !CM_ENABLE(IsAbnormalLatAcceleration, cm)() &&
        CM_ENABLE(IsRoutingComplete, cm)() &&
        !CM_ENABLE(IsCameraErrorOvertime, cm)() &&
        !CM_ENABLE(IsRadarErrorOvertime, cm)() &&
        !CM_ENABLE(IsFunctionSuppressed, cm)() &&
        !CM_ENABLE(IsFTPEgoposeErrorTriggered, cm)() &&
        !CM_ENABLE(IsDCFunctionalSafetyTriggered, cm)() &&
        CM_ENABLE(IsMapOddValid, cm)() &&
        !CM_ENABLE(IsPilotRetainCrossingLane, cm)() &&
        CM_ENABLE(IsPilotIBSStatusOK, cm)() &&
        !CM_ENABLE(IsHODErrorNeedQuitToACC, cm)() &&
        CM_ENABLE(IsHnpExecutorECUOK, cm)() &&

        !CM_ENABLE(IsBackSlide, cm)() &&
        CM_ENABLE(IsHNPOnRoute, cm)() &&
        CM_ENABLE(IsHnpActivationSpeedWithinThreshold, cm)() &&
        CM_ENABLE(IsHODStatusOK, cm)() &&
        (!CM_ENABLE(IsMapOddNeedQuit, cm)() || CM_ENABLE(IsLaneChangingBeforeDestinationOrToll, cm)()) &&
        !CM_ENABLE(IsDdldHnpRetainLaneChangePointMissed, cm)() &&
        CM_ENABLE(IsCurrentDrivingOnHighway,cm)() &&
        !CM_ENABLE(IsHNPDiagFaultCauseDegration, cm)() &&
        CM_ENABLE(IsHNPDDLDAvailable, cm)() &&
        CM_ENABLE(IsDDLDLocalizationOnMap, cm)() &&
        !CM_ENABLE(IsEPSFailure, cm)() &&
        //CM_ENABLE(Is4V4RSensorSetOK, cm)() &&
        !CM_ENABLE(Is7V4RCameraErrorOvertime,cm)() &&
        CM(IsRetainHnpSatisfiedExtension)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;

})


CM_DEF(IsRetainUNPFakeReady, (), {
    CmResult check = !CM(IsNavigationOFF)() && CM(IsUNPFakeReady)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsEnterHNPFakeReady, (), {
    CmResult check = CM(IsHNPFakeReady)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRetainHNPFakeReady, (), {
    CmResult check = !CM(IsNavigationOFF)() && CM(IsHNPFakeReady)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPFakeReady, (), {
    return false;
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = !CM(IsUNPFakeLaneChangePointMissed)() && CM(IsExecutorECUOK)(FunctionMode::UNP, true) &&
                 (CM(IsCurrentDrivingOnHighway)() ? CM(Is4V4RSensorSetOK)(): CM(Is9V5RSensorSetOK)()) && CM(IsLidarSensorSetOK)() &&
                 (MREG_VAL_GET(np_mode_switch_info).current_unp_mode == NPRunningMode::DDLD ?
                    !CM(IsDdldUnpMapOddWithinThreshold)() : !CM(IsHdmapUnpMapOddWithinThreshold)()) &&
                 !CM(IsDistanceToStoplineWithinThreshold)() &&
                 !CM(IsDistanceToSplitMergeWithinThreshold)() &&
                 !CM(IsNPModeSwitchProcessing)() &&
                 !CM(IsLaneChangeOnGoing)()  && (info.distance_to_intersection_stop_line_all > 200);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEnterUNPFakeReady, (), {
    CmResult check = CM(IsUNPFakeReady)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDdldUnpMapOddWithinThreshold, (), {
    if (!CM(IsMapOddValid)()) return false;
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    int32_t odd_distance = config.pilot.odd.unp_odd_inhibit_distance_m;
    const auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
    const auto& sd_unp_open_odd_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.sd_unp_open_odd_type_list);
    auto check = std::find_if(odd_events.begin(), odd_events.end(), [odd_distance, ignore_odd_close_type_list, sd_unp_open_odd_type_list](auto odd) {
                    if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                           (std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), static_cast<int>(odd.type.value)) == sd_unp_open_odd_type_list.end()) &&
                            odd.end_distance > 0 && odd.distance < odd_distance) {
                        MFF_LOG_DEBUG("%s check turns true, odd.distance: %d odd.type: %d", __FUNCTION__, odd.distance, static_cast<int>(odd.type.value));
                        return true;
                    } else {
                        return false;
                    }
                }) != odd_events.end();

    
    CM_TURN_TRUE(INFO, check, " threshold: (%d)", odd_distance);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsAutoHoldActive, (), {
    return MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AutoHoldSysSts == 1;
})

CM_DEF(IsACCAutoToCPReady, (uint64_t acc_enter_time), {
    const uint64_t now_ns = NOW_NS;
    static uint64_t last_unready_timestamp_ns = now_ns;
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    const auto &config = CFG_GET(pilot.odd.acc_to_cp);
    uint64_t debounce_time = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)?0:config.debounce_time_sec * SEC_TO_NS;
    uint64_t cooldown_time = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)?0:static_cast<uint64_t>(config.cooldown_time_sec * SEC_TO_NS);
    double max_steering_torque = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)? config.max_steering_torque_hmo : config.max_steering_torque;
    double max_steering_angular_velocity = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)? config.max_steering_angular_velocity_hmo : config.max_steering_angular_velocity;
    CmResult cp_ok = CM(IsEnterCpSatisfied)();
    CmResult check = cp_ok && std::fabs(pdu->DrvrStrgDlvrdToq) < max_steering_torque &&
                 std::abs(pdu->StrgWhlAngGrd) < max_steering_angular_velocity &&
                 pdu->ClstrDspdVehSpd >= config.min_speed_kph && !CM(IsLampSignalON)() &&
                 MREG_VAL_GET(current_timestamp_s) < MREG_VAL_GET(throttle_override_started_sec) +
                                                         config.throttle_override_time_sec &&
                 !MREG_VAL_GET(acc_request_by_user) && !CM(IsACCAutoToSDUNPReady)(acc_enter_time);
    if (!check) {
        last_unready_timestamp_ns = now_ns;
    } else {
        // (进入ACC且满足CP条件)持续3s才自动升级CP
        check = now_ns - last_unready_timestamp_ns > debounce_time &&
                now_ns - acc_enter_time > cooldown_time;
    }

    MFF_LOG_IF(INFO, check, "%s: %lu :%lu %lu %f %f", __FUNCTION__, now_ns,
               last_unready_timestamp_ns, acc_enter_time, std::fabs(pdu->DrvrStrgDlvrdToq),
               MREG_VALMEM_GET(lane_info, distance_to_ego_lane_center_m));
    return check;
})

CM_DEF(IsACCAutoToSDUNPReady, (uint64_t acc_enter_time), {
    const uint64_t now_ns = NOW_NS;
    static uint64_t last_unready_timestamp_ns = now_ns;
    const auto &config = CFG_GET(pilot.odd.acc_to_cp);
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    uint64_t debounce_time = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)?0:config.debounce_time_sec * SEC_TO_NS;
    uint64_t cooldown_time = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)?0:static_cast<uint64_t>(config.cooldown_time_sec * SEC_TO_NS);
    double max_steering_torque = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)? config.max_steering_torque_hmo : config.max_steering_torque;
    double max_steering_angular_velocity = MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)? config.max_steering_angular_velocity_hmo : config.max_steering_angular_velocity;
    CmResult sdunp_ok = CM(IsEnterDdldUnpSatisfied)();
    CmResult bom_ok = !CM(IsBOMActived)();
    auto check = sdunp_ok && bom_ok && std::fabs(pdu->DrvrStrgDlvrdToq) < max_steering_torque &&
                 std::abs(pdu->StrgWhlAngGrd) < max_steering_angular_velocity &&
                 pdu->ClstrDspdVehSpd >= config.min_speed_kph && !CM(IsLampSignalON)() &&
                 MREG_VAL_GET(current_timestamp_s) < MREG_VAL_GET(throttle_override_started_sec) +
                                                         config.throttle_override_time_sec &&
                 !MREG_VAL_GET(acc_request_by_user);;
    if (!static_cast<bool>(check)) {
        last_unready_timestamp_ns = now_ns;
    } else {
        // (进入ACC且满足SDUNP条件)持续3s才自动升级SDUNP
        check = now_ns > last_unready_timestamp_ns + debounce_time &&
                now_ns > acc_enter_time + cooldown_time;
    }

    MFF_LOG_IF(INFO, check, "%s: %lu :%lu %lu %f %f", __FUNCTION__, now_ns,
               last_unready_timestamp_ns, acc_enter_time, std::fabs(pdu->DrvrStrgDlvrdToq),
               MREG_VALMEM_GET(lane_info, distance_to_ego_lane_center_m));
    return check;
})

CM_DEF( IsStandstillWait, (bool activated) , {
    auto extra_check = activated ? false
                                 : (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AutoHoldSysSts == 1 ||
                                    MREG_VALMEM_GET(vehicleservice_info, brake) != 0);
    CmResult check = CM(IsVehicleStationary)() && !CM(IsCurrentInHNPActiveState)() && !CM(IsCurrentInUNPActiveState)() &&
                 ((MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(stationary_started_sec) >
                      MREG_VALMEM_GET(mff_config, pilot.max_follow_stop_time_sec) ||
                  !CM(IsFrontPassengerDoorsClosed)() ||
                  !CM(IsRearRightDoorsClosed)() ||
                  !CM(IsRearLeftDoorsClosed)() ||
                  CM(IsStoppedByTrafficCone)() || CM(IsCIPVLost)() || extra_check ||
                  CM(IsTrafficLightNotStraightNeedForceStop)() || CM(IsTrafficLightStraightNeedForceStop)()) ||
                  ((MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1) &&
                  MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0 &&
                  MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_occlusion) == 1) ||
                  MREG_VALMEM_GET(start_stop_reminder_report, forcestopflag) == 1);

    CM_TURN_TRUE(INFO, check, "%f, %d, %d, %d, %d, %d, %d, %d",
                 MREG_VAL_GET(stationary_started_sec),
                 MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtPsngDoorOpenSts,
                 MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLDoorOpenSts,
                 MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RRDoorOpenSts,
                 uint8_t(activated),
                 uint8_t(MREG_VALMEM_GET(obstacle_info, has_vru_ahead)),
                 MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AutoHoldSysSts,
                 MREG_VALMEM_GET(vehicleservice_info, brake));
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHandsOn, () , {
    CmResult check = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->HODDetnSts == 0x2;

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->HODDetnSts);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHODStatusOK, () , {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.HODSts & 0x01) == 0x00;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF( IsIPDStatusOK, () , {

    // CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDHWSts & 0x01) == 0x00 &&
    //              (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSWSts & 0x01) == 0x00;
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x01) == 0x00;

    static bool hardware_result = true;
    bool hardware_check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts & 0x04) == 0x00;
    if (hardware_result != hardware_check) {
        hardware_result = hardware_check;
        if (!hardware_result) {
            MFF_LOG_WARN("IPDhardware check turns false: %d.",
                         MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts);
        } else {
            MFF_LOG_INFO("IPDhardware check turns true.");
        }
    }


    CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IPDSts);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDCFunctionalSafetyTriggered, () , {
    return CM(IsDCParkingSafetyTriggered)() || CM(IsDCHighwaySafetyTriggered)();
})

CM_DEF(IsDCHighwaySafetyTriggered, () , {
    //AIPltSafeSts, Bcar change to Dt_RECORD_VMSSafeToMFF.CrashInfo.reserved3[1]
    CmResult check = (MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[1] & 0x1000000) == 0x1000000;

    CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[1]);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDCParkingSafetyTriggered, () , {
    //AIPkSafeSts,Bcar change to Dt_RECORD_VMSSafeToMFF.CrashInfo.reserved3[0]
    CmResult check = (MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[0] & 0x1000000) == 0x1000000;

    CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[0]);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsParkingFunctionalSafetyTriggered, () , {
    CmResult check =  MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[2] != 0;

    CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->CrashInfo.reserved3[2]);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsMFFFunctionalSafetyTriggered, (), {
    //adapter to bcar
    // return CM(IsDCFunctionalSafetyTriggered)() &&
    //        (MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved4[1] & 0x04) == 0x04;
    return false;
})

CM_DEF(IsControlFunctionalSafetyTriggered, (), {
    //adapter to bcar
    // return CM(IsDCFunctionalSafetyTriggered)() &&
    //        (MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal)->reserved4[1] & 0x08) == 0x08;
    return false;
})

CM_DEF( IsIBSStatusOK, (RunningMode flag) , {
    CmResult check = (flag == RunningMode::PILOT &&
                  (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00) ||
                 (flag == RunningMode::PARKING_APA &&
                  (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x02) == 0x00) ||
                 (flag != RunningMode::PILOT && flag != RunningMode::PARKING_APA);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "%d", MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts);
    return check;
})

CM_DEF( IsExecutorShakeHandsOFF, (FunctionMode mode) , {

    CmResult check = ((mode == FunctionMode::CP || mode == FunctionMode::HNP || mode == FunctionMode::UNP) &&
                  (MREG_VALMEM_GET(L_controller_info, eps_pilot_resp) == 0 ||
                   MREG_VALMEM_GET(L_controller_info, eps_pilot_resp) == 2 ||
                   MREG_VALMEM_GET(L_controller_info, eps_pilot_resp) == 3 ||
                   MREG_VALMEM_GET(L_controller_info, eps_pilot_resp) == 5)) ||
                 (mode != FunctionMode::CP && mode != FunctionMode::HNP && mode != FunctionMode::UNP);

    
    CM_TURN_TRUE(INFO, check, "check %d, mode is:%d from topic:/controller/info,eps_pilot_resp: %d",
        (bool)check, (int)mode, MREG_VALMEM_GET(L_controller_info, eps_pilot_resp));
    CM_TURN_FALSE(WARN, check, "");

    MFF_LOG_DEBUG(
                "%s,check %d, mode is:%dfrom topic:/controller/info,eps_pilot_resp: %d, ",
                __FUNCTION__,(bool)check, (int)mode, MREG_VALMEM_GET(L_controller_info, eps_pilot_resp));
    return check;


})

CM_DEF( IsExecutorShakeHandsOK, (FunctionMode mode) , {
    // only do handshake check for specified mode
    // 0x0=Initial, 0x1=Active, 0x2=Failure, 0x3=ECU invalid, 0x4= In the process, 0x5=RespTimout

    CmResult check =
        ((mode == FunctionMode::CP || mode == FunctionMode::HNP || mode == FunctionMode::UNP) &&
         MREG_VALMEM_GET(L_controller_info, eps_pilot_resp) == 0x01) ||
        (mode == FunctionMode::APA &&
         ((MREG_VALMEM_GET(L_controller_info, eps_parking_resp) == 0) ||
          (MREG_VALMEM_GET(L_controller_info, eps_parking_resp) == 1) ||
          (MREG_VALMEM_GET(L_controller_info, eps_parking_resp) == 4)) &&
         ((MREG_VALMEM_GET(L_controller_info, ibs_parking_resp) == 0) ||
          (MREG_VALMEM_GET(L_controller_info, ibs_parking_resp) == 1) ||
          (MREG_VALMEM_GET(L_controller_info, ibs_parking_resp) == 4)) &&
         ((MREG_VALMEM_GET(L_controller_info, imcu_parking_resp) == 0) ||
          (MREG_VALMEM_GET(L_controller_info, imcu_parking_resp) == 1) ||
          (MREG_VALMEM_GET(L_controller_info, imcu_parking_resp) == 4)) &&
         ((MREG_VALMEM_GET(L_controller_info, scu_resp) == 0) ||
          (MREG_VALMEM_GET(L_controller_info, scu_resp) == 1) ||
          (MREG_VALMEM_GET(L_controller_info, scu_resp) == 4)) &&
          (!MREG_VALMEM_GET(L_controller_info, is_vms_resp_timeout))) ||
        (mode != FunctionMode::CP && mode != FunctionMode::HNP && mode != FunctionMode::UNP && mode != FunctionMode::APA);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "%d, %d, %d, %d, %d",
                  MREG_VALMEM_GET(controller_info, eps_pilot_resp),
                  MREG_VALMEM_GET(controller_info, eps_parking_resp),
                  MREG_VALMEM_GET(controller_info, ibs_parking_resp),
                  MREG_VALMEM_GET(controller_info, imcu_parking_resp),
                  MREG_VALMEM_GET(controller_info, scu_resp));
    return check;
})


CM_DEF(IsKeepErrorLightOff, (FunctionMode flag), {
    CmResult check = true;

    if (flag == FunctionMode::ACC || flag == FunctionMode::CP || flag == FunctionMode::HNP) {
        check = !CM(IsFrontRadarFault)() && !CM(IsFrontCameraInFault)();
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.ICCFltSts & 0x04) == 0x00 &&
        // MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.SDMFltSts == 0x00 &&
        // MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.MainPwrFltSts == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.IMCUFltSts & 0x04) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.IBSFltSts & 0x04) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.EPSSASFltSts & 0x04) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.SCUFltSts & 0x01) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.BCMFltSts & 0x01) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.ICMFltSts & 0x01) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.IMUFltSts & 0x01) == 0x00 &&
        // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.DMSFltSts & 0x01) == 0x00;
    } else if (flag == FunctionMode::LDWP) {
        check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00;
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00 &&
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00 &&
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
                // (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00;
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEPSResponseStatusOK, (),{
    CmResult check = (MREG_VALMEM_GET(vehicleservice_info, EPSAIPltAngRespStsInh) & 0x02) == 0x00;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEPSFailure, (),{
    CmResult check = MREG_VALMEM_GET(vehicleservice_info, EPSAIPltAngRespStsInh) == 0x10;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsIMUStatusOK, (), {

    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) == 0x00;
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// Only for Lacar, Do not check IMUFltSts for old version IMU
CM_DEF(IsIMUNeedCheck, (), {
    const auto &version = MREG_VALMEM_GET(sensor_service_info_report, version);
    const auto &least_new_version = CFG_GET(pilot.IMU_least_new_version);
    // IMU版本(uint16_t) >= 0x1E 时为新版本，需要检查 IMUFltSts，反之则不需要检查
    CmResult check = (version >= least_new_version);

    CM_TURN_TRUE(WARN, check, "version: %x", version);
    CM_TURN_FALSE(INFO, check, "version: %x", version);
    return check;
})

CM_DEF(IsExecutorECUOK,(FunctionMode flag, bool is_need_upgrade), {
    static CmResult result = true;
    CmResult check = true;

    if (flag == FunctionMode::ACC) {
        check =
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00 &&
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts == 0x00 &&
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
            (!is_need_upgrade || (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00) &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) == 0x00 &&
            (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) == 0x00;
    } else if (flag == FunctionMode::CP) {
        check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00 &&
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts == 0x00 &&
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
                (!is_need_upgrade || (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00) &&
                (!is_need_upgrade || (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00) &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) == 0x00&&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) == 0x00;
    } else if (flag == FunctionMode::HNP || flag == FunctionMode::UNP) {
        check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00 &&
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts == 0x00 &&
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
                (!is_need_upgrade || (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00) &&
                (!is_need_upgrade || (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00) &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts & 0x01) == 0x00;
    } else if (flag == FunctionMode::APA) {
        bool is_eps_ok = true;
        bool is_rpa_bpeps_ok = true;
        bool is_lpnp_executor_ok = true;
        if ((!CM(IsAPAEnterParkingWithBrake)() && (CM(IsCurrentInAPAParkingIn)() || CM(IsCurrentInAPAParkingOut)() ||
            CM(IsCurrentInAPAParkingPaused)()))||
            MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_PAUSE) ||
            MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE) ||
            (CM(IsCurrentInRADSActive)() && !CM(IsRADSEnterParkingWithBrake)()) ||
            (CM(IsCurrentInRADSPaused)() && !CM(IsRADSEnterParkingWithBrake)()) ||
            !MREG_VAL_GET(nsp_planning_is_ok_with_brake) ||
            (MREG_VALMEM_GET(lpnp_report, is_cruising_autodrive) && 
            CM(IsLpnpParkingModeCruising)())) {
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x02) != 0x00 ||
                // INHIBIT = 0, AVAILABLE = 1, ACTIVE = 2, ABORT = 3, REPLY_FOR_CONTROL = 4,
                // RESERVE1 = 5, RESERVE2 = 6, FAILURE = 7, RESERVE3 = 8,
                // MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 0 || // comment out for new
                // aurix
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 3 ||
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 7 )) {
                MFF_LOG_INFO("APA: eps failure! EPSSts:%d, reserved[0]:%d",
                             MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts,
                             MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0]);
                is_eps_ok = false;
            }
        } else {
            if ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x02) != 0x00) {
                is_eps_ok = false;
                MFF_LOG_INFO("set is_eps_ok false");
            }
        }

        if(CM(IsInRPAState)()){
            is_rpa_bpeps_ok = ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts & 0x01) == 0x00);
        }
        if(CM(IsLpnpParkingModeMapping)() || CM(IsLpnpParkingModeCruising)()){
            is_lpnp_executor_ok = ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts & 0x01) == 0x00 &&
                                   (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x02) == 0x00);
        }
        check = (is_eps_ok && (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00 &&
                 MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts & 0x02) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts & 0x01) == 0x00 &&
                 is_rpa_bpeps_ok && is_lpnp_executor_ok);
                //  (CM(IsApaModeRpaIn)() && (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts & 0x01) == 0x00));//RPA mode check bpeps normal

    } else if (flag == FunctionMode::LDWP) {
        check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x01) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x04) == 0x00 &&
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts & 0x01) == 0x00;
    }

    if ((bool)result != (bool)check) {
        result = check;
        if((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts != 1 &&
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts != 0) ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts != 0 ||
            MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts != 0){
            if (!result) {
                MFF_LOG_WARN("%s check turns false.flag = %d.ICC:%d,SDM:%d,MainPwr:%d,IMCUFltSts:%d,IBSFltSts:%d,EPSSASFltSts:%d,SCUFltSts:%d,BCMFltSts:%d,ICMFltSts:%d,IMUFltSts:%d,DoorSts:%d,IAMSts:%d, RWSSts:%d, SCMSts:%d", __FUNCTION__,static_cast<int>(flag),
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICCSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SDMSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.MainPwrSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMCUSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IBSSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.EPSSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.ICMSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IMUSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.DoorSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts,
                MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCMSts);
            } else {
                MFF_LOG_INFO("%s check turns true.flag = %d.", __FUNCTION__, static_cast<int>(flag));
            }
        }else{
            MFF_LOG_INFO("%s other false.", __FUNCTION__);
        }
    }
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return result;
})

// one of these got activated: LDP RCW FCTA RCTA
CM_DEF( IsOtherAPFunctionActivated, () , {
    static bool result = false;
    CmResult check = false;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsAPAQuitFromFicm,(),{
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 3 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 0);
})

CM_DEF(IsAPAPauseFromFicm,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 4 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0) ;
})

//暂停后点击继续按键（泊入）2,0,3,4;(泊出)2,0,5,4
CM_DEF(IsPressContinueParking, (), {
    return MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
           MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
           (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 3 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 5) &&
           MREG_VALMEM_GET(previous_request_from_lsysm, PrkingFucReq) == 4;

})

CM_DEF(IsLSysManagerInConfirming,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 6);
})

// one of these got activated: AEB ABS MSR VSE HDC
CM_DEF( IsNonAPFunctionActivated, () , { return !CM(IsPilotActiveSafetyFunctionsOff)() || CM(IsAEBActive)(); })

// TODO:遥控移车
CM_DEF( IsAPARequestedFromIpk,(), {
    return CM(IsParkingStandbyEnterSilentSpeedSatisfied)() && CM(IsHDCAPAOFF)() &&
            !CM(IsInOneHITMode)() && !CM(IsSCMActivated)() && !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && !CM(IsCurrentInActiveState)() &&
            CM(IsSystemModeNormal)() && !CM(IsRCTBActivated)() && !CM(IsAEBActive)() && !CM(IsAurixRPAActive)() && !CM(IsAirSuspensionAdjusting)();
})

CM_DEF( IsRPAStraightInOutFromFicm,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0xA);
})

// TODO:: LPNP
CM_DEF( IsRadsExitFromOtherFunction,(), {
    return CM(IsAPARequestedFromFicm)() || CM(IsAPAOutRequestedFromFicm)() || CM(IsRPAStraightInOutFromFicm)() || CM(IsLPNPMappingCmd)() || CM(IsRPAConfirmingFromFicmRecived)() || CM(IsRPAConfirmingFromAppRecived)();
})

CM_DEF( IsAPAOutExitFromOtherFunction,(), {
    return CM(IsAPARequestedFromFicm)() || CM(IsRADSConfirmingCmdRecived)() || CM(IsRPAStraightInOutFromFicm)() || CM(IsEPARequestFromFicm)() || CM(IsLPNPMappingCmd)();
})

CM_DEF( IsAPAInExitFromOtherFunction,(), {
    return CM(IsAPAOutRequestedFromFicm)() || CM(IsRADSConfirmingCmdRecived)() || CM(IsRPAStraightInOutFromFicm)() || CM(IsEPARequestFromFicm)() || CM(IsLPNPMappingCmd)() || CM(IsAurixRPAActive)();
})

CM_DEF( IsNSPExitFromOtherFunction,(), {
    return CM(IsAPARequestedFromFicm)() || CM(IsAPAOutRequestedFromFicm)() || CM(IsRADSConfirmingCmdRecived)() || CM(IsRPAStraightInOutFromFicm)() || CM(IsEPARequestFromFicm)();
})

CM_DEF( IsSmartBarSearchin,(), {
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);

    bool check = (pdu->VehSpdAvg <= 25 && (0x3 == vehicle_variant_config.CE_14 || 0x8 == vehicle_variant_config.CE_14 || 0xB == vehicle_variant_config.CE_14 ) && 
                (((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[7]) & 0x04) >> 2) == 1);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsAPARequestedFromFicm,(), {
    return (((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0xD) || 
            CM(IsSmartBarSearchin)());
})

CM_DEF( IsInParkingScanning,(), {
    return CM(IsAPARequestedFromFicm)() && ((CM(IsSuggestedSlotExist)() && !CM(IsVehicleStationary)()) || !CM(IsSuggestedSlotExist)());
})

CM_DEF( IsInParkingConfirming,(), {
    return CM(IsSuggestedSlotExist)() && (CM(IsVehicleStationary)() && CM(IsAPARequestedFromFicm)());
})

// 一键脱困按键点亮
CM_DEF( IsAPAOutButtonLightUp,(), {
    CmResult check = MREG_VAL_GET(init_save_env_status) || CM(IsAPAParkingOutAvailable)() ||
                                    CM(IsRPAOutRequestedFromAppInColdMode)() || CM(IsAPAOutRequestedFromFicmInColdMode)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// RPA意图
CM_DEF( IsAurixRPAActive,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 2)) == (1 << 2);
})

CM_DEF( IsAPARequestedForWLC,(), {
    // kemin确认，此功能没有
    return false;
})

//lacar v4.2.17+hotfix合入
// CM_DEF(IsAPARequestedForWLC_notes,(), {
//     return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 4 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 1);
// })


CM_DEF(IsParkingQuitCmdFromFicm,(),{
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24)&&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x5);
})

CM_DEF( IsAPAParkinFromFicm,(), {
    // return CM(IsAPAGearParkSuccess)();
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC462 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] >= 0);
})

//lacar v4.2.17+hotfix合入
// CM_DEF(IsAPAParkinFromFicm_notes,(), {
//     return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 3 &&
//             MREG_VALMEM_GET(previous_request_from_lsysm, PrkingFucChoose) == 6);
// })

CM_DEF( IsRPAParkinFromAPP,(), {
    return  (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 26)) == (1 << 26);
        // (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
        //     MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
        //     MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x1);
})

CM_DEF( IsRPAConfirmingFromFicmInManualRecived,(), {
    return CM(IsRPAGearParkSuccess)();
})

CM_DEF( IsRPAConfirmingFromFicmRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2A);
})

CM_DEF( IsLiteAVPConfirmingFromFicmRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x38);
})

CM_DEF( IsRPAConfirmingFromAppRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2A);
})

// 延迟1.2s监控蓝牙钥匙信号
CM_DEF(IsRPAPauseFromAPP,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 10)) == (1 << 10);
    // return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 ||
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x3;
})

// 延迟1.2s监控蓝牙钥匙信号
CM_DEF( IsRPAResumeParkinFromAPP,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 12)) == (1 << 12);
    // return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x4);
})

CM_DEF( IsRPAResumeParkoutFromAPP,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x4);
})

CM_DEF( IsRPAQuitFromAPP,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x5);
})

CM_DEF( IsLPNPAPAParkinFromFicm,(), {
    return CM(IsAPAGearParkSuccess)();
})

//开始泊出（必须附带泊出方向)
CM_DEF( IsAPAParkOutFromFicm,(), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x7 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x8 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x1E ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x29 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x30));
})


//lacar v4.2.17 hotix 合入
//开始泊出（必须附带泊出方向)
// CM_DEF( IsAPAParkOutFromFicm_notes,(), {
//     return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 5 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKdircnReq != 0);
// })

//RPA out
CM_DEF( IsRPAParkOutFromApp,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x7 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x8 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x1E ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x29 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x30));
})

//泊出预激活
CM_DEF( IsAPAOutRequestedFromFicm,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2;
})

//lacar v4.2.17+hotix 合入
//泊出预激活
// CM_DEF( IsAPAOutRequestedFromFicm_notes,(), {
//     return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 5 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKdircnReq == 0);
// })

// APA Out冷启动意图
CM_DEF( IsAPAOutRequestedFromFicmInColdMode,(), {
    return  (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 4)) == (1 << 4);
})

CM_DEF( IsRPAOutRequestedFromApp,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 24)) == (2 << 24);
})

// RPA out冷启动意图
CM_DEF( IsRPAOutRequestedFromAppInColdMode,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & 0x30) == 0x20;
})

CM_DEF( IsFastAPAFromFicm,(), {
    // xihong确认，此功能没有，只有acar有
    return false;
})

//lacar v4.2.17+hotix 合入
// CM_DEF( IsFastAPAFromFicm_notes,(), {
//     return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 2 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->APKCtlMode == 0 &&
//             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 4);
// })

CM_DEF(IsPauseCmdFromFicm,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x3);
})


//暂停后点击继续按键（泊入）2,0,3,4;(泊出)2,0,5,4
CM_DEF(IsResumeCmdFromFicm, (), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x4);

})

//44 mobile_confirm阶段收到ICM取消rpa 进43指令；
CM_DEF( IsCancelRPARequestedFromFicm,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x35);
})

CM_DEF(IsLSysManagerInStandby,(),  {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 1 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 0);
})

CM_DEF(IsLSysManagerInOff,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucReq == 0 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PrkingFucChoose == 0);
})

CM_DEF(IsInParkingStandby,(),  {
    return CM(IsOnHighVoltage)() && CM(IsAPAExecutorECUOK)() && CM(IsIPDStatusOK)()
            && CM(IsSurrCameraOK)() && CM(IsActiveSafetyFunctionsOff)() && CM(ODStatusOK)()
            && !CM(IsInSuperECOMode)() && !CM(IsInCampMode)() && CM(IsUSSOK)();
})

CM_DEF( IsInParkingOff,(), {
    return !CM(IsInParkingStandby)();
})

CM_DEF( IsInSilentParking,(), {
    CmResult check =(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK) ||
                MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE)) &&
                CM(IsLpnpParkingModeNone)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsInManualDrivingMode,(), {
    CmResult check = (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
                MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)||
                MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK)||
                MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;    
})   

CM_DEF(IsCPStatus, (), {
    CmResult check =
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 3) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 4) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 5) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 6);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");            
    return check;
})

CM_DEF(IsUNPStatus, (), {
    CmResult check =
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x07) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x08) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x0D) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x0E) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x0F);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsInSilentAvailableParkoutDirection,(), {
    return (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)||
            MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK)||
            MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE)) &&
           CM(IsLpnpParkingModeNone)() ;
})


CM_DEF( IsInRadsConfirming,(), {
    return (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE)) &&
            CM(IsLpnpParkingModeNone)();
})

CM_DEF( IsInSilentState,(), {
    return (CM(IsInSilentParking)() || CM(IsInRadsConfirming)()) && CM(IsLpnpParkingModeNone)();
})

CM_DEF( IsInSilentStateForEPA,(), {
    return CM(IsInSilentParking)() || (CM(IsInRadsConfirming)() && CM(IsCurrentInRADSStandby)());
})

CM_DEF( IsNeedToSendSilentParkingCommand,(), {
    return  (CM(IsInSilentParking)() ||
            (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)));
})
// CM_DEF( IsUserChooseTargetSlot,(), { return (MREG_VAL_GET(chosen_parking_slot_code) > 0); })

CM_DEF( IsSuggestedSlotExist,(), {
    CmResult check = (MREG_VAL_GET(suggested_parking_slot_id) > 0);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsGearParkApplied,(), {
    return MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::PARK;
})

CM_DEF(IsStraightInOutMoveForwardFromAPP,(), {
    return false;
})

CM_DEF(IsStraightInOutMoveBackwardFromAPP,(), {
    return false;
})

CM_DEF(IsStraightInOutPauseFromAPP,(), {
    return false;
})

CM_DEF(IsSilentSearchingQuit, (), {
    double gear_d_odometry =
        MREG_VAL_GET(pose_info).current_odometry - MREG_VAL_GET(gear_d_start_odometry);
    CmResult check = CM(IsGearDriveApplied)() &&
                 (gear_d_odometry > 20.0 || MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10);

    CM_TURN_TRUE(WARN, check, "gear_D:%d, gear_d_odometry:%f, display_speed:%d",
                 static_cast<bool>(CM(IsGearDriveApplied)()),
                 gear_d_odometry,
                 MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsChargerUnplugged,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BMSChrgrPlugCnctnIO != 0x0);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDriverPresent,(), {
    return (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMDrvrDetSts == 0x1 ||
            (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrSbltAtcV == 0x0 &&
             MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrSbltAtc == 0x1));
})

CM_DEF(IsDriverAbsentOvertime, (), {
    return MREG_VAL_GET(current_timestamp_ms) -  MREG_VALMEM_GET(apa_time_counter, driver_absent_start_timestamp_ms) > 1000.0;
})

CM_DEF( IsHDCHighWayOFF,(), {

    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x40) != 0x40;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsHDCAPAOFF,(), {

    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x100) != 0x100;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsActiveSafetyFunctionsOff,(), {

    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x800) != 0x800) && //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x1000) != 0x1000) && //TCS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x2000) != 0x2000) && // MSR
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x4000) != 0x4000) && // VSE
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x100) != 0x100) && // HDCAPA
                  ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x400) != 0x400); //EBD


    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsSilentParkingActiveSafetyFunctionsOff,(), {

    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x01) != 0x01) && //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x02) != 0x02) && //TCS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x04) != 0x04) && // MSR
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x08) != 0x08) && // VSE
                 CM(IsEBDOFF)();

    
    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsPilotActiveSafetyFunctionsOff,(), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x01) != 0x01) && //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x02) != 0x02) && //TCS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x08) != 0x08)  // VSE
                 //((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x40) != 0x40)
                 ; //HDC highway

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsOnHighVoltage,(), {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPTRdy;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsVehicleStationary,(), { return MREG_VAL_GET(chassis_report_widget)->GetIsStationary(); })

CM_DEF(IsObstacleAhead,(), {
    CmResult check =
        MREG_VAL_GET(current_timestamp_ms) <
        MREG_VALMEM_GET(apa_time_counter, apa_obstacle_disappear_start_timestamp_ms) +
            (CFG_GET(parking.max_obstacle_disappear_debounce_time_sec) *
             SEC_TO_MS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsRADSObstacleAhead,(), {
    static bool result = true;
    const auto &config = MREG_VALMEM_GET(mff_config, parking);

    CmResult check = MREG_VAL_GET(current_timestamp_ms) <
                 MREG_VALMEM_GET(apa_time_counter, rads_obstacle_disappear_start_timestamp_ms) +
                     (MREG_VALMEM_GET(mff_config, parking.max_obstacle_disappear_debounce_time_sec) *
             SEC_TO_MS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})




CM_DEF( IsRADSObstacleAheadOvertime,(), {
    const auto &config = CFG_GET(parking);

    CmResult check = MREG_VAL_GET(current_timestamp_ms) >
                 MREG_VALMEM_GET(apa_time_counter, rads_obstacle_exist_start_timestamp_ms) +
                     (config.max_obstacle_ahead_time_sec * SEC_TO_MS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsObstacleAheadOvertime,(), {
    const auto &config = CFG_GET(parking);

    CmResult check = MREG_VAL_GET(current_timestamp_ms) >
                 MREG_VALMEM_GET(apa_time_counter, apa_obstacle_exist_start_timestamp_ms) +
                     (config.max_obstacle_ahead_time_sec * SEC_TO_MS);

    // CmResult check = MREG_VALMEM_GET(apa_time_counter, apa_obstacle_ahead_start_timestamp_ns) != 0 &&
    //              MREG_VAL_GET(current_timestamp_ns) -
    //                      MREG_VALMEM_GET(apa_time_counter, apa_obstacle_ahead_start_timestamp_ns) >
    //                  static_cast<uint64_t>(config.max_obstacle_ahead_time_sec * SEC_TO_NS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsSurrCameraOK, (), {
    static CmResult result = true;
    using namespace maf_perception_interface;
    // APA doesnt care about the fisheye camera failsafe
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE) != all_status.end();
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).IsReady() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsReady() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsReady() &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).IsReady();

    if (result.result() != check.result()) {
        result = check;
        if (!result) {
            if (camera_status_valid) {
                MFF_LOG_WARN(
                    "%s check turns false.Front:%d,Left:%d,Right:%d,Rear:%d",
                    __FUNCTION__,
                    (int)all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).IsReady(),
                    (int)all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsReady(),
                    (int)all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsReady(),
                    (int)all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).IsReady());
            } else {
                MFF_LOG_WARN("%s check turns false.camera_status_valid is false", __FUNCTION__);
            }
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return result;
})

CM_DEF(IsUSSOK, (), {
    static bool result = true;
    CmResult check = MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FUSSts == 0x00 &&
                 MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RUSSts == 0x00 &&
                 MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SUSSts == 0x00;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "FUSSts:%d, RUSSts:%d, SUSSts:%d",
                  MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.FUSSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RUSSts,
                    MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SUSSts);
    return check;
})

CM_DEF(IsPauseOvertime, (), {
    // pause more than 60 sec
    const auto &config = CFG_GET(parking);
    CmResult check =
        !CM(IsAPAEnterParkingWithBrake)() &&
        MREG_VAL_GET(current_timestamp_ns) >
            MREG_VALMEM_GET(apa_time_counter, apa_pause_start_timestamp_ns) +
                static_cast<int64_t>(config.max_pause_wait_overtime_time_sec * SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsParkOvertime,  (), {
    const auto &config = CFG_GET(parking);
    CmResult check = false;
    if(CM(IsApaModeApaIn)() || CM(IsApaModeRpaIn)() || CM(IsApaModeAvpIn)()){
        check =
         (!CM(IsAPAEnterParkingWithBrake)()) &&
        (MREG_VAL_GET(current_timestamp_ms) >
         MREG_VALMEM_GET(apa_time_counter, apa_park_in_start_timestamp_ms) +
             config.max_park_in_wait_overtime_time_sec * SEC_TO_MS);
    }

    else if(CM(IsApaModeApaOut)()){
            check =
            !CM(IsAPAEnterParkingWithBrake)() &&
            (MREG_VAL_GET(current_timestamp_ms) >
             MREG_VALMEM_GET(apa_time_counter, apa_park_out_start_timestamp_ms) +
                 config.max_park_out_wait_overtime_time_sec * SEC_TO_MS);
    }


    CM_TURN_TRUE(INFO, check, "apa mode:%d.", (int)MREG_VALMEM_GET(parking_report, apa_mode));
    CM_TURN_FALSE(INFO, check, "apa mode:%d.", (int)MREG_VALMEM_GET(parking_report, apa_mode));
    return check;
})

CM_DEF(IsAPAEnterBrakeOvertime, (), {
    //before enter apaout active brake more than 60 sec
    const auto &config = CFG_GET(parking);
    CmResult check =
        MREG_VAL_GET(apa_enter_braking_overtime) && MREG_VAL_GET(apa_planning_is_ok_with_brake);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsEPASlopeOverLimit,(), {
    // const auto &slope_degree = MREG_VALMEM_GET(pose_info, current_slope_degree);
    // CmResult check = std::fabs(slope_degree) > 5.0;

    // CM_TURN_TRUE(WARN, check, "");
    // CM_TURN_FALSE(INFO, check, "");
    // return check;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["EPA_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})


CM_DEF(IsActiveCmdRecived, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x2 &&
            MREG_VALMEM_GET(previous_request_from_lsysm, PilotFucReq) != 0x2);
})

CM_DEF( IsResumeCmdRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x4 &&
            MREG_VALMEM_GET(previous_request_from_lsysm, PilotFucReq) != 0x4);
})

CM_DEF( IsDownToAccCmdReceived, (), { return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x5);  })

CM_DEF( IsQuitCmdRecived,(), { return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x3); })

CM_DEF( IsOffCmdRecived,(), { return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x0); })

CM_DEF( IsStandbyCmdReceived,(), { return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->PilotFucReq == 0x1); })

CM_DEF( IsLaneChangeConfirmOpenCmdRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->LaneChngCnfmSw == 0x1);
})
CM_DEF( IsLaneChangeConfirmCloseCmdRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->LaneChngCnfmSw == 0x2);
})

CM_DEF( IsInRADSScanningState,(), {
    CmResult check = (CM(IsParkingStandbyEnterRadsSpeedSatisfied)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                         static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)) &&
            !CM(IsInOneHITMode)() && !CM(IsSCMActivated)() && !CM(IsInTraceMode)() && !CM(IsInWadeMode)() &&
            CM(IsSystemModeNormal)() && !CM(IsRCTBActivated)() && !CM(IsAEBActive)() &&
            !CM(IsCurrentInMpilotActiveState)() && !CM(IsOneClickLevelingActivated)()&& !CM(IsAirSuspensionAdjusting)()) ||
            (CM(IsSilentParkingEnterRadsSpeedSatisfied)() && (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK)));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( RadsCancelCmd,(),{
    return CM(IsParkingQuitCmdFromFicm)() || (!CM(IsSilentParkingSpeedHigh)() && !CM(IsAvailableRouteExist)());
})

CM_DEF( IsRADSConfirmingCmdRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x25;
})

CM_DEF( IsRADSStartCruisingCmdRecived,(), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x22;
})

CM_DEF( IsRADSStopCruisingCmdRecived,(), {
    return false;
})


CM_DEF( IsCPPNodeReady,(), {
    static CmResult result = true;
    CmResult check = true;
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_CP;
    if (reports.find(node_type) != reports.end() &&
        // reports.at(node_type).status != node_status::Status::STOP &&
        // reports.at(node_type).status != node_status::Status::STOPPING &&
        reports.at(node_type).status != node_status::Status::RUNNING_ERROR &&
        reports.at(node_type).status != node_status::Status::PENDING) {
        check = true;
    } else {
        check = false;
    }
    if (result.result() != check.result()) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            if(reports.find(node_type) == reports.end()){
                MFF_LOG_INFO("%s check turns false, not received!", __FUNCTION__);
            } else {
                MFF_LOG_INFO("%s check turns false, planning_node: %d.", __FUNCTION__,
                             static_cast<int>(reports.at(node_type).status));
            }
        }
    }
    return result;
})

CM_DEF(IsHNPNodeReady,(), {
    static CmResult result = true;
    CmResult check = true;
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_NP_HNP;
    if (reports.find(node_type) != reports.end() &&
        // reports.at(node_type).status != node_status::Status::STOP &&
        // reports.at(node_type).status != node_status::Status::STOPPING &&
        // reports.at(node_type).status != node_status::Status::RUNNING_ERROR &&
        reports.at(node_type).status != node_status::Status::PENDING) {
        check = true;
    } else {
        check = false;
    }
    if (result.result() != check.result()) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            if(reports.find(node_type) == reports.end()){
                MFF_LOG_INFO("%s check turns false, not received!", __FUNCTION__);
            } else {
                MFF_LOG_INFO("%s check turns false, hnp planning_node: %d.", __FUNCTION__,
                             static_cast<int>(reports.at(node_type).status));
            }
        }
    }
    return result;
})

CM_DEF(IsUNPNodeReady,(), {
    static CmResult result = true;
    CmResult check = true;
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_NP_UNP;
    if (reports.find(node_type) != reports.end() &&
        // reports.at(node_type).status != node_status::Status::STOP &&
        // reports.at(node_type).status != node_status::Status::STOPPING &&
        // reports.at(node_type).status != node_status::Status::RUNNING_ERROR &&
        reports.at(node_type).status != node_status::Status::PENDING) {
        check = true;
    } else {
        check = false;
    }
    if (result.result() != check.result()) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            if(reports.find(node_type) == reports.end()){
                MFF_LOG_INFO("%s check turns false, not received!", __FUNCTION__);
            } else {
                MFF_LOG_INFO("%s check turns false, hnp planning_node: %d.", __FUNCTION__,
                             static_cast<int>(reports.at(node_type).status));
            }
        }
    }
    return result;
})

CM_DEF(IsFTPNodeInError, (), {
    CmResult check = false;
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_FUSION_PERCEPTION;
    if (reports.find(node_type) != reports.end() &&
        reports.at(node_type).status != node_status::Status::RUNNING_ERROR) {
        check = false;
    } else {
        check = true;
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHODErrorReleased, (), {
    CmResult check = (CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInHNPActiveState)()) &&
                 MREG_VALMEM_GET(mrm_report, is_hod_error_released);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsCameraErrorOvertime, (), {
    return MREG_VALMEM_GET(warning_report, camera_error_time_counter) > 3.0 && MREG_VAL_GET(HMI)->vehicle_speed_kph() >MREG_VALMEM_GET(mff_config,front2V_imageFailsafeSpeed);
})

CM_DEF( IsCameraErrorOvertimeToInLaneBake, (), {
    return MREG_VALMEM_GET(warning_report, camera_error_time_counter) > 3.0 && MREG_VAL_GET(HMI)->vehicle_speed_kph() <= MREG_VALMEM_GET(mff_config,front2V_imageFailsafeSpeed);
})

CM_DEF( Is7V4RCameraErrorOvertime, (), {
    return MREG_VALMEM_GET(warning_report,is_7V4R_error_time_count) > 3.0;
})

CM_DEF( IsDriverBeltErrorOvertime, (), {
    return MREG_VALMEM_GET(warning_report,is_driver_belt_error_time_count) > MREG_VALMEM_GET(mff_config,dvrsbltatc_time);
})

CM_DEF( IsRadarErrorOvertime, (), {
    return MREG_VALMEM_GET(warning_report, radar_error_time_counter) > 3.0;
})

CM_DEF( IsHdcErrorOvertime, (), {
    return MREG_VALMEM_GET(warning_report, hdc_error_time_counter) > 3.0;
})

//空气悬架
CM_DEF( IsSCMActivated, (), {
    CmResult check = false;
    
    const auto &vehicle_variant_config_14 = MREG_VALMEM_GET(vehvarconfig, CE_14);
    const auto &vehicle_variant_config_11 = MREG_VALMEM_GET(vehvarconfig, CE_11);
    const auto &high_pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    const auto &low_pdu = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal);

    if(vehicle_variant_config_14 == 0x14 || vehicle_variant_config_11 == 0){
        check = false;
    }
    //BM0 检测
    else if(vehicle_variant_config_14 == 0x2){
        check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LdspcOpenSts != 0) &&
               (high_pdu->TrShftLvrPosV == 0 && high_pdu->TrShftLvrPos == 1);  
    }
    else{
        check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlHghtSts == 0x4);
    }
    CM_TURN_TRUE(WARN, check, ".LdspcOpenSts:%d. TrShftLvrPosV:%d. TrShftLvrPos:%d. RembParkngInMapngReq:%u. ",low_pdu ->LdspcOpenSts,high_pdu->TrShftLvrPosV,high_pdu->TrShftLvrPos,low_pdu->RembParkngInMapngReq);
    CM_TURN_FALSE(INFO, check, ".LdspcOpenSts:%d. TrShftLvrPosV:%d. TrShftLvrPos:%d. RembParkngInMapngReq:%u.",low_pdu ->LdspcOpenSts,high_pdu->TrShftLvrPosV,high_pdu->TrShftLvrPos,low_pdu->RembParkngInMapngReq);
    return check;
})

CM_DEF( IsCameraReadyForCalib,(),{
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_MID) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE) != all_status.end();
    return camera_status_valid &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).IsReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).IsFailsafeReady() &&
            all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).IsFailsafeReady()
            ;
})

CM_DEF(IsCameraTurnsFailsafe, (uint8_t camera_id), {
    bool camera_status_valid =
        MREG_VAL_GET(camera_status).find(camera_id) != MREG_VAL_GET(camera_status).end() &&
        MREG_VAL_GET(last_camera_status).find(camera_id) != MREG_VAL_GET(last_camera_status).end();
    return camera_status_valid &&
           MREG_VAL_GET(camera_status).at(camera_id).failsafe_status != CameraFailsafeType::OK &&
           MREG_VAL_GET(last_camera_status).at(camera_id).failsafe_status == CameraFailsafeType::OK;
})

CM_DEF( IsAirbagDeployed,(),{
    CmResult check = (bool)(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDpl &&
              (!MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDplInvsn));


    CM_TURN_TRUE(WARN, check, ".%d.%d.",
            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDpl,
            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AirbagDplInvsn);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( CheckIMUStatus,() ,{
    uint32_t count = 0;
    node_status::NodeType node{node_status::NodeType::MODULE_SENSOR_SERVICE};
    while (++count <= 10) {
        {
            SM_LOCKGUARD();
            if (MREG_VAL_GET(all_nodes_report).find(node) != MREG_VAL_GET(all_nodes_report).end()) {
                const auto& detailed_status = MREG_VAL_GET(all_nodes_report).at(node).detail_status;
                if ((static_cast<uint16_t>(detailed_status) >=
                     static_cast<uint16_t>(node_status::DetailStatus::RUNNING_IMU_START_FAILED)) &&
                    (static_cast<uint16_t>(detailed_status) <=
                     static_cast<uint16_t>(
                         node_status::DetailStatus::RUNNING_IMU_OVER_TEMPERATURE))) {
                    MFF_LOG_ERROR("Calibration: IMU status detailed_status is %d ",
                                  static_cast<uint16_t>(detailed_status));
                    MFF_LOG_ERROR("Calibration: IMU status check failed.");
                    return false;
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    MFF_LOG_INFO("Calibration: IMU status check succedded.");
    return true;
})

CM_DEF( IsLidarError,(int lidarId), {
    // 0 left lidar; 1 right lidar
    if(MREG_VAL_GET(MSF_LidarStatusReport)->status.size() != 2){
        printf("MREG_VAL_GET(MSF_LidarStatusReport)->status.size is %ld\n", MREG_VAL_GET(MSF_LidarStatusReport)->status.size());
        return true;
    }

    if(MREG_VAL_GET(vehvarconfig).CE_10 == 1 && 1 == lidarId){
        return false;
    }

    const auto& error = MREG_VAL_GET(MSF_LidarStatusReport)->status[lidarId].error;
    return (error.MemsIntialization_Err || error.MemsOperating_Err || error.LidarTransmitting_Err ||
            error.LidarReceiving_Err || error.Lidar_Fusa_Err /*|| error.WindowContamination_Err */||
            /*error.SunBlind_Err || error.WindowHeating_Err ||*/ error.LidarInternal_Err ||
            error.LidarExternal_Err || error.LidarInternal_Volt_Err || error.Lidar_Temp_Err ||
            error.Clock_Err /*|| error.Sync_Err*/ || error.LidarSomeipSub_Err ||
            error.Lidar_Fusa_Fl2_Err || error.Lidar_Fusa_Fl3_Err);
})

CM_DEF( IsLidarBlock,(int lidarId), {
    // 0 left lidar; 1 right lidar
    if(MREG_VAL_GET(MSF_LidarStatusReport)->status.size() != 2){
        printf("MREG_VAL_GET(MSF_LidarStatusReport)->status.size is %ld\n", MREG_VAL_GET(MSF_LidarStatusReport)->status.size());
        return true;
    }

    const auto& lidar_block_flags = MREG_VAL_GET(lidar_block_flags);

    return lidarId < (int)lidar_block_flags.size() && lidar_block_flags[lidarId];
})

CM_DEF( IsLidarNoCalib,(int lidarId), {
    // 0 left lidar; 1 right lidar
    if(MREG_VAL_GET(MSF_LidarStatusReport)->status.size() != 2){
        printf("MREG_VAL_GET(MSF_LidarStatusReport)->status.size is %ld\n", MREG_VAL_GET(MSF_LidarStatusReport)->status.size());
        return true;
    }

    if(MREG_VAL_GET(vehvarconfig).CE_10 == 1 && 1 == lidarId){
        return false;
    }

    const auto& calib_status = MREG_VAL_GET(MSF_LidarStatusReport)->status[lidarId].calib_mode;
    return (calib_status != msf_lidar::LidarStatus::Normal);
})

CM_DEF( IsLidarCalibrationOK,(), {
    // 0 left lidar; 1 right lidar
    CmResult check = false;
    if(MREG_VAL_GET(vehvarconfig).CE_10 == 0){
        check = false;
    }else if(MREG_VAL_GET(vehvarconfig).CE_10 == 1){
        check = !CM(IsLidarNoCalib)(0);
    }else if(MREG_VAL_GET(vehvarconfig).CE_10 == 2){
        check = !CM(IsLidarNoCalib)(0) && !CM(IsLidarNoCalib)(1);
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsNeedReleaseAcceleratorPedalToRedLight,(), {

    static bool result = true;
    bool check = false;
    auto& report = MREG_VALMEM_GET(ddld_landmark_report, aois_info);
    const auto& info =  MREG_VAL_GET(unp_planning_info);

    check = (bool)CM(IsCurrentInUNPActiveState)() && (bool)CM(IsCurrentDrivingOnUrban)() && !(report.is_in_intersection) &&
            (info.time_distance_to_stop_line < 2) && (info.traffic_light_info_traffic_light_status == 0) &&
            (bool)CM(IsThrottleOverride)();

    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.",__FUNCTION__);
        }
    }
    return result;

})

CM_DEF( IsNeedReleaseAcceleratorPedal,(), {

    static bool result = true;
    bool check = false;
    if(MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.reserved_infos.size() > 65){
        check = std::stoi(MREG_VAL_GET(MAF_FusionAEBResult)->perception_fusion_aeb_objects.reserved_infos[64]) == 1 && (bool)CM(IsThrottleOverride)();
    }

    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.",__FUNCTION__);
        }
    }
    return result;

})

CM_DEF( IsLidarFailsafeError,(), {
    // 0 left lidar; 1 right lidar
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LIDAR_FAILSAFE_ERROR"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsLidarFailsafeWarn,(), {
    // 0 left lidar; 1 right lidar
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LIDAR_FAILSAFE_WARN_TIMING"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsLidarFailsafeOK,(), {
    // 0 left lidar; 1 right lidar
    CmResult check = !CM(IsLidarFailsafeError)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF( IsLidarHardwareOK,(), {
    // 0 left lidar; 1 right lidar
    CmResult check = false;
    if(MREG_VAL_GET(vehvarconfig).CE_10 == 0){
        check = false;
    }else if(MREG_VAL_GET(vehvarconfig).CE_10 == 1){
        check = !CM(IsLidarError)(0);
    }else if(MREG_VAL_GET(vehvarconfig).CE_10 == 2){
        check = !CM(IsLidarError)(0) && !CM(IsLidarError)(1);
    }
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsLidarServiceValid,(), {
    const auto &config = MREG_VAL_GET(mff_config);
    CmResult check = MREG_VAL_GET(current_timestamp_ns) <
            MREG_VAL_GET(lidar_service_heart_timestamp_ns) +
                static_cast<uint64_t>(config.max_heartbeat_wait_time_sec * SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})



CM_DEF( IsLidarSensorSetOK,(), {
    // 0 left lidar; 1 right lidar
    CmResult check = MREG_VAL_GET(vehvarconfig).CE_10 == 0 ? true : (bool)(CM(IsLidarServiceValid)() &&
                                                                  CM(IsLidarCalibrationOK)() &&
                                                                  CM(IsLidarHardwareOK)() &&
                                                                  CM(IsLidarFailsafeOK)());
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(LssCondLaneBoundaryInvalid, (double lower_min_length_value), {
    const auto& info = MREG_VAL_GET(lane_info);
    const auto& current_speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    const auto ttr = info.lane_end_point_x/(current_speed/3.6);
    if (ttr < 1.0) return true;
    return false;
})

// 减速度过大报警，其中 longitudinal_acc 和 threshold 都是负数
CM_DEF(IsPlanningAccNeedWarning, (), {
    static bool result = false;
    const auto& info = CM(IsCurrentInUNPActiveState)() ? MREG_VAL_GET(unp_planning_info)
                       :CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MREG_VAL_GET(cp_apa_planning_info);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto &config = CFG_GET(pilot.warning.accelaration);
    double threshold = 0;
    if (speed <= config.warning_speed_level_1_mps) {
        threshold = config.warning_acc_threshold_level_1_mps2;
    } else if (speed >= config.warning_speed_level_2_mps) {
        threshold = config.warning_acc_threshold_level_2_mps2;
    } else {
        threshold = ((config.warning_acc_threshold_level_2_mps2 -
                      config.warning_acc_threshold_level_1_mps2) /
                     (config.warning_speed_level_2_mps - config.warning_speed_level_1_mps)) *
                        (speed - config.warning_speed_level_1_mps) +
                    config.warning_acc_threshold_level_1_mps2;
    }
    CmResult check = info.longitudinal_acc <= threshold;

    CM_TURN_TRUE(WARN, check, "acc: %lf, threshold: %lf", info.longitudinal_acc, threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// in acc or pilot overspeed over 5s
CM_DEF(IsSpeedOverSetSpeed, (), {
    CmResult check = (MREG_VAL_GET(overspeedFlag) & 0x01) == 0x01 &&
                 (((MREG_VAL_GET(overspeedFlag) & 0x02) == 0x02 &&
                   (MREG_VAL_GET(overspeedFlag) & 0x04) == 0x04 &&
                   (MREG_VAL_GET(overspeedFlag) & 0x08) == 0x08) ||
                  (MREG_VAL_GET(overspeedFlag) & 0x016) == 0x16);
    CM_TURN_TRUE(WARN, check, "%d", MREG_VAL_GET(overspeedFlag));
    CM_TURN_FALSE(INFO, check, "%d", MREG_VAL_GET(overspeedFlag));
    return check;
})

CM_DEF(IsSpeedOverSetSpeedNeedQuit, (), {
    return CFG_GET(pilot.over_speed.safetymodule_enable_exit) &&
           CM(IsSpeedOverSetSpeed)();
})


CM_DEF( IsPMAError,(),{
    uint32_t pma_status = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[1]) & 0xf;
    CmResult check = ((pma_status == 2) || (pma_status == 5) || (pma_status == 6));

    CM_TURN_TRUE(WARN, check, "%d",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[1]);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsPMADebounceError,(),{
    static bool result = true;
    uint64_t current_time = NOW_NS;
    CmResult check = current_time - MREG_VAL_GET(PMA_error_start_time_ns) > 1 * SEC_TO_NS;

    CM_TURN_TRUE(WARN, check, "for at least 1 second. %d.duration_counter = %lu.",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[1],current_time - MREG_VAL_GET(PMA_error_start_time_ns));
    CM_TURN_FALSE(INFO, check, "duration_counter = %lu.",current_time - MREG_VAL_GET(PMA_error_start_time_ns));
    return check;
})

CM_DEF( IsPMANormal,(),{
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[1] & 0x10) == 0x10);

    CM_TURN_TRUE(WARN, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[1]);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLDNeedWarning,(),{
    const auto &config = CFG_GET(pilot);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    CmResult check =
        CM(IsCurrentInHNPActiveState)() &&
        MREG_VAL_GET(ld_empty_frame_count) > config.hnp_ld_empty_warning_frames &&
        cur_odo > MREG_VAL_GET(ld_empty_warning_odo) + config.hnp_ld_empty_warning_distance_m;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// wiper for rainy check and high beam for night check
CM_DEF(IsAtRainyNight, (), { return CM(IsWiperOnWithinDebounce)() && CM(IsHighBeamOn)(); })

//15s内雨刮on的检查是true,则认为雨刮打开
CM_DEF(IsWiperOnWithinDebounce, (), {
    auto check =
        (MREG_VAL_GET(current_timestamp) <
         MREG_VAL_GET(last_wiper_check_true_stamp) +
             CFG_GET(pilot.lane_change_wiper_debounce_duration));

    CM_TURN_TRUE(WARN, check, "now_us-last_us:(%ld-%ld)",
                 mff::utils::us(NOW_MUNIT).to_int(),
                 mff::utils::us(MREG_VAL_GET(last_wiper_check_true_stamp)).to_int());
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

//雨刮On的检查条件: 8秒内雨刮挂过至少两次且当前雨刮打开，或者雨刮持续on超过4秒
CM_DEF(IsWiperOn, (), {
    const auto &config = CFG_GET(pilot);
    // 当前雨刮是否是on
    auto wiper_on = 1 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       3 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       4 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       5 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       6 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
                                       7 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts;
    //条件1:当前雨刮状态是On,并且此次上升沿与上一次下降沿间隔在8s内，即8s内至少雨刮挂过两次
    auto condition1 = wiper_on && (MREG_VAL_GET(last_wiper_off_to_on_stamp_us) <
                                                                      MREG_VAL_GET(last_wiper_on_to_off_stamp_us) +
                                                                            config.lane_change_wiper_max_gap_sec * 1000000);
    //条件2:当前雨刮状态是On,且此次雨刮on持续至少4s
    auto condition2 = wiper_on && (MREG_VAL_GET(current_timestamp_us)  >
                                                                      MREG_VAL_GET(last_wiper_off_to_on_stamp_us) +
                                                                            config.lane_change_wiper_on_min_continuous_sec * 1000000);
    CmResult check = condition1 || condition2;
    CM_TURN_TRUE(WARN, check, "wiper_on: %d, current-off2on-on2off: (%lu-%lu-%lu)",
                 wiper_on,
                 MREG_VAL_GET(current_timestamp_us),
                 MREG_VAL_GET(last_wiper_off_to_on_stamp_us),
                 MREG_VAL_GET(last_wiper_on_to_off_stamp_us));
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHighBeamOn, (), {
    // 大灯打开持续3秒后才认为打开
    auto check =
        (MREG_VAL_GET(current_timestamp) >
        MREG_VAL_GET(beam_light_on_timestamp) +
            CFG_GET(pilot.lane_change_beam_light_check_duration));

    CM_TURN_TRUE(WARN, check, "DipdBeamLghtOn(%d), MainBeamLghtOn(%d), now_ns-last_ns:(%lu-%ld)",
                 (int)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn,
                 (int)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn,
                 MREG_VAL_GET(current_timestamp_us),
                 mff::utils::us(MREG_VAL_GET(beam_light_on_timestamp)).to_int());
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// 进自动前挂p档成功
CM_DEF(IsAPAGearParkSuccess, (), {
    return MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[0] == 2;
})

CM_DEF(IsRPAGearParkSuccess, (), {
    return MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[0] == 3;
})
//快捷泊车
CM_DEF(IsLiteAVPGearParkSuccess, (), {
    return MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[0] == 4;
})

CM_DEF(IsGearParkFail, (), {
    return MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[0] == 1;
})

CM_DEF( IsOnHighVoltageFail,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 24)) == (1 << 24);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEnterApaSearchingInSatisfiedExtension, (), {
    return !CM(IsFunctionSuppressed)() && CM(IsSurrCameraOK)() &&
        CM(IsUSSOK)() && !CM(IsDCFunctionalSafetyTriggered)() &&
        !CM(IsFTPEgoposeErrorTriggered)() && !CM(IsUSSSequenceError)() &&
        !CM(IsParkingFusionNOK)() && !CM(IsDDParkingFusionNOK)() &&
        !CM(IsParkingFusionHeartBeatError)() && !CM(IsDDParkingFusionHeartBeatError)() &&
        !CM(IsInExtremeDriveState)() && 
        // aurix condition
        CM(IsIPDStatusOK)() && CM(IsAPAExecutorECUOK)() && !CM(IsInOneHITMode)() &&
        !CM(IsRCTBActivated)() && !CM(IsSCMActivated)() && CM(IsSystemModeNormal)() &&
        CM(IsHDCAPAOFF)() && !CM(IsInTraceMode)() && !CM(IsAurixRPAActive)() && !CM(IsCurrentInActiveState)() &&
        !CM(IsOneClickLevelingActivated)() && !CM(IsAirSuspensionAdjusting)();
})

CM_DEF(IsEnterApaParkingInSatisfiedExtension, (), {
    return !CM(IsAPAMafErrorTriggered)() && !CM(IsDCFunctionalSafetyTriggered)() && CM(IsHDCAPAOFF)();
})

CM_DEF(IsEnterFastWLCParkingInSatisfiedExtension, (), {
    return !CM(IsAPAMafErrorTriggered)() && !CM(IsDCFunctionalSafetyTriggered)();
})

CM_DEF(IsSearchingInNeedQuitExtension, (), {
    // const auto& cm = CFG_GET(parking.apa.apa_parking_in.exit_searching.abnormal.cm);
    //  CM(IsInParkingStandby)() || CM(IsInParkingOff)() ||
    return !CM(IsIPDStatusOK)() || CM(IsAPAMafErrorTriggered)() ||
           CM(IsDCFunctionalSafetyTriggered)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| !CM(IsHDCAPAOFF)() ||
           (CM(IsInCampMode)() && CM(IsGearParkApplied)()) || !CM(IsEBDOFF)() || CM(IsGearParkFail)();
})

CM_DEF(IsParkingInNeedQuitWithoutStoppingExtension, (), {
    return !CM(IsHDCAPAOFF)();
})

CM_DEF(IsParkingPauseNeedQuitWithoutStoppingExtension, (), {
    return !CM(IsHDCAPAOFF)();
})

CM_DEF(IsSearchingOutNeedQuitExtension, (), {
    return (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() > 1.0) || !CM(IsHDCAPAOFF)() || CM(IsInTraceMode)() || CM(IsInWadeMode)() ||
            (CM(IsInCampMode)() && CM(IsGearParkApplied)()) || !CM(IsEBDOFF)() || CM(IsRCTBActivated)() || CM(IsSCMActivated)()||CM(IsAirSuspensionAdjusting)();
})

CM_DEF(IsEnterApaParkingOutSatisfiedExtension, (), {
    return CM(IsParkingOutStartAproved)() && 
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < 0.3;
})

CM_DEF(IsParkingOutNeedStoppingExtension, (), {
    return  !CM(IsHDCAPAOFF)() || CM(IsInTraceMode)() ||
                        CM(IsInWadeMode)() || CM(IsAPAEnterBrakeOvertime)() ||
                        (CM(IsInCampMode)() && CM(IsGearParkApplied)()) || 
                        !CM(IsIPDStatusOK)() ||
                        (!CM(IsAPAEnterParkingWithBrake)() && CM(IsSCURespError)()) ||
                        !CM(IsEPSRotationAngleNormal)() ||
                        CM(IsParkingFunctionalSafetyTriggered)() ||
                        (!CM(IsAPAEnterParkingWithBrake)() && CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns))) ||
                        !CM(IsEBDOFF)() || CM(IsRCTBActivated)() || CM(IsSCMActivated)()||CM(IsAirSuspensionAdjusting)(); 
})

CM_DEF(IsApaInEnterPauseSatisfiedExtension, (),
    // const auto& cm = CFG_GET(parking.apa.parking_in_pause.abnormal.cm);
       { return (CM(IsDoorOpenForAPASuspend)() || CM(IsDriverAbsentOvertime)() || CM(IsPMAError)()) && (MREG_VAL_GET(enter_parking_in_count) > 2);
})

CM_DEF(IsApaModeRpaInOnly, (), {
    return (MREG_VALMEM_GET(parking_report, apa_mode) == ApaMode::RPA_IN) ;
})

CM_DEF(IsRpaInEnterPauseSatisfiedExtension, (),
       { return CM(IsApaModeRpaInOnly)() && (!CM(IsBluetoothConnectNormal)() || CM(IsBluetoothConnectFail)() || CM(IsObstacleAheadOvertime)() ||
        CM(IsNeedPauseByPlanning)()) && 
            (MREG_VAL_GET(enter_parking_in_count) > 2);
})

CM_DEF(IsRpaOutEnterPauseSatisfiedExtension, (),
       { return !CM(IsBluetoothConnectNormal)() || CM(IsBluetoothConnectFail)();
})

CM_DEF(IsEnterRpaParkingInSatisfiedExtension, (),
       { return !CM(IsSteeringOverride)();
})

CM_DEF(IsApaOutEnterPauseSatisfiedExtension, (), { return CM(IsNeedPauseByPlanning)(); })


CM_DEF(IsApaInContinueSatisfiedExtension, (),
       { return !CM(IsObstacleAhead)() && CM(IsPMANormal)(); })

CM_DEF(IsParkingInNeedStoppingExtension, (), {
    // const auto& cm = CFG_GET(parking.apa.apa_parking_in.exit_parking.parking_in_stop.cm);
    return !CM(IsIPDStatusOK)() || CM(IsAPAMafErrorTriggered)() ||
           CM(IsDCFunctionalSafetyTriggered)() || CM(IsWLCParkingFinished)() ||
           CM(IsAPAEnterBrakeOvertime)() ||
           CM(IsWLCObjectNotBeRemoved)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| CM(IsParkingFunctionalSafetyTriggered)() || (CM(IsInCampMode)() && CM(IsGearParkApplied)()) ||
           (!CM(IsAPAEnterParkingWithBrake)() && CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns))) || !CM(IsEBDOFF)() || CM(IsRCTBActivated)()  || !CM(IsHDCAPAOFF)() ||
           (CM(IsApaModeAvpIn)() && CM(IsParkingQuitCmdFromFicm)());
})

CM_DEF(IsParkingPauseNeedStoppingExtension, (), {
    // const auto& cm = CFG_GET(parking.apa.stop_from_pause.cm);
    return !CM(IsIPDStatusOK)() || CM(IsAPAMafErrorTriggered)() ||
           CM(IsDCFunctionalSafetyTriggered)() || CM(IsWLCObjectNotBeRemoved)() ||
           CM(IsParkingFunctionalSafetyTriggered)() || CM(IsInTraceMode)() || !CM(IsActiveSafetyFunctionsOff)() ||
                        CM(IsInWadeMode)() ||  (CM(IsInCampMode)() && CM(IsGearParkApplied)()) ||
                        CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)) || !CM(IsEBDOFF)() || CM(IsRCTBActivated)() || !CM(IsHDCAPAOFF)() ||
                        CM(IsSCMActivated)()||CM(IsAirSuspensionAdjusting)();
})

CM_DEF(IsRADSActiveNeedStoppingExtension, (), {
    CmResult check =  !CM(IsIPDStatusOK)() ||  CM(IsDCFunctionalSafetyTriggered)() || CM(IsRCTBActivated)() || CM(IsAEBActivated)() ||
           !CM(IsHDCAPAOFF)() || CM(IsSCMActivated)() || CM(IsAirSuspensionAdjusting)()||
           !CM(IsActiveSafetyFunctionsOff)() || CM(IsInCampMode)() || CM(IsInWadeMode)() || CM(IsInTraceMode)() ||
           (CM(IsEPSRespError)() && !CM(IsRADSEnterParkingWithBrake)()) ||
           (CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)) && !CM(IsRADSEnterParkingWithBrake)()) ||
           (CM(IsPNPPlanningCompleteOk)() && CM(IsEnterParkinginCountValid)()) ||
           (!CM(IsExecutorShakeHandsOK)(FunctionMode::APA) && !CM(IsRADSEnterParkingWithBrake)()) ||
           (!CM(IsAutoDriveReady)() && !CM(IsRADSEnterParkingWithBrake)()) || 
           (CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)) && !CM(IsRADSEnterParkingWithBrake)()) || 
           (CM(IsGearReverseApplied)() && CM(IsGearIntervened)()) || 
           (CM(IsPNPPlanningCompleteOk)() && !CM(IsRADSEnterParkingWithBrake)())||
           CM(IsSteeringOverride)() || CM(IsRADSSpeedHigh)() || CM(IsParkingFunctionalSafetyTriggered)() || 
            !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsEBDOFF)() || !CM(IsVDCOFF)() || 
           CM(IsAPASlopeOverLimit)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRADSPauseNeedStoppingExtension, (), {
    CmResult check =   !CM(IsIPDStatusOK)() ||  CM(IsDCFunctionalSafetyTriggered)() || CM(IsEPSRespError)() ||
            CM(IsSCURespErrorNeedQuit)(MREG_VALMEM_GET(apa_time_counter, parking_real_active_timestamp_ns)) ||
           CM(IsRCTBActivated)() || CM(IsAEBActivated)() || !CM(IsHDCAPAOFF)() || CM(IsSCMActivated)() ||CM(IsAirSuspensionAdjusting)()|| !CM(IsActiveSafetyFunctionsOff)() || CM(IsInCampMode)() ||
           CM(IsInWadeMode)() || CM(IsInTraceMode)() ||
           CM(IsParkingFunctionalSafetyTriggered)()||
           !CM(IsExecutorShakeHandsOK)(FunctionMode::APA) || 
           !CM(IsAutoDriveReady)()  || 
           CM(IsSteeringOverride)() || 
           CM(IsGearIntervened)() || 
           !CM(IsABSOFF)() || !CM(IsTCSOFF)() || !CM(IsMSROFF)() || !CM(IsEBDOFF)() || !CM(IsVDCOFF)() ||
           CM(IsAPASlopeOverLimit)()||
           CM(IsRADSFuncPauseTimeout)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
           
})

CM_DEF(IsExitApaStoppingSatisfiedExtension, (), {
     return CM(IsLpnpParkingModeMapping)() && CM(IsLPNPMappingCmd)();
})


CM_DEF(IsExitRpaStraightInOutSatisfiedExtension, (), {
    // const auto& cm = CFG_GET(parking.apa.stop_from_pause.cm);
    return !CM(IsBPEPSOk)() || !CM(IsIPDStatusOK)() || CM(IsAPAMafErrorTriggered)() ||
            CM(IsDCFunctionalSafetyTriggered)();
})

CM_DEF(IsEnterRpaStraightInOutSatisfiedExtension, (), {
    return CM(IsBPEPSOk)() && CM(IsIPDStatusOK)() && !CM(IsAPAMafErrorTriggered)() &&
           !CM(IsDCFunctionalSafetyTriggered)();
})

CM_DEF(IsResumeRpaStraightInOutSatisfiedExtension, (), {
    return CM(HaveSetStraightStandbyToPlanning)();
})

CM_DEF(IsStraightInOutObstacleExistOvertime, (), {
    CmResult check = CM(IsStraightInOutObstacleExist)() &&
                 (MREG_VAL_GET(current_timestamp_ms) >
                    MREG_VALMEM_GET(apa_time_counter, straight_in_out_obstacle_start_timestamp_ms) +
                        CFG_GET(parking.apa.rpa_straight_in_out.max_obstacle_exit_time_sec) * SEC_TO_MS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsStraightInOutNoOperationOvertime,(), {
    CmResult check = (MREG_VAL_GET(current_timestamp_ms) >
                 MREG_VALMEM_GET(apa_time_counter, straight_in_out_last_operating_time_ms) +
                    CFG_GET(parking.apa.rpa_straight_in_out.max_no_operation_time_sec) * SEC_TO_MS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


// hack for straight in/out
CM_DEF(IsUserKeepPressingAPP,(), {
    return false;
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DigKeyExeAvlbl & 0x01) == 0x01;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBluetoothConnectFail, (), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DigKeyExeAvlbl == 0) ||
                (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DigKeyExeAvlblV == 0);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBluetoothConnectSuccess, (), {
    return true;
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DigKeyExeAvlblV & 0x01) == 0x01;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBluetoothConnectNormal,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.IAMSts & 0x02) == 0x00;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBPEPSOk, (), {
    return true;
    // CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->SysInhCode.IAMFltSts & 0x01) == 0x00;
    // CM_TURN_TRUE(INFO, check, "");
    // CM_TURN_FALSE(INFO, check, "");
    // return check;
})


CM_DEF(IsPlanningSwitchStartup, (), {
    return MREG_VAL_GET(is_switch_status_received);
})

CM_DEF(IsRadsCanExit, (), {
    const auto& config = CFG_GET(parking);
    uint64_t rads_exit_costtime =
        std::max((MREG_VAL_GET(current_timestamp_ns) -
                  MREG_VALMEM_GET(apa_time_counter, rads_standby_start_timestamp_ns)),
                  (MREG_VAL_GET(current_timestamp_ns) -
                  MREG_VALMEM_GET(apa_time_counter, rads_stopping_start_timestamp_ns)));
    return ((CM(IsCurrentInRADSStandby)() && !CM(IsInRadsConfirming)()) &&
           (!CM(IsAutoDriveReady)() ||
            (rads_exit_costtime >
             static_cast<uint64_t>(config.max_park_complete_wait_time_sec * SEC_TO_NS))));
})

CM_DEF(IsAPACanExit, (), {
    const auto& config = CFG_GET(parking);
    // uint64_t apa_exit_costtime =
    //     std::max((MREG_VAL_GET(current_timestamp_ns) -
    //               MREG_VALMEM_GET(apa_time_counter, apa_stopping_start_timestamp_ns)),
    //              (MREG_VAL_GET(current_timestamp_ns) -
    //               MREG_VALMEM_GET(apa_time_counter, apa_standby_start_timestamp_ns)));
    if(MREG_VALMEM_GET(apa_report, searchingin_to_standby) == true){
        return (CM(IsCurrentInAPAStandby)() && (!CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)()) &&
             (MREG_VAL_GET(current_timestamp_ns) >
                            MREG_VALMEM_GET(apa_time_counter, apa_standby_start_timestamp_ns) +
                        static_cast<uint64_t>(config.min_park_disable_wait_time_sec * SEC_TO_NS)));
    }
    else{
        return CM(IsCurrentInAPAStandby)() && (!CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)());
            // (!CM(IsAutoDriveReady)() || CM(IsAPAPlanningCompleteOk)() ||
            //  (apa_exit_costtime >
            //   static_cast<uint64_t>(config.max_park_complete_wait_time_sec *
            //                         SEC_TO_NS))));
    }
})

// for rads
CM_DEF(IsSystemError, (), {
    CmResult check = !CM(IsOnHighVoltage)() || !CM(IsExecutorECUOK)(FunctionMode::APA, true) ||
                       !CM(IsSurrCameraOK)() || !CM(IsUSSOK)() ||
                       !CM(IsActiveSafetyFunctionsOff)() || !CM(IsIPDStatusOK)() || CM(IsParkingFunctionalSafetyTriggered)() || 
                       CM(IsDCFunctionalSafetyTriggered)() || CM(IsSCMActivated)()||CM(IsAirSuspensionAdjusting)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsControlUnitError, (), {
    if(CM(IsAPAMafErrorTriggered)()){
        return true;
    }
    return false;
})
CM_DEF(IsDriverBeltOkNew, (), { return CM(IsDriverPresent)();})

// 由于静默不判断parkingfusion状态，暂时废弃
CM_DEF(IsParkingFusionRunning, (), {
    static CmResult result = false;
    // CmResult check =
    //     (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms))
    //         <  0.5 * SEC_TO_MS;

    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = static_cast<node_status::NodeType>(29);
    CmResult check = (reports.find(node_type) != reports.end() &&
                    reports.at(node_type).status == node_status::Status::RUNNING);

    if(result.result() != check.result()){
        result = check;
        if(result){
            MFF_LOG_INFO("%s check turns true: now_ms - last_ms:(%f-%f)", __FUNCTION__,
                                                MREG_VAL_GET(current_timestamp_ms),
                                                MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms));
        }
        else{
            MFF_LOG_INFO("%s check turns false: now_ms - last_ms:(%f-%f)", __FUNCTION__,
                                                MREG_VAL_GET(current_timestamp_ms),
                                                MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms));
        }
        if(reports.find(node_type) != reports.end()){
            MFF_LOG_INFO("ParkingFusion Status:%d.", static_cast<uint8_t>(reports.at(node_type).status));
        }
    }
    return result;
 })

CM_DEF(IsSilentParkingSpeedHigh, (), {
    CmResult check = false;
    const auto& config = CFG_GET(parking);
    if ((MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() >
                config.max_slot_searching_speed_kph_in_gear_d / 3.6) ||
        (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE &&
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() >
                config.max_slot_searching_speed_kph_in_gear_r / 3.6)) {
        check = true;
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEPARequestFromFicm, (), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x23);
})

CM_DEF(IsEPAQuitFromOtherFunction, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0xD ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x11)) ||
           (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0xA);
})

CM_DEF(IsEPASpeedHigh, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() > 3.5 / 3.6;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEPAConfirmingSpeedHigh, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() > 25.0 / 3.6;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEPAConfirmingSpeedHighExit, (), {
    CmResult check = MREG_VALMEM_GET(epa_info, epa_confirming_speed_high);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsEPAObstacleAhead,(), {
    CmResult check = MREG_VALMEM_GET(epa_info, epa_obstacle_ahead);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsCurrentInEPAStandbyStateOvertime,(), {
    //const auto &config = CFG_GET(parking);
    CmResult check = MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_STANDBY) &&
                (MREG_VAL_GET(current_timestamp_ns) >
                        MREG_VALMEM_GET(epa_info, epa_standby_start_timestamp_ns) + (60 * SEC_TO_NS));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEPAStandbyQuitByUser,(), {
    //const auto &config = CFG_GET(parking);
    CmResult check = (MREG_VAL_GET(current_timestamp_ns) -
                    MREG_VALMEM_GET(epa_info, epa_gear_drive_applied_timestamp_ns) > 0.5 * SEC_TO_NS) &&
                MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SCUShifterLvrRawPos == 4;

    CM_TURN_TRUE(WARN, check, "gear_d:%lu. current_time:%lu.",
                 MREG_VALMEM_GET(epa_info, epa_gear_drive_applied_timestamp_ns),
                 MREG_VAL_GET(current_timestamp_ns));
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHorizontalDistanceExit,(), {
    CmResult check = (MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) != 0 ||
                MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) != 0 );

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRCTBActivated, (), {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->RCTBSysSta == 4;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsEPAPlanningOk,(), {
    const auto &reports = MREG_VAL_GET(im_all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING;
    if (reports.find(node_type) != reports.end() &&
        reports.at(node_type).detail_status == node_status::DetailStatus::PLANNING_OK &&
        reports.at(node_type).task_type != node_status::TaskType::NODE_PLANNING_TASK_APA_WAIT) {
        return true;
    }
    return false;
})

CM_DEF(IsEPAActiveRequestFromFicm, (), {
    return (( MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24 )&&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x24);
})

CM_DEF(IsEPARequestLeft, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x26);
})

CM_DEF(IsEPARequestRight, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x27);
})

//TO DO: change node type to im_planning
CM_DEF(IsEPAPlanningCompleteSucess, (), {
    const auto &reports = MREG_VAL_GET(im_all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING;
    if (reports.find(node_type) != reports.end() &&
        reports.at(node_type).status == node_status::Status::COMPLETE_SUCCEEDED) {
        MFF_LOG_INFO("%s check result is true.", __FUNCTION__);
        return true;
    }
    return false;
})

CM_DEF(IsEPAPlanningCompleteFailed, (), {
    const auto &reports = MREG_VAL_GET(im_all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING;
    if (reports.find(node_type) != reports.end() &&
        reports.at(node_type).status == node_status::Status::COMPLETE_FAILED) {
        MFF_LOG_INFO("%s check result is true.", __FUNCTION__);
        return true;
    }
    return false;
})

CM_DEF(IsEPASteeringOverride, (), {
    return CM(IsSteeringOverride)() && CM(IsAutoDriveReady)();
})

CM_DEF(IsEPAPauseOvertime, (), {
    // pause more than 60 sec
    CmResult check =
        MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_PAUSE) &&
        (int64_t)MREG_VAL_GET(current_timestamp_ns) >
            (int64_t)MREG_VALMEM_GET(epa_info, epa_pause_start_timestamp_ns) +
                static_cast<int64_t>(60.0 * SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsInHMOMode, (), {
    //HMO revert
    if(!MREG_VAL_GET(mff_config).hmo_switch_turn_on) return false;
    static bool result = false;
    CmResult check = false;
    check =
        (MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(eps_human_machine_open_timestamp_ms) + 200) && (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPS_010ms_Group00_Reserve03 == 2);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNotInHMOMode, (), {
    //HMO revert
    if(!MREG_VAL_GET(mff_config).hmo_switch_turn_on) return true;
    CmResult check = false;
    check = (MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(eps_human_machine_close_timestamp_ms) + 300);

    CM_TURN_TRUE(INFO, check, "SharedControlStatus:1,SteeringWheelTorque:%f",
                    MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEPAActiveOvertime, (), {
    // active more than 240 sec
    CmResult check = (MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_PAUSE) ||
                  MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_ACTIVE)) &&
        (int64_t)MREG_VAL_GET(current_timestamp_ns) >
            (int64_t)MREG_VALMEM_GET(epa_info, epa_active_start_timestamp_ns) +
                static_cast<int64_t>(240.0 * SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsInTraceMode, (), {
// enum class CarType : uint8_t{
//     S11L = 0,    // B车
//     P11L = 1,    // A-mce
//     S12L = 2,    // C车
//     P12L = 3,    // D车
//     X22L = 4,    // E车
// };
    static bool result = false;
    CmResult check = false;
    auto thisCar = MREG_VAL_GET(current_car_type);

    check = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.multi_terrain_mode_status == 0x3 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInOneHITMode, (), {
    static bool result = false;
    CmResult check =
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.scene_status_id == 0x01 &&
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.scene_status_is_running;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInWadeMode, (), {
    static bool result = false;
    CmResult check =
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.scene_status_id == 0xA &&
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.scene_status_is_running;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInCampMode, (), {
    static bool result = false;
    CmResult check = CM(IsGearParkApplied)() &&
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.scene_status_id == 0xC &&
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.scene_status_is_running;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsInSuperECOMode, (), {
    static bool result = false;
    CmResult check = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VehDrvngMd == 1;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEPAReadyForICM, (), {
    CmResult check =(CM(IsOnHighVoltage)() && CM(IsExecutorECUOK)(FunctionMode::APA, true) && CM(IsSurrCameraOK)() && CM(IsUSSOK)() &&
            CM(IsIPDStatusOK)() && !CM(IsSCMActivated)() && !CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInSuperECOMode)() &&
            !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && CM(IsVehicleStationary)() && !CM(IsEPASlopeOverLimit)());

    CM_TURN_TRUE(INFO, check, "IsVehicleStationary:%d", (bool)CM(IsVehicleStationary)());
    CM_TURN_FALSE(WARN, check, "IsVehicleStationary:%d", (bool)CM(IsVehicleStationary)());
    return check;
})

CM_DEF(IsCurrentInRADSStopping, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_RADS_STOPPING);
})

CM_DEF(IsCurrentInRADSActive, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_RADS_ACTIVE);
})

CM_DEF(IsCurrentInRADSPaused, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_RADS_PAUSED);
})


CM_DEF(IsIMCommandExecutedOK, (uint32_t command_id, uint64_t timeout_ms), {
    static MSignal<bool(uint32_t)> check_command;
    static bool connected = []() -> bool {
        check_command.connect(
            [](uint32_t command_id) -> bool {
                bool result = false;
                while (true) {
                    {
                        SM_LOCKGUARD();
                        auto &all_responses = MREG_VAL_GET(im_command_responses);
                        if (all_responses.find(command_id) == all_responses.end()) break;

                        bool check = true;
                        MFF_FOR_START (const auto &item : all_responses.at(command_id).response_map) {
                            check &= item.second;
                            if (!check) break;
                            MFF_FOR_END
                        }
                        // after 10s for all cases
                        if (check ||
                            NOW_NS > all_responses.at(command_id).send_timestamp_ns + 10000000000) {
                            all_responses.erase(command_id);
                            result = check;
                            MFF_LOG_INFO("Response check on cmd (%d) is %s.", command_id,
                                         result ? "successful" : "failed");
                            break;
                        }
                    }
                    // sleep 20ms to wait for response
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                return result;
            },
            EventLoop::Policy::async);
        return true;
    }();
    if (connected) {
        auto result = check_command.emit(command_id);
        auto status = result.wait_for(std::chrono::milliseconds(timeout_ms));
        return (std::future_status::ready == status && result.get());
    }
    return false;
})

CM_DEF(IsEPSRotationAngleNormal, (), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 0) ||
                (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 1) ||
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 2) ||
                 (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 4));

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
//new for apa parking out
CM_DEF(IsParkingVehMoved, (), {
    //record after parking in success,  if vehicle is moved
    return false;
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[2] & 0b01) == 1;
     CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

//begin parkout light flag
CM_DEF(IsParkingOutStartAproved, (), {
    CmResult check = CM(IsAPAOutButtonLightUp)() &&  MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 0.3 &&
                            (CM(IsDriverPresent)() || CM(IsApaModeRpaOut)())&& CM(IsDoorClosed)() &&
                            (CM(IsParkOutDirectionAvailable)() && 
                            (CM(IsParkOutRecommendDirAvailable)() || CM(IsUserChoosenParkOutDirFromFicm)() || 
                            (CM(IsCruisingWaitingInDirectionAvailable)() && CM(IsCurrentInLPNPCruisingInWaiting)())));
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsSearchingOutBtnEnabled, (), {
    CmResult check = CM(IsPlanningNodeReady)() &&
                 MREG_VAL_GET(save_env_info_response) &&
                 !CM(IsParkingVehMoved)() &&
                 CM(IsOnHighVoltage)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRADSPauseOvertime, (), {
    // pause more than 60 sec
    const auto &config = CFG_GET(parking);
    CmResult check =
        CM(IsCurrentInRADSPausedState)() &&
        MREG_VAL_GET(current_timestamp_ms) >
            MREG_VALMEM_GET(rads_info, pause_start_timestamp_ms) +
                static_cast<int64_t>(config.rads.max_paused_timeout_sec * SEC_TO_MS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(ODStatusOK, (), {
    CmResult check =  !MREG_VAL_GET(od_timeout);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "od_timeout:%d, ld_timeout:%d", MREG_VAL_GET(od_timeout), MREG_VAL_GET(ld_timeout));
    return check;
})
CM_DEF(IsPlanningNodeReady, (), {
    //稳定在running 状态
    CmResult check =  MREG_VAL_GET(planning_ready_start_timestamp_ms) > 0.0 &&
                  MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(planning_ready_start_timestamp_ms) + 1.2*SEC_TO_MS;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRADSFuncPauseTimeout, (), {
    CmResult check =  (MREG_VAL_GET(current_timestamp_ms) > (MREG_VAL_GET(rads_info).pause_timestamp_ms + MREG_VALMEM_GET(mff_config, parking.rads).max_pause_interval_sec * 1000));

    CM_TURN_TRUE(WARN, check, "pause_timestamp_ms is %ld", MREG_VAL_GET(rads_info).pause_timestamp_ms);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEnterApaSearchingOutSatisfiedExtension, (),{
    return ((CM(IsInSilentParking)() || (CM(IsCurrentInMappingActiveState)() &&
            (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING))) ||
            (CM(IsCurrentInLPNPCruisingInWaiting)() && 
            (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE)))) &&
            CM(IsAPAOutButtonLightUp)() && !CM(IsInTraceMode)() && !CM(IsInWadeMode)()
            && !CM(IsInOneHITMode)()  && (!CM(IsInCampMode)() || (CM(IsInCampMode)() && !CM(IsGearParkApplied)()))
            && CM(IsSystemModeNormal)() && !CM(IsSCMActivated)() && !CM(IsAirSuspensionAdjusting)()&& !CM(IsAPASlopeOverLimit)()
            && CM(IsActiveSafetyFunctionsOff)() && !CM(IsInExtremeDriveState)());
})


CM_DEF(IsAccRequestbyUser, (), {
    return (MREG_VAL_GET(acc_request_by_user) ||
           (MREG_VALMEM_GET(vehicleservice_info, steering) != 0) ||
           (CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)()) ||
           CM(IsEPSResponseStatusOK)());

})

CM_DEF(IsVehicleSpeedSatisfiedRADS, (), {
    const auto& config = CFG_GET(parking.rads);
    return !((MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() ==
                  maf_endpoint::Gear::DRIVE &&
              MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
                  config.max_enter_speed_kph_in_d) ||
             (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() ==
                  maf_endpoint::Gear::REVERSE &&
              MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
                  config.max_enter_speed_kph_in_r));
})

CM_DEF(IsAPAEnterParkingWithBrake, (), {
    return MREG_VAL_GET(apa_planning_is_ok_with_brake);
})

CM_DEF(IsApaAutoDriveReady, (), {
    return (CM(IsAutoDriveReady)() || CM(IsAPAEnterParkingWithBrake)());
})

CM_DEF(IsApaExecutorShakeHandsOK, (), {
    return (CM(IsExecutorShakeHandsOK)(FunctionMode::APA) ||
            CM(IsAPAEnterParkingWithBrake)());
})

CM_DEF(IsRADSAutoDriveReady, (), {
    return (CM(IsAutoDriveReady)() || CM(IsRADSEnterParkingWithBrake)());
})

CM_DEF(IsRADSExecutorShakeHandsOK, (), {
    return (CM(IsExecutorShakeHandsOK)(FunctionMode::APA) ||
            CM(IsRADSEnterParkingWithBrake)());
})

CM_DEF(IsDDParkingFusionNOK,(),{
    const auto &detail_status_map = MREG_VAL_GET(detail_status_debounce_map);
    CmResult check =
        (detail_status_map.find(0xDDE0) != detail_status_map.end() && detail_status_map.at(0xDDE0).is_failed) ||
        (detail_status_map.find(0xDDE1) != detail_status_map.end() && detail_status_map.at(0xDDE1).is_failed) ||
        (detail_status_map.find(0xDDE2) != detail_status_map.end() && detail_status_map.at(0xDDE2).is_failed) ||
        (detail_status_map.find(0xDDE3) != detail_status_map.end() && detail_status_map.at(0xDDE3).is_failed) ||
        (detail_status_map.find(0xDDE4) != detail_status_map.end() && detail_status_map.at(0xDDE4).is_failed) ||
        (detail_status_map.find(0xDDE5) != detail_status_map.end() && detail_status_map.at(0xDDE5).is_failed);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // hack 20230529 wait for fusion ready
    // return result;
    return false;
})

CM_DEF(IsParkingFusionNOK,(),{
    const auto &detail_status_map = MREG_VAL_GET(detail_status_debounce_map);
    CmResult check =
        (detail_status_map.find(0xDFD0) != detail_status_map.end() && detail_status_map.at(0xDFD0).is_failed) ||
        (detail_status_map.find(0xDFD1) != detail_status_map.end() && detail_status_map.at(0xDFD1).is_failed) ||
        (detail_status_map.find(0xDFD2) != detail_status_map.end() && detail_status_map.at(0xDFD2).is_failed) ||
        (detail_status_map.find(0xDFD3) != detail_status_map.end() && detail_status_map.at(0xDFD3).is_failed) ||
        (detail_status_map.find(0xDFD4) != detail_status_map.end() && detail_status_map.at(0xDFD4).is_failed) ||
        (detail_status_map.find(0xDFD5) != detail_status_map.end() && detail_status_map.at(0xDFD5).is_failed) ||
        (detail_status_map.find(0xDFD6) != detail_status_map.end() && detail_status_map.at(0xDFD6).is_failed) ||
        (detail_status_map.find(0xDFD7) != detail_status_map.end() && detail_status_map.at(0xDFD7).is_failed) ||
        (detail_status_map.find(0xDFD8) != detail_status_map.end() && detail_status_map.at(0xDFD8).is_failed) ||
        (detail_status_map.find(0xDFD9) != detail_status_map.end() && detail_status_map.at(0xDFD9).is_failed) ||
        (detail_status_map.find(0xDFDA) != detail_status_map.end() && detail_status_map.at(0xDFDA).is_failed) ||
        (detail_status_map.find(0xDFDB) != detail_status_map.end() && detail_status_map.at(0xDFDB).is_failed);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // hack 20230529 wait for fusion ready
    // return result;
    return false;
})

CM_DEF(IsUSSSequenceError, (), {
    const auto &detail_status_map = MREG_VAL_GET(detail_status_debounce_map);
    // uss 探头顺序本次上电周期无法恢复
    CmResult check = (detail_status_map.find(0xDFD3) != detail_status_map.end() && detail_status_map.at(0xDFD3).is_failed) ||
                 (detail_status_map.find(0xDDE1) != detail_status_map.end() && detail_status_map.at(0xDDE1).is_failed);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // hack 20230529 wait for fusion ready
    // return result;
    return false;
})

CM_DEF(IsParkingFusionHeartBeatError,(),{
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PARKING_FUSION;

    CmResult check = reports.find(node_type) == reports.end() ||
        (reports.find(node_type) != reports.end() &&
        MREG_VAL_GET(current_timestamp_ns) >
            reports.at(node_type).report_timestamp_ns +
                CFG_GET(parking.parking_fusion_max_heartbeart_stop_sec) *
                    SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // hack 20230529 wait for fusion ready
    // return result;
    return false;
})

CM_DEF(IsDDParkingFusionHeartBeatError,(),{
    const auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_DD_PARKING_FUSION;
    CmResult check = reports.find(node_type) == reports.end() ||
        (reports.find(node_type) != reports.end() &&
        MREG_VAL_GET(current_timestamp_ns) >
            reports.at(node_type).report_timestamp_ns +
                CFG_GET(parking.dd_parking_fusion_max_heartbeart_stop_sec) *
                    SEC_TO_NS);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    // hack 20230529 wait for fusion ready
    // return result;
    return false;
})

CM_DEF(IsCurrentInInteraction, (), {
    static bool result = false;
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.distance_to_intersection_stop_line_all < 0.0);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPUnprotectedLeftTurnInIntersection, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    CmResult check = CM(IsUNPDrivingOnUrban)() && (info.intersection_passing_direction == 4 && info.intersection_exist_left_turn_traffic_light == false  
    && info.distance_to_intersection_stop_line > 0 && info.distance_to_intersection_stop_line < speed * 4);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, ", intersection_exist_left_turn_traffic_light %d", info.intersection_exist_left_turn_traffic_light);
    return check;
})

CM_DEF(IsUNPNoLightTurnInIntersection, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    CmResult check = CM(IsUNPDrivingOnUrban)() && 
            (info.intersection_passing_direction_all == 4 || info.intersection_passing_direction_all == 2)  && 
            info.distance_to_intersection_stop_line_all > 0 && 
            info.distance_to_intersection_stop_line_all < speed * 4  && 
            (info.distance_to_intersection_stop_line_all < info.distance_to_intersection_stop_line);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, ", intersection_passing_direction_all %d ,distance_to_intersection_stop_line_all %f", info.intersection_passing_direction_all,info.distance_to_intersection_stop_line_all);
    return check;
})

CM_DEF(IsUNPPlanningFaultWarning, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.fault_info_lateral_module == "M_TRAJECTORY_STITCHER" && info.fault_info_lateral_type == "T_LATERAL_DIFF" && info.fault_info_lateral_action == "A_WARNING");
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "action is %s", info.fault_info_lateral_action.c_str());
    return check;
})

CM_DEF(IsUNPPlanningFaultDowngrade, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.fault_info_lateral_module == "M_TRAJECTORY_STITCHER" && info.fault_info_lateral_type == "T_LATERAL_DIFF" && info.fault_info_lateral_action == "A_DOWNGRADE_TO_CP");

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "action is %s", info.fault_info_lateral_action.c_str());
    return check;
})

CM_DEF(IsUNPPlanningFaultDisable, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.fault_info_lateral_module == "M_TRAJECTORY_STITCHER" && info.fault_info_lateral_type == "T_LATERAL_DIFF" && info.fault_info_lateral_action == "A_DISABLE_AUTO");

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "action is %s", info.fault_info_lateral_action.c_str());
    return check;
})

CM_DEF(IsRoadProfileReady, (), {
    const auto& odd = MREG_VAL_GET(MAF_ODDInfo);
    const auto& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH();
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = MREG_VAL_GET(RoadProfileFlag) == 1  &&  MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->SCMSusLvlCtrlFlrSts == 0
        && (CM(IsCurrentInHNPActiveState)() || (CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()))  && 
         MREG_VAL_GET(RoadProfileSuppressionFlag) == 0 &&  info.lane_change_status == UINT8_MAX  && 
         MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.navi_dest.eta > 600 && info.distance_to_ramp_start < 500;

    CM_TURN_TRUE(WARN, check, "IsCurrentInUNPActiveState %d,IsCurrentDrivingOnHighway%d,speed %f RoadProfileSuppressionFlag %d,lane_change_status%d,navi_dest.eta%f,distance_to_ramp_start%f",
       static_cast<bool>(CM(IsCurrentInUNPActiveState)()),
       static_cast<bool>(CM(IsCurrentDrivingOnHighway)()),
       speed,
       MREG_VAL_GET(RoadProfileSuppressionFlag),info.lane_change_status,(double)MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.navi_dest.eta,(double)info.distance_to_ramp_start);
    CM_TURN_FALSE(WARN, check, "IsCurrentInUNPActiveState %d,IsCurrentDrivingOnHighway%d,speed %f RoadProfileSuppressionFlag %d,lane_change_status%d,navi_dest.eta%f,distance_to_ramp_start%f",
       static_cast<bool>(CM(IsCurrentInUNPActiveState)()),
       static_cast<bool>(CM(IsCurrentDrivingOnHighway)()),
       speed,
       MREG_VAL_GET(RoadProfileSuppressionFlag),info.lane_change_status,(double)MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.navi_dest.eta,(double)info.distance_to_ramp_start);
    return check;
})


CM_DEF(IsRoadProfileSuppression, (), {
    static bool result = false;
    const auto& speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info) : MREG_VAL_GET(unp_planning_info);
    CmResult check = (!CM(IsCurrentInHNPActiveState)() && !CM(IsCurrentInUNPActiveState)()) 
                || (speed < 25 && speed >135 );

    CM_TURN_TRUE(WARN, check, "lane_change_status: %d",info.lane_change_status);
    CM_TURN_FALSE(INFO, check, "lane_change_status: %d",info.lane_change_status);
    return check;
})


CM_DEF(IsNotLaneChangeSts, (), {
    const auto& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info) : MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.lc_map_decision == 0 && info.lc_map_decision_offset > speed * 21 && info.lane_change_status == UINT8_MAX ) || 
                (info.lc_map_decision > 0 && info.lane_change_status == UINT8_MAX && info.lc_map_decision_offset > ((info.lc_map_decision -1)*400 + 900 + speed * 21));

    CM_TURN_TRUE(WARN, check, "lc_map_decision %d,lc_map_decision_offset %f,lane_change_status %d",
        info.lc_map_decision,info.lc_map_decision_offset,info.lane_change_status);
    CM_TURN_FALSE(INFO, check, "lc_map_decision %d,lc_map_decision_offset %f,lane_change_status %d",
        info.lc_map_decision,info.lc_map_decision_offset,info.lane_change_status);
    return check;
})

CM_DEF(IsCIPVLeaving, (), {
    static bool result = true;
    bool is_front_car_overspeed =
            ((MREG_VALMEM_GET(start_msg_info, front_car_speed) > 5.0) &&
                MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                    (NOW_NS - MREG_VALMEM_GET(start_msg_info, front_car_overspeed_start_timestamp_ns) >
                             MREG_VALMEM_GET(mff_config, manual_start_msg).front_car_over_speed_debounce_sec * SEC_TO_NS));
    bool is_front_car_overdistance =
            ( MREG_VALMEM_GET(start_msg_info, front_car_start) &&
                (NOW_NS - MREG_VALMEM_GET(start_msg_info, front_car_start_timestamp_ns) >
                             MREG_VALMEM_GET(mff_config, manual_start_msg).front_car_start_debounce_sec * SEC_TO_NS));

    CmResult check = (is_front_car_overspeed || is_front_car_overdistance);


    CM_TURN_TRUE(WARN, check, "is_front_car_overspeed:%d. is_front_car_overdistance:%d.", is_front_car_overspeed, is_front_car_overdistance);
    CM_TURN_FALSE(INFO, check, "is_front_car_overspeed:%d. is_front_car_overdistance:%d.", is_front_car_overspeed, is_front_car_overdistance);
    return check;
})

CM_DEF(IsIMControlRunningOk, (), {
    const auto &status_map = MREG_VAL_GET(im_all_module_status);
    return status_map.find(maf_framework_status::ModuleType::CONTROLLER) != status_map.end() &&
           status_map.at(maf_framework_status::ModuleType::CONTROLLER).status ==
               maf_framework_status::ModuleStatus::RUNNING &&
           status_map.at(maf_framework_status::ModuleType::CONTROLLER).detail_status !=
               maf_framework_status::ModuleStatus::RUNNING_TAKING_OVER;
})

CM_DEF(IsIMAutoDriveReady, (), {
    CmResult controller_auto_status = CM(IsIMControlRunningOk)();
    CmResult endpoint_auto_status = CM(IsVehicleServiceRunningOk)();
    CmResult check = controller_auto_status && endpoint_auto_status;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "CONTROLLER %s; VS(ENDPOINT) %s.",
                  controller_auto_status ? "in auto" : "not in auto",
                  endpoint_auto_status ? "in auto" : "not in auto");
    return check;
})

CM_DEF(IsCarType_S12L, (), {
    return true;
    //judge current CarType is C car
    // return MREG_VAL_GET(current_car_type) ==  static_cast<uint8_t>(CarType::S12L);
})

CM_DEF(IsEPAActiveDriverbrakeOvertime, (), {
    CmResult check = MREG_VALMEM_GET(epa_info,epa_active_and_driver_braking_overtime);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNeedToSendStartMsg, (), {
    CmResult condition_2 = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TrfcLghtFuctionSw == 0x2 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TrfcLghtFuctionSw == 0x3);
    CmResult condition_3 = (!MFF_MCORE::IsStateFunctionState(MREG_VAL_GET(current_state)));
    CmResult condition_4 = (CM(IsGearDriveApplied)() || CM(IsGearNeutralApplied)());
    CmResult condition_5 = (CM(IsAutoHoldActive)() || CM(IsVehicleStationary)());
    CmResult condition_6 = (CM(IsTrafficLightTurnToGreen)() || CM(IsCIPVLeavingInMaunalDrive)());
    CmResult check = condition_2 && condition_3 && condition_4 && condition_5 && condition_6;

    CM_TURN_TRUE(WARN, check, "[StartMsg]:condition_2:%d. condition_3:%d. condition_4:%d. condition_5:%d. traffic_light:%d. front_car_leaving:%d.",(bool)condition_2, (bool)condition_3, (bool)condition_4, (bool)condition_5, (bool)CM(IsTrafficLightTurnToGreen)(), (bool)CM(IsCIPVLeavingInMaunalDrive)());
    CM_TURN_FALSE(INFO, check, "[StartMsg]:condition_2:%d. condition_3:%d. condition_4:%d. condition_5:%d. traffic_light:%d. front_car_leaving:%d.", (bool)condition_2, (bool)condition_3, (bool)condition_4, (bool)condition_5, (bool)CM(IsTrafficLightTurnToGreen)(), (bool)CM(IsCIPVLeavingInMaunalDrive)());
    

    MFF_LOG_DEBUG("[StartMsg]:condition_2:%d. condition_3:%d. condition_4:%d. condition_5:%d. traffic_light:%d. front_car_leaving:%d.",
                  (bool)condition_2, (bool)condition_3, (bool)condition_4, (bool)condition_5, (bool)CM(IsTrafficLightTurnToGreen)(), (bool)CM(IsCIPVLeavingInMaunalDrive)());
    return check;

})

CM_DEF(IsTrafficLightTurnToGreen, (), {
    CmResult check = false;
    if(MREG_VALMEM_GET(cloud_config, start_reminder_ddld)){
        check = MREG_VALMEM_GET(start_msg_info, red_to_green_ddld) && !MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                            (NOW_NS - MREG_VALMEM_GET(start_msg_info, red_to_green_start_timestamp_ns_ddld) >
                                MREG_VALMEM_GET(mff_config, manual_start_msg).red_to_green_debounce_sec * SEC_TO_NS);
    }else{
        check = MREG_VALMEM_GET(start_msg_info, red_to_green) && !MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                            (NOW_NS - MREG_VALMEM_GET(start_msg_info, red_to_green_start_timestamp_ns) >
                                MREG_VALMEM_GET(mff_config, manual_start_msg).red_to_green_debounce_sec * SEC_TO_NS);
    }
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCIPVLeavingInMaunalDrive, (), {
    bool condition_7_b_a = ((MREG_VALMEM_GET(start_msg_info, front_car_speed) > 5.0) &&
                          MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                          (NOW_NS - MREG_VALMEM_GET(start_msg_info, front_car_overspeed_start_timestamp_ns) >
                             MREG_VALMEM_GET(mff_config, manual_start_msg).front_car_over_speed_debounce_sec * SEC_TO_NS));
    bool condition_7_b_b = (MREG_VALMEM_GET(start_msg_info, front_car_start) &&
                         (NOW_NS - MREG_VALMEM_GET(start_msg_info, front_car_start_timestamp_ns) >
                             MREG_VALMEM_GET(mff_config, manual_start_msg).front_car_start_debounce_sec * SEC_TO_NS));
    CmResult check = condition_7_b_a || condition_7_b_b;


    CM_TURN_TRUE(WARN, check, " condition_7_b_a:%d. condition_7_b_b:%d", condition_7_b_a, condition_7_b_b);
    CM_TURN_FALSE(INFO, check, " condition_7_b_a:%d. condition_7_b_b:%d", condition_7_b_a, condition_7_b_b);
    return check;
})

CM_DEF(IsSwitchedToGearDrive, (), {
    CmResult check = MREG_VALMEM_GET(start_msg_info, pre_gear) != MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() &&
                MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE;
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


//judge available_park_out_direction available
CM_DEF(IsParkOutDirectionAvailable, (), {
    static bool result = false;
    auto& info = MREG_VAL_GET(cp_apa_planning_info);
    CmResult check = (info.available_park_out_direction !=UINT32_MAX) && ((info.available_park_out_direction & 0x3C7) != 0);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "available_parkout_dir_flag:%u", info.available_park_out_direction);
    return check;
})

CM_DEF(IsParkOutRecommendDirAvailable, (), {
    auto& info = MREG_VAL_GET(cp_apa_planning_info);
    bool check = (info.recommend_park_out_direction !=UINT32_MAX) && ((info.recommend_park_out_direction & 0x1BFF) != 0);
    CM_TURN_TRUE(WARN, check, "recommend_park_out_direction:%u",info.recommend_park_out_direction);
    CM_TURN_FALSE(INFO, check, "recommend_park_out_direction:%u",info.recommend_park_out_direction);
    return check;
})



CM_DEF(IsCIPVLost, (),{
    const auto& info = CM(IsCurrentInUNPActiveState)() ? MREG_VAL_GET(unp_planning_info)
                       :CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MREG_VAL_GET(cp_apa_planning_info);
    CmResult check = info.cipv_lost;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsPNPPlanningRunning, (), {
    auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_NP_LPNP;
    CmResult check = reports.find(node_type) != reports.end() &&
                 reports[node_type].status == node_status::Status::RUNNING;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPNPPlanningStop, (), {
    auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_NP_LPNP;
    CmResult check = reports.find(node_type) != reports.end() &&
                 reports[node_type].status == node_status::Status::STOP;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsLaneChangeOverSpeed, (), {
    // function activation speed is min_lane_change_speed_kph ~ max_lane_change_speed_kph km/h
    const auto &config = MREG_VALMEM_GET(mff_config, pilot);
    const auto &curr_spd = MREG_VAL_GET(HMI)->vehicle_speed_kph();

    CmResult check = curr_spd > config.max_lane_change_speed_kph;


    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsPNPPlanningRunningError, (), {
    auto &reports = MREG_VAL_GET(all_nodes_report);
    node_status::NodeType node_type = node_status::NodeType::MODULE_PLANNING_NP_LPNP;
    CmResult check = reports.find(node_type) != reports.end() &&
                 reports[node_type].status == node_status::Status::RUNNING_ERROR &&
                 (
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB132) ||
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB133) ||
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB134) ||
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB136) ||
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB137) ||
                    reports[node_type].detail_status == static_cast<node_status::DetailStatus>(0xB138)
                 );

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEPARelativeYawOutofRange, (double front_wheel_horizontally_dis_, double rear_wheel_horizontally_dis_, bool move_to_right), {
    double relative_yaw = std::atan2(front_wheel_horizontally_dis_ -rear_wheel_horizontally_dis_,
                                (MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle)*100.0);
    static const double relative_yaw_max = 20 / 180.0 * M_PI; // 12.2
    static const double relative_yaw_min = -20 / 180.0 * M_PI; //-5.0
    CmResult check = false;
    if(move_to_right){
        if ((relative_yaw < 0.0 && -relative_yaw > relative_yaw_max) ||
            (relative_yaw > 0.0 && -relative_yaw < relative_yaw_min)) {
            MFF_LOG_DEBUG("relative_yaw is out of range:%f", relative_yaw * 180.0 / M_PI);
            check = true;
        }
    }else{
        if ((relative_yaw < 0.0 && relative_yaw < relative_yaw_min) ||
            (relative_yaw > 0.0 && relative_yaw > relative_yaw_max)) {
            MFF_LOG_DEBUG("relative_yaw is out of range:%f", relative_yaw * 180.0 / M_PI);
            check = true;
        }
    }
    MFF_LOG_INFO("relative_yaw:%f, move_to_right:%d", relative_yaw * 180.0 / M_PI, move_to_right);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVehicleStationaryTimeout, (), {
    const auto timeout_duration = CFG_GET(parking.rads.max_stationary_timeout_duration);
    auto check = (NOW_MUNIT >
                  mff::utils::ms(MREG_VAL_GET(rads_vehicle_stop_timestamp_ms)) + timeout_duration);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVehicleBlockedStationaryTimeout, (), {
    const uint64_t timeout_sec = MREG_VALMEM_GET(mff_config, parking.rads).max_blocked_stationary_timeout_sec * 1000;
    CmResult check = NOW_MS > MREG_VAL_GET(rads_vehicle_stop_timestamp_ms) + timeout_sec && MREG_VAL_GET(rads_obstacle_is_detected);


    CM_TURN_TRUE(INFO, check, "rads_vehicle_stop_timestamp_ms %ld, rads_obstacle_is_detected %d", MREG_VAL_GET(rads_vehicle_stop_timestamp_ms), MREG_VAL_GET(rads_obstacle_is_detected));
    CM_TURN_FALSE(INFO, check, "rads_vehicle_stop_timestamp_ms %ld, rads_obstacle_is_detected %d", MREG_VAL_GET(rads_vehicle_stop_timestamp_ms), MREG_VAL_GET(rads_obstacle_is_detected));
    return check;
})

CM_DEF(IsRADSActiveNeedPausedExtension,(),{
    return CM(IsVehicleBlockedStationaryTimeout)()||
    CM(IsPMAError)()||
    !CM(IsDriverPresent)() ||
    CM(IsDriverBraking)() ||
    (!CM(IsCabinDoorClosed)() || !CM(IsHoodClosed)());
})



CM_DEF(IsRetainSilentParkingSatisfied, (), {
    CmResult check = CM(IsOnHighVoltage)() && CM(IsExecutorECUOK)(FunctionMode::APA, false) &&
                 CM(IsSurrCameraOK)() && CM(IsUSSOK)() && CM(IsSilentParkingActiveSafetyFunctionsOff)() &&
                 CM(IsIPDStatusOK)() && !CM(IsAPAMafErrorTriggered)() &&
                 !CM(IsDCFunctionalSafetyTriggered)()  &&
                 !CM(IsInCampMode)() && CM(IsEBDOFF)() && CM(IsABSOFF)() && CM(IsTCSOFF)() && CM(IsMSROFF)() &&
                 CM(IsVDCOFF)() && !CM(IsRCTBActivated)() && !CM(IsCurrentInActiveState)();

    if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK)){
        check = check && CM(IsHDCAPAOFF)() && !CM(IsInWadeMode)();
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHODErrorOvertime, (), {
    const auto &hod_error_report = MREG_VAL_GET(hod_error_report);
    CmResult check = hod_error_report.hod_error_in_active &&
                 CM(IsCurrentInActiveState)() && !CM(IsCurrentInACCActiveState)() &&
                 (NOW_NS > hod_error_report.hod_error_start_timestamp_ns + 45.0 * SEC_TO_NS);
    
    CM_TURN_TRUE(INFO, check, "%lu", hod_error_report.hod_error_start_timestamp_ns);
    CM_TURN_FALSE(INFO, check, "%lu", hod_error_report.hod_error_start_timestamp_ns);
    return check;
})

CM_DEF(IsHODErrorNeedQuitToACC, (), {
    CmResult check = MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) && !CM(IsLaneChangeOnGoing)();
    
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSetSpeedFromAurixOvertime, (), {
    CmResult check = NOW_NS > MREG_VALMEM_GET(throttle_override_setspeed_info, setspeed_aurix_timestamp_ns) + 3.0 * SEC_TO_NS;

    CM_TURN_TRUE(INFO, check, "%lu.", MREG_VALMEM_GET(throttle_override_setspeed_info, setspeed_aurix_timestamp_ns));
    CM_TURN_FALSE(INFO, check, "%lu.", MREG_VALMEM_GET(throttle_override_setspeed_info, setspeed_aurix_timestamp_ns));
    return check;
})

CM_DEF(IsMergePointNeedQuit, (), {
    const auto &info = CM(IsCurrentInUNPActiveState)() ? MREG_VAL_GET(unp_planning_info) : MREG_VAL_GET(hnp_planning_info);
    const auto &distance = info.distance_to_merge_point;
    const auto &type = info.merge_point_type;
    const auto &speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    const auto &quit_threshold_1 = CM(IsCurrentInUNPActiveState)() ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_merge_point_quit_distance_m) :
        MREG_VALMEM_GET(mff_config, pilot.odd.hnp_merge_point_quit_distance_m);
    const auto &quit_threshold_2 = (CM(IsCurrentInUNPActiveState)() ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_merge_point_quit_ttc_sec) :
        MREG_VALMEM_GET(mff_config, pilot.odd.hnp_merge_point_quit_ttc_sec)) *
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto &speed_threshold = CM(IsCurrentInUNPActiveState)() ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_merge_point_quit_speed_kph) :
        MREG_VALMEM_GET(mff_config, pilot.odd.hnp_merge_point_quit_speed_kph);

    // merge 点退自动条件1：变道状态ready/wait/return && 距离<=4m && 车速<=30kph
    bool condition1 = (distance <= static_cast<float>(quit_threshold_1)) &&
                      (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN ||
                       info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::READY) &&
                      (speed <= speed_threshold);

    // merge 点退自动条件2：变道状态return/return->wait && ttc<1s
    bool condition2 =
        ((info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT && MREG_VAL_GET(last_npp_lanechange_status) == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) ||
         info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN || info.lane_change_return_flag) &&
        (distance <= static_cast<float>(quit_threshold_2));

    // merge点退自动：merge点type == 1（非Y字形路口） && (条件1 || 条件2)
    CmResult check = (type == 1) && (condition1 || condition2);

    CM_TURN_TRUE(INFO, check, "distance: (%f)",distance);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPMapOddValid, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    CmResult check = false;
    if (MREG_VAL_GET(current_timestamp_ns) >
            odd_info.header.stamp +
                static_cast<uint64_t>(config.mapodd_max_heartbeat_wait_time_sec * SEC_TO_NS) ||
        odd_info.odd_events.empty()) {
        check = false;
    }else{
        check = true;
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPOddDistanceAndValiderror, (), {
    const auto &speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    CmResult check = !CM(IsUNPMapOddValid)() && (CM(IsHdmapUnpMapOddWithinThreshold)() || CM(IsDdldUnpMapOddWithinThreshold)()) && speed > 10 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsHandOffWarningTimeOut, (), {
    CmResult check = MREG_VAL_GET(odd_timeout_exit_unp_flag) ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPPlanningDiagInfoFault, (FunctionMode mode), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (MREG_VAL_GET(current_timestamp_ns) < info.report_timestamp_ns +
                      MREG_VALMEM_GET(mff_config, max_heartbeat_wait_time_sec) * SEC_TO_NS &&
                  (info.fault_diagnosis_info.has_fault == true) && (MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)? info.fault_diagnosis_info.fault_type!=8:true));

    CM_TURN_TRUE(INFO, check, "fault_type is %d",info.fault_diagnosis_info.fault_type);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsDistanceToStoplineWithinThreshold, (), {

    const auto &info = MREG_VAL_GET(unp_planning_info);
    const auto &distance = info.distance_to_intersection_stop_line_all;
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto ttc_threshold =
        (MREG_VALMEM_GET(mff_config, pilot.odd.unp_fake_stopline_warning_ttc_s) + MREG_VALMEM_GET(mff_config, pilot.odd.unp_navi_rerouting_wait_time_sec)) * speed;
    CmResult check = ( distance < ttc_threshold);

    CM_TURN_TRUE(INFO, check, "distance: (%f), threshold: (%f).", distance, ttc_threshold);
    CM_TURN_FALSE(INFO, check, "distance: (%f), threshold: (%f).",distance, ttc_threshold);
    return check;
})

CM_DEF( IsDistanceToSplitMergeWithinThreshold, (), {

    const auto &info = (CM(IsCurrentInUNPActiveState)() || CM(IsCurrentStateInUnpFake)()) ? MREG_VAL_GET(unp_planning_info) : MREG_VAL_GET(hnp_planning_info);
    const auto &distance = info.split_merge_dist;
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto ttc_threshold = (CM(IsCurrentInUNPActiveState)() || CM(IsCurrentStateInUnpFake)()) ?
        (MREG_VALMEM_GET(mff_config, pilot.odd.unp_fake_splitmerge_warning_ttc_s) + MREG_VALMEM_GET(mff_config, pilot.odd.unp_navi_rerouting_wait_time_sec)) * speed :
        (MREG_VALMEM_GET(mff_config, pilot.odd.hnp_fake_splitmerge_warning_ttc_s) + MREG_VALMEM_GET(mff_config, pilot.odd.hnp_navi_rerouting_wait_time_sec)) * speed ;
    CmResult check = ( distance < ttc_threshold && (1 == info.split_merge_type || 2 == info.split_merge_type) );

    CM_TURN_TRUE(INFO, check, "distance: (%f), threshold: (%f).", distance, ttc_threshold);
    CM_TURN_FALSE(INFO, check, "distance: (%f), threshold: (%f).",distance, ttc_threshold);
    return check;
})

CM_DEF( IsDistanceToNeedMergeWithinThreshold, (), {
    const auto &info = (CM(IsCurrentInUNPActiveState)() || CM(IsCurrentStateInUnpFake)()) ? MREG_VAL_GET(unp_planning_info) : MREG_VAL_GET(hnp_planning_info);
    const auto &distance = info.distance_to_merge_point;
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto ttc_threshold = (CM(IsCurrentInUNPActiveState)() || CM(IsCurrentStateInUnpFake)()) ?
        (MREG_VALMEM_GET(mff_config, pilot.odd.unp_fake_needmerge_warning_ttc_s) + MREG_VALMEM_GET(mff_config, pilot.odd.unp_navi_rerouting_wait_time_sec)) * speed :
        (MREG_VALMEM_GET(mff_config, pilot.odd.hnp_fake_needmerge_warning_ttc_s) + MREG_VALMEM_GET(mff_config, pilot.odd.hnp_navi_rerouting_wait_time_sec)) * speed
        ;
    CmResult check = ( distance < ttc_threshold );

    CM_TURN_TRUE(INFO, check, "distance: (%f), threshold: (%f).", distance, ttc_threshold);
    CM_TURN_FALSE(INFO, check, "distance: (%f), threshold: (%f).",distance, ttc_threshold);
    return check;
})

CM_DEF(IsRBCollisionNeedQuitToACC, (), {
    CmResult check = MREG_VAL_GET(cp_apa_planning_info).rb_collision_level == 2;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsRearVehicleCollisionNeedQuitToACC, (), {
    CmResult check = MREG_VAL_GET(cp_apa_planning_info).rear_vehicle_collision_level == 2;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
CM_DEF(IsCurrentInEPAStandbyState, (), {
    return MFF_MCORE::StateIsActive("StateEPAStandby");
})

CM_DEF(IsRADSSpeedHigh, (), {
    CmResult check = MREG_VAL_GET(rads_speed_high);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsPNPPlanningReady, (), {
    auto &reports = MREG_VAL_GET(all_nodes_report);
    const auto node_type = node_status::NodeType::MODULE_PLANNING_NP_LPNP;

    CmResult check = reports.find(node_type) != reports.end() &&
           reports[node_type].status == node_status::Status::RUNNING;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsABSOFF,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x800) != 0x800;
    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsTCSOFF,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x1000) != 0x1000;
    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsMSROFF,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x2000) != 0x2000;
    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsEBDOFF,(), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x400) != 0x400);

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsVDCOFF,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x4000) != 0x4000;
    CM_TURN_TRUE(INFO, check, "%d", (int)MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->VSESysA);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsEPSRespError,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] != 0x0 &&
                  MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] != 0x1 &&
                  MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] != 0x2 &&
                  MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] != 0x4);

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0]);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsSCURespError,(), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SCUAPAUnderCtrlA == 0x1);

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SCUAPAUnderCtrlA);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsSCURespErrorNeedQuit,(uint64_t autodrive_timestamp_ns), {
    CmResult check = CM(IsSCURespError)() && (MREG_VAL_GET(current_timestamp_ns) > autodrive_timestamp_ns + 3.0 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsEPAPlanningOKOvertime,(), {
    CmResult check = (MREG_VALMEM_GET(epa_info, park_phase) ==
                        static_cast<uint8_t>(LEPAPhase::EPA_STANDBY)) &&
                 (int64_t)MREG_VAL_GET(current_timestamp_ns) >
                        (int64_t)MREG_VALMEM_GET(epa_info, epa_active_start_timestamp_ns) +
                                                                    static_cast<int64_t>(2.0 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "%d.",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SCUAPAUnderCtrlA);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNPPlanningDiagInfoFaultOvertime, (), {

    CmResult check = NOW_NS - MREG_VALMEM_GET(upgrade_noa_info, npp_fault_downgrade_timestamp_ns) > 5.0 * SEC_TO_NS;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCloseToSplitMergePoint, (), {
    const float speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto info = MREG_VAL_GET(unp_planning_info);

    bool dis_condition = ((info.split_merge_type == 1 || info.split_merge_type == 2) &&
                          info.split_merge_dist > -50.0 && info.split_merge_dist < 50.0);
    bool ttc_condition = (info.split_merge_dist > 0.0 && info.split_merge_dist < 6.0 * speed);

    CmResult check = dis_condition || ttc_condition;

        CM_TURN_TRUE(INFO, check, ".dist:%f.type:%d.", info.split_merge_dist, info.split_merge_type);
    CM_TURN_FALSE(INFO, check, ".dist:%f.type:%d.", info.split_merge_dist, info.split_merge_type);
    return check;
})

CM_DEF(IsAEBActivated, (), {
    CmResult check = MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AEBSysSts == 4 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AEBSysSts == 3;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCurrentNearInteractionSupressAutoUpgrade, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const double ttc_threshold =
        MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_near_interaction_ttc_s) * speed;

    const double dis_threshold =
        MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_near_interaction_distance_m);

    const double threshold = std::max(ttc_threshold, dis_threshold);
    CmResult check = (info.distance_to_intersection_stop_line_all < threshold);

    CM_TURN_TRUE(INFO, check, "info.distance_to_intersection_stop_line_all is %f, threshold is %f", info.distance_to_intersection_stop_line_all, threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCurrentNearInteraction, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const double ttc_threshold =
        MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_ttc_s) * speed;

    const double dis_threshold =
        MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m);

    const double threshold = std::max(ttc_threshold, dis_threshold);
    CmResult check = (info.distance_to_intersection_stop_line_all < threshold);


    CM_TURN_TRUE(INFO, check, "threshold is %f", threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVehicleStationaryInInteraction, (double duration), {
    CmResult check = CM(IsVehicleStationary)() &&
                 CM(IsCurrentInUNPActiveState)() &&
                 MREG_VAL_GET(current_timestamp_s) > MREG_VAL_GET(stationary_started_sec) +
                      duration;

    CM_TURN_TRUE(INFO, check, "threshold is %f", MREG_VAL_GET(stationary_started_sec));
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBetweenUnpSwitchToHnpRange, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    int32_t distance = 0;
    const auto& ignore_odd_close_type_list = CFG_GET(pilot.odd.ignore_odd_close_type_list);
    const int32_t distance_threshold = static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.unp_to_hnp_switch_threshold_m));
    const int32_t end_distance_threshold = static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.unp_to_hnp_switch_end_threshold_m));
    const int32_t inhibit_distance_threshold =
        static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_warning_distance_m) + MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_quit_distance_m)); // 200+75
    CmResult check = false;
    bool reached_switch_range = false;
    bool near_other_odd_close = false;
    if (MREG_VAL_GET(current_timestamp_ns) > odd_info.header.stamp +
            static_cast<uint64_t>(config.max_heartbeat_wait_time_sec * SEC_TO_NS) ||
        !odd_info.odd_events.size()) {
        check = false;
    } else {
        MFF_FOR_START (const auto &odd : odd_info.odd_events) {
            if (static_cast<ODDType>(odd.type.value) == ODDType::HIGHWAY && odd.distance <= 0  && odd.distance > - distance_threshold && odd.end_distance >= end_distance_threshold ) {
                distance = odd.distance;
                reached_switch_range = true;
                continue;
            } else if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                      odd.distance > 0 && odd.distance < inhibit_distance_threshold){
                near_other_odd_close = true;
                continue;
            }
            MFF_FOR_END
        }
    }
    check = reached_switch_range && !near_other_odd_close;

    CM_TURN_TRUE(INFO, check, "distance: %d, switch_threshold: %d", distance, distance_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsBetweenHnpSwitchToUnpRange, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    const int32_t max_distance_threshold =
        static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.hnp_to_unp_switch_threshold_m));
    const int32_t inhibit_distance_threshold =
        static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_level_1_warning_distance_m) + MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m)); // 200+75

    int32_t distance = 0;
    const auto& ignore_odd_close_type_list = CFG_GET(pilot.odd.ignore_odd_close_type_list);
    CmResult check = false;
    bool reached_switch_range = false;
    bool near_other_odd_close = false;

    if (MREG_VAL_GET(current_timestamp_ns) > odd_info.header.stamp +
            static_cast<uint64_t>(config.max_heartbeat_wait_time_sec * SEC_TO_NS) ||
        !odd_info.odd_events.size()) {
        check = false;
    } else {
        MFF_FOR_START (const auto &odd : odd_info.odd_events) {
            if (static_cast<ODDType>(odd.type.value) == ODDType::URBAN && odd.distance < max_distance_threshold && odd.distance > 0) {
                distance = odd.distance;
                reached_switch_range = true;
                continue;
            } else if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                      odd.distance > 0 && odd.distance < inhibit_distance_threshold){
                near_other_odd_close = true;
                continue;
            }
            MFF_FOR_END
        }
    }

    check = reached_switch_range && !near_other_odd_close;

    CM_TURN_TRUE(INFO, check, "distance: %d, max distance threshold: %d", distance, max_distance_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsCurrentOnEnoughHighway, (), {
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const int32_t inhibit_end_distance_threshold = static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_inhibit_end_distance_distance_m));

    CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [&](auto odd) {
                     return static_cast<ODDType>(odd.type.value) == ODDType::HIGHWAY && odd.distance <= 0 && odd.end_distance >= inhibit_end_distance_threshold;
                 }) != odd_events.end();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsAbnormalDownInhibitAutoUp, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    CmResult check = MREG_VAL_GET(current_timestamp_ns) < MREG_VAL_GET(downgrade_dec_cruise_speed_timestamp_ns) +
                static_cast<uint64_t>(config.pilot.inhibit_cp_acc_auto_grade_sec * SEC_TO_NS);
    if(MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag)){
        check = false;
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHNPFailsafeInhibitAutoUp, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    CmResult check = MREG_VAL_GET(pose_info).current_odometry < MREG_VAL_GET(hnp_failsafe_downgrade_inhibit_odo) +
                static_cast<uint64_t>(config.pilot.hnp_failsafe_inhibit_auto_grade_m);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsWaitGearPOvertime, (), {
    CmResult check =
        MREG_VAL_GET(current_timestamp_us) >
        MREG_VAL_GET(wait_gearP_start_timestamp_us) +
            CFG_GET(max_gearP_wait_time_ms) * 1000;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTrafficlightStartStopFunctionOn, (), {
    bool TrafficLightCityCfgFlag = MREG_VAL_GET(TrafficLightCityCfgFlag);
    bool icm_switch = MREG_VAL_GET(startstop_reminder_switch);
    bool cloud_switch =
            MREG_VALMEM_GET(cloud_config, startstop_reminder);
    bool function_switch =
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 3) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 4) ||
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 5);
    CmResult check = TrafficLightCityCfgFlag && cloud_switch && function_switch && icm_switch;


    CM_TURN_TRUE(INFO, check, " TrafficLightCityCfgFlag:%d. cloud_switch:%d. icm_switch:%d.", TrafficLightCityCfgFlag, cloud_switch, icm_switch);
    CM_TURN_FALSE(WARN, check, " TrafficLightCityCfgFlag:%d. cloud_switch:%d. icm_switch:%d.", TrafficLightCityCfgFlag, cloud_switch, icm_switch);
    return check;
})

CM_DEF(IsCloseToStopLine, (), {
    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < 200.0) &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) > 0.0);

    
    CM_TURN_TRUE(INFO, check, "dis: %f.",MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line));
    CM_TURN_FALSE(WARN, check, "dis: %f.",MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line));
    return check;
})

CM_DEF(IsCrossStopLine, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    const auto &distance = info.distance_to_intersection_stop_line_all;
    const auto &config = MREG_VAL_GET(mff_config);
    CmResult check = distance < MREG_VALMEM_GET(mff_config, pilot.unp.stationary_for_corss_stopline_dis);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDirectionMatched, (), {
    CmResult check = false;

    if(MREG_VALMEM_GET(start_stop_reminder_report, navi_direction) == 0x1 || //turn left
       MREG_VALMEM_GET(start_stop_reminder_report, navi_direction) == 0x4){
        check = MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 1;
    }else if(MREG_VALMEM_GET(start_stop_reminder_report, navi_direction) == 0x2 || //turn right
             MREG_VALMEM_GET(start_stop_reminder_report, navi_direction) == 0x5){
        check = MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 2;
    }else if(MREG_VALMEM_GET(start_stop_reminder_report, navi_direction) == 0x3 ){ //straight
        check = MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0;
    }else{
        check = false;
    }

    if(MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == -1){
        check = true;
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPlanningDirectionInValid, (), {
    static bool result = true;

    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == -1) &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < 30.0);


    CM_TURN_TRUE(INFO, check, "dis: %f.",MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line));
    CM_TURN_FALSE(WARN, check, "dis: %f.",MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line));
    return check;
})

CM_DEF(IsDirectionNeedToReminder, (), {
    const auto &speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    CmResult check = CM(IsTrafficlightStartStopFunctionOn)() && !CM(IsDirectionMatched)() && speed > MREG_VALMEM_GET(mff_config, pilot.start_stop_reminder.sent_msg_speed_kph) ;


    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRedLightBraking, (), {

    CmResult check = CM(IsTrafficlightStartStopFunctionOn)() &&
                 (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1);

    CM_TURN_TRUE(INFO, check, "warning_type:%d.", MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    CM_TURN_FALSE(WARN, check, "warning_type:%d.", MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    return check;
})

CM_DEF(IsGreenLightBraking, (), {

    CmResult check = CM(IsTrafficlightStartStopFunctionOn)() &&
                 (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1) && 
                 !CM(IsDuringCPLaneChangeTrafficLight)();


    CM_TURN_TRUE(INFO, check, " warning_type:%d. light_status:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status));
    CM_TURN_FALSE(WARN, check, " warning_type:%d. light_status:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status));
    return check;

})

CM_DEF(IsGreenLightAboutOver, (), {

    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN_BLINKING) &&
                  MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN)) ||
                 (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW) &&
                  MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN)) ||
                 (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW_BLINKING) &&
                  MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN));

    CM_TURN_TRUE(INFO, check, " pre_light_status:%d. light_status:%d.",
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status),
                         MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status));
    CM_TURN_FALSE(WARN, check, " pre_light_status:%d. light_status:%d.",
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status),
                         MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status));
    return check;
})



CM_DEF(IsGreenLightOcclusion, (), {
    const auto& current_speed = MREG_VAL_GET(HMI)->vehicle_speed_kph();
    CmResult check = CM(IsTrafficlightStartStopFunctionOn)() &&
                 (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 8) &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_occlusion) == 1) &&
                 current_speed > 10;

    CM_TURN_TRUE(INFO, check, " warning_type:%d.",MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    CM_TURN_FALSE(WARN, check, " warning_type:%d.",MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    return check;
})

CM_DEF(IsVehicleCannotStop, (), {

    CmResult check = CM(IsTrafficlightStartStopFunctionOn)() &&
                 (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 7);


    CM_TURN_TRUE(INFO, check, " warning_type:%d.",MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    CM_TURN_FALSE(WARN, check, " warning_type:%d.",MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type));
    return check;
})

CM_DEF(IsTurnLeftOrRight, (), {
    CmResult check = MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 3 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 4 ||
                 MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 5 || MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 6 ;

        CM_TURN_TRUE(INFO, check, " planning_direction:%d. dis:%f. current_speed:%f.",
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction),
                         MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line),
                         MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    CM_TURN_FALSE(WARN, check, " planning_direction:%d. dis:%f. current_speed:%f.",
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction),
                         MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line),
                         MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    return check;
})

CM_DEF(IsVehicleAboutStart, (), {

    CmResult check =  CM(IsTrafficlightStartStopFunctionOn)() &&
                  (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 2) &&
                  CM(IsVehicleStationary)();

    CM_TURN_TRUE(INFO, check, "  warning_type:%d. has_car_ahead:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_msg_info, has_car_ahead));
    CM_TURN_FALSE(WARN, check, "  warning_type:%d. has_car_ahead:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_msg_info, has_car_ahead));
    return check;
})

CM_DEF(IsTrafficLightBlocked, (), {

    CmResult check =  CM(IsTrafficlightStartStopFunctionOn)() &&
                  (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0) &&
                  CM(IsVehicleStationary)() &&
                  (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 2);


    CM_TURN_TRUE(INFO, check, "  warning_type:%d. planning_direction:%d",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    CM_TURN_FALSE(WARN, check, "  warning_type:%d. planning_direction:%d",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    return check;
})

CM_DEF(IsTrafficLightBlockedOverTimelimit, (), {

    CmResult check =  CM(IsCloseToStopLine)() && CM(IsTrafficlightStartStopFunctionOn)() &&
                  (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0) &&
                  CM(IsVehicleStationary)() && !MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                  (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 2) &&
                  (MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked_overtime));


    CM_TURN_TRUE(INFO, check, " warning_type:%d. planning_direction:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    CM_TURN_FALSE(WARN, check, " warning_type:%d. planning_direction:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    return check;

})

CM_DEF(IsVehicleAboutTurning, (), {

    CmResult check =  CM(IsTrafficlightStartStopFunctionOn)() &&
                  ((MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 2) ||
                   (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 3) ||
                   (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 4) ||
                   (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 5) ||
                   (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 6)) &&
                  (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 1 ||
                   MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 2) &&
                   CM(IsVehicleStationary)();

    CM_TURN_TRUE(INFO, check, " warning_type:%d. planning_direction:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    CM_TURN_FALSE(WARN, check, " warning_type:%d. planning_direction:%d.",
                         MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type),
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    return check;
})

CM_DEF(IsStopLineCrossLane, (), {
    const float ttc_threshold =
        static_cast<float>(MREG_VALMEM_GET(mff_config, pilot.start_stop_reminder.turning_warning_ttc_s) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const float threshold = std::max(ttc_threshold, static_cast<float>(30.0));
    CmResult check =   (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < threshold) &&
                   (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) > -6.0);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsOverStopLineNeedQuit, (), {
    CmResult check = false;
    if (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < -5.0 &&
        MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) > -6.0 ){
        check = CM(IsTrafficlightStartStopFunctionOn)() &&
                !MREG_VALMEM_GET(start_stop_reminder_report, user_override_before_stopline);
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsPassingCrossing, (), {
    const float ttc_threshold =
        static_cast<float>(MREG_VALMEM_GET(mff_config, pilot.start_stop_reminder.straight_warning_ttc_s) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());

    CmResult check = CM(IsCloseToStopLine)() && CM(IsTrafficlightStartStopFunctionOn)() &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0) &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < ttc_threshold);


    CM_TURN_TRUE(INFO, check, "planning_direction:%d. dis:%f. current_speed:%f.",
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction),
                         MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line),
                         MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    CM_TURN_FALSE(WARN, check, "planning_direction:%d. dis:%f. current_speed:%f.",
                         MREG_VALMEM_GET(start_stop_reminder_report, planning_direction),
                         MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line),
                         MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    return check;
})

CM_DEF(IsInBorrowLaneChangeToLeft, (), {
    CmResult check = false;
    const auto &info = MREG_VAL_GET(unp_planning_info);

    check = (true == info.lane_borrow_status && 1 == info.lane_borrow_direction);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsTrafficLightNotStraightNeedForceStop, (), {

    CmResult check = ((MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 1) ||
                  (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 2)) &&
                  (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1 ||
                  MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 7)&&
                  CM(IsVehicleStationary)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsTrafficLightStraightNeedForceStop, (), {
    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0) &&
                 MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked_overtime) &&
                  CM(IsVehicleStationary)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsPlanningAccBeforeTrafficLightWarning, (), {
    const auto& info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MREG_VAL_GET(cp_apa_planning_info);
    const float threshold = -2.5;
    CmResult check = info.longitudinal_acc <= threshold;

    CM_TURN_TRUE(INFO, check, "acc: %lf, threshold: %lf.",info.longitudinal_acc, threshold);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPlanningUNPBeforeTrafficLightWarning, (), {
    const auto& info =  MREG_VAL_GET(unp_planning_info);
    const float threshold = -2.5;
    CmResult check = info.longitudinal_acc <= threshold && info.time_distance_to_stop_line < 10;

    CM_TURN_TRUE(INFO, check, "acc: %lf, threshold: %lf.",info.longitudinal_acc, threshold);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPlanningUNPGreenLight, (), {
    const auto& info =  MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInUNPActiveState)() && (info.traffic_light_info_traffic_light_status == 2)  && (!info.stop_flag) && !MREG_VALMEM_GET(start_msg_info, has_car_ahead)
                    && info.time_distance_to_stop_line < 8 && info.time_distance_to_stop_line > 0;

    CM_TURN_TRUE(INFO, check, "traffic_light_status: %d, stop_flag: %d.",info.traffic_light_info_traffic_light_status, info.stop_flag);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPlanningUNPRedLightStop, (), {
    const auto& info =  MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInUNPActiveState)()  && (info.stop_flag) && !MREG_VALMEM_GET(start_msg_info, has_car_ahead) &&
                info.time_distance_to_stop_line < 8 && MREG_VAL_GET(pre_stop_flag) == false && MREG_VAL_GET(HMI)->vehicle_speed_kph() > 1;

    CM_TURN_TRUE(INFO, check, "stop_flag: %d.",info.stop_flag);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPlanningUNPRedLightNotStop, (), {
    const auto& info =  MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInUNPActiveState)()  && (info.traffic_light_info_b_stop_over_stopline) &&
                    (info.stop_distance < 3 || info.stop_distance < MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 3);


    
    CM_TURN_TRUE(INFO, check, "stop_flag: %d.",info.traffic_light_info_b_stop_over_stopline);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsCurrentYellowLight, (), {
    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW)) ||
                 (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW_BLINKING));

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInBorrowLaneChangeToRight, (), {
    CmResult check = false;
    const auto &info = MREG_VAL_GET(unp_planning_info);

    check = (true == info.lane_borrow_status && 2 == info.lane_borrow_direction);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCurrentInTidalLane, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);

    CmResult check = info.lane_tidal_flag;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsCurrentInBusLane, (), {
    const auto &info = MREG_VAL_GET(hnp_planning_info);

    CmResult check = info.lane_bus_flag;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCloseToBusLaneCamera, (), {

    CmResult check =  (MREG_VALMEM_GET(bus_lane_camera_info, front_dist) < 800.0) && 
                  MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera);

        CM_TURN_TRUE(INFO, check, "rear:%f. front:%f.",
                        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, front_dist));
    CM_TURN_FALSE(WARN, check, "rear:%f. front:%f.",
                        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, front_dist));
    return check;
})

CM_DEF(IsNeedToForbidIHC, (), {
    if(!CM(IsCameraForbidIHCSwitchOn)()){
        return false;
    }
    CmResult check = false;

    if(MREG_VALMEM_GET(ihc_camera_info, get_front_camera) && MREG_VALMEM_GET(ihc_camera_info, get_rear_camera)){
        check = (MREG_VALMEM_GET(ihc_camera_info, rear_dist) > -2.0) ||
                 (MREG_VALMEM_GET(ihc_camera_info, front_dist) < 430.0);
    }else if(MREG_VALMEM_GET(ihc_camera_info, get_front_camera)){
        check = MREG_VALMEM_GET(ihc_camera_info, front_dist) < 430.0;
    }else if(MREG_VALMEM_GET(ihc_camera_info, get_rear_camera)){
        check = MREG_VALMEM_GET(ihc_camera_info, rear_dist) > -2.0;
    }else{
        check = false;
    }

    CM_TURN_TRUE(INFO, check, ". rear:%f. front:%f.get_front_camera:%d. get_rear_camera:%d.",
                        MREG_VALMEM_GET(ihc_camera_info, rear_dist),
                        MREG_VALMEM_GET(ihc_camera_info, front_dist),
                        MREG_VALMEM_GET(ihc_camera_info, get_front_camera),
                        MREG_VALMEM_GET(ihc_camera_info, get_rear_camera));
    CM_TURN_FALSE(WARN, check, ".rear:%f. front:%f.get_front_camera:%d. get_rear_camera:%d.",
                        MREG_VALMEM_GET(ihc_camera_info, rear_dist),
                        MREG_VALMEM_GET(ihc_camera_info, front_dist),
                        MREG_VALMEM_GET(ihc_camera_info, get_front_camera),
                        MREG_VALMEM_GET(ihc_camera_info, get_rear_camera));
    return check;
})

CM_DEF(IsNeedToForbidBusLaneChange, (), {
    CmResult check = false;

    if(MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera) && MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera)){
        check = (MREG_VALMEM_GET(bus_lane_camera_info, rear_dist) > -50.0) ||
                 (MREG_VALMEM_GET(bus_lane_camera_info, front_dist) < 800.0);
    }else if(MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera)){
        check = MREG_VALMEM_GET(bus_lane_camera_info, front_dist) < 800.0;
    }else if(MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera)){
        check = MREG_VALMEM_GET(bus_lane_camera_info, rear_dist) > -50.0;
    }else{
        check = false;
    }
    CM_TURN_TRUE(INFO, check, ". rear:%f. front:%f.get_front_camera:%d. get_rear_camera:%d.",
                        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, front_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera),
                        MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera));
    CM_TURN_FALSE(WARN, check, ".rear:%f. front:%f.get_front_camera:%d. get_rear_camera:%d.",
                        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, front_dist),
                        MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera),
                        MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera));
    return check;
})


CM_DEF(IsCurrentYellowLightOvertime, (), {
    CmResult check = NOW_NS - MREG_VALMEM_GET(start_stop_reminder_report, yellow_light_start_timestamp_ns) > 3.0 * SEC_TO_NS;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEnterAccSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.acc.active.cm);
    return !CM_ENABLE(IsErrorFuncDiagRWSSts, cm)() && !CM(IsInWadeMode)() && !CM(IsInTraceMode)() && !CM_ENABLE(IsABSOrTCSError, cm)() && 
        (!MREG_VAL_GET(od_timeout)) && !CM(IsAirbagDeployed)() && 
        !CM_ENABLE(IsAutoHoldActive, cm)()&& 
        CM_ENABLE(IsHDCHighWayOFF, cm)() && 
        !CM_ENABLE(IsTirPressError,cm)() && 
        !CM_ENABLE(IsControlFailsafe,cm)();
})

CM_DEF(IsEnterCpSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.cp.active.cm);
    return !CM_ENABLE(IsErrorFuncDiagRWSSts, cm)() && !CM(IsInWadeMode)() && !CM(IsInTraceMode)() &&  !CM_ENABLE(IsAutoHoldActive, cm)() && 
            !CM_ENABLE(IsABSOrTCSError, cm)() &&
            CM_ENABLE(IsHDCHighWayOFF,cm)() && 
            !CM_ENABLE(IsTirPressError,cm)() &&
            !CM_ENABLE(IsControlFailsafe,cm)() && 
            !CM_ENABLE(IsAbnormalDownInhibitAutoUp,cm)();
})

CM_DEF(IsEnterUnpSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.unp.ddld.active.cm);

    return  !CM(IsInWadeMode)() && !CM(IsInTraceMode)() && !CM(IsAirbagDeployed)() &&
            (!MREG_VAL_GET(od_timeout)) &&
            !CM_ENABLE(IsNonAPFunctionActivated, cm)() &&
            !CM_ENABLE(IsFTPEgoposeErrorTriggered, cm)() &&
            !CM_ENABLE(NeedWait, cm)() && 
            !CM_ENABLE(IsFunctionSuppressed, cm)() &&
            !CM_ENABLE(IsDCFunctionalSafetyTriggered, cm)() &&
            CM_ENABLE(IsEPSResponseStatusOK, cm)() &&
            CM_ENABLE(IsIPDStatusOK, cm)() &&
            CM_ENABLE(IsPilotIBSStatusOK, cm)() &&
            CM_ENABLE(IsUnpEnterExecutorECUOK, cm)() &&
            !CM_ENABLE(IsInStandStillWait, cm)() &&
            !CM_ENABLE(IsDDLDUNPUmatchInhibit, cm)() &&
            !CM_ENABLE(IsCurrentInTidalLane, cm)() && 
            CM_ENABLE(IsHDCHighWayOFF, cm)() && 
            !CM_ENABLE(IsABSOrTCSError, cm)() && 
            !CM_ENABLE(IsErrorFuncDiagRWSSts, cm)() && 
			!CM_ENABLE(IsTirPressError,cm)() && 
            !CM_ENABLE(IsControlFailsafe,cm)() && 
            CM_ENABLE(IsHODStatusOK, cm)() &&
            !CM_ENABLE(IsAutoHoldActive, cm)() && 
            //CM_ENABLE(Is9V5RSensorSetOK, cm)() &&
             CM_ENABLE(IsLidarSensorSetOK, cm)() &&
            !CM_ENABLE(IsCurrentInInteraction, cm)() &&
            CM_ENABLE(IsActivationSpeedWithinThd, cm)(true, false) &&
            !CM_ENABLE(IsLaneBoundaryMissingWithCPUnactivate, cm)() &&
            !CM_ENABLE(IsUNPEnterLaneChangePointMissed, cm)() &&
            CM_ENABLE(IsMDCanEnterFunction, cm)(FunctionMode::HNP) &&
            !CM_ENABLE(IsUNPRouteDeparture, cm)() &&
            !CM_ENABLE(IsUNPNearNextGuidanceInhibitActive, cm)() &&
            !CM_ENABLE(IsUNPLatJerkInhibitActive, cm)() &&
            !CM_ENABLE(IsDDLDUNPUmatchInhibit, cm)() 
            ;
})

CM_DEF(IsRetainAccSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.acc.deactive.cm);
    return !CM_ENABLE(IsErrorFuncDiagRWSStsOvertime, cm)() && 
            !CM(IsInWadeMode)() && !CM(IsInTraceMode)() && 
            !CM_ENABLE(IsDriverBeltErrorOvertime, cm)() && 
            !CM_ENABLE(IsABSTCSErrorOvertime, cm)() &&
            !CM_ENABLE(IsAutoHoldActive, cm)() && 
            !CM_ENABLE(IsDowngradeToManualOvertime, cm)();
})

CM_DEF(IsRetainCpSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.cp.deactive.cm);
    return !CM_ENABLE(IsErrorFuncDiagRWSStsOvertime,cm)() &&
        !CM_ENABLE(IsAutoHoldActive, cm)() &&  
        !CM_ENABLE(IsDriverBeltErrorOvertime, cm)() &&
        !CM_ENABLE(IsDowngradeToManualOvertime, cm)() && 
        !CM_ENABLE(IsDowngradeToAccOvertime, cm)() && 
        !CM_ENABLE(IsDownGradeToACCInHmo, cm)();
})

CM_DEF(IsRetainCpSatisfied, (), { return ( (CM(IsCurrentInPilotActiveState)() && CM(IsACCSwitchOn)()) ? true : (bool)CM(IsCPSwitchOn)()) && CM(IsRetainCpReady)(); })

CM_DEF(IsRetainUnpSatisfiedExtension, (), {
    const auto& cm = CFG_GET(pilot.unp.ddld.deactive.cm);

    return !CM_ENABLE(IsNavigationOFF, cm)() &&
            !CM_ENABLE(IsNonAPFunctionActivated, cm)() &&
            CM_ENABLE(IsIPDStatusOK, cm)() &&
            !CM_ENABLE(IsCameraErrorOvertime, cm)() &&
            !CM_ENABLE(IsRadarErrorOvertime, cm)() &&
            !CM_ENABLE(IsFunctionSuppressed, cm)() &&
            !CM_ENABLE(IsFTPEgoposeErrorTriggered, cm)() &&
            !CM_ENABLE(IsDCFunctionalSafetyTriggered, cm)() &&
            !CM_ENABLE(IsPilotRetainCrossingLane, cm)() &&
            CM_ENABLE(IsPilotIBSStatusOK, cm)() &&
            !CM_ENABLE(IsHODErrorNeedQuitToACC, cm)() &&
            CM_ENABLE(IsUnpRetainExecutorECUOK, cm)() &&
            CM_ENABLE(IsUnpActivationSpeedWithinThreshold, cm)() &&
            !CM(IsAirbagDeployed)() && 
           (!MREG_VAL_GET(od_timeout)) &&
           !CM(IsInWadeMode)() && !CM(IsInTraceMode)() && !CM(IsAirbagDeployed)() &&
           !CM(IsHandOffWarningTimeOut)() && 
           !CM_ENABLE(IsHdcErrorOvertime,cm)() && 
           !CM_ENABLE(IsABSTCSErrorOvertime,cm)() && 
           !CM_ENABLE(IsErrorFuncDiagRWSStsOvertime,cm)() && 
           !CM_ENABLE(IsControlFailsafeNeedQuit,cm)() && 
           //!CM_ENABLE(Is7V4RCameraErrorOvertime,cm)() &&
           !CM_ENABLE(IsDriverBeltErrorOvertime, cm)() && 
           !CM_ENABLE(IsDdldUnpMapOddNeedQuit, cm)() &&
           !CM_ENABLE(IsSendRouteOverLimitTenSeconds,cm)()  && 
           !CM_ENABLE(IsDowngradeToManualOvertime, cm)() && 
           !CM_ENABLE(IsDowngradeToAccOvertime, cm)()
           ;
})


CM_DEF(IsEnterHnpSatisfiedExtension, (), {
    return 
           (!MREG_VAL_GET(od_timeout)) &&
           !CM(IsInWadeMode)() && 
           !CM(IsInTraceMode)() && 
           !CM(IsAirbagDeployed)();
})

CM_DEF(IsRetainHnpSatisfiedExtension, (), {
    return 
           (!MREG_VAL_GET(od_timeout)) &&
           !CM(IsInWadeMode)() && 
           !CM(IsInTraceMode)() && 
           !CM(IsAirbagDeployed)();
})

CM_DEF(IsHMOActiveDuringNPLaneChange, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() && CM(IsDuringNPLaneChange)() && CM(IsInHMOMode)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCPHMOActiveSteeringAngleOverThreshold, (), {

    uint16_t steering_angle = static_cast<uint16_t>(
        std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()));
    CmResult check = CM(IsCurrentInPilotActiveState)() && CM(IsInHMOMode)() && steering_angle > 180 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHMOActiveDuringInteraction, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() && CM(IsCurrentInInteraction)() && CM(IsInHMOMode)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsHMOActiveNearSplitMergePoint, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    const auto distance = info.split_merge_dist;
    const auto type = info.split_merge_type;
    const auto threshold = MREG_VAL_GET(mff_config).pilot.odd.unp_odd_quit_distance_m;   // 75
    
    CmResult check = CM(IsCurrentInUNPActiveState)() && 
                (distance < static_cast<double>(threshold) && (1 == info.split_merge_type || 2 == info.split_merge_type)) && 
                CM(IsInHMOMode)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsChargingConnect, (), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BMSChrgrPlugCnctnIO == 0);
        CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInRPAState, (), {
    const uint8_t current_state =  MREG_VALMEM_GET(apa_report, ai_parking_state);
    CmResult check = (current_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE) ||
                                current_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_23_PARKING_IN_PARKING_APP) ||
                                current_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP) ||
                                current_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_76_SUSPEND_APP)
                                );
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLeftRCDecisionMorethanCurrent, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.left_lane_rc_map_decision > info.current_lane_rc_map_decision;

    CM_TURN_TRUE(INFO, check, "rc_map_decision left %d, current %d", info.left_lane_rc_map_decision, info.current_lane_rc_map_decision);
    CM_TURN_FALSE(WARN, check, "rc_map_decision left %d, current %d", info.left_lane_rc_map_decision, info.current_lane_rc_map_decision);
    return check;
})

CM_DEF(IsRightRCDecisionMorethanCurrent, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.right_lane_rc_map_decision > info.current_lane_rc_map_decision;

    CM_TURN_TRUE(INFO, check, "rc_map_decision right %d, current %d", info.right_lane_rc_map_decision, info.current_lane_rc_map_decision);
    CM_TURN_FALSE(WARN, check, "rc_map_decision right %d, current %d", info.right_lane_rc_map_decision, info.current_lane_rc_map_decision);
    return check;
})

CM_DEF(IsRoadmarkNotMatch, (), {

    int  current_intersection_direction = MREG_VAL_GET(current_intersection_direction) ;
    auto roadmark_front = MREG_VAL_GET(unp_planning_info).roadmark_front;
    bool roadmark_not_match = false;
    if (roadmark_front.size() != 0 ){
      switch (current_intersection_direction) {
        case 1:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return i != 1;});
	  break;
        case 2:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 2 && i != 5 && i != 7);});
	  break;
        case 3:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 3 && i != 4 && i != 6);});
	  break;
        case 4:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 3 && i != 4);});
	  break;
        case 5:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 2 && i != 5);});
	  break;
        case 6:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 1 && i != 3 && i!= 6);});
	  break;
        case 7:  
          roadmark_not_match = std::all_of(roadmark_front.begin(), roadmark_front.end(), [](int i){return (i != 1 && i != 2 && i!= 7);});
	  break;

      }
    }
    return roadmark_not_match;

})
CM_DEF(IsUNPEnterLaneChangePointMissed, (), {
    return false;
    static bool result = false;

    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double inhibit_ttc_sec = config.unp_lane_change_missing_inhibit_ttc_s;
    double inhibit_distance_m = config.unp_lane_change_missing_inhibit_distance_m;
    float enable_distance_m = config.unp_lane_change_enable_intersection_distance_m;
    CmResult check = IsUNPLaneChangePointMissedFunc(inhibit_ttc_sec, inhibit_distance_m) && 
        MREG_VAL_GET(intersection_maneuvers_distance_m) < enable_distance_m && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10 && CM(IsRoadmarkNotMatch)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})




CM_DEF(IsUNPRetainLaneChangePointMissed, (), {
    return false;
    static bool result = false;

    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double quit_ttc_sec = config.unp_lane_change_missing_quit_ttc_sec;
    double quit_distance_m = config.unp_lane_change_missing_quit_distance_m;
    float enable_distance_m = config.unp_lane_change_enable_intersection_distance_m;

    CmResult check = MREG_VAL_GET(unp_planning_info).is_lc_map_decision_valid && !CM(IsDuringNPLaneChange)()
        && IsUNPLaneChangePointMissedFunc(quit_ttc_sec, quit_distance_m) 
        && MREG_VAL_GET(intersection_maneuvers_distance_m) < enable_distance_m && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10 && CM(IsRoadmarkNotMatch)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPLaneChangePointMissedTriggerWarning, (), {
    return false;
    static bool result = false;

    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double warning_ttc_s = config.unp_lane_change_missing_warning_ttc_s;
    double warning_distance_m = config.unp_lane_change_missing_warning_distance_m;
    float enable_distance_m = config.unp_lane_change_enable_intersection_distance_m;

    CmResult check = MREG_VAL_GET(unp_planning_info).is_lc_map_decision_valid && 
            IsUNPLaneChangePointMissedFunc(warning_ttc_s, warning_distance_m) && 
            MREG_VAL_GET(intersection_maneuvers_distance_m) < enable_distance_m && CM(IsRoadmarkNotMatch)(); 

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPFakeLaneChangePointMissed, (), {
    return false;
    static bool result = false;

    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    double fake_ttc_sec = config.unp_navi_rerouting_wait_time_sec + config.unp_fake_lane_change_missing_warning_extra_ttc_s;
    double fake_distance_m = config.unp_fake_lane_change_missing_warning_extra_distance_m;
    float enable_distance_m = config.unp_lane_change_enable_intersection_distance_m;

    CmResult check = MREG_VAL_GET(unp_planning_info).is_lc_map_decision_valid && IsUNPLaneChangePointMissedFunc(fake_ttc_sec, fake_distance_m) && 
                 MREG_VAL_GET(intersection_maneuvers_distance_m) < enable_distance_m && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 10;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsTrafficLightNeedForceStop, (), {
    CmResult check = ((MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 1) ||
                  (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 2)) &&
                  CM(IsVehicleStationary)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsTrafficBlockedStartTimeCounter, (), {

    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) == 0) &&
                 CM(IsVehicleStationary)() && (MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) == 1) &&
                 (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                            maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRedLightTurnToGreen, (), {

    CmResult check = (MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN) &&
                  MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status) ==
                                        static_cast<uint8_t>(maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED));


    CM_TURN_TRUE(INFO, check, ". pre_light_status:%d. light_status:%d.",
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status),
                         MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status));
    CM_TURN_FALSE(WARN, check, ". pre_light_status:%d. light_status:%d.",
                         MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status),
                         MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status));
    return check;
})

CM_DEF(IsSystemModeNormal, (), {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysOpnlMd == 0;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsSilentParkingEnterRadsSpeedSatisfied, (), {
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    CmResult check = (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE ||
                  CM(IsGearParkApplied)()) &&
                MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < config.max_slot_searching_speed_kph_in_gear_d / 3.6;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsParkingStandbyEnterRadsSpeedSatisfied, (), {
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE &&
                MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < config.max_enter_silent_rads_speed_kph_in_gear_d / 3.6;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRadsSpeedOverLimit, (), {
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE &&
                MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < config.max_enter_silent_rads_speed_kph_in_gear_d / 3.6;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsParkingStandbyEnterSilentSpeedSatisfied, (), {
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() != maf_endpoint::Gear::DRIVE &&
                MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < config.max_slot_searching_speed_kph_in_gear_r / 3.6;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRoadMarkValidInStartMsg, (float y_distance), {
    const auto distance_threshold =
            MREG_VALMEM_GET(mff_config, manual_start_msg).get_roadmark_distance;
    CmResult check = MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < distance_threshold &&
                (y_distance < 1.5) && (y_distance > -1.5);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDirectionMatchedInStartMsg, (), {
    CmResult check = false;
    const auto& current_direction_ddld = MREG_VALMEM_GET(start_msg_info, current_direction_ddld);

    if(MREG_VALMEM_GET(start_msg_info, navi_direction) == 0x1 || //turn left
       MREG_VALMEM_GET(start_msg_info, navi_direction) == 0x4){
        check = std::find_if(current_direction_ddld.begin(), current_direction_ddld.end(), [&](auto direction) {
                     return direction == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT;
                 }) != current_direction_ddld.end();
    }else if(MREG_VALMEM_GET(start_msg_info, navi_direction) == 0x2 || //turn right
             MREG_VALMEM_GET(start_msg_info, navi_direction) == 0x5){
        check = std::find_if(current_direction_ddld.begin(), current_direction_ddld.end(), [&](auto direction) {
                     return direction == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT;
                 }) != current_direction_ddld.end();
    }else if(MREG_VALMEM_GET(start_msg_info, navi_direction) == 0x3 ){ //straight
        check = std::find_if(current_direction_ddld.begin(), current_direction_ddld.end(), [&](auto direction) {
                     return direction == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT;
                 }) != current_direction_ddld.end();
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsACERunningModeCommandExecutedOK, (uint32_t command_id, uint64_t timeout_ms), {
    const auto config = CFG_GET(calib);
    static MSignal<bool(uint32_t)> check_command;
    static bool connected = []() -> bool {
        check_command.connect(
            [](uint32_t command_id) -> bool {
                bool result = false;
                while (true) {
                    {
                        SM_LOCKGUARD();
                        auto &all_responses = MREG_VAL_GET(command_responses);
                        if (all_responses.find(command_id) == all_responses.end()) break;

                        bool check = true;
                        if(all_responses.at(command_id).response_map.find(ModuleType::ACE) ==
                                all_responses.at(command_id).response_map.end()){
                            MFF_LOG_INFO("Cannot find module ACE in response_map for cmd(%d)", command_id);
                            break;
                        }
                        check &= all_responses.at(command_id).response_map.at(ModuleType::ACE);
                        // after 30s for ace running mode check
                        if (check ||
                            NOW_NS > all_responses.at(command_id).send_timestamp_ns +
                                    CFG_GET(calib.max_final_check_wait_time_sec) * SEC_TO_NS) {
                            all_responses.erase(command_id);
                            result = check;
                            MFF_LOG_INFO("Response check on cmd (%d) is %s.", command_id,
                                         result ? "successful" : "failed");
                            break;
                        }
                    }
                    // sleep 20ms to wait for response
                    std::this_thread::sleep_for(std::chrono::milliseconds(CFG_GET(calib.thread_wait_time_ms)));
                }
                return result;
            },
            EventLoop::Policy::async);
        return true;
    }();
    if (connected) {
        auto result = check_command.emit(command_id);
        auto status = result.wait_for(std::chrono::milliseconds(timeout_ms));
        return (std::future_status::ready == status && result.get());
    }
    return false;
})

CM_DEF( IsUserChoosenParkOutDirFromFicm,(), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x84)&&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x21 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x20 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x1F ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x31 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x32 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x33 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x34));
})

CM_DEF(IsNearLaneWithinThresholdForHNPUNPSwitch, (), {
    if(MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch).size() != 2) return false;
    CmResult check = std::any_of(MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch).begin(), MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch).end(), [](bool flag){return flag;});

    CM_TURN_TRUE(INFO, check, " LEFT %d, RIGHT %d",(uint8_t)(MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch)[0]), (uint8_t)MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch)[1]);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNearLaneWithinThreshold, (), {
    if(MREG_VAL_GET(near_lane_flag).size() != 2) return false;
    CmResult check = std::any_of(MREG_VAL_GET(near_lane_flag).begin(), MREG_VAL_GET(near_lane_flag).end(), [](bool flag){return flag;}) 
            && !CM(IsDuringNPLaneChange)()
            && !CM(IsDuringCPLaneChange)();

    
    CM_TURN_TRUE(INFO, check, " LEFT %d, RIGHT %d", (uint8_t)(MREG_VAL_GET(near_lane_flag)[0]), (uint8_t)MREG_VAL_GET(near_lane_flag)[1]);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCrossLane, (), {
    const auto &vehicle_config = MREG_VAL_GET(vehicle_param);
    const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
    const auto &info = MREG_VAL_GET(lane_info);
    const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd.crossing_lane);
    CmResult check = false;
    if (info.crossing_lane && (info.crossing_lane_type == LaneType::LANE_TYPE_DASHED || info.crossing_lane_type == LaneType::LANE_TYPE_SOLID)) {
        if(info.crossing_dis >= vehicle_config.vehicle_width * config.level_2_ratio_about_car_width){
            check = now_ns > info.crossing_lane_start_timestamp_ns + 100 * MS_TO_NS;
        }  else if (info.crossing_dis >= vehicle_config.vehicle_width * config.level_1_ratio_about_car_width){
            check = now_ns > info.crossing_lane_start_timestamp_ns + 500 * MS_TO_NS;
        }
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCrossLaneForRampDown, (), {
    const auto &vehicle_config = MREG_VAL_GET(vehicle_param);
    const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
    const auto &info = MREG_VAL_GET(lane_info);
    const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd.crossing_lane);
    CmResult check = false;
    if (info.crossing_lane && (info.crossing_lane_type == LaneType::LANE_TYPE_DASHED || info.crossing_lane_type == LaneType::LANE_TYPE_SOLID)) {
        if(info.crossing_dis >= vehicle_config.vehicle_width * config.level_2_ratio_about_car_width){
            check = now_ns > info.crossing_lane_start_timestamp_ns + 100 * MS_TO_NS;
        }  else if (info.crossing_dis >= vehicle_config.vehicle_width * config.level_1_ratio_about_car_width){
            check = now_ns > info.crossing_lane_start_timestamp_ns + 1000 * MS_TO_NS;
        }
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCrossLaneForSuppressionHNPUNPSwitch, (), {
    CmResult check = false;
    check = (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && !CM(IsDuringNPLaneChange)()
            && !CM(IsDuringCPLaneChange)() && (CM(IsCrossLane)() || CM(IsNearLaneWithinThresholdForHNPUNPSwitch)());
        
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

// for lpnp
CM_DEF(IsLPNPCanExit, (), {
    if(!MREG_VALMEM_GET(mff_config, lpnp_enable)){
        return true;
    }
    CmResult check = ((CM(IsCurrentInLPNPStandby)() || CM(IsCurrentInLPNPPassive)()) && !CM(IsUnderGround)()) ||
           (!MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp));

    CM_TURN_TRUE(INFO, check, "IsCurrentInLPNPStandby:%d,IsCurrentInLPNPPassive:%d,IsUnderGround:%d,through_slope_enter_lpnp:%d", 
            (bool)CM(IsCurrentInLPNPStandby)(),(bool)CM(IsCurrentInLPNPPassive)(),(bool)CM(IsUnderGround)(),MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp));
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPExecutorECUOK, (), {
    auto ecu_ok = CM(IsExecutorECUOK)(FunctionMode::APA, true) || 
                    (CM(IsCurrentInMappingActiveState)()&&
                    (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 3 ||MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->reserved[0] == 7));

    CmResult check = CM(IsSurrCameraOK)() && CM(IsFrontCameraNormal)() &&
                 ecu_ok && CM(IsIPDStatusOK)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsLPNPMappingODDSatisfied, (), {
    CmResult check = CM(IsUnderGround)() && !CM(IsLPNPEnterMappingSlopeOverLimit)() && !CM(IsLPNPMappingOverSpeed)() &&
                 CM(IsLPNPMappLightningSatisfied)()  && CM(IsDoorClosed)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCPDegradationWarning, (), {
    static bool result = false;
    const auto& info = MREG_VAL_GET(cp_apa_planning_info);
    bool check = info.degradation_info.mode == 0 && info.degradation_info.reason >= 0 && info.degradation_info.reason <=6 
                    && MREG_VAL_GET(HMI)->vehicle_speed_kph() >= 10;

    if (result != check) {
        result = check;
        if (!result) {
            MFF_LOG_INFO("%s check turns false.",__FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsLPNPSilentMappingSatisfied, (), {
    CmResult check = CM(IsLPNPExecutorECUOK)() &&
                 (!CM(IsCurrentInACCActiveState)() && !CM(IsCurrentInPilotActiveState)() &&
                  !CM(IsCurrentInHNPActiveState)() && !CM(IsCurrentInUNPActiveState)()) &&
                  !(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1 && !CM(IsDoorClosed)());

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPMappOverDistance, (), {
    CmResult check = MREG_VALMEM_GET(lpnp_report, total_learning_distance) > 
                                MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_learning_distance;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPSilentMappingOverTime, (), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, lpnp_silentmapping_phase) == LPNP_SilentMappingPhase::SILENT_MAPPING) &&
                 (MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).silent_map_start_timestamp_ns + 
                                       MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_learning_threshhold_sec* SEC_TO_NS < NOW_NS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPMappLightningSatisfied, (), {
    return true;
    CmResult check = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl > 50.0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCruisingODDSatisfied, (), {
    CmResult check = (MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP ||
                 MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::PNP ) &&
                 CM(IsUnderGround)() &&
                 CM(IsCruisingLightningSatisfied)() &&
                 CM(IsDoorClosed)() && CM(IsDriverPresent)() && CM(IsDriverBeltOk)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPMappingCanBeActivated, (), {
    
    const auto& cm = CFG_GET(parking.pnp.lpnp_in.mapping.user_start_mapping.cm);
    CmResult check = !CM(IsCurrentInActiveState)() && CM(IsCurrentInLPNPStandby)() && CM(IsUnderGround)() &&
                 !CM(IsLPNPEnterMappingSlopeOverLimit)() && !CM(IsLPNPMappingOverSpeed)() && 
                 CM(IsDoorClosed)() && CM(IsOnHighVoltage)() && CM(IsLPNPExecutorECUOK)() &&  CM(IsLPNPMappingActive)() && 
                 CM(IsInSilentParking)()&& CM(IsDriverPresent)() && CM(IsLPNPSwitchOn)() && CM(IsPowerModeOn)() && 
                 !CM(IsInExtremeDriveState)()&&CM(IsLpnpMapStorageSpaceAvailable)() && !CM(IsMapNumOverLimit)() &&
                 CM_ENABLE(IsMDCanEnterLpnpMapping, cm)();

    CM_TURN_TRUE(INFO, check, ".IsLpnpMapStorageSpaceAvailable:%d,IsMapNumOverLimit:%d",
            (bool)CM(IsLpnpMapStorageSpaceAvailable)(),(bool)CM(IsMapNumOverLimit)());
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEnterLpnpCruiseActivateSatisfiedExtension, (), {
    CmResult distance_check = CM(IsCurrentInLPNPCruisingInWaiting)() || (MREG_VALMEM_GET(lpnp_report, distance_to_target_park) > 5.0);
    CmResult check = (CM(IsCurrentInLPNPStandby)() || CM(IsCurrentInLPNPCruisingInWaiting)()) && CM(IsOnHighVoltage)() && 
                 CM(IsLPNPExecutorECUOK)() && !CM(IsInSuperECOMode)() && !CM(IsLPNPEnterCruisingSlopeOverLimit)() &&
                 !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && CM(IsCruisingODDSatisfied)()&& 
                 (CM(IsTheSteeringWheelAligned)() || CM(IsCurrentInLPNPCruisingInWaiting)()) && CM(IsLPNPSwitchOn)() &&
                 !CM(IsParkingFunctionalSafetyTriggered)() && CM(IsPowerModeOn)() && !CM(IsInExtremeDriveState)() &&
                 CM(IsRoutingResponseSuccess)() && distance_check && 
                 !CM(IsAirSuspensionAdjusting)();

    CM_TURN_TRUE(INFO, check, ".GetBrakePedalInput: %lf",MREG_VAL_GET(chassis_report_widget)->GetBrakePedalInput());
    CM_TURN_FALSE(WARN, check, ".GetBrakePedalInput: %lf",MREG_VAL_GET(chassis_report_widget)->GetBrakePedalInput());
    return check;
})


CM_DEF(IsLPNPMappingWithoutDriver, (), {
    CmResult check = (NOW_NS > MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_without_driver_start_timestamp_ns + 
                                    MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_mapping_without_driver_threshhold_sec * SEC_TO_NS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPMappingPgearWithoutDriverOvertime, (), {
    CmResult check = (NOW_NS > MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_pgear_without_driver_start_timestamp_ns + 
                                    MREG_VALMEM_GET(mff_config, lpnp_adaptor).max_mapping_pgear_without_driver_threshhold_sec * SEC_TO_NS);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsLPNPCanRetainMapping, (), {
    CmResult maunal_mapping_check = true;
    if(CM(IsCurrentInMaunalMapping)()){
        maunal_mapping_check = (CM(IsDoorClosed)() || CM(IsVehicleStationary)()) && 
                               !CM(IsLPNPMappingWithoutDriver)() && !CM(IsLPNPMappingPgearWithoutDriverOvertime)();
    }
    CmResult check =  maunal_mapping_check &&
                  CM(IsOnHighVoltage)() && CM(IsLPNPExecutorECUOK)() && 
                  !CM(IsLPNPEnterMappingSlopeOverLimit)() && !CM(IsLPNPRetainMappingOverSpeed)() &&
                  CM(IsLPNPSilentMappingSatisfied)() && !CM(IsMappingCheckOvertime)() && CM(IsUnderGround)()&& 
                  CM(IsPowerModeOn)() && CM(IsMDCanRetainLpnpMapping)()  && !CM(IsAirSuspensionAdjusting)() && CM(IsLPNPMappingSafetyFunctionsOff)();
    
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPCanRetainCruising, (), {
    // if(MREG_VALMEM_GET(mff_config, parking).lpnp.debug){
    //     MFF_LOG_INFO("debug lpnp, %s return true.", __FUNCTION__);
    //     return true;
    // }
    const auto& cm = CFG_GET(parking.pnp.lpnp_in.cruising.exit_cruising.stop_cruising_then_quit.cm);
    CmResult check = CM(IsOnHighVoltage)() && CM(IsLPNPExecutorECUOK)() &&
                  CM(IsCruisingODDSatisfied)() && CM(IsLPNPCruisingSafetyFunctionsOff)() &&
                 !CM(IsInWadeMode)() && !CM(IsRCTBActivated)() && !CM(IsAEBActive)() && 
                 CM(IsExecutorShakeHandsOK)(FunctionMode::APA)&&
                 !CM(IsLPNPCruisingRetainOverSpeed)()&&
                 !CM(IsPMADebounceError)() &&
                 CM(IsChargerUnplugged)() &&
                 !CM(IsParkingFunctionalSafetyTriggered)()&&
                 CM(IsPowerModeOn)() &&
                 CM(IsDriverBeltOk)() && !CM(IsAirSuspensionAdjusting)() &&
                 !(CM(IsGearReverseApplied)() && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 5) &&
                 CM_ENABLE(IsMDCanRetainLpnpCruising, cm)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})



CM_DEF(IsInLPNPState,(), {
    CmResult check = CM(IsLpnpParkingModeMapping)() || CM(IsLpnpParkingModeCruising)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsFrontHasCar, (), {
    CmResult check = MREG_VALMEM_GET(start_msg_info, has_car_ahead_8m);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLPNPMappingOverSpeed, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
            MREG_VALMEM_GET(mff_config, parking).max_lpnp_mapping_speed_kph;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCurrentInLPNPSearchingIn, (), {
    return MFF_MCORE::StateIsActive("StateLPNPSearchingin");
})

CM_DEF(IsCurrentInAPAPreactiveState, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_APA_PREACTIVE);
})

CM_DEF(IsCurrentInRADSPreactiveState, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_RADS_PREACTIVE);
})

CM_DEF(IsOtherFunctionActiveInMapping, (), {
    return CM(IsCurrentInAPAParkingActive)() || CM(IsCurrentInAPAPreactiveState)() || CM(IsCurrentInRADSParkingState)();
})

CM_DEF(IsCruisingLightningSatisfied, (), {
    return true;
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl >= 50);

    CM_TURN_TRUE(INFO, check, ". RLSAmbtLghtLvl:%d.", MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCruisingParkingInCanBeActivated, (), {
    // if(MREG_VALMEM_GET(mff_config, parking).lpnp.debug){
    //     MFF_LOG_INFO("debug lpnp, %s return true.", __FUNCTION__);
    //     return true;
    // }
    CmResult check = CM(IsApaParkingInCanBeActivated)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCruisingSlopeNeedWarning, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["SLOP_NEED_WARNING"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})

CM_DEF(IsNeedStopWhenUNPDowngrade, (), {
    CmResult check = MFF_MCORE::IsStateUnpState(MREG_VAL_GET(previous_state)) &&
                ((MFF_MCORE::IsStateCpActive(MREG_VAL_GET(target_state)) && !MFF_MCORE::IsStateHNPFakeActive(MREG_VAL_GET(target_state))) || MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state))) &&
                CM(IsVehicleStationary)() &&
                !CM(IsFrontHasCar)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsMappingCheckOvertime, (), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK)) &&
                 (NOW_NS > MREG_VALMEM_GET(lpnp_report, lpnp_time_counter). mapping_check_start_timestamp_ns + 30.0 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(GetMapofParkingLot, (), {
    CmResult check = CM(IsCurrentInLPNPStandby)() && CM(IsUnderGround)() &&
                 (MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::LPNP ||
                  MREG_VALMEM_GET(parking_report, parking_lot_type) == MFF_MCORE::ParkingLotType::PNP );
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNeedForceStopWhenUNPDowngrade, (), {
    CmResult check = MFF_MCORE::IsStateUnpState(MREG_VAL_GET(previous_state)) &&
                ((MFF_MCORE::IsStateCpActive(MREG_VAL_GET(current_state)) && !MFF_MCORE::IsStateHNPFakeActive(MREG_VAL_GET(current_state))) || MFF_MCORE::IsStateAccActive(MREG_VAL_GET(current_state))) &&
                CM(IsVehicleStationary)() &&
                !CM(IsFrontHasCar)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCurrentInMaunalMapping, (), {
    CmResult check = (MREG_VALMEM_GET( lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING)) ||
                 (MREG_VALMEM_GET( lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING)) ||
                 (MREG_VALMEM_GET( lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK));
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsNeedStopWhenCPDowngrade, (), {
    CmResult check = (MFF_MCORE::IsStateCpActive(MREG_VAL_GET(previous_state)) && !MFF_MCORE::IsStateHNPFakeActive(MREG_VAL_GET(previous_state))) &&
                MFF_MCORE::IsStateAccActive(MREG_VAL_GET(target_state)) &&
                CM(IsVehicleStationary)() &&
                !CM(IsFrontHasCar)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsLPNPMappingChecking, (), {
    return (maf_system_manager::LPNPMappingStatusEnum::SAVING_MAP ==
            MREG_VALMEM_GET(lpnp_mapping_info, mapping_status));
})

//lpnp
//触屏信号
CM_DEF(IsLPNPCruisingActiveCmd, (), {
    bool result = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x13);    
    if(result){
        MFF_LOG_INFO("%s is true.", __FUNCTION__);
    }
    return result;
})
//拨杆信号
CM_DEF(IsLPNPCruisingActiveCmdFromSCU, (), {
    CmResult result = CM(IsCurrentInLPNPStandby)() && ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & 0x4000) == 0x4000);
    if(result){
        MFF_LOG_INFO("%s is true.", __FUNCTION__);
    }
    return result;
})

CM_DEF(IsLPNPCruisingQuitCmdFromSCU, (), {
    return CM(IsLpnpParkingModeCruising)() && 
           ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & 0x8000) == 0x8000);
})

CM_DEF(IsLPNPMappingCmd, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x10 ||
             MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x11));
})

CM_DEF(IsLPNPFinishMappingCmd, (), {
    bool result = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) -> RembBldMapResp == 2);
    if(result){
        MFF_LOG_INFO("%s is true.", __FUNCTION__);
    }
    return result;
})

CM_DEF(IsMappingQuitFromFicm, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x5);
})

CM_DEF(IsLPNPAutoSearchingCmd, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC464 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x01);
})

CM_DEF(IsLPNPCruisingCmdFromParkingNearby, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x13);
})

CM_DEF(IsAPAParkinFromFicmInParkingNearby, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC462 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] >= 0x0);
})

CM_DEF(IsAPAParkinFromFicmInParkingNearbyWithVoice, (), {
    return (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC462 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] >= 0x0);
})

CM_DEF(IsCurrentNearbyTargetParkingslots, (), {
    CmResult check = (MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED) &&
                 (MREG_VALMEM_GET(lpnp_report, distance_to_target_slot) < 10.0);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCurrentNearbyTargetParkingslotsForAutoSearching, (), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, distance_to_target_slot) < 2.0);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsTrajectoryNeedRecordedInLPNP, (), {
    CmResult check = false;
    if (CM(IsLpnpParkingModeNone)()){
        check = MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE);
    }else if(CM(IsLpnpParkingModeMapping)()){
        check = (MREG_VALMEM_GET( lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING)) ||
                (MREG_VALMEM_GET( lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING));
    }
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsNeedForceStopWhenCPDowngrade, (), {
    CmResult check = (MFF_MCORE::IsStateCpActive(MREG_VAL_GET(previous_state)) && !MFF_MCORE::IsStateHNPFakeActive(MREG_VAL_GET(previous_state))) &&
                MFF_MCORE::IsStateAccActive(MREG_VAL_GET(current_state)) &&
                CM(IsVehicleStationary)() &&
                !CM(IsFrontHasCar)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDoorOpenNeedToReminder, (), {
    CmResult check = (CM(IsDriverDoorOpen)() && (CM(IsGearParkApplied)() || CM(IsGearNeutralApplied)()) &&
                  CM(IsDriverPresent)() && CM(IsDriverBeltOk)()) ||
                 (CM(IsDriverDoorOpen)() && !CM(IsGearParkApplied)() && !CM(IsGearNeutralApplied)()) ||
                 (!CM(IsCabinDoorClosed)() && !CM(IsDriverDoorOpen)());

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(ConditionEnterRADS, (), {
    CmResult check = CM(IsLpnpParkingModeNone)() &&
            MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE) &&
            CM(IsAvailableRouteExist)() && !CM(IsAPASlopeOverLimit)() && !CM(IsInOneHITMode)() && 
            !CM(IsSCMActivated)() &&!CM(IsAirSuspensionAdjusting)()&& !CM(IsInTraceMode)() && !CM(IsInWadeMode)() && !CM(IsCurrentInActiveState)() &&
            CM(IsSystemModeNormal)() && !CM(IsRCTBActivated)() && !CM(IsAEBActive)() && CM(IsHDCAPAOFF)() && CM(IsActiveSafetyFunctionsOff)() &&
            !CM(IsInExtremeDriveState)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHNPDiagFaultNeedReminder, (), {
    const auto &info = MREG_VAL_GET(hnp_planning_info);
    CmResult check = (MREG_VAL_GET(current_timestamp_ns) < info.report_timestamp_ns +
                      MREG_VALMEM_GET(mff_config, max_heartbeat_wait_time_sec) * SEC_TO_NS &&
                  (info.fault_diagnosis_info.has_fault == true) &&
                  (info.fault_diagnosis_info.fault_type == 7));
    
    CM_TURN_TRUE(INFO, check, ". fault_type is %d:",info.fault_diagnosis_info.fault_type);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsABSActiveCM, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetAbsActive();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRPAConfirmingOverTime, (), {
    CmResult check = false;
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    check = MREG_VAL_GET(current_timestamp_ms) >
            MREG_VALMEM_GET(apa_time_counter, rpa_confiming_start_timestamp_ms) +
                static_cast<int64_t>(config.max_rpa_confirming_wait_time_sec * SEC_TO_MS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLiteAVPConfirmingOverTime, (), {
    static bool result = false;
    bool check = false;
    const auto& config = MREG_VALMEM_GET(mff_config, parking);
    check = MREG_VALMEM_GET(apa_time_counter, liteAVP_confirm_start_timestamp_ns) != 0 &&
            NOW_NS >
            MREG_VALMEM_GET(apa_time_counter, liteAVP_confirm_start_timestamp_ns) +
                static_cast<int64_t>(config.max_avp_confirming_wait_time_sec * SEC_TO_NS);
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsUNPCurrentInHDMAPRunningMode, (), {
    CmResult check = (MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode) == NPRunningMode::HDMAP);

    CM_TURN_TRUE(INFO, check, "current_unp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode));
    CM_TURN_FALSE(WARN, check, "current_unp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode));
    return check;
})
CM_DEF(IsHNPCurrentInHDMAPRunningMode, (), {
    CmResult check = (MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode) == NPRunningMode::HDMAP);

    CM_TURN_TRUE(INFO, check, ".current_hnp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode));
    CM_TURN_FALSE(WARN, check, ".current_hnp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode));
    return check;
})

CM_DEF(IsESPActiveCM, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetEspActive();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsUNPCurrentInDDLDRunningMode, (), {
    CmResult check = (MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode) == NPRunningMode::DDLD);

    CM_TURN_TRUE(INFO, check, ".current_unp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode));
    CM_TURN_FALSE(WARN, check, ".current_unp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_unp_mode));
    return check;
})
CM_DEF(IsHNPCurrentInDDLDRunningMode, (), {
    CmResult check = (MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode) == NPRunningMode::DDLD);

    CM_TURN_TRUE(INFO, check, ".current_hnp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode));
    CM_TURN_FALSE(WARN, check, ".current_hnp_mode is %d", (uint8_t)MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode));
    return check;
})

CM_DEF(IsAirSuspensionAdjusting, (), {
    static bool result = false;
    bool check = (MREG_VALMEM_GET(vehvarconfig, CE_14) != 0x14) && (MREG_VALMEM_GET(vehvarconfig, CE_11) == 1) &&
                    (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) -> RembParkngInMapngReq == 1);

                    
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.current_car_type:%d,CE_11:%d,CE_14:%d,RembParkngInMapngReq:%d", __FUNCTION__, 
            MREG_VAL_GET(current_car_type),MREG_VALMEM_GET(vehvarconfig, CE_11),MREG_VALMEM_GET(vehvarconfig, CE_14),MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) -> RembParkngInMapngReq);
        } else {
            MFF_LOG_WARN("%s check turns false.current_car_type:%d,CE_11:%d,CE_14:%d,RembParkngInMapngReq:%d", __FUNCTION__, 
            MREG_VAL_GET(current_car_type),MREG_VALMEM_GET(vehvarconfig, CE_11),MREG_VALMEM_GET(vehvarconfig, CE_14),MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) -> RembParkngInMapngReq);
        }
    }
    return result;
})


CM_DEF(IsADASRequestHbeam, (), {
    const auto config = MREG_VALMEM_GET(mff_config, ihc_adaptor);
    CmResult check = (MREG_VAL_GET(adas_status).ihc.hb_enable == 1) &&
                 (static_cast<int64_t>(MREG_VAL_GET(current_timestamp_ns) -
                                     MREG_VAL_GET(ihc_highbeam_starttime_ns)) > config.highbeam_requset_debounce_timestamp_s * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsCameraStatusOkForIHC, (), {
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool check_front_far =
        (all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end()) &&
        (all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToExternalCode() == 0);
    bool check_front_wide =
        (all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end()) &&
        (all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToExternalCode() == 0);
    CmResult check = check_front_far && check_front_wide;

    CM_TURN_TRUE(INFO, check, ".camera(front_far:%d, front_wide:%d).",check_front_far, check_front_wide);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsFrontWiperHighForIHC, (), {
    const auto config = MREG_VALMEM_GET(mff_config, ihc_adaptor);
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts == 6) &&
                 (MREG_VAL_GET(current_timestamp_ns) -
                        MREG_VAL_GET(last_high_level_wiping_time_ns) > config.high_wier_debounce_timestamp_s * SEC_TO_NS);
    

    CM_TURN_TRUE(INFO, check, ".wiper:%d,last_high_level_wiping_time_ns:%lu.",
                         MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts,
                         MREG_VAL_GET(last_high_level_wiping_time_ns));
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRLSSOkForIHC, (), {
    const auto config = MREG_VALMEM_GET(mff_config, ihc_adaptor);
    CmResult check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl < config.min_light_intensity) &&
                 (MREG_VAL_GET(current_timestamp_ns) -
                        MREG_VAL_GET(last_dark_time_ns) > config.dark_debounce_timestamp_s * SEC_TO_NS);

    CM_TURN_TRUE(INFO, check, "%d", MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl);
    CM_TURN_FALSE(WARN, check, "%d", MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl);
    return check;
})

CM_DEF(IsUnpMapOddWithinThreshold, (), {
    if (!CM(IsMapOddValid)()) return false;

    const auto &config = MREG_VAL_GET(mff_config);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);

    int32_t odd_distance = config.pilot.odd.unp_odd_inhibit_distance_m;

    CmResult check = std::find_if(odd_events.begin(), odd_events.end(), [odd_distance](auto odd) {
                     return (static_cast<ODDType>(odd.type.value) != ODDType::HIGHWAY && static_cast<ODDType>(odd.type.value) != ODDType::URBAN &&
                            static_cast<ODDType>(odd.type.value) != ODDType::HDMAP && static_cast<ODDType>(odd.type.value) != ODDType::Landtopo &&
                            static_cast<ODDType>(odd.type.value) != ODDType::ODD_INVALID_LINE)  && odd.distance < odd_distance && odd.distance > 0;
                 }) != odd_events.end();

    
    CM_TURN_TRUE(INFO, check, " threshold: %d.", odd_distance);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsNSPStandbyCanBeActivated,(),{
    CmResult check = !CM(IsAPASlopeOverLimit)() &&
                    MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 20 &&
                    !CM(IsSCMActivated)() &&!CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInWadeMode)() && !CM(IsInTraceMode)() &&
                    CM(IsInSilentParking)() && !CM(IsInExtremeDriveState)() && MREG_VAL_GET(nrp_switch) && CM(IsVehicleHasLidar)()
                    && CM(IsMDCanEnterNrp)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPActiveCanBeActivated,(),{
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 0.1
                 && CM(IsDoorClosed)() && CM(IsDriverBeltOk)() && CM(IsMDCanEnterNrp)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPCompletedWithinTime,(),{
    CmResult check = !MREG_VAL_GET(nsp_planning_is_ok_with_brake) &&
                                MREG_VALMEM_GET(apa_time_counter, nsp_complete_start_timestamp_ns) != 0 &&
                                (NOW_NS <  MREG_VALMEM_GET(apa_time_counter, nsp_complete_start_timestamp_ns) +
                5 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPPauseFromFicm, (), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24)&&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x3);
})

CM_DEF(IsNSPResumeFromFicm, (), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x4);
})

CM_DEF(IsNSPRequestFromFicm, (), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2e);
})

CM_DEF(IsNSPActiveReqFromFicm,(), {
    return ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
            MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x2d);
})

CM_DEF(IsNSPObstacleAheadOvertime,(),{
    CmResult check = !MREG_VAL_GET(nsp_planning_is_ok_with_brake) && (MREG_VALMEM_GET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns) != 0) && (NOW_NS >
             MREG_VALMEM_GET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns) +
                10 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPObstacleAhead,(), {
    CmResult check = MREG_VAL_GET(nsp_info_report).obstruction;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPRetainActiveCondition,(), {
    CmResult check = !CM(IsPNPPlanningCompleteFail)() && CM(IsOnHighVoltage)() && !CM(IsRCTBActivated)() && !CM(IsAEBActivated)() &&
                        CM(IsActiveSafetyFunctionsOff)() && !CM(IsInCampMode)() &&
                        !CM(IsSCMActivated)() &&!CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInWadeMode)() && !CM(IsNSPSpeedHigh)() &&
                        !CM(IsAPASlopeOverLimit)() &&
                        CM(IsExecutorECUOK)(FunctionMode::APA, true) && CM(IsIPDStatusOK)() && CM(IsSurrCameraOK)() && CM(IsUSSOK)() && CM(IsExecutorShakeHandsOK)(FunctionMode::APA) && 
                        CM(IsLidarSensorSetOK)() && CM(IsMDCanRetainNrp)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPRetainConfirmCondition,(), {
    CmResult check =  CM(IsOnHighVoltage)() && !CM(IsRCTBActivated)() && !CM(IsAEBActivated)() &&
                        CM(IsActiveSafetyFunctionsOff)() && !CM(IsInCampMode)() &&
                        !CM(IsSCMActivated)() && !CM(IsAirSuspensionAdjusting)()&& CM(IsHDCAPAOFF)() && !CM(IsInWadeMode)() && !CM(IsInTraceMode)()  && !CM(IsNSPSpeedHigh)() &&
                        !CM(IsAPASlopeOverLimit)() &&
                        CM(IsExecutorECUOK)(FunctionMode::APA, true) && CM(IsIPDStatusOK)() && CM(IsSurrCameraOK)() && CM(IsUSSOK)() && 
                        CM(IsLidarSensorSetOK)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNspJudgePausingOvertime,(), {
    CmResult check = (MREG_VALMEM_GET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns) != 0) && (NOW_NS >
             MREG_VALMEM_GET(apa_time_counter, nsp_judge_pausing_start_timestamp_ns) +
                5 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNspPausingOvertime,(), {
    CmResult check = !MREG_VAL_GET(nsp_planning_is_ok_with_brake) && (MREG_VALMEM_GET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns) != 0) && (NOW_NS >
             MREG_VALMEM_GET(apa_time_counter, nsp_suspend_pausing_start_timestamp_ns) +
                60 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNspActiveStandstillOvertime,(), {
    CmResult check = MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_93_NSP_ACTIVATED) &&
    (MREG_VALMEM_GET(apa_time_counter, nsp_active_standstill_start_timestamp_ns) != 0) && (NOW_NS >
             MREG_VALMEM_GET(apa_time_counter, nsp_active_standstill_start_timestamp_ns) +
                30 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNspActiveStandstillConditionToPause,(), {
    CmResult check = MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_93_NSP_ACTIVATED) &&
    (MREG_VALMEM_GET(apa_time_counter, nsp_active_standstill_start_timestamp_ns) != 0) && (NOW_NS >
             MREG_VALMEM_GET(apa_time_counter, nsp_active_standstill_start_timestamp_ns) +
                10 * SEC_TO_NS) && CM(IsNSPObstacleAhead)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsNSPODDReady,(), {
    CmResult check = MREG_VAL_GET(nsp_info_report).width_mode == 1;
        CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "width_mode:%d", MREG_VAL_GET(nsp_info_report).width_mode);
    return check;
})

CM_DEF(IsNSPSpeedHigh, (), {
    CmResult check =
        (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_92_NSP_CONFIRMING) &&
         ((MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() ==
               maf_endpoint::Gear::DRIVE &&
           MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 20) ||
          (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() ==
               maf_endpoint::Gear::REVERSE &&
           MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 8))) ||
        (!MREG_VAL_GET(nsp_planning_is_ok_with_brake) &&
         MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 5);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsInNSPActiveState,(), {
    CmResult check =    MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_93_NSP_ACTIVATED) ||
                                MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_94_NSP_PAUSED) ||
                                MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsVehicleHasLidar,(), {
    CmResult check = MREG_VAL_GET(vehvarconfig).CE_10 != 0;
     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNSPArrivedToDest,(), {
    CmResult check = MREG_VAL_GET(nsp_info_report).prepare_to_complete == true;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNPAutoLaneChangeReturn, (), {
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info) : MREG_VAL_GET(unp_planning_info);
    // only processing will inhibit
    CmResult check = (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) &&
                 (2 == info.lane_change_return_reason);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDDLDHNPUmatchInhibit, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &inhibit_threshold = config.pilot.inhibit_ddld_np_unmatch_upgrade_sec;
    
    CmResult check = MREG_VAL_GET(current_timestamp_s) < MREG_VAL_GET(ddld_hnp_unmatch_inhibit_timestamp_s) + inhibit_threshold;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDDLDUNPUmatchInhibit, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &inhibit_threshold = config.pilot.inhibit_ddld_np_unmatch_upgrade_sec;
    
    CmResult check = MREG_VAL_GET(current_timestamp_s) < MREG_VAL_GET(ddld_unp_unmatch_inhibit_timestamp_s) + inhibit_threshold;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDDLDHNPLaneChangeMissedInhibit, (), {
    CmResult check = MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsDDLDUNPLaneChangeMissedInhibit, (), {
    CmResult check = MREG_VAL_GET(ddld_unp_lane_change_missed_inhibit_flag) || MREG_VAL_GET(is_latest_lane_change_point_downgrade);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNeedSuppressCameraDetection, (), {
    CmResult check = MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorFold() || 
                            MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorClosing() || 
                            MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorOpenning();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsSteeringAngleInhibitNPSwitch, (), {
    CmResult check = MREG_VAL_GET(current_timestamp_ms) < MREG_VAL_GET(steering_angle_inhibit_np_switch_timestamp_ms) + 500;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsCurrentInLPNPCruisingPreActive, (), {
    return MFF_MCORE::StateIsActive(MFF_MCORE::NAME_STATE_CRUISING_PREACTIVE); 
})

CM_DEF(IsReadyForLidarCalib, (), {
    const auto& cm = CFG_GET(lidar_online_calib.active.cm);
    
    CmResult check = CM_ENABLE(IsAirSuspensionNormal, cm)() &&
                 CM_ENABLE(IsAirSuspensionCalib, cm)() &&
                 CM_ENABLE(IsAirSuspensionSuccess, cm)() &&
                 MREG_VAL_GET(vehvarconfig).CE_10 > 0 &&
                 CM_ENABLE(IsLidarHardwareOK, cm)() &&
                 !CM_ENABLE(IsLidarCalibrationOK, cm)() &&// 某雷达处于未标定状态
                 !CM_ENABLE(IsLidarOnlineCalibError, cm)() &&// 本次点火循环未发生异常警告
                 CM_ENABLE(IsLidarOnlineSwitchOn, cm)();// 在线标定云端配置打开
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    // // 打印所有条件
    // MFF_LOG_INFO("CM(IsReadyForLidarCalib)() is %d", result);
    // MFF_LOG_INFO("CM(IsAirSuspensionNormal)() is %d", CM(IsAirSuspensionNormal)());
    // MFF_LOG_INFO("CM(IsAirSuspensionCalib)() is %d", CM(IsAirSuspensionCalib)());
    // MFF_LOG_INFO("CM(IsAirSuspensionSuccess)() is %d", CM(IsAirSuspensionSuccess)());
    // MFF_LOG_INFO("MREG_VAL_GET(vehvarconfig).CE_10 is %d", MREG_VAL_GET(vehvarconfig).CE_10);
    // MFF_LOG_INFO("CM(IsLidarHardwareOK)() is %d", CM(IsLidarHardwareOK)());
    // MFF_LOG_INFO("!CM(IsLidarCalibrationOK)() is %d", !CM(IsLidarCalibrationOK)());
    // MFF_LOG_INFO("!CM(IsLidarOnlineCalibError)() is %d", !CM(IsLidarOnlineCalibError)());
    // MFF_LOG_INFO("CM(IsLidarOnlineSwitchOn)() is %d", CM(IsLidarOnlineSwitchOn)());

    return check;
})

CM_DEF(IsStopForLidarCalib, (), {
    const auto& cm = CFG_GET(lidar_online_calib.deactive.cm);
    CmResult check = !CM_ENABLE(IsAirSuspensionNormal, cm)() ||
                 !CM_ENABLE(IsAirSuspensionCalib, cm)() ||
                 !CM_ENABLE(IsAirSuspensionSuccess, cm)() ||
                 MREG_VAL_GET(vehvarconfig).CE_10 <= 0 ||
                 !CM_ENABLE(IsLidarHardwareOK, cm)();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    // MFF_LOG_INFO("CM(IsStopForLidarCalib)() is %d", result);
    // MFF_LOG_INFO("!CM(IsAirSuspensionNormal)() is %d", !CM(IsAirSuspensionNormal)());
    // MFF_LOG_INFO("!CM(IsAirSuspensionCalib)() is %d", !CM(IsAirSuspensionCalib)());
    // MFF_LOG_INFO("!CM(IsAirSuspensionSuccess)() is %d", !CM(IsAirSuspensionSuccess)());
    // MFF_LOG_INFO("MREG_VAL_GET(vehvarconfig).CE_10 is %d", MREG_VAL_GET(vehvarconfig).CE_10);
    // MFF_LOG_INFO("!CM(IsLidarHardwareOK)() is %d", !CM(IsLidarHardwareOK)());

    return check;
})

CM_DEF(IsLidarOnlineSwitchOn, (), {
    CmResult check = MREG_VAL_GET(lidar_online_calib_switch) != 0x0;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLidarOnlineCalibError, (), {
    CmResult check = MREG_VAL_GET(lidar_online_calib_exceed_thre);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

// lidar_id left : 0; right : 1
CM_DEF(IsLidarOnlineCalibProcessing, (int lidar_id), {
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;
    const auto& lidar_online_processing_flags = MREG_VAL_GET(lidar_online_processing_flags);

    if(lidar_num == 1 && 1 == lidar_id){
        return false;
    }

    CmResult check =  lidar_id < (int)lidar_online_processing_flags.size() && lidar_online_processing_flags[lidar_id];

        CM_TURN_TRUE(INFO, check, " lidar_id %s", lidar_id == 0 ? "left" : "right");
    CM_TURN_FALSE(WARN, check, " lidar_id %s", lidar_id == 0 ? "left" : "right");
    return check;
})


CM_DEF(IsTrunkOpen,(),{
    return MREG_VAL_GET(body_report_widget)->CheckIsTrunkOpen();
})

CM_DEF(IsBonnetOpen,(),{
    return MREG_VAL_GET(body_report_widget)->CheckIsBonnetOpen();
})


CM_DEF(IsSentryResponseOvertime,  (), {
    CmResult check = false;
    check = MREG_VAL_GET(sentry_info_report).sentry_switch_flag &&
        MREG_VAL_GET(sentry_info_report).send_sentry_request_start_timestamp_ns != 0 &&
                (NOW_NS > MREG_VAL_GET(sentry_info_report).send_sentry_request_start_timestamp_ns  +
             120 * SEC_TO_NS);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
             
CM_DEF(IsTheSteeringWheelAligned, (), {
    double max_angle = 90.0;
    double steering_angle = std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree());
    CmResult check = (MREG_VAL_GET(current_timestamp_ns) < MREG_VAL_GET(chassis_report_widget)->GetSteeringReportTimeStampNS() + 1 * SEC_TO_NS && steering_angle <= max_angle);

        CM_TURN_TRUE(INFO, check, "%f", steering_angle);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPLatJerkInhibitActive, (), {
    CmResult check = MREG_VAL_GET(unp_planning_info).function_exit_info == 2;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPRouteDeparture, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.match_status == 2 && info.offroute_type == 1);

        CM_TURN_TRUE(INFO, check, " match_status: %u, offroute_type %u", info.match_status, info.offroute_type);
    CM_TURN_FALSE(WARN, check, " match_status: %u, offroute_type %u", info.match_status, info.offroute_type);
    return check;
})

CM_DEF(IsFrontWiperNeedReminder, (), {
    CmResult check = false;

    if ((MREG_VAL_GET(body_report_widget)->GetFrontWiperState() != maf_endpoint::WiperStateType::MANUAL_HIGH) &&
        (MREG_VAL_GET(body_report_widget)->GetFrontWiperState() != maf_endpoint::WiperStateType::MIST_FLICK)) {
        check = false;
    } else {
        check = (MREG_VAL_GET(current_timestamp_ns) - MREG_VAL_GET(last_high_level_wiping_time_ns) >
                 3.5 * SEC_TO_NS);
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsPNPGetRoute, (), {
    const auto &info = MREG_VAL_GET(pnp_planning_info);
    CmResult check = (MREG_VAL_GET(current_timestamp_ns) <
                      info.report_timestamp_ns +
                          MREG_VALMEM_GET(mff_config, max_heartbeat_wait_time_sec) * SEC_TO_NS &&
                  (info.match_status == 4 || info.match_status == 5|| info.match_status == 2));

    
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, ", match_status: %u, mff stamp: %lu, np_planning stamp: %lu", info.match_status, MREG_VAL_GET(current_timestamp_ns),
               info.report_timestamp_ns);
    return check;
})

CM_DEF(IsLpnpCruiseActiveToStoppingExtension,(),{
    return CM(IsLPNPCruisingRetainOverSpeed)();
})

CM_DEF(IsLPNPCruisingRetainOverSpeed, (), {
    CmResult check = (MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() >
            MREG_VALMEM_GET(mff_config, parking).max_lpnp_retain_cruising_speed_kph);


    CM_TURN_TRUE(INFO, check, "current speed:%f,max_lpnp_retain_cruising_speed_kph:%f.",
            MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH(),
            MREG_VALMEM_GET(mff_config, parking).max_lpnp_retain_cruising_speed_kph);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsUNPNearNextGuidanceInhibitActive, (), {
    const double& distance_to_next_guidance = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.navi_dest.eta;
    CmResult check = (distance_to_next_guidance < 120.0);

    CM_TURN_TRUE(INFO, check, "distance_to_next_guidance: %f", distance_to_next_guidance);
    CM_TURN_FALSE(WARN, check, "distance_to_next_guidance: %f", distance_to_next_guidance);
    return check;
})

CM_DEF(IsUNPNearTurnAroundInhibitActive, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    bool IsOddDistance = false;
    MFF_FOR_START(const auto &odd : odd_events) {
        if (odd.type.value == 106) {
            if(odd.distance <= 120.0 && odd.end_distance >= 0){
                IsOddDistance = true;
            }
            break;
        }
        MFF_FOR_END
    }
    CmResult check = false;
    if (IsOddDistance || info.uturn_info.is_in_uturn == true) {
        check = true;
    }

    CM_TURN_TRUE(INFO, check, "IsOddDistance: %d,info.is_in_uturn: %d",IsOddDistance,info.uturn_info.is_in_uturn);
    CM_TURN_FALSE(INFO, check, "IsOddDistance: %d,info.is_in_uturn: %d",IsOddDistance,info.uturn_info.is_in_uturn);
    return check;
})

CM_DEF(IsCameraForbidIHCSwitchOn, (), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch2 == 1);

    CM_TURN_TRUE(INFO, check, " switch: %d", MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch2);
    CM_TURN_FALSE(WARN, check, " switch: %d", MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch2);
    return check;
})

CM_DEF(IsFourDoorsClosed, (), {
    return !MREG_VAL_GET(body_report_widget)->CheckIsDriverDoorOpen()&&
    !MREG_VAL_GET(body_report_widget)->CheckIsFrontPassengerDoorOpen() &&
        !MREG_VAL_GET(body_report_widget)->CheckIsRearRightDoorOpen() &&
        !MREG_VAL_GET(body_report_widget)->CheckIsRearLeftDoorOpen();
})

CM_DEF(IsDriverDoorsClosed, (), {
    return !MREG_VAL_GET(body_report_widget)->CheckIsDriverDoorOpen();
})

CM_DEF(IsFrontPassengerDoorsClosed, (), {
    return !MREG_VAL_GET(body_report_widget)->CheckIsFrontPassengerDoorOpen();
})

CM_DEF(IsRearRightDoorsClosed, (), {
    return !MREG_VAL_GET(body_report_widget)->CheckIsRearRightDoorOpen();
})

CM_DEF(IsRearLeftDoorsClosed, (), {
    return !MREG_VAL_GET(body_report_widget)->CheckIsRearLeftDoorOpen();
})

CM_DEF(IsVehicleAlmostStationary, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);

    CmResult check = debounce_strategy_manager["VEHICLE_STATIONARY"];

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsCurrentInLPNPCruisingInWaiting, (), {
    return MFF_MCORE::StateIsActive("StateCruisingInWaiting"); })


CM_DEF(IsCruisingWaitingInDirectionAvailable, (), {
    CmResult check = false;

    if(MREG_VALMEM_GET(cp_apa_planning_info,available_park_out_direction) &
        MREG_VAL_GET(chosen_parking_out_direction)) {
        check = true;
    }

    CM_TURN_TRUE(INFO, check, "available_direction:%d, chosen_direction:%d.", MREG_VALMEM_GET(cp_apa_planning_info,available_park_out_direction),
                        MREG_VAL_GET(chosen_parking_out_direction));
    CM_TURN_FALSE(WARN, check, "available_direction:%d, chosen_direction:%d.", MREG_VALMEM_GET(cp_apa_planning_info,available_park_out_direction),
                        MREG_VAL_GET(chosen_parking_out_direction));
    return check;
})

CM_DEF(IsLPNPSwitchOn, (), {
    CmResult check = (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.reserved_status12.ReservedSubElement_u8 == 0x2);

    CM_TURN_TRUE(INFO, check, ", switch: %u", MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.reserved_status12.ReservedSubElement_u8);
    CM_TURN_FALSE(WARN, check, ", switch: %u.",MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.reserved_status12.ReservedSubElement_u8);
    return check;
})


CM_DEF(IsLPNPLocalizationValid, (), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, mla_egopose_status) == 5);
    CM_TURN_TRUE(INFO, check, ",status: %lu",MREG_VALMEM_GET(lpnp_report, mla_egopose_status));
    CM_TURN_FALSE(WARN, check, ", status: %lu.",MREG_VALMEM_GET(lpnp_report, mla_egopose_status));
    return check;
})

CM_DEF(IsOdFollowable, (), {
    CmResult check =  MREG_VAL_GET(follow_object).ID != 0 && MREG_VAL_GET(FollowCPReport).is_gostraight == true;
    CM_TURN_TRUE(INFO, check, "track_id: %ld",MREG_VAL_GET(follow_object).ID);
    CM_TURN_FALSE(WARN, check, "track_id: %ld",MREG_VAL_GET(follow_object).ID);
    return check;
})

CM_DEF(IsCurrentInFollowCPActiveState, (), {
    return IsFollowCPActive(MREG_VAL_GET(current_state)); })



CM_DEF(IsFollowCpSwitchON, (), {
    CmResult check =  (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch4 == 1) && MREG_VAL_GET(FollowCPReport).is_in_highway == true;

    CM_TURN_TRUE(INFO, check, ", switch is: %d",  MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch4);
    CM_TURN_FALSE(WARN, check, ", switch is: %d",  MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch4);
    return check;
})

CM_DEF(IsRetainFollowCpSatisfied, (), {
    CmResult check = MREG_VAL_GET(FollowCPReport).is_followcar_exist == true && CM(IsFollowCpSwitchON)() &&  !MREG_VAL_GET(FollowCPReport).is_followcar_confirm 
                    && MREG_VAL_GET(FollowCPReport).is_followcar_out_of_range == false && MREG_VAL_GET(FollowCPReport).is_in_highway == true;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, ", is_followcar_exist %d ,IsFollowCpSwitchON %d,is_followcar_confirm %d,is_followcar_out_of_range%d ,is_in_highway %d", MREG_VAL_GET(FollowCPReport).is_followcar_exist ,(bool)CM(IsFollowCpSwitchON)(),MREG_VAL_GET(FollowCPReport).is_followcar_confirm,
               MREG_VAL_GET(FollowCPReport).is_followcar_out_of_range,MREG_VAL_GET(FollowCPReport).is_in_highway);
    return check;

})


CM_DEF(IsLPNPRetainMappingOverSpeed, (), {
    CmResult check = (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE &&
                    MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()> 35.0) ||           
                 (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE &&
                    MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH()> 25.0);

     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsPowerModeOn,(), {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysPwrMd;
      CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysPwrMd);
    CM_TURN_FALSE(WARN, check, "%d",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysPwrMd);
    return check;
})

CM_DEF( IsLPNPCruisingSafetyFunctionsOff,(), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x800) != 0x800) && //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x1000) != 0x1000) && //TCS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x4000) != 0x4000) && // VSE
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x100) != 0x100) && // HDCAPA
                  ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x400) != 0x400); //EBD
      CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(WARN, check, "%d",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    return check;
})

CM_DEF( IsLPNPMappingSafetyFunctionsOff,(), {
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x800) != 0x800) && //ABS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x1000) != 0x1000) && //TCS
                 ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x4000) != 0x4000);// VSE
                 
    CM_TURN_TRUE(INFO, check, "%d",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    CM_TURN_FALSE(WARN, check, "%d",MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts);
    return check;
})

CM_DEF(IsUNPSwitchOn, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    if (config.pilot.odd.hnp_need_hack_icm_switch) {
        return true;
    }  // TODO: hack for HNP test
    static bool result = false;
    bool check = false;
    
    
    check = MREG_VAL_GET(hmi_widget)->IsUnpSwitchOn();
    
     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
//true 极限出库激活
CM_DEF(IsInExtremeDriveState,(), {
    const uint8_t drive_state = MREG_VAL_GET(extreme_drive_status);
    CmResult check = (drive_state == 1 || drive_state == 2);

         CM_TURN_TRUE(INFO, check, ",drive_state:%d", drive_state);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRoutingResponseSuccess,(), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, map_routing_request_seq) == 0)||
                ((MREG_VALMEM_GET(lpnp_report, map_routing_request_seq) > 0) && MREG_VALMEM_GET(lpnp_report, map_routing_response));

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsLpnpCruisingReadyTips, (), {
    CmResult is_parkout_available = CM(IsLPNPLocalizationValid)() && CM(IsCarInParkingSpace)() &&
                                CM(IsLPNPParkingoutDirectionAllowed)() &&
                                MREG_VALMEM_GET(lpnp_report, tour_total_length) > 5;
    CmResult is_cruising_available = (MREG_VAL_GET(pnp_planning_info).match_status == 4) && 
                                !CM(IsCarInParkingSpace)() &&
                                (MREG_VALMEM_GET(lpnp_report, distance_to_target_park) > 5.0);

    CmResult check = CM(IsInSilentParking)() && 
                    CM(IsLPNPSwitchOn)() &&
                    (is_cruising_available || is_parkout_available) &&
                    (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::DRIVE) &&
                    CM(IsDoorClosed)() &&
                    CM(IsDriverPresent)() &&
                    CM(IsDriverBeltOk)() &&
                    !CM(IsLPNPEnterCruisingSlopeOverLimit)() &&
                    CM(IsLPNPExecutorECUOK)()&&
                    !CM(IsInExtremeDriveState)()&& CM(IsRoutingResponseSuccess)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, ". IsInSilentParking:%d,mla_egopose_status:%d,IsDriverPresent:%d,IsLPNPCruisingOverSpeed:%d",
            (bool)CM(IsInSilentParking)(),
            (int)MREG_VALMEM_GET(lpnp_report, mla_egopose_status),
            (bool)CM(IsDriverPresent)(),
            (bool)CM(IsLPNPCruisingOverSpeed)());
    return check;
})

CM_DEF(IsLpnpCruisingEpbPulling, (), {
    CmResult check = MREG_VAL_GET(is_lpnp_cruising_epb_pulling) &&
                CM(IsLpnpParkingModeCruising)() &&
                (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) !=
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING));

     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF(IsDefaultLpnpCanBeActivated, (), {
    CmResult check = MREG_VALMEM_GET(mff_config, lpnp_enable) && 
                 (MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) == 2) &&
                 MREG_VALMEM_GET(lpnp_data, default_enter_lpnp) &&
                 MREG_VAL_GET(pose_info).current_odometry <
                     MREG_VALMEM_GET(mff_config, parking).max_lpnp_default_enter_odometry;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsMapproviderCannotbequeryed, (), {
    CmResult check = MREG_VALMEM_GET(lpnp_data, default_enter_lpnp) && 
                 (MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) < 2) &&
                 (MREG_VAL_GET(pose_info).current_odometry <
                     MREG_VALMEM_GET(mff_config, parking).max_lpnp_default_enter_odometry + 1.0) &&
                 !MREG_VALMEM_GET(mff_config, lpnp_enable);

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsMapproviderCanbequeryed, (), {
    CmResult check = MREG_VALMEM_GET(mff_config, lpnp_enable) && 
                 (MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) == 0) &&
                 MREG_VALMEM_GET(lpnp_data, default_enter_lpnp) && CM(IsParkingFusionRunning)() &&
                 MREG_VALMEM_GET(lpnp_report, is_localization_init) &&
                 CM(ODStatusOK)() &&
                 (MREG_VAL_GET(pose_info).current_odometry <
                     MREG_VALMEM_GET(mff_config, parking).max_lpnp_default_enter_odometry) ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEnterSdNpOnHighwayReady,(), {
    const auto& cm = CFG_GET(pilot.hnp.ddld.active.cm);
    CmResult check =
        // !CM_ENABLE(IsDrivingInEmergencyLane, cm)() &&
        !CM(IsDrivingInEmergencyLane)() &&
        CM_ENABLE(Is2V1RSensorSetOK, cm)() &&
        !CM_ENABLE(IsHnpEnterLaneChangePointMissed, cm)() &&
        !CM_ENABLE(IsMergePointWithinThreshold, cm)() &&
        !CM_ENABLE(IsEPSFailure, cm)() &&
        !CM_ENABLE(IsCloseToSplitMergePoint, cm)() &&
        !CM_ENABLE(IsPilotEnterCrossingLane, cm)() &&
        CM_ENABLE(IsGearDriveApplied, cm)() &&
        CM(IsMDCanEnterHnp)();

     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsEnterSdNpOnUrbanReady,(), {
    const auto& cm = CFG_GET(pilot.unp.ddld.active.cm);
    CmResult check =
        CM_ENABLE(Is9V5RSensorSetOK, cm)() &&
        CM_ENABLE(IsLidarSensorSetOK, cm)() &&
        !CM_ENABLE(IsCurrentInInteraction, cm)() &&
        !CM_ENABLE(IsUNPEnterLaneChangePointMissed, cm)() &&
        !CM_ENABLE(IsUNPPlanningFaultDowngrade, cm)() &&
        !CM_ENABLE(IsUNPLatJerkInhibitActive, cm)() &&
        !CM_ENABLE(IsUNPRouteDeparture, cm)() &&
        !CM_ENABLE(IsUNPNearNextGuidanceInhibitActive, cm)() &&
        !CM_ENABLE(IsUNPNearTurnAroundInhibitActive, cm)() &&
        !CM_ENABLE(IsNotFollowNavigationRouteDelayTime,cm)() &&
        CM_ENABLE(IsMDCanEnterUnp, cm)() && 
        !CM_ENABLE(IsNotFollowingNavigationRoute,cm)()
        ;

     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRetainSdNpOnHighwayReady,(), {
    const auto& cm = CFG_GET(pilot.hnp.ddld.deactive.cm);
    CmResult check =
        !CM_ENABLE(IsDdldHnpRetainLaneChangePointMissed, cm)() &&
        !CM_ENABLE(IsEPSFailure, cm)() &&
        //!CM_ENABLE(Is7V4RCameraErrorOvertime,cm)();
        CM(IsMDCanRetainHnp)() && 
        !CM_ENABLE(IsMissingRampDowngradeDelayTime,cm)() && 
        !CM_ENABLE(IsDownGradeToACCInHmo, cm)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsHNPSwitchOnPlus, (), {
    auto check = CM(IsCurrentDrivingOnHighway)() && (CM(IsNPPSuppressExit)() || ((CM(IsCurrentInUNPActiveState)() && CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)()) ? true : (bool)CM(IsHNPSwitchOn)()));
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUNPSwitchOnPlus, (), {
    auto check = CM(IsCurrentDrivingOnUrban)() && (CM(IsNPPSuppressExit)() || ((CM(IsCurrentInUNPActiveState)() && CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)()) ? true : (bool)CM(IsUNPSwitchOn)()));
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsRetainSdNpOnUrbanReady,(), {
    const auto& cm = CFG_GET(pilot.unp.ddld.deactive.cm);
    CmResult check =
        !CM_ENABLE(IsUNPRetainLaneChangePointMissed, cm)() &&
        !CM_ENABLE(Is7V4RCameraErrorOvertime, cm)() &&
        CM_ENABLE(IsLidarSensorSetOK, cm)() &&
        !CM_ENABLE(IsUNPPlanningFaultDowngrade, cm)() &&
        CM_ENABLE(IsMDCanRetainUnp, cm)() && 
        !CM_ENABLE(IsLatestLaneChangePointDowngradeDelayTime, cm)() && 
        !CM_ENABLE(IsDownGradeToACCInHmo, cm)() && 
        !CM_ENABLE(IsSpeedOverLimitToManualInGearReverse, cm)();

     CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNoNeedSuppressCameraDetection, (), {
    CmResult check = MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorOpen();
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


const std::vector<uint16_t> isp_error_need_errors{0x3097, 0x3197, 0x3397, 0x3497, 
                                                  0x3597, 0x3697, 0x3797, 0x3897, 0x3997,
                                                  0x3A97, 0x3B97};

CM_DEF(IsAllCameraISPErrorFromMD, (), {
    CmResult check = true;
    const auto& error_codes = MdWidget::Instance().active_error_code_set();
    for (uint16_t code : isp_error_need_errors) {
        if (std::find(error_codes.begin(), error_codes.end(), code) == error_codes.end()) {
            check = false; // 未找到元素
            break;
        }
    }

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsUnpRestrainRightLidarErrorFromMD, (), {
    static bool result = false;

    uint16_t code = 0x6C04;
    const bool check = MdWidget::Instance().IsActiveError(code);

    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsUnpRestrainLeftLidarErrorFromMD, (), {
    static bool result = false;
    
    uint16_t code = 0x6804;
    const bool check = MdWidget::Instance().IsActiveError(code);
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsUnpRestrainLidarErrorFromMD, (), {
    return CM(IsUnpRestrainLeftLidarErrorFromMD)() || CM(IsUnpRestrainRightLidarErrorFromMD)();
});

CM_DEF(IsAllCameraISPErrorFromCameraService, () , {
    using namespace maf_perception_interface;
    const auto &all_status = MREG_VAL_GET(camera_status);
    bool camera_status_valid =
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_MID) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE) != all_status.end() &&
        all_status.find(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE) != all_status.end()
        ;
    CmResult check = camera_status_valid &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).function_status == CameraStatusType::ISP_ERROR &&
                 all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).function_status == CameraStatusType::ISP_ERROR;

    
    CM_TURN_TRUE(INFO, check, "camera(front_far:%lu,front_wide:"
                "%lu,right_front:%lu,left_front:%lu,right_rear:%lu,left_rear:%lu,rear_mid:%lu,"
                "front_fisheye:%lu,rear_fisheye:%lu,left_fisheye:%lu,right_fisheye:%lu).",
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_MID).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE).ToInt(),
                all_status.at(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE).ToInt());
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsAllCameraISPError, (), {
    CmResult check = CM(IsAllCameraISPErrorFromCameraService)() || CM(IsAllCameraISPErrorFromMD)();

    CM_TURN_TRUE(INFO, check, ".IsAllCameraISPErrorFromCameraService %d,IsAllCameraISPErrorFromMD %d", 
                (bool)CM(IsAllCameraISPErrorFromCameraService)(), 
                (bool)CM(IsAllCameraISPErrorFromMD)());
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsAPAParkFrontIn, (), {
    static bool result = false;
    bool check = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[2] & 0xC) == 4;
    if(result != check){
        result = check;
        if (result) {
            MFF_LOG_WARN(
                "%s check turns true..",  __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsMirrorNeedWarning, (), {
    static bool result = false;
    bool check =  MREG_VAL_GET(mirror_warning_starttime_ns) != 0 &&
                 (NOW_NS - MREG_VAL_GET(mirror_warning_starttime_ns) <  static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, parking.max_mirror_warning_time_sec) *
                    SEC_TO_NS));
        if (result != check) {
        result = check;
            if (result) {
                MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
            } else {
                MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
            }
    }
    return result;
})
//也用于自车是否在库位内的判断条件
CM_DEF(IsAPAParkingOutAvailable, (), {
    auto slot_info = MREG_VAL_GET(MAF_ParkingSlotInfo);
    CmResult check = (slot_info->suggested_parking_slot_map_id == 1 || slot_info->suggested_parking_slot_map_id == 2 ||
        slot_info->ego_parking_slot_track_id != -1);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "suggested_parking_slot_map_id:%d, ego_parking_slot_track_id:%d", 
            slot_info->suggested_parking_slot_map_id, slot_info->ego_parking_slot_track_id);
    return check;
})

CM_DEF(IsEventWarningAvailable, (uint64_t pre_warning_timestamp_ns),{
    CmResult check = pre_warning_timestamp_ns == 0 || 
        pre_warning_timestamp_ns + 0.2 *SEC_TO_NS > NOW_NS || 
        pre_warning_timestamp_ns + 7 *SEC_TO_NS < NOW_NS;
    return check;
})

CM_DEF(IsRPAConfirmingFromFicmAvailable, (), {
    CmResult check = MREG_VAL_GET(rpa_confirming_from_ficm_timestamp_ns)!= 0 &&
            MREG_VAL_GET(rpa_confirming_from_ficm_timestamp_ns) + 3 * SEC_TO_NS > NOW_NS;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsAPAParkingOutCanBeTakeover, (), {
    static bool result = false;
    auto check =  MREG_VAL_GET(parkout_allow_takeover) &&  MREG_VALMEM_GET(cp_apa_planning_info, get_take_over_point);
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

// 降级点满足分汇流
CM_DEF(IsDegradePointNearSplitMerge, (), {
    static bool result = false;
    const auto& config = MREG_VAL_GET(mff_config);
    const auto& info = MREG_VAL_GET(unp_planning_info);
    int32_t unp_odd_quit_distance_m = config.pilot.odd.unp_odd_quit_distance_m;
    int32_t unp_odd_quit_split_merge_dist_min_m = config.pilot.odd.unp_odd_quit_split_merge_dist_min_m;
    int32_t unp_odd_quit_split_merge_dist_max_m = config.pilot.odd.unp_odd_quit_split_merge_dist_max_m;

    auto check = (info.split_merge_type == 1 || info.split_merge_type == 2) &&
        MREG_VAL_GET(np_distance_to_odd_end) > info.split_merge_dist + unp_odd_quit_distance_m + unp_odd_quit_split_merge_dist_min_m &&
        MREG_VAL_GET(np_distance_to_odd_end) < info.split_merge_dist + unp_odd_quit_distance_m + unp_odd_quit_split_merge_dist_max_m;;
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true. np_distance_to_odd_end %d ,split_merge_type %d", __FUNCTION__,MREG_VAL_GET(np_distance_to_odd_end),info.split_merge_type);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

// 降级点满足路口
CM_DEF(IsDegradePointNearInteraction, (), {
    static bool result = false;
    const auto& config = MREG_VAL_GET(mff_config);
    const auto& info = MREG_VAL_GET(unp_planning_info);
    int32_t unp_odd_quit_distance_m = config.pilot.odd.unp_odd_quit_distance_m;
    int32_t unp_odd_quit_split_merge_dist_min_m = config.pilot.odd.unp_odd_quit_split_merge_dist_min_m;
    int32_t unp_odd_quit_split_merge_dist_max_m = config.pilot.odd.unp_odd_quit_split_merge_dist_max_m;

    auto check = MREG_VAL_GET(np_distance_to_odd_end) > info.distance_to_intersection_stop_line_all &&
        MREG_VAL_GET(np_distance_to_odd_end) < info.distance_to_intersection_stop_line_all + info.intersection_length_m + unp_odd_quit_distance_m;
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.,np_distance_to_odd_end %d,distance_to_intersection_stop_line %f,intersection_length_m %f", __FUNCTION__,
            MREG_VAL_GET(np_distance_to_odd_end),info.distance_to_intersection_stop_line_all,info.intersection_length_m);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

// 降级点满足掉头
CM_DEF(IsDegradePointNearUturn, (), {
    static bool result = false;
    const auto& config = MREG_VAL_GET(mff_config);
    const auto& info = MREG_VAL_GET(unp_planning_info);
    int32_t unp_odd_quit_distance_m = config.pilot.odd.unp_odd_quit_distance_m;
    int32_t unp_odd_quit_split_merge_dist_min_m = config.pilot.odd.unp_odd_quit_split_merge_dist_min_m;
    int32_t unp_odd_quit_split_merge_dist_max_m = config.pilot.odd.unp_odd_quit_split_merge_dist_max_m;

    auto check = (MREG_VAL_GET(current_intersection_direction) == 4 || MREG_VAL_GET(current_intersection_direction) == 5) &&
        MREG_VAL_GET(np_distance_to_odd_end) < MREG_VAL_GET(intersection_maneuvers_distance_m) + unp_odd_quit_distance_m + 50;
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.,np_distance_to_odd_end %d ,intersection_maneuvers_distance_m %f", __FUNCTION__,MREG_VAL_GET(np_distance_to_odd_end),MREG_VAL_GET(intersection_maneuvers_distance_m));
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsRPAConfirmingFromAppAvailable, (), {
    CmResult check = MREG_VAL_GET(rpa_confirming_from_app_timestamp_ns)!= 0 &&
            MREG_VAL_GET(rpa_confirming_from_app_timestamp_ns) + 3 * SEC_TO_NS > NOW_NS;
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

// sdnp highway crossing lane to msg
CM_DEF(IsSDNPCrossingSolidLaneInHighway, (), {
    const auto &planning = MREG_VAL_GET(unp_planning_info);
    const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd.crossing_lane);
    const auto &vehicle_config = MREG_VAL_GET(vehicle_param);
    const auto &now_ns = MREG_VAL_GET(current_timestamp_ns);
    const auto &info = MREG_VAL_GET(lane_info);
    CmResult check = false;

    uint64_t level_1_debounce_time =
        static_cast<uint64_t>(config.level_1_debounce_time_after_active_sec * SEC_TO_NS);
    uint64_t level_2_debounce_time =
        static_cast<uint64_t>(config.level_2_debounce_time_after_active_sec * SEC_TO_NS);

    // 激活后，压线超过1/8车宽(LHS 1/5)，debounce 1s，压线超过1/3车宽，立刻退
    double crossing_dis_buffer =
        vehicle_config.vehicle_width * config.level_1_ratio_about_car_width;

    uint64_t debounce_time =
        info.crossing_dis >= vehicle_config.vehicle_width * config.level_2_ratio_about_car_width
            ? level_2_debounce_time
            : level_1_debounce_time;
    if (info.crossing_lane && CM(IsUNPDrivingOnHighway)() && !CM(IsInHMOMode)()) {
        if ((info.crossing_lane_type == LaneType::LANE_TYPE_DASHED)) {
            check = false;
        } else {
            check = !planning.can_through_intersection && now_ns >= planning.last_intersection_follow_timestamp_ns +
                                  static_cast<uint64_t>(
                                      MREG_VALMEM_GET(
                                          mff_config,
                                          pilot.odd.cp_intersection_follow_flag_buffer_time_sec) *
                                      SEC_TO_NS) &&
                    now_ns >= planning.last_lane_change_timestamp_ns +
                                  static_cast<uint64_t>(config.time_buffer_after_lane_change_sec *
                                                        SEC_TO_NS) &&
                    now_ns > MREG_VAL_GET(hnp_quit_during_lanechange_time_ns) +
                    static_cast<uint64_t>(config.time_buffer_after_lane_change_sec * SEC_TO_NS) &&
                    now_ns > planning.last_can_through_intersection_timestamp_ns +
                    static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, pilot.odd.cp_can_through_intersection_buffer_time_sec * SEC_TO_NS)) &&
                    info.crossing_dis >= crossing_dis_buffer &&
                    now_ns > info.crossing_lane_start_timestamp_ns + debounce_time;
        }
    }

    CM_TURN_TRUE(WARN, check, "last_intersection_follow_timestamp_ns:%lu, last_lane_change_timestamp_ns:%lu, crossing_lane_type:%d, crossing_dis:%f, crossing_lane_start_timestamp_ns:%lu, last_can_through_intersection_timestamp_ns:%lu",
                 planning.last_intersection_follow_timestamp_ns,
                 planning.last_lane_change_timestamp_ns,
                 static_cast<int>(info.crossing_lane_type),
                 info.crossing_dis,
                 info.crossing_lane_start_timestamp_ns,
                 planning.last_can_through_intersection_timestamp_ns);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLPNPCanEnterCruisingInWaiting, (), {
    auto check = CM(IsApaSearchingOutCanBeActivated)() &&
                 CM(IsLPNPLocalizationValid)() && 
                 CM(IsCarInParkingSpace)() &&
                 CM(IsRoutingResponseSuccess)() && 
                 CM(IsDriverBeltOk)() &&
                 CM(IsLPNPParkingoutDirectionAllowed)() && 
                 !CM(IsTourTotalLengthToShort)() &&
                 CM(IsLPNPSwitchOn)();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsTourTotalLengthToShort, (), {
    CmResult check = MREG_VALMEM_GET(lpnp_report, tour_total_length) < 5;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})



CM_DEF(IsActivationSpeedWithinThd, (bool in_pilot, bool actived), {return true;})


CM_DEF(IsMergePointWithinThreshold, (), {
    static bool result = false;
    const auto &distance = MREG_VALMEM_GET(unp_planning_info, distance_to_merge_point);
    const auto &type = MREG_VALMEM_GET(unp_planning_info, merge_point_type);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const auto &config = MREG_VALMEM_GET(mff_config, pilot.odd);

    auto check = false;
    if (result) {
        if ((type != 1) ||
            (distance > static_cast<float>(speed * config.hnp_merge_point_disinhibit_ttc_sec) &&
             distance > static_cast<float>(config.hnp_merge_point_disinhibit_distance_m))) {
            check = false;
        } else {
            check = true;
        }
    } else {
        if ((type == 1) &&
            (distance < static_cast<float>(speed * config.hnp_merge_point_inhibit_ttc_sec) ||
             distance < static_cast<float>(config.hnp_merge_point_inhibit_distance_m))) {
            check = true;
        } else {
            check = false;
        }
    }
    result = check;

    CM_TURN_TRUE(WARN, check, "distance for inhibit: (%f)",distance);
    CM_TURN_FALSE(INFO, check, "distance for inhibit: (%f)",distance);
    return check;
})

CM_DEF(IsLaneChangingBeforeDestinationOrToll, (), {
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    const int32_t distance_threshold = CM(IsCurrentInUNPActiveState)()
        ? static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m))
        : static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_quit_distance_m));
    const int32_t ttc_threshold =
        static_cast<int32_t>(
        (CM(IsCurrentInUNPActiveState)()
        ? static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_ttc_s))
        : static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_quit_ttc_s))) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);
    const auto &min_threshold = CM(IsCurrentInUNPActiveState)()
        ? MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_lane_change_wait_min_distance_m)
        : MREG_VALMEM_GET(mff_config, pilot.odd.hnp_odd_lane_change_wait_min_distance_m);

    auto check = false;
    if (CM(IsDuringNPLaneChange)()) {
        const auto& it = std::find_if(odd_info.odd_events.begin(), odd_info.odd_events.end(),
                                    [min_threshold, quit_threshold] (const auto & odd) {
                                        // odd_type: 2:ODD_TOLL, 102:ODD_TOUR_END
                                        return (odd.type.value == 2 || odd.type.value == 102)
                                            && (odd.distance > min_threshold && odd.distance < quit_threshold);
                                    });

        if (it != odd_info.odd_events.end()) {
            check = true;
        }
    }

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})



CM_DEF(IsUNPDrivingOnUrban, (), {
    return CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnUrban)();
})



CM_DEF(IsUNPDrivingOnHighway, (), {
    return CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)();
})

CM_DEF(IsCurrentHNPorUNPActiveInHighway, (), {
    auto check = CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDdldUnpMapOddNeedQuit, (), {
     if (!CM(IsMapOddValid)()) return false;
    const int32_t distance_threshold =
        static_cast<int32_t>(CFG_GET(pilot.odd.unp_odd_quit_distance_m));
    const int32_t ttc_threshold =
        static_cast<int32_t>((CFG_GET(pilot.odd.unp_odd_quit_ttc_s)) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);
    const auto& ddld_unp_odd_distance_m = MREG_VAL_GET(ddld_unp_odd_distance_m);
    const auto& info = MREG_VAL_GET(unp_planning_info);
    uint32_t exit_reason = 0;

    auto check = false;
    if (info.active_exit_info.odd_exit_status == static_cast<uint8_t>(mff::core::main::SDNPOddExitStatus::ODD_EXIT_INDEPENDENT)) {
        check = (ddld_unp_odd_distance_m >= 0 && ddld_unp_odd_distance_m < quit_threshold) && !(bool)CM(IsUNPODDNeedToMRC)() && !(bool)CM(IsUNPODDNeedToManual)();
        exit_reason = MREG_VAL_GET(hmi_disp_mff_info).pilot.unp.sd_unp_odd_close_type;
    } 

    // don't quit while 1. lane changing 2. lane borrowing
    auto need_inhibit_odd_quit = CM(IsLaneChangeOnGoing)() || true == MREG_VALMEM_GET(unp_planning_info, lane_borrow_status);

    if (check && need_inhibit_odd_quit) {
        check = false;
    }

    CM_TURN_TRUE(WARN, check, ", ddld_unp_odd_distance_m %d, planning exit_status:%d, exit_reason:%d.", ddld_unp_odd_distance_m, info.active_exit_info.odd_exit_status, exit_reason);
    CM_TURN_FALSE(INFO, check, "");
    return check;

})


CM_DEF(IsHdmapUnpMapOddNeedQuit, (), {
    if (!CM(IsMapOddValid)()) return false;
    const int32_t distance_threshold =
        static_cast<int32_t>(MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_distance_m));
    const int32_t ttc_threshold =
        static_cast<int32_t>((MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_quit_ttc_s)) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);

    int32_t distance_to_upgrade_odd_end = INT32_MAX;
    int32_t distance_to_hdmap_odd_close = INT32_MAX;
    const auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
    const auto driving_on_urban = static_cast<bool>(CM(IsCurrentDrivingOnUrban)());

    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);

    MFF_FOR_START(const auto& odd: odd_events) {
        if (driving_on_urban && static_cast<ODDType>(odd.type.value) == ODDType::HDMAP && odd.end_distance > 0) {
            distance_to_upgrade_odd_end = std::min(distance_to_upgrade_odd_end, odd.end_distance);
        }
        if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
            odd.end_distance > 0 && odd.type.value != 50) {
            distance_to_hdmap_odd_close = std::min(distance_to_hdmap_odd_close, odd.distance);
        }
        MFF_FOR_END
    }
    const auto& hdmap_unp_odd_distance_m = MREG_VAL_GET(hdmap_unp_odd_distance_m);
    auto check = hdmap_unp_odd_distance_m >= 0 && hdmap_unp_odd_distance_m < quit_threshold &&
                distance_to_hdmap_odd_close < distance_to_upgrade_odd_end;

    // don't quit while 1. lane changing 2. lane borrowing
    auto need_inhibit_odd_quit = CM(IsLaneChangeOnGoing)() || true == MREG_VALMEM_GET(unp_planning_info, lane_borrow_status);

    if (check && need_inhibit_odd_quit) {
        check = false;
    }
    CM_TURN_TRUE(WARN, check, "threshold: %d.", quit_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;

})




CM_DEF(IsUNPBeyondDecelerateOdd, (), {
    auto unp_odd_distance_m = CM(IsCurrentInHDMAPUNPActiveState)() ? MREG_VAL_GET(hdmap_unp_odd_distance_m): MREG_VAL_GET(ddld_unp_odd_distance_m);
    return (unp_odd_distance_m >
            MREG_VALMEM_GET(mff_config, pilot.odd.unp_odd_decelerate_distance_m));
})


CM_DEF(IsHdmapDdldModeMatch, (FunctionMode mode), {
    const auto& info = FunctionMode::HNP == mode ? MREG_VAL_GET(hnp_planning_info)
                        : MREG_VAL_GET(unp_planning_info);
    if (info.hdmap_ddld_mode > 1) return false;

    auto np_mode =
        (MREG_VALMEM_GET(np_mode_switch_info, current_np_mode) == NPRunningMode::HDMAP) ?
            maf_system_manager::HdmapDdldModeEnum::HDMAP : maf_system_manager::HdmapDdldModeEnum::DDLD;
    return ((uint8_t)np_mode == info.hdmap_ddld_mode);
})




CM_DEF(IsDDLDUNPBeyondDecelerateOdd, (), {
    const auto& unp_odd_event = MREG_VAL_GET(unp_odd_event_map);
    if (unp_odd_event.find(mff::core::main::MapOddType::SD_UNP_CLOSE) != unp_odd_event.end()) {
        return (unp_odd_event.at(mff::core::main::MapOddType::SD_UNP_CLOSE).distance >
                    CFG_GET(pilot.odd.unp_odd_decelerate_distance_m));
    }
    return true;
})



CM_DEF(IsUNPLaneChangePointMissed_delete, (), {
    const auto &config = MREG_VAL_GET(mff_config);
    const auto &speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();

    const int lane_change_times = std::fabs(MREG_VALMEM_GET(unp_planning_info, lc_map_decision));
    const double distance_to_lane_change_point = MREG_VALMEM_GET(unp_planning_info, lc_map_decision_offset);
    const double ttc_threshold = lane_change_times * speed * config.pilot.odd.unp_lane_change_missing_quit_ttc_s;
    const double distance_threshold = lane_change_times * config.pilot.odd.unp_lane_change_missing_quit_distance_m;
    double quit_threshold = std::max(distance_threshold, ttc_threshold);

   auto check = (distance_to_lane_change_point <= static_cast<double>(quit_threshold) &&
                  distance_to_lane_change_point >= 0);

    
    CM_TURN_TRUE(INFO, check, " distance: (%f), quit_threshold: (%f)", distance_to_lane_change_point, quit_threshold);
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNarrowRoadCanPass, (), {
    return (MREG_VALMEM_GET(adas_status, nrp.planning_info.detect_result) ==
            mff::core::main::NarrowRoadState::kNarrowControlPass);
})


CM_DEF(IsBlockByObstacle, (), {
    auto check = MREG_VALMEM_GET(cp_apa_planning_info, block_signal_by_obstacle) == 1;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLPNPParkingoutDirectionAllowed, (), {
    const auto& available_park_out_direction =
                MREG_VALMEM_GET(lpnp_report, available_park_out_direction);
    bool check = false;
    if (available_park_out_direction & (uint32_t)MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction)){
        check = true;
    }
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(FeatureModeDenyUnp, (), {
    const auto& cm = CFG_GET(pilot.unp.FeatureModeDenyUnp.cm);
    auto check =
        CM_ENABLE(IsELKActive, cm)() ||
        CM_ENABLE(IsLDWPActive, cm)() ||
        CM_ENABLE(IsAEBStateOff, cm)() ||
        CM_ENABLE(IsAEBStateActive, cm)() ||
        CM_ENABLE(IsAEBStateError, cm)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsPilotAutoDegrade, (), {
    return MREG_VAL_GET(pilot_degrade_type) == mff::core::main::MpilotDegradeType::DEGRADE_BY_AUTO;
})

CM_DEF(IsCurrentStateInUnpFake, (), { 
    return mff::core::main::StateIsActive(MFF_MCORE::NAME_STATE_STATEUNP_FAKE); })

CM_DEF(IsUnpExecutorECUOK, (), {
    return CM(IsUnpEnterExecutorECUOK)() || CM(IsUnpRetainExecutorECUOK)() ;
})

CM_DEF(IsUnpEnterExecutorECUOK, (), {
    return CM(IsExecutorECUOK)(FunctionMode::UNP, true);
})

CM_DEF(IsUnpRetainExecutorECUOK, (), {
    return CM(IsExecutorECUOK)(FunctionMode::UNP, false);
})

CM_DEF(IsAEBStateError, (), {
    return MREG_VAL_GET(aeb_state_report) == (uint8_t)mff::core::main::AebState::kError;
})


CM_DEF(IsSolidLineChangeToLeft, (), {
    //left_lane_status - 0-正常 - 1-实线
    CmResult check = (MREG_VALMEM_GET(unp_planning_info, left_lane_status) == 1);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSolidLineChangeToRight, (), {
    //right_lane_status - 0-正常 - 1-实线
    CmResult check = (MREG_VALMEM_GET(unp_planning_info, right_lane_status) == 1);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsPilotRetainAbnormalWidth, (), {
    return CM(IsAbnormalWidth)(true); })

CM_DEF(IsUNPOvertakingLaneChangeInhibited, (), {
    return MREG_VALMEM_GET(inhibit_lane_change_status, unp_overtaking_lane_change_has_inhibited); })

CM_DEF(IsAPAFrontInStyle, (), {
    static bool result = false;
    bool check =
        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.aiparking_spd_req == 0x2;
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.aiparking_spd_req:%d", __FUNCTION__, 
                    MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.aiparking_spd_req);
        }
    }
    return result;
})

CM_DEF(IsRPAODDSatisfied, (), {
    CmResult check = MREG_VAL_GET(quick_apa_report).avp_odd_status_back_in == 1;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsNearServiceAreaOdd,(), {

    static bool result = true;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["IS_NEAR_SERVICE_AREA_ODD"] && !debounce_strategy_manager["IS_NEAR_SERVICE_AREA_ODD_OVERTIME"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF( IsCpKeepAbnormalLane,(), {

    static bool result = true;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    bool check = debounce_strategy_manager["CP_ABNORMAL_LANE"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF( IsCpDegradationInfoAbnormal,(), {

    static bool result = true;
    
    const auto& info = MREG_VAL_GET(cp_apa_planning_info);
    bool check = info.degradation_info.mode == 0 && info.degradation_info.reason >= 0 && info.degradation_info.reason <=7;

    CM_TURN_TRUE(WARN, check, "ProcessCPPlanningInfo DegradationInfo: mode %d, reason %d", info.degradation_info.mode, info.degradation_info.reason);
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF( IsCpDegradationInfoAbnormalTrigger,(), {

    static bool result = true;
    
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    bool check = debounce_strategy_manager["CP_Degration_Abnormal_Keep"] && !debounce_strategy_manager["CP_Degration_Abnormal_Cool"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})


CM_DEF(IsLocalizationValidDelayed, (), {
    CmResult check = (MREG_VALMEM_GET(lpnp_report, mla_egopose_status) == 5) &&
                MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).localization_valid_timestamp_ns != 0 && 
                MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).localization_valid_timestamp_ns + 0.5 * SEC_TO_NS < NOW_NS;
    
    CM_TURN_TRUE(WARN, check, ", status: %lu", MREG_VALMEM_GET(lpnp_report, mla_egopose_status));
    CM_TURN_FALSE(INFO, check, ", status: %lu", MREG_VALMEM_GET(lpnp_report, mla_egopose_status));
    return check;
})

CM_DEF(IsRearviewMirrorClosed, (), {
    CmResult check = MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorFold();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRearviewMirrorClosing, (), {
    CmResult check = MREG_VAL_GET(body_report_widget)->CheckIsRearviewMirrorClosing();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLiteAVPReqTriggerred, (), {
    CmResult check = CM(IsPEBtnTouched)();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCruisingBreakPedalOverlimit, (), {
    CmResult check = MREG_VAL_GET(chassis_report_widget)->GetBrakePedalInput()> MREG_VALMEM_GET(mff_config, parking).exit_cruising_with_brake_degree;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLPNPMappingActive, (), {
    bool check = (maf_system_manager::LPNPMappingStatusEnum::MAPPING == MREG_VALMEM_GET(lpnp_mapping_info, mapping_status)&&
                    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).update_mapping_status_timestamp_ns +1 *SEC_TO_NS > NOW_NS);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLpnpParkingModeNone, (),{ 
    return MREG_VALMEM_GET(lpnp_report, lpnp_parking_mode) == LPNP_ParkingMode::NONE;
})

CM_DEF(IsLpnpParkingModeMapping, (),{ 
    return MREG_VALMEM_GET(lpnp_report, lpnp_parking_mode) == LPNP_ParkingMode::LPNP_MAPPING_Mode;
})

CM_DEF(IsLpnpParkingModeCruising, (),{ 
    return MREG_VALMEM_GET(lpnp_report, lpnp_parking_mode) == LPNP_ParkingMode::LPNP_CRUISE_IN;
})

CM_DEF( IsAVPPowerModeOn,(), {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->MdOfPwrMd;
    
    CM_TURN_TRUE(WARN, check, " ,%d.",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->MdOfPwrMd);
    CM_TURN_FALSE(INFO, check, " ,%d.",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->MdOfPwrMd);
    return check;
})

CM_DEF( IsPEBtnTouched,(), {
    CmResult check = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMtoIPD_Rsrv01 == 1 ;
    CM_TURN_TRUE(WARN, check, " ,BCMtoIPD_Rsrv01: %d",MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMtoIPD_Rsrv01);
    CM_TURN_FALSE(INFO, check, ",BCMtoIPD_Rsrv01: %d",MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMtoIPD_Rsrv01);
    return check;
})

CM_DEF(IsCarInParkingSpace, (), {
    return CM(IsAPAParkingOutAvailable)() || CM(IsVehicleNotMoved)();
})

CM_DEF(IsUnpNarrowRoadReminderTrigger,(), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["UNP_NARROW_ROAD_REMINDER_KEEP"] && !debounce_strategy_manager["UNP_NARROW_ROAD_REMINDER_COOL"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsImageFailSafeTrigger,(), {

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["PILOT_IMAGE_FAILSAFE_WEAK_REMIND_KEEP"] && !debounce_strategy_manager["PILOT_IMAGE_FAILSAFE_WEAK_REMIND_COOL"];
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF(IsPotentialCollisionRiskTrigger,(), {
    
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["POTENTIAL_COLLISION_RISK_KEEP"] && !debounce_strategy_manager["POTENTIAL_COLLISION_RISK_COOL"];

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})
//驾驶员拨杆取消变道
CM_DEF(IsNPDriverLaneChangeReturn, (), {
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info) : MREG_VAL_GET(unp_planning_info);
    // only processing will inhibit
    CmResult check = (CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) &&
                 (1 == info.lane_change_return_reason);
    CM_TURN_TRUE(INFO, check, "Driver cancels the lane change.");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

//环岛ODD
CM_DEF(IsCurrentDrivingOnRound, (), {
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    auto check = std::find_if(odd_events.begin(), odd_events.end(), [](auto odd) {
                     return static_cast<ODDType>(odd.type.value) == ODDType::ODD_ROUNDABOUT &&
                            MREG_VAL_GET(roundabout_dis) < MREG_VAL_GET(np_distance_to_odd_end) - 75 && 
                            MREG_VAL_GET(roundabout_end_dis) >  MREG_VAL_GET(np_distance_to_odd_end) - 75;
                 }) != odd_events.end();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    MFF_LOG_DEBUG("IsCurrentDrivingOnRound roundabout_dis %d ,roundabout_end_dis %d ,MREG_VAL_GET(np_distance_to_odd_end) %d", 
                MREG_VAL_GET(roundabout_dis),MREG_VAL_GET(roundabout_end_dis), MREG_VAL_GET(np_distance_to_odd_end));

    return check;
})

//掉头ODD
CM_DEF(IsCurrentDrivingOnUturn, (), {
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    auto check = std::find_if(odd_events.begin(), odd_events.end(), [](auto odd) {
                     return static_cast<ODDType>(odd.type.value) == ODDType::ODD_UTURN &&
                            MREG_VAL_GET(uturn_dis) < MREG_VAL_GET(np_distance_to_odd_end) -75 && 
                            MREG_VAL_GET(uturn_end_dis) >  MREG_VAL_GET(np_distance_to_odd_end) -75;
                 }) != odd_events.end();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    MFF_LOG_DEBUG("IsCurrentDrivingOnUturn uturn_dis %d ,uturn_end_dis %d ,MREG_VAL_GET(np_distance_to_odd_end) %d", 
                MREG_VAL_GET(uturn_dis),MREG_VAL_GET(uturn_end_dis), MREG_VAL_GET(np_distance_to_odd_end));
    return check;
})
CM_DEF(IsMDCanRetainUNPOnce, (), {
    return MdWidget::Instance().can_retain_unp();
})

//MD故障延迟3s降级pilot
CM_DEF(IsMDCanRetainUnp, (), {
    static bool result = false;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    bool check = debounce_strategy_manager["UNP_ACTIVE_DEMOTE"];
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return !result;
})

CM_DEF(IsMDCanRetainHNPOnce, (), {
    return MdWidget::Instance().can_retain_hnp();
})

//MD故障延迟3s降级pilot
CM_DEF(IsMDCanRetainHnp, (), {
    static bool result = false;
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    bool check = debounce_strategy_manager["HNP_ACTIVE_DEMOTE"];
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return !result;
})

//DIY按键
CM_DEF( IsDIYConfirmingFromFicmRecived,(), {
//    bool check = ((((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[2]) & 0xC0) >> 6) == 1);
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x36);
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF( IsExitDIY,(), {
//    bool check = ((((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[2]) & 0xC0) >> 6) == 2);
    CmResult check = ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x14 ||
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[3] == 0x24) &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[4] == 0xC461 &&
                    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5] == 0x37);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})



CM_DEF(IsApaParkingInCanBeActivated, (), {
    const auto &cm = CFG_GET(parking.apa.apa_parking_in.user_start_parking.request_apa.cm);
    CmResult check = (CM_ENABLE(IsActiveSafetyFunctionsOff, cm)() && 
            !CM_ENABLE(IsAPASteerVelocityOverLimit, cm)() && CM_ENABLE(IsSurrCameraOK, cm)() &&
            CM_ENABLE(IsUSSOK, cm)() && CM_ENABLE(IsOnHighVoltage, cm)() &&
            CM_ENABLE(IsDoorClosed, cm)() && 
            (CM_ENABLE(IsVehicleStationary, cm)()|| CM(IsLpnpParkingModeCruising)()) &&
            CM_ENABLE(IsDriverBeltOk, cm)() && CM_ENABLE(IsMirrorUnfold, cm)() &&
            !CM_ENABLE(IsAPASlopeOverLimit, cm)() && CM_ENABLE(IsDriverPresent, cm)() &&
            CM_ENABLE(IsDriveModeOk, cm)() && CM_ENABLE(IsMDCanEnterApaParking, cm)() &&
            (MREG_VAL_GET(diy_parking_mode) == true || CM(IsUserChooseTargetSlot)() || CM(IsSuggestedSlotExist)()) &&
            CM(IsEnterApaParkingInSatisfiedExtension)());

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRpaParkingInCanBeActivated, (), {
    const auto &cm = CFG_GET(parking.apa.rpa_parking_in.user_start_parking.cm);
    CmResult check = (CM_ENABLE(IsActiveSafetyFunctionsOff, cm)() &&
                        !CM_ENABLE(IsAPASteerVelocityOverLimit, cm)() && CM_ENABLE(IsGearParkApplied, cm)() &&
                        CM_ENABLE(IsSurrCameraOK, cm)() && CM_ENABLE(IsUSSOK, cm)() &&
                        CM_ENABLE(IsOnHighVoltage, cm)() && CM_ENABLE(IsDoorClosed, cm)() &&
                        !CM_ENABLE(IsTowbarActive, cm)() &&
                        CM_ENABLE(IsVehicleStationary, cm)() && !CM_ENABLE(IsRPASlopeOverLimit, cm)() &&
                        CM_ENABLE(IsMirrorUnfold, cm)() && CM_ENABLE(IsMDCanEnterRpaParking, cm)() &&
                        CM_ENABLE(IsBluetoothConnectSuccess, cm)() && CM_ENABLE(IsDriveModeOk, cm)() &&
                        (CM(IsUserChooseTargetSlot)() || CM(IsSuggestedSlotExist)() || 
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 == 0x1) &&
                        CM(IsEnterRpaParkingInSatisfiedExtension)());

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsVehicleOverCPSpeedLimit, (), {
    auto sp = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
    
    CmResult check = CM(IsCurrentInPilotActiveState)() &&  MREG_VAL_GET(CPOverSpeedAlertSw) && 
                                           (sp >= 80.0 && MREG_VAL_GET(target_speed_last) >= 80.0);
    
    // 返回结果
    CM_TURN_TRUE(WARN, check, "Vehicle exceeds CP speed limit");
    CM_TURN_FALSE(INFO, check, "(target_speed_last):%d, sp:%d",MREG_VAL_GET(target_speed_last),sp);
    return check;
})

CM_DEF(IsNPOverSpeedReminder, (), {
    bool is_ddld = static_cast<bool>(!CM(IsCurrentDrivingInMap)());
    bool is_hnp = static_cast<bool>(CM(IsCurrentDrivingOnHighway)()) && static_cast<bool>(CM(IsCurrentInNPActiveState)());

    // (is_ddld, is_hnp, is_fake, is_preactive);
    auto screen_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;
    uint8_t s_speed = MREG_VAL_GET(last_ddld_map_speed) * 1.3;
    
    CmResult check = static_cast<CmResult>(CM(IsCurrentInNPActiveState)()) && 
                     MREG_VAL_GET(target_speed_last) > s_speed &&
                     screen_speed > s_speed &&  screen_speed > 60.0 &&
                      (MREG_VAL_GET(current_timestamp_s) >= MREG_VAL_GET(target_speed_last_change_time)+10);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTirPressError, (), {
    auto& info = MREG_VAL_GET(L_controller_info);
    CmResult check =  ((MREG_VAL_GET(tpms_diag_switch) == 1 || MREG_VAL_GET(tpms_diag_switch) == 3) && ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TirPrs & 1) != 0 ||  ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TirPrs) & 4) != 0)) 
                        || ((MREG_VAL_GET(tpms_diag_switch) == 2 || MREG_VAL_GET(tpms_diag_switch) == 3) && (info.RZCU_ZONE_10ms_Group64_Reserved1 == 0x1 || info.RZCU_ZONE_10ms_Group64_Reserved2 != 0));
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTirPressWarning, (), {
    auto& info = MREG_VAL_GET(L_controller_info);
    CmResult check =  (((MREG_VAL_GET(tpms_diag_switch) == 1 || MREG_VAL_GET(tpms_diag_switch) == 3) && ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TirPrs & 1) != 0 ||  ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TirPrs) & 4) != 0)) || 
                    (((MREG_VAL_GET(tpms_diag_switch) == 2 || MREG_VAL_GET(tpms_diag_switch) == 3) && (info.RZCU_ZONE_10ms_Group64_Reserved1 == 0x1 || info.RZCU_ZONE_10ms_Group64_Reserved2 != 0)))) && 
                    (CM(IsCurrentInUNPActiveState)() || CM(IsCurrentInACCActiveState)() || CM(IsCurrentInPilotActiveState)());
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsControlFailsafe, (), {
    auto& info = MREG_VAL_GET(vehicleservice_info);
    CmResult check = (info.steering_angle_bias * 180)/M_PI > 8 ;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsControlFailsafeNeedQuit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = MREG_VAL_GET(debounce_strategy_manager)["Control_Failsafe_Timing"];
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsIBSReqWithinTime, (), {
    CmResult check = MREG_VALMEM_GET(apa_time_counter, ibs_gear_override_start_timestamp_ns) != 0 && 
                    (NOW_NS - MREG_VALMEM_GET(apa_time_counter, ibs_gear_override_start_timestamp_ns) < 
                        static_cast<uint64_t>(CFG_GET(parking.max_gear_override_ibs_debounce_time_sec) * SEC_TO_NS));
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
//一键调平激活
CM_DEF(IsOneClickLevelingActivated, (), {
    bool check = (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->ICBVC_100ms_Group78_Reserved4 == 0x1 ||
                    MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->ICBVC_100ms_Group78_Reserved4 == 0x2 ||
                    MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->ICBVC_100ms_Group78_Reserved4 == 0x3);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDynamicConstruction, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() && 
        CM(IsCurrentDrivingOnHighway)() && 
        (MREG_VAL_GET(dynamic_construction) & 0x1) && 
        MREG_VAL_GET(occupation_lane_type) !=0 && 
        MREG_VAL_GET(occupation_lane_distance)< 500 && 
        MREG_VAL_GET(occupation_lane_confidence) > 0.75 &&
        ((MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn || MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn) ? 
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) > 80 : 
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) > 100) &&
        ((MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn || MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn) ? 
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 80 : 
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 100);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsApproachingTollStation,(), {
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    const auto& config = MREG_VALMEM_GET(mff_config, pilot.odd);
    
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                        MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 !=3 && 
                        CM(IsTollStationWithinThreshold)() && 
                         (std::find_if(odd_events.begin(), odd_events.end(), [](auto odd) {
                            return odd.type.value == 20 &&
                                odd.distance <= 200;}) != odd_events.end());

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF(IsWarningInToolStation,(), {
    
    const auto& info = MREG_VAL_GET(unp_planning_info);
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                    info.warning_in_toll_station_flag == true && info.dis_to_toll_channel_start < 30.0 && 
                    info.dis_to_toll_channel_start > -10.0;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF(IsNeedEtcStartStopRemind,(), {
    
    const auto& info = MREG_VAL_GET(unp_planning_info);
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                    info.etc_start_stop_request_status == 2 && MREG_VAL_GET(traffic_barrier_etc_type) == true;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})



CM_DEF(IsEnteringTollStationToEtc,(), {
    
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                         info.dis_to_toll_channel_start < 30.0 && (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 ==0 || MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 ==1) && 
        (MREG_VAL_GET(unp_planning_info).toll_channel_selected_type == 0 || MREG_VAL_GET(unp_planning_info).toll_channel_selected_type == 2) && info.warning_in_toll_station_flag == false;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

CM_DEF(IsEnteringTollStationToManual,(), {
    
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                         info.dis_to_toll_channel_start < 30.0 && (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 ==0 || MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 == 2) && 
        (MREG_VAL_GET(unp_planning_info).toll_channel_selected_type == 1 || MREG_VAL_GET(unp_planning_info).toll_channel_selected_type == 2) ;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})


CM_DEF(IsPassingTollStation,(), {
    
    const auto& info = MREG_VAL_GET(unp_planning_info);  
    CmResult check = CM(IsCurrentInNPActiveState)() && MREG_VALMEM_GET(mff_config_switch, ETCpreferredstate) && 
                         info.dis_to_toll_channel_start < 0.0 && MREG_VAL_GET(sign_point_x) < 15.0;

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;

})

//四门两盖关闭
CM_DEF( IsDoorAndTrunkClosed, () , {
    // static bool result = true;
    CmResult check = !CM(IsBonnetOpen)() && CM(IsFourDoorsClosed)() && !CM(IsTrunkOpen)();

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF(IsAvpInCanBeActivated, (), {
    CmResult check = CM(IsApaModeAvpIn)() && MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE) &&
            CM(IsDoorClosed)() && CM(IsAVPPowerModeOn)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsRADSCanBeResumed, (), {
    const auto &cm = CFG_GET(parking.rads.resume_autodrive.cm);
    return (!CM(IsSystemError)() && !CM(IsControlUnitError)() && CM(IsAutoDriveReady)() &&
            CM_ENABLE(IsGearReverseApplied, cm)() && !CM_ENABLE(IsEPBInterfered, cm)() &&
            !CM_ENABLE(IsThrottleOverride, cm)() && CM_ENABLE(IsDoorClosed, cm)() &&
            CM_ENABLE(IsDriverBeltOk, cm)() && CM_ENABLE(IsMirrorUnfold, cm)() &&
            !CM_ENABLE(IsDriverBraking, cm)() && !CM_ENABLE(IsRADSObstacleAhead, cm)() &&
            CM_ENABLE(IsDriverPresent, cm)() && CM_ENABLE(IsAllPassengerDoorsClosed, cm)() &&
            CM_ENABLE(IsTrunkClosed, cm)() && CM(IsPMANormal)());
})

CM_DEF(IsRADSCanBeActivated, (), {
    const auto& cm = CFG_GET(parking.rads.user_start_autodrive.cm);
    return (!CM(IsAutoDriveReady)() && //其他功能已在自动状态，则rads不可激活
			!CM(FeatureModeDenyRads)() && 
            !CM(FmDenyRADS)() &&
            !CM(IsSystemError)() &&
            !CM(IsControlUnitError)() && CM(IsAvailableRouteExist)() &&
            CM_ENABLE(IsDoorClosed, cm)() && CM_ENABLE(IsDriverBeltOk, cm)() &&
            CM_ENABLE(IsMirrorUnfold, cm)() &&
            CM_ENABLE(IsVehicleStationary, cm)() &&
            !CM_ENABLE(IsRADSSlopeOverLimit, cm)() &&
            CM_ENABLE(IsGearReverseApplied, cm)() &&
            CM_ENABLE(IsMDCanEnterRads, cm)() &&
            CM_ENABLE(IsVehicleSpeedSatisfiedRADS, cm)()&&
            !CM(FmDenyRADS)() && 
            CM(IsDriverPresent)() &&
            CM(IsVehicleAlmostStationary)());
})

CM_DEF(IsLPNPInParkingSapce, (), {
    return MREG_VAL_GET(ego_map_parking_slot_id) > 0 || MREG_VAL_GET(ego_fusion_parking_slot_id) > 0;
})


CM_DEF(IsUNPMapOddNeedQuit, (), {
    if (!CM(IsMapOddValid)()) return false;
    const int32_t distance_threshold =
        static_cast<int32_t>(CFG_GET(pilot.odd.unp_odd_quit_distance_m));
    const int32_t ttc_threshold =
        static_cast<int32_t>((CFG_GET(pilot.odd.unp_odd_quit_ttc_s)) *
                             MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const int32_t quit_threshold = std::max(distance_threshold, ttc_threshold);

    const auto& odd_event_map = MREG_VAL_GET(odd_event_map);
    int32_t sd_unp_odd_distance = odd_event_map.find(MFF_MCORE::MapOddType::SD_UNP_CLOSE) != odd_event_map.end() ?
                                        odd_event_map.at(MFF_MCORE::MapOddType::SD_UNP_CLOSE).distance : INT32_MAX;
    int32_t hd_unp_odd_distance_orig = odd_event_map.find(MFF_MCORE::MapOddType::HD_UNP_CLOSE_ORIG) != odd_event_map.end() ?
                                        odd_event_map.at(MFF_MCORE::MapOddType::HD_UNP_CLOSE_ORIG).distance : INT32_MAX;

    auto check = false;
    // don't quit while 1. lane changing 2. lane borrowing
    if (CM(IsLaneChangeOnGoing)() || MREG_VALMEM_GET(unp_planning_info, lane_borrow_status)) {
        check = false;
    } else {
            check = sd_unp_odd_distance < quit_threshold;
    }

    CM_TURN_TRUE(WARN, check, "threshold: %d.", quit_threshold);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

// 1. hmi_lane_change_type == 10002 || 20001; 2. Status == 0
CM_DEF(IsUnexpectedLandChangOnNP, (), {
    const auto &info = MREG_VAL_GET(unp_planning_info);
    auto check = ((10002 == info.hmi_lane_change_type || 20001 == info.hmi_lane_change_type) &&
                  (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT == info.lane_change_status);

    CM_TURN_TRUE(INFO, check, "hmi_lane_change_type : %d.", info.hmi_lane_change_type);
    CM_TURN_FALSE(WARN, check, "lane_change_status : %d.", info.lane_change_status);

    return check;
})

//  guide action, has not been executed
CM_DEF(IsGuideActionNOtExecuted, (), {
    const auto &guide_action = MREG_VAL_GET(rsinfo_original_guide_action);
    auto check = ((0 != guide_action.direction) && (guide_action.offset > 0 && guide_action.offset < 50) &&
                 MREG_VAL_GET(HMI)->vehicle_speed_kph() > 0 && CM(IsUnexpectedLandChangOnNP)() && 
                 MREG_VAL_GET(debounce_strategy_manager)["UNP_Unexpected_Lane_Change_Delay"]);

    CM_TURN_TRUE(INFO, check, "original_guide_action direction : %d.", guide_action.direction);
    CM_TURN_FALSE(WARN, check, "original_guide_action offset: %f.", guide_action.offset);

    return check;
})

// The lane change has not been successful before the latest lane change point.
CM_DEF(IsLanChangeNotSuccessfulBeforeLatestPoint, (), {
    const auto& report = MREG_VAL_GET(ddld_landmark_navi_report);
    auto check = (CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnUrban)() && 
                  CM(IsGuideActionNOtExecuted)());
    return check;
})

// Vehicle has deviated from its intended path.
CM_DEF(IsVehicleOffMapPath, (), {
    const auto& report = MREG_VAL_GET(ddld_landmark_navi_report);
    auto check = (CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnUrban)() && 
       (report.match_status == static_cast<uint8_t>(maf_landmark::MatchStatus::OFF_MAP)));
    return check;
})

//ACC自动升级HNP/UNP/PILOT
CM_DEF( IsAutoAccUpgradeAllowed, () , {
    const auto& lane_yaw_angle = MREG_VALMEM_GET(lane_info, lane_yaw_angle);
    const auto& min_point_y = MREG_VAL_GET(min_point_y);
    const auto& vehicle_param_config = MREG_VAL_GET(vehicle_param);
    auto vehicle_width = vehicle_param_config.vehicle_width / 2;
    //与路沿距离 > 0.5 //abs|路沿夹角| < 15
    CmResult check = std::abs(lane_yaw_angle) < 15 && 
    (std::abs(min_point_y.right_y) - vehicle_width > MREG_VALMEM_GET(mff_config, road_edge.car_to_rb_dist)) && 
    (std::abs(min_point_y.left_y) - vehicle_width > MREG_VALMEM_GET(mff_config, road_edge.car_to_rb_dist)) && MREG_VAL_GET(accautotocp).enable_accautotocp 
    && !MREG_VAL_GET(is_latest_lane_change_point_downgrade);
    MFF_LOG_DEBUG("[%s] lane_yaw_angle:%f ,right_y:%f,left_y:%f,vehicle_width : %f.", __func__,lane_yaw_angle,min_point_y.right_y,min_point_y.left_y,vehicle_width);
    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
//严重拥堵
CM_DEF(IsTrafficJamBad, (), {
    const auto &config = MREG_VALMEM_GET(mff_config, pilot);

    CmResult check = CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)() && 
            (MREG_VAL_GET(dynamic_construction) & 0x2) && 
            MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.TrafficJamStatus == 0x4 &&
            MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.DistToTrafficJam < config.unp.distance_to_trafficjam &&
            MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) > 60 &&
            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd > 60;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    MFF_LOG_DEBUG("dynamic_construction: %d,TrafficJamStatus: %d, DistToTrafficJam: %d",
                MREG_VAL_GET(dynamic_construction),MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.TrafficJamStatus,
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.DistToTrafficJam)
    return check;
})

CM_DEF(IsHighlighParkButton, (), {
    CmResult check = MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) > 0 &&
        MREG_VALMEM_GET(lpnp_report, user_select_parkspc_free_timestamp) + 0.5 * SEC_TO_NS > NOW_NS;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsWarningTollpolePassing, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.warning_no_tollpole_passing != 0 || info.warning_toll_side_vehicle_risk == 2;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLatestLaneChangePointRemind, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsSdNpDrivingOnUrban)() && info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < 15 && 
                    info.distance_to_intersection_stop_line < 40;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLatestLaneChangePointDowngrade, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsSdNpDrivingOnUrban)() && info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < 8 && 
                    info.distance_to_intersection_stop_line < 40  && 
                    (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) &&
                    (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) && 1 == MREG_VAL_GET(np_special_function_bit3_value);
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsLatestLaneChangePointDowngradeDelayTime, (), {

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["Latest_Lane_Change_Point_Remind_Downgrade"];
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNotFollowNavigationRoute,(),{
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < 25 && info.distance_to_intersection_stop_line < 50 && 1 == MREG_VAL_GET(np_special_function_bit3_value);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNotFollowNavigationRouteDelayTime,(),{
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["Is_Not_Follow_The_Navigation_Route"];
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsNotFollowingNavigationRoute, (), {

    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < 25 &&  info.distance_to_intersection_stop_line < 50;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsMissingRampRemind, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    CmResult check = CM(IsSdNpDrivingOnHighway)() && info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < (std::min(75.0,(double)8*speed))  &&   (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) &&
                    (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) && info.merge_split_turn_signal == 0 &&
                    info.distance_to_ramp_start > 0 && info.distance_to_ramp_start < 400 && info.distance_to_ramp_end > 0;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCurLaneHqOrdOverThreshold, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = info.cur_lane_hq_ord > std::max(120.0, (double)MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() * 8);

    MFF_LOG_INFO("IsCurLaneHqOrdOverThreshold is %d unp info.cur_lane_hq_ord %ld", (bool)check, info.cur_lane_hq_ord);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsMissingRampDowngrade, (), {
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    CmResult check = CM(IsSdNpDrivingOnHighway)() && info.cur_lane_hq_ord > 0 && info.cur_lane_hq_ord < (std::min(50.0,(double)4*speed)) &&   (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) &&
                    (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::RETURN) && info.merge_split_turn_signal == 0 && 
                     info.distance_to_ramp_start > 0 && info.distance_to_ramp_start < 400 && !CM(IsCrossLaneForRampDown)() && 1 == MREG_VAL_GET(np_special_function_bit3_value) && info.distance_to_ramp_end > 0;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF(IsMissingRampDowngradeDelayTime, (), {

    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["Missing_Ramp_Downgrade"];
        CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTollStationWithinThreshold, (), {
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);

    CmResult check = true;
    for (const auto &odd : odd_info.odd_events) {
        if (odd.type.value == 20)
            if (odd.distance < 30) {
                check = false;
                break;
            }
    }


    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(Is8155CarType, (), {
    const auto &car_type = MREG_VAL_GET(current_ce_14);
    CmResult check = (car_type == 0x8 || car_type == 0xB || car_type == 0x2 || car_type == 0x7 || car_type == 0x4);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTrafficLightRedNeedToRemind, (), {
    static bool result = false;
    const auto& info = MREG_VAL_GET(unp_planning_info);
    const auto &config = MREG_VALMEM_GET(mff_config, pilot);
    bool condition_1 = (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TrfcLghtFuctionSw == 0x2 || MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->TrfcLghtFuctionSw == 0x3);
    bool condition_2 = static_cast<bool>(CM(IsCurrentInManualDriveState)()) || static_cast<bool>(CM(IsCurrentInStandbyState)()) || static_cast<bool>(CM(IsCurrentInMpilotNaState)());
    bool condition_3 = MREG_VAL_GET(HMI)->vehicle_speed_kph() >=config.traffic_light_remind_speed_min && MREG_VAL_GET(HMI)->vehicle_speed_kph() <= config.traffic_light_remind_speed_max;
    bool condition_4 = MREG_VAL_GET(stop_line_report).empty()? false : MREG_VAL_GET(stop_line_report)[0].center_point.front().x > 0 && MREG_VAL_GET(stop_line_report)[0].center_point.front().x < (std::min(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS()* config.traffic_light_remind_threshhold_sec,50.0)) ;
    bool condition_5 = MREG_VALMEM_GET(start_msg_info, current_red_light);
    bool condition_6 = static_cast<bool>(CM(IsCurrentDirectionStraightInStartMsg)());
    bool check = condition_1 && condition_2 && condition_3 && condition_4 && condition_5 && condition_6;
    if (result != check) {
        result = check;
        if (!result) {
            MFF_LOG_INFO("%s check turns false.,condition_1 %d,condition_2 %d,condition_3 %d,condition_4 %d,condition_5 %d,condition_6%d",__FUNCTION__,condition_1,condition_2,condition_3,condition_4,condition_5,condition_6);
        } else {
            MFF_LOG_WARN("%s check turns true.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsCurrentDirectionStraightInStartMsg, (), {
    static bool result = true;
    bool check = false;
    bool left_lamp_lit_status = MREG_VAL_GET(body_report_widget)->CheckIsLeftTurnSignalOn();
    bool right_lamp_lit_status = MREG_VAL_GET(body_report_widget)->CheckIsRightTurnSignalOn();
    const auto& current_direction_ddld = MREG_VAL_GET(tlr_current_direction_ddld);
    if(!current_direction_ddld.empty()){
        if(current_direction_ddld.size() == 1){
            check = current_direction_ddld[0] == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT;
        } else  {
            check = std::find_if(current_direction_ddld.begin(), current_direction_ddld.end(), [&](auto direction) {
                     return direction == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT;
                 }) != current_direction_ddld.end() && !left_lamp_lit_status && !right_lamp_lit_status;
        }
    } else {
        check = !right_lamp_lit_status && !left_lamp_lit_status;
    }
    if (result != check) {
        result = check;
        if (result) {
            MFF_LOG_WARN("%s check turns true.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       ", __FUNCTION__);
        } else {
            MFF_LOG_INFO("%s check turns false.", __FUNCTION__);
        }
    }
    return result;
})

CM_DEF(IsLiteAVPCanBeActivated, (), {
    CmResult check = CM(IsApaModeAvpIn)() && MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE) &&
            CM(IsDoorClosed)() && CM(IsAVPPowerModeOn)();
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsEnterParkinginCountValid, (), {
    return MREG_VAL_GET(enter_parking_in_count) > 2;
})

CM_DEF(IsRpaInContinueSatisfiedExtension, (),
       { return CM(IsApaModeRpaInOnly)();
})

CM_DEF( IsDriverNoReactionWarnning, () , {
    
    //dms no reaction warnning
    //7S无反应
    bool check_distraction_warnning = (MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) != 0 && 
        (NOW_NS  >  MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) + static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, pilot).dms_no_reaction_warnning_sec * SEC_TO_NS)));
    bool check_drowsiness_warnning = (MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) != 0 && 
        (NOW_NS  >  MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) + static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, pilot).dms_no_reaction_warnning_sec * SEC_TO_NS)));
    
    //仪表车速>=30;智驾监测辅助开关反馈状态为ON;ACC/Pilot/HNP/UNP功能已激活;无反应驾驶员分心/疲劳持续3s以上
    CmResult check = (MREG_VAL_GET(HMI)->vehicle_speed_kph() >= 30) &&  //车速30以上
                    MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp == 0X1 && //联动开关为ON
                    CM(IsCurrentInActiveState)() && //ACC/CP/NP下
                    CM(IsGearDriveApplied)() && //前进档
                    CM(IsSteeringAngleWithinDMS)() && //转向角度小于60度
                    !MREG_VAL_GET(has_send_aeb_dms_flag) && 
                    //TODO: 驾驶员操作过程及其后1min抑制
                    (check_drowsiness_warnning || (check_distraction_warnning && CM(IsDrowseNotLocked)()));
    CM_TURN_TRUE(INFO, check, "vehicle_speed_kph: %d,FatigueMonitorSwitchControlResp: %d, check_drowsiness_warnning:%d, check_distraction_warnning:%d",
                MREG_VAL_GET(HMI)->vehicle_speed_kph(), 
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp,
                check_drowsiness_warnning,check_distraction_warnning);
    CM_TURN_FALSE(WARN, check, "vehicle_speed_kph: %d,FatigueMonitorSwitchControlResp: %d, check_drowsiness_warnning:%d, check_distraction_warnning:%d",
                MREG_VAL_GET(HMI)->vehicle_speed_kph(), 
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp,
                check_drowsiness_warnning,check_distraction_warnning);
    return check;
})

CM_DEF( IsDriverNoReactionMRC, () , {
    
    //24S无反应
    bool check_distraction_mrc = (MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) != 0 && 
        (NOW_NS  >  MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) + static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, pilot).dms_no_reaction_mrc_sec * SEC_TO_NS)));
    
    bool check_drowsiness_mrc = (MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) != 0 && 
        (NOW_NS  >  MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) + static_cast<uint64_t>(MREG_VALMEM_GET(mff_config, pilot).dms_no_reaction_mrc_sec * SEC_TO_NS)));
    
    //仪表车速>=30;智驾监测辅助开关反馈状态为ON;ACC/Pilot/HNP/UNP功能已激活;无反应驾驶员分心/疲劳持续24s以上
    CmResult check = (MREG_VAL_GET(HMI)->vehicle_speed_kph() >= 30) &&
                    MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp == 0X1 &&
                    CM(IsCurrentInActiveState)() && //ACC/CP/NP下
                    CM(IsGearDriveApplied)() && //前进档
                    CM(IsSteeringAngleWithinDMS)() && //转向角度小于60度
                    //TODO 驾驶员操作过程及其后1min抑制
                    !CM(IsWiperOn)() && //雨刮关闭
                    !CM(IsCurrentInNearInteraction)() && //路口50米外
                    (check_drowsiness_mrc || (check_distraction_mrc && CM(IsDrowseNotLocked)()));
    CM_TURN_TRUE(INFO, check, "vehicle_speed_kph: %d,FatigueMonitorSwitchControlResp: %d,check_drowsiness_mrc: %d,check_distraction_mrc: %d",
                MREG_VAL_GET(HMI)->vehicle_speed_kph(), 
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp,
                check_drowsiness_mrc,check_distraction_mrc);
    CM_TURN_FALSE(WARN, check, "vehicle_speed_kph: %d,FatigueMonitorSwitchControlResp: %d,check_drowsiness_mrc: %d,check_distraction_mrc: %d",
                MREG_VAL_GET(HMI)->vehicle_speed_kph(), 
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->driver_intellisense_switch_service.FatigueMonitorSwitchControlResp,
                check_drowsiness_mrc,check_distraction_mrc);
    return check;
})




CM_DEF( IsVehicleSpeedSatisfiedDMS, () , {
    CmResult check = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->VehSpdAvg >= 20.0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDMSSwitchOn, () , {
    CmResult check = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet == 0x4 || 
                    MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet == 0x5 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsCabinPrivacySwitchOn, () , {
    CmResult check = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.CabinPrivacyModeSet == 0x1;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDirectionLghtOffDMS, () , {
    CmResult check = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->exterior_light_control_system_service.DirectionLghtStatus == 0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDrowseActiveDMS, () , {
    CmResult check = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 1 ||
                    MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 2 ||
                    MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 3 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDrowseStandbyDMS, () , {
    CmResult check = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDistractStandbyDMS, () , {
    CmResult check = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsDistractActiveDMS, () , {
    CmResult check = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 1 ||
                    MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 2 ||
                    MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 3 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF( IsAbnormalStandbyDMS, () , {
    CmResult check = MREG_VAL_GET(abnormal_action_type)  == 0;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsAbnormalActiveDMS, () , {
    CmResult check = (MREG_VAL_GET(abnormal_action_type) & (1 << 5)) != 0 || (MREG_VAL_GET(abnormal_action_type) & (1 << 4)) != 0 ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})

CM_DEF( IsFailureDMS, () , {
    // const auto &detail_status_map = MREG_VAL_GET(dms_nodes_status);
    // const auto &camera_detail_status_map = MREG_VAL_GET(camera_detail_status_map);
    CmResult check = 
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::LOCK_LOST)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::INIT_FAIL)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::SEDERS_LOCK)  ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::CAMERA_OBSTRUCTION) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_RATE_ABNORMAL) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_FREEZE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_TEARING) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_OVEREXPOSURE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_UNDEREXPOSURE) ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF( IsSteeringAngleWithinDMS, () , {
    uint16_t steering_angle = static_cast<uint16_t>(
        std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()));

    CmResult check = steering_angle  < 60;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})
CM_DEF( IsAPASlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["EPA_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsRPASlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["RPA_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsLPNPRetainMappingSlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LPNP_RETAIN_MAPPING_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsLPNPEnterMappingSlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LPNP_ENTER_MAPPING_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsLPNPRetainCruisingSlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LPNP_RETAIN_CRUISING_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsLPNPEnterCruisingSlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["LPNP_ENTER_CRUISING_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})
CM_DEF(IsRADSSlopeOverLimit, (), {
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    CmResult check = debounce_strategy_manager["RADS_SLOP_OVER_THRESHOLD_CONDITION"];


    CM_TURN_TRUE(INFO, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    CM_TURN_FALSE(WARN, check, " slope:%lf.",MREG_VALMEM_GET(pose_info, current_slope_degree));
    return check;
})





CM_DEF(IsSpeedOverLimitToMRMInGearReverse, (), {
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsGearReverseApplied)() && pdu->EPTAccelActuPos < 8 &&
            CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() *3.6 > 6 &&
           info.uturn_info.is_in_uturn;
    
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSpeedOverLimitToManualInGearReverse, (), {
    const auto &pdu = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal);
    const auto &info = MREG_VAL_GET(unp_planning_info);
    CmResult check = CM(IsGearReverseApplied)() && pdu->EPTAccelActuPos > 8 &&
            CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() *3.6 > 6 && 
            info.uturn_info.is_in_uturn;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsCurrentInNearInteraction, (), {
    static bool result = false;
    const auto& info = MREG_VAL_GET(unp_planning_info);
    CmResult check = (info.distance_to_intersection_stop_line_all < 50.0);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSendRouteOverLimitTenSeconds,(),{
    CmResult check = (MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(send_route_mode_time)) >10  && !CM(IsRoutingComplete)();


    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsInHighRistArea,(),{
    const double& speed = MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS();
    const double& distance_to_next_guidance = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.navi_dest.eta;
    CmResult check = (CM(IsInHighRiskIntersectionArea)() || distance_to_next_guidance < std::max(75.0,4*speed) || distance_to_next_guidance == 65535) ||CM(IsLaneChangeOnGoing)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDowngradeToAccOvertime, (), {
    CmResult check = (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_time_ms) > 6 * SEC_TO_MS) 
                        && MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_acc_time_ms) !=0;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDowngradeToManualOvertime, (), {
    CmResult check = (MREG_VAL_GET(current_timestamp_ms) - MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) > 6 * SEC_TO_MS) 
                        && MREG_VALMEM_GET(mff_downgrade_info,downgrade_to_manual_time_ms) !=0;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsGradualDowngradeToManual, (), {
    CmResult check =  !CM(IsDoorClosed)() || !CM(IsHDCHighWayOFF)() || !CM(IsEspSwOn)()
    || CM(IsUNPODDNeedToManual)() || CM(IsSCUFailureNeedToManual)() || ((!CM(IsDriverBeltOk)() || !CM(IsFrontWiperOK)() || !CM(IsHDCHighWayOFF)()) && CM(IsCurrentInACCActiveState)());
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsGradualDowngradeToAcc, (), {
    CmResult check =  (CM(IsACCSwitchOn)() && !CM(IsCPSwitchOn)() &&  CM(IsCurrentInPilotActiveState)()) || 
        (CM(IsACCSwitchOn)() && !CM(IsHNPSwitchOn)() && CM(IsCurrentInDDLDUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()) || 
       (CM(IsACCSwitchOn)() && !CM(IsUNPSwitchOn)() && CM(IsCurrentInDDLDUNPActiveState)() && CM(IsCurrentDrivingOnUrban)()) || CM(IsHnpLaneBoundaryMissing)() || CM(IsTurnLightFailureNeedToACC)();
    MFF_LOG_INFO("IsACCSwitchOn %d,IsCPSwitchOn %d,IsHNPSwitchOnPlus %d,IsUNPSwitchOnPlus %d,IsCurrentDrivingOnHighway %d,IsCurrentDrivingOnUrban%d,IsHnpLaneBoundaryMissing %d",
    (bool)CM(IsACCSwitchOn)(),(bool)CM(IsCPSwitchOn)(),(bool)CM(IsHNPSwitchOnPlus)(),(bool)CM(IsUNPSwitchOnPlus)(),(bool)CM(IsCurrentDrivingOnHighway)(),(bool)CM(IsCurrentDrivingOnUrban)(),(bool)CM(IsHnpLaneBoundaryMissing)());
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsGradualDowngradeToMRC, (), {
    CmResult check = (!CM(IsDriverBeltOk)() || !CM(IsFrontWiperOK)() || !CM(IsHDCHighWayOFF)() || (CM(IsUNPODDNeedToMRC)() && CM(IsCurrentInDDLDUNPActiveState)())) && (CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInDDLDUNPActiveState)()) ;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsManuallyTakeOver, (), {
    CmResult check =   (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPTAccelActuPos >=15 
    || MREG_VAL_GET(debounce_strategy_manager)["Manual_TakeOver_Drvr_Strg_Dlvrd_Toq_Delay"] || 
    (CM(IsEPBApplied)() && CM(IsGearParkApplied)()) || CM(IsBrakeOverride)() || CM(IsSteeringOverride)())   
    && MREG_VALMEM_GET(mrm_report, is_special_scene_to_mrm_triggered);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsDownGradeToACCInHmo, (), {
    CmResult check =  (CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInUNPActiveState)()) && MREG_VAL_GET(HMI)->vehicle_speed_kph() >= 35 &&
    MREG_VAL_GET(road_boundaries_point_size_in_hmo) > 10 && MREG_VAL_GET(HMODownGradeAlertSw);
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPODDNeedToMRC, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() &&  MREG_VAL_GET(unp_to_mrc_odd_dis) < 75;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsUNPODDNeedToManual, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() &&  MREG_VAL_GET(unp_odd_131_dis) < 75;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsSCUFailureNeedToManual, (), {
    CmResult check = !((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.SCUSts & 0x01) == 0x00) &&  MREG_VAL_GET(HMI)->vehicle_speed_kph() <= 10;
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

CM_DEF(IsTurnLightFailureNeedToACC, (), {
    CmResult check = !((MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.BCMSts & 0x01) == 0x00); 
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})


CM_DEF( IsFailureCamOclu, () , {
    CmResult check = 
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::LOCK_LOST)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::INIT_FAIL)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::SEDERS_LOCK)  ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_RATE_ABNORMAL) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_FREEZE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_TEARING) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_OVEREXPOSURE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_UNDEREXPOSURE) ;

    CM_TURN_TRUE(INFO, check, "");
    CM_TURN_FALSE(WARN, check, "");
    return check;
})


CM_DEF(IsNotDynamicConstruction, (), {
    CmResult check = CM(IsCurrentInUNPActiveState)() && 
        CM(IsCurrentDrivingOnHighway)() && 
        (MREG_VAL_GET(dynamic_construction) & 0x1) && 
        MREG_VAL_GET(last_dynamic_occupation_flag) && 
        ((MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn || MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn) ? 
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) == 80 : 
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) == 100);

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})
CM_DEF(IsHandOffPunishment, (), {
    const uint64_t now_ns = NOW_NS;
    static uint64_t gear_park_time = NOW_NS;
    if(CM(IsGearParkApplied)() && !MREG_VAL_GET(hands_off_gear_park_flag)){
        gear_park_time = NOW_NS;
        MREG_VAL_GET(hands_off_gear_park_flag) = true;
    } else if (!MREG_VAL_GET(hands_off_gear_park_flag)){
        gear_park_time = NOW_NS;
    }
    CmResult check = NOW_NS > gear_park_time + 3 * 60 * SEC_TO_NS;
    CM_TURN_TRUE(WARN, check, "NOW_NS %ld , gear_park_time%ld",NOW_NS,gear_park_time);
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

//严重拥堵恢复
CM_DEF(IsNotTrafficJamBad, (), {

    CmResult check = CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)() && 
            (MREG_VAL_GET(dynamic_construction) & 0x2) && 
            MREG_VAL_GET(last_trafficjam_sts_flag) &&
            (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI) -
            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd) <= 10;
                
    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    MFF_LOG_DEBUG("dynamic_construction: %d,TrafficJamStatus: %d, DistToTrafficJam: %d",
                MREG_VAL_GET(dynamic_construction),MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.TrafficJamStatus,
                MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.traffic_jam.DistToTrafficJam)
    return check;
})
CM_DEF(IsHnpLaneBoundaryMissing,(),{
    auto& report = MREG_VAL_GET(warning_report);
    const auto &odd_info = MREG_VAL_GET(MAF_ODDInfo);
    bool is_in_odd_open_toll = false;
    MFF_FOR_START(const auto &odd : odd_info.odd_events) {
        if (static_cast<ODDType>(odd.type.value) == ODDType::ODD_OPEN_TOLL && odd.end_distance > 0 && odd.distance < 0) {
            is_in_odd_open_toll = true;
        }
        MFF_FOR_END
    }

    CmResult check = (CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()) && report.lane_boundary_arrary_missing_flag && !is_in_odd_open_toll && !CM(IsLaneChangeOnGoing)();

    CM_TURN_TRUE(WARN, check, "");
    CM_TURN_FALSE(INFO, check, "");
    return check;
})

}  // namespace main
}  // namespace ep33l
}  // namespace mff