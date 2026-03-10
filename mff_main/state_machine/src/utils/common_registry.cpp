#include "core_mlog_macro.h"
#include "utils_common.h"
#include "const_define.h"
#include "mff/utils.hpp"
#include "utils/core_common_process.h"
#include "utils/core_common_event.hpp"
#include "utils/core_common_api.h"
#include "core_mjson_helper.h"
#include "const_define.h"

#include "common_type.h"
#include "mtime_core/mtime.h"

#include "yaml-cpp/yaml.h"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <map>
#include <unordered_map>

#include "proto/esr.pb.h"

#include "const_define.h"

#include "state_core/state_root.h"
#include "common_macro.h"
#include <tuple>    //std::tie
#include <utility>  //std::pair
#include <fstream>  //std::ifstream
#include <cmath>    //std::tan std::atan2
#include <unistd.h>
#include <sys/stat.h>
#include "utils/Vec2f.hpp"
#include "utils/ovrd_mff_info_widget.h"

#define SEC_TO_MICRO 1000000
#define MS_TO_KMH 3.6

namespace mff {
namespace ep33l {
namespace main {

using namespace maf_perception_interface;
// Internal Camera Name => pair of (calibration result bitmask, external camera id)
const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kFirstCameraGroupMap{
    {CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR, {0x01, 1}},
    {CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE, {0x02, 2}},
    {CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT, {0x04, 3}},
    {CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR, {0x08, 4}},
    {CameraSourceEnum::CAMERA_SOURCE_REAR_MID, {0x10, 5}},
    {CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT, {0x20, 6}},
    {CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR, {0x40, 7}},
    {CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE, {0x80, 8}}};

const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kSecondCameraGroupMap{
    {CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE, {0x01, 9}},
    {CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE, {0x02, 10}},
    {CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE, {0x04, 11}}};

// Internal Camera Name => tuple of (index of DM array, bit offset in DM byte, index of DC array)
const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> kCameraDMBitMap{
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR, std::make_tuple(0, 0, 0)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE,
     std::make_tuple(1, 0, 1)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT,
     std::make_tuple(2, 0, 2)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT,
     std::make_tuple(3, 0, 3)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID, std::make_tuple(4, 0, 4)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR, std::make_tuple(5, 0, 5)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR,
     std::make_tuple(6, 0, 6)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE,
     std::make_tuple(7, 0, 7)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE,
     std::make_tuple(8, 0, 8)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE,
     std::make_tuple(9, 0, 9)},
    {maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE,
     std::make_tuple(10, 0, 10)}};

const double kEarthRadiusByM = MFF_MCORE::kEarthRadiusByM;  // radius of the earth in Meter

const uint64_t kEgoPoseTimestampSearchStep = 10000;  // 10ms

ImageFailsafeSwitch CameraStatus::image_failsafe_switch = {};


template<typename K, typename V>
void filterMap(std::map<K, V> & mapObj, bool(*pred)(const K &, const V &))
{
	MFF_FOR_START (auto it = mapObj.begin(), ite = mapObj.end(); it != ite;) {
		if (pred(it->first, it->second))
			it = mapObj.erase(it);
		else
			++it;
        MFF_FOR_END
	}
}

uint8_t GetIsVehicleStationary(uint8_t Stationary){
    uint8_t IsVehicleStationary = 255;
    IsVehicleStationary = static_cast<bool>(CM(IsVehicleStationary)());
    static std::vector<uint8_t> vehicleStationary_status_vector {};

    vehicleStationary_status_vector.push_back(IsVehicleStationary);

    const auto pre_vehicleStationary_status = static_cast<bool>(CM(IsVehicleStationary)());

    if(vehicleStationary_status_vector.size() > 3){
        vehicleStationary_status_vector.erase(vehicleStationary_status_vector.begin());
    }

    bool current_vehicleStationary_status_flag = true;

    MFF_FOR_START (const auto& status : vehicleStationary_status_vector) {
        if(status != IsVehicleStationary){
            current_vehicleStationary_status_flag = false;
            MFF_LOG_INFO("vehicleStationarystatus is changing. waiting for debounce...");
        }
        MFF_FOR_END
    }

    MFF_LOG_DEBUG("vehicleStationary_status_vector, size:%lu. robust:%d.", vehicleStationary_status_vector.size(), current_vehicleStationary_status_flag);

    if(!current_vehicleStationary_status_flag){
        IsVehicleStationary = static_cast<bool>(pre_vehicleStationary_status);
    }

    return IsVehicleStationary;
};

uint8_t GetIsOverSpeed(uint8_t speed){
    uint8_t speed_status = 255;
    if(speed > 5){
        speed_status = 1;
    }  else {
        speed_status = 0;
    }
    static std::vector<uint8_t> speed_status_vector {};

    speed_status_vector.push_back(speed_status);

    const auto pre_vehicleStationary_status = speed;

    if(speed_status_vector.size() > 3){
        speed_status_vector.erase(speed_status_vector.begin());
    }

    bool current_speed_status_flag = true;

    MFF_FOR_START (const auto& status : speed_status_vector) {
        if(status != speed_status){
            current_speed_status_flag = false;
            MFF_LOG_INFO("speed status is changing. waiting for debounce...");
        }
        MFF_FOR_END
    }

    MFF_LOG_DEBUG("speed_status_vector, size:%lu. robust:%d.", speed_status_vector.size(), current_speed_status_flag);

    if(!current_speed_status_flag){
        speed_status = pre_vehicleStationary_status;
    }

    return speed_status;
};


int32_t CalculateUNPOddDistance(const int32_t& distance_to_odd_end, uint32_t min_odd_type){
    const auto& config = MREG_VAL_GET(mff_config);
    const auto& info = MREG_VAL_GET(unp_planning_info);
    int32_t unp_odd_quit_distance_m = config.pilot.odd.unp_odd_quit_distance_m;
    int32_t unp_odd_quit_split_merge_dist_min_m = config.pilot.odd.unp_odd_quit_split_merge_dist_min_m;
    int32_t unp_odd_quit_split_merge_dist_max_m = config.pilot.odd.unp_odd_quit_split_merge_dist_max_m;
    auto& sd_unp_open_odd_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.sd_unp_open_odd_type_list);
    auto has_uturn = std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), 106);
    auto has_roundabout = std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), 105); 
    int32_t unp_odd_distance_m = 0;
    MREG_VAL_GET(np_distance_to_odd_end) = distance_to_odd_end;

    if( CM(IsDegradePointNearInteraction)() &&
        CM(IsDegradePointNearSplitMerge)() &&
        (has_uturn == sd_unp_open_odd_type_list.end() && CM(IsCurrentDrivingOnRound)()) &&
        (has_uturn == sd_unp_open_odd_type_list.end() && CM(IsCurrentDrivingOnUturn)())){
        unp_odd_distance_m = std::min(static_cast<double>(std::min(MREG_VAL_GET(roundabout_dis), MREG_VAL_GET(uturn_dis))), std::min(static_cast<double>(info.split_merge_dist), info.distance_to_intersection_stop_line_all));
    } else if(CM(IsDegradePointNearSplitMerge)()){
        unp_odd_distance_m = info.split_merge_dist;
        MFF_LOG_INFO("unp_odd_distance_m = split_merge_dist. ");
    } else if (CM(IsDegradePointNearInteraction)()) {
        unp_odd_distance_m = info.distance_to_intersection_stop_line_all;
        MFF_LOG_INFO("unp_odd_distance_m = distance_to_intersection_stop_line. ");
    } else if (has_roundabout == sd_unp_open_odd_type_list.end() && CM(IsCurrentDrivingOnRound)()) {
        //环岛，将环岛的
        unp_odd_distance_m = MREG_VAL_GET(roundabout_dis);
        MFF_LOG_INFO("unp_odd_distance_m = roundabout_dis is %d.",MREG_VAL_GET(roundabout_dis));
    } else if (has_uturn == sd_unp_open_odd_type_list.end() && CM(IsCurrentDrivingOnUturn)()) {
        unp_odd_distance_m = MREG_VAL_GET(uturn_dis);
        MFF_LOG_INFO("unp_odd_distance_m = uturn_dis is %d.",MREG_VAL_GET(uturn_dis));
    } else {
        unp_odd_distance_m = (2 == min_odd_type ? MREG_VAL_GET(np_distance_to_odd_end) - 30 : MREG_VAL_GET(np_distance_to_odd_end));
    }
    MFF_LOG_DEBUG("CalculateUNPOddDistance min_odd_type %d MREG_VAL_GET(np_distance_to_odd_end) %d", min_odd_type, MREG_VAL_GET(np_distance_to_odd_end));

    return unp_odd_distance_m;
}



void ProcessLidarStatus(const std::shared_ptr<msf_lidar::LidarStatusReport>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_SET(lidar_service_heart_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
    MREG_VAL_SET(MSF_LidarStatusReport, data);

    if (2 == MREG_VAL_GET(MSF_LidarStatusReport)->status.size()) {
        auto left_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[0].online_calib_progress;
        auto left_calib_mode = MREG_VAL_GET(MSF_LidarStatusReport)->status[0].calib_mode;
        auto right_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[1].online_calib_progress;
        auto right_calib_mode = MREG_VAL_GET(MSF_LidarStatusReport)->status[1].calib_mode;
        MFF_LOG_DEBUG("MSF_LidarStatusReport left progress %d calib mode %d, right progress %d calib mode %d",
            left_progress, left_calib_mode, right_progress, right_calib_mode);
    }else{
        MFF_LOG_DEBUG("MSF_LidarStatusReport is not 2");
    }

    static uint8_t lidar_service_mode_result = 0;

    uint8_t lidar_service_mode_check = data->lidar_service_mode.value;

    if (lidar_service_mode_check != lidar_service_mode_result) {
        lidar_service_mode_result = lidar_service_mode_check;
        MFF_LOG_INFO(
            "LidarStatusReport: lidar_service_mode is %d, lidar_1 calib_mode is %d lidar_2 "
            "calib_mode is %d",
            data->lidar_service_mode.value, data->status[0].calib_mode, data->status[1].calib_mode);
    }

    auto& lidarctrl_info = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info;
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    static std::vector<bool> lidar_calib_sts_has_been_displayed(lidar_num, false);
    static std::vector<uint64_t> lidar_block_start_timestamp(lidar_num, MREG_VAL_GET(current_timestamp_ms));
    static bool lidar_block_sts_has_been_displayed{false};
    auto& lidar_block_flags = MREG_VAL_GET(lidar_block_flags);
    MFF_FOR_START (auto i = 0; i < lidar_num && i < (int)(data->status.size()); ++i) {
        const auto& status = data->status[i];

        auto& lidarsts =
            (status.id.value == msf_lidar::LidarID::Middle_Left ? lidarctrl_info.LLidarSts
                                                                : lidarctrl_info.RLidarSts);
        // 遮挡文言

        if(status.error.WindowContamination_Err){
            lidar_block_flags[i] = true;
            MFF_LOG_INFO("%s, Lidar %d, WindowContamination_Err %d, lidar_block_flags %d",
                __FUNCTION__, i, status.error.WindowContamination_Err, (int)lidar_block_flags[i]);
        }else{
            lidar_block_flags[i] = false;
            MFF_LOG_DEBUG("%s, Lidar %d, WindowContamination_Err %d, lidar_block_flags %d",
                __FUNCTION__, i, status.error.WindowContamination_Err, (int)lidar_block_flags[i]);
        }

        // 未标定文言  优先级高
        if (!lidar_calib_sts_has_been_displayed[i] &&
            (status.calib_mode == 0x1 || status.calib_mode == 0x3) &&
            CM(IsOnHighVoltage)() &&
            (data->lidar_service_mode.value == msf_lidar::LidarMode::Normal_Mode ||
            data->lidar_service_mode.value == msf_lidar::LidarMode::EOL_Calibration_Mode ||
            data->lidar_service_mode.value == msf_lidar::LidarMode::AfterSale_Calibration_Mode ||
            data->lidar_service_mode.value == msf_lidar::LidarMode::StandBy)) {
            // lidarsts = 0x3;    // 0105版本 关闭未标定文言
            MFF_LOG_INFO("Lidar %d calib failed, LidarSts %d", i, lidarsts);
            lidar_calib_sts_has_been_displayed[i] = true;
        } else if(status.calib_mode == 0x0){
            lidarsts = 0x0;
        }

        // shiq: TBD
        auto& did_msg_lidar = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
        SetDIDLidarStatus(did_msg_lidar.Lida_EOL_calibration_status_0xb007,
                          status.id.value == msf_lidar::LidarID::Middle_Left ? 1 : 2,
                          status.calib_mode);
        SetDIDACELidarSts(did_msg_lidar.Lida_online_calibration_status_0xb008,
                          status.id.value == msf_lidar::LidarID::Middle_Left ? 1 : 2,
                          status.calib_mode);
        MFF_FOR_END
    }
    // shiq: set lidar dtc did TBD
    SetDMLidarStatus();

    //
    SendLidarErrorCFDI();
}

bool IsObjectInROIArea(const maf_perception_interface::Point3d &point) {
    const auto& config = MREG_VAL_GET(mff_config);
    return (point.x <= config.objectdisplay.range_limit_max_x && point.x >= config.objectdisplay.range_limit_min_x &&
            point.y <= config.objectdisplay.range_limit_max_y && point.y >= config.objectdisplay.range_limit_min_y);

}

bool IsROIPoint(const maf_perception_interface::Point3f &point) {
    const auto& config = MREG_VAL_GET(mff_config);
    return (point.x <= config.landmarknavi.range_limit_max_x && point.x >= config.landmarknavi.range_limit_min_x &&
            point.y <= config.landmarknavi.range_limit_max_y && point.y >= config.landmarknavi.range_limit_min_y);

}
bool IsROILinePoints(const maf_perception_interface::Point3f &p1,const maf_perception_interface::Point3f &p2) {
    const auto& config = MREG_VAL_GET(mff_config);
    if(IsROIPoint(p1) || IsROIPoint(p2)){
        return true;
    }
     if ((p1.x < config.landmarknavi.range_limit_min_x && p2.x > config.landmarknavi.range_limit_min_x) || (p1.x > config.landmarknavi.range_limit_min_x && p2.x < config.landmarknavi.range_limit_min_x)) {
        double intersectionY = p1.y + (config.landmarknavi.range_limit_min_x - p1.x) * (p2.y - p1.y) / (p2.x - p1.x);
        if (intersectionY >= config.landmarknavi.range_limit_min_y && intersectionY <= config.landmarknavi.range_limit_max_y) {
            return true;
        }
    }

    if ((p1.x < config.landmarknavi.range_limit_max_x && p2.x > config.landmarknavi.range_limit_max_x ) || (p1.x > config.landmarknavi.range_limit_max_x && p2.x < config.landmarknavi.range_limit_max_x)) {
        double intersectionY = p1.y + (config.landmarknavi.range_limit_max_y - p1.x) * (p2.y - p1.y) / (p2.x - p1.x);
        if (intersectionY >= config.landmarknavi.range_limit_min_y && intersectionY <= config.landmarknavi.range_limit_max_y) {
            return true;
        }
    }

    if ((p1.y < config.landmarknavi.range_limit_min_y && p2.y > config.landmarknavi.range_limit_min_y) || (p1.y > config.landmarknavi.range_limit_min_y && p2.y < config.landmarknavi.range_limit_min_y)) {
        double intersectionX = p1.x + (config.landmarknavi.range_limit_min_y - p1.y) * (p2.x - p1.x) / (p2.y - p1.y);
        if (intersectionX >= config.landmarknavi.range_limit_min_x && intersectionX <= config.landmarknavi.range_limit_max_x) {
            return true;
        }
    }

    if ((p1.y < config.landmarknavi.range_limit_max_y && p2.y > config.landmarknavi.range_limit_max_y) || (p1.y > config.landmarknavi.range_limit_max_y && p2.y < config.landmarknavi.range_limit_max_y)) {
        double intersectionX = p1.x + (config.landmarknavi.range_limit_max_y - p1.y) * (p2.x - p1.x) / (p2.y - p1.y);
        if (intersectionX >= config.landmarknavi.range_limit_min_x && intersectionX <= config.landmarknavi.range_limit_max_x) {
            return true;
        }
    }
    return false;
}

bool IsROILinePoints_Tra(const std::vector<maf_perception_interface::Point3f> &points) {
    MFF_FOR_START (const auto &point : points) {
        if (IsROIPoint(point)) {
            return true;
        }
        MFF_FOR_END
    }

    return false;
}
// 输出角度
double CalcHMIAngleDeg(double x1, double y1, double x2, double y2){
    // 计算线段与x轴的夹角（以弧度为单位）
    double angle = atan2(y1 - y2, x1 - x2);

    // 将弧度转换为度数
    angle = angle * 180.0 / M_PI;

    // 将结果调整为逆时针0到180度，顺时针0到-180度的范围
    if (angle < 0) {
        angle += 360.0; // 将负角度转换为正角度范围
    }

    // 如果结果大于180度，将其转换为负角度范围
    if (angle > 180.0) {
        angle -= 360.0;
    }

    return angle;

}

std::tuple<float, float> CalculateCrossWalkAngleWidth(const std::vector<maf_perception_interface::Point3f>& center_line_points){
    if(center_line_points.size() < 4) return std::make_tuple(0.0, 0.0);
    // 用长边计算角度后,需要减90 转为短边角度
    float angle = CalcHMIAngleDeg(center_line_points[0].x, center_line_points[0].y, center_line_points[3].x, center_line_points[3].y);
    angle = angle - 90;
    if (angle < 0) {
        angle += 360.0; // 将负角度转换为正角度范围
    }
    if (angle > 180.0) {
        angle -= 360.0; // 如果结果大于180度，将其转换为负角度范围
    }

    float width = std::sqrt(std::pow(center_line_points[0].x-center_line_points[3].x, 2) + std::pow(center_line_points[0].y-center_line_points[3].y, 2));

    std::tuple<float, float> result = std::make_tuple(angle, width);
    return result;
}


std::pair<std::vector<double>, std::vector<double>> SampleXY(const std::vector<maf_perception_interface::Point3f> &points) {
    std::vector<double> x;
    std::vector<double> y;

    if (points.size() < 5) {
        MFF_FOR_START (const auto &point : points) {
            x.push_back(point.x);
            y.push_back(point.y);
            MFF_FOR_END
        }
        return std::make_pair(x, y);
    }

    size_t start_index = 0;
    size_t quarter_index = points.size() / 4;
    size_t middle_index = points.size() / 2;
    size_t three_quarter_index = points.size() * 3 / 4;
    size_t end_index = points.size() - 1;

    x = {points[start_index].x, points[quarter_index].x, points[middle_index].x,
         points[three_quarter_index].x, points[end_index].x};
    y = {points[start_index].y, points[quarter_index].y, points[middle_index].y,
         points[three_quarter_index].y, points[end_index].y};

    return std::make_pair(x, y);
}

void FeedMFR(const std::vector<maf_perception_interface::Point3f> &seg_points, mjson::Json::array &json_array) {
    auto seg_points_size = seg_points.size();
    if (seg_points_size < 2) {
        MFF_LOG_WARN("[%s] Points after sampling are not enough(less than 2).", __func__);
        return;
    }

    mjson::Json::array tmp_points;
    MFF_FOR_START (size_t i = 0; i < seg_points.size(); ++i) {
        mjson::Json::object tmp_point;
        tmp_point["x"] = seg_points[i].x;
        tmp_point["y"] = seg_points[i].y;
        tmp_point["z"] = seg_points[i].z;
        tmp_points.emplace_back(mjson::Json(tmp_point));
        MFF_FOR_END
    }

    json_array.emplace_back(mjson::Json(tmp_points));
}

void FeedMFR3D(const std::vector<maf_perception_interface::Point3d> &seg_points, mjson::Json::array &json_array) {
    auto seg_points_size = seg_points.size();
    if (seg_points_size < 2) {
        MFF_LOG_WARN("[%s] Points after sampling are not enough(less than 2).", __func__);
        return;
    }

    mjson::Json::array tmp_points;
    MFF_FOR_START (size_t i = 0; i < seg_points.size(); ++i) {
        mjson::Json::object tmp_point;
        tmp_point["x"] = seg_points[i].x;
        tmp_point["y"] = seg_points[i].y;
        tmp_point["z"] = seg_points[i].z;
        tmp_points.emplace_back(mjson::Json(tmp_point));
        MFF_FOR_END
    }

    json_array.emplace_back(mjson::Json(tmp_points));
}

Eigen::VectorXd PolyFit(const std::vector<double> &x, const std::vector<double> &y, int n) {
    int len = x.size();
    Eigen::MatrixXd A(len, n + 1);
    Eigen::VectorXd b(len);

    MFF_FOR_START (int i = 0; i < len; i++) {
        MFF_FOR_START (int j = 0; j <= n; j++) {
            A(i, j) = pow(x[i], j);
            MFF_FOR_END
        }
        b(i) = y[i];
        MFF_FOR_END
    }

    Eigen::VectorXd coeffs = (A.transpose() * A).ldlt().solve(A.transpose() * b);

    return coeffs;
}

void CurrentRoadEdgePointY(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    auto& min_point_y = MREG_VAL_GET(min_point_y);
    min_point_y = {255.0,255.0};
    static double min_left_x = 999.0,min_right_x = 999.0;
    MFF_FOR_START(auto item : data->landmarks.road_boundaries){
        if(!(item.available & maf_landmark::RoadBoundaryNode::POINTS_VALID) || !(item.available & maf_landmark::RoadBoundaryNode::POINTS_VALID)) {
            MFF_LOG_INFO("[%s] road boundaries type(%d) nope normal.", __func__,item.type.value);
            continue;
        }
        std::vector<maf_perception_interface::Point3f> maf_points = item.line_points;
        if (maf_points.empty()) {
            MFF_LOG_DEBUG("[%s] road boundaries points array of lane boundary is empty.", __func__);
            continue;
        }
        // filter no roi
        if ((!IsROILinePoints(maf_points[0],maf_points[maf_points.size()-1])) && (!IsROILinePoints_Tra(maf_points))) {
            MFF_LOG_DEBUG(" road front boundaries x(%f),y(%f). end x(%f) y(%f)", maf_points[0].x,maf_points[0].y,maf_points[maf_points.size()-1].x,maf_points[maf_points.size()-1].y);
            MFF_LOG_DEBUG("[%s-%d] The line points is not ROI, strip it.", __func__, __LINE__);
            continue;
        }

        float sum_temp = maf_points.front().y * maf_points.front().y + maf_points.front().x * maf_points.front().x;
        float road_boundaries_point_re_y = maf_points.front().y ;
        const auto start_point = maf_points.front();
        const auto end_point = maf_points.back();

        //从远到近，倒序塞入
        if (start_point.x > end_point.x){
            MFF_FOR_START (auto it = maf_points.rbegin(); it != maf_points.rend(); ++it){
                const auto road_edge_point = *it;
                if (sum_temp > road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y)
                {
                    sum_temp = road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y;
                    road_boundaries_point_re_y = road_edge_point.y;
                }
                //取最小X rb的y值
                if(road_edge_point.y > 0 && road_edge_point.x < min_left_x && road_edge_point.x >= 0){
                    min_left_x = road_edge_point.x;
                    min_point_y.left_y = road_edge_point.y;
                    MFF_LOG_INFO("[%s] start-end min left x:%f,y:%f.", __func__,min_left_x,min_point_y.left_y);
                }

                if(road_edge_point.y < 0 && fabs(road_edge_point.x) < min_right_x && road_edge_point.x >= 0){
                    min_right_x = road_edge_point.x;
                    min_point_y.right_y = road_edge_point.y;
                    MFF_LOG_INFO("[%s] start-end min right x:%f,y:%f.", __func__,min_right_x,min_point_y.right_y);
                }

                MFF_FOR_END
            }
        }else{
            MFF_FOR_START (auto road_edge_point : maf_points){
                TMAS::msf_define::Point3F road_boundaries_point;
                if (sum_temp > road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y)
                {
                    sum_temp = road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y;
                    road_boundaries_point_re_y = road_edge_point.y;
                }
                if(road_edge_point.y > 0 && road_edge_point.x < min_left_x && road_edge_point.x >= 0){
                    min_left_x = road_edge_point.x;
                    min_point_y.left_y = road_edge_point.y;
                    MFF_LOG_INFO("[%s] min left x:%f,y:%f.", __func__,min_left_x,min_point_y.left_y);
                }

                if(road_edge_point.y < 0 && fabs(road_edge_point.x) < min_right_x && road_edge_point.x >= 0){
                    min_right_x = road_edge_point.x;
                    min_point_y.right_y = road_edge_point.y;
                    MFF_LOG_INFO("[%s] min right x:%f,y:%f.", __func__,min_right_x,min_point_y.right_y);
                }
                MFF_FOR_END
            }
        }
        MFF_LOG_DEBUG("%s road_boundaries_point_re_y:%f", __func__, road_boundaries_point_re_y);
        MFF_FOR_END
    }
}

void SendUNPRoadBoundaries(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    mjson::Json::object &landmarks_info = MREG_VAL_GET(landmarks_info_object);
    mjson::Json::array road_boundaries_array{};


    //路沿高亮限制范围
    const auto& veh_param = MREG_VAL_GET(vehicle_param);
    float center_to_side = veh_param.vehicle_width / 2;
    const auto& config = MREG_VAL_GET(mff_config);
    float roadboundaries_color_limit = config.landmarknavi.roadboundaries_color_limit_min + center_to_side;

    auto &road_edge_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList;
    static std::vector<TMAS::msf_define::RoadEdgePointStringType> pre_hmi_road_boundaries;
    if(!CM(IsVehicleStationary)() || pre_hmi_road_boundaries.empty()){
        pre_hmi_road_boundaries.clear();
    MREG_VAL_GET(road_boundaries_point_size_in_hmo) = 0;
    MFF_FOR_START(auto item : data->landmarks.road_boundaries){
        if(!(item.available & maf_landmark::RoadBoundaryNode::POINTS_VALID) || !(item.available & maf_landmark::RoadBoundaryNode::POINTS_VALID)) {
            MFF_LOG_DEBUG("[%s] road boundaries type(%d) nope normal.", __func__,item.type.value);
            continue;
        }
        std::vector<maf_perception_interface::Point3f> maf_points = item.line_points;
        if (maf_points.empty()) {
            MFF_LOG_DEBUG("[%s] road boundaries points array of lane boundary is empty.", __func__);
            continue;
        }

        // filter no roi
        if ((!IsROILinePoints(maf_points[0],maf_points[maf_points.size()-1])) && (!IsROILinePoints_Tra(maf_points))) {
            MFF_LOG_DEBUG(" road front boundaries x(%f),y(%f). end x(%f) y(%f)", maf_points[0].x,maf_points[0].y,maf_points[maf_points.size()-1].x,maf_points[maf_points.size()-1].y);
            MFF_LOG_DEBUG("[%s-%d] The line points is not ROI, strip it.", __func__, __LINE__);
            continue;
        }

        TMAS::msf_define::RoadEdgePointStringType hmi_road_boundaries{};
        hmi_road_boundaries.RoadEdgeID = TrackIdToHMIId(item.track_id);
        hmi_road_boundaries.RoadEdgeType = 2;
        hmi_road_boundaries.RoadEdgeLocation = maf_points.front().y < 0 ? 1 : -1;
        // if(std::abs(road_edge_point.y) < 0.4){
        //         hmi_road_boundaries.RoadEdgeColor = 1;
        // }
        // if(road_edge_point.x > 20 || road_edge_point.x < 0){
        //     MFF_LOG_DEBUG("[%s] road boundaries x(%f) nope limit.", __func__,road_edge_point.x);
        //     continue;
        // }
        // if(road_edge_point.y < 0.0){
        //     hmi_road_boundaries.RoadEdgeLocation = 1;
        // }else{
        //     hmi_road_boundaries.RoadEdgeLocation = -1;
        // }
        float sum_temp = maf_points.front().y * maf_points.front().y + maf_points.front().x * maf_points.front().x;
        float road_boundaries_point_re_y = maf_points.front().y ;
        const auto start_point = maf_points.front();
        const auto end_point = maf_points.back();
        //从远到近，倒序塞入
        if (start_point.x > end_point.x){
            MFF_FOR_START (auto it = maf_points.rbegin(); it != maf_points.rend(); ++it){
                const auto road_edge_point = *it;
                TMAS::msf_define::Point3F road_boundaries_point;
                if (sum_temp > road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y)
                {
                    sum_temp = road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y;
                    road_boundaries_point_re_y = road_edge_point.y;
                }
                road_boundaries_point.x_f = road_edge_point.x;
                road_boundaries_point.y_f = road_edge_point.y;
                road_boundaries_point.z_f = road_edge_point.z;
                hmi_road_boundaries.SingleRoadEdgePointString.push_back(road_boundaries_point);
                MFF_FOR_END
            }
        }else{
            MFF_FOR_START (auto road_edge_point : maf_points){
                TMAS::msf_define::Point3F road_boundaries_point;
                if (sum_temp > road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y)
                {
                    sum_temp = road_edge_point.x * road_edge_point.x + road_edge_point.y * road_edge_point.y;
                    road_boundaries_point_re_y = road_edge_point.y;
                }
                road_boundaries_point.x_f = road_edge_point.x;
                road_boundaries_point.y_f = road_edge_point.y;
                road_boundaries_point.z_f = road_edge_point.z;
                hmi_road_boundaries.SingleRoadEdgePointString.push_back(road_boundaries_point);
                MFF_FOR_END
            }
        }

        MFF_FOR_START(auto road_boundaries_point:maf_points){
            if(road_boundaries_point.x < 20 && road_boundaries_point.x > 0 && road_boundaries_point.y > -3 && road_boundaries_point.y < 0 
            && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq < -1 && CM(IsInHMOMode)()){
                MREG_VAL_GET(road_boundaries_point_size_in_hmo) = MREG_VAL_GET(road_boundaries_point_size_in_hmo) +1;
            } else if(road_boundaries_point.x < 20 && road_boundaries_point.x > 0 && road_boundaries_point.y < 3 && road_boundaries_point.y > 0 
            && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq > 1 && CM(IsInHMOMode)()){
                MREG_VAL_GET(road_boundaries_point_size_in_hmo) = MREG_VAL_GET(road_boundaries_point_size_in_hmo) +1;
            }
            MFF_FOR_END
        }
        hmi_road_boundaries.RoadEdgeColor = std::abs(road_boundaries_point_re_y) < roadboundaries_color_limit ? 1: 0;
        MFF_LOG_DEBUG("road boundary  y min %f ,color  %d ",road_boundaries_point_re_y,hmi_road_boundaries.RoadEdgeColor);
        
        hmi_road_boundaries.StartPoint.x_f = hmi_road_boundaries.SingleRoadEdgePointString.front().x_f;
        hmi_road_boundaries.StartPoint.y_f = hmi_road_boundaries.SingleRoadEdgePointString.front().y_f;
        hmi_road_boundaries.StartPoint.z_f = hmi_road_boundaries.SingleRoadEdgePointString.front().z_f;
        hmi_road_boundaries.EndPoint.x_f = hmi_road_boundaries.SingleRoadEdgePointString.back().x_f;
        hmi_road_boundaries.EndPoint.y_f = hmi_road_boundaries.SingleRoadEdgePointString.back().y_f;
        hmi_road_boundaries.EndPoint.z_f = hmi_road_boundaries.SingleRoadEdgePointString.back().z_f;
        road_edge_list.push_back(hmi_road_boundaries);
        pre_hmi_road_boundaries.push_back(hmi_road_boundaries);
        // FeedMFR(maf_points, road_boundaries_array);
        MFF_LOG_DEBUG("%s, RB type %d StartPoint X %f, Y %f, Z %f, EndPoint X %f, Y %f, Z %f",__FUNCTION__, hmi_road_boundaries.RoadEdgeType, hmi_road_boundaries.StartPoint.x_f, hmi_road_boundaries.StartPoint.y_f, hmi_road_boundaries.StartPoint.z_f,
                                                                                    hmi_road_boundaries.EndPoint.x_f, hmi_road_boundaries.EndPoint.y_f, hmi_road_boundaries.EndPoint.z_f)
        MFF_FOR_END
    }
    }
    if(CM(IsVehicleStationary)() && pre_hmi_road_boundaries.size()>0 ){
        MFF_FOR_START(auto item : pre_hmi_road_boundaries){
        road_edge_list.push_back(item);
        MFF_FOR_END
        }
    }

    landmarks_info["road_boundaries"] = road_boundaries_array;

    MFF_LOG_DEBUG("SendsoaOutput %s road boundaries size = %ld", __FUNCTION__, road_edge_list.size());
}

bool IsArrowRoadmark(const std::vector<maf_landmark::RoadMarkNodeTypeEnum>& types){
    auto iter = std::find_if(types.begin(), types.end(), [&](const maf_landmark::RoadMarkNodeTypeEnum& type) {
                    return (type.value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT) ||
                            (type.value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT) ||
                            (type.value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT) ||
                            (type.value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_LEFT_TURN_BACK);
                    });
    return iter != types.end();
}

bool IsDirectionValid(const std::vector<maf_landmark::RoadMarkNodeTypeEnum>& types, uint8_t direction){
    return std::find_if(types.begin(), types.end(),
        [&](const maf_landmark::RoadMarkNodeTypeEnum&  direction_type){
            return direction_type.value == direction;
        }) != types.end();
}

uint8_t GetMostElementFromDeque(std::deque<uint8_t> data){
    // 使用 std::unordered_map 统计每个元素的数量
    std::unordered_map<uint8_t, size_t> elementCounts;

    MFF_FOR_START (uint8_t element : data) {
        elementCounts[element]++;
        MFF_FOR_END
    }

    // 找到数量最多的元素和其数量
    uint8_t mostFrequentElement = 0;
    size_t maxCount = 0;

    MFF_FOR_START (const auto& entry : elementCounts) {
        if (entry.second > maxCount) {
            maxCount = entry.second;
            mostFrequentElement = entry.first;
        }
        MFF_FOR_END
    }

    return mostFrequentElement;
}

void LandmarkLaneCenterProcess(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    auto& lanecenterinfo = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.lane_center_struct.LaneCenterArray_;
    lanecenterinfo.clear();
    MFF_FOR_START (const auto& lane_center : data->landmarks.lane_centers){
        // Output wait turn area and bus
        size_t lane_centers_type = lane_center.lane_types[0].value;
        bool is_bus_line = (lane_center.lane_types[0].value == maf_landmark::LaneCenterNodeLaneTypeEnum::LANE_TYPE_BUS);
        bool is_pending_transfer_area = (lane_center.lane_types[0].value == maf_landmark::LaneCenterNodeLaneTypeEnum::LANE_TYPE_LEFT_TURN_WAITING_AREA);
        if (!is_bus_line && !is_pending_transfer_area) {
            continue;
        }
        std::vector<maf_perception_interface::Point3f> tmp_points = lane_center.line_points;

        // filter no roi
        bool filter_flag = false;
        MFF_FOR_START (const auto& point : tmp_points){
            if(IsROIPoint(point)){
                MFF_LOG_DEBUG("[%s] point x(%f),y(%f),z(%f) is not in roi.", __func__,point.x,point.y,point.z);
                filter_flag = true;
            }
            MFF_FOR_END
        }
        if(!filter_flag){
            continue;
        }

        // sampling
        std::pair<std::vector<double>, std::vector<double>> sample_xy = SampleXY(tmp_points);
        if (sample_xy.first.size() < 2 || sample_xy.second.size() < 2) {
            continue;
        }

        // fitting
        Eigen::Vector4d coeffs;
        if(sample_xy.first.size() == 2){
            Eigen::VectorXd coeffs_fit = PolyFit(sample_xy.first, sample_xy.second, 1);
            coeffs << coeffs_fit(0), coeffs_fit(1), 0.0, 0.0;
        }else{
            Eigen::VectorXd coeffs_fit = PolyFit(sample_xy.first, sample_xy.second, 2);
            coeffs << coeffs_fit(0), coeffs_fit(1), coeffs_fit(2), 0.0;
        }

        TMAS::msf_define::LaneCenterInfoStruct lane_center_info_tmp;
        lane_center_info_tmp.LaneType = is_pending_transfer_area ? 0x6 : is_bus_line ? 0xA : 0x0;
        lane_center_info_tmp.Lane_C0_1 = coeffs(0);
        lane_center_info_tmp.Lane_C1_1 = coeffs(1);
        lane_center_info_tmp.Lane_C2_1 = coeffs(2);
        lane_center_info_tmp.Lane_C3_1 = coeffs(3);
        lane_center_info_tmp.Start = sample_xy.first[0];
        lane_center_info_tmp.End = sample_xy.first[4];
        lanecenterinfo.push_back(lane_center_info_tmp);
        MFF_LOG_DEBUG("SendSOAOutput, %s  coef_1 %f coef_2 %f Start %f, End %f", (is_pending_transfer_area ? "Turn_left_wait_area" : "Bus_lane"), lane_center_info_tmp.Lane_C1_1, lane_center_info_tmp.Lane_C2_1, lane_center_info_tmp.Start, lane_center_info_tmp.End );
        MFF_FOR_END
    }
}

void LandmarkCrossWalkProcess(const std::shared_ptr<maf_landmark::LandmarkNavi>& data, bool is_ddld){
    // 斑马线数据处理
    auto& cross_walk_reports = MREG_VAL_GET(cross_walk_report);
    cross_walk_reports.clear();

    // track_id -> <timestamp, enu_position>
    static std::map<uint64_t, std::vector<Point3D>> cross_walk_map;
    MFF_FOR_START (const auto& crosswalk : data->landmarks.cross_walks){
        CrossWalkReport cross_walk_report_tmp{};
        cross_walk_report_tmp.id = crosswalk.track_id;
        if(crosswalk.center_line_points.size() < 4) continue;
        double sum_x = 0;
        double sum_y = 0;
        double sum_z = 0;
        int crosswalk_size = crosswalk.center_line_points.size();
        cross_walk_report_tmp.center_point.resize(5);
        MFF_FOR_START (int i = 0; i < crosswalk_size && i < 4; ++i){
            sum_x += crosswalk.center_line_points[i].x;
            sum_y += crosswalk.center_line_points[i].y;
            sum_z += crosswalk.center_line_points[i].z;
            cross_walk_report_tmp.center_point[i+1] = crosswalk.center_line_points[i];
            MFF_FOR_END
        }
        // 中心点
        cross_walk_report_tmp.center_point[0] = maf_perception_interface::Point3f{(float)sum_x / (crosswalk_size), (float)sum_y / (crosswalk_size), 0.0};
        /*
        // angle
        if(!IsROIPoint(cross_walk_report_tmp.center_point.front())){
            continue;
        }
        */
        // 计算角度斑马线长度
        std::tuple<float, float> angle_width= CalculateCrossWalkAngleWidth(crosswalk.center_line_points);
        cross_walk_report_tmp.angle = std::get<0>(angle_width) * (-1); //  angle 取反
        cross_walk_report_tmp.width = std::get<1>(angle_width);
        // ddld下对斑马线中心点进行航迹推算
        if(!MREG_VAL_GET(pose_info).egopose_map.empty() && !cross_walk_map.empty()){
            filterMap<uint64_t, std::vector<Point3D>>(cross_walk_map, [](const uint64_t& key, const std::vector<Point3D>& val) -> bool {
                    if(val.empty()) return true;
                    Point3D cur_cross_walk_car = BootToCar(val.front(), MREG_VAL_GET(pose_info).egopose_map.crbegin()->first);
                    return cur_cross_walk_car(0) < -10.0;
                });
        }
        if(!MREG_VAL_GET(pose_info).egopose_map.empty()){
            uint64_t nearest_egopose_us = MREG_VAL_GET(pose_info).egopose_map.crbegin()->first;
            if(is_ddld){
                uint64_t cross_walk_id = TrackIdToHMIId(cross_walk_report_tmp.id);
                if(cross_walk_map.count(cross_walk_id)){

                    std::vector<Point3D> cross_walk_enu_list = cross_walk_map[cross_walk_id];
                    MFF_FOR_START(size_t i = 0; i < cross_walk_enu_list.size() && i < cross_walk_report_tmp.center_point.size(); ++i){
                        auto cross_walk_enu = cross_walk_enu_list[i];
                        Point3D cur_cross_walk_car = BootToCar(cross_walk_enu, nearest_egopose_us);

                        cross_walk_report_tmp.center_point[i].x = cur_cross_walk_car(0);
                        cross_walk_report_tmp.center_point[i].y = cur_cross_walk_car(1);
                        cross_walk_report_tmp.center_point[i].z = 0.0;
                        MFF_FOR_END
                    }
                    MFF_LOG_DEBUG("find old crosswalk track_id %ld center point car cord x %f, y %f, z %f",cross_walk_id, cross_walk_report_tmp.center_point.front().x, cross_walk_report_tmp.center_point.front().y, cross_walk_report_tmp.center_point.front().z)
                }else{
                    // 记录斑马线第一次出现的位置
                    std::vector<Point3D> cross_walk_enu_list{};
                    MFF_FOR_START(const auto& center_point_tmp : cross_walk_report_tmp.center_point){
                        Point3D cross_walk_car(center_point_tmp.x, center_point_tmp.y, center_point_tmp.z);
                        Point3D cross_walk_enu = CarToBoot(cross_walk_car, nearest_egopose_us);
                        // 固定斑马线在全局坐标系下的坐标
                        cross_walk_enu_list.push_back(cross_walk_enu);
                        MFF_FOR_END
                    }
                    cross_walk_map[cross_walk_id] = cross_walk_enu_list;

                    MFF_LOG_DEBUG("find new crosswalk track_id %ld center point car cord x %f, y %f, z %f",cross_walk_id, cross_walk_report_tmp.center_point.front().x, cross_walk_report_tmp.center_point.front().y, cross_walk_report_tmp.center_point.front().z)

                }
            }
        }

        cross_walk_reports.push_back(cross_walk_report_tmp);

        MFF_FOR_START (int i = 0; i < crosswalk_size ;++i){
            //MFF_LOG_INFO("crosswalk index %d x %f y %f z %f", i, crosswalk.center_line_points[i].x, crosswalk.center_line_points[i].y, crosswalk.center_line_points[i].z);
            MFF_FOR_END
        }
        // 打印crosswalk的中心点
        MFF_FOR_END
    }
    /*
    // 将斑马线按照坐标从小到大排序: 1、根据欧氏距离排序； 2、取最多前三个元素； 3、根据y绝对值排序 从小到大
    if(!cross_walk_reports.empty()){
        std::sort(cross_walk_reports.begin(), cross_walk_reports.end(),
            [](CrossWalkReport a, CrossWalkReport b){
                return (std::pow(a.center_point.front().x, 2) + std::pow(a.center_point.front().y, 2)) < (std::pow(b.center_point.front().x, 2) + std::pow(b.center_point.front().y, 2));
        });
        cross_walk_reports.resize(3);
        cross_walk_reports.erase(std::remove_if(cross_walk_reports.begin(), cross_walk_reports.end(),
                    [](CrossWalkReport a){return a.angle == 0.0;}), cross_walk_reports.end());
        std::sort(cross_walk_reports.begin(), cross_walk_reports.end(),
            [](CrossWalkReport a, CrossWalkReport b){
                return std::abs(a.center_point.front().y) < std::abs(b.center_point.front().y);
        });
    }
    */
}

void LandmarkRoadMarkProcess(const std::shared_ptr<maf_landmark::LandmarkNavi>& data, bool is_ddld){
    // 禁停网格线/车道箭头数据处理
    MREG_VAL_SET(last_landmark_topic_stamp_ms, MREG_VAL_GET(current_timestamp_ms));
    auto& no_parking_reports = MREG_VAL_GET(no_parking_report);
    no_parking_reports.clear();
    MREG_VAL_GET(tlr_current_direction_ddld).clear();
    auto& lane_center_reports = MREG_VAL_GET(lane_center_report);
    if(CM(IsVehicleStationary)() && !MREG_VAL_GET(lane_center_report).empty()){
        return;
    }
    lane_center_reports.clear();
    auto& current_direction_ddld = MREG_VALMEM_GET(start_msg_info, current_direction_ddld);

    MREG_VAL_GET(FollowCPReport).is_gostraight = true;
    // lane_arrow_map : track_id -> <std::deque<type>, position_x> : 滑动窗口保存最多10个type类型 取最大数量类型
    static std::map<uint64_t, std::pair<std::deque<uint8_t>, float>> lane_arrow_map;
    static std::map<uint64_t, maf_perception_interface::Point3f> lane_arrow_position_map;
    MFF_FOR_START(const auto& road_mark : data->landmarks.road_marks){
        // 禁停网格线
        if( (road_mark.available & maf_landmark::RoadMarkNode::POLYGON_POINTS_VALID)
            && (road_mark.available & maf_landmark::RoadMarkNode::TYPES_VALID)
            && (!road_mark.types.empty())
            && (road_mark.types.front().value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_NO_PARKING_ZONE)){

            NoParkingReport no_parking_report_tmp{};
            no_parking_report_tmp.id = road_mark.track_id;
            no_parking_report_tmp.points = road_mark.polygon_points;
            MFF_LOG_DEBUG("SendSOAOutput,%s receive no_parking point size %ld", __FUNCTION__, road_mark.polygon_points.size());
            float sum_x = 0;
            float sum_y = 0;
            float sum_z = 0;
            MFF_FOR_START (size_t i = 0;i < road_mark.polygon_points.size()-1 ;++i)
            {
                sum_x += road_mark.polygon_points[i].x;
                sum_y += road_mark.polygon_points[i].y;
                sum_z += road_mark.polygon_points[i].z;
                MFF_FOR_END
            }
            maf_perception_interface::Point3f center_point{
                sum_x / (road_mark.polygon_points.size()-1) ,sum_y /(road_mark.polygon_points.size()-1),sum_z /(road_mark.polygon_points.size()-1)};

            if(!IsROIPoint(center_point)) continue;
            no_parking_reports.push_back(no_parking_report_tmp);
        }
        // 车道箭头
        if((road_mark.available & maf_landmark::RoadMarkNode::POLYGON_POINTS_VALID)
            && (road_mark.available & maf_landmark::RoadMarkNode::TYPES_VALID)
            && (!road_mark.types.empty())
            && (IsArrowRoadmark(road_mark.types))){
                LaneCenterReport lane_center_report_tmp{0};
                // 车道箭头角度
                if(road_mark.polygon_points.size() < 2) continue;
                lane_center_report_tmp.angle = CalcHMIAngleDeg(road_mark.polygon_points[0].x, road_mark.polygon_points[0].y, road_mark.polygon_points[1].x, road_mark.polygon_points[1].y) * (-1);
                // 车道箭头坐标
                if(CM(IsVehicleStationary)()){
                    uint64_t lane_arrow_id = TrackIdToHMIId(road_mark.track_id);
                    if(lane_arrow_position_map.count(lane_arrow_id) && lane_arrow_position_map.find(lane_arrow_id) != lane_arrow_position_map.end()){
                        lane_center_report_tmp.position.x = lane_arrow_position_map.at(lane_arrow_id).x;
                        lane_center_report_tmp.position.y = lane_arrow_position_map.at(lane_arrow_id).y;
                        MFF_LOG_DEBUG("vehicle stationary: find old lane arrow track_id %ld center point car cord x %f, y %f, z %f",lane_arrow_id, lane_center_report_tmp.position.x, lane_center_report_tmp.position.y, lane_center_report_tmp.position.z);
                    }else{
                        // 记录车道箭头第一次出现的位置
                        double sum_x = 0;
                        double sum_y = 0;
                        MFF_FOR_START(const auto& polygon_point : road_mark.polygon_points){
                            sum_x += polygon_point.x;
                            sum_y += polygon_point.y;
                            MFF_FOR_END
                        }
                        lane_center_report_tmp.position.x = sum_x / road_mark.polygon_points.size();
                        lane_center_report_tmp.position.y = sum_y / road_mark.polygon_points.size();
                        // 固定车道箭头坐标
                        maf_perception_interface::Point3f lane_arrow_position;
                        lane_arrow_position.x = lane_center_report_tmp.position.x;
                        lane_arrow_position.y = lane_center_report_tmp.position.y;
                        lane_arrow_position_map[lane_arrow_id] = lane_arrow_position;
                        MFF_LOG_INFO("vehicle stationary: find new lane arrow track_id %ld center point car cord x %f, y %f, z %f",lane_arrow_id, lane_center_report_tmp.position.x, lane_center_report_tmp.position.y, lane_center_report_tmp.position.z);
                    }
                }else{
                    if(!lane_arrow_position_map.empty()){
                        lane_arrow_position_map.clear();
                        MFF_LOG_INFO("clear lane_arrow_position_map");
                    }
                    double sum_x = 0;
                    double sum_y = 0;
                    MFF_FOR_START(const auto& polygon_point : road_mark.polygon_points){
                        sum_x += polygon_point.x;
                        sum_y += polygon_point.y;
                        MFF_FOR_END
                    }
                    lane_center_report_tmp.position.x = sum_x / road_mark.polygon_points.size();
                    lane_center_report_tmp.position.y = sum_y / road_mark.polygon_points.size();
                }

                if(lane_center_report_tmp.position.y > -1.5 && lane_center_report_tmp.position.y < 1.5){
                    if(!IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT) &&
                    road_mark.types.size() !=0){
                        MREG_VAL_GET(FollowCPReport).is_gostraight = false;
                    }
                }
                if(!IsROIPoint(lane_center_report_tmp.position)) continue;

                if(CM(IsRoadMarkValidInStartMsg)(lane_center_report_tmp.position.y) &&
                        !MREG_VALMEM_GET(start_msg_info, get_current_direction_from_roadmark) &&
                            (road_mark.types.size() > 0) && (road_mark.types.size() < 4)){
                    current_direction_ddld.clear();
                    MFF_FOR_START (const auto& element : road_mark.types){
                        current_direction_ddld.push_back(element.value);
                        MFF_LOG_DEBUG("[StartMsg] get current roadmark direction:%d.", element.value);
                        MFF_FOR_END
                    }
                    MREG_VALMEM_GET(start_msg_info, get_current_direction_from_roadmark) = true;
                }
        
                if((road_mark.types.size() > 0) && (road_mark.types.size() < 4) && lane_center_report_tmp.position.y > -1.5 && lane_center_report_tmp.position.y < 1.5){
                    MFF_FOR_START (const auto& element : road_mark.types){
                        auto it = std::find(MREG_VAL_GET(tlr_current_direction_ddld).begin(), MREG_VAL_GET(tlr_current_direction_ddld).end(),element.value); 
                        if (it == MREG_VAL_GET(tlr_current_direction_ddld).end()) {  
                            MREG_VAL_GET(tlr_current_direction_ddld).push_back(element.value);
                            MFF_LOG_DEBUG("TLR get current roadmark direction:%d.", element.value);
                        }
                        MFF_FOR_END
                    }
                }

                // 车道箭头方向
                if(road_mark.types.size() == 1
                    && road_mark.types.front().value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT){
                    lane_center_report_tmp.type = 0xA;   // 左转
                }else if(road_mark.types.size() == 1
                    && road_mark.types.front().value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT){
                    lane_center_report_tmp.type = 0xB;   // 右转
                } else if (road_mark.types.size() == 1
                    && road_mark.types.front().value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT){
                    lane_center_report_tmp.type = 0xC;   // 直行
                } else if (road_mark.types.size() == 1
                    && road_mark.types.front().value == maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_LEFT_TURN_BACK){
                    lane_center_report_tmp.type = 0xD;   // 左掉头
                } else if (road_mark.types.size() == 2
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_LEFT_TURN_BACK)){
                    lane_center_report_tmp.type = 0xE;   // 左转 + U turn
                } else if (road_mark.types.size() == 2
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT)){
                    lane_center_report_tmp.type = 0xF;   // 左转 + 直行
                } else if (road_mark.types.size() == 2
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT)){
                    lane_center_report_tmp.type = 0x10;   // 直行 + 右转
                } else if (road_mark.types.size() == 2
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT)){
                    lane_center_report_tmp.type = 0x11;   // 左转 + 右转
                } else if (road_mark.types.size() == 3
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT)
                    && IsDirectionValid(road_mark.types, maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT)){
                    lane_center_report_tmp.type = 0x12;   // 直行 + 左转 + 右转
                } else {
                    lane_center_report_tmp.type = 0x0;   // 未知
                }
                lane_center_report_tmp.lane_center_id = road_mark.track_id;
                uint64_t lane_arrow_id_TMP = TrackIdToHMIId(lane_center_report_tmp.lane_center_id);
                MFF_LOG_DEBUG("%s lane arrow id %ld type %d", __FUNCTION__, lane_arrow_id_TMP, lane_center_report_tmp.type);
                // 删除车后方的车道箭头
                if(!lane_arrow_map.empty()){
                    filterMap<uint64_t, std::pair<std::deque<uint8_t>, float>>(lane_arrow_map, [](const uint64_t& key, const std::pair<std::deque<uint8_t>, float>& val) -> bool {
                        return val.second < -10.0;
                    });
                }
                // 锁定车道箭头类型
                if(is_ddld){
                    uint64_t lane_arrow_id = TrackIdToHMIId(lane_center_report_tmp.lane_center_id);
                    if(lane_arrow_map.count(lane_arrow_id)){
                        lane_arrow_map[lane_arrow_id].first.push_back(lane_center_report_tmp.type);
                        MFF_LOG_DEBUG("LandmarkRoadMarkProcess raw lane_center_report_tmp.type is %d", lane_center_report_tmp.type)
                        while(lane_arrow_map[lane_arrow_id].first.size() > 10){
                            lane_arrow_map[lane_arrow_id].first.pop_front();
                        }
                        // 实时更新车道箭头在自车坐标系下的坐标
                        lane_arrow_map[lane_arrow_id].second = lane_center_report_tmp.position.x;

                        lane_center_report_tmp.type = GetMostElementFromDeque(lane_arrow_map[lane_arrow_id].first);
                        MFF_LOG_DEBUG("LandmarkRoadMarkProcess id %ld, size %ld type %d", lane_arrow_id, lane_arrow_map[lane_arrow_id].first.size(), lane_center_report_tmp.type);
                    }else{
                        lane_arrow_map[lane_arrow_id] = std::pair<std::deque<uint8_t>, float>(std::deque<uint8_t>{lane_center_report_tmp.type}, lane_center_report_tmp.position.x);
                    }
                }


                const auto& config = MREG_VAL_GET(mff_config);
                float filter_dis = config.landmarknavi.lane_arrow_filter_distance;
                if(is_ddld){
                    // 去除重复车道箭头
                    bool is_duplicate = std::find_if(lane_center_reports.begin(), lane_center_reports.end(),
                            [&](const LaneCenterReport& lane_center){
                                return std::sqrt(std::pow(lane_center.position.x-lane_center_report_tmp.position.x, 2) + std::pow(lane_center.position.y-lane_center_report_tmp.position.y, 2)) < filter_dis;
                            }) != lane_center_reports.end();
                    if(!is_duplicate){  // 非重复元素直接添加
                        lane_center_reports.push_back(lane_center_report_tmp);
                    }else{              // 重复元素直接过滤
                        continue;
                    }
                }else{
                    lane_center_reports.push_back(lane_center_report_tmp);
                }


            }
        MFF_FOR_END
    }
    // 将禁停网格线按照x坐标从小到大排序
    if(!no_parking_reports.empty()){
        std::sort(no_parking_reports.begin(), no_parking_reports.end(),
            [](NoParkingReport a, NoParkingReport b){
                return std::abs(a.points.front().x) < std::abs(b.points.front().x);
        });
    }
    // 将车道箭头按照x坐标从小到大排序
    if(!lane_center_reports.empty()){
        std::sort(lane_center_reports.begin(), lane_center_reports.end(),
            [](LaneCenterReport a, LaneCenterReport b){
                return std::abs(a.position.x) < std::abs(b.position.x);
        });
    }
}

void LandmarkStopLineProcess(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    // 停止线数据处理
    auto& stop_line_reports = MREG_VAL_GET(stop_line_report);
    if(CM(IsVehicleStationary)() && !MREG_VAL_GET(stop_line_report).empty()){
        return ;
    }
    stop_line_reports.clear();
    MFF_FOR_START (const auto& stop_line: data->landmarks.stop_lines){
        if(stop_line.available & maf_landmark::StopLineNode::LINE_POINTS_VALID){
            StopLineReport stop_line_report_tmp{};
            maf_perception_interface::Point3f center_point{
                (stop_line.line_points.front().x + stop_line.line_points.back().x) / 2,
                (stop_line.line_points.front().y + stop_line.line_points.back().y) / 2,
                (stop_line.line_points.front().z + stop_line.line_points.back().z) / 2};

            if(!IsROIPoint(center_point)){
                continue;
            }

            stop_line_report_tmp.id = stop_line.track_id;
            stop_line_report_tmp.center_point.push_back(stop_line.line_points.front());
            stop_line_report_tmp.center_point.push_back(stop_line.line_points.back());
            // 计算停止线角度
            // float angle_temp =
            //     std::atan2(stop_line.line_points.back().y - stop_line.line_points.front().y,
            //                 stop_line.line_points.back().x - stop_line.line_points.front().x);
            // stop_line_report_tmp.angle = angle_temp > 0 ? angle_temp : angle_temp + M_PI;
            stop_line_reports.push_back(stop_line_report_tmp);

        }
        MFF_FOR_END
    }
    // 将停止线按照x坐标从小到大排序
    if(!stop_line_reports.empty()){
        std::sort(stop_line_reports.begin(), stop_line_reports.end(),
            [](StopLineReport a, StopLineReport b){
                return std::abs(a.center_point.front().x) < std::abs(b.center_point.front().x);
        });
    }
}


void UpdateCenterLine(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    MREG_VAL_GET(lane_center_info).clear();
    if (data->landmarks.available &
        maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_LANE_CENTER) {
        for (const auto& lane_center : data->landmarks.lane_centers) {

            mff::ep33l::main::LaneCenter info_tmp{};
            info_tmp.index = lane_center.index;
            info_tmp.track_id = lane_center.track_id;
            info_tmp.coefficient_bv = lane_center.coefficient_bv;
            info_tmp.lane_types = lane_center.lane_types;
            info_tmp.direction_types = lane_center.direction_types;
            info_tmp.flow_type = lane_center.flow_type;
            info_tmp.lane_attribute = lane_center.lane_attribute;
            info_tmp.in_intersection = lane_center.in_intersection;

            if (lane_center.line_points.size() > 0) {
                info_tmp.points_in_reverse_order =
                    lane_center.line_points[0].x > lane_center.line_points.back().x;
                info_tmp.line_points = lane_center.line_points;
            }
            //info.line_points_local = DdldPointEgo2Boot(info.line_points);
            MREG_VAL_GET(lane_center_info).emplace_back(std::move(info_tmp));
        }
    }

    //加clear 
    MREG_VAL_GET(visualization_output).centerlines.clear();
    MREG_VAL_GET(visualization_output).centerline_map.clear();
    const auto& lane_center_info = MREG_VAL_GET(lane_center_info);
    std::map<int32_t, std::vector<size_t>> tmp;  // 记录 centerline 的索引
    for (size_t i = 0; i < lane_center_info.size(); ++i) {
        const auto& lc = lane_center_info[i];
        if (lc.index != -1000 && !lc.line_points.empty()) {
            tmp[lc.index].push_back(i);
        }
    }
    for (auto& lcs : tmp) {
        if (lcs.second.empty()) {
             MFF_LOG_INFO("continue1");
            continue;
        }

        std::sort(lcs.second.begin(), lcs.second.end(), [&](size_t a, size_t b) {
            return lane_center_info[a].track_id.count <
                   lane_center_info[b].track_id.count;
        });

        // 找到 穿过 x = 0 或者离 x = 0 最近的一段 lc
        auto iter = std::find_if(lcs.second.begin(), lcs.second.end(), [&](size_t i) {
            const auto& lc = lane_center_info[i];
            return !lc.line_points.empty() && lc.line_points.front().x < 0 &&
                   lc.line_points.back().x > 0;
        });
        if (iter == lcs.second.end()) {
            iter = std::min_element(lcs.second.begin(), lcs.second.end(), [&](size_t a, size_t b) {
                const auto& lc_a = lane_center_info[a];
                const auto& lc_b = lane_center_info[b];
                return std::min(std::fabs(lc_a.line_points.front().x),
                                std::fabs(lc_a.line_points.back().x)) <
                       std::min(std::fabs(lc_b.line_points.front().x),
                                std::fabs(lc_b.line_points.back().x));
            });
        }
        if (iter == lcs.second.end() || *iter >= lane_center_info.size()) {
            continue;
        }

        const auto& lane_center = lane_center_info[*iter];

        mff::ep33l::main::LaneCenter info{};
        info.index = lane_center.index;
        info.track_id = lane_center.track_id;
        info.coefficient_bv = lane_center.coefficient_bv;
        info.lane_types = lane_center.lane_types;
        info.direction_types = lane_center.direction_types;
        info.flow_type = lane_center.flow_type;
        info.lane_attribute = lane_center.lane_attribute;
        info.in_intersection = lane_center.in_intersection;
        info.points_in_reverse_order = lane_center.points_in_reverse_order;

        for (const auto& lc_idx : lcs.second) {
            if (lc_idx >= lane_center_info.size()) {
                continue;
            }
            const auto& centerline = lane_center_info[lc_idx];
            auto line_points_tmp = centerline.line_points;
            for (size_t index = 0; index < line_points_tmp.size(); ++index) {
                const auto& point = line_points_tmp[index];
                if (point.x >= -10.0 && point.x <= 110) {
                    info.line_points.push_back(point);
                }
            }
        }

        if (info.line_points.size() > 1) {
            MREG_VAL_GET(visualization_output).centerlines.push_back(info);
            MREG_VAL_GET(visualization_output).centerline_map[info.index] = info;
            MFF_LOG_DEBUG("centerline_map index %d,info.line_points size %ld",info.index,info.line_points.size());
        }
    }

    MFF_LOG_DEBUG("centerlines %ld,centerline_map %ld",MREG_VAL_GET(visualization_output).centerlines.size(),MREG_VAL_GET(visualization_output).centerline_map.size());



}


bool IsFindEgoLane(const std::vector<SortedLcInfo>& sorted_lc_info, int8_t direction) {
    const auto exit_lane_range_m = 1.0;
    const auto exit_lane_range_opposite_m = 1.7;
    return std::find_if(sorted_lc_info.begin(), sorted_lc_info.end(),
                        [=](const SortedLcInfo& info) {
                            return (direction == (int8_t)mff::core::main::LaneChangeDirection::RIGHT)
                                       ? (info.dy > -exit_lane_range_m &&
                                          info.dy < exit_lane_range_opposite_m)
                                       : (info.dy < exit_lane_range_m &&
                                          info.dy > -exit_lane_range_opposite_m);
                        }) != sorted_lc_info.end();
}

bool IsLaneChangeStateWait(int8_t lcstatus, int8_t condition_detail) {
    return  (lcstatus == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) && (condition_detail == 3 || condition_detail == 4 || condition_detail == 5 || condition_detail == 6);
}

void ResetLaneChangeDdld() {
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    lane_change_ddld.target_lc_index = std::numeric_limits<int32_t>::max();
    lane_change_ddld.type = LaneChangeStateDdld::RenderType::NONE;
    lane_change_ddld.lane_change_dy = 0.0F;
    lane_change_ddld.target_lc_id = 0;
    lane_change_ddld.target_lc_points.clear();
}

void UpdateLaneChangeDdldType(int8_t lcstatus,
                              bool lc_status_wait) {
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    if (lc_status_wait) {
        lane_change_ddld.type = LaneChangeStateDdld::RenderType::WAIT;
    } else if (lcstatus == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) {
        lane_change_ddld.type = LaneChangeStateDdld::RenderType::PROCESSING;
    } else {
        lane_change_ddld.type = LaneChangeStateDdld::RenderType::NONE;
    }
    MFF_LOG_DEBUG("UpdateLaneChangeDdldType lane_change_ddld.type%d ,lc_status_wait%d",(uint8_t)lane_change_ddld.type,lc_status_wait);
}

void UpdateLaneChangeDdldPhase(const std::vector<SortedLcInfo> sorted_lc_info, int8_t direction) {
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    const auto exit_lane_range_m = 1.0;
    const auto enter_lane_range_m = 0.0;

    switch (lane_change_ddld.phase) {
        case LaneChangeStateDdld::Phase::NONE:
            if (IsFindEgoLane(sorted_lc_info, direction)) {
                lane_change_ddld.phase = LaneChangeStateDdld::Phase::IN_EGO_LANE;
            }
            break;
        case LaneChangeStateDdld::Phase::IN_EGO_LANE:
        case LaneChangeStateDdld::Phase::IN_TARGET_LANE:
            if (!sorted_lc_info.empty() &&
                std::fabs(sorted_lc_info.front().dy) > exit_lane_range_m) {
                lane_change_ddld.phase = LaneChangeStateDdld::Phase::APPROACHING;
            }
            break;
        case LaneChangeStateDdld::Phase::APPROACHING:
            if (!sorted_lc_info.empty() &&
                std::fabs(sorted_lc_info.front().dy) < enter_lane_range_m) {
                lane_change_ddld.phase = LaneChangeStateDdld::Phase::IN_TARGET_LANE;
            }
            break;
        default:
            break;
    }
}

double LinearInterpolate(const maf_perception_interface::Point3f& p0,
                         const maf_perception_interface::Point3f& p1, double x) {
    if (almost_equal(p0.x, p1.x)) {
        return p0.y;
    }
    return p0.y + (p1.y - p0.y) * (x - p0.x) / (p1.x - p0.x);
}

std::vector<SortedLcInfo> GetSortedLcInfo() {
    const auto x_offset = 0.0;
    // const auto ignore_distance_x_m = HMI_CFG_GET(pilot.lane_change_render.ignore_distance_x_m);
    const auto ignore_distance_y_m = 6.0;

    std::vector<SortedLcInfo> result;

    for (const auto& item : MREG_VAL_GET(visualization_output).centerline_map) {
        const auto& lc = item.second;
        if (lc.index == -1000 ||
            std::find_if(
                lc.lane_types.begin(), lc.lane_types.end(),
                [](const maf_landmark::LaneCenterNodeLaneTypeEnum& lane_type) {
                    return lane_type.value ==
                               maf_landmark::LaneCenterNodeLaneTypeEnum::LANE_TYPE_EMERGENCY ||
                           lane_type.value ==
                               maf_landmark::LaneCenterNodeLaneTypeEnum::LANE_TYPE_NON_MOTOR;
                }) != lc.lane_types.end()) {
            continue;
        }
        if (!lc.line_points.empty() && !lc.coefficient_bv.empty() &&
            lc.line_points.front().x < x_offset && lc.line_points.back().x >= x_offset) {
            for (size_t i = 0; i + 1 < lc.line_points.size(); i++) {
                if (lc.line_points[i].x < x_offset && lc.line_points[i + 1].x >= x_offset) {
                    auto dy = static_cast<float>(
                        LinearInterpolate(lc.line_points[i], lc.line_points[i + 1], x_offset));
                    if (std::fabs(dy) < ignore_distance_y_m) {
                        result.push_back({lc.index, dy});
                    }
                    break;
                }
            }
        }
    }
    std::sort(result.begin(), result.end(), [](const SortedLcInfo& lhs, const SortedLcInfo& rhs) {
        return std::fabs(lhs.dy) < std::fabs(rhs.dy);
    });
    return result;
}

void UpdateLaneChangeDdldTargetLane(const std::vector<SortedLcInfo> sorted_lc_info,
                                    int8_t direction) {
    const auto exit_lane_range_m = 1.0;
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    auto iter = sorted_lc_info.end();
    switch (lane_change_ddld.phase) {
        case LaneChangeStateDdld::Phase::IN_EGO_LANE:
            iter = std::find_if(
                sorted_lc_info.begin(), sorted_lc_info.end(), [=](const SortedLcInfo& info) {
                    return std::fabs(info.dy) > exit_lane_range_m &&
                           (direction == (int8_t)mff::core::main::LaneChangeDirection::RIGHT ? info.dy < 0 : info.dy > 0);
                });
            if (iter != sorted_lc_info.end() && std::fabs(iter->dy) < 1.5) {
                lane_change_ddld.is_merge = true;
            }
            break;
        case LaneChangeStateDdld::Phase::APPROACHING:
            iter = std::find_if(
                sorted_lc_info.begin(), sorted_lc_info.end(), [=](const SortedLcInfo& info) {
                    return (direction == (int8_t)mff::core::main::LaneChangeDirection::RIGHT ? info.dy < 0 : info.dy > 0);
                });
            break;
        case LaneChangeStateDdld::Phase::IN_TARGET_LANE:
            iter = std::find_if(
                sorted_lc_info.begin(), sorted_lc_info.end(), [=](const SortedLcInfo& info) {
                    return std::fabs(info.dy) < exit_lane_range_m &&
                           (direction == (int8_t)mff::core::main::LaneChangeDirection::RIGHT ? info.dy < 0 : info.dy > 0);
                });
            if (iter == sorted_lc_info.end()) {
                iter = sorted_lc_info.begin();
            }
            break;
        default:
            break;
    }

    if (iter == sorted_lc_info.end()) {
        ResetLaneChangeDdld();
    } else {
        lane_change_ddld.target_lc_index = iter->index;
        lane_change_ddld.lane_change_dy = iter->dy;
    }
}

void ProcessLaneChangeDdld_Output() {
    const auto& visual = MREG_VAL_GET(visualization_output);
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    // 变道目标车道较远时 dy 偏差较大, 不渲染变道目标框
    auto iter = visual.centerline_map.find(lane_change_ddld.target_lc_index);
    if ((iter == visual.centerline_map.end()) || iter->second.line_points.empty() || 
        iter->second.line_points.front().x > 8.0) {
        ResetLaneChangeDdld();
        return;
    }
    

    lane_change_ddld.target_lc_points.clear();
    // 分流变道时, 从 -1.2m 开始绘制
    if (lane_change_ddld.is_merge && iter->second.line_points.front().x < -1.2 &&
        iter->second.line_points.back().x >= -1.2) {
        for (size_t i = 0; i + 1 < iter->second.line_points.size(); i++) {
            // 在 -1.2m 处补一个点
            if (iter->second.line_points[i].x < -1.2 && iter->second.line_points[i + 1].x >= -1.2) {
                lane_change_ddld.target_lc_points.push_back(
                    {-1.2F,
                     static_cast<float>(LinearInterpolate(iter->second.line_points[i],
                                                          iter->second.line_points[i + 1], -1.2))});
                break;
            }
        }
    }
    for (const auto& point : iter->second.line_points) {
        if (lane_change_ddld.is_merge) {
            if (point.x >= -1.2 && point.x <= 110) {
                lane_change_ddld.target_lc_points.push_back(point);
            }
        } else {
            if (point.x >= -20.0 && point.x <= 110) {
                lane_change_ddld.target_lc_points.push_back(point);
            }
        }
    }
    if (lane_change_ddld.target_lc_points.size() < 2) {
        ResetLaneChangeDdld();
        return;
    }


    auto &road_edge_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList;

    if(!lane_change_ddld.target_lc_points.empty()){
        TMAS::msf_define::RoadEdgePointStringType single_target_lane{};

        std::vector<TMAS::msf_define::Point3F> soa_points{};
        soa_points.resize(lane_change_ddld.target_lc_points.size());
        MFF_FOR_START (size_t i = 0; i < lane_change_ddld.target_lc_points.size(); ++i) {
            soa_points[i].x_f = lane_change_ddld.target_lc_points[i].x;
            soa_points[i].y_f = lane_change_ddld.target_lc_points[i].y;
            soa_points[i].z_f = lane_change_ddld.target_lc_points[i].z;
            MFF_FOR_END
        }
        
        single_target_lane.RoadEdgeID = iter->second.track_id.id;
        single_target_lane.RoadEdgeType = 0x21;       // 变道参考线
        single_target_lane.RoadEdgeColor = 0xA;                           // white

        single_target_lane.StartPoint = soa_points[0];
        single_target_lane.EndPoint = soa_points[soa_points.size() - 1];
        single_target_lane.SingleRoadEdgePointString = soa_points;

        road_edge_list.emplace_back(single_target_lane);
        // FeedMFR(target_lane_change_points, target_lane_array);
    }
}


void ProcessLaneChangeDdld_v2(int8_t lcstatus,
                              int8_t condition_detail, int8_t direction) {
    auto lc_status_wait = IsLaneChangeStateWait(lcstatus, condition_detail);
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    if ((!CM(IsCurrentInMpilotActiveState)() && !CM(IsCurrentInUNPActiveState)()) || (lcstatus != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && !lc_status_wait && lcstatus != (uint8_t)MFF_MCORE::LaneChangeStatus::READY)) {
        lane_change_ddld.phase = LaneChangeStateDdld::Phase::NONE;
        lane_change_ddld.is_merge = false;
        ResetLaneChangeDdld();
        return;
    }

    auto sorted_lc_info = GetSortedLcInfo();
    if (sorted_lc_info.empty()) {
        lane_change_ddld.phase = LaneChangeStateDdld::Phase::NONE;
        lane_change_ddld.is_merge = false;
        ResetLaneChangeDdld();
        return;
    }

    UpdateLaneChangeDdldType(lcstatus, lc_status_wait);
    UpdateLaneChangeDdldPhase(sorted_lc_info, direction);
    UpdateLaneChangeDdldTargetLane(sorted_lc_info, direction);

    ProcessLaneChangeDdld_Output();
}

void ProcessLaneChangeDdld(){
    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);

    int8_t lcstatus = info.lane_change_status;
    int8_t direction = info.lane_change_direction;
    auto condition_detail = info.lane_change_condition_detail;
    MFF_LOG_DEBUG("lcstatus %d,direction %d, condition_detail%d",lcstatus,direction,condition_detail);
    ProcessLaneChangeDdld_v2(lcstatus, condition_detail, direction);
}

void LandmarkProcessToRB(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    /* write RoadEdgeList */
    auto &road_edge_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList;
    /* write LanepointList */
     mjson::Json::object &landmarks_info = MREG_VAL_GET(landmarks_info_object);
    road_edge_list.clear();
    landmarks_info.clear();
    mjson::Json::array target_lane_array{};
    mjson::Json::array bus_line_array{};
    mjson::Json::array pending_transfer_area_array{};

    const auto &info = CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info)
                                                       : MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))?
                                                       MREG_VAL_GET(unp_planning_info): MREG_VAL_GET(cp_apa_planning_info);
    UpdateCenterLine(data);
    ProcessLaneChangeDdld();
    /*                                                   
    auto& target_lane_change_points = MREG_VAL_GET(target_lane_change_points);
    target_lane_change_points.clear();
    auto& lane_change_ddld = MREG_VAL_GET(lane_change_state_ddld);
    uint32_t last_current_lane_lc_track_id = lane_change_ddld.current_lane_lc_track_id;
    lane_change_ddld.current_lane_lc_track_id = 0;
    MFF_FOR_START(const auto& lane_center : data->landmarks.lane_centers){
        if(lane_center.lane_types.empty()) continue;
        if ( lane_center.line_points.empty()) {
            MFF_LOG_WARN("[%s] Line points array of lane boundary is empty.", __func__);
            continue;
        }
        if (lane_center.index == 0 && lane_center.coefficient_bv.size() > 0 && !lane_center.is_virtual) {
            lane_change_ddld.current_lane_lc_track_id = lane_center.track_id.id;
        }
        MFF_FOR_END
    }
    // 0:none, 1:in ego lane; 2:in neighbour lane
    switch (lane_change_ddld.lane_change_state) {
        case 0:
            if (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {
                lane_change_ddld.lane_change_state = 1;
            }
            break;
        case 1:
            if (lane_change_ddld.current_lane_lc_track_id != last_current_lane_lc_track_id) {
                lane_change_ddld.lane_change_state = 2;
            } else if (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING &&
                    info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {
                lane_change_ddld.lane_change_state = 0;
            }
            break;
        case 2:
            if (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING &&
                info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {
                lane_change_ddld.lane_change_state = 0;
            }
            break;
        default:
            break;
    }
    //无效值
    lane_change_ddld.target_lc_index = -100;
    if (lane_change_ddld.lane_change_state == 1) {
        if (info.lane_change_direction == (uint8_t)MFF_MCORE::LaneChangeDirection::LEFT) {
            lane_change_ddld.target_lc_index = -1;
        } else if (info.lane_change_direction == (uint8_t)MFF_MCORE::LaneChangeDirection::RIGHT) {
            lane_change_ddld.target_lc_index = 1;
        }
    } else if (lane_change_ddld.lane_change_state == 2)
    {
        lane_change_ddld.target_lc_index = 0;
    }

    MFF_FOR_START(const auto& lane_center : data->landmarks.lane_centers){
        std::vector<TMAS::msf_define::Point3F> target_line_soa_points{};
        std::vector<maf_perception_interface::Point3f> maf_targetlane_points = lane_center.line_points;
        if(info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT){
             if(lane_change_ddld.target_lc_index == lane_center.index ){
                if (lane_center.track_id.count == 0) {
                    target_lane_change_points.insert(target_lane_change_points.begin(), maf_targetlane_points.begin(), maf_targetlane_points.end());
                } else {
                    target_lane_change_points.insert(target_lane_change_points.end(), maf_targetlane_points.begin(), maf_targetlane_points.end());
                }
            } 
            
        }
        MFF_LOG_DEBUG("target_lane_change_points size() %ld,lane_change_status %d,lane_change_direction%d,target_lc_index %d,lane_change_state %d",
        target_lane_change_points.size(),info.lane_change_status,info.lane_change_direction,lane_change_ddld.target_lc_index,lane_change_ddld.lane_change_state);
        MFF_FOR_END
    }



    // process lane chenge ref line
    if(!target_lane_change_points.empty()){
        TMAS::msf_define::RoadEdgePointStringType single_target_lane{};

        std::vector<TMAS::msf_define::Point3F> soa_points{};
        soa_points.resize(target_lane_change_points.size());
        MFF_FOR_START (size_t i = 0; i < target_lane_change_points.size(); ++i) {
            soa_points[i].x_f = target_lane_change_points[i].x;
            soa_points[i].y_f = target_lane_change_points[i].y;
            soa_points[i].z_f = target_lane_change_points[i].z;
            MFF_FOR_END
        }
        
        single_target_lane.RoadEdgeID = data->header.seq * 100 + std::rand() % 99;
        single_target_lane.RoadEdgeType = 0x21;       // 变道参考线
        single_target_lane.RoadEdgeColor = 0xA;                           // white

        single_target_lane.StartPoint = soa_points[0];
        single_target_lane.EndPoint = soa_points[soa_points.size() - 1];
        single_target_lane.SingleRoadEdgePointString = soa_points;

        road_edge_list.emplace_back(single_target_lane);
        // FeedMFR(target_lane_change_points, target_lane_array);
        MFF_LOG_DEBUG("%s single_target_lane front %f, back %f", __FUNCTION__, single_target_lane.StartPoint.x_f, single_target_lane.EndPoint.x_f);
    }
    */
    // landmarks_info["target_lane"] = target_lane_array;
    /*
    // 待转区 公交车道 通过车道线类型发送
    // process bus line & pending transfer area
    MFF_FOR_START (size_t i = 0; i < data->landmarks.lane_centers.size(); ++i) {
        size_t lane_centers_type = data->landmarks.lane_centers[i].lane_types[0].value;
        bool is_bus_line = (lane_centers_type == 6);
        bool is_pending_transfer_area = (lane_centers_type == 34 || lane_centers_type == 35 || lane_centers_type == 71);
        if (!is_bus_line && !is_pending_transfer_area) {
            continue;
        }

        std::vector<maf_perception_interface::Point3f> maf_points = data->landmarks.lane_centers[i].line_points;
        if (maf_points.empty()) {
            MFF_LOG_WARN("[%s] Line points array of bus line or pending transfer area is empty.", __func__);
            continue;
        }

        // filter no roi
        if (!IsROILinePoints(maf_points[0],maf_points[maf_points.size()-1]) && (!IsROILinePoints_Tra(maf_points))) {
            MFF_LOG_DEBUG("[%s-%d] The line points is not ROI, strip it.", __func__, __LINE__);
            continue;
        }

        std::vector<TMAS::msf_define::Point3F> soa_points{};
        soa_points.resize(maf_points.size());
        MFF_FOR_START (size_t i = 0; i < maf_points.size(); ++i) {
            soa_points[i].x_f = maf_points[i].x;
            soa_points[i].y_f = maf_points[i].y;
            soa_points[i].z_f = maf_points[i].z;
        }

        if(soa_points.size() > 100) soa_points.resize(100);

        TMAS::msf_define::RoadEdgePointStringType single_line_info{};
        single_line_info.RoadEdgeID = data->landmarks.lane_boundaries[i].track_id.linked_id * 10000000 + data->landmarks.lane_centers[i].track_id.id * 100 + data->landmarks.lane_centers[i].track_id.count;
        if (is_bus_line) {
            single_line_info.RoadEdgeType = 0xB;
            single_line_info.RoadEdgeColor = 0xB;                          // bus lane
        } else if (is_pending_transfer_area) {
            single_line_info.RoadEdgeType = 0x9;
            single_line_info.RoadEdgeColor = 0xA;                          // left turn waiting area
        }                          // white
        single_line_info.StartPoint = soa_points[0];
        single_line_info.EndPoint = soa_points[soa_points.size() - 1];
        single_line_info.SingleRoadEdgePointString = soa_points;

        road_edge_list.emplace_back(single_line_info);

        // feed data for mfr
        if (is_bus_line) {
            // FeedMFR(maf_points, bus_line_array);
            MFF_LOG_INFO("SendsoaOutput %s bus line  size = %ld", __FUNCTION__, maf_points.size());
        } else {
            // FeedMFR(maf_points, pending_transfer_area_array);
            MFF_LOG_INFO("SendsoaOutput %s pending transfer area size = %ld", __FUNCTION__, maf_points.size());
        }

    }
    MFF_LOG_INFO("SendsoaOutput %s bus line & pending transfer area size = %ld", __FUNCTION__, road_edge_list.size());
    landmarks_info["bus_line"] = bus_line_array;
    landmarks_info["pending_transfer_area"] = pending_transfer_area_array;
    */
    SendUNPRoadBoundaries(data);
    CurrentRoadEdgePointY(data);
    // 将RB按照x坐标从小到大排序
    if(!road_edge_list.empty()){
        std::sort(road_edge_list.begin(), road_edge_list.end(),
            [](TMAS::msf_define::RoadEdgePointStringType a, TMAS::msf_define::RoadEdgePointStringType b){
                return std::abs(a.StartPoint.x_f) < std::abs(b.StartPoint.x_f);
        });
    }
}

static inline void feed_lane_boundry_info(std::vector<std::vector<float>*> &arrays, uint32_t &index_count,
                                          const maf_landmark::LaneBoundaryNode &lane) {
    // feed index and type
    int sign = lane.index >= 0 ? 0 : 1;
    int index_abs = abs(lane.index);
    int combin_info = lane.type.value * 100 + sign * 10 + index_abs;
    arrays[index_count]->at(0) = static_cast<float>(combin_info);

    // feed coefficient_bv
    arrays[index_count]->at(1) = lane.coefficient_bv[0];
    arrays[index_count]->at(2) = lane.coefficient_bv[1];
    arrays[index_count]->at(3) = lane.coefficient_bv[2];
    arrays[index_count]->at(4) = lane.coefficient_bv[3];
    arrays[index_count]->at(5) = lane.coefficient_bv[4];
    MFF_LOG_DEBUG("[%s]: lane.index %d Feed coefficient_bv: %f, %f, %f, %f, %f.", __func__,lane.index,
        arrays[index_count]->at(1), arrays[index_count]->at(2), arrays[index_count]->at(3),
        arrays[index_count]->at(4), arrays[index_count]->at(5));

    // feed line_points
    arrays[index_count]->at(6) = lane.line_points[0].x;
    arrays[index_count]->at(7) = lane.line_points[0].y;
    arrays[index_count]->at(8) = lane.line_points[lane.line_points.size() - 1].x;
    arrays[index_count]->at(9) = lane.line_points[lane.line_points.size() - 1].y;
    MFF_LOG_DEBUG("[%s]: lane.index %d Feed line_points: start{x:%f, y:%f}, end{x:%f, y:%f}", __func__, lane.index,
        arrays[index_count]->at(6), arrays[index_count]->at(7), arrays[index_count]->at(8), arrays[index_count]->at(9));

    index_count++;
}

void SendLaneBoundaryToAdaptor(const std::shared_ptr<maf_landmark::LandmarkNavi> &data) {
    if (data->landmarks.lane_boundaries.empty()) {
        return;
    }

    /* select roi lane and sort by abs of index */
    std::vector<maf_landmark::LaneBoundaryNode> roi_lane_boundaries{};
    MFF_FOR_START (const auto &lane : data->landmarks.lane_boundaries) {
        auto index_abs = abs(lane.index);
        if (index_abs == 1 || index_abs == 2 || index_abs == 3) {
            roi_lane_boundaries.emplace_back(lane);
        }
        MFF_FOR_END
    }
    if (roi_lane_boundaries.empty()) {
        return;
    }
    std::sort(roi_lane_boundaries.begin(), roi_lane_boundaries.end(), [](const maf_landmark::LaneBoundaryNode &a, const maf_landmark::LaneBoundaryNode &b){
        return abs(a.index) < abs(b.index);
    });

    /* define left and right array */
    std::vector<std::vector<float>*> left_arrays{
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_VehSpdArr10_BX_Mps,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_WheStteAglFctArr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_SteAglSpdFctArr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_VehYawAglRateFctArr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_HeadAglFctArr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_PstnFctArr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved1Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved2Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved3Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved4Arr10_Cr_Fct
    };
    // // !!! clear global array, fill them with 0
    MFF_FOR_START (auto &arr : left_arrays) {
        if(arr) {
            arr->clear();
            arr->resize(10);
        }
        MFF_FOR_END
    }

    std::vector<std::vector<float>*> right_arrays{
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved5Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved6Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved7Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved8Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved9Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved10Arr10_Cr_Fct,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved1,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved2,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved3,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToDM.CAL_Reserved4
    };
    // clear global array, fill them with 0
    MFF_FOR_START (auto &arr : right_arrays) {
        if(arr) {
            arr->clear();
            arr->resize(10);
        }
        MFF_FOR_END
    }

    uint32_t left_index_count{0};
    uint32_t right_index_count{0};
    std::vector<maf_landmark::LaneBoundaryNode> extra_left_lane{};
    std::vector<maf_landmark::LaneBoundaryNode> extra_right_lane{};
    std::unordered_map<int32_t, uint32_t> index_num_map{
        {-3, 0}, {-2, 0}, {-1, 0}, {1, 0}, {2, 0}, {3, 0}
    };
    MFF_FOR_START (const auto &lane : roi_lane_boundaries) {
        index_num_map[lane.index]++;

        bool is_left_lane = (lane.index == -1 || lane.index == -2);
        bool is_right_lane = (lane.index == 1 || lane.index == 2);

        bool is_extra_left_lane = (lane.index == -3);
        bool is_extra_right_lane = (lane.index == 3);

        if (is_left_lane && left_index_count < left_arrays.size()) {
            feed_lane_boundry_info(left_arrays, left_index_count, lane);
        } else if (is_right_lane && right_index_count < right_arrays.size()) {
            feed_lane_boundry_info(right_arrays, right_index_count, lane);
        } else if (is_extra_left_lane) {
            extra_left_lane.emplace_back(lane);
        } else if (is_extra_right_lane) {
            extra_right_lane.emplace_back(lane);
        }
        MFF_FOR_END
    }

    // check if overload
    uint8_t left_overload_index{0};
    if (index_num_map[-1] > 10) {
        left_overload_index = -1;
    } else if (index_num_map[-2] > 10) {
        left_overload_index = -2;
    }
    uint8_t right_overload_index{0};
    if (index_num_map[1] > 10) {
        right_overload_index = 1;
    } else if (index_num_map[2] > 10) {
        right_overload_index = 2;
    }
    MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[0] = left_overload_index;
    MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[1] = right_overload_index;

    // feed +-3 lane if conditions satisfied
    if (!extra_left_lane.empty() && left_index_count < left_arrays.size()) {
        MFF_FOR_START (const auto &lane : extra_left_lane) {
            if (left_index_count < left_arrays.size()) { // left_index_count can be changed in feed_lane_boundry_info
                feed_lane_boundry_info(left_arrays, left_index_count, lane);
            }
            MFF_FOR_END
        }
    }
    if (!extra_right_lane.empty() && right_index_count < right_arrays.size()) {
        MFF_FOR_START (const auto &lane : extra_right_lane) {
            if (right_index_count < right_arrays.size()) {
                feed_lane_boundry_info(right_arrays, right_index_count, lane);
            }
            MFF_FOR_END        
            }
    }
}

void ProcessDDLDHQSpeed(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    if(data->attribute_on_path.empty()){
        MREG_VAL_GET(ddld_hq_report).speed_limit = 0;
        MREG_VAL_GET(ddld_hq_report).start_position = 0.0;
    }else{

        auto iter = std::find_if(data->attribute_on_path.rbegin(), data->attribute_on_path.rend(), [](const maf_landmark::AttributeOnPath& path){return path.start_offset < 0.0;});

        if(iter != data->attribute_on_path.rend() && (iter->available & maf_landmark::AttributeOnPath::SPEED_LIMIT_VALID) && (iter->available & maf_landmark::AttributeOnPath::OFFSET_VALID)){
            MREG_VAL_SET(last_hq_speed_stamp_ms, MREG_VAL_GET(current_timestamp_ms));

            MREG_VAL_GET(ddld_hq_report).speed_limit = iter->speed_limit;
            MREG_VAL_GET(ddld_hq_report).start_position = iter->start_offset + cur_odo;

        }
    }
    static int16_t last_hq_speed_limit = 0;
    MFF_LOG_IF(INFO, last_hq_speed_limit != MREG_VAL_GET(ddld_hq_report).speed_limit, "%s, ddld_hq_report speed_limit %d, start_position %f last_hq_speed_stamp_ms %f", __FUNCTION__,
        MREG_VAL_GET(ddld_hq_report).speed_limit, MREG_VAL_GET(ddld_hq_report).start_position, MREG_VAL_GET(last_hq_speed_stamp_ms));
    last_hq_speed_limit = MREG_VAL_GET(ddld_hq_report).speed_limit;
}

void ProcessFollowCPLaneChange(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
     int followcar_left_boundary_idx =-1;
    int followcar_right_boundary_idx =-1;
    if(MREG_VAL_GET(FollowCPReport).is_followcar_exist ){
        MFF_FOR_START (size_t i = 0; i < data->landmarks.lane_boundaries.size(); i++){
            if(data->landmarks.lane_boundaries[i].line_points.size()<3)
                continue;
            float follow_car_posx = MREG_VAL_GET(follow_object).Position.x_f;
            float first_point_x = data->landmarks.lane_boundaries[i].line_points[0].x;
            float last_point_x = data->landmarks.lane_boundaries[i].line_points.back().x;
            if (data->landmarks.lane_boundaries[i].index == -1 &&followcar_left_boundary_idx==-1){
                if(first_point_x<follow_car_posx && last_point_x>follow_car_posx)
                    followcar_left_boundary_idx =i;
            }
            if (data->landmarks.lane_boundaries[i].index == 1&&followcar_right_boundary_idx==-1){
                if(first_point_x<follow_car_posx && last_point_x>follow_car_posx)
                    followcar_right_boundary_idx =i;
            }
            MFF_FOR_END
        }
    }
    MFF_LOG_DEBUG("left laneboundary id is %d, right laneboundary id is %d",followcar_left_boundary_idx,followcar_right_boundary_idx);
    static double set_lanechange_timestamp_ms = 0;
    if(MREG_VAL_GET(FollowCPReport).is_followcar_exist &&followcar_left_boundary_idx != -1&&followcar_right_boundary_idx != -1 && !CM(IsDuringCPLaneChange)()
        && (MREG_VAL_GET(current_timestamp_ms) - set_lanechange_timestamp_ms >= 1 * SEC_TO_MS)){
        auto& left_lane_boundary = data->landmarks.lane_boundaries.at(followcar_left_boundary_idx);
        auto& right_lane_boundary = data->landmarks.lane_boundaries.at(followcar_right_boundary_idx);
        float follow_car_posx = MREG_VAL_GET(follow_object).Position.x_f;
        float follow_car_posy = MREG_VAL_GET(follow_object).Position.y_f;
        //calculate left boundary lateral
        float left_dist =0;
        MFF_FOR_START(size_t pt_id =0 ; pt_id<left_lane_boundary.line_points.size()-1;pt_id++){
            float ptx1= left_lane_boundary.line_points[pt_id].x;
            float ptx2= left_lane_boundary.line_points[pt_id+1].x;
            float pty1= left_lane_boundary.line_points[pt_id].y;
            float pty2= left_lane_boundary.line_points[pt_id+1].y;
            MFF_LOG_DEBUG(" left_lane_boundary idx:%d,ptx1:%f,pty1:%f,follow_car_posx:%f",left_lane_boundary.index,ptx1,pty1,follow_car_posx);
            if(ptx1 <follow_car_posx && ptx2>follow_car_posx ){
                float lane_vec_length = sqrt((ptx2-ptx1)*(ptx2-ptx1)+(pty2-pty1)*(pty2-pty1));
                left_dist = (ptx2-ptx1)*(follow_car_posy-pty1)-(pty2-pty1)*(follow_car_posx-ptx1);
                left_dist /= lane_vec_length>0.001?lane_vec_length:0.001;
                break;
            }
            MFF_FOR_END
        }
        //calculate left boundary lateral
        float right_dist =0;
        MFF_FOR_START(size_t pt_id =0 ; pt_id<right_lane_boundary.line_points.size()-1;pt_id++){
            float ptx1= right_lane_boundary.line_points[pt_id].x;
            float ptx2= right_lane_boundary.line_points[pt_id+1].x;
            float pty1= right_lane_boundary.line_points[pt_id].y;
            float pty2= right_lane_boundary.line_points[pt_id+1].y;
            MFF_LOG_DEBUG("right_lane_boundary idx:%d,ptx1:%f,pty1:%f,follow_car_posx:%f",right_lane_boundary.index,ptx1,pty1,follow_car_posx);
            if(ptx1 <follow_car_posx && ptx2>follow_car_posx ){
                float lane_vec_length = sqrt((ptx2-ptx1)*(ptx2-ptx1)+(pty2-pty1)*(pty2-pty1));
                right_dist = (ptx2-ptx1)*(follow_car_posy-pty1)-(pty2-pty1)*(follow_car_posx-ptx1);
                right_dist /= lane_vec_length>0.001?lane_vec_length:0.001;
                break;
            }
            MFF_FOR_END
        }

        const auto& info = MREG_VAL_GET(cp_apa_planning_info);
        static auto lane_change_status =false;
        //trigger left lanechange
        //MFF_LOG_INFO("left dist is %f, right dist is %f,relative yaw_diff is %f",left_dist,right_dist,MREG_VAL_GET(follow_object).ObjectHeading);
        if(left_dist>1.2 && abs(MREG_VAL_GET(follow_object).ObjectHeading)< 45 && CM(IsCurrentInFollowCPActiveState)() && lane_change_status == false){
            TriggerEvent(MFF_MCORE::EVT_LeftIndicatorLongActivation);
            MFF_LOG_INFO("[FollowCP] Follow Car Left Lanechange triggered...");
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
            set_lanechange_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            lane_change_status = true;
        }
        //trigger right lanechange
        else if(right_dist<-1.2 && abs(MREG_VAL_GET(follow_object).ObjectHeading)<45 && CM(IsCurrentInFollowCPActiveState)()  && lane_change_status == false){
            TriggerEvent(MFF_MCORE::EVT_RightIndicatorLongActivation);
            MFF_LOG_INFO("[FollowCP] Follow Car Right Lanechange triggered...");
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
            set_lanechange_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            lane_change_status = true;
        } else if ((info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE || !CM(IsCurrentInFollowCPActiveState)())){
            lane_change_status =false;
        }
        //else if ((left_dist>1.2 || right_dist<-1.2)&& abs(MREG_VAL_GET(follow_object).ObjectHeading)< 45 && CM(IsCurrentInFollowCPActiveState)() && MREG_VAL_GET(HMI)->vehicle_speed_kph() < 21
        // && (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING)){
        //    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({31, MSG_PRIOR.at(31)});
        //    MFF_LOG_INFO("[FollowCP] low speed not Lanechange");
         //}
    }
}


void ProcessLaneBoundary(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    // get nearest egopose timestamp for the observation time
    uint64_t egopose_timestamp = MFF_MCORE::GetNearestPoseTimestamp(data->meta.sensor_timestamp_us);
    auto& front_bumper = MREG_VALMEM_GET(lane_info, front_bumper);
    front_bumper = GetFrontBumperOffset(egopose_timestamp);
    Point3D front_axle_center = MFF_MCORE::GetFrontAxelCenterOffset(egopose_timestamp);

    //find left lb and right lb
    auto& left_boundary_idx = MREG_VALMEM_GET(lane_info, left_boundary_idx);
    auto& right_boundary_idx = MREG_VALMEM_GET(lane_info, right_boundary_idx);
    left_boundary_idx = -1;
    right_boundary_idx = -1;
    MFF_MCORE::FindLaneBoundaries(data, left_boundary_idx, right_boundary_idx);

    MREG_VALMEM_SET(adas_status, lss_v2.is_crossing_lane, false);

    if ((left_boundary_idx == -1) && (right_boundary_idx == -1)) {
        MFF_MCORE::ResetLaneInfo();
        MREG_VALMEM_SET(lane_info, lane_boundary_missing, true);
        MREG_VALMEM_SET(lane_info, crossing_lane, false);
        MREG_VALMEM_SET(lane_info, is_angle_offset_overlimit, false);
        return;  // Early exit if no boundaries are found
    }

    bool is_crossing_left_lane = false, is_crossing_right_lane = false;
    bool is_lane_boundary_missing_left = true, is_lane_boundary_missing_right = true;

    if (left_boundary_idx != -1) {
        auto& left_lane_boundary = data->landmarks.lane_boundaries.at(static_cast<size_t>(left_boundary_idx));
        MFF_MCORE::ReverseLaneBoundaryPointsIfNeeded(left_lane_boundary);
        MREG_VALMEM_SET(lane_info, left_lane_type, left_lane_boundary.type.value);
        MREG_VALMEM_SET(lane_info, left_lane_color, left_lane_boundary.color.value);
        MREG_VALMEM_SET(lane_info, left_lane_id, left_lane_boundary.track_id.id);
        is_crossing_left_lane = MFF_MCORE::CheckIsCrossingLaneNew(left_lane_boundary, front_axle_center);
        is_lane_boundary_missing_left = MFF_MCORE::CheckIfL2LaneBoundaryMissing(left_lane_boundary, front_bumper);

        CheckNearLaneFlag(LaneBoundaryDirection::LEFT, left_lane_boundary, front_axle_center);
        if(is_crossing_left_lane && left_lane_boundary.type.value <= maf_landmark::LaneBoundaryTypeEnum::LANE_BOUNDARY_TYPE_SOLID){
            MREG_VALMEM_SET(lane_info, crossing_lane_type, static_cast<LaneType>(left_lane_boundary.type.value));
        }else if(is_crossing_left_lane){
            MREG_VALMEM_SET(lane_info, crossing_lane_type, LaneType::LANE_TYPE_DASHED);
        }
        MFF_LOG_DEBUG("ProcessLaneBoundaryFromDDLD crossing left lane %d type = %d crossing_lane_type is %d",(int)is_crossing_left_lane, (int)left_lane_boundary.type.value, (int)MREG_VALMEM_GET(lane_info, crossing_lane_type));

    }

    if (right_boundary_idx != -1) {
        auto& right_lane_boundary = data->landmarks.lane_boundaries.at(static_cast<size_t>(right_boundary_idx));
        MFF_MCORE::ReverseLaneBoundaryPointsIfNeeded(right_lane_boundary);
        MREG_VALMEM_SET(lane_info, right_lane_type, right_lane_boundary.type.value);
        MREG_VALMEM_SET(lane_info, right_lane_color, right_lane_boundary.color.value);
        MREG_VALMEM_SET(lane_info, right_lane_id, right_lane_boundary.track_id.id);
        is_crossing_right_lane = MFF_MCORE::CheckIsCrossingLaneNew(right_lane_boundary, front_axle_center);
        is_lane_boundary_missing_right = MFF_MCORE::CheckIfL2LaneBoundaryMissing(right_lane_boundary, front_bumper);

        CheckNearLaneFlag(LaneBoundaryDirection::RIGHT, right_lane_boundary, front_axle_center);
        if(is_crossing_right_lane && right_lane_boundary.type.value <= maf_landmark::LaneBoundaryTypeEnum::LANE_BOUNDARY_TYPE_SOLID){
            MREG_VALMEM_SET(lane_info, crossing_lane_type, static_cast<LaneType>(right_lane_boundary.type.value));
        }else if(is_crossing_right_lane){
            MREG_VALMEM_SET(lane_info, crossing_lane_type, LaneType::LANE_TYPE_DASHED);
        }
        MFF_LOG_DEBUG("ProcessLaneBoundaryFromDDLD crossing right lane %d type = %d crossing_lane_type is %d",(int)is_crossing_right_lane, (int)right_lane_boundary.type.value, (int)MREG_VALMEM_GET(lane_info, crossing_lane_type));
    }

    //calculate relativ pos of followed car if lane_bound exist
    // if(MREG_VAL_GET(FollowCPReport).is_followcar_exist){
    //     MFF_LOG_INFO("[FollowCP] has follow car, type is %d, Location: x is %f,y is %f, RelativeVelocity: x is %f, y is %f",
    //     MREG_VAL_GET(follow_object).ObjectSubtype,ObjectHeading
    //     MREG_VAL_GET(follow_object).Position.x_f,MREG_VAL_GET(follow_object).Position.y_f,
    //     MREG_VAL_GET(follow_object).RelativeVelocity.x_f,MREG_VAL_GET(follow_object).RelativeVelocity.y_f);
    // }
    //find proper followcar lane boundary
    int followcar_left_boundary_idx =-1;
    int followcar_right_boundary_idx =-1;
    if(MREG_VAL_GET(FollowCPReport).is_followcar_exist ){
        MFF_FOR_START (size_t i = 0; i < data->landmarks.lane_boundaries.size(); i++){
            if(data->landmarks.lane_boundaries[i].line_points.size()<3)
                continue;
            float follow_car_posx = MREG_VAL_GET(follow_object).Position.x_f;
            float first_point_x = data->landmarks.lane_boundaries[i].line_points[0].x;
            float last_point_x = data->landmarks.lane_boundaries[i].line_points.back().x;
            if (data->landmarks.lane_boundaries[i].index == -1 &&followcar_left_boundary_idx==-1){
                if(first_point_x<follow_car_posx && last_point_x>follow_car_posx)
                    followcar_left_boundary_idx =i;
            } 
            if (data->landmarks.lane_boundaries[i].index == 1&&followcar_right_boundary_idx==-1){
                if(first_point_x<follow_car_posx && last_point_x>follow_car_posx)
                    followcar_right_boundary_idx =i;
            } 
            MFF_FOR_END
        }
    }
    MFF_LOG_DEBUG("left laneboundary id is %d, right laneboundary id is %d",followcar_left_boundary_idx,followcar_right_boundary_idx);
    static double set_lanechange_timestamp_ms = 0;
    if(MREG_VAL_GET(FollowCPReport).is_followcar_exist &&followcar_left_boundary_idx != -1&&followcar_right_boundary_idx != -1 && !CM(IsDuringCPLaneChange)()
        && (MREG_VAL_GET(current_timestamp_ms) - set_lanechange_timestamp_ms >= 1 * SEC_TO_MS)){
        auto& left_lane_boundary = data->landmarks.lane_boundaries.at(followcar_left_boundary_idx);
        auto& right_lane_boundary = data->landmarks.lane_boundaries.at(followcar_right_boundary_idx);
        float follow_car_posx = MREG_VAL_GET(follow_object).Position.x_f;
        float follow_car_posy = MREG_VAL_GET(follow_object).Position.y_f;
        //calculate left boundary lateral
        float left_dist =0;
        MFF_FOR_START(size_t pt_id =0 ; pt_id<left_lane_boundary.line_points.size()-1;pt_id++){
            float ptx1= left_lane_boundary.line_points[pt_id].x;
            float ptx2= left_lane_boundary.line_points[pt_id+1].x;
            float pty1= left_lane_boundary.line_points[pt_id].y;
            float pty2= left_lane_boundary.line_points[pt_id+1].y;
            MFF_LOG_DEBUG(" left_lane_boundary idx:%d,ptx1:%f,pty1:%f,follow_car_posx:%f",left_lane_boundary.index,ptx1,pty1,follow_car_posx);
            if(ptx1 <follow_car_posx && ptx2>follow_car_posx ){
                float lane_vec_length = sqrt((ptx2-ptx1)*(ptx2-ptx1)+(pty2-pty1)*(pty2-pty1));
                left_dist = (ptx2-ptx1)*(follow_car_posy-pty1)-(pty2-pty1)*(follow_car_posx-ptx1);
                left_dist /= lane_vec_length>0.001?lane_vec_length:0.001;
                break;
            }
            MFF_FOR_END
        }
        //calculate left boundary lateral
        float right_dist =0;
        MFF_FOR_START(size_t pt_id =0 ; pt_id<right_lane_boundary.line_points.size()-1;pt_id++){
            float ptx1= right_lane_boundary.line_points[pt_id].x;
            float ptx2= right_lane_boundary.line_points[pt_id+1].x;
            float pty1= right_lane_boundary.line_points[pt_id].y;
            float pty2= right_lane_boundary.line_points[pt_id+1].y;
            MFF_LOG_DEBUG("right_lane_boundary idx:%d,ptx1:%f,pty1:%f,follow_car_posx:%f",right_lane_boundary.index,ptx1,pty1,follow_car_posx);
            if(ptx1 <follow_car_posx && ptx2>follow_car_posx ){
                float lane_vec_length = sqrt((ptx2-ptx1)*(ptx2-ptx1)+(pty2-pty1)*(pty2-pty1));
                right_dist = (ptx2-ptx1)*(follow_car_posy-pty1)-(pty2-pty1)*(follow_car_posx-ptx1);
                right_dist /= lane_vec_length>0.001?lane_vec_length:0.001;
                break;
            }
            MFF_FOR_END
        }

        const auto& info = MREG_VAL_GET(cp_apa_planning_info);
        static auto lane_change_status =false;
        //trigger left lanechange
        //MFF_LOG_INFO("left dist is %f, right dist is %f,relative yaw_diff is %f",left_dist,right_dist,MREG_VAL_GET(follow_object).ObjectHeading);
        if(left_dist>1.2 && abs(MREG_VAL_GET(follow_object).ObjectHeading)< 45 && CM(IsCurrentInFollowCPActiveState)() && lane_change_status == false){
            TriggerEvent(MFF_MCORE::EVT_LeftIndicatorLongActivation);
            MFF_LOG_INFO("[FollowCP] Follow Car Left Lanechange triggered...");
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
            set_lanechange_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            lane_change_status = true;
        }
        //trigger right lanechange
        else if(right_dist<-1.2 && abs(MREG_VAL_GET(follow_object).ObjectHeading)<45 && CM(IsCurrentInFollowCPActiveState)()  && lane_change_status == false){
            TriggerEvent(MFF_MCORE::EVT_RightIndicatorLongActivation);
            MFF_LOG_INFO("[FollowCP] Follow Car Right Lanechange triggered...");
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
            set_lanechange_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            lane_change_status = true;
        } else if ((info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE || !CM(IsCurrentInFollowCPActiveState)())){
            lane_change_status =false;
        } 
        //else if ((left_dist>1.2 || right_dist<-1.2)&& abs(MREG_VAL_GET(follow_object).ObjectHeading)< 45 && CM(IsCurrentInFollowCPActiveState)() && MREG_VAL_GET(HMI)->vehicle_speed_kph() < 21 
        // && (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING)){
        //    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({31, MSG_PRIOR.at(31)});
        //    MFF_LOG_INFO("[FollowCP] low speed not Lanechange");
         //}
    }


    if(is_lane_boundary_missing_left || is_lane_boundary_missing_right){
        MREG_VALMEM_SET(lane_info, lane_boundary_missing, true);
    } else {
        MREG_VALMEM_SET(lane_info, lane_boundary_missing, false);
    }

    bool is_crossing = is_crossing_left_lane || is_crossing_right_lane;
    MFF_MCORE::UpdateCrossingLane(is_crossing);

    do {
        if ((left_boundary_idx == -1) || (right_boundary_idx == -1)) {
            MFF_MCORE::ResetLaneInfo();
            break;
        }

        const auto& left_lane = data->landmarks.lane_boundaries.at(static_cast<size_t>(left_boundary_idx));
        const auto& right_lane = data->landmarks.lane_boundaries.at(static_cast<size_t>(right_boundary_idx));

        // Check lane boundary yaw at bumper
        double left_yaw = MFF_MCORE::GetBoundaryYawAtXNew(left_lane, front_bumper.x());
        double right_yaw = MFF_MCORE::GetBoundaryYawAtXNew(right_lane, front_bumper.x());
        MFF_MCORE::CheckBoundaryYawAngle(left_yaw, right_yaw);

        // Calculate lane width at bumper
        double lane_width =
            MFF_MCORE::GetLaneWidthAtXNew(left_lane, right_lane, left_yaw, right_yaw, front_bumper.x());
        MREG_VALMEM_SET(lane_info, lane_width, static_cast<float>(lane_width));
        // CP激活前最大车道宽度要求严格， CP激活后最大车道宽度要求宽松
        const auto& odd_config = CFG_GET(pilot.odd);
        double max_width = CM(IsCurrentInPilotActiveState)()
                            ? odd_config.abnormal_width.max_lane_width_m_after_cp_active
                            : odd_config.abnormal_width.max_lane_width_m_before_cp_active;
        if ((lane_width >= odd_config.abnormal_width.min_lane_width_m) && (lane_width <= max_width)) {
            MREG_VALMEM_SET(lane_info, abnormal_width, false);
            MREG_VALMEM_SET(lane_info, abnormal_width_accumulated_length, 0.0);
        } else if (!MREG_VALMEM_GET(lane_info, abnormal_width)) {
            MREG_VALMEM_SET(lane_info, abnormal_width, true);
            MREG_VALMEM_SET(lane_info, abnormal_width_start_timestamp_ns, data->header.stamp);
            MFF_LOG_INFO("Lane width is too narrow or too broad, the width is %f, at %lu.", lane_width,
                        data->header.stamp);
        }

        // check abnormal lane
        double ttr_x = std::max(
            odd_config.abnormal_lane.min_ttr_point_x_dis,
            odd_config.abnormal_lane.ttr_width_ratio * MREG_VALMEM_GET(pose_info, current_speed));

        float end_x = std::min(left_lane.line_points.back().x, right_lane.line_points.back().x);

        double ttr_left_yaw = MFF_MCORE::GetBoundaryYawAtXNew(left_lane, ttr_x);
        double ttr_right_yaw = MFF_MCORE::GetBoundaryYawAtXNew(right_lane, ttr_x);
        if (ttr_x - end_x <= odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end) {
            double ttr_lane_width =
                GetLaneWidthAtXNew(left_lane, right_lane, ttr_left_yaw, ttr_right_yaw, ttr_x);
            MREG_VALMEM_SET(lane_info, ttr_lane_width, ttr_lane_width);
            MFF_LOG_INFO("CheckEgoLaneStatus: check abnormal lane at ttr: %f.", ttr_lane_width);
            if (ttr_lane_width >= odd_config.abnormal_lane.level_1_min_ttr_width_m) {
                MREG_VALMEM_SET(lane_info, abnormal_lane, false);
                MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
            } else if (!MREG_VALMEM_GET(lane_info, abnormal_lane)) {
                MREG_VALMEM_SET(lane_info, abnormal_lane, true);
                MREG_VALMEM_SET(lane_info, abnormal_lane_start_timestamp_ns, data->header.stamp);
                MFF_LOG_INFO(
                    "Lane width is shrinking ahead, are we on a merging lane? ttr_lane_width:%f at "
                    "%lu.",
                    ttr_lane_width, data->header.stamp);
            }
        } else {
            bool is_left_too_short =
                ttr_x > left_lane.line_points.back().x +
                            odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end;
            bool is_right_too_short =
                ttr_x > right_lane.line_points.back().x +
                            odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end;
            size_t new_left_boundary_idx = left_boundary_idx;
            size_t new_right_boundary_idx = right_boundary_idx;
            for (size_t i = 0; i < data->landmarks.lane_boundaries.size(); i++) {
                auto& lane = data->landmarks.lane_boundaries.at(i);
                if (lane.line_points.size() < 2) {
                    continue;
                }
                MFF_MCORE::ReverseLaneBoundaryPointsIfNeeded(lane);
                if (is_left_too_short && MFF_MCORE::IsPointCloseEnough(lane.line_points.front(), left_lane.line_points.back())) {
                    is_left_too_short =
                        ttr_x > lane.line_points.back().x +
                                    odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end;
                    if (!is_left_too_short) {
                        new_left_boundary_idx = i;
                        ttr_left_yaw = MFF_MCORE::GetBoundaryYawAtXNew(lane, ttr_x);
                    }
                } else if (is_right_too_short &&
                           MFF_MCORE::IsPointCloseEnough(lane.line_points.front(), right_lane.line_points.back())) {
                    is_right_too_short =
                        ttr_x > lane.line_points.back().x +
                                    odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end;
                    if (!is_right_too_short) {
                        new_right_boundary_idx = i;
                        ttr_right_yaw = MFF_MCORE::GetBoundaryYawAtXNew(lane, ttr_x);
                    }
                }
            }
            if (!is_left_too_short && !is_right_too_short) {
                const auto& new_left_lane = data->landmarks.lane_boundaries.at(new_left_boundary_idx);
                const auto& new_right_lane = data->landmarks.lane_boundaries.at(new_right_boundary_idx);
                double ttr_lane_width = MFF_MCORE::GetLaneWidthAtXNew(new_left_lane, new_right_lane,
                                                           ttr_left_yaw, ttr_right_yaw, ttr_x);
                MREG_VALMEM_SET(lane_info, ttr_lane_width, ttr_lane_width);
                MFF_LOG_INFO("CheckEgoLaneStatus: check abnormal lane at ttr: %f.", ttr_lane_width);
                if (ttr_lane_width >= odd_config.abnormal_lane.level_1_min_ttr_width_m) {
                    MREG_VALMEM_SET(lane_info, abnormal_lane, false);
                    MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
                } else if (!MREG_VALMEM_GET(lane_info, abnormal_lane)) {
                    MREG_VALMEM_SET(lane_info, abnormal_lane, true);
                    MREG_VALMEM_SET(lane_info, abnormal_lane_start_timestamp_ns,
                                    data->header.stamp);
                    MFF_LOG_INFO(
                        "Lane width is shrinking ahead, are we on a merging lane? "
                        "ttr_lane_width:%f at "
                        "%lu.",
                        ttr_lane_width, data->header.stamp);
                }
            } else {
                // if detection result is too short, then we skip the check
                MREG_VALMEM_SET(lane_info, abnormal_lane, false);
                MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
                MFF_LOG_INFO(
                    "Lane Boundary is too short(%f), and skip abnormal lane check, at %lu.", end_x,
                    data->header.stamp);
            }
        }
    } while(false);

    return;
}

// DIRECTION: left 0; right 1
void CheckNearLaneFlag(const LaneBoundaryDirection& DIRECTION, const maf_landmark::LaneBoundaryNode& lane,
                         const Point3D& front_axle_center){
    auto& near_lane_flag = MREG_VAL_GET(near_lane_flag);
    auto& near_lane_flag_for_unp_hnp_switch = MREG_VAL_GET(near_lane_flag_for_unp_hnp_switch);
    uint8_t direction = static_cast<uint8_t>(DIRECTION);

    if(near_lane_flag.size() != 2) return;

    static std::vector<uint8_t> near_lane_count{0, 0};

    if (front_axle_center.x() < lane.line_points[0].x || front_axle_center.x() > lane.line_points.back().x) {
        MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"Not reach or pass the lane, will not calculate lane-crossing!");
        near_lane_count.assign(near_lane_count.size(), 0);
        near_lane_flag.assign(near_lane_flag.size(), 0);
        near_lane_flag_for_unp_hnp_switch.assign(near_lane_flag_for_unp_hnp_switch.size(), 0);
        return ;
    }

    const auto& hmo_near_lane_debounce_count = MREG_VAL_GET(mff_config).pilot.odd.hmo_near_lane_debounce_count;
    const auto& hmo_near_lane_threshold_m = MREG_VAL_GET(mff_config).pilot.odd.hmo_near_lane_threshold_m;

    const auto& veh_param = MREG_VAL_GET(vehicle_param);
    float center_to_side = veh_param.vehicle_width / 2;

    bool result = false;
    double y_at_front_axle = GetPolyLaneYCoordinate(lane.coefficient_bv, front_axle_center.x());
    double y_to_front_center = y_at_front_axle - front_axle_center.y();

    if(std::fabs(y_to_front_center) < center_to_side + hmo_near_lane_threshold_m){
        if(near_lane_count[direction] < 10) near_lane_count[direction] ++;
    }else{
        near_lane_count[direction] = 0;
    }
    MFF_LOG_DEBUG("CheckIsCrossingLane DIRECTION %d near_lane_count IS %d, y_to_front_center is %f, center_to_side is %f",direction, near_lane_count[direction], y_to_front_center, center_to_side);
    if(near_lane_count[direction] > hmo_near_lane_debounce_count){
        near_lane_flag[direction] = true;
    }else{
        near_lane_flag[direction] = false;
    }
    if(near_lane_count[direction] > 1){
        near_lane_flag_for_unp_hnp_switch[direction] = true;
    }else{
        near_lane_flag_for_unp_hnp_switch[direction] = false;
    }


}

static inline void feed_road_boundary_info(std::vector<std::vector<float>*> &arrays, uint32_t &count,
                                           const maf_landmark::RoadBoundaryNode &road) {
    // feed type
    arrays.at(count)->push_back(static_cast<float>(road.type.value));//at(0)

    // feed coefficient_bv
    arrays.at(count)->push_back(road.coefficient_bv[0]);//at(1)
    arrays.at(count)->push_back(road.coefficient_bv[1]);//2
    arrays.at(count)->push_back(road.coefficient_bv[2]);//3
    arrays.at(count)->push_back(road.coefficient_bv[3]);//4
    arrays.at(count)->push_back(road.coefficient_bv[4]);//5

    // feed line_points
    arrays.at(count)->push_back(road.line_points[0].x);//6
    arrays.at(count)->push_back(road.line_points[0].y);//7
    arrays.at(count)->push_back(road.line_points[road.line_points.size() - 1].x);//8
    arrays.at(count)->push_back(road.line_points[road.line_points.size() - 1].y);//9

    count++;
}


void SendRoadBoundaryToAdaptor(const std::shared_ptr<maf_landmark::LandmarkNavi> &data) {
    auto road_boundaries = data->landmarks.road_boundaries;
    if (road_boundaries.empty()) {
        return;
    }
    std::vector<std::vector<float>*> left_arrays{
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved1,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved2,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved3,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved4,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved5,
    };

    // !!! clear global array, fill them with 0
    MFF_FOR_START (std::vector<float>* arr : left_arrays) {
        if(arr != nullptr) arr->clear();
        MFF_FOR_END
    }

    std::vector<std::vector<float>*> right_arrays{
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved6,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved7,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved8,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved9,
        &MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved10
    };
    // clear global array, fill them with 0
    MFF_FOR_START (std::vector<float>* arr : right_arrays) {
        if(arr != nullptr) arr->clear();
        MFF_FOR_END
    }

    // erase node from road_boundaries if it's line_points is empty
    road_boundaries.erase(std::remove_if(road_boundaries.begin(), road_boundaries.end(), [](const maf_landmark::RoadBoundaryNode &node) {
        return node.line_points.empty();
    }), road_boundaries.end());

    // if start point's x is bigger than end point's x, swap its
    MFF_FOR_START (unsigned int i = 0; i < road_boundaries.size(); i++) {
        auto &start_point = road_boundaries[i].line_points[0];
        auto &end_point = road_boundaries[i].line_points[road_boundaries[i].line_points.size() - 1];

        if (start_point.x > end_point.x) {
            std::swap(start_point, end_point);
        }
        MFF_FOR_END
    }

    // sort line by x of start point
    std::sort(road_boundaries.begin(), road_boundaries.end(), [](const maf_landmark::RoadBoundaryNode &a, const maf_landmark::RoadBoundaryNode &b){
        return a.line_points[0].x < b.line_points[0].x;
    });

    uint32_t left_count{0};
    uint32_t right_count{0};
    MFF_FOR_START (const auto &road : road_boundaries) {
        bool is_left_road = (road.line_points[0].y > 0.0);
        bool is_right_road = (road.line_points[0].y < 0.0);
        if (is_left_road && left_count < left_arrays.size()) {
            feed_road_boundary_info(left_arrays, left_count, road);
        } else if (is_right_road && right_count < right_arrays.size()) {
            feed_road_boundary_info(right_arrays, right_count, road);
        }
        MFF_FOR_END
    }
}


void ProcessDDLDLandmarkNavi(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    
    auto& guide_action = MREG_VAL_GET(rsinfo_original_guide_action);
    const auto &planning_info = MREG_VAL_GET(unp_planning_info);
    auto& speed_limit_info = MREG_VAL_GET(speed_limit_info_ddld);
    bool is_ego_in_intersection = 0;
    static double in_intersection_start_timestamp;
    float start_offset = 0;
    float end_offset = 0;
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    auto& report = MREG_VAL_GET(ddld_landmark_navi_report);
    const auto& attributes = data->attribute_on_path;
    std::string speed_limit_info_str = "";
    JsonReader reader(data->reserved_info, JsonLib::kYYJson);
    if (reader.HasKey("speed_limit_info")){
        reader.Get<double>("speed_limit_info.distance_to_next_intersection", speed_limit_info.distance_to_next_intersection,10000000.0);
        // ego_in_intersection
        reader.Get<bool>("speed_limit_info.is_ego_in_intersection",is_ego_in_intersection,0);
        if (is_ego_in_intersection == 1){
            in_intersection_start_timestamp = NOW_MS;
            speed_limit_info.is_ego_in_intersection = 1;
        }
        else if (is_ego_in_intersection == 0 && (NOW_MS <= in_intersection_start_timestamp + 1000)){
            MFF_LOG_DEBUG("[DDLDUNP SetSpeed] is_ego_in_intersection debounce 1s");
            speed_limit_info.is_ego_in_intersection = 1;
        }
        else{
            speed_limit_info.is_ego_in_intersection = is_ego_in_intersection;
        }

        // lane count
        static double lane_count_update_timestamp_ms = 0;
        static uint8_t last_lane_count = 0;
        if(speed_limit_info.distance_to_next_intersection < 300.0 || speed_limit_info.is_ego_in_intersection == 1 ||
        ((planning_info.split_merge_type == 1 || planning_info.split_merge_type == 2) && planning_info.split_merge_dist < 200.0)){
            MFF_LOG_DEBUG("[DDLDUNP SetSpeed] Current in Intersection, lane_count is %d,"
            "distance_to_next_intersection is %f,split_merge_dist is %f, is_ego_in_intersection is %d",
            speed_limit_info.lane_count, speed_limit_info.distance_to_next_intersection, planning_info.split_merge_dist, speed_limit_info.is_ego_in_intersection);
        }
        else{
            uint8_t current_lane_count = 0;
            reader.Get<uint8_t>("speed_limit_info.lane_count", current_lane_count, 0);
            if(last_lane_count != current_lane_count){
                lane_count_update_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
                MFF_LOG_INFO("[DDLDUNP SetSpeed] lane_count changed, lane_count is %d.", current_lane_count);
            }
            last_lane_count = current_lane_count;

            if(MREG_VAL_GET(current_timestamp_ms) > lane_count_update_timestamp_ms + 1 * SEC_TO_MS){
                speed_limit_info.lane_count = current_lane_count;
                MFF_LOG_DEBUG("[DDLDUNP SetSpeed] speed limit info lane_count updated, lane_count is %d.", current_lane_count);
            }
        }


    }

    // original guide action
    std::vector<JsonReader> guide_action_info;
    if (reader.HasKey("original_guide_action")){
        reader.Get<std::vector<JsonReader>>("original_guide_action", guide_action_info);
        for (const auto &info : guide_action_info) {
            info.Get<uint8_t>("direction", guide_action.direction, 0);
            if(0 != guide_action.direction) {
                info.Get<double>("offset", guide_action.offset, 0.0);
                if(0 < guide_action.offset) {
                    break;
                }
            }
        }
    }

    if(data->maneuvers.intersection_maneuvers.empty()){
        MREG_VAL_GET(intersection_maneuvers_distance_m) = std::numeric_limits<float>::max();
        MREG_VAL_GET(current_intersection_direction) = 0;
    }else{
        float min_intersection_maneuvers_distance = std::numeric_limits<float>::max();
        uint8_t current_intersection_direction = 0;
        MFF_FOR_START(const auto& intersection : data->maneuvers.intersection_maneuvers){
            if(intersection.maneuver_base.start_offset < min_intersection_maneuvers_distance && intersection.maneuver_base.start_offset > 0.0){
                min_intersection_maneuvers_distance = intersection.maneuver_base.start_offset;
                current_intersection_direction = intersection.direction.value;
            }
            MFF_FOR_END
        }
        MREG_VAL_GET(intersection_maneuvers_distance_m) = min_intersection_maneuvers_distance;
        MREG_VAL_GET(current_intersection_direction) = current_intersection_direction;
    }

    if(!data->attribute_on_path.empty()) {
        auto& report = MREG_VAL_GET(ddld_landmark_navi_report);
        JsonReader reader(data->attribute_on_path[0].reserved, JsonLib::kYYJson);
        
        if (reader.HasKey("cruise_speed_source")) {
            reader.Get<int>("cruise_speed_source", report.cruise_speed_source, 0);
        }
        if (reader.HasKey("road_speed_limit_source")) {
            reader.Get<uint8_t>("road_speed_limit_source", report.road_speed_limit, 0);
        }
    }

    if (!CM(IsCurrentInHNPActiveState)()){
        float offset = 1;
        MFF_FOR_START (const auto& attr : attributes) {
            if ((attr.available & maf_landmark::AttributeOnPath::SPEED_LIMIT_VALID) &&
                (attr.available & maf_landmark::AttributeOnPath::OFFSET_VALID)) {
                MFF_LOG_DEBUG("[SetSpeed] Cant DDLD active speed_limit from hdmap landmark navi, speed limit:%f, start_position:%f",attr.speed_limit,attr.start_offset);
                if (attr.start_offset > 0) continue;
                if (offset > 0) {
                    report.start_position = attr.start_offset + cur_odo;
                    report.speed_limit = static_cast<int16_t>(attr.speed_limit);
                    offset = attr.start_offset;
                } else if (attr.start_offset > offset) {
                    report.start_position = attr.start_offset + cur_odo;
                    report.speed_limit = static_cast<int16_t>(attr.speed_limit);
                    offset = attr.start_offset;
                }
                speed_limit_info_str = attr.reserved;
            }
            MFF_FOR_END
        }
    }else{
        float offset = -1;
        MFF_FOR_START (const auto& attr : attributes) {
            if ((attr.available & maf_landmark::AttributeOnPath::SPEED_LIMIT_VALID) &&
                (attr.available & maf_landmark::AttributeOnPath::OFFSET_VALID)) {
                if (attr.start_offset <= 0) continue;
                if (offset < 0) {
                    report.start_position = attr.start_offset + cur_odo;
                    report.speed_limit = static_cast<uint8_t>(attr.speed_limit);
                    offset = attr.start_offset;
                } else if (attr.start_offset < offset) {
                    report.start_position = attr.start_offset + cur_odo;
                    report.speed_limit = static_cast<uint8_t>(attr.speed_limit);
                    offset = attr.start_offset;
                }
            }
            MFF_FOR_END
        }
    }
    // if (offset > 0) {
    //     MFF_LOG_WARN("Fail to get speed limit from ddld landmark navi!");
    //     report.speed_limit = 0;
    //     report.road_speed_limit = 0;
    // } else {
    //     JsonReader reader(speed_limit_info_str, JsonLib::kYYJson);
    //     reader.Get("road_speed_limit", report.road_speed_limit, static_cast<uint8_t>(0));
        // reader.Get("road_class", report.road_class, static_cast<uint8_t>(0));
        // reader.Get("formway", report.formway, static_cast<uint8_t>(0));
    // }

    // update hdmap speed for slif
    if ((MREG_VALMEM_GET(np_mode_switch_info, current_hnp_mode) == NPRunningMode::DDLD) &&
        (report.speed_limit > 0)) {
        MFF_MCORE::UpdateHdmapSpeedForSlif(report.speed_limit);
    }

    // get ramp info
    bool in_ramp = false;
    const auto& ramp_maneuvers = data->maneuvers.ramp_maneuvers;
    MFF_FOR_START (const auto& maneuver : ramp_maneuvers) {
        if (maneuver.maneuver_base.type.value == maf_landmark::ManeuverType::MANEUVER_RAMP &&
            maneuver.maneuver_base.start_offset <= 0 && maneuver.maneuver_base.end_offset >= 0) {
            in_ramp = true;
            end_offset = maneuver.maneuver_base.end_offset;
            start_offset = maneuver.maneuver_base.start_offset;
            break;
        }
        if(maneuver.maneuver_base.type.value == maf_landmark::ManeuverType::MANEUVER_RAMP &&
            maneuver.maneuver_base.start_offset >= 0 && maneuver.maneuver_base.end_offset >= 0 && CM(IsCurrentInHNPActiveState)()){
            end_offset = maneuver.maneuver_base.end_offset;
            start_offset = maneuver.maneuver_base.start_offset;
            break;
        }
        MFF_FOR_END
    }
    report.is_in_ramp = in_ramp;

    if (CM(IsImperialUnitUsed)() && CM(IsCurrentInHNPActiveState)()) {
        report.speed_limit = static_cast<int16_t>(CONVERT_MPH_TO_KMPH(report.speed_limit));
    }

    if(CM(IsCurrentInHNPActiveState)() && start_offset != 0 && end_offset != 0){
        if (start_offset < (report.start_position - cur_odo + 5.00) && end_offset > (report.start_position - cur_odo + 5.00) && start_offset >=0 && end_offset >= 0)
        {
            report.is_in_ramp = true;
        }
        if (end_offset < (report.start_position - cur_odo + 5.00) && start_offset <=0 && end_offset >= 0)
        {
            report.is_in_ramp = false;
        }
    }
    MFF_LOG_DEBUG("[SetSpeed] processed from ddld landmark navi,regula speed:%d, start_position:%f",report.speed_limit,report.start_position - cur_odo);

    auto& info = MREG_VAL_GET(intersection_info);
    info.intersection_length = std::numeric_limits<double>::max();
    info.distance_to_next_intersection = std::numeric_limits<double>::max();
    info.distance_to_last_intersection = std::numeric_limits<double>::max();
    const auto& intersection_maneuvers = data->maneuvers.intersection_maneuvers;
    for (const auto& intersection : intersection_maneuvers) {
        auto& maneuver_base = intersection.maneuver_base;
        if (maneuver_base.type.value != static_cast<uint8_t>(maf_landmark::ManeuverType::MANEUVER_INTERSECTION)) continue;

        if (maneuver_base.end_offset > 0 &&
            maneuver_base.start_offset < info.distance_to_next_intersection) {
            info.distance_to_next_intersection = maneuver_base.start_offset;
            info.intersection_length = maneuver_base.end_offset - maneuver_base.start_offset;
        }

        if (maneuver_base.end_offset < 0 &&
            std::fabs(maneuver_base.end_offset) < info.distance_to_last_intersection) {
            info.distance_to_last_intersection = std::fabs(maneuver_base.end_offset);
        }
    }

    MFF_LOG_DEBUG("%s: distance_to_next_intersection: (%f), distance_to_last_intersection:(%f)",
                    __FUNCTION__, info.distance_to_next_intersection, info.distance_to_last_intersection);

}

void ProcessDDLDLandmark(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MFF_MCORE::ProcessDDLDLandmark(data);

    ProcessDataForStartStopReminder(data);

    ProcessDDLDHQSpeed(data);

    if((data->landmarks.available &
         maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_LANE_BOUNDARY) ==
        maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_LANE_BOUNDARY) {
        MFF_LOG_DEBUG("process ddld lb available, %s", __FUNCTION__);
        SendLaneBoundaryToAdaptor(data);
    }

    if ((data->landmarks.available &
         maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_ROAD_BOUNDARY) ==
        maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_ROAD_BOUNDARY) {
        ProcessLaneBoundary(data);
        SendRoadBoundaryToAdaptor(data);
    }

    if((data->landmarks.available &
         maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_LANE_BOUNDARY) ==
        maf_landmark::LandmarkNodes::AVAILABLE_LANDMARK_NODE_LANE_BOUNDARY) {
        ProcessFollowCPLaneChange(data);
    }
}

void ProcessDDLDLandmarkVIS(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }

    // 斑马线数据处理
    LandmarkCrossWalkProcess(data, false);

    //车道箭头
    LandmarkRoadMarkProcess(data, true);
    FillHMIDDLDLane(data);
    LandmarkProcessToRB(data);
    UpdateCenterLine(data);
    ProcessLaneChangeDdld();
    if(CM(IsCurrentInUNPActiveState)()){
        FillHMIDDLDLaneCenter(data);
    }

    //停止线数据处理
    LandmarkStopLineProcess(data);
}



void FillHMIDDLDLane(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    MREG_VAL_SET(last_ld_topic_stamp_ms, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_SET(ld_timeout, false);
    auto &lane_point_list = MREG_VAL_GET(lane_boundary_arrary).LanepointList;
    const auto& ldw = MREG_VAL_GET(adas_status).ldwp.ldw_planning_status;
    const auto& ldp = MREG_VAL_GET(adas_status).ldwp.ldp_planning_status;
    const auto& L_ldp = MREG_VAL_GET(MFF_RTE_LdpMonitorToMFF);
    if(CM(IsVehicleStationary)() && !lane_point_list.empty()){
        return;
    }
    lane_point_list.clear();

    // process lane boundaries
    MFF_FOR_START (size_t i = 0; i < data->landmarks.lane_boundaries.size(); ++i) {
        const auto &lane_boundary_available = data->landmarks.lane_boundaries[i].available;
        if(!((lane_boundary_available & maf_landmark::LaneBoundaryNode::LINE_POINTS_VALID) &&
            (lane_boundary_available & maf_landmark::LaneBoundaryNode::COLOR_VALID) &&
            (lane_boundary_available & maf_landmark::LaneBoundaryNode::TYPE_VALID)) ||
            (lane_boundary_available & 0x8000)){
                continue;
        }
        std::vector<maf_perception_interface::Point3f> maf_points = data->landmarks.lane_boundaries[i].line_points;
        if (maf_points.empty()) {
            MFF_LOG_WARN("[%s] Line points array of lane boundary is empty.", __func__);
            continue;
        }
        // filter no roi
        if ((!IsROILinePoints(maf_points[0],maf_points[maf_points.size()-1])) && (!IsROILinePoints_Tra(maf_points)) ) {
            MFF_LOG_DEBUG("[%s-%d] The line points is not ROI, strip it.", __func__, __LINE__);
            continue;
        }

        std::vector<TMAS::msf_define::Point3F> soa_points{};
        soa_points.resize(maf_points.size());
        MFF_FOR_START (size_t i = 0; i < maf_points.size(); ++i) {
            soa_points[i].x_f = maf_points[i].x;
            soa_points[i].y_f = maf_points[i].y;
            soa_points[i].z_f = maf_points[i].z;
            MFF_FOR_END
        }
    
        u_int8_t color_temp = 0;
        switch (data->landmarks.lane_boundaries[i].color.value)
        {
        case maf_landmark::LaneBoundaryColorEnum::LANE_BOUNDARY_COLOR_WHITE :
            color_temp = 0x1;
            break;
        case maf_landmark::LaneBoundaryColorEnum::LANE_BOUNDARY_COLOR_YELLOW :
            color_temp = 0x2;
            break;
        case maf_landmark::LaneBoundaryColorEnum::LANE_BOUNDARY_COLOR_ORANGE :
            color_temp = 0x3;
            break;
        default:
            color_temp = 0x1;
            break;
        }
        TMAS::msf_define::LanePointStringType single_line_info{};
        single_line_info.LaneColor = color_temp;  // white
        single_line_info.LaneID = TrackIdToHMIId(data->landmarks.lane_boundaries[i].track_id);
        single_line_info.LaneType = (data->landmarks.lane_boundaries[i].type.value == maf_landmark::LaneBoundaryTypeEnum::LANE_BOUNDARY_TYPE_SOLID) ? 0xF : 0x10;       // solid line
        single_line_info.LaneLocation = data->landmarks.lane_boundaries[i].index;
            if (data->landmarks.lane_boundaries[i].index == 1 || data->landmarks.lane_boundaries[i].index == -1) {
                if (CM(IsCurrentInACCActiveState)()) {
                single_line_info.LaneOrient = 0x3;
                } else if (CM(IsCurrentInPilotActiveState)()) {
                    single_line_info.LaneOrient = 0x4; 
                } else if (CM(IsCurrentInNPActiveState)()) {
                    single_line_info.LaneOrient = 0x5;
                } else if(CM(IsCurrentInManualDriveState)()){
                    single_line_info.LaneOrient = 0x1;
                }
            if (L_ldp->Reserved_19 > 0) {
                    // Reserved_19 : LDW_LDP_Enbl
                    MFF_LOG_DEBUG("L LDP active !!! LDW_LDP_Enbl:%f .", L_ldp->Reserved_19);
                    uint8_t ldp_reserved19 = uint8_t(L_ldp->Reserved_19);
                    MFF_LOG_DEBUG("L_ldp->Reserved_19:%d.", ldp_reserved19);
            if (ldp_reserved19 == 8 && data->landmarks.lane_boundaries[i].index == -1) {
                single_line_info.LaneOrient = 0x6;
            } else if (ldp_reserved19 == 16 && data->landmarks.lane_boundaries[i].index == 1) {
                single_line_info.LaneOrient = 0x6;
            }
            if (ldp_reserved19 == 2 && data->landmarks.lane_boundaries[i].index == -1) {
                single_line_info.LaneOrient = 0x2;
            } else if (ldp_reserved19 == 4 && data->landmarks.lane_boundaries[i].index == 1) {
                single_line_info.LaneOrient = 0x2;
            }

            //elk
            if (ldp_reserved19 == 32 && data->landmarks.lane_boundaries[i].index == -1) {
                single_line_info.LaneOrient = 0x7;
            } else if (ldp_reserved19 == 64 && data->landmarks.lane_boundaries[i].index == 1) {
                single_line_info.LaneOrient = 0x7;
            }

            } else {
                if (ldp == 1 && data->landmarks.lane_boundaries[i].index == -1) {
                    single_line_info.LaneOrient = 0x6;
                } else if (ldp == 2 && data->landmarks.lane_boundaries[i].index == 1) {
                    single_line_info.LaneOrient = 0x6;
                }
                if (ldw == 1 && data->landmarks.lane_boundaries[i].index == -1) {
                    single_line_info.LaneOrient = 0x2;
                } else if (ldw == 2 && data->landmarks.lane_boundaries[i].index == 1) {
                single_line_info.LaneOrient = 0x2;
                }
            }
        } 
        
        single_line_info.LaneStartPoint =  soa_points[0];
        single_line_info.LaneStopPoint = soa_points[soa_points.size() - 1];
        single_line_info.LanePointString = soa_points;
        lane_point_list.emplace_back(single_line_info);
        //MFF_LOG_INFO("single_line_info.LaneColor %d, LaneOrient %d",single_line_info.LaneColor,single_line_info.LaneOrient);
         //MFF_LOG_INFO("0522_ddld  size %ld lane color %d  start_point x %f  y: %f z:%f end_point x: %f  y:%f  z: %f",lane_point_list.size(),single_line_info.LaneColor,soa_points[0].x_f,soa_points[0].y_f,soa_points[0].z_f,soa_points[soa_points.size() - 1].x_f,soa_points[soa_points.size() - 1].y_f,soa_points[soa_points.size() - 1].z_f);
        // FeedMFR(maf_points, lane_boundaries_array);
        //MFF_LOG_INFO("0522_ddld location %d  LaneOrient%d , LaneType %d ",single_line_info.LaneLocation,single_line_info.LaneOrient,single_line_info.LaneType);
        MFF_FOR_END
    }
}

void FillHMIDDLDLaneCenter(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    auto &lane_point_list = MREG_VAL_GET(lane_center_arrary).LanepointList;
    if(CM(IsVehicleStationary)() && !MREG_VAL_GET(lane_center_arrary).LanepointList.empty()){
        return;
    }

    MFF_FOR_START(const auto& lane_center : data->landmarks.lane_centers){
        // Output wait turn area and bus line
        if(lane_center.lane_types.empty()) continue;
        size_t lane_centers_type = lane_center.lane_types[0].value;
        bool is_bus_line = false;
        bool is_pending_transfer_area = (lane_center.lane_types[0].value == maf_landmark::LaneCenterNodeLaneTypeEnum::LANE_TYPE_LEFT_TURN_WAITING_AREA);
        if (!is_bus_line && !is_pending_transfer_area) {
            continue;
        }
        std::vector<maf_perception_interface::Point3f> maf_points = lane_center.line_points;
        if (maf_points.empty()) {
            MFF_LOG_WARN("[%s] Line points array of lane boundary is empty.", __func__);
            continue;
        }
        // filter no roi
        if ((!IsROILinePoints(maf_points[0],maf_points[maf_points.size()-1])) && (!IsROILinePoints_Tra(maf_points)) ) {
            MFF_LOG_DEBUG("[%s-%d] The line points is not ROI, strip it.", __func__, __LINE__);
            continue;
        }

        std::vector<TMAS::msf_define::Point3F> soa_points{};
        soa_points.resize(maf_points.size());
        MFF_FOR_START (size_t i = 0; i < maf_points.size(); ++i) {
            soa_points[i].x_f = maf_points[i].x;
            soa_points[i].y_f = maf_points[i].y;
            soa_points[i].z_f = maf_points[i].z;
            MFF_FOR_END
        }

        
        TMAS::msf_define::LanePointStringType single_line_info{};
        
        single_line_info.LaneID = lane_center.track_id.linked_id * 10000000 + lane_center.track_id.id * 100 + lane_center.track_id.count;
        single_line_info.LaneType = 0x6;       // 左待转区
        single_line_info.LaneColor = 0x1;                           // white
        single_line_info.LaneStartPoint = soa_points[0];
        single_line_info.LaneStopPoint = soa_points[soa_points.size() - 1];
        single_line_info.LanePointString = soa_points;
        lane_point_list.emplace_back(single_line_info);
        MFF_LOG_DEBUG("SendSOAOutput, %s id %ld Start_x %f, End_x %f size %ld", (is_pending_transfer_area ? "Turn_left_wait_area" : "Bus_lane"), single_line_info.LaneID, single_line_info.LaneStartPoint.x_f, single_line_info.LaneStopPoint.x_f, single_line_info.LanePointString.size());
        MFF_FOR_END
    }
}

void ProcessDataForStartStopReminder(const std::shared_ptr<maf_landmark::LandmarkNavi>& data){
    //红绿灯起停，停止线判断
    float min_distance = 1000.0;
    MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id) = maf_landmark::TrackId{};
    MFF_FOR_START (const auto& stop_line: data->landmarks.stop_lines){
        if(stop_line.available & maf_landmark::StopLineNode::LINE_POINTS_VALID && stop_line.line_points.size() > 0){
            float start_point_y = stop_line.line_points.front().y;
            float end_point_y = stop_line.line_points.back().y;
            float stop_line_center_x = (stop_line.line_points.front().x + stop_line.line_points.back().x) / 2;
            if((start_point_y > 0 && end_point_y < 0) ||
                (start_point_y < 0 && end_point_y > 0)){
                    if((stop_line_center_x > -2.0) &&
                       (stop_line_center_x < min_distance)){
                        min_distance = stop_line_center_x;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).is_visible = stop_line.track_id.is_visible;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).count = stop_line.track_id.count;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).id = stop_line.track_id.id;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).linked_id = stop_line.track_id.linked_id;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).map_id = stop_line.track_id.map_id;
                        MREG_VALMEM_GET(start_stop_reminder_report, stop_line_id).area_id = stop_line.track_id.area_id;
                    }
            }
        }
        MFF_FOR_END
    }
    MREG_VALMEM_SET(start_stop_reminder_report, distance_to_stop_line, min_distance);
    if((min_distance < -1.0) || (min_distance > 100.0)){
        MREG_VALMEM_GET(start_msg_info, get_current_direction_from_roadmark) = false;
    }
}


void ProcessHDMAPLandmarkNavi(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {

    MFF_MCORE::ProcessHDMAPLandmarkNavi(data);
    const auto& config = MREG_VAL_GET(mff_config);
    if(!config.pilot.odd.need_hack_unp_landmark_navi && !CM(IsCurrentInUNPActiveState)()) return;


    // LandmarkLaneCenterProcess(data);
    // LandmarkCrossWalkProcess(data, false);
    // LandmarkRoadMarkProcess(data, false);
    // LandmarkStopLineProcess(data);



    // const auto& info = MREG_VAL_GET(unp_planning_info);
    // for(const auto& relation: data->landmark_relations.relations){
    //     if(relation.type.value == maf_landmark::LandmarkPerceptionRelationType::RELATION_TYPE_ROAD_MARK_LANE_CENTER_BINDING
    //     && IsEqualTrackId(info.intersection_info_target_lane_track_id, relation.end_node.track_id)){
    //         MREG_VAL_SET(target_roadmark_arrow, relation.start_node.track_id);
    //     }
    // }

    // LandmarkProcessToRB(data);

}


void ProcessHDMAPLandmarkNaviParking(const std::shared_ptr<maf_landmark::LandmarkNavi>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("%s,data is nullptr",__FUNCTION__);
        return;
    }
    bool update_target_park = false, update_endpoint_of_map = false,update_allow_turn = false;
    MFF_FOR_START (auto& it :  data->maneuvers.destination_maneuver){
        if(7 == it.maneuver_base.type.value){
            MREG_VALMEM_GET(lpnp_report, distance_to_target_park) = it.maneuver_base.start_offset;
            update_target_park = true;
        }else if(35 == it.maneuver_base.type.value){
            MREG_VALMEM_GET(lpnp_report, distance_to_endpoint_of_map) = it.maneuver_base.start_offset;
            update_endpoint_of_map = true;
        }else if(31 == it.maneuver_base.type.value){
            if(it.maneuver_base.start_offset >0 && it.maneuver_base.start_offset < 3){
                MREG_VALMEM_GET(lpnp_report, allow_turn) = true;
                update_allow_turn = true;
            }
        }
    MFF_FOR_END
    }

    if(!update_target_park){
        MREG_VALMEM_GET(lpnp_report, distance_to_target_park) = 0;
    }
    if(!update_endpoint_of_map){
        MREG_VALMEM_GET(lpnp_report, distance_to_endpoint_of_map) = 0;
    }
    if(!update_allow_turn){
        MREG_VALMEM_GET(lpnp_report, allow_turn) = false;
    }

}

void ProcessLidarNotification(const std::shared_ptr<msf_lidar::LidarNotificationAck>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (MREG_VAL_GET(MSF_LidarStatusReport)->status.size() != 2) {
        MFF_LOG_ERROR("MREG_VAL_GET(MSF_LidarStatusReport)->status.size is %ld\n",
                      MREG_VAL_GET(MSF_LidarStatusReport)->status.size());
        return;
    }
    auto& lidarnotificationack = MREG_VAL_GET(MSF_LidarNotificationAck);
    lidarnotificationack->id = data->id;
    lidarnotificationack->value = data->value;
    MFF_LOG_INFO("ProcessLidarNotification before enter if !!!!\n");
    if (data->value == 2 || data->value == 3) {
        printf("enter if : norification!!!!\n");
        lidarnotificationack->ack = 1;

        // write perssient log
        std::fstream persistent_log_;
        auto& log_file = CFG_GET( calib.persistent_log);
        if (!MREG_VAL_GET(lidarackflag) && !persistent_log_.is_open() && !log_file.empty()) {
            MFF_LOG_INFO("Write persistent change lidar log to file(%s).", log_file.data());
            persistent_log_.open(log_file, std::ios::out | std::ios::app);
            if (persistent_log_.is_open() && persistent_log_.good()) {
                MFF_LOG_INFO("Persistent log file opened OK.");

                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - detected HW exchange for lidar("
                                << data->id.value << ") and ack value is ("
                                << data->value << "). "
                                << std::endl;
                // though std::endl will flush the cache, but still we call the flush to assure
                // result
                persistent_log_.flush();
                persistent_log_.sync();
            } else {
                MFF_LOG_INFO("Persistent log file opened not OK.");
            }
        }

        // // close lidar content
        // // set icm signal
        // auto& lidarctrl_info = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).lidarctrl_info;
        // auto& lidarsts =
        //     (data->id.value == msf_lidar::LidarID::Middle_Left
        //          ? lidarctrl_info.LLidarSts
        //          : lidarctrl_info.RLidarSts);
        // lidarsts = 0x3;
        // printf("set icm signal!!!!lidarsts = %d\n", lidarsts);

        SetDMLidarStatus();
        printf("SetDMLidarStatus end!!!\n");
        auto& did_msg_lidar = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
        SetDIDLidarStatus(
            did_msg_lidar.Lida_EOL_calibration_status_0xb007,
            data->id.value == msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right
                ? UINT8_MAX
            : data->id.value == msf_lidar::LidarID::Middle_Left ? 1
                                                                : 2,
            0x1);
        printf("SetDIDLidarStatus end!!!\n");

        AckToLidarNotification();

        // 单次上电周期永久日志只记录一次
        MREG_VAL_SET(lidarackflag, true);
    }
}

void ProcessBodyReport(const std::shared_ptr<maf_endpoint::BodyReport>& data) {
    auto& info = MREG_VAL_GET(body_report);
    if (data->wiper_report.available & maf_endpoint::WiperReport::WIPER_REPORT_DATA) {
        info.wiper_report_timestamp_ns = data->header.stamp;
        info.front_wiper_state = data->wiper_report.wiper_report_data.front_wiper_state.value;
    }
    MFF_MCORE::ProcessBodyReport(data);
}

void ProcessChassisReport(const std::shared_ptr<maf_endpoint::ChassisReport>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->header.stamp > 300000000) return;
    MFF_MCORE::ProcessChassisReport(data);
    const auto& config = CFG_GET(pilot.over_speed);
    static uint8_t last_gear = 0;
    if (data->brake_info_report.available & maf_endpoint::BrakeInfoReport::BRAKE_INFO_REPORT_DATA) {
        static float last_accleration_on_wheel = 0;
        if ((MREG_VAL_GET(overspeedFlag) & 0x01) == 0x01 &&
            (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd -
                 MREG_VAL_GET(target_speed_last) >
             config.max_speed_difference_limit) &&
            (MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel() > config.max_accleration_limit) &&
            (MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel() - last_accleration_on_wheel >
             config.max_accleration_difference_limit)) {
            if (MREG_VAL_GET(accelation_over_limit_timestamp_us) == 0) {
                MREG_VAL_SET(accelation_over_limit_timestamp_us, NOW_US);
                MFF_LOG_DEBUG(
                    "[OverSpeed], overaccleration!!!current_accleration:%f, last_accleration:%f, "
                    "currenttime:%lu.",
                    MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel(), last_accleration_on_wheel,
                    MREG_VAL_GET(accelation_over_limit_timestamp_us));
            }
            if (NOW_US > MREG_VAL_GET(accelation_over_limit_timestamp_us) +
                             config.max_accleration_time_limit * SEC_TO_US) {
                MREG_VAL_GET(overspeedFlag) |= 0x8;
                MFF_LOG_DEBUG("[OverSpeed], overaccleration!!! over 1s.Flag:%d.",
                              MREG_VAL_GET(overspeedFlag));
            }
        } else {
            MREG_VAL_SET(accelation_over_limit_timestamp_us, 0);
            MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 3);
            MFF_LOG_DEBUG(
                "[OverSpeed], notoveraccleration!!!current_acceleration:%f,last_accleration:%f, "
                "currenttime:%lu.",
                MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel(), last_accleration_on_wheel,
                MREG_VAL_GET(accelation_over_limit_timestamp_us));
        }
        last_accleration_on_wheel = MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel();
    }

    if (data->throttle_info_report.available &
        maf_endpoint::ThrottleInfoReport::THROTTLE_INFO_REPORT_DATA) {
        static float last_throttle_output_torque = 0;
        if ((MREG_VAL_GET(overspeedFlag) & 0x01) == 0x01 &&
            (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd -
                 MREG_VAL_GET(target_speed_last) >
             config.max_speed_difference_limit) &&
            (MREG_VAL_GET(chassis_report_widget)->GetThrottleOutputTorque() > config.max_throttle_torque_limit) &&
            (MREG_VAL_GET(chassis_report_widget)->GetThrottleOutputTorque() - last_throttle_output_torque >
             config.max_torque_difference_limit)) {
            if (MREG_VAL_GET(throttle_torque_over_limit_timestamp_us) == 0) {
                MREG_VAL_SET(throttle_torque_over_limit_timestamp_us, NOW_US);
                MFF_LOG_DEBUG(
                    "[OverSpeed], overtorque!!!current_torque:%f, last_torque:%f, currenttime:%lu.",
                    MREG_VAL_GET(chassis_report_widget)->GetThrottleOutputTorque(), last_throttle_output_torque,
                    MREG_VAL_GET(throttle_torque_over_limit_timestamp_us));
            }
            if (NOW_US > MREG_VAL_GET(throttle_torque_over_limit_timestamp_us) +
                             config.max_throttle_torque_time_limit_us * SEC_TO_US) {
                MREG_VAL_GET(overspeedFlag) |= 0x4;
                MFF_LOG_DEBUG("[OverSpeed], overtorque!!! over 1s.Flag:%d.",
                              MREG_VAL_GET(overspeedFlag));
            }
        } else {
            MREG_VAL_SET(throttle_torque_over_limit_timestamp_us, 0);
            MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 2);
            MFF_LOG_DEBUG(
                "[OverSpeed], notovertorque!!!current_torque:%f, last_torque:%f, currenttime:%lu.",
                MREG_VAL_GET(chassis_report_widget)->GetThrottleOutputTorque(), last_throttle_output_torque,
                MREG_VAL_GET(throttle_torque_over_limit_timestamp_us));
        }
        last_throttle_output_torque = MREG_VAL_GET(chassis_report_widget)->GetThrottleOutputTorque();
        if (MREG_VAL_GET(chassis_report_widget)->GetThrottlePedalInput() <=
            CFG_GET(pilot.odd.throttle_override.max_pedal_input_percent)) {
            MREG_VAL_GET(throttle_pedal_override_started_sec) = NOW_S;
        }
        // if not in active state, ignoring the stationary status and keep updating the time
        if (!MREG_VAL_GET(chassis_report_widget)->GetIsStationary() || !CM(IsCurrentInActiveState)())
            MREG_VAL_GET(stationary_started_sec) = NOW_S;
    } else {
        MREG_VAL_SET(throttle_torque_over_limit_timestamp_us, 0);
        MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 2);
    }
    if (MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() != maf_endpoint::Gear::DRIVE) {
        MREG_VAL_SET(gear_d_start_odometry, MREG_VAL_GET(pose_info).current_odometry);
        MREG_VALMEM_GET(epa_info, epa_gear_drive_applied_timestamp_ns) = NOW_NS;
    }
    if (data->gear_report.available & maf_endpoint::GearReport::GEAR_REPORT_DATA) {
        if(MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() == maf_endpoint::Gear::REVERSE && last_gear != maf_endpoint::Gear::REVERSE){
            MFF_LOG_INFO("Gear switched to R!");
            // R档进泊车开关
            if(CM(IsSuggestedSlotExist)() && ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[6] & (0x3 << 8)) == (1 << 8)) &&
                ((MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x08) || (MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x0B) || (MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x02) ||
                (MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x07) || (MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x04))){
                MFF_LOG_INFO("[MFF] => SilentToSearchingin triggered ..\n");
                TriggerEvent("SilentToSearchingin");
            }
        }
        if(CM(IsSwitchedToGearDrive)() && CM(IsNeedToSendStartMsg)()){
            MREG_VALMEM_GET(start_msg_info, gear_switched) = true;
            MFF_LOG_INFO("Gear switched when start reminder conditions satisfied.");
        }
        MREG_VALMEM_GET(start_msg_info, pre_gear) = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
        last_gear = MREG_VAL_GET(chassis_report_widget)->GetCurrentGear();
    }

    if (!MREG_VALMEM_GET(start_msg_info, pre_stationary) && CM(IsVehicleStationary)()){
        MREG_VALMEM_GET(start_msg_info, leading_object_id) = MREG_VALMEM_GET(cp_apa_planning_info, leading_object_id);
        MFF_LOG_INFO("Get leading_object_id (%d) when vehicle turns stationary.", MREG_VALMEM_GET(start_msg_info, leading_object_id));
    }
    MREG_VALMEM_GET(start_msg_info, pre_stationary) =  static_cast<bool>(CM(IsVehicleStationary)());
    MREG_VALMEM_GET(start_stop_reminder_report, is_vehicle_stationary_status) = GetIsVehicleStationary(static_cast<bool>(CM(IsVehicleStationary)()));
    MREG_VALMEM_GET(start_stop_reminder_report, is_over_speed_status) = GetIsOverSpeed(MREG_VAL_GET(HMI)->vehicle_speed_kph());

    if (CM(IsGearIntervened)()){
        TriggerEvent("EVT_NSPGearOverride");
        MFF_LOG_INFO("[MFF]>>EVT_NSPGearOverride Happend!!!");
    }
    if (CM(IsEPBOverride)()) {
        TriggerEvent(MFF_MCORE::EVT_EPBOVERRIDE);
        MFF_LOG_INFO("[MFF]>>EPBOverride Happend!!!");
    }
}

Point CalCenter(const Point& point1, const Point& point2) {
    return {(point1.x + point2.x) / 2, (point1.y + point2.y) / 2};
}

double CalDistance(const Point& point1, const Point& point2) {
    return sqrt((point1.x - point2.x) * (point1.x - point2.x) +
                (point1.y - point2.y) * (point1.y - point2.y));
}

std::vector<maf_perception_interface::Point3f> CalTrisection( const maf_perception_interface::Point3f& point1,
                                                              const maf_perception_interface::Point3f& point2) {
    std::vector<maf_perception_interface::Point3f> trisections{};
    float x_division = (point1.x - point2.x) / 3;
    float new_point_one_x = point1.x - x_division;
    float new_point_two_x = point1.x - x_division * 2;
    float y_division = (point1.y - point2.y) / 3;
    float new_point_one_y = point1.y - y_division;
    float new_point_two_y = point1.y - y_division * 2;
    trisections.emplace_back(maf_perception_interface::Point3f{new_point_one_x, new_point_one_y, 0.0});
    trisections.emplace_back(maf_perception_interface::Point3f{new_point_two_x, new_point_two_y, 0.0});
    return trisections;
}

bool IsPointInPolygon(const maf_perception_interface::Point3f& p,
                      const std::vector<maf_perception_interface::Point3f>& polygon) {
    int crosses = 0;
    for (size_t i = 0; i < polygon.size(); ++i) {
        const auto& v1 = polygon[i];
        const auto& v2 = polygon[(i + 1) % polygon.size()];
        if ((v1.y > p.y) != (v2.y > p.y)) {
            if (std::fabs(v1.y - v2.y) > std::numeric_limits<float>::epsilon() &&
                (p.x < (v2.x - v1.x) * (p.y - v1.y) / (v2.y - v1.y) + v1.x)) {
                crosses++;
            }
        }
    }
    return crosses % 2 > 0;
}

std::vector<std::vector<maf_perception_interface::Point3f>> SplitParallelogram(std::vector<maf_perception_interface::Point3f> points,
                                                                                               bool is_vertical_slot) {
    std::vector<std::vector<maf_perception_interface::Point3f>> six_polygons{};
    if (points.size() != 4) {
        return six_polygons;
    }

    // 根据后续的计算逻辑，交换水平车位的第2个点和第4个点，确保当前车位的第1个点和第4个点的连线是窄边
    if (!is_vertical_slot) {
        maf_perception_interface::Point3f temp = points[1];
        points[1] = points[3];
        points[3] = temp;
    }
    maf_perception_interface::Point3f self_slot_point0 = {static_cast<float>(points[0].x),
                                                          static_cast<float>(points[0].y), 0.0};
    maf_perception_interface::Point3f self_slot_point1 = {static_cast<float>(points[1].x),
                                                          static_cast<float>(points[1].y), 0.0};
    maf_perception_interface::Point3f self_slot_point2 = {static_cast<float>(points[2].x),
                                                          static_cast<float>(points[2].y), 0.0};
    maf_perception_interface::Point3f self_slot_point3 = {static_cast<float>(points[3].x),
                                                          static_cast<float>(points[3].y), 0.0};
    // 求线段的中点
    auto mid_temp = CalCenter({self_slot_point0.x, self_slot_point0.y},
                              {self_slot_point3.x, self_slot_point3.y});
    maf_perception_interface::Point3f mid_point1 = {static_cast<float>(mid_temp.x),
                                                    static_cast<float>(mid_temp.y), 0.0};
    mid_temp = CalCenter({self_slot_point1.x, self_slot_point1.y},
                         {self_slot_point2.x, self_slot_point2.y});
    maf_perception_interface::Point3f mid_point2 = {static_cast<float>(mid_temp.x),
                                                    static_cast<float>(mid_temp.y), 0.0};
    // 求线段的三等分点
    std::vector<maf_perception_interface::Point3f> trisections1 =
        CalTrisection(self_slot_point0, self_slot_point1);
    std::vector<maf_perception_interface::Point3f> trisections2 =
        CalTrisection(self_slot_point3, self_slot_point2);
    // 求三等分点对应的中点
    mid_temp = CalCenter({trisections1[0].x, trisections1[0].y}, {trisections2[0].x, trisections2[0].y});
    maf_perception_interface::Point3f trisections_mid1 = {static_cast<float>(mid_temp.x),
                                                          static_cast<float>(mid_temp.y), 0.0};
    mid_temp = CalCenter({trisections1[1].x, trisections1[1].y}, {trisections2[1].x, trisections2[1].y});
    maf_perception_interface::Point3f trisections_mid2 = {static_cast<float>(mid_temp.x),
                                                          static_cast<float>(mid_temp.y), 0.0};
    // 6 个 障碍物判定区域
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{self_slot_point0, trisections1[0], trisections_mid1, mid_point1});
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{trisections1[0], trisections1[1], trisections_mid2, trisections_mid1});
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{trisections1[1], self_slot_point1, mid_point2, trisections_mid2});
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{mid_point1, trisections_mid1, trisections2[0], self_slot_point3});
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{trisections_mid1, trisections_mid2, trisections2[1], trisections2[0]});
    six_polygons.emplace_back(std::vector<maf_perception_interface::Point3f>{trisections_mid2, mid_point2, self_slot_point2, trisections2[1]});

    return six_polygons;
}

std::vector<uint8_t> GetSelfSlotOccupiedZone() {
    const auto& ground_line_data = MREG_VAL_GET(Fusion_GroundLine_info)->ground_line.ground_line_data; // 障碍物的信息
    if (ground_line_data.empty()){
        MFF_LOG_INFO("The ground_line_data vector is empty"); 
    }
    auto& slot_points_vec = MREG_VAL_GET(MAF_ParkingSlotInfo)->parking_slots[0].parking_slot.points_fusion;
    
    std::vector<uint8_t> occupied_zone{};
    if(slot_points_vec.size() != 4) {
        return occupied_zone;
    }
    bool is_vertical_slot = true;
    // 根据0点的两条边来判断车位类型 0到1 > 0到3 为垂直车位，反之为水平车位
    if(CalDistance({slot_points_vec[0].x, slot_points_vec[0].y},{slot_points_vec[3].x, slot_points_vec[3].y})  >
       CalDistance({slot_points_vec[0].x, slot_points_vec[0].y},{slot_points_vec[1].x, slot_points_vec[1].y})) {
        is_vertical_slot = false;
    }

    std::vector<std::vector<maf_perception_interface::Point3f>> six_polygons = SplitParallelogram(slot_points_vec, is_vertical_slot);
    std::map<uint8_t, std::vector<maf_perception_interface::Point3f>> polygon_map = {};
    if (is_vertical_slot) {
        polygon_map = {{1, six_polygons[0]}, {2, six_polygons[1]}, {3, six_polygons[2]},
                       {4, six_polygons[3]}, {5, six_polygons[4]}, {6, six_polygons[5]}};
    } else {
        polygon_map = {{1, six_polygons[0]}, {2, six_polygons[2]}, {3, six_polygons[4]},
                       {4, six_polygons[1]}, {5, six_polygons[3]}, {6, six_polygons[5]}};
    }

    // 判断障碍物点
    for (const auto & fusion_ground_line : ground_line_data) {
        for(const auto & point : fusion_ground_line.local_points_fusion) {
            for (const auto polygon : polygon_map) {
                if (!IsValueInVector(occupied_zone, polygon.first) && IsPointInPolygon(point, polygon.second)) {
                    occupied_zone.emplace_back(polygon.first);
                    break;
                }
            }
            if (occupied_zone.size() == 6){
                return occupied_zone;
            }
        }
    }

    return occupied_zone;
}

void ProcessParkingSlots(const std::shared_ptr<maf_worldmodel::FusionAPA>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (MREG_VAL_GET(diy_parking_mode) == true)
    {
        auto& hmi_parking_slot =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.ParkingSpcList;

        hmi_parking_slot.clear();
        MFF_FOR_START (const auto& slot : data->parking_slots) {
            // MFF_LOG_INFO("DIY reserved_info:%s.", slot.parking_slot.reserved_info.c_str());
            JsonReader reader(slot.parking_slot.reserved_info, JsonLib::kYYJson);
            if(reader.HasKey("suggest_parkin_dir")){
                reader.Get<int>("suggest_parkin_dir", MREG_VAL_GET(suggest_parkin_dir), 0);
            }
            TMAS::msf_define::ParkingSpcInfoStruct hmi_slot = {};
            if(slot.parking_slot.available == 8 && slot.parking_slot.track_id == 3001){
                if (slot.parking_slot.points_fusion.size() == 4){
                    if (MREG_VAL_GET(suggest_parkin_dir) == 0){

                        hmi_slot.x1 = slot.parking_slot.points_fusion[1].x;
                        hmi_slot.y1 = slot.parking_slot.points_fusion[1].y;
                        hmi_slot.x2 = slot.parking_slot.points_fusion[2].x;
                        hmi_slot.y2 = slot.parking_slot.points_fusion[2].y;
                        hmi_slot.x3 = slot.parking_slot.points_fusion[3].x;
                        hmi_slot.y3 = slot.parking_slot.points_fusion[3].y;
                        hmi_slot.x4 = slot.parking_slot.points_fusion[0].x;
                        hmi_slot.y4 = slot.parking_slot.points_fusion[0].y;
                    }else if(MREG_VAL_GET(suggest_parkin_dir) == 1){

                        hmi_slot.x1 = slot.parking_slot.points_fusion[2].x;
                        hmi_slot.y1 = slot.parking_slot.points_fusion[2].y;
                        hmi_slot.x2 = slot.parking_slot.points_fusion[3].x;
                        hmi_slot.y2 = slot.parking_slot.points_fusion[3].y;
                        hmi_slot.x3 = slot.parking_slot.points_fusion[0].x;
                        hmi_slot.y3 = slot.parking_slot.points_fusion[0].y;
                        hmi_slot.x4 = slot.parking_slot.points_fusion[1].x;
                        hmi_slot.y4 = slot.parking_slot.points_fusion[1].y;
                    }else if(MREG_VAL_GET(suggest_parkin_dir) == 2){

                        hmi_slot.x1 = slot.parking_slot.points_fusion[3].x;
                        hmi_slot.y1 = slot.parking_slot.points_fusion[3].y;
                        hmi_slot.x2 = slot.parking_slot.points_fusion[0].x;
                        hmi_slot.y2 = slot.parking_slot.points_fusion[0].y;
                        hmi_slot.x3 = slot.parking_slot.points_fusion[1].x;
                        hmi_slot.y3 = slot.parking_slot.points_fusion[1].y;
                        hmi_slot.x4 = slot.parking_slot.points_fusion[2].x;
                        hmi_slot.y4 = slot.parking_slot.points_fusion[2].y;
                    }else if(MREG_VAL_GET(suggest_parkin_dir) == 3){

                        hmi_slot.x1 = slot.parking_slot.points_fusion[0].x;
                        hmi_slot.y1 = slot.parking_slot.points_fusion[0].y;
                        hmi_slot.x2 = slot.parking_slot.points_fusion[1].x;
                        hmi_slot.y2 = slot.parking_slot.points_fusion[1].y;
                        hmi_slot.x3 = slot.parking_slot.points_fusion[2].x;
                        hmi_slot.y3 = slot.parking_slot.points_fusion[2].y;
                        hmi_slot.x4 = slot.parking_slot.points_fusion[3].x;
                        hmi_slot.y4 = slot.parking_slot.points_fusion[3].y;
                    }
                }else{
                    MFF_LOG_INFO("points_fusion size is not 4");
                }
                hmi_slot.x = (hmi_slot.x1 + hmi_slot.x2 + hmi_slot.x3 + hmi_slot.x4) / 4;
                hmi_slot.y = (hmi_slot.y1 + hmi_slot.y2 + hmi_slot.y3 + hmi_slot.y4) / 4;
                hmi_slot.ParkngSpcSts = 0x10;
                float vecdiy_x = (hmi_slot.x1 + hmi_slot.x4) / 2 - (hmi_slot.x2 + hmi_slot.x3) / 2;
                float vecdiy_y = (hmi_slot.y1 + hmi_slot.y4) / 2 - (hmi_slot.y2 + hmi_slot.y3) / 2;
                hmi_slot.ParkngSpcAng = MFF_MCORE::CalculateAtan2Degree(vecdiy_x, vecdiy_y);

                hmi_parking_slot.push_back(hmi_slot);
                if (hmi_slot.x1 !=0){
                    MFF_LOG_INFO("receive data to ICM,x1:%f,x2:%f,x3:%f,x4:%f",hmi_slot.x1,hmi_slot.x2,hmi_slot.x3,hmi_slot.x4);
                }
                MREG_VAL_GET(chosen_parking_slot_id) = slot.parking_slot.track_id;
                MREG_VAL_GET(target_parking_slot_id) = slot.parking_slot.track_id;
                MREG_VAL_GET(suggested_parking_slot_id) = slot.parking_slot.track_id;
                std::vector<uint8_t> occupied_zone{};
                occupied_zone = GetSelfSlotOccupiedZone();
                // MFF_LOG_INFO("%s,map_id = %d",__FUNCTION__,slot.apa_info.map_id);
                if (slot.apa_info.map_id == -1){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x1;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u16 = 0x0;
                    // MFF_LOG_INFO("DIY space is availabe"); 
                }else if (slot.apa_info.map_id == -250 || slot.apa_info.map_id == -750){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x0;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u16 = 0x0;
                }else if(slot.apa_info.map_id == -500){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x2;
                    // MFF_LOG_INFO("DIY space is not availabe"); 
                    for (uint8_t zone : occupied_zone) {
                        if (zone >= 1 && zone <= 6) {
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u16 |= (1 << (zone - 1));
                        }
                    }
                }else{
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x2;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u16 = 0x0;
                } 
            }else{
                hmi_parking_slot.clear();
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x0;
                // MFF_LOG_INFO("NO DIY space available");
            }
            
            MFF_LOG_INFO("%s,track_id = %lu,available:%d,map_id:%d",__FUNCTION__,slot.parking_slot.track_id,slot.parking_slot.available,slot.apa_info.map_id);
            
            MFF_FOR_END
        }
        

        // MFF_LOG_INFO("%s,ReservedSubElement_u8 = %d",__FUNCTION__,MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8);
    }else{
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u16 = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.ReservedStatus14.ReservedSubElement_u8 = 0x0;
        if(!(CM(IsAPAParkingOutAvailable)()|| CM(IsVehicleNotMoved)())){
            if(MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) !=0){
                MREG_VALMEM_SET(lpnp_report, lpnp_park_out_direction,0);
                MREG_VALMEM_SET(lpnp_report, tour_total_length,0.0);
                MFF_LOG_INFO("%s,lpnp_park_out_direction = %d,tour_total_length = %f",__FUNCTION__,MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction),MREG_VALMEM_GET(lpnp_report, tour_total_length));
            }
        }
        MREG_VALMEM_GET(lpnp_report, distance_to_target_slot) = 1000.0;
        MREG_VALMEM_GET(SilentParking, last_parkingslots_topic_stamp_ms) = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_DEBUG("Parkingfusion_running!");
        if (CM(IsInSilentParking)() || CM(IsCurrentInMappingActiveState)()) {
            if (data->available & maf_worldmodel::FusionAPA::SUGGESTED_PARKING_SLOT_TRACK_ID) {
                MREG_VAL_GET(suggested_parking_slot_id) = data->suggested_parking_slot_track_id;
                if (MREG_VAL_GET(suggested_parking_slot_id) != -1){
                    MFF_LOG_INFO("parking_fusion suggested_parking_slot_id:%d", MREG_VAL_GET(suggested_parking_slot_id));
                }
            }
        }
        // if (NOW_NS - data->header.stamp > 300000000) return;
        if (!(data->available & maf_worldmodel::FusionAPA::PARKING_SLOTS)) return;
        auto& hmi_parking_slot_list =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.ParkingSpcList;
        const auto& config = CFG_GET(parking);
        hmi_parking_slot_list.clear();

        if ((data->available & maf_worldmodel::FusionAPA::EGO_PARKING_SLOT_TRACK_ID)) {
            MREG_VAL_GET(ego_parking_slot_id) = data->ego_parking_slot_track_id;
        }
        if ((data->available & maf_worldmodel::FusionAPA::SUGGESTED_PARKING_SLOT_TRACK_ID)) {
            MREG_VAL_GET(suggested_parking_slot_id) = data->suggested_parking_slot_track_id;
        }

        // for lpnp
        bool has_other_parking_space = false;
        bool find_parking_slot_mapping_id = false;
        // for lpnp cruising parking nearby
        auto& parking_nearby = MREG_VAL_GET(lpnp_cruising_parking_nearby);
        parking_nearby.current_vacant_space_ids.clear();

        //lpnp_mapping_parking_space_id
        //lpnp_map_parking_space_code
        //从/perception/fusion/parking_slot_mapping中拿到地图(code)和库位(id)的mapping

        // get apa planning recommend mode
        MREG_VALMEM_SET(apa_auto_judge_widget, apa_planning_recommend_mode, data->suggested_parking_slot_map_id);

        // do not show parking slots to ICM when:
        // 1. not in parking state
        // 2. is finishing parking
        // 3. when just transfer to apa searching in because of unsteady worldmodel slots
        // 4. in manual WLC
        // do not trust worldmodel slots when just transfer to apa requested
        if ((CM(IsCurrentInAPAStandby)() || CM(IsCurrentInAPAParkingStopping)() ||
            (!CM(IsCurrentInAPAState)() && !CM(IsInSilentParking)()) ||
            NOW_NS < MREG_VALMEM_GET(apa_time_counter, apa_requested_start_timestamp_ns) +
            static_cast<uint64_t>(config.min_worldmodel_slot_wait_time_sec * SEC_TO_NS)) && !CM(IsInSilentParking)()) {
            if(CM(IsLpnpParkingModeNone)()){
                return;
            }
        }


        if(MREG_VALMEM_GET(SilentParking, get_traffic_light) && CM(IsInSilentParking)() && CM(IsLpnpParkingModeNone)()){
            // MFF_LOG_INFO("We are in intersection and get traffic light.");
            return;
        }

        if (CM(IsCurrentInAPASearchingin)()) {
            if (data->available & maf_worldmodel::FusionAPA::SUGGESTED_PARKING_SLOT_TRACK_ID) {
                MREG_VAL_GET(suggested_parking_slot_id) = data->suggested_parking_slot_track_id;
            }
        }

        std::vector<std::pair<uint32_t, float>> slot_distance_list;
        std::map<uint32_t, int> current_slot_idx_map;
        std::set<uint8_t> usable_code_set{1, 2, 3, 4, 5, 6, 7, 8};

        auto& parking_slot_type_map = MREG_VAL_GET(parking_slot_type_map);
        parking_slot_type_map.clear();

        MFF_FOR_START (auto& slot : data->parking_slots) {
            if (!(slot.available & maf_worldmodel::ParkingSlotFusionAPAData::PARKING_SLOT) ||
                slot.parking_slot.points_fusion.size() != 4){
                MFF_LOG_INFO("%s: slot.available is %d, size is %lu",
                    __FUNCTION__, slot.available, slot.parking_slot.points_fusion.size());
                continue;
            }
            if(MREG_VAL_GET(target_parking_slot_id) == (int32_t)slot.parking_slot.track_id){
                MFF_LOG_DEBUG("quick app reserved_info:%s.", slot.parking_slot.reserved_info.c_str());
                JsonReader reader(slot.parking_slot.reserved_info, JsonLib::kYYJson);
                if(reader.HasKey("avp_odd_status_back_in")){
                    reader.Get<int>("avp_odd_status_back_in", MREG_VAL_GET(quick_apa_report).avp_odd_status_back_in, -1);
                }
                if(reader.HasKey("TargetRecommendationShowBackIn")){
                    reader.Get<int>("TargetRecommendationShowBackIn", MREG_VAL_GET(parking_style_param).target_recommendation_show_backin, -1);
                }
            }
            TMAS::msf_define::ParkingSpcInfoStruct hmi_slot = {};
            hmi_slot.x1 = slot.parking_slot.points_fusion[0].x;
            hmi_slot.y1 = slot.parking_slot.points_fusion[0].y;
            hmi_slot.x2 = slot.parking_slot.points_fusion[1].x;
            hmi_slot.y2 = slot.parking_slot.points_fusion[1].y;
            hmi_slot.x3 = slot.parking_slot.points_fusion[2].x;
            hmi_slot.y3 = slot.parking_slot.points_fusion[2].y;
            hmi_slot.x4 = slot.parking_slot.points_fusion[3].x;
            hmi_slot.y4 = slot.parking_slot.points_fusion[3].y;
            hmi_slot.x = (hmi_slot.x1 + hmi_slot.x2 + hmi_slot.x3 + hmi_slot.x4) / 4;
            hmi_slot.y = (hmi_slot.y1 + hmi_slot.y2 + hmi_slot.y3 + hmi_slot.y4) / 4;
            float open_pointX = (hmi_slot.x1 + hmi_slot.x4) / 2;
            float open_pointY = (hmi_slot.y1 + hmi_slot.y4) / 2;
            float vec_x = (hmi_slot.x1 + hmi_slot.x4) / 2 - (hmi_slot.x2 + hmi_slot.x3) / 2;
            float vec_y = (hmi_slot.y1 + hmi_slot.y4) / 2 - (hmi_slot.y2 + hmi_slot.y3) / 2;
            hmi_slot.ParkngSpcAng = MFF_MCORE::CalculateAtan2Degree(vec_x, vec_y);
            // this can be very bad if the track_id is exceeding the maximum value of uint32_t
            hmi_slot.ParkngSpcID = (uint32_t)slot.parking_slot.track_id;

            if(slot.parking_slot.empty_votes >0 ){
                if(MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) == (int)slot.parking_slot.track_id){
                    MREG_VALMEM_GET(lpnp_report, user_select_parkspc_free_timestamp) = NOW_NS;
                }
            }

            if(slot.parking_slot.empty_votes >0 )
            {
                hmi_slot.ParkngSpcSts = 1;
            } else if (slot.parking_slot.empty_votes < 0)
            {
                hmi_slot.ParkngSpcSts = 2;
            }
            hmi_slot.ParkngSpcCode = 0;
            if (hmi_slot.ParkngSpcSts == 2){
                if (slot.parking_slot.empty_votes == -26){ //地锁不可泊
                    hmi_slot.ParkngSpcSts = 0;  //lock slot set unavailable
                }
            }
            if(MREG_VAL_GET(special_parkingslot_switch)){
                if (hmi_slot.ParkngSpcSts == 2){
                    if (slot.parking_slot.empty_votes == -25 || slot.parking_slot.local_wheel_stop_points.size()==2){ //限位器不可泊
                        hmi_slot.ParkngSpcSts = 11;
                    }
                }
                if(hmi_slot.ParkngSpcSts == 1 )
                {
                    if (slot.parking_slot.local_wheel_stop_points.size()==2){ //限位器可泊
                        hmi_slot.ParkngSpcSts = 9;
                    }
                }
            }
            if (hmi_slot.ParkngSpcSts == 1 && slot.parking_slot.charge_property == 1 &&
                CM(IsWLCWiFiConnected)()) {
                hmi_slot.ParkngSpcSts = 3;
                // MFF_LOG_INFO("APA: WLC slot (%u) detected!", hmi_slot.ParkngSpcID);
            }

            //judge for mechanical slot
            if (slot.parking_slot.charge_property == 2) {
                if(MREG_VAL_GET(mechanica_slot)  && (maf_worldmodel::APAInfo::VACANT == slot.apa_info.status)){
                    hmi_slot.ParkngSpcSts = 1;
                    MFF_LOG_INFO("mechanica_slot is vacant, ParkngSpcID:%u", hmi_slot.ParkngSpcID);
                }else{
                    hmi_slot.ParkngSpcSts = 0;
                }
            }

            current_slot_idx_map[hmi_slot.ParkngSpcID] = hmi_parking_slot_list.size();
            hmi_parking_slot_list.push_back(hmi_slot);

            parking_slot_type_map[hmi_slot.ParkngSpcID] = (uint8_t)slot.parking_slot.slot_type.value;

            // Till now still 2 things to do: 1. assign ParkngSpcCode, 2. erase the far
            // ones if exceeding 20 slots. ParkngSpcCode is the 1-8 numbered available slots
            // that customer can choose on the screen. The most close available slots get
            // numbered, however the numbering needs to persist if the slot is in the range.
            float dist = sqrt(pow(hmi_slot.x, 2) + pow(hmi_slot.y, 2));
            slot_distance_list.emplace_back(hmi_slot.ParkngSpcID, dist);
            float open_point_dist = sqrt(pow(open_pointX, 2) + pow(open_pointY, 2));

            //for lpnp
            if (MREG_VAL_GET(lpnp_mapping_parking_space_id) > 0) {
                if (MREG_VAL_GET(lpnp_mapping_parking_space_id) == slot.parking_slot.track_id) {
                    find_parking_slot_mapping_id = true;
                    if (maf_worldmodel::APAInfo::VACANT == slot.apa_info.status) {
                        MREG_VALMEM_SET(parking_report, parking_space_status,
                                        LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED);
                    } else if((maf_worldmodel::APAInfo::UNKNOWN == slot.apa_info.status) && 
                            (MREG_VALMEM_GET(lpnp_report, distance_to_target_park) > CFG_GET(lpnp_adaptor).target_slot_unknow_threshold_m)){
                        MREG_VALMEM_SET(parking_report, parking_space_status,
                                        LPNPParkingSpaceStatus::SPACE_NOT_JUDGE);
                    }else if(MREG_VALMEM_GET(lpnp_report, distance_to_target_park) < CFG_GET(lpnp_adaptor).target_slot_is_occupied_threshold_m){                
                        MREG_VALMEM_SET(parking_report, parking_space_status,
                                        LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED);
                        MFF_LOG_INFO("test log , SPACE_IS_OCCUPIED, distance_to_target_park = %lf",MREG_VALMEM_GET(lpnp_report, distance_to_target_park));
                    }
                } else {
                    has_other_parking_space |=
                        (maf_worldmodel::APAInfo::VACANT == slot.apa_info.status);
                }
            }

            if(find_parking_slot_mapping_id){
                MREG_VALMEM_GET(lpnp_report, distance_to_target_slot) = dist;
            }

            // for lpnp cruising parking nearby
            if (CM(IsCurrentInLPNPCrusingParkingNearby)() && (maf_worldmodel::APAInfo::VACANT == slot.apa_info.status) &&
                !(slot.parking_slot.available & maf_perception_interface::FusionParkingSlotData::FUSION_PARKING_SLOT_SOURCE_ULTRASONIC)) {
                // find suggest space id
                if (open_point_dist < config.max_parking_nearby_find_suggest_parking_space_dist_m) {
                    if (!parking_nearby.has_find_vacant_space_id() && parking_nearby.is_new_space_id(slot.parking_slot.track_id)) {
                        // suggest space id should not in last cached_vacant_space_ids, and special process it when cruising complete
                        parking_nearby.suggest_parking_space_id = slot.parking_slot.track_id;

                        MFF_LOG_INFO("%s: ParkingNearby=> find vacant parking space id = %lu,open_point_dist = %f",
                                    __FUNCTION__, parking_nearby.suggest_parking_space_id, open_point_dist);

                        // clear cached_vacant_space_ids
                        parking_nearby.cached_vacant_space_ids.clear();
                    }
                    // Cache the all free parking space ids
                    parking_nearby.cached_vacant_space_ids.insert(
                        slot.parking_slot.track_id);

                    parking_nearby.current_vacant_space_ids.insert(
                        slot.parking_slot.track_id);
                }

                // if find suggest space id, check distance has changed
                if (parking_nearby.has_find_vacant_space_id() && (parking_nearby.suggest_parking_space_id == slot.parking_slot.track_id) &&
                    (dist < config.max_parking_nearby_check_suggest_parking_space_dist_m)) {
                    parking_nearby.current_vacant_space_ids.insert(slot.parking_slot.track_id);
                }
            }
            MFF_FOR_END
        }
        // for lpnp judge parking space status
        if (find_parking_slot_mapping_id &&
        (MREG_VALMEM_GET(parking_report, parking_space_status > LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED))) {
            if (has_other_parking_space) {
                MREG_VALMEM_SET(
                    parking_report, parking_space_status,
                    LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_BUT_OTHER_PARKING_SPACES_AVAILABLE);
            } else {
                MREG_VALMEM_SET(
                    parking_report, parking_space_status,
                    LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_AND_NO_OTHER_PARKING_SPACES_AVAILABLE);
            }
        }
        
        // first check if the slot has an old code, if yes then reuse if it is still usable
        // using_parking_slot_code_map: code => park_slot.track_id
        auto& using_code_map = MREG_VAL_GET(using_parking_slot_code_map);
        MFF_FOR_START (auto it = using_code_map.cbegin(); it != using_code_map.cend();) {
            auto search = current_slot_idx_map.find(it->second);
            // the park slot availability may jump every cycle, so need to recheck if it is still
            // available
            if (search != current_slot_idx_map.end() &&
                (hmi_parking_slot_list[search->second].ParkngSpcSts == 1 ||
                hmi_parking_slot_list[search->second].ParkngSpcSts == 3 ||
                hmi_parking_slot_list[search->second].ParkngSpcSts == 9)) {
                // find old code, keep using it
                hmi_parking_slot_list[search->second].ParkngSpcCode = it->first;
                usable_code_set.erase(it->first);
                it++;
            } else {
                // didn't find, meaning the slot is out of range
                it = using_code_map.erase(it);
            }
            MFF_FOR_END
        }
        // sort the slot ID list by distance
        std::sort(slot_distance_list.begin(), slot_distance_list.end(),
                [](std::pair<uint32_t, float>& a, std::pair<uint32_t, float>& b) {
                    return a.second < b.second;
                });
        std::set<uint32_t> to_be_removed;
        uint8_t& code = MREG_VAL_GET(last_used_code);
        MFF_FOR_START (size_t idx = 0; idx < slot_distance_list.size(); idx++) {
            uint32_t park_slot_id = slot_distance_list[idx].first;
            int slot_idx = current_slot_idx_map[park_slot_id];
            // if the parking slots exceed 20, we remove the far ones
            if (idx >= 20) {
                to_be_removed.emplace(park_slot_id);
                continue;
            }
            // if parking slot is available, and not assigned with code, and still have code
            // available
            if (usable_code_set.size() > 0 &&
                (hmi_parking_slot_list[slot_idx].ParkngSpcSts == 1 ||
                hmi_parking_slot_list[slot_idx].ParkngSpcSts == 3 ||
                hmi_parking_slot_list[slot_idx].ParkngSpcSts == 9) &&
                hmi_parking_slot_list[slot_idx].ParkngSpcCode == 0) {
                code++;
                while (usable_code_set.count(code) == 0) {
                    code++;
                    if (code >= 9) code = 1;
                }
                hmi_parking_slot_list[slot_idx].ParkngSpcCode = code;
                // write the using code to registry, so next time we can reuse
                using_code_map[code] = park_slot_id;
                usable_code_set.erase(code);
            }
            MFF_FOR_END
        }

        // if the parking slots exceed 20, we remove the far ones
        // erase will invalidate index and iterator, so we have to do it in a seperate loop
        if (to_be_removed.size() > 0) {
            MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end();) {
                if (to_be_removed.count(itr->ParkngSpcID) > 0) {
                    uint32_t id_to_remove = itr->ParkngSpcID;
                    itr = hmi_parking_slot_list.erase(itr);
                    MFF_LOG_INFO("over 20 slots, erase parkingin slot id:%u",id_to_remove);
                } else {
                    ++itr;
                }
                MFF_FOR_END
            }
            current_slot_idx_map.clear();
            MFF_FOR_START(size_t i = 0; i < hmi_parking_slot_list.size(); i++){
                current_slot_idx_map[hmi_parking_slot_list[i].ParkngSpcID] = i;
                MFF_FOR_END
            }
        }

        std::string current_slot_idx_string{};
        current_slot_idx_string += "current_slot_idx_map:";
        MFF_FOR_START(auto iter = current_slot_idx_map.begin(); iter != current_slot_idx_map.end(); iter++){
            current_slot_idx_string += "ParkngSpcID:" + std::to_string(iter->first) + "index:" + std::to_string(iter->second) + ";";
            MFF_FOR_END
        }
        MFF_LOG_INFO("%s", current_slot_idx_string.c_str());

        // handle recommended parking slot id
        auto& chosen_code = MREG_VAL_GET(chosen_parking_slot_code);
        auto& chosen_id = MREG_VAL_GET(chosen_parking_slot_id);
        if (current_slot_idx_map.find(chosen_id) == current_slot_idx_map.end()) {
            // oops, the chosen slot is out of range..
            chosen_code = 0;
            chosen_id = 0;
        }
        // not possibly will happen, but anyway ..
        if (chosen_code > 0 && chosen_id == 0 &&
            using_code_map.find(chosen_code) != using_code_map.end()) {
            chosen_id = using_code_map[chosen_code];
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID =
                chosen_code;
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI = chosen_code;
        }

        // if customer choice wasn't provided then adopts system's suggestion if any
        auto& suggested_id = MREG_VAL_GET(suggested_parking_slot_id);

        if (CM(IsLpnpParkingModeCruising)()){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.parking_spc_available = 1;
            if(CM(IsCurrentInLPNPCrusingParkingNearby)() &&
                    (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM))){
                suggested_id = parking_nearby.suggest_parking_space_id;
            }else if(find_parking_slot_mapping_id &&
            MREG_VALMEM_GET(parking_report, parking_space_status) == LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED){
                suggested_id = MREG_VAL_GET(lpnp_mapping_parking_space_id);
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.parking_spc_available = 0;
            }
        }else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.parking_spc_available = 1;
            if(CM(IsCurrentNearbyTargetParkingslots)() && CM(IsInSilentParking)()){
                suggested_id = MREG_VAL_GET(lpnp_mapping_parking_space_id);
            }
        }

        if(MREG_VAL_GET(enter_apa_preactive_flag) && CM(IsLpnpParkingModeCruising)()){
            suggested_id = MREG_VAL_GET(send_to_planning_slot_id);
            MFF_LOG_INFO("Cruising in lock parkingin id.");
        }

        if (chosen_code == 0 && suggested_id > 0 &&
            current_slot_idx_map.find(suggested_id) != current_slot_idx_map.end() &&
            hmi_parking_slot_list[current_slot_idx_map[suggested_id]].ParkngSpcCode != 0) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID =
                hmi_parking_slot_list[current_slot_idx_map[suggested_id]].ParkngSpcCode;
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI =
                hmi_parking_slot_list[current_slot_idx_map[suggested_id]].ParkngSpcCode;
            MFF_LOG_INFO("TgtParkngSpcID_HMI set :%d,suggested_id:%d,ParkngSpcID:%d",hmi_parking_slot_list[current_slot_idx_map[suggested_id]].ParkngSpcCode,
                        suggested_id,hmi_parking_slot_list[current_slot_idx_map[suggested_id]].ParkngSpcID);
            // for (const auto& pair : current_slot_idx_map) {
            //     MFF_LOG_INFO("current_slot_idx_map key:%d,value:%d.",pair.first,pair.second);
            // }
            std::string slot_list{};
            slot_list += "hmi_parking_slot_list";
            for (const auto& info : hmi_parking_slot_list) {
                slot_list += " ParkngSpcID:";
                slot_list += std::to_string(info.ParkngSpcID);
                slot_list += ",ParkngSpcCode:";
                slot_list += std::to_string(info.ParkngSpcCode);
                slot_list += ",parkngSpcSts:" + std::to_string(info.ParkngSpcSts);
                slot_list += ";";
                // MFF_LOG_INFO("hmi_parking_slot_list ParkngSpcID:%d,ParkngSpcCode:%d.",info.ParkngSpcID,info.ParkngSpcCode);
            }
            MFF_LOG_INFO("%s", slot_list.c_str());
            if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING)||
            MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_5_MAP_BUILDING)){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID = 0;//取消推荐车位高亮
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI = 0;
                MFF_LOG_INFO("TargetParkingSpcID and TgtParkngSpcID_HMI set 0");
            }
        }

        // 用户选库位之后，slotid跳变导致code重新编码，进而导致发送给ICM的目标库位ID和当前code不匹配，屏幕无法高亮库位
        // 判断用户选择过库位且与当前code_map存储不匹配，则认为是库位中间丢失后恢复，此时应该重新对TargetParkingSpcID更新为当前code
        if (chosen_code > 0 && chosen_id > 0) {
            MFF_FOR_START (const auto& pair : using_code_map) {
                if (pair.second == chosen_id){
                    if (pair.first != chosen_code){
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID = pair.first;
                        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI = pair.first;
                    }
                    break;
                }
                MFF_FOR_END
            }
        }

        int32_t target_slot_id = 0;
        if (chosen_code > 0) {
            target_slot_id = chosen_id;
        } else {
            target_slot_id = suggested_id;
        }

        MREG_VAL_SET(target_parking_slot_id, target_slot_id);

        if (current_slot_idx_map.find(target_slot_id) != current_slot_idx_map.end() &&
            hmi_parking_slot_list[current_slot_idx_map[target_slot_id]].ParkngSpcSts == 3) {
            MREG_VALMEM_SET(wlc_report, is_wlc_selected, true);
            // MFF_LOG_INFO("APA: WLC slot (%d, %u) is selected!", target_slot_id,
            //              hmi_parking_slot_list[current_slot_idx_map[target_slot_id]].ParkngSpcCode);
        } else {
            MREG_VALMEM_SET(wlc_report, is_wlc_selected, false);
        }

        // keep only target slot in parking in process
        if (MREG_VAL_GET(enter_apa_preactive_flag) == true) {
            MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end();) {
                if (itr->ParkngSpcCode != MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
                                            .ai_parking.aip_parking_spc_struct.TargetParkingSpcID &&
                    itr->ParkngSpcID != uint32_t(target_slot_id)) {
                    itr = hmi_parking_slot_list.erase(itr);
                } else {
                    ++itr;
                }
                MFF_FOR_END
            }
        }

        if (CM(IsLpnpParkingModeCruising)() && !CM(IsCurrentInLPNPCrusingParkingNearby)() &&
            !MREG_VALMEM_GET(lpnp_report, from_parking_nearby_to_parkingin)){
        if((find_parking_slot_mapping_id &&
            (MREG_VALMEM_GET(parking_report, parking_space_status) ==
                    LPNPParkingSpaceStatus::SPACE_NOT_OCCUPIED ||
            MREG_VALMEM_GET(parking_report, parking_space_status) ==
                    LPNPParkingSpaceStatus::SPACE_IS_OCCUPIED_BUT_OTHER_PARKING_SPACES_AVAILABLE)) || 
            CM(IsCurrentInAPAParkingActive)()) {
                MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end(); ++itr) {
                    if (itr->ParkngSpcCode !=
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID) {
                            itr->ParkngSpcCode = 0;
                            // itr = hmi_parking_slot_list.erase(itr);
                    }
                    MFF_FOR_END
                }
            }else {
                MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end(); ++itr) {
                        itr->ParkngSpcCode = 0;
                    MFF_FOR_END
                }
            }
        }

        // using lpnp_mapping to show parking slots
        if(CM(IsLpnpParkingModeMapping)() &&
        (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE))){
            MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end(); ++itr) {
                itr->ParkngSpcCode = 0;
                MFF_FOR_END
            }
            hmi_parking_slot_list.clear();
        }

        if(CM(IsCurrentInAPASearchingout)()){
            MREG_VAL_GET(apaout_slot_type) = GetParkOutSlotType();
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parkng_out_rcm =  MREG_VAL_GET(apaout_slot_type);
        }
    }
    
    // std::string test_code = "";
    // MFF_FOR_START (auto itr = hmi_parking_slot_list.begin(); itr != hmi_parking_slot_list.end(); ++itr) {
    //     test_code += std::to_string(itr->ParkngSpcCode);
    //     test_code += ";";
    //     MFF_FOR_END
    // }
    // MFF_LOG_INFO("[TEST] sending code:%s.", test_code.c_str());
}

void ProcessFusionSmoothDisplay(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult> &data){
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    /*
    if(!CFG_GET( lpnp_enable)){
        return;
    }
    */
    auto& road_obstacle_list =
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.road_obstacle_struct.RoadObstacleArray;
        road_obstacle_list.clear();

    const auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    /*
    bool need_to_send_display =
    ((ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING))||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING)));
    if(!need_to_send_display) return;
    */
    MFF_FOR_START (auto& ground_line : data->ground_line.ground_line_data) {
        TMAS::msf_define::RoadObstacleInfo road_obstacle = {};
        if(ground_line.obstacle_type.value == maf_perception_interface::FusionObstacleTypeEnum::FUSION_OBSTACLE_TYPE_PILLAR){ //pillar
            if (ground_line.points_fusion.size() != 4) continue;
            road_obstacle.ID = ground_line.track_id;
            MFF_FOR_START (size_t idx = 0; idx < ground_line.points_fusion.size(); ++idx) {
                road_obstacle.Geometry.emplace_back();
                road_obstacle.Geometry.back().x_f = ground_line.points_fusion[idx].x;
                road_obstacle.Geometry.back().y_f = ground_line.points_fusion[idx].y;
                road_obstacle.Geometry.back().z_f = ground_line.points_fusion[idx].z;
                MFF_LOG_DEBUG("[OD_0804] Send SOA ground_line.points_fusion x: %f.y: %f z:%f.",
                        ground_line.points_fusion[idx].x, ground_line.points_fusion[idx].y,ground_line.points_fusion[idx].z);
                MFF_FOR_END
            }
            road_obstacle.RoadObsType = 0x6;
            road_obstacle_list.push_back(road_obstacle);
            MFF_LOG_DEBUG("[OD_0804] Send SOA Pillar Data. track_id: %lu. points_size:%lu.",
                        road_obstacle.ID, ground_line.points_fusion.size());
        }
        if(ground_line.obstacle_type.value == maf_perception_interface::FusionObstacleTypeEnum::FUSION_OBSTACLE_TYPE_WALL){ //wall
            if (ground_line.points_fusion.size() < 2) continue;
            road_obstacle.ID = ground_line.track_id;
            MFF_FOR_START (size_t idx = 0; idx < ground_line.points_fusion.size(); ++idx) {
                road_obstacle.Geometry.emplace_back();
                road_obstacle.Geometry.back().x_f = ground_line.points_fusion[idx].x;
                road_obstacle.Geometry.back().y_f = ground_line.points_fusion[idx].y;
                road_obstacle.Geometry.back().z_f = ground_line.points_fusion[idx].z;
                MFF_FOR_END
            }
           // MFF_LOG_INFO("OD_0804 Send SOA wall Data x %f y %f", road_obstacle.Geometry.back().x_f,road_obstacle.Geometry.back().y_f );
            road_obstacle.RoadObsType = 0x8;
            road_obstacle_list.push_back(road_obstacle);
            MFF_LOG_DEBUG("[OD_0804] Send SOA Wall Data. track_id: %lu. points_size:%lu.",
            road_obstacle.ID, ground_line.local_points_fusion.size());
        }
        MFF_FOR_END
    }

}
void ProcessVisionRoadMark(const std::shared_ptr<maf_perception_interface::RoadMarkPerception> &data){
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    auto& road_mark_list = MREG_VAL_GET(speed_bumper_arrary).RoadMarkArray_;
    road_mark_list.clear();
    const auto ai_parking_state = MREG_VALMEM_GET(apa_report, ai_parking_state);
    /*
    bool need_to_send_display =
       ((ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_22_PARKING_IN_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_42_SUSPEND)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_2_PARKING_JUDGING))||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM)) ||
        (ai_parking_state == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_27_PARKING_OUT_PAUSING)));
    if(CFG_GET( lpnp_enable)){
        need_to_send_display = true;
    }
    if(!need_to_send_display) return;
    */
    MFF_FOR_START (auto& bumper_info : data->reserved_infos){
        bool has_speedbump = false;
        float speed_bump_pt1_x = 0.0;
        float speed_bump_pt1_y = 0.0;
        float speed_bump_pt1_z = 0.0;
        float speed_bump_pt2_x = 0.0;
        float speed_bump_pt2_y = 0.0;
        float speed_bump_pt2_z = 0.0;
        double speed_bump_orientation = 0.0;
        double speed_bump_length = 0.0;
        JsonReader reader(bumper_info, JsonLib::kYYJson);
        reader.Get<bool>("has_speedbump", has_speedbump, false);
        reader.Get<float>("speed_bump_pt1_x", speed_bump_pt1_x, 0.0);
        reader.Get<float>("speed_bump_pt1_y", speed_bump_pt1_y, 0.0);
        reader.Get<float>("speed_bump_pt1_z", speed_bump_pt1_z, 0.0);
        reader.Get<float>("speed_bump_pt2_x", speed_bump_pt2_x, 0.0);
        reader.Get<float>("speed_bump_pt2_y", speed_bump_pt2_y, 0.0);
        reader.Get<float>("speed_bump_pt2_z", speed_bump_pt2_z, 0.0);
        reader.Get<double>("speed_bump_orientation", speed_bump_orientation, 0.0);
        reader.Get<double>("speed_bump_length", speed_bump_length, 0.0);
        if(has_speedbump){
            TMAS::msf_define::RoadMarkInfoStruct apa_road_mark{};
            apa_road_mark.RoadMark_Type = 0x4;
            TMAS::msf_define::Point3F point_1{};
            TMAS::msf_define::Point3F point_2{};
            point_1.x_f = speed_bump_pt1_x;
            point_1.y_f = speed_bump_pt1_y;
            point_1.z_f = speed_bump_pt1_z;
            point_2.x_f = speed_bump_pt2_x;
            point_2.y_f = speed_bump_pt2_y;
            point_2.z_f = speed_bump_pt2_z;
            apa_road_mark.Geometry.push_back(point_1);
            apa_road_mark.Geometry.push_back(point_2);
            road_mark_list.push_back(apa_road_mark);
            MFF_LOG_DEBUG("[HMI] Send SOA speed bumper x1%f, y1 %f ,x2%f,y3%f",speed_bump_pt1_x,speed_bump_pt1_y,speed_bump_pt2_x,speed_bump_pt2_y);
        }
        MFF_FOR_END
    }
}

void ProcessFusionGroundLineResultData(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_GET(Fusion_GroundLine_info) = data;
}

void ProcessLaneDetectionData(const std::shared_ptr<maf_perception_interface::RoadLinePerception>& data) {
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if ((data->lane_perception.available &
         maf_perception_interface::LanePerception::VISION_PERCEPTION_LANE_RESULT) !=
        maf_perception_interface::LanePerception::VISION_PERCEPTION_LANE_RESULT)
        return;

    if (data->header.stamp / 1000 - data->meta.sensor_timestamp_us > 600000) {
        MFF_LOG_ERROR("Perception pipeline process delay is too large! %lu(ns) - %lu(us).",
                      data->header.stamp, data->meta.sensor_timestamp_us);
        return;
    }
    MREG_VALMEM_SET(lane_info, last_report_timestamp_ns, data->header.stamp);
    MREG_VAL_SET(last_ld_topic_stamp_ms, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_SET(ld_timeout, false);

    auto& hmi_lane_line_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_lane_line_struct;
    hmi_lane_line_list.LaneLineArray_.clear();

    MFF_FOR_START (size_t idx = 0; idx < data->lane_perception.lanes.size(); idx++) {
        const auto& lane = data->lane_perception.lanes.at(idx);
        // only process result from F50 with some sanity check
        if (lane.camera_source.value !=
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_MID ||
            lane.is_failed_3d || lane.points_3d_x.size() != lane.points_3d_y.size())
            continue;

        // lateral lane lines
        if (!lane.is_centerline && !lane.is_horizontal_line && lane.coefficient_bv.size() >= 3 &&
            lane.points_3d_x.size() > 1 && lane.index != 0) {
            FillInHMILaneLines(lane, hmi_lane_line_list);
        }
        MFF_FOR_END
    }
    if (hmi_lane_line_list.LaneLineArray_.size() > 0)
        hmi_lane_line_list.TimeStamp = data->header.stamp / 1000000;  // ms
}

void ProcessPredictionDetectionData(const std::shared_ptr<maf_worldmodel::PredictionResult>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_GET(prediction_info) = data;
}

void ProcessSmoothObjectDetectionData(
    const std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->header.stamp > 300000000) return;
    MREG_VAL_SET(last_od_topic_stamp_ms, MREG_VAL_GET(current_timestamp_ms));
    MREG_VAL_SET(od_timeout, false);
    MREG_VALMEM_SET(obstacle_info, has_car_ahead, false);
    MREG_VALMEM_SET(obstacle_info, has_vru_ahead, false);
    MREG_VALMEM_SET(start_msg_info, has_car_ahead_8m, false);
    MREG_VALMEM_SET(start_msg_info, get_track_object, false);
    auto& vru_warning_report = MREG_VAL_GET(vru_warning_report);
    auto& hmi_object_list = MREG_VAL_GET(object_arrary).ObjectArray_;
    hmi_object_list.clear();
    auto& hmi_cone_list = MREG_VAL_GET(smooth_object_arrary).ObjectArray_;
    hmi_cone_list.clear();

    auto& data_object_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Object_Periodic;

    auto& hmi_corners =
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).corner_radar_sensor.corn_rad_obstacle_dist_struct;
    hmi_corners = {};

    std::vector<std::pair<uint64_t, float>> object_distance_list;
    std::vector<std::pair<float, TMAS::msf_define::ObjectInfoStruct>> soa_dataupload_list;
    bool is_vru_within_threshold = false;
    // track_id ==> object_type
    static std::map<uint64_t, uint8_t> object_type_map;
    static auto object_min_dis = 0.0;
    static auto oboject_min_dis_type = 0;
    auto& info = MREG_VAL_GET(cp_apa_planning_info);
    static bool np_truck_failsafe_status = false;
    bool warning_flag = false;
    MFF_FOR_START (const auto& object : data->perception_fusion_objects_data) {
        if(object.available) {
            if (CM(IsVRUWithinWarningDistance)(object)) {
                is_vru_within_threshold = true;
            }
            if(object.type_info.traffic_barrier_type.value == 13 || object.type_info.traffic_barrier_type.value == 15){
                warning_flag = true;
            }
            MREG_VAL_GET(traffic_barrier_etc_type) = warning_flag;
            JsonReader reader(object.extra_json, JsonLib::kYYJson);
            reader.Get<bool>("truck_failsafe_status", np_truck_failsafe_status, false);
            if(np_truck_failsafe_status == true && MREG_VAL_GET(truck_failsafe_status_flag) == false){
                MREG_VAL_GET(truck_failsafe_status_flag) = true;
            } else if (np_truck_failsafe_status == false){
                MREG_VAL_GET(truck_failsafe_status_flag) = false;
            }
            if((MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x4 || MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x5) &&
                (info.lane_borrow_warning_type == 1  || info.lane_borrow_warning_type == 2) && !info.barrier_id_list.empty()){
                    MFF_FOR_START(auto& barrier_id_list:info.barrier_id_list){
                        if(barrier_id_list == object.track_id){
                            if(object_min_dis > object.relative_position.x || object_min_dis == 0){
                                object_min_dis = object.relative_position.x;
                                oboject_min_dis_type = object.type_info.type.value;
                            }
                             MFF_LOG_INFO("warning_msg: object_min_dis: %f ;id ,type: %d traffic_barrier_type%d, vru_type%d",
                        object.relative_position.x,object.type_info.type.value,object.type_info.traffic_barrier_type.value,object.type_info.vru_type.value);
                        }
                        MFF_FOR_END

                }
                bool avoid_vehicles_flag = false;
                static auto wanring_msg_active = 0 ;
                if (oboject_min_dis_type == 1 || oboject_min_dis_type == 2 || oboject_min_dis_type == 3){
                    avoid_vehicles_flag = true;
                } else {
                    avoid_vehicles_flag = false;
                }
                static bool update_warning_msg_flag = false;

                if(avoid_vehicles_flag == true && MREG_VAL_GET(current_timestamp_s) - wanring_msg_active > 10 ){
                    if(oboject_min_dis_type == 1){
                        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({31, MSG_PRIOR.at(31)});
                        MFF_LOG_INFO("warning_msg: send msg 31 ");
                    } else if (oboject_min_dis_type == 2){
                        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({24, MSG_PRIOR.at(24)});
                        MFF_LOG_INFO("warning_msg: send msg 24 ");
                    } else if ( oboject_min_dis_type == 3){
                         MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({16, MSG_PRIOR.at(16)});
                        MFF_LOG_INFO("warning_msg: send msg 16 ");
                    }
                    if(update_warning_msg_flag == false){
                        wanring_msg_active = MREG_VAL_GET(current_timestamp_s);
                        update_warning_msg_flag = true;
                    }

                } else if (MREG_VAL_GET(current_timestamp_s) - wanring_msg_active > 10){
                    update_warning_msg_flag = false;

                }


            } else {
                object_min_dis = 0.0;
                oboject_min_dis_type = 0.0;
            }
            if ((object.type_info.type.value == 3 &&
                object.type_info.traffic_barrier_type.value == 1) ||
                (object.type_info.type.value == 2 && object.type_info.vru_type.value == 1)) {
                TMAS::msf_define::ObjectInfoStruct hmi_object = {};
                hmi_object.ID = object.track_id;
                hmi_object.Position.x_f = object.relative_position.x;
                hmi_object.Position.y_f = object.relative_position.y;
                hmi_object.Position.z_f = object.relative_position.z;
                hmi_object.ObjectHeading = (object.relative_heading_yaw) * 180 / M_PI;
                if (hmi_object.ObjectHeading > 180.0) {
                    hmi_object.ObjectHeading -= 360.0;
                } else if (hmi_object.ObjectHeading < -180.0) {
                    hmi_object.ObjectHeading += 360.0;
                }
                hmi_object.RelativeVelocity.x_f = object.relative_velocity.x;
                hmi_object.RelativeVelocity.y_f = object.relative_velocity.y;
                if(object.crash_risk_ttc > 0 && object.crash_risk_ttc <= 1.0){
                    hmi_object.CrashRisk = 1;
                }else if(object.crash_risk_ttc > 1 && object.crash_risk_ttc < 2.0){
                    hmi_object.CrashRisk = 4;
                }else{
                    hmi_object.CrashRisk = 0;
                }
                static uint8_t crash_risk = 0;
                if(crash_risk != hmi_object.CrashRisk){
                    MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"SmoothObject CrashRisk:(%d), object TTC(%f)",hmi_object.CrashRisk,object.crash_risk_ttc);
                }
                crash_risk = hmi_object.CrashRisk;
                if (object.type_info.type.value == 3 &&
                    object.type_info.traffic_barrier_type.value == 1) {
                    hmi_object.ObjectType = 0x3;
                    hmi_object.ObjectSubtype = 0x1;
                } else if (object.type_info.type.value == 2 && object.type_info.vru_type.value == 1) {
                    hmi_object.ObjectType = 0x2;
                    hmi_object.ObjectSubtype = 0x1;
                }
                hmi_cone_list.emplace_back(hmi_object);
                MFF_LOG_DEBUG("%s cone info: %lu, %f, %f, %f:", __FUNCTION__, hmi_object.ID,
                            hmi_object.Position.x_f, hmi_object.Position.y_f,
                            hmi_object.ObjectHeading);

                // if there is a vru(pedestrain) ahead
                const auto& config = CFG_GET(pilot);
                const auto& veh_config = MREG_VAL_GET(vehicle_param);
                float origin_to_front_bumper =
                    veh_config.vehicle_length - veh_config.distance_from_rear_bumper_to_rear_axle;
                if (object.type_info.type.value == 2 && object.type_info.vru_type.value == 1 &&
                    object.relative_position.x >= origin_to_front_bumper &&
                    object.relative_position.x <=
                        (origin_to_front_bumper + config.min_vru_lon_dis_in_standstill) &&
                    std::fabs(object.relative_position.y) <= config.min_vru_lat_dis_in_standstill) {
                    MREG_VALMEM_SET(obstacle_info, has_vru_ahead, true);
                }
            }
            TMAS::msf_define::ObjectInfoStruct hmi_object = {};
            hmi_object.ID = object.track_id;
            hmi_object.Position.x_f = object.relative_position.x;
            hmi_object.Position.y_f = object.relative_position.y;
            hmi_object.Position.z_f = object.relative_position.z;
            hmi_object.Shape.height = object.shape.height;
            hmi_object.Shape.length = object.shape.length;
            hmi_object.Shape.width = object.shape.width;

            hmi_object.ObjectHeading = (object.relative_heading_yaw) * 180 / M_PI;
            if (hmi_object.ObjectHeading > 180.0) {
                hmi_object.ObjectHeading -= 360.0;
            } else if (hmi_object.ObjectHeading < -180.0) {
                hmi_object.ObjectHeading += 360.0;
            }
            hmi_object.RelativeVelocity.x_f = object.relative_velocity.x;
            hmi_object.RelativeVelocity.y_f = object.relative_velocity.y;
            hmi_object.CrashRisk = (object.crash_risk_ttc > 0 && object.crash_risk_ttc <= 1.0) ? 1 : 0;
            static uint8_t crash_risk = 0;
            if(crash_risk != hmi_object.CrashRisk){
                MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"[HMI] Object CrashRisk:(%d), object TTC(%f)",hmi_object.CrashRisk,object.crash_risk_ttc);
            }
            crash_risk = hmi_object.CrashRisk;
            hmi_object.ObjectType = object.type_info.type.value;
            if (object.type_info.type.value == 1) {  // vehicle
                if (object.type_info.vehicle_type.value == 1) {
                    if (object.type_info.vehicle_sub_type.value == 4) {
                        hmi_object.ObjectSubtype = 4;  // SUV
                    } else {
                        hmi_object.ObjectSubtype = 2;  // unknown car
                    }
                } else if (object.type_info.vehicle_type.value == 2) {
                    hmi_object.ObjectSubtype = 7;  // unknown truck
                } else if (object.type_info.vehicle_type.value == 3) {
                    hmi_object.ObjectSubtype = 19;  // unknown bus
                }
                if(IsObjectInROIArea(object.relative_position)){
                    if(object_type_map.count(hmi_object.ID)){
                        hmi_object.ObjectSubtype = object_type_map[hmi_object.ID];
                        MFF_LOG_DEBUG("%s, find old object_type_map add OD ID %ld, type %d x %f y %f", __FUNCTION__,
                                        hmi_object.ID, hmi_object.ObjectSubtype, hmi_object.Position.x_f, hmi_object.Position.y_f);
                    }else{
                        object_type_map[hmi_object.ID] = hmi_object.ObjectSubtype;
                        MFF_LOG_DEBUG("%s, add new object_type_map add OD ID %ld, type %d x %f y %f", __FUNCTION__,
                                        hmi_object.ID, hmi_object.ObjectSubtype, hmi_object.Position.x_f, hmi_object.Position.y_f);
                    }
                }else{
                    auto iter = object_type_map.find(hmi_object.ID);
                    if(iter != object_type_map.end()){
                        object_type_map.erase(iter);
                        MFF_LOG_DEBUG("%s, object %ld x %f y %f out of range, drop it!", __FUNCTION__, hmi_object.ID, hmi_object.Position.x_f, hmi_object.Position.y_f);
                    }
                }
            } else if (object.type_info.type.value == 2) {  // vru
                if (object.type_info.vru_type.value == 1) {
                    hmi_object.ObjectSubtype = 1;
                } else if (object.type_info.vru_type.value == 2) {
                    if (object.type_info.vru_sub_type.value == 6) {
                        hmi_object.ObjectSubtype = 6;  // RIDER_MANUAL_BICYCLIST
                    } else if (object.type_info.vru_sub_type.value == 7) {
                        hmi_object.ObjectSubtype = 7;  // NO_RIDER_MANUAL_BICYCLIST
                    } else if (object.type_info.vru_sub_type.value == 8) {
                        hmi_object.ObjectSubtype = 8;  // RIDER_ELECTRIC_BICYCLIST
                    } else if (object.type_info.vru_sub_type.value == 9) {
                        hmi_object.ObjectSubtype = 6;  // hack to RIDER_MANUAL_BICYCLIST due to ICM < --  NO_RIDER_ELECTRIC_BICYCLIST
                    } else {
                        hmi_object.ObjectSubtype = 5; // unknown bicyclist
                    }
                } else if (object.type_info.vru_type.value == 3) {
                    hmi_object.ObjectSubtype = 12;
                }
            }

            // ProcessObjectLaneInfo(object);
            // ProcessCornerCollisionWarning(object, hmi_corners);

            hmi_object.VehicleBlinkLightEnum = 0;
            hmi_object.VehicleBrakeLightTypeEnum = 0;
            // record the object distance, and then filter out the far ones
            float dist = sqrt(pow(object.relative_position.x, 2) + pow(object.relative_position.y, 2));
            object_distance_list.emplace_back(object.track_id, dist);
            hmi_object_list.push_back(hmi_object);
            soa_dataupload_list.emplace_back(dist, hmi_object);

            // if there is a car ahead
            const auto& config = CFG_GET(pilot);
            const auto& veh_config = MREG_VAL_GET(vehicle_param);

            float origin_to_front_bumper =
                veh_config.vehicle_length - veh_config.distance_from_rear_bumper_to_rear_axle;
            const auto& info = CM(IsCurrentInUNPActiveState)() ? MREG_VAL_GET(unp_planning_info):
                            CM(IsCurrentInHNPActiveState)() ? MREG_VAL_GET(hnp_planning_info):
                                                                MREG_VAL_GET(cp_apa_planning_info);
            if (info.leading_object_type == 1 && info.leading_object_id == (int)(object.track_id)) {
                if (object.relative_position.x >= origin_to_front_bumper &&
                    object.relative_position.x <=
                        (config.car_ahead_max_lon_dis + origin_to_front_bumper) &&
                    std::fabs(object.relative_position.y) <= config.car_ahead_max_lat_dis) {
                    MREG_VALMEM_SET(obstacle_info, has_car_ahead, true);
                }
            }

            if (info.leading_object_id == (int)(object.track_id))
            {
                if (object.relative_position.x >= origin_to_front_bumper &&
                    object.relative_position.x <=(15 + origin_to_front_bumper) &&
                    std::fabs(object.relative_position.y) <= config.car_ahead_max_lat_dis){
                    MREG_VALMEM_SET(start_msg_info, has_car_ahead_8m, true);
                }
            }
            if (MREG_VALMEM_GET(start_msg_info, leading_object_id) == (int)(object.track_id) &&
                !MREG_VALMEM_GET(start_msg_info, get_stationary_object)) {
                float velocity = sqrt(pow(object.velocity.x, 2) + pow(object.velocity.y, 2)) * 3.6;
                if(velocity > 0.3){
                    MFF_LOG_INFO("cipv is moving, get new track id.");
                    MREG_VALMEM_GET(start_msg_info, leading_object_id) = -1;
                }
            }

            if (MREG_VALMEM_GET(start_msg_info, leading_object_id) == (int)(object.track_id)) {
                MREG_VALMEM_SET(start_msg_info, get_track_object, true);
                MREG_VALMEM_SET(start_msg_info, get_stationary_object, true);
                bool is_static = true;
                if (object.relative_position.x >= origin_to_front_bumper &&
                    object.relative_position.x <= (MREG_VALMEM_GET(mff_config, manual_start_msg).front_car_distance + origin_to_front_bumper) &&
                    std::fabs(object.relative_position.y) <= 1.0) {
                    //condition_6_b
                    MREG_VALMEM_SET(start_msg_info, has_car_ahead, true);
                    float velocity = sqrt(pow(object.velocity.x, 2) + pow(object.velocity.y, 2)) * 3.6;
                    MREG_VALMEM_SET(start_msg_info, front_car_speed, velocity);
                    bool condition_6_b = ((MREG_VALMEM_GET(start_msg_info, front_car_speed) > 5.0) &&
                                            MREG_VALMEM_GET(start_msg_info, has_car_ahead));
                    if(!condition_6_b){
                        MREG_VALMEM_SET(start_msg_info, front_car_overspeed_start_timestamp_ns, NOW_NS);
                    }
                    //condition_6_c
                    if(velocity > 0.5){
                        is_static = false;
                    }
                    MFF_LOG_DEBUG("[StartMsg] current_static:%d.previous_static:%d.",
                                is_static, MREG_VALMEM_GET(start_msg_info, front_car_ahead_is_staic_previous_state));
                    if(!is_static &&
                            MREG_VALMEM_GET(start_msg_info, front_car_ahead_is_staic_previous_state)){
                        MREG_VALMEM_SET(start_msg_info, front_car_start, true);
                    }else if(is_static){
                        MREG_VALMEM_SET(start_msg_info, front_car_start, false);
                    }
                    if (MREG_VALMEM_GET(start_msg_info, front_car_start)){
                        MREG_VALMEM_SET(start_msg_info, front_car_start_timestamp_ns, NOW_NS);
                    }
                }
                MREG_VALMEM_GET(start_msg_info, front_car_ahead_is_staic_previous_state) = is_static;
                if ((CM(IsCurrentInUNPActiveState)() || CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)()) && CM(IsVehicleStationary)()){
                    if (object.relative_position.x >= origin_to_front_bumper &&
                        object.relative_position.x >=
                            (5.0 + origin_to_front_bumper) &&
                        std::fabs(object.relative_position.y) <= 1.0){
                        float velocity = sqrt(pow(object.velocity.x, 2) + pow(object.velocity.y, 2)) * 3.6;
                        if(velocity > 5.0){
                            MREG_VALMEM_SET(stand_still_msg_info, front_car_leaving, true);
                        }
                    }
                    if (object.relative_position.x >= origin_to_front_bumper &&
                        object.relative_position.x >=
                            (8.0 + origin_to_front_bumper) &&
                        std::fabs(object.relative_position.y) <= 1.0){
                            MREG_VALMEM_SET(stand_still_msg_info, front_car_over_distance, true);
                    }
                }
            }
        }
        MFF_FOR_END
    }
    

    if (!MREG_VALMEM_GET(start_msg_info, get_track_object) && CM(IsVehicleStationary)()){
        if(MREG_VALMEM_GET(cp_apa_planning_info, leading_object_id) != -1){
            MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag, "[StartMsg] Front car id is unknown, planning id: %d. record id: %d. will update record id.",
                        MREG_VALMEM_GET(cp_apa_planning_info, leading_object_id),
                        MREG_VALMEM_GET(start_msg_info, leading_object_id));
        }
        MREG_VALMEM_GET(start_msg_info, leading_object_id) = MREG_VALMEM_GET(cp_apa_planning_info, leading_object_id);
        MREG_VALMEM_SET(start_msg_info, front_car_ahead_is_staic_previous_state, false);
        MREG_VALMEM_SET(start_msg_info, front_car_start, false);
        MREG_VALMEM_SET(start_msg_info, has_car_ahead, false);
        MREG_VALMEM_SET(start_msg_info, front_car_overspeed_start_timestamp_ns, NOW_NS);
    }

    if (!((CM(IsCurrentInUNPActiveState)() || CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)()) && CM(IsVehicleStationary)())){
        MREG_VALMEM_SET(stand_still_msg_info, front_car_leaving, false);
        MREG_VALMEM_SET(stand_still_msg_info, front_car_over_distance, false);
    }

    if (hmi_object_list.size() > 0) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_objects_struct.TimeStamp =
            data->header.stamp / 1000000;  // ms
    }

    MFF_LOG_DEBUG("HMI 4 corners are: FL(%d), FR(%d), RL(%d), RR(%d)",
                  hmi_corners.FrtLeftObstacleDist.Enum_ObstableDist, hmi_corners.FrtRightObstacleDist.Enum_ObstableDist,
                  hmi_corners.RearLeftObstacleDist.Enum_ObstableDist, hmi_corners.RearRightObstacleDist.Enum_ObstableDist);

    if (is_vru_within_threshold) {
        if (!vru_warning_report.is_vru_nearby) {
            vru_warning_report.vru_nearby_start_time_ms = NOW_MS;
        }
        vru_warning_report.is_vru_nearby = true;
    } else {
        if (CM(IsVRUNeedWarning)()) {
            vru_warning_report.warning_end_time_ms = NOW_MS;
        }
        vru_warning_report.is_vru_nearby = false;
    }

    // sort the object list by distance
    std::sort(object_distance_list.begin(), object_distance_list.end(),
              [](std::pair<uint64_t, float>& a, std::pair<uint64_t, float>& b) {
                  return a.second < b.second;
              });
    std::set<uint64_t> to_be_removed;
    MFF_FOR_START (size_t idx = 0; idx < object_distance_list.size(); idx++) {
        if (idx >= 50) {
            to_be_removed.emplace(object_distance_list[idx].first);
            continue;
        }
        MFF_FOR_END
    }
    // remove the far ones
    if (to_be_removed.size() > 0) {
        MFF_FOR_START (auto itr = hmi_object_list.begin(); itr != hmi_object_list.end();) {
            if (to_be_removed.count(itr->ID) > 0) {
                itr = hmi_object_list.erase(itr);
            } else {
                ++itr;
            }
            MFF_FOR_END
        }
    }

    if(MREG_VAL_GET(IsInHighwayForFollowCpFlag).DurationForValid(static_cast<bool>(CM(IsInHighwayforFollowCar)()),5000)){
        MREG_VAL_GET(FollowCPReport).is_in_highway = true;
    } else if(!CM(IsInHighwayforFollowCar)()){
        MREG_VAL_GET(FollowCPReport).is_in_highway = false;
    }

      // 随心跟车筛选跟车目标,随心跟车开启后不再更新
    if(MREG_VAL_GET(FollowCPReport).follow_car_active == false && CM(IsFollowCpSwitchON)()){
        float follow_car_dis = 10000.0;
        MREG_VAL_GET(follow_object) = {};
        MFF_FOR_START(const auto& object : hmi_object_list){
            if (object.ObjectSubtype == 2 || object.ObjectSubtype == 4) {  // vehicle
                // 随心跟车判断可跟车目标
                if (object.Position.x_f > 0 && (object.Position.x_f < std::max(60.0 ,4.0 *(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS())))
                && object.Position.y_f > -1.25 && object.Position.y_f < 1.25 && (MFF_MCORE::IsStateCpStandby(MREG_VAL_GET(current_state)) ||
                MFF_MCORE::IsStateHnpStandby(MREG_VAL_GET(current_state)) || CM(IsCurrentInPilotActiveState)() ||
                MFF_MCORE::IsStateUnpStandby(MREG_VAL_GET(current_state))) &&  MREG_VAL_GET(FollowCPReport).is_gostraight == true && MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type) !=1)
                {
                    MFF_LOG_INFO("[FollowCP] follow car track id is %ld",object.ID);
                    float temp_follow_car_dis = std::sqrt(object.Position.x_f * object.Position.x_f + object.Position.y_f * object.Position.y_f);
                    if(temp_follow_car_dis < follow_car_dis){
                        follow_car_dis = temp_follow_car_dis;
                        MREG_VAL_GET(follow_object) = object;
                    }
                } else if (object.Position.x_f > std::max(60.0 ,4.0 *(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS())) && MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.follow_object_id == object.ID
                        && CM(IsFollowCpSwitchON)()){
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x12);
                MFF_LOG_INFO("[FollowCP] send msg 0x12 ");
                } else if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.follow_object_id == object.ID && CM(IsFollowCpSwitchON)() && MREG_VAL_GET(FollowCPReport).is_gostraight == false){
                     MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x12);
                } else if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.follow_object_id == object.ID && CM(IsFollowCpSwitchON)() && (object.Position.y_f < -1.25 || object.Position.y_f > 1.25)){
                    MFF_LOG_INFO("[FollowCP] send msg 0x12 ");
                    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x12);
                }

            }  else if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.follow_object_id == object.ID && (object.ObjectSubtype != 2 || object.ObjectSubtype != 4) && CM(IsFollowCpSwitchON)()){
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x13);
                MFF_LOG_INFO("object.ObjectSubtype %d",object.ObjectSubtype);
                MFF_LOG_INFO("[FollowCP] send msg 0x13 ");
            }
            MFF_FOR_END
        }
    }


    // 判断跟车id是否还在可显示范围内
    MREG_VAL_GET(FollowCPReport).is_followcar_exist  = false;
    MFF_FOR_START(auto& object : hmi_object_list){
        // 防止跟车急刹跑后方，一般不会出现
        //MFF_LOG_INFO("0806 followcar : MREG_VAL_GET(follow_object).ID %ld,object.ID %ld,Position %f,",MREG_VAL_GET(follow_object).ID,object.ID,object.Position.x_f);
        if(MREG_VAL_GET(follow_object).ID == object.ID && object.Position.x_f >= 0 && CM(IsFollowCpSwitchON)()){
            object.FollowAbility = 0;
            MREG_VAL_GET(FollowCPReport).is_followcar_exist  = true;
            //实时更新跟车目标信息
            MREG_VAL_GET(follow_object) = object;
        }
        else{
            object.FollowAbility = 1;
        }
        MFF_FOR_END
    }
    const auto& cp_info = MREG_VAL_GET(cp_apa_planning_info);
    if(MREG_VAL_GET(FollowCPReport).is_followcar_exist == true && CM(IsCurrentInFollowCPActiveState)()){
        if ((MREG_VAL_GET(follow_object).Position.y_f >= 7 || MREG_VAL_GET(follow_object).Position.y_f <= -7) &&
        ((cp_info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) ||
                 (cp_info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT))){
                    MREG_VAL_GET(FollowCPReport).is_followcar_out_of_range = true;
                    MFF_LOG_INFO("is_followcar_out_of_range true");
        } else if (MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) < 10 && abs(MREG_VAL_GET(follow_object).ObjectHeading) > 75 && CM(IsCurrentInFollowCPActiveState)()
         && MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 30){
            MREG_VAL_GET(FollowCPReport).is_followcar_out_of_range = true;
            MFF_LOG_INFO("is_followcar_out_of_range true 1");
        }
    } 

    std::sort(soa_dataupload_list.begin(), soa_dataupload_list.end(),
              [](std::pair<float, TMAS::msf_define::ObjectInfoStruct>& a,
                 std::pair<float, TMAS::msf_define::ObjectInfoStruct>& b) { return a.first < b.first; });

    // keep the 1st ~ 6th data
    soa_dataupload_list.resize(6);
    data_object_periodic.Obj0ID = soa_dataupload_list[0].second.ID;
    data_object_periodic.Obj0Style = soa_dataupload_list[0].second.ObjectType;
    data_object_periodic.Obj0CrashRisk = soa_dataupload_list[0].second.CrashRisk;
    data_object_periodic.Obj0LatDistance = soa_dataupload_list[0].second.Position.y_f;
    data_object_periodic.Obj0LongDistance = soa_dataupload_list[0].second.Position.x_f;
    data_object_periodic.Obj0LatSpd = soa_dataupload_list[0].second.RelativeVelocity.y_f;
    data_object_periodic.Obj0LongSpd = soa_dataupload_list[0].second.RelativeVelocity.x_f;
    data_object_periodic.Obj0Heading = soa_dataupload_list[0].second.ObjectHeading;

    data_object_periodic.Obj1ID = soa_dataupload_list[1].second.ID;
    data_object_periodic.Obj1Style = soa_dataupload_list[1].second.ObjectType;
    data_object_periodic.Obj1CrashRisk = soa_dataupload_list[1].second.CrashRisk;
    data_object_periodic.Obj1LatDistance = soa_dataupload_list[1].second.Position.y_f;
    data_object_periodic.Obj1LongDistance = soa_dataupload_list[1].second.Position.x_f;
    data_object_periodic.Obj1LatSpd = soa_dataupload_list[1].second.RelativeVelocity.y_f;
    data_object_periodic.Obj1LongSpd = soa_dataupload_list[1].second.RelativeVelocity.x_f;
    data_object_periodic.Obj1Heading = soa_dataupload_list[1].second.ObjectHeading;

    data_object_periodic.Obj2ID = soa_dataupload_list[2].second.ID;
    data_object_periodic.Obj2Style = soa_dataupload_list[2].second.ObjectType;
    data_object_periodic.Obj2CrashRisk = soa_dataupload_list[2].second.CrashRisk;
    data_object_periodic.Obj2LatDistance = soa_dataupload_list[2].second.Position.y_f;
    data_object_periodic.Obj2LongDistance = soa_dataupload_list[2].second.Position.x_f;
    data_object_periodic.Obj2LatSpd = soa_dataupload_list[2].second.RelativeVelocity.y_f;
    data_object_periodic.Obj2LongSpd = soa_dataupload_list[2].second.RelativeVelocity.x_f;
    data_object_periodic.Obj2Heading = soa_dataupload_list[2].second.ObjectHeading;

    data_object_periodic.Obj3ID = soa_dataupload_list[3].second.ID;
    data_object_periodic.Obj3Style = soa_dataupload_list[3].second.ObjectType;
    data_object_periodic.Obj3CrashRisk = soa_dataupload_list[3].second.CrashRisk;
    data_object_periodic.Obj3LatDistance = soa_dataupload_list[3].second.Position.y_f;
    data_object_periodic.Obj3LongDistance = soa_dataupload_list[3].second.Position.x_f;
    data_object_periodic.Obj3LatSpd = soa_dataupload_list[3].second.RelativeVelocity.y_f;
    data_object_periodic.Obj3LongSpd = soa_dataupload_list[3].second.RelativeVelocity.x_f;
    data_object_periodic.Obj3Heading = soa_dataupload_list[3].second.ObjectHeading;

    data_object_periodic.Obj4ID = soa_dataupload_list[4].second.ID;
    data_object_periodic.Obj4Style = soa_dataupload_list[4].second.ObjectType;
    data_object_periodic.Obj4CrashRisk = soa_dataupload_list[4].second.CrashRisk;
    data_object_periodic.Obj4LatDistance = soa_dataupload_list[4].second.Position.y_f;
    data_object_periodic.Obj4LongDistance = soa_dataupload_list[4].second.Position.x_f;
    data_object_periodic.Obj4LatSpd = soa_dataupload_list[4].second.RelativeVelocity.y_f;
    data_object_periodic.Obj4LongSpd = soa_dataupload_list[4].second.RelativeVelocity.x_f;
    data_object_periodic.Obj4Heading = soa_dataupload_list[4].second.ObjectHeading;

    data_object_periodic.Obj5ID = soa_dataupload_list[5].second.ID;
    data_object_periodic.Obj5Style = soa_dataupload_list[5].second.ObjectType;
    data_object_periodic.Obj5CrashRisk = soa_dataupload_list[5].second.CrashRisk;
    data_object_periodic.Obj5LatDistance = soa_dataupload_list[5].second.Position.y_f;
    data_object_periodic.Obj5LongDistance = soa_dataupload_list[5].second.Position.x_f;
    data_object_periodic.Obj5LatSpd = soa_dataupload_list[5].second.RelativeVelocity.y_f;
    data_object_periodic.Obj5LongSpd = soa_dataupload_list[5].second.RelativeVelocity.x_f;
    data_object_periodic.Obj5Heading = soa_dataupload_list[5].second.ObjectHeading;
}

void ProcessMapODDInfo(const std::shared_ptr<maf_hdmap::ODDData>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_SET(MAF_ODDInfo, *data);
    const auto& config = MREG_VAL_GET(mff_config);
    // ==================== FOR HNP =====================
    if(CM(IsCurrentInHNPActiveState)()){
        static int32_t prev_hnp_odd_distance_m = 0;
        int32_t distance_m = config.pilot.odd.hnp_odd_warning_distance_m +
                            config.pilot.odd.hnp_odd_quit_distance_m;  // 200 + 75
        int32_t hnp_odd_level_2_warning_distance_m = config.pilot.odd.hnp_odd_level_2_warning_distance_m +
                            config.pilot.odd.hnp_odd_quit_distance_m;  // 100 + 75
        int32_t min_distance = INT32_MAX;
        bool is_hnp_to_unp_need_warning = false;
        const auto distance_threshold = static_cast<int>(config.pilot.unp_hnp_switch.hnp_to_unp_odd_warning_distance_m);
        const auto ttc_threshold = static_cast<int>(config.pilot.unp_hnp_switch.hnp_to_unp_odd_warning_ttc_s * MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
        const int warning_distance = std::max(distance_threshold, ttc_threshold);
        const auto& ignore_odd_close_type_list = CFG_GET( pilot.odd.ignore_odd_close_type_list);
        MFF_FOR_START (const auto& iter : data->odd_events) {
            // ODD_HNP_MINUS = 121, ODD_UNP_MINUS = 122, HIGHWAY = 202, HDMAP = 203, Landtopo = 204  URBAN = 201
            if (iter.distance > 0 && iter.distance < min_distance && iter.type.value != 106 &&
                std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(iter.type.value)) == ignore_odd_close_type_list.end()) {
                min_distance = iter.distance;
                MFF_LOG_DEBUG("ProcessMapODDInfo HNP iter.type.value %d min_distance %d",iter.type.value, min_distance);
            }
            if(iter.type.value == maf_hdmap::ODDType::URBAN && iter.distance <= warning_distance && iter.distance > 0){
                is_hnp_to_unp_need_warning = true;
            }
            MFF_FOR_END
        }
        auto hnp_odd_distance_m = min_distance;  // For 统一写法
         // 75m-125m（0108关闭）  报警3s 可打断后面  125m-175m  3s报警
        int32_t odd_interrupt_warning_distance_m = config.pilot.odd.hnp_odd_level_2_warning_distance_m / 2 +
                            config.pilot.odd.hnp_odd_quit_distance_m;   // 100 / 2 +75
        static uint64_t hnp_odd_hmi_warning_level_start_timestamp_ms = 0;
        if(hnp_odd_distance_m <= hnp_odd_level_2_warning_distance_m && prev_hnp_odd_distance_m > hnp_odd_level_2_warning_distance_m){
            hnp_odd_hmi_warning_level_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        }
        // if(hnp_odd_distance_m <= odd_interrupt_warning_distance_m && prev_hnp_odd_distance_m > odd_interrupt_warning_distance_m){
        //     hnp_odd_hmi_warning_level_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        // }
        if (hnp_odd_distance_m > distance_m && !is_hnp_to_unp_need_warning) {
            MREG_VAL_SET(is_odd_warned, 0);
        } else {
            if(hnp_odd_distance_m <= hnp_odd_level_2_warning_distance_m){
                if(MREG_VAL_GET(is_odd_warned) < 6){   // level_2只发3帧数据
                    MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.NOAExitLongtRltvDist) = static_cast<float>(config.pilot.odd.hnp_odd_level_2_warning_distance_m);
                    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 14);
                    MREG_VAL_GET(is_odd_warned) += 1;
                    MFF_LOG_INFO("Approaching map_odd LEVEL_2, %d m remaining!!", hnp_odd_distance_m);
                }
                if(MREG_VAL_GET(current_timestamp_ms) <= hnp_odd_hmi_warning_level_start_timestamp_ms + config.pilot.odd.hnp_odd_level_2_warning_sec * SEC_TO_MS){
                    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
                    MFF_LOG_INFO("odd map SEND HMI_WARNING 2");
                }else if( 2 == MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi) &&
                    MREG_VAL_GET(current_timestamp_ms) > hnp_odd_hmi_warning_level_start_timestamp_ms + config.pilot.odd.hnp_odd_level_2_warning_sec * SEC_TO_MS &&
                    MREG_VAL_GET(current_timestamp_ms) <= hnp_odd_hmi_warning_level_start_timestamp_ms + (config.pilot.odd.hnp_odd_level_2_warning_sec + 1) * SEC_TO_MS
                    ){
                    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
                    MFF_LOG_INFO("odd map SEND HMI_WARNING 0");
                }
            }
            else if (MREG_VAL_GET(is_odd_warned) < 3) {
                MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.NOAExitLongtRltvDist) = is_hnp_to_unp_need_warning ? static_cast<int>((warning_distance / 5 + 1) * 5 ) :
                                static_cast<float>(config.pilot.odd.hnp_odd_warning_distance_m);
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 14);
                MFF_LOG_INFO("Approaching map_odd LEVEL_1, %d m remaining!!", hnp_odd_distance_m);
                MREG_VAL_GET(is_odd_warned) += 1;
            }
        }
        prev_hnp_odd_distance_m = hnp_odd_distance_m;
    }

    // ==================== FOR UNP =====================
    // static int8_t distance_for_Uturn_flag = 0;
    // static int64_t distance_for_Uturn_time = 0;
    static bool too_close_to_left_border_in_no_marking_lane_flag = false;
    static int8_t distance_for_130_flag = 0;
    static auto distance_for_130_time = 0;
    // ODD process for warning
    const auto& info = MREG_VAL_GET(unp_planning_info);
    auto& ddld_unp_odd_distance_m = MREG_VAL_GET(ddld_unp_odd_distance_m);
    auto& hdmap_unp_odd_distance_m = MREG_VAL_GET(hdmap_unp_odd_distance_m);
    int32_t odd_warning_distance_m = config.pilot.odd.unp_odd_level_1_warning_distance_m +
                        config.pilot.odd.unp_odd_quit_distance_m;  // 200 + 75
    int32_t unp_odd_level_2_warning_distance_m = config.pilot.odd.unp_odd_level_2_warning_distance_m +
                        config.pilot.odd.unp_odd_quit_distance_m;  // 100 + 75
    int32_t ddld_distance_to_odd_end = INT32_MAX;
    uint32_t ddld_min_odd_type = UINT32_MAX;
    int32_t hdmap_distance_to_odd_end = INT32_MAX;
    uint32_t hdmap_min_odd_type = UINT32_MAX;
    bool is_unp_to_hnp_need_warning = false;
    const auto unp_to_hnp_distance_threshold = config.pilot.unp_hnp_switch.unp_to_hnp_odd_warning_distance_m;
    const auto &odd_events = MREG_VALMEM_GET(MAF_ODDInfo, odd_events);
    MFF_FOR_START(const auto& odd: odd_events){
        // 针对SD来的掉头ODD进行数据检查
        // if((odd.id == 100) && odd.type.value == 106){
        //     if(distance_for_Uturn_flag == 0 && odd.distance > CFG_GET( pilot.odd.unp_odd_for_u_trun_m)) {
        //         distance_for_Uturn_flag = 1;
        //         distance_for_Uturn_time = MREG_VAL_GET(current_timestamp_ms);
        //     } else if (distance_for_Uturn_flag == 1 && MREG_VAL_GET(current_timestamp_ms) - distance_for_Uturn_time > CFG_GET( pilot.odd.unp_odd_for_u_trun_time)){
        //         if(odd.distance < ddld_distance_to_odd_end){
        //             ddld_distance_to_odd_end = odd.distance;
        //             ddld_min_odd_type = odd.type.value;
        //         }
        //         if(odd.distance < hdmap_distance_to_odd_end){
        //             hdmap_distance_to_odd_end = odd.distance;
        //             hdmap_min_odd_type = odd.type.value;
        //         }
        //     }
        // }  else {
            // TODO: @cz: only for ddld unp temp
            const auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
            auto& sd_unp_open_odd_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.sd_unp_open_odd_type_list);
            auto it = std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), 20); 
            if((MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 == 1 || MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 == 2) &&
                it == sd_unp_open_odd_type_list.end()){
                sd_unp_open_odd_type_list.push_back(20);
                MFF_LOG_INFO(" sd_unp_open_odd_type_list add 20");
            } else if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 != 1 && MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 != 2){
                
                if (it != sd_unp_open_odd_type_list.end()) {  
                    sd_unp_open_odd_type_list.erase(it);  
                    MFF_LOG_INFO(" sd_unp_open_odd_type_list delete 20");
                }  
            }
            if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                (std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), static_cast<int>(odd.type.value)) == sd_unp_open_odd_type_list.end()) &&
                odd.end_distance > 0 && odd.type.value != 50) {
                if(odd.distance < ddld_distance_to_odd_end){
                    ddld_distance_to_odd_end = odd.distance;
                    ddld_min_odd_type = odd.type.value;
                    MFF_LOG_DEBUG(" ddld_distance_to_odd_end %d,ddld_min_odd_type %d",ddld_distance_to_odd_end,ddld_min_odd_type);
                }
            }
            if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(odd.type.value)) == ignore_odd_close_type_list.end()) &&
                odd.end_distance > 0 && odd.type.value != 50) {
                if(odd.distance < hdmap_distance_to_odd_end){
                    hdmap_distance_to_odd_end = odd.distance;
                    hdmap_min_odd_type = odd.type.value;
                }
            }
            if (odd.type.value == maf_hdmap::ODDType::HIGHWAY && odd.distance <= - unp_to_hnp_distance_threshold &&
                odd.distance > - (config.pilot.unp_hnp_switch.unp_to_hnp_odd_warning_distance_m + config.pilot.odd.unp_odd_level_1_warning_distance_m) &&
                CM(IsHasExitedRamp)()) {
                // is_unp_to_hnp_need_warning = true;   SDNP下线该文言
            }
        // }
        if (CM(IsCurrentInUNPActiveState)() && odd.type.value == 201 && info.too_close_to_left_border_in_no_marking_lane == true && too_close_to_left_border_in_no_marking_lane_flag == false){
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x4);
            too_close_to_left_border_in_no_marking_lane_flag = true;
            MFF_LOG_INFO("NP Msg :Send msg 4");
        } else if (info.too_close_to_left_border_in_no_marking_lane == false){
            too_close_to_left_border_in_no_marking_lane_flag = false;
        }




         if (CM(IsCurrentInUNPActiveState)() && odd.type.value == 201 && MREG_VAL_GET(truck_failsafe_status_flag) == true){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({47, MSG_PRIOR.at(47)});
            MFF_LOG_INFO("NP Msg :Send msg 47");
        }

        if (odd.type.value == 130){
            if(distance_for_130_flag == 0  && odd.distance > 0  && odd.distance < 100 && CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(current_timestamp_ms) - distance_for_130_time > 1800 * SEC_TO_MS){
                MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({34, MSG_PRIOR.at(34)});
                distance_for_130_time = MREG_VAL_GET(current_timestamp_ms);
                distance_for_130_flag = 1;
                MFF_LOG_INFO("send msg 0x34");
            } else if (odd.distance > 100 ) {
                distance_for_130_flag = 0;
            }
        }
        if(9 == odd.type.value && odd.distance < CFG_GET( pilot.odd.unp_odd_service_area_distance_m) && odd.distance > 0.0){
            MREG_VAL_GET(is_near_service_area_odd) = true;
            MFF_LOG_INFO("Near Service Area Odd!!! odd type %d distance %d",odd.type.value, odd.distance);
        }
        if(9 == odd.type.value){
            MFF_LOG_DEBUG("every cycle Near Service Area Odd!!! odd type %d distance %d",odd.type.value, odd.distance);
        }

        //获取105 106的dis
        if(CM(IsCurrentInUNPActiveState)() && 105 == odd.type.value){
            MREG_VAL_GET(roundabout_dis) = odd.distance;
            MREG_VAL_GET(roundabout_end_dis) = odd.end_distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        if(CM(IsCurrentInUNPActiveState)() && 106 == odd.type.value){
            MREG_VAL_GET(uturn_dis) = odd.distance;
            MREG_VAL_GET(uturn_end_dis) = odd.end_distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        int32_t odd_2_dis = INT32_MAX;
        int32_t odd_3_dis = INT32_MAX;
        int32_t odd_7_dis = INT32_MAX;
        int32_t odd_9_dis = INT32_MAX;

        if(CM(IsCurrentInUNPActiveState)() && 2 == odd.type.value){
            odd_2_dis = odd.distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        if(CM(IsCurrentInUNPActiveState)() && 3 == odd.type.value){
            odd_3_dis = odd.distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        if(CM(IsCurrentInUNPActiveState)() && 7 == odd.type.value){
            odd_7_dis = odd.distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        if(CM(IsCurrentInUNPActiveState)() && 9 == odd.type.value){
            odd_9_dis = odd.distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }

        MREG_VAL_GET(unp_to_mrc_odd_dis) = std::min(std::min(odd_2_dis, odd_3_dis),std::min(odd_7_dis, odd_9_dis));

        if(CM(IsCurrentInUNPActiveState)() && 131 == odd.type.value){
            MREG_VAL_GET(unp_odd_131_dis) = odd.distance;
            MFF_LOG_DEBUG("odd type %d distance %d end_distance %d",odd.type.value, odd.distance, odd.end_distance);
        }


        MFF_FOR_END
    }
    // 检测是不是在路口内 检测是不是距离分流点
    ddld_unp_odd_distance_m = CalculateUNPOddDistance(ddld_distance_to_odd_end, ddld_min_odd_type);
    hdmap_unp_odd_distance_m = CalculateUNPOddDistance(hdmap_distance_to_odd_end, hdmap_min_odd_type);
    auto unp_odd_distance_m = CM(IsCurrentInHDMAPUNPActiveState)() ? hdmap_unp_odd_distance_m:
                                CM(IsCurrentInDDLDUNPActiveState)() ? ddld_unp_odd_distance_m :
                                std::min(ddld_unp_odd_distance_m, hdmap_unp_odd_distance_m);
    if(unp_odd_distance_m < config.pilot.odd.unp_odd_quit_distance_m){
        // distance_for_Uturn_flag = 0;
        // distance_for_Uturn_time = 0;
    }
    if(CM(IsCurrentInUNPActiveState)()){
        static int32_t prev_unp_odd_distance_m = 0;
        // 75m-125m（0108关闭）  报警3s 可打断后面  125m-175m  3s报警
        int32_t odd_interrupt_warning_distance_m = config.pilot.odd.unp_odd_level_2_warning_distance_m / 2 +
                            config.pilot.odd.unp_odd_quit_distance_m;   // 100 / 2 +75
        static uint64_t unp_odd_hmi_warning_level_start_timestamp_ms = 0;
        if(unp_odd_distance_m <= unp_odd_level_2_warning_distance_m && prev_unp_odd_distance_m > unp_odd_level_2_warning_distance_m){
            unp_odd_hmi_warning_level_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        }
        // if(unp_odd_distance_m <= odd_interrupt_warning_distance_m && prev_unp_odd_distance_m > odd_interrupt_warning_distance_m){
        //     unp_odd_hmi_warning_level_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        // }
        static bool has_dec_cruis_speed = false;
        if (unp_odd_distance_m > odd_warning_distance_m && !is_unp_to_hnp_need_warning) {
            MREG_VAL_SET(is_odd_warned, 0);
            has_dec_cruis_speed = false;
        } else {
            if(unp_odd_distance_m > 0 && unp_odd_distance_m <= unp_odd_level_2_warning_distance_m){
                if(MREG_VAL_GET(is_odd_warned) < 6){   // level_2只发3帧数据
                    MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.NOAExitLongtRltvDist) = static_cast<float>(config.pilot.odd.unp_odd_level_2_warning_distance_m);
                    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 14);
                    MREG_VAL_GET(is_odd_warned) += 1;
                    MFF_LOG_INFO("Approaching map_odd LEVEL_2, %d m remaining!!", unp_odd_distance_m);
                }
                if(MREG_VAL_GET(current_timestamp_ms) <= unp_odd_hmi_warning_level_start_timestamp_ms + config.pilot.odd.unp_odd_level_2_warning_sec * SEC_TO_MS){
                    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 2);
                    MFF_LOG_INFO("odd map SEND HMI_WARNING 2");
                }else if( 2 == MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi) ){
                    MREG_VALMEM_SET(mpilot_report, hmi_warning_hmi, 0);
                    MFF_LOG_INFO("odd map SEND HMI_WARNING 0");
                }
            }
            else if (unp_odd_distance_m > 0 && MREG_VAL_GET(is_odd_warned) < 3) {
                MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.NOAExitLongtRltvDist) = static_cast<float>(config.pilot.odd.unp_odd_level_1_warning_distance_m);
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 14);
                MFF_LOG_INFO("Approaching map_odd LEVEL_1, %d m remaining!!", unp_odd_distance_m);
                MREG_VAL_GET(is_odd_warned) += 1;
                if(unp_odd_distance_m <= odd_warning_distance_m){
                    int16_t cruise_speed_limit = MREG_VAL_GET(cruise_speed) == -1 ?
                                                    MREG_VAL_GET(target_speed_last) : MREG_VAL_GET(cruise_speed);
                    if (cruise_speed_limit > config.pilot.unp.near_unp_dest_max_cruise_speed_kph &&
                        !has_dec_cruis_speed) {
                            MREG_VAL_GET(cruise_speed) = -1;
                            auto& current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
                            auto target_speed = static_cast<uint8_t>(std::floor((cruise_speed_limit - 10)));
                            target_speed = clamp(target_speed, config.pilot.unp.unp_min_cruise_speed_kph, config.pilot.unp.unp_max_cruise_speed_kph);
                            SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
                            MFF_LOG_INFO("Dec Speed 10 base speed limit because of ODD destination!");
                            has_dec_cruis_speed = true;
                    }
                }
            }
        }
        prev_unp_odd_distance_m = unp_odd_distance_m;
     } else {
        // distance_for_Uturn_flag = 0;
        // distance_for_Uturn_time = 0;
        too_close_to_left_border_in_no_marking_lane_flag = false;
        MREG_VAL_GET(truck_failsafe_status_flag) = false;
         distance_for_130_flag = 0;
    }
}

void ProcessSimplifiedRoadData(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if(CM(IsCurrentInUNPActiveState)() && CM(IsCurrentDrivingOnHighway)()){
        JsonReader reader(data->frame_id, JsonLib::kYYJson);
        JsonReader metainfo ;
        reader.Get<JsonReader>("meta", metainfo);
        std::string sourceinfo = "";
        metainfo.Get<std::string>("source", sourceinfo);
        if(sourceinfo == "hq-mapApi"){
            std::vector<JsonReader> path_road_info;
            reader.Get<std::vector<JsonReader>>("path_road_ids", path_road_info);
            std::vector<uint64_t> path_road_id_list;
            uint64_t road_id;
            MFF_FOR_START(auto& path_road:path_road_info){
                path_road.Get<uint64_t>("id", road_id);
                path_road_id_list.push_back(road_id);
                MFF_FOR_END
            }
    
            auto& simplifieddata_info = MREG_VAL_GET(simplified_data_report);
            simplifieddata_info.clear();
            std::vector<mff::ep33l::main::SimplifiedData> simplifieddata_info1;
            std::vector<JsonReader> roads_info;
            reader.Get<std::vector<JsonReader>>("roads", roads_info);
            MFF_FOR_START(auto& roads:roads_info){
                SimplifiedData simplifieddata{};
                uint64_t roads_id;
                JsonReader road_info;
                std::vector<JsonReader> curvature_info;
                roads.Get<JsonReader>("road_id", road_info);
                road_info.Get<uint64_t>("id", simplifieddata.id);
                auto it = std::find(path_road_id_list.begin(),path_road_id_list.end(),simplifieddata.id);
                if (it != path_road_id_list.end()) {
                    roads.Get<double>("length", simplifieddata.length_value);
                    roads.Get<std::vector<JsonReader>>("curvatures",curvature_info);
                    MFF_FOR_START(auto& curvature:curvature_info){
                    double start_offset_value = 0.0;
                    double value = 0.0;
                    curvature.Get<double>("start_offset",start_offset_value);
                    curvature.Get<double>("value",value);
                    simplifieddata.curvature_list.push_back(start_offset_value);
                    simplifieddata.curvature_list_value.push_back(value);
                    MFF_FOR_END
                }
                simplifieddata_info1.push_back(simplifieddata);
            }
            MFF_FOR_END
            }
            MFF_FOR_START(auto& pathroadid:path_road_id_list){
                MFF_FOR_START(auto& simplifieddata:simplifieddata_info1){
                if(pathroadid == simplifieddata.id){
                    simplifieddata_info.push_back(simplifieddata);
                }
                MFF_FOR_END
                }
            MFF_FOR_END
            }
   
        }
    }
    
    
    

}

void ProcessHMIIMUData(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MFF_MCORE::ProcessHMIIMUData(data);
    // if (NOW_NS - data->stamp > 300000000) return;
    auto& imu_report = MREG_VAL_GET(sensor_service_info_report);

    auto& soa_imu_data = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).imu_sensor.imu_data_struct;
    auto& data_ipd_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic;

    soa_imu_data.TimeStamp = imu_report.report_timestamp_ns;
    soa_imu_data.AccelerationX = imu_report.accx;
    soa_imu_data.AccelerationY = imu_report.accy;
    soa_imu_data.AccelerationZ = imu_report.accz;
    soa_imu_data.AngularRateX = imu_report.gyrox;
    soa_imu_data.AngularRateY = imu_report.gyroy;
    soa_imu_data.AngularRateZ = imu_report.gyroz;

    data_ipd_periodic.AngularRateXsecinfo = imu_report.gyrox;
    data_ipd_periodic.AngularRateZsecinfo = imu_report.gyroz;
    data_ipd_periodic.AngularRateYsecinfo = imu_report.gyroy;
}

void ProcessCFDIFdrStatus(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::vector<JsonReader> event_info;
    std::string cfdi_fdr_status_tmp = "";
    uint8_t cfdi_fdr_status_flag = 0;
    reader.Get<std::vector<JsonReader>>("data.data.events", event_info);
    MFF_FOR_START(size_t i = 0 ;i < event_info.size(); i++){
        event_info[i].Get<std::string>("status",cfdi_fdr_status_tmp,"");
        if(cfdi_fdr_status_tmp == "waiting" || cfdi_fdr_status_tmp == "dumping"){
            cfdi_fdr_status_flag = 1;
            break;
        }
        MFF_FOR_END
    }
    MREG_VAL_GET(cfdi_fdr_status) = cfdi_fdr_status_flag;
}


void ProcessCFDIFclSstatus(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::vector<JsonReader> event_info;
    std::string cfdi_fcl_status_tmp = "";
    uint8_t cfdi_fcl_status_flag = 0;
    reader.Get<std::vector<JsonReader>>("data.data.events", event_info);
    MFF_FOR_START(size_t i = 0 ;i < event_info.size(); i++){
        event_info[i].Get<std::string>("status",cfdi_fcl_status_tmp,"");
        if(cfdi_fcl_status_tmp == "waiting" || cfdi_fcl_status_tmp == "uploading"){
            cfdi_fcl_status_flag = 1;
            break;
        }
        MFF_FOR_END
    }
    MREG_VAL_GET(cfdi_fcl_status) = cfdi_fcl_status_flag;

}

void ProcessLowFrequencyPDU(const std::shared_ptr<TMAS::msf_hmi::LowFreqCanPdu>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if(MREG_VALMEM_GET(vehvarconfig,CE_14) == 0x17){
        data->LdspcOpenSts = 0x00;
    }
    uint32_t current_chosen_code = data->TgtParkingChosed;
    auto& target_code = MREG_VAL_GET(chosen_parking_slot_code);
    if (current_chosen_code > 0 && current_chosen_code < 9 && target_code != current_chosen_code) {
        target_code = current_chosen_code;
        auto& using_code_map = MREG_VAL_GET(using_parking_slot_code_map);
        if (using_code_map.find(target_code) != using_code_map.end()) {
            MREG_VAL_SET(chosen_parking_slot_id, using_code_map[target_code]);
            const auto& hmi_parking_slot_list =
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.ParkingSpcList;
            MFF_FOR_START (const auto& slot : hmi_parking_slot_list) {
                if (slot.ParkngSpcID != MREG_VAL_GET(chosen_parking_slot_id))
                    continue;
                else {
                    if (slot.ParkngSpcSts == 3) {
                        MREG_VALMEM_SET(wlc_report, is_wlc_selected, true);
                    } else {
                        MREG_VALMEM_SET(wlc_report, is_wlc_selected, false);
                    }
                    break;
                }
                MFF_FOR_END
            }
            // write the chosen code back to HMI as a confirmation
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI = target_code;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID =
                target_code;
        } else {
            MREG_VAL_SET(chosen_parking_slot_id, 0);
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI = 0;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.TargetParkingSpcID = 0;
            MFF_LOG_ERROR("The chosen code couldn't match to a slot id... how come?");
        }
        MFF_LOG_INFO("Received chosen parking slot, and code is %d, and track id is %d.",
                     target_code, using_code_map[target_code]);
    }
    if (1 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        3 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        4 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        5 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        6 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
        7 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts) {
        MREG_VAL_SET(last_wiping_time, NOW_MUNIT);
    }

    bool high_wiper_on = 
        (6 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts); 
    if (!high_wiper_on) {
        MREG_VAL_SET(last_high_level_wiping_time_ns, NOW_NS);
    }

    if ((1 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         2 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         3 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         4 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         5 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         6 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts ||
         7 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts) &&
        0 == data->FrtWiperMdSts) {
        MREG_VAL_SET(last_wiper_on_to_off_stamp_us, NOW_US);
    } else if (0 == MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts &&
               (1 == data->FrtWiperMdSts || 2 == data->FrtWiperMdSts || 3 == data->FrtWiperMdSts ||
                4 == data->FrtWiperMdSts || 5 == data->FrtWiperMdSts || 6 == data->FrtWiperMdSts ||
                7 == data->FrtWiperMdSts)) {
        MREG_VAL_SET(last_wiper_off_to_on_stamp_us, NOW_US);
    }

    if (CM(IsDriverPresent)()) {
        MREG_VALMEM_SET(apa_time_counter, driver_absent_start_timestamp_ms, NOW_MS);
    }

    // VceCntrl_CriSpdValu set 3 frames when value is valid, then turns to default 255
    if (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_CriSpdValu < 255 &&
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_CriSpdValu !=
            MREG_VAL_GET(cruise_speed_via_voice)) {
        // disable befor 0815
        // TriggerEvent("SetCruiseSpeedByVoice");
    }
    // VceCntrl_DistanLevl set 3 frames when value is valid, then turns to default 0
    if (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl < 7 &&
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl != 0 &&
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl !=
            MREG_VAL_GET(cruise_distance_via_voice)) {
        // disable befor 0815
        // TriggerEvent("SetCruiseDistanceByVoice");
    }

    if (!MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn &&
        !MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn) {
        MREG_VAL_SET(beam_light_on_timestamp, NOW_MUNIT);
    }

    MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) = data;
    MFF_LOG_DEBUG(
        "%s is called!!!, Door: BntOpenSts is %d, LdspcOpenSts is %d, DrvrDoorOpenSts is %d, "
        "FrtPsngDoorOpenSts is %d, RLDoorOpenSts is %d, RRDoorOpenSts is %d, LIGHT: "
        "DipdBeamLghtOn is %d, MainBeamLghtOn is %d, RevsLghtOn is %d,AirSuspension: "
        "SCMSusLvlCtrlFlrSts is %d, SCMSusLvlCtrlHghtSts is %d, RrFogLghtOn is %d ,FrtWiperMdSts is %d ",
        __FUNCTION__, data->BntOpenSts, data->LdspcOpenSts, data->DrvrDoorOpenSts,
        data->FrtPsngDoorOpenSts, data->RLDoorOpenSts, data->RRDoorOpenSts, data->DipdBeamLghtOn,
        data->MainBeamLghtOn, data->RevsLghtOn, data->SCMSusLvlCtrlFlrSts,
        data->SCMSusLvlCtrlHghtSts,data->RrFogLghtOn,data->FrtWiperMdSts);

    if (CM(IsWiperOn)()) {
        MREG_VAL_SET(last_wiper_check_true_stamp, NOW_MUNIT);
    }
    MREG_VAL_SET(cruise_speed_via_voice, MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_CriSpdValu);
    MREG_VAL_SET(cruise_distance_via_voice,
                 MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl);
    // MREG_VAL_GET(HMI)->set_is_bonnet_open(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BntOpenSts != 0);
    // MREG_VAL_GET(HMI)->set_is_trunk_open(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LdspcOpenSts != 0);
    // MREG_VAL_GET(HMI)->set_is_driver_door_open(
    //     MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DrvrDoorOpenSts != 0);
    // MREG_VAL_GET(HMI)->set_is_front_passenger_door_open(
    //     MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtPsngDoorOpenSts != 0);
    // MREG_VAL_GET(HMI)->set_is_rear_left_door_open(
    //     MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLDoorOpenSts != 0);
    // MREG_VAL_GET(HMI)->set_is_rear_right_door_open(
    //     MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RRDoorOpenSts != 0);
    MREG_VAL_GET(HMI)->set_hod_detection_sts(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->HODDetnSts);

    if (CM(IsCurrentInMappingActiveState)() && !MREG_VALMEM_GET(lpnp_report, sent_mapping_finsh_cmd) &&
       (CM(IsLPNPFinishMappingCmd)() || CM(IsLPNPMappOverDistance)() || CM(IsLPNPMappingActiveOvertime)())){
        // stop mapping
            MFF_LOG_INFO("[MFF] =>StopMapping triggered ..\n")
            MFF_MCORE::SendRequestToOnlineMapping((uint8_t)maf_system_manager::SysLPNPMappingCommand::FINISH);
            MREG_VALMEM_GET(lpnp_report, sent_mapping_finsh_cmd) = true;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_end.x_f = MREG_VAL_GET(road_edge_pose).x;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_end.y_f = MREG_VAL_GET(road_edge_pose).y;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_path_pnt_end.z_f = MREG_VAL_GET(road_edge_pose).z; 
            MFF_LOG_INFO("Send Mapping End Point.");
    }
    if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLSAmbtLghtLvl >= MREG_VALMEM_GET(mff_config, ihc_adaptor).min_light_intensity){
        MREG_VAL_GET(last_dark_time_ns) = NOW_NS;
    }
    MREG_VALMEM_GET(lpnp_report, pre_RembBldMapResp) = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal) -> RembBldMapResp;
}


void ProcessDMZRecorderStatus(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::string dmz_recorder_status_tmp = "";
    reader.Get<std::string>("status", dmz_recorder_status_tmp, "");
    if(dmz_recorder_status_tmp == "waiting" || dmz_recorder_status_tmp == "dumping"){
        MREG_VAL_GET(dmz_recorder_status) = 1;
    } else {
        MREG_VAL_GET(dmz_recorder_status) = 0;
    }
}

void ProcessDMZFclStatus(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::string dmz_fcl_status_tmp = "";
    reader.Get<std::string>("status", dmz_fcl_status_tmp, "");
    if(dmz_fcl_status_tmp == "uploading"){
        MREG_VAL_GET(dmz_fcl_status) = 1;
    } else {
        MREG_VAL_GET(dmz_fcl_status) = 0;
    }

}

void ProcessCPPlanningInfo(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    constexpr uint8_t REAL_UINT8_MAX = UINT8_MAX;
    constexpr uint32_t REAL_UINT32_MAX = UINT32_MAX;
    // if (NOW_NS - data->stamp > 300000000) return;
    auto& info = MREG_VAL_GET(cp_apa_planning_info);
    info.report_timestamp_ns = data->stamp;

    JsonReader reader(data->frame_id, JsonLib::kYYJson);
     bool can_through_intersection = 0;
    reader.Get("lane_line_disappear_info.can_through_intersection", can_through_intersection, false);
    if (can_through_intersection && (CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInNPActiveState)())) {
        info.can_through_intersection = true;
        info.last_can_through_intersection_timestamp_ns = NOW_NS;
    } else {
        info.can_through_intersection = false;
    }
    // read generic data types ...
    // reader.Get("lane_line_disappear_info.can_through_intersection", info.can_through_intersection, false);
    reader.Get("acc_safely_info.need_takeover", info.acc_safety_need_takeover);
    reader.Get<uint8_t>("lateral_dodge_info.direction", info.dodge_direction, UINT8_MAX);
    reader.Get("lateral_dodge_info.object_id", info.dodge_object_id, UINT32_MAX);
    reader.Get<uint8_t>("lateral_dodge_info.object_type", info.dodge_object_type, UINT8_MAX);

    reader.Get<uint8_t>("lateral_dodge_DLP.truck_overlap_slower",
                             info.truck_overlap_signal, 0);
    reader.Get("lateral_dynamic_dodge_info.object_id", info.dynamic_dodge_object_id, REAL_UINT32_MAX);
    reader.Get("lateral_dynamic_dodge_info.direction", info.dynamic_dodge_direction, REAL_UINT8_MAX);
    reader.Get("lateral_static_dodge_info.object_id", info.static_dodge_object_id, REAL_UINT32_MAX);
    reader.Get("lateral_static_dodge_info.direction", info.static_dodge_direction, REAL_UINT8_MAX);

    reader.Get<uint32_t>("cutin_info.object_id", info.cutin_object_id, UINT32_MAX);
    reader.Get<uint8_t>("cutin_info.object_type", info.cutin_object_type, UINT8_MAX);

    reader.Get<uint8_t>("lane_change_info.type", info.lane_change_type, UINT8_MAX);
    if (info.lane_change_status != UINT8_MAX) {
        MREG_VAL_SET(last_cpp_lanechange_status, info.lane_change_status);
    }
    reader.Get<uint8_t>("lane_change_info.status", info.lane_change_status, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.condition_detail", info.lane_change_condition_detail, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.direction", info.lane_change_direction,
                             UINT8_MAX);
    reader.Get<int32_t>("lane_change_info.trigger_reason",
                             info.lane_change_trigger_reason, -1);
    reader.Get<uint8_t>("lane_change_info.condition",
                             info.lane_change_condition_status, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.fail_reason", info.lane_change_fail_reason,
                             UINT8_MAX);
    // MFF_LOG_INFO("cp_apa_planning_info:timestamp:%lu,frame_id:%s,parsed fail_reason is :%d",
    // data->stamp,
    //           data->frame_id.c_str(), (int)info.lane_change_fail_reason);

    static uint64_t lane_chang_msg_timer = 0;
    if((MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x4 || MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x5) &&
    info.lane_change_trigger_reason == 6  &&  ((info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING) ||
                 (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::READY)
                 && (lane_chang_msg_timer == 0 || (MREG_VAL_GET(current_timestamp_ms) - lane_chang_msg_timer > 10 * SEC_TO_MS ))){
                    MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({8, MSG_PRIOR.at(8)});
                    lane_chang_msg_timer = MREG_VAL_GET(current_timestamp_ms);
                    MFF_LOG_INFO("CP_lane_change : send msg wanring 0x8");
                }
    bool merge_main_road_flag = false;
    if((MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x4 || MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) == 0x5) &&
    info.lane_change_trigger_reason == 3  &&  (info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING)){
                    merge_main_road_flag = true;
                } else {
                    merge_main_road_flag = false;
                }
     if(MREG_VAL_GET(merge_main_road_cooling).SendWithCoolDown(merge_main_road_flag,10*SEC_TO_MS)){
            MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({5, MSG_PRIOR.at(5)});
            MFF_LOG_INFO("CP_lane_change : send msg wanring 0x5");
        }
    reader.Get("rcw_info.is_active", info.rcw_is_active, false);
    reader.Get("rcw_info.is_trigger", info.rcw_is_triggered, false);
    reader.Get<uint8_t>("rcw_info.reason", info.rcw_triggered_reason, UINT8_MAX);
    reader.Get("rlw_info.is_active", info.rlw_is_active, false);
    reader.Get("rlw_info.is_trigger", info.rlw_is_triggered, false);
    reader.Get("rlw_info.reason", info.rlw_triggered_reason, REAL_UINT8_MAX);

    reader.Get("plw_info.is_active", info.plw_is_active, false);
    reader.Get("plw_info.is_trigger", info.plw_is_triggered, false);
    reader.Get("plw_info.reason", info.plw_triggered_reason, REAL_UINT8_MAX);
    reader.Get("follow_stop_info.cipv_lost", info.cipv_lost, false);
    reader.Get("follow_stop_info.is_stop", info.is_follow_stopped, false);
    reader.Get("follow_start_info.is_start", info.is_follow_started, false);
    reader.Get("follow_start_info.ready_to_go", info.start_notice, false);
    if (info.is_follow_stopped && !info.is_follow_started && CM(IsCurrentInActiveState)()) {
        info.last_follow_stop_timestamp_ns = NOW_NS;
    }
    reader.Get<int>("leadone_info.object_id", info.leading_object_id, -1);
    reader.Get<int>("leadone_info.object_type", info.leading_object_type, -1);
    reader.Get<uint8_t>("lane_borrow_info.warning_type", info.lane_borrow_warning_type, 0);
    reader.Get<std::vector<uint64_t>>("cl_nudge_agent_info.agent_list", info.barrier_id_list, std::vector<uint64_t>());
    reader.Get("longitudinal_planning_info.plan_acc", info.longitudinal_acc, 0.0);
    

    // odd_degrade_info
    reader.Get("odd_degrade_info.should_degrade", info.should_degrade, false);

    if(info.lane_borrow_warning_type !=0){
        MFF_LOG_INFO("CP_lane_change: lane_borrowarning_type %d",info.lane_borrow_warning_type);
    }

//  // 接口转到/msd/planning/plan中 20231102 maf4.1
//     reader.Get<uint8_t>("wlc_info.approaching", info.parking_wlc_slot, 0);
//     if(info.parking_wlc_slot != 2){
//         MREG_VALMEM_SET(wlc_report, wlc_entering_parking_slot_start_time_ms, NOW_MS);
//     }
//  //new for apa parking out
//     reader.Get<uint32_t>("available_park_out_direction", info.available_park_out_direction, UINT32_MAX);
//     reader.Get<uint32_t>("recommend_park_out_direction", info.recommend_park_out_direction, UINT32_MAX);

//     if(info.available_park_out_direction !=UINT32_MAX || info.recommend_park_out_direction !=  UINT32_MAX){
//         MFF_LOG_INFO("recv available_park_out_direction:%u, recommend_park_out_direction:%u",
//                     info.available_park_out_direction, info.recommend_park_out_direction);

//         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
//            ((info.available_park_out_direction & 0x40) == 64 ? 1 : 0 ) ;

//         if((info.recommend_park_out_direction & 0x40) == 64){
//             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts = 0x2;
//         }

//         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
//            ((info.available_park_out_direction & 0x100) == 256 ? 1 : 0 ) ;

//         if((info.recommend_park_out_direction & 0x100) == 256){
//             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts = 0x2;
//         }

//     }

//     static bool isAvailableParkoutDir = false;
//     bool checkDir = (info.available_park_out_direction !=UINT32_MAX) && (info.available_park_out_direction != 0) &&
//                     (info.available_park_out_direction != 1024);
//     if(true == MREG_VAL_GET(parkout_dir_need_debounce) &&
//         (MREG_VAL_GET(current_timestamp_ms) - MREG_VAL_GET(parkout_dir_debounce_start_time_ms)  >
//                                 CFG_GET(max_parkout_dir_debounce_time_ms))){
//                                     MREG_VAL_SET(parkout_dir_need_debounce, false);
//      }

//     if(checkDir != isAvailableParkoutDir){
//         isAvailableParkoutDir = checkDir;
//         MREG_VAL_SET(available_parkout_dir_flag, isAvailableParkoutDir);
//         if(false == checkDir){
//             MREG_VAL_SET(parkout_dir_need_debounce, true);
//             MREG_VAL_SET(parkout_dir_debounce_start_time_ms, NOW_MS);
//         }
//         else{
//             MREG_VAL_SET(parkout_dir_need_debounce, false);
//         }
//     }

    /*
    static bool isAvailableParkoutDir = false;
    bool checkDir = (info.available_park_out_direction !=UINT32_MAX) && ((info.available_park_out_direction & 0x3C7) != 0);
    if(true == MREG_VAL_GET(parkout_dir_need_debounce) &&
        (MREG_VAL_GET(current_timestamp_ms) - MREG_VAL_GET(parkout_dir_debounce_start_time_ms)  >
                                CFG_GET( max_parkout_dir_debounce_time_ms))){
                                    MREG_VAL_SET(parkout_dir_need_debounce, false);
     }

    if(checkDir != isAvailableParkoutDir){
        isAvailableParkoutDir = checkDir;
        MREG_VAL_SET(available_parkout_dir_flag, isAvailableParkoutDir);
        if(false == checkDir){
            MREG_VAL_SET(parkout_dir_need_debounce, true);
            MREG_VAL_SET(parkout_dir_debounce_start_time_ms, NOW_MS);
        }
        else{
            MREG_VAL_SET(parkout_dir_need_debounce, false);
        }
    }
    */

    int value;
    reader.Get("pass_intersection_info.follow_flag", value, 0);
    // info.is_follow_in_intersection = (value == 1);
    if (value == 1 && CM(IsCurrentInPilotActiveState)()) {
        info.is_follow_in_intersection = true;
        info.last_intersection_follow_timestamp_ns = NOW_NS;
        // if (reader.HasKey("leadone_info")) {
        // }
        if(reader.HasKey("leadone_info")){
             info.intersection_leading_object_id = info.leading_object_id;
        }
    } else {
        info.is_follow_in_intersection = false;
    }

    reader.Get("degradation.mode", info.degradation_info.mode, -1);
    reader.Get("degradation.reason", info.degradation_info.reason, REAL_UINT8_MAX);
    MFF_LOG_DEBUG("ProcessCPPlanningInfo DegradationInfo: mode %d, reason %d", info.degradation_info.mode, info.degradation_info.reason);

    
    if (info.degradation_info.mode == 12){
        MFF_LOG_INFO("QuitFromPlanning, because of %d!!!", info.degradation_info.reason);
        TriggerEvent(mff::core::main::EVT_QuitFromPlanning);
    }

    reader.Get<int>("cone_bucket_stop_info.cone_bucket_warn_level",
                         info.cone_bucket_warn_level, 0);

    // process apa obstacle info
    reader.Get<int64_t>("cipv_info.id", info.apa_cipv_id, -1);
    reader.Get<double>("cipv_info.d_rel", info.apa_cipv_dis, 100.0);
    reader.Get<bool>("cipv_info.is_static", info.is_apa_cipv_static, true);
    //MFF不再判断动静态障碍物的阈值，均由planning处理阈值，避免两个模块阈值不统一造成无法退出暂停的情况
    //原MFF逻辑：id>0 && ((d_rel<0.5 && is_static) || (d_rel<1.5 && !is_static)) 认为有障碍物
    //planning根据障碍物规划距离，增加安全阈值后给出is_need_pause
    reader.Get<int>("cipv_info.is_need_pause", info.stopped_by_obstacle, 0);

    reader.Get<int>("cipv_info.block_signal_by_obstacle", info.block_signal_by_obstacle, 0);

    // 接口转到/msd/planning/plan中 20231102 maf4.1
    // reader.Get<double>("rpa_info.forward_distance", info.rpa_forward_dis, 100.0);
    // reader.Get<double>("rpa_info.backward_distance", info.rpa_backward_dis, 100.0);

    // 泊入时行人横穿，planning主动进暂停
    reader.Get<bool>("cipv_info.planning_active_pause", info.planning_active_pause, false);
    if (CM(IsNeedPauseByPlanning)()) {
        TriggerEvent(MFF_MCORE::EVT_RequestParkingPausedFromPlanning);
    }

    // warning level 0:default, 1:need warning, 2:need quit
    int cipv_lost_level = 0;
    reader.Get<int>("cipv_lost_info.warning_level", cipv_lost_level, 0);
    if (info.cipv_fn_trigger_timestamp_us == 0 && cipv_lost_level == 2) {
        info.cipv_fn_trigger_timestamp_us = NOW_US;
    }

    auto is_cur_obstacle_ahead_without_debounce =
        (info.stopped_by_obstacle == 1) && CM(IsVehicleStationary)();
    if (is_cur_obstacle_ahead_without_debounce) {
        MREG_VALMEM_SET(apa_time_counter, apa_obstacle_disappear_start_timestamp_ms,
                        MREG_VAL_GET(current_timestamp_ms));
    } else if (!CM(IsObstacleAhead)()) {
        // after 300ms(TBD) debounce if obstacle disappear
        MREG_VALMEM_SET(apa_time_counter, apa_obstacle_exist_start_timestamp_ms,
                        MREG_VAL_GET(current_timestamp_ms));
    }
    MFF_LOG_DEBUG("APA out is_need_pause:%d,IsObstacleAhead:%d,IsObstacleAheadOvertime:%d,disappear_starttime:%f,exist_starttime:%f.",
    info.stopped_by_obstacle,static_cast<bool>(CM(IsObstacleAhead)()),static_cast<bool>(CM(IsObstacleAheadOvertime)()),
    MREG_VALMEM_GET(apa_time_counter, apa_obstacle_disappear_start_timestamp_ms),
    MREG_VALMEM_GET(apa_time_counter, apa_obstacle_exist_start_timestamp_ms));

    if (!CM(IsCurrentInHNPActiveState)() && !CM(IsCurrentInUNPActiveState)()) {
        // process HMI data: lane change info
        auto& hmi_lane_change_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).lane_change.lan_cha_lane_change_info_struct;
        hmi_lane_change_info = {};
        if (info.lane_change_status != UINT8_MAX && CM(IsCurrentInPilotActiveState)()) {
            info.last_lane_change_timestamp_ns = data->stamp;
            hmi_lane_change_info.TimeStamp = data->stamp / 1000000;  // ms
            hmi_lane_change_info.LaneChngCndSts = info.lane_change_condition_status;
            MFF_LOG_DEBUG("%s, lane change status:%d", __FUNCTION__, (int)info.lane_change_status);
            if (info.lane_change_fail_reason != UINT8_MAX) {
                reader.Get<uint64_t>("lane_change_info.object_id",
                                          hmi_lane_change_info.LaneChngUnableId);
                uint8_t obj_type;
                reader.Get<uint8_t>("lane_change_info.object_type", obj_type,
                                         UINT8_MAX);
                if (obj_type != UINT8_MAX)
                    hmi_lane_change_info.LaneChngUnableRes = (obj_type == 1) ? 0x02 : 0x03;
            }
        }

        // process HMI data: avoiding info
        auto& hmi_avoiding_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
                .intelligent_avoiding.Int_avo_intelligent_avoiding_info_struct;
        hmi_avoiding_info = {};
        if (info.dodge_object_id != UINT32_MAX && CM(IsCurrentInPilotActiveState)() &&
            MREG_VAL_GET(current_timestamp_ns) >
                info.last_lane_change_timestamp_ns +
                    static_cast<uint64_t>(
                        CFG_GET(pilot.inhibit_avoiding_warning_after_lane_change_sec) *
                        SEC_TO_NS)) {
            hmi_avoiding_info.TimeStamp = data->stamp;
            hmi_avoiding_info.IntlgntAvdingResdId = info.dodge_object_id;
            hmi_avoiding_info.IntlgntAvdingWrnngDsp = info.dodge_direction == 0 ? 1 : 2;
            // 0: VRU, 1: Vehicle
            hmi_avoiding_info.IntlgntAvdingRes = (info.dodge_object_type == 1) ? 0x02 : 0x03;
        }

        auto& data_intlgnt_avoiding_sts =
            MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Intlgnt_Avding_Sts;
        data_intlgnt_avoiding_sts = {};
        if (info.dodge_object_id != UINT32_MAX && CM(IsCurrentInPilotActiveState)()) {
            data_intlgnt_avoiding_sts.IntlgntAvdingRes =
                (info.dodge_object_type == 1) ? 0x02 : 0x03;
            data_intlgnt_avoiding_sts.IntlgntAvdingWrnngDsp = info.dodge_direction == 0 ? 1 : 2;
        } else {
            data_intlgnt_avoiding_sts.IntlgntAvdingRes = 0;
            data_intlgnt_avoiding_sts.IntlgntAvdingWrnngDsp = 0;
        }

        // process HMI data: leadone car info
        auto& hmi_follow_car_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_follow_car_info_struct;
        auto& data_object_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Object_Periodic;
        hmi_follow_car_info = {};
        if (reader.HasKey("leadone_info") && CM(IsCurrentInActiveState)()) {
            hmi_follow_car_info.stHeader.timestamp.push_back(data->stamp / 1000000);
            reader.Get<uint64_t>("leadone_info.object_id",
                                      hmi_follow_car_info.FollowCarID);
            data_object_periodic.FollowCarID = hmi_follow_car_info.FollowCarID;
        } else {
            data_object_periodic.FollowCarID = 0;
        }
    }

    reader.Get<uint8_t>("rb_collision.level", info.rb_collision_level, 0);
    reader.Get<uint8_t>("rear_vehicle_collision.level", info.rear_vehicle_collision_level, 0);

    reader.Get<int32_t>("traffic_light_info.stop_line_id", info.traffic_light_stop_line_id, -1);
    reader.Get<int>("traffic_light_info.direction", info.traffic_light_direction, -1);
    MREG_VALMEM_GET(start_stop_reminder_report, planning_direction) = info.traffic_light_direction;
    static uint8_t warning_type = 0;
    reader.Get<uint8_t>("traffic_light_info.warning_type", warning_type, 0);
    info.traffic_light_warning_type = GetWarningType(warning_type);
    MREG_VALMEM_GET(start_stop_reminder_report, pre_warning_type) = MREG_VALMEM_GET(cp_apa_planning_info, traffic_light_warning_type);
    if(info.traffic_light_warning_type == 0){
        MREG_VALMEM_SET(start_stop_reminder_report, is_stop_line_red, false);
    }
    // if(CFG_GET( lpnp_enable)){
        reader.Get<bool>("get_take_over_point", info.get_take_over_point, false);
        // MFF_LOG_INFO("apa out get_take_over_point:%d. IsAPAParkingOutCanBeTakeover:%d.",
        //           info.get_take_over_point, (bool)CM(IsAPAParkingOutCanBeTakeover)());
    // }

    // follow status info
    reader.Get("follow_status_info.is_following_front_agent", info.is_following_front_agent, false);
    reader.Get("follow_status_info.target_follow_speed", info.target_follow_speed, 0.0);
    reader.Get("final_target_speed_info.final_target_speed", info.final_target_speed, 0.0);

    if(CM(IsCurrentInPilotActiveState)()){
        auto& hmi_trajectory_stop_point =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_info_struct;
        hmi_trajectory_stop_point.PlanningArray_.clear();
        std::vector<JsonReader> traj_points_arr;
        reader.Get<std::vector<JsonReader>>("trajectory_info.trajectory_points", traj_points_arr);
        size_t length = traj_points_arr.size() <= 41 ? traj_points_arr.size() : 41;
        MFF_LOG_DEBUG("%s, traj_points_arr length is %ld",__FUNCTION__, traj_points_arr.size());

        bool find_stop_point = false;
        MFF_FOR_START(int i = 10;i > 0; i--){
            TMAS::msf_define::PlanningStruct start_point;
            start_point.Point.x_f = -1 * i;
            start_point.Point.y_f = 0;
            start_point.Point.z_f = 0;
            hmi_trajectory_stop_point.PlanningArray_.emplace_back(start_point);
            MFF_FOR_END
        }
        MFF_FOR_START(size_t i = 0; i < length && !find_stop_point; ++i){
            TMAS::msf_define::PlanningStruct stop_point;
            traj_points_arr[i].Get<float>("x", stop_point.Point.x_f, 0.0);
            traj_points_arr[i].Get<float>("y", stop_point.Point.y_f, 0.0);

            if(!find_stop_point && almost_zero(stop_point.Point.x_f - info.trajectory_info_stop_point_x)){
            stop_point.Point.z_f = 1;
            find_stop_point = true;
            }else{
                stop_point.Point.z_f = 0;
            }
            // 轨迹线起点为后轴中心点，需要加上前保到后轴的距离
            stop_point.Point.x_f += (MREG_VAL_GET(vehicle_param).distance_from_front_bumper_to_front_axle + MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle);
            MFF_LOG_DEBUG("traj stop point x %f, soa stop point x %f ,soa stop point y %f ,soa stop point z %f", info.trajectory_info_stop_point_x, stop_point.Point.x_f,stop_point.Point.y_f,stop_point.Point.z_f);
            MFF_LOG_IF(DEBUG, stop_point.Point.z_f, "find stop point");
            hmi_trajectory_stop_point.TimeStamp = (uint64_t)MREG_VAL_GET(current_timestamp_ms);
            hmi_trajectory_stop_point.PlanningArray_.emplace_back(stop_point);
            MFF_FOR_END
        } 
        
    }

}

void ProcessHNPPlanningInfo(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->stamp > 300000000) return;
    auto& info = MREG_VAL_GET(hnp_planning_info);
    info.report_timestamp_ns = data->stamp;

    JsonReader reader(data->frame_id, JsonLib::kYYJson);;
    reader.Get("acc_safely_info.need_takeover", info.acc_safety_need_takeover);

    reader.Get<uint8_t>("lateral_dodge_info.direction", info.dodge_direction,
                              UINT8_MAX);
    reader.Get("lateral_dodge_info.object_id", info.dodge_object_id, UINT32_MAX);
    reader.Get<uint8_t>("lateral_dodge_info.object_type", info.dodge_object_type,
                              UINT8_MAX);
    reader.Get<uint8_t>("lateral_dodge_DLP.truck_overlap_slower",
                              info.truck_overlap_signal, 0);

    reader.Get("cutin_info.object_id", info.cutin_object_id, UINT32_MAX);
    reader.Get<uint8_t>("cutin_info.object_type", info.cutin_object_type, UINT8_MAX);

    reader.Get<uint8_t>("lane_change_info.type", info.lane_change_type, UINT8_MAX);
    if (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {
        MREG_VAL_SET(last_npp_lanechange_status, info.lane_change_status);
    }
    reader.Get<uint8_t>("lane_change_info.condition_detail", info.lane_change_condition_detail,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.status", info.lane_change_status,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.direction", info.lane_change_direction,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.left_status", info.left_lane_status,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.right_status", info.right_lane_status,
                              UINT8_MAX);
    reader.Get<int32_t>("lane_change_info.trigger_reason",
                              info.lane_change_trigger_reason, -1);
    reader.Get<uint8_t>("lane_change_info.condition",
                              info.lane_change_condition_status, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.fail_reason", info.lane_change_fail_reason,
                             UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.return_reason", info.lane_change_return_reason,
                             UINT8_MAX);
    reader.Get<bool>("lane_change_info.lc_return_flag", info.lane_change_return_flag,
                             false);
    reader.Get<uint32_t>("lane_change_info.hmi_lane_change_type", info.hmi_lane_change_type,
                             0);
    reader.Get<uint32_t>("lane_change_info.concrete_request_type", info.concrete_request_type,
                             0);
    reader.Get("lane_change_info.warning_in_merge_lc_flag", info.lane_change_warning_in_merge_lc_flag, false);
    reader.Get<uint8_t>("lane_change_info.act_return_reason_detail", info.act_return_reason_detail, 0);
    reader.Get<bool>("lane_change_info.is_merge_lc", info.is_merge_lc, false);
    reader.Get<bool>("lane_change_info.emergency_warning_in_merge_lc_flag", info.emergency_warning_in_merge_lc_flag, false);
    MFF_LOG_DEBUG("HNP emergency_warning_in_merge_lc_flag is %d",info.emergency_warning_in_merge_lc_flag);
    reader.Get<uint8_t>("merge_split_turn_signal", info.merge_split_turn_signal, 0);
    // MFF_LOG_INFO("cp_apa_planning_info:timestamp:%lu,frame_id:%s,parsed fail_reason is :%d",
    // data->stamp,
    //           data->frame_id.c_str(), (int)info.lane_change_fail_reason);
    reader.Get<int>("ramp_lane_change_info.total_lc_cnt", info.total_lc_count, 0);
    reader.Get<int>("ramp_lane_change_info.cur_lc_order", info.current_lc_order, 0);
    reader.Get("follow_start_info.ready_to_go", info.start_notice, false);
    if (info.lane_change_status == UINT8_MAX) {
        info.lane_change_start_timestamp_s = MREG_VAL_GET(current_timestamp_s);
    }

    reader.Get("rcw_info.is_active", info.rcw_is_active, false);
    reader.Get("rcw_info.is_trigger", info.rcw_is_triggered, false);
    reader.Get<uint8_t>("rcw_info.reason", info.rcw_triggered_reason, UINT8_MAX);
    reader.Get("function_info.function_exit_info",info.function_exit_info,(int8_t)0);

    reader.Get("follow_stop_info.is_stop", info.is_follow_stopped, false);
    reader.Get("follow_stop_info.cipv_lost", info.cipv_lost, false);
    reader.Get("follow_start_info.is_start", info.is_follow_started, false);
    if (info.is_follow_stopped && !info.is_follow_started && CM(IsCurrentInActiveState)()) {
        info.last_follow_stop_timestamp_ns = NOW_NS;
    }

    reader.Get<int>("leadone_info.object_id", info.leading_object_id, -1);
    reader.Get<int>("leadone_info.object_type", info.leading_object_type, -1);

    reader.Get("longitudinal_planning_info.plan_acc", info.longitudinal_acc, 0.0);

    reader.Get<int>("cone_bucket_stop_info.cone_bucket_warn_level",
                          info.cone_bucket_warn_level, 0);

    // process apa obstacle info
    if (reader.HasKey("cipv_info")) {
        int64_t apa_obstacle_id;
        reader.Get<int64_t>("cipv_info.id", apa_obstacle_id, -1);
        float apa_obstacle_rel_dist;
        reader.Get<float>("cipv_info.d_rel", apa_obstacle_rel_dist, 0.0);
        bool apa_obstacle_is_static;
        reader.Get<bool>("cipv_info.is_static", apa_obstacle_is_static, true);
    }
     if (reader.HasKey("function_info")) {
        int8_t hnp_function_exit_info;
        reader.Get("function_info.function_exit_info",info.function_exit_info,(int8_t)1);
        reader.Get("function_info.function_exit_info",hnp_function_exit_info,(int8_t)0);
        MREG_VAL_GET(hnp_function_exit_info) = hnp_function_exit_info;
    }
    // warning_level 0:default, 1:need warning, 2: need quit
    int cipv_lost_level = 0;
    reader.Get("cipv_lost_info.warning_level", cipv_lost_level, 0);
    if (info.cipv_fn_trigger_timestamp_us == 0 && cipv_lost_level == 2) {
        info.cipv_fn_trigger_timestamp_us = NOW_US;
    }
    if (CM(IsCurrentInHNPActiveState)()) {
         MFF_LOG_DEBUG("%s-1, lane change status:%d", __FUNCTION__, (int)info.lane_change_status);
        // process HMI data: lane change info
        auto& hmi_lane_change_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).lane_change.lan_cha_lane_change_info_struct;
        hmi_lane_change_info = {};
        if (info.lane_change_status != UINT8_MAX) {
            info.last_lane_change_timestamp_ns = data->stamp;
            hmi_lane_change_info.TimeStamp = data->stamp / 1000000;  // ms
            hmi_lane_change_info.LaneChngCndSts = info.lane_change_condition_status;
            MFF_LOG_DEBUG("%s-2, lane change status:%d", __FUNCTION__, (int)info.lane_change_status);
            if (info.lane_change_fail_reason != UINT8_MAX) {
                reader.Get<uint64_t>("lane_change_info.object_id",
                                           hmi_lane_change_info.LaneChngUnableId);
                uint8_t obj_type;
                reader.Get<uint8_t>("lane_change_info.object_type", obj_type,
                                          UINT8_MAX);
                if (obj_type != UINT8_MAX)
                    hmi_lane_change_info.LaneChngUnableRes = (obj_type == 1) ? 0x02 : 0x03;
            }
        } else {
            if (info.merge_split_turn_signal == 1 || info.merge_split_turn_signal == 2) {
                info.last_lane_change_timestamp_ns = data->stamp;
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr, 3);
            }
        }
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum,
        //                 static_cast<uint8_t>(info.total_lc_count));
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum,
        //                 static_cast<uint8_t>(info.current_lc_order));

        // process HMI data: avoiding info
        auto& hmi_avoiding_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
                .intelligent_avoiding.Int_avo_intelligent_avoiding_info_struct;
        hmi_avoiding_info = {};
        if (info.dodge_object_id != UINT32_MAX &&
            MREG_VAL_GET(current_timestamp_ns) >
                info.last_lane_change_timestamp_ns +
                    static_cast<uint64_t>(
                        CFG_GET(pilot.inhibit_avoiding_warning_after_lane_change_sec) *
                        SEC_TO_NS)) {
            hmi_avoiding_info.TimeStamp = data->stamp;
            hmi_avoiding_info.IntlgntAvdingResdId = info.dodge_object_id;
            hmi_avoiding_info.IntlgntAvdingWrnngDsp = info.dodge_direction == 0 ? 1 : 2;
            // 0: VRU, 1: Vehicle
            hmi_avoiding_info.IntlgntAvdingRes = (info.dodge_object_type == 1) ? 0x02 : 0x03;
        }

        // process HMI data: leadone car info
        auto& hmi_follow_car_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_follow_car_info_struct;
        auto& data_object_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).Object_Periodic;
        hmi_follow_car_info = {};
        if (reader.HasKey("leadone_info") && CM(IsCurrentInActiveState)()) {
            hmi_follow_car_info.stHeader.timestamp.push_back(data->stamp / 1000000);
            reader.Get<uint64_t>("leadone_info.object_id",
                                      hmi_follow_car_info.FollowCarID);
            data_object_periodic.FollowCarID = hmi_follow_car_info.FollowCarID;
        } else {
            data_object_periodic.FollowCarID = 0;
        }
    }

    // map_matched_info:
    reader.Get<float>("ramp_info.distance_to_ramp_start",
                            info.distance_to_ramp_start);
    reader.Get<float>("ramp_info.distance_to_ramp_end", info.distance_to_ramp_end);

    reader.Get<uint8_t>("map_matched_info.match_status", info.match_status);
    reader.Get<uint8_t>("map_matched_info.offroute_type", info.offroute_type);
    // 5 - ddld navi unmatch
    if(5 == info.match_status){
        MREG_VAL_GET(ddld_hnp_unmatch_inhibit_timestamp_s) = MREG_VAL_GET(current_timestamp_s);
    }
    MFF_LOG_DEBUG("match_status %d, ddld_hnp_unmatch_inhibit_timestamp_s %ld", info.match_status, MREG_VAL_GET(ddld_hnp_unmatch_inhibit_timestamp_s));
    reader.Get<uint64_t>("map_matched_info.lane_id", info.lane_id);
    reader.Get<uint64_t>("map_matched_info.road_id", info.road_id);
    reader.Get<uint16_t>("map_matched_info.ur_id", info.ur_id);
    reader.Get<uint32_t>("map_matched_info.tile_id", info.tile_id);
    reader.Get<uint32_t>("map_matched_info.road_count", info.road_count);
    reader.Get<bool>("map_matched_info.dir_reserved", info.dir_reserved);
    reader.Get<uint32_t>("map_matched_info.lanegroup_count", info.lanegroup_count);
    reader.Get<uint32_t>("map_matched_info.lane_count", info.lane_count);
    reader.Get<bool>("fault_diagnosis_info.has_fault",
              info.fault_diagnosis_info.has_fault, false);
    reader.Get<int>("fault_diagnosis_info.fault_type",
                              info.fault_diagnosis_info.fault_type);

    reader.Get<int>("virtual_lane_info.current_lane_info.lc_map_decision",
                          info.lc_map_decision, 0);
    reader.Get<double>("virtual_lane_info.current_lane_info.lc_map_decision_offset",
                             info.lc_map_decision_offset, -1.0);
    info.lane_types.clear();
    reader.Get<std::vector<uint8_t>>("virtual_lane_info.current_lane_info.clane_lane_types", info.lane_types);
    std::vector<JsonReader> lane_points_reader;
    reader.Get<std::vector<JsonReader>>("virtual_lane_info.current_lane_info.lane_point_position", lane_points_reader);
    info.lane_bus_flag = false;
    if(!info.lane_types.empty() && info.lane_types.size() == lane_points_reader.size()){
        if(!MREG_VAL_GET(pose_info).egopose_map.empty()){
            uint64_t nearest_egopose_us = MREG_VAL_GET(pose_info).egopose_map.crbegin()->first;
            std::set<int> index_set;

            MFF_FOR_START (size_t i = 0; i < lane_points_reader.size(); ++i){
                Point3D global_point(0.0, 0.0, 0.0);
                lane_points_reader[i].Get<double>("x", global_point[0], 0.0);
                lane_points_reader[i].Get<double>("y", global_point[1], 0.0);
                lane_points_reader[i].Get<double>("z", global_point[2], 0.0);
                Point3D local_point = BootToCar(global_point, nearest_egopose_us);
                if((local_point[0] > 0.0 && local_point.norm() < 80.0) || (local_point[0] < 0.0 && local_point.norm() < 20.0)){
                    index_set.insert(i);
                    MFF_LOG_DEBUG("local point x %f y %f z %f", local_point[0], local_point[1], local_point[2]);
                }
                MFF_FOR_END
            }

            int begin_index = *index_set.begin();
            int end_index = *index_set.end();
            MFF_LOG_DEBUG("lane_point_position size %ld begin_index %d, end_index %d!!",info.lane_types.size(), begin_index, end_index);
            MFF_FOR_START (int i = begin_index; i < end_index; ++i){
                if(info.lane_types[i] == 6){
                    info.lane_bus_flag = true;
                }
                MFF_FOR_END
            }
        }
    }else{
        MFF_LOG_DEBUG("clane_lane_types size is not equal to lane_point_position size!!");
    }
    reader.Get("virtual_lane_info.current_lane_info.order_id", info.order_id, 0);
    info.lc_map_decisions = reader.GetArrayInt("virtual_lane_info.all_lanes_info.lc_map_decisions");
    info.lc_map_decision_offsets =
                reader.GetArrayDouble("virtual_lane_info.all_lanes_info.lc_map_decision_offsets");


    if(CM(IsCurrentInHNPActiveState)()){
        // 错过最晚点报警 debounce 500ms
        static uint64_t lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_DEBUG("ProcessHNPPlanningInfo IsHnpLaneChangePointMissedTriggerWarning is %d", static_cast<bool>(CM(IsHnpLaneChangePointMissedTriggerWarning)()));
        if (info.lc_need_warning) {
            if (!CM(IsHnpLaneChangePointMissedTriggerWarning)() || info.lc_map_decision_offset < 0 ||
                info.lc_map_decision_offset > 1999 || CM(IsNPLaneChangeInhibitWarning)()) {
                info.lc_need_warning = false;
            }
            lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        } else {
            if (CM(IsHnpLaneChangePointMissedTriggerWarning)() &&
                !CM(IsNPLaneChangeInhibitWarning)()) {
                // info.lc_need_warning = true;
            }else{
                lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            }
            if(MREG_VAL_GET(current_timestamp_ms) > lane_change_missed_warning_start_timestamp_ms + 500){
                info.lc_need_warning = true;
                MFF_LOG_WARN("[HNP-LaneChangeWarning] warning start time %ld, warning flag %d", lane_change_missed_warning_start_timestamp_ms, info.lc_need_warning);
            }
        }

    }

    reader.Get<float>("virtual_lane_info.current_lane_info.split_merge_dist",
                            info.split_merge_dist, 0.0);
    reader.Get<int>("virtual_lane_info.current_lane_info.split_merge_type",
                            info.split_merge_type, 0);
    reader.Get<float>("need_merge_info.distance", info.distance_to_merge_point, 1e6);
    reader.Get<int>("need_merge_info.type", info.merge_point_type, 0);
    reader.Get<bool>("merge_2in1_info.merge_2in1_type", info.merge_2in1_type, false);
    const float merge_point_warning_dis_level_1 = static_cast<float>(
        CFG_GET( pilot.odd.hnp_merge_point_warning_level_1_ttc_sec) *
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const float merge_point_warning_dis_level_2 = static_cast<float>(
        CFG_GET( pilot.odd.hnp_merge_point_warning_level_2_ttc_sec) *
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    if(!info.merge_point_need_warning_level_1 && !info.merge_point_need_warning_level_2){
        if (info.merge_point_type == 1 && info.distance_to_merge_point > 0 &&
            info.distance_to_merge_point < merge_point_warning_dis_level_1 &&
            info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE) {
            info.merge_point_need_warning_level_1 = true;
        }
    } else if (info.merge_point_need_warning_level_1) {
        if (info.merge_point_type == 1 && info.distance_to_merge_point > 0 &&
            info.distance_to_merge_point < merge_point_warning_dis_level_2 &&
            info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING && info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = true;
        } else if (info.distance_to_merge_point <= 0 || info.distance_to_merge_point >= 1e6 ||
                   info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE || info.merge_point_type != 1) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = false;
        }
    } else {
        if (info.distance_to_merge_point <= 0 || info.distance_to_merge_point >= 1e6 ||
            info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::PROCESSING || info.lane_change_status == (uint8_t)MFF_MCORE::LaneChangeStatus::COMPLETE || info.merge_point_type != 1) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = false;
        }
    }

    reader.Get<uint8_t>("hdmap_ddld_mode", info.hdmap_ddld_mode, UINT8_MAX);

}

void ProcessUNPPlanningInfo(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->stamp > 300000000) return;
    auto& info = MREG_VAL_GET(unp_planning_info);
    info.report_timestamp_ns = data->stamp;

    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    // read generic data types ...
    // reader.Get("lane_line_disappear_info.can_through_intersection", info.can_through_intersection, false);
    reader.Get("acc_safely_info.need_takeover", info.acc_safety_need_takeover);

    reader.Get<uint8_t>("lateral_dodge_info.direction", info.dodge_direction,UINT8_MAX);
    reader.Get<uint8_t>("lateral_dodge_info.object_type", info.dodge_object_type,UINT8_MAX);
    reader.Get<uint8_t>("lateral_dodge_DLP.truck_overlap_slower",info.truck_overlap_signal, 0);
    // reader.Get("lateral_dodge_info.direction", info.dodge_direction, def_uint8);
    reader.Get("unp_lateral_dodge_info.object_id", info.dodge_object_id, UINT32_MAX);
    reader.Get("unp_lateral_dodge_info.lateral_distance", info.dodge_object_lateral_distance,
            std::numeric_limits<double>::max());
    
    reader.Get("unp_lateral_dodge_info.is_in_intersection", info.is_in_intersection, false);
    reader.Get("cutin_info.object_id", info.cutin_object_id, UINT32_MAX);
    reader.Get<uint8_t>("cutin_info.object_type", info.cutin_object_type, UINT8_MAX);

    reader.Get<uint8_t>("lane_change_info.type", info.lane_change_type, UINT8_MAX);
    if (info.lane_change_status != (uint8_t)MFF_MCORE::LaneChangeStatus::WAIT) {
        MREG_VAL_SET(last_npp_lanechange_status, info.lane_change_status);
    }
    reader.Get<uint8_t>("lane_change_info.status", info.lane_change_status,
                              UINT8_MAX);
    reader.Get("lane_change_info.confirmation_mode", info.lane_change_confirm_mode, false);
    reader.Get<uint8_t>("lane_change_info.direction", info.lane_change_direction,
                             UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.left_status", info.left_lane_status,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.right_status", info.right_lane_status,
                              UINT8_MAX);
    reader.Get<int32_t>("lane_change_info.trigger_reason",
                             info.lane_change_trigger_reason, -1);
    reader.Get<uint8_t>("lane_change_info.condition",
                             info.lane_change_condition_status, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.condition_detail",
                              info.lane_change_condition_detail, UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.fail_reason", info.lane_change_fail_reason,
                              UINT8_MAX);
    reader.Get<uint8_t>("lane_change_info.return_reason", info.lane_change_return_reason,
                             UINT8_MAX);
    reader.Get<bool>("lane_change_info.lc_return_flag", info.lane_change_return_flag,
                             false);
    reader.Get<uint32_t>("lane_change_info.hmi_lane_change_type", info.hmi_lane_change_type,
                             0);
    reader.Get<uint32_t>("lane_change_info.concrete_request_type", info.concrete_request_type,
                             0);
    reader.Get<bool>("lane_change_info.warning_in_merge_lc_flag",
                     info.lane_change_warning_at_merge_point, false);
    reader.Get<bool>("lane_change_info.is_merge_lc", info.is_merge_lc, false);
    reader.Get<bool>("lane_change_info.has_potential_collision_risk", info.has_potential_collision_risk, false);
    reader.Get<bool>("lane_change_info.emergency_warning_in_merge_lc_flag", info.emergency_warning_in_merge_lc_flag, false);
    MFF_LOG_DEBUG("unp emergency_warning_in_merge_lc_flag is %d",info.emergency_warning_in_merge_lc_flag);
    /*
    auto& target_lane_change_points = MREG_VAL_GET(target_lane_change_points);
    target_lane_change_points.clear();

    if(!MREG_VAL_GET(pose_info).egopose_map.empty()) {
        uint64_t nearest_egopose_us = MREG_VAL_GET(pose_info).egopose_map.crbegin()->first;
        std::vector<JsonReader> target_lane_points_readers{};
        reader.Get<std::vector<JsonReader>>("lane_change_info.target_lane_points", target_lane_points_readers);

        MFF_FOR_START(const auto& target_lane_reader : target_lane_points_readers){
            Point3D target_lane_point_enu(0.0, 0.0, 0.0);
            target_lane_reader.Get<double>("x", target_lane_point_enu[0], 0.0);
            target_lane_reader.Get<double>("y", target_lane_point_enu[1], 0.0);
            target_lane_reader.Get<double>("z", target_lane_point_enu[2], 0.0);
            Point3D target_lane_point_car = BootToCar(target_lane_point_enu, nearest_egopose_us);
            maf_perception_interface::Point3f point_lane;
            point_lane.x = target_lane_point_car[0];
            point_lane.y = target_lane_point_car[1];
            point_lane.z = target_lane_point_car[2];
            target_lane_change_points.push_back(point_lane);
            MFF_FOR_END
        }

        MFF_LOG_DEBUG("%s, target_lane_change_points SIZE is %ld", __FUNCTION__, target_lane_change_points.size());
        if(target_lane_change_points.size() >= 2){
            MFF_LOG_DEBUG("%s, target_lane_change_points front x %f y %f z %f", __FUNCTION__, target_lane_change_points.front().x, target_lane_change_points.front().y, target_lane_change_points.front().z);
            MFF_LOG_DEBUG("%s, target_lane_change_points back x %f y %f z %f", __FUNCTION__, target_lane_change_points.back().x, target_lane_change_points.back().y, target_lane_change_points.back().z);
        }
    };
    */
    reader.Get<uint64_t>("virtual_lane_info.current_lane_info.cur_lane_hq_ord", info.cur_lane_hq_ord, 0);
    reader.Get<uint8_t>("merge_split_turn_signal", info.merge_split_turn_signal, 0);
    reader.Get("virtual_lane_info.current_lane_info.lc_map_decision_offset",
        info.current_lane_on_route_distance, std::numeric_limits<double>::max());
    reader.Get("virtual_lane_info.current_lane_info.order_id", info.order_id, 0);
    reader.Get("virtual_lane_info.left_lane_on_route_distance",
        info.left_lane_on_route_distance, std::numeric_limits<double>::max());
    reader.Get("virtual_lane_info.right_lane_on_route_distance",
        info.right_lane_on_route_distance, std::numeric_limits<double>::max());
    // MFF_LOG_INFO("cp_apa_planning_info:timestamp:%lu,frame_id:%s,parsed fail_reason is :%d",
    // data->stamp,
    //           data->frame_id.c_str(), (int)info.lane_change_fail_reason);
    reader.Get<int>("ramp_lane_change_info.total_lc_cnt", info.total_lc_count, 0);
    reader.Get<int>("ramp_lane_change_info.cur_lc_order", info.current_lc_order, 0);
    if (info.lane_change_status == UINT8_MAX) {
        info.lane_change_start_timestamp_s = MREG_VAL_GET(current_timestamp_s);
    }
    reader.Get("rcw_info.is_active", info.rcw_is_active, false);
    reader.Get("rcw_info.is_trigger", info.rcw_is_triggered, false);
    reader.Get<uint8_t>("rcw_info.reason", info.rcw_triggered_reason, UINT8_MAX);

    reader.Get("follow_stop_info.is_stop", info.is_follow_stopped, false);
    reader.Get("follow_start_info.ready_to_go", info.start_notice, false);
    reader.Get("follow_stop_info.cipv_lost", info.cipv_lost, false);
    // reader.Get("follow_start_info.is_start", info.is_follow_started, false);
    if (info.is_follow_stopped && !info.is_follow_started && CM(IsCurrentInActiveState)()) {
        info.last_follow_stop_timestamp_ns = NOW_NS;
    }
    reader.Get("function_info.active_exit_info.active_exit_status", info.active_exit_info.odd_exit_status, (uint8_t)0);
    reader.Get("function_info.active_exit_info.exit_reason", info.active_exit_info.exit_reason, (uint32_t)0);
    reader.Get("function_info.function_exit_info", info.function_exit_info, (int8_t)1);
    reader.Get<int>("leadone_info.object_id", info.leading_object_id, -1);
    reader.Get<int>("leadone_info.object_type", info.leading_object_type, -1);
    reader.Get("function_info.function_exit_info",info.function_exit_info,(int8_t)0);

    reader.Get("longitudinal_planning_info.plan_acc", info.longitudinal_acc, 0.0);
    reader.Get<bool>("rb_risk.rb_risk_hmi", info.rb_risk_hmi, false);

    reader.Get<int>("cone_bucket_stop_info.cone_bucket_warn_level",
                         info.cone_bucket_warn_level, 0);

    reader.Get<bool>("disable_uturn_info.is_disable",
                         info.disable_uturn_info_is_disable, false);

    reader.Get<uint8_t>("disable_uturn_info.source",
                         info.disable_uturn_info_source, 0);


    const auto& ignore_odd_close_type_list = CFG_GET(pilot.odd.ignore_odd_close_type_list);
    const auto& sd_unp_open_odd_type_list = CFG_GET(pilot.odd.sd_unp_open_odd_type_list);
    // if (info.active_exit_info.odd_exit_status == static_cast<uint8_t>(SDNPOddExitStatus::ODD_EXIT_NOW)) {
    //     if ((std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), static_cast<int>(info.exit_reason)) != ignore_odd_close_type_list.end()) ||
    //         (std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), static_cast<int>(info.exit_reason)) != sd_unp_open_odd_type_list.end())) {
    //         info.active_exit_info.odd_exit_status = static_cast<uint8_t>(SDNPOddExitStatus::ODD_EXIT_INDEPENDENT);
    //     }
    // }
    reader.Get("follow_status_info.is_following_front_agent", info.is_following_front_agent, false);
    reader.Get("follow_status_info.target_follow_speed", info.target_follow_speed, 0.0);

    reader.Get<bool>("no_middle_line_cruising_info.too_close_to_left_border_in_no_marking_lane",
                         info.too_close_to_left_border_in_no_marking_lane, false);

    // process apa obstacle info
    if (reader.HasKey("cipv_info")) {
        int64_t apa_obstacle_id;
        reader.Get<int64_t>("cipv_info.id", apa_obstacle_id, -1);
        float apa_obstacle_rel_dist;
        reader.Get<float>("cipv_info.d_rel", apa_obstacle_rel_dist, 0.0);
        bool apa_obstacle_is_static;
        reader.Get<bool>("cipv_info.is_static", apa_obstacle_is_static, true);
    }
    // unp_hnp_switch
    if (reader.HasKey("function_info")) {
        int8_t unp_function_exit_info;
        reader.Get("function_info.function_exit_info",unp_function_exit_info,(int8_t)0);
        MREG_VAL_GET(unp_function_exit_info) = unp_function_exit_info;
    }

    // warning_level 0:default, 1:need warning, 2: need quit
    int cipv_lost_level = 0;
    reader.Get("cipv_lost_info.warning_level", cipv_lost_level, 0);
    if (info.cipv_fn_trigger_timestamp_us == 0 && cipv_lost_level == 2) {
        info.cipv_fn_trigger_timestamp_us = NOW_US;
    }
    if (CM(IsCurrentInUNPActiveState)()) {
         MFF_LOG_DEBUG("%s-1, lane change status:%d", __FUNCTION__, (int)info.lane_change_status);
        // process HMI data: lane change info
        auto& hmi_lane_change_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).lane_change.lan_cha_lane_change_info_struct;
        hmi_lane_change_info = {};
        if (info.lane_change_status != UINT8_MAX) {
            info.last_lane_change_timestamp_ns = data->stamp;
            hmi_lane_change_info.TimeStamp = data->stamp / 1000000;  // ms
            hmi_lane_change_info.LaneChngCndSts = info.lane_change_condition_status;
            MFF_LOG_DEBUG("%s-2, lane change status:%d", __FUNCTION__, (int)info.lane_change_status);
            if (info.lane_change_fail_reason != UINT8_MAX) {
                reader.Get<uint64_t>("lane_change_info.object_id",
                                          hmi_lane_change_info.LaneChngUnableId);
                uint8_t obj_type;
                reader.Get<uint8_t>("lane_change_info.object_type", obj_type,
                                         UINT8_MAX);
                if (obj_type != UINT8_MAX)
                    hmi_lane_change_info.LaneChngUnableRes = (obj_type == 1) ? 0x02 : 0x03;
            }
        } else {
            if (info.merge_split_turn_signal == 1 || info.merge_split_turn_signal == 2) {
                info.last_lane_change_timestamp_ns = data->stamp;
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr, 3);
            }
        }
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum,
        //                 static_cast<uint8_t>(info.total_lc_count));
        // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum,
        //                 static_cast<uint8_t>(info.current_lc_order));

        // process HMI data: avoiding info
        auto& hmi_avoiding_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
                .intelligent_avoiding.Int_avo_intelligent_avoiding_info_struct;
        hmi_avoiding_info = {};
        if (info.dodge_object_id != UINT32_MAX &&
            MREG_VAL_GET(current_timestamp_ns) >
                info.last_lane_change_timestamp_ns +
                    static_cast<uint64_t>(
                        CFG_GET(pilot.inhibit_avoiding_warning_after_lane_change_sec) *
                        SEC_TO_NS)) {
            hmi_avoiding_info.TimeStamp = data->stamp;
            hmi_avoiding_info.IntlgntAvdingResdId = info.dodge_object_id;
            hmi_avoiding_info.IntlgntAvdingWrnngDsp = info.dodge_direction == 0 ? 1 : 2;
            // 0: VRU, 1: Vehicle
            hmi_avoiding_info.IntlgntAvdingRes = (info.dodge_object_type == 1) ? 0x02 : 0x03;
        }

        // process HMI data: leadone car info
        auto& hmi_follow_car_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_follow_car_info_struct;
        hmi_follow_car_info = {};
        if (reader.HasKey("leadone_info") && CM(IsCurrentInActiveState)()) {
            hmi_follow_car_info.stHeader.timestamp.push_back(data->stamp / 1000000);
            reader.Get<uint64_t>("leadone_info.object_id",
                                      hmi_follow_car_info.FollowCarID);
        }
    }

    // map_matched_info:
    reader.Get<float>("ramp_info.distance_to_ramp_start", info.distance_to_ramp_start);
    reader.Get<float>("ramp_info.distance_to_ramp_end", info.distance_to_ramp_end);

    reader.Get<uint8_t>("map_matched_info.match_status", info.match_status);
    reader.Get<uint8_t>("map_matched_info.offroute_type", info.offroute_type);
    // 5 - ddld navi unmatch
    if(5 == info.match_status){
        MREG_VAL_GET(ddld_unp_unmatch_inhibit_timestamp_s) = MREG_VAL_GET(current_timestamp_s);
    }
    MFF_LOG_DEBUG("match_status %d, ddld_unp_unmatch_inhibit_timestamp_s %ld", info.match_status, MREG_VAL_GET(ddld_unp_unmatch_inhibit_timestamp_s));
    reader.Get<uint64_t>("map_matched_info.lane_id", info.lane_id);
    reader.Get<uint64_t>("map_matched_info.road_id", info.road_id);
    reader.Get<uint16_t>("map_matched_info.ur_id", info.ur_id);
    reader.Get<uint32_t>("map_matched_info.tile_id", info.tile_id);
    reader.Get<uint32_t>("map_matched_info.road_count", info.road_count);
    reader.Get<bool>("map_matched_info.dir_reserved", info.dir_reserved);
    reader.Get<uint32_t>("map_matched_info.lanegroup_count", info.lanegroup_count);
    reader.Get<uint32_t>("map_matched_info.lane_count", info.lane_count);
    reader.Get<bool>("fault_diagnosis_info.has_fault",
                           info.fault_diagnosis_info.has_fault, false);
    reader.Get<int>("fault_diagnosis_info.fault_type",
                              info.fault_diagnosis_info.fault_type);
    reader.Get<uint8_t>("virtual_lane_info.current_lane_info.narrow_lane_status",
                              info.narrow_lane_status, 0);
    reader.Get<int>("virtual_lane_info.current_lane_info.lc_map_decision",
                              info.lc_map_decision, 0);
    reader.Get<double>("virtual_lane_info.current_lane_info.lc_map_decision_offset",
                           info.lc_map_decision_offset, -1.0);

    reader.Get<bool>("virtual_lane_info.current_lane_info.is_smoothing_successful",
                           info.is_smoothing_successful, true);

    reader.Get("virtual_lane_info.current_lane_info.merge_lc_map_decision_offset",
               info.merge_lc_map_decision_offset, -1.0);

    info.lane_types.clear();
    reader.Get<std::vector<uint8_t>>("virtual_lane_info.current_lane_info.clane_lane_types", info.lane_types);
    std::vector<JsonReader> lane_points_reader;
    reader.Get<std::vector<JsonReader>>("virtual_lane_info.current_lane_info.lane_point_position", lane_points_reader);
    info.lane_tidal_flag = false;
    if(!info.lane_types.empty() && info.lane_types.size() == lane_points_reader.size()){
        if(!MREG_VAL_GET(pose_info).egopose_map.empty()){
            uint64_t nearest_egopose_us = MREG_VAL_GET(pose_info).egopose_map.crbegin()->first;
            std::set<int> index_set;

            MFF_FOR_START (size_t i = 0; i < lane_points_reader.size(); ++i){
                Point3D global_point(0.0, 0.0, 0.0);
                lane_points_reader[i].Get<double>("x", global_point[0], 0.0);
                lane_points_reader[i].Get<double>("y", global_point[1], 0.0);
                lane_points_reader[i].Get<double>("z", global_point[2], 0.0);
                Point3D local_point = BootToCar(global_point, nearest_egopose_us);
                if((local_point[0] > 0.0 && local_point.norm() < 80.0) || (local_point[0] < 0.0 && local_point.norm() < 20.0)){
                    index_set.insert(i);
                    MFF_LOG_DEBUG("local point x %f y %f z %f", local_point[0], local_point[1], local_point[2]);
                }
                MFF_FOR_END
            }

            int begin_index = *index_set.begin();
            int end_index = *index_set.end();
            MFF_LOG_DEBUG("lane_point_position size %ld begin_index %d, end_index %d!!",info.lane_types.size(), begin_index, end_index);
            MFF_FOR_START (int i = begin_index; i < end_index; ++i){
                if(info.lane_types[i] == 14){
                    info.lane_tidal_flag = true;
                }
                MFF_FOR_END
            }
        }


    }else{
        MFF_LOG_DEBUG("clane_lane_types size is not equal to lane_point_position size!!");
    }



    reader.Get("degrade_info.is_lc_map_decision_valid", info.is_lc_map_decision_valid, 0);
    info.roadmark_front = reader.GetArrayInt("virtual_lane_info.current_lane_info.roadmark_front");

    info.lc_map_decisions = reader.GetArrayInt("virtual_lane_info.all_lanes_info.lc_map_decisions");
    info.lc_map_decision_offsets =
    reader.GetArrayDouble("virtual_lane_info.all_lanes_info.lc_map_decision_offsets");

    if(CM(IsUNPDrivingOnUrban)()){
        // 错过最晚点报警 debounce 500ms
        static uint64_t urban_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        if (info.lc_need_warning) {
            if (!CM(IsUNPLaneChangePointMissedTriggerWarning)() || info.lc_map_decision_offset < 0 ||
                info.lc_map_decision_offset > 100000 || CM(IsNPLaneChangeInhibitWarning)()) {     // hack for unp
                info.lc_need_warning = false;
            }
            urban_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        } else {
            if (CM(IsUNPLaneChangePointMissedTriggerWarning)() &&
                !CM(IsNPLaneChangeInhibitWarning)()) {                                            // hack for unp
                // info.lc_need_warning = true;
            }else{
                urban_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            }
            if(MREG_VAL_GET(current_timestamp_ms) > urban_lane_change_missed_warning_start_timestamp_ms + 500){
                info.lc_need_warning = true;
                MFF_LOG_WARN("[UNP-LaneChangeWarning] warning start time %ld, warning flag %d", urban_lane_change_missed_warning_start_timestamp_ms, info.lc_need_warning);
            }
        }
    }

    if(CM(IsUNPDrivingOnHighway)()){
        // 错过最晚点报警 debounce 500ms
        static uint64_t highway_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        MFF_LOG_DEBUG("ProcessUNPPlanningInfo IsHnpLaneChangePointMissedTriggerWarning is %d", static_cast<bool>(CM(IsHnpLaneChangePointMissedTriggerWarning)()));
        if (info.lc_need_warning) {
            if (!CM(IsHnpLaneChangePointMissedTriggerWarning)() || info.lc_map_decision_offset < 0 ||
                info.lc_map_decision_offset > 1999 || CM(IsNPLaneChangeInhibitWarning)()) {
                info.lc_need_warning = false;
            }
            highway_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
        } else {
            if (CM(IsHnpLaneChangePointMissedTriggerWarning)() &&
                !CM(IsNPLaneChangeInhibitWarning)()) {
                // info.lc_need_warning = true;
            }else{
                highway_lane_change_missed_warning_start_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
            }
            if(MREG_VAL_GET(current_timestamp_ms) > highway_lane_change_missed_warning_start_timestamp_ms + 500){
                info.lc_need_warning = true;
                MFF_LOG_WARN("[HNP-LaneChangeWarning] warning start time %ld, warning flag %d", highway_lane_change_missed_warning_start_timestamp_ms, info.lc_need_warning);
            }
        }

    }
    // 换线次数
    reader.Get<int>("virtual_lane_info.current_lane_info.rc_map_decision",
                              info.current_lane_rc_map_decision, 0);
    reader.Get<int>("virtual_lane_info.left_lane_info.rc_map_decision",
                              info.left_lane_rc_map_decision, 0);
    reader.Get<int>("virtual_lane_info.right_lane_info.rc_map_decision",
                              info.right_lane_rc_map_decision, 0);
    MFF_LOG_DEBUG("rc_map_decision current %d, left %d, right %d", info.current_lane_rc_map_decision, info.left_lane_rc_map_decision, info.right_lane_rc_map_decision);

    reader.Get<float>("virtual_lane_info.current_lane_info.split_merge_dist",
                            info.split_merge_dist, 0.0);
    reader.Get<int>("virtual_lane_info.current_lane_info.split_merge_type",
                            info.split_merge_type, 0);

    reader.Get<float>("need_merge_info.distance", info.distance_to_merge_point, 1e6);
    reader.Get<int>("need_merge_info.type", info.merge_point_type, 0);
    reader.Get<bool>("merge_2in1_info.merge_2in1_type", info.merge_2in1_type, false);
    reader.Get<bool>("uturn_info.is_in_uturn",info.uturn_info.is_in_uturn,false);
    const float merge_point_warning_dis_level_1 = static_cast<float>(
        CFG_GET(pilot.odd.hnp_merge_point_warning_level_1_ttc_sec) *
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    const float merge_point_warning_dis_level_2 = static_cast<float>(
        CFG_GET(pilot.odd.hnp_merge_point_warning_level_2_ttc_sec) *
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS());
    if(!info.merge_point_need_warning_level_1 && !info.merge_point_need_warning_level_2){
        if (info.merge_point_type == 1 && info.distance_to_merge_point > 0 &&
            info.distance_to_merge_point < merge_point_warning_dis_level_1 &&
            info.lane_change_status != 1 && info.lane_change_status != 4) {
            info.merge_point_need_warning_level_1 = true;
        }
    } else if (info.merge_point_need_warning_level_1) {
        if (info.merge_point_type == 1 && info.distance_to_merge_point > 0 &&
            info.distance_to_merge_point < merge_point_warning_dis_level_2 &&
            info.lane_change_status != 1 && info.lane_change_status != 4) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = true;
        } else if (info.distance_to_merge_point <= 0 || info.distance_to_merge_point >= 1e6 ||
                   info.lane_change_status == 1 || info.lane_change_status == 4 ||
                   info.merge_point_type != 1) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = false;
        }
    } else {
        if (info.distance_to_merge_point <= 0 || info.distance_to_merge_point >= 1e6 ||
            info.lane_change_status == 1 || info.lane_change_status == 4 ||
            info.merge_point_type != 1) {
            info.merge_point_need_warning_level_1 = false;
            info.merge_point_need_warning_level_2 = false;
        }
    }
    MREG_VAL_GET(pre_stop_flag) = info.stop_flag;
    // for stop line
    reader.Get<bool>("traffic_light_decider_info.stop_flag",
                            info.stop_flag, false);
    reader.Get<double>("traffic_light_decider_info.stop_distance",
                                info.stop_distance, 0.0);
    reader.Get<double>("traffic_light_decider_info.time_distance_to_stop_line",
                                info.time_distance_to_stop_line, 0.0);
    reader.Get<bool>("traffic_light_decider_info.cannot_stop_comfortably",
                            info.traffic_light_info_cannot_stop_comfortably, false);
    reader.Get<bool>("traffic_light_decider_info.not_detected_by_perception",
                            info.traffic_light_info_not_detected_by_perception, false);
    reader.Get<bool>("traffic_light_decider_info.b_stop_over_stopline",
                            info.traffic_light_info_b_stop_over_stopline, false);
    reader.Get<uint8_t>("traffic_light_decider_info.traffic_light_status",
                            info.traffic_light_info_traffic_light_status, 0);
    reader.Get<bool>("traffic_light_decider_info.ambiguous_intersection_caution",
                            info.traffic_light_info_ambiguous_intersection_caution, false);

    reader.Get<bool>("traffic_light_decider_info.trackid.is_visible",
                            info.traffic_light_info_track_id.is_visible, false);
    reader.Get<uint32_t>("traffic_light_decider_info.trackid.id",
                                info.traffic_light_info_track_id.id, -1);
    reader.Get<uint8_t>("traffic_light_decider_info.trackid.count",
                                info.traffic_light_info_track_id.count, -1);
    reader.Get<uint32_t>("traffic_light_decider_info.trackid.map_id",
                                info.traffic_light_info_track_id.map_id, -1);
    reader.Get<uint32_t>("traffic_light_decider_info.trackid.linked_id",
                                info.traffic_light_info_track_id.linked_id, -1);
    reader.Get<uint32_t>("traffic_light_decider_info.trackid.area_id",
                                info.traffic_light_info_track_id.area_id, -1);
    bool is_override_to_gswa_allowed = false ;
    static bool is_override_to_gswa_allowed_flag = false ;
    reader.Get<bool>("traffic_light_decider_info.is_override_to_gswa_allowed",
                                is_override_to_gswa_allowed, false);
    if (is_override_to_gswa_allowed == true && is_override_to_gswa_allowed_flag == false && CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_GET(mpilot_report, functioning_warning).push_back({57, MSG_PRIOR.at(57)});
        MFF_LOG_INFO("send msg 0x57");
        is_override_to_gswa_allowed_flag = true;
    } else if (is_override_to_gswa_allowed == false){
        is_override_to_gswa_allowed_flag = false;
    }

    reader.Get<bool>("crossing_info.vru_crossing_break_stop",
                                info.vru_crossing_break_stop,false);

    // 碰撞风险目标高亮
    if(CM(IsCurrentInUNPActiveState)()){
        if(reader.HasKey("collision_risk_objects_info")){
            auto collision_risk_info = reader.GetArrayReader("collision_risk_objects_info");

            MREG_VAL_GET(collision_risk_info).clear();
            MFF_FOR_START (auto& info : collision_risk_info){
                CollisionRiskInfo collisioninfo{UINT32_MAX, UINT8_MAX};
                info.Get<uint32_t>("object_id", collisioninfo.object_id);
                info.Get<uint8_t>("collision_risk", collisioninfo.collision_risk);
                MREG_VAL_GET(collision_risk_info).push_back(collisioninfo);
                MFF_LOG_DEBUG("collision_risk_info object_id %u  collision_risk %u", collisioninfo.object_id, collisioninfo.collision_risk);
                MFF_FOR_END
            }

        }else{
            MREG_VAL_GET(collision_risk_info).clear();
        }
    }else{
        MREG_VAL_GET(collision_risk_info).clear();
    }

    // for tarfet lane center
    reader.Get<bool>("intersection_info.exist_left_turn_traffic_light", info.intersection_exist_left_turn_traffic_light, true);
    reader.Get<uint8_t>("intersection_info.direction", info.intersection_passing_direction, -1);
    reader.Get<uint8_t>("intersection_info.direction_all", info.intersection_passing_direction_all, -1);
    reader.Get<uint32_t>("intersection_info.target_lane_track_id.id", info.intersection_info_target_lane_track_id.id, -1);
    reader.Get<uint8_t>("intersection_info.target_lane_track_id.count", info.intersection_info_target_lane_track_id.count, -1);
    reader.Get<uint32_t>("intersection_info.target_lane_track_id.map_id", info.intersection_info_target_lane_track_id.map_id, -1);
    reader.Get<uint32_t>("intersection_info.target_lane_track_id.area_id", info.intersection_info_target_lane_track_id.area_id, -1);
    reader.Get<double>("intersection_info.distance_to_stop_line", info.distance_to_intersection_stop_line, std::numeric_limits<double>::max());
     reader.Get<double>("intersection_info.distance_to_stop_line_all", info.distance_to_intersection_stop_line_all, std::numeric_limits<double>::max());
    reader.Get<uint8_t>("intersection_info.map_turn_signal", info.intersection_map_turn_signal, UINT8_MAX);
    reader.Get<uint8_t>("intersection_info.vru_caution_ego_status", info.intersection_vru_caution_ego_status, UINT8_MAX);
    reader.Get("intersection_info.intersection_length", info.intersection_length_m, std::numeric_limits<double>::max());
    reader.Get("traffic_light_decider_info.has_left_turn_waiting_zoom", info.has_left_turn_waiting_zoom, false);
    reader.Get("traffic_light_decider_info.enter_left_turn_waiting_zoom", info.enter_left_turn_waiting_zoom, false);
    MFF_LOG_DEBUG("%s get npp info, match_status: %u, stamp: %lu", __FUNCTION__, info.match_status,info.report_timestamp_ns);


    if(std::abs(info.distance_to_intersection_stop_line - info.distance_to_intersection_stop_line_all)>=1){
        info.intersection_length_m = 50;
    }

    info.fault_info_traffic_light_action = "";
    info.fault_info_lateral_action = "";
    // fault infos
    if(reader.HasKey("fault_infos")){
        std::vector<JsonReader> fault_info_arr;
        reader.Get<std::vector<JsonReader>>("fault_infos.faultInfo", fault_info_arr);
        MFF_FOR_START (const auto& fault_info_reader : fault_info_arr){
            std::string fault_info_module = "";
            std::string fault_info_type = "";
            std::string fault_info_action = "";
            fault_info_reader.Get<std::string>("module", fault_info_module, "");
            fault_info_reader.Get<std::string>("type", fault_info_type, "");
            fault_info_reader.Get<std::string>("action", fault_info_action, "");
            if(fault_info_module == "M_TRAJECTORY_STITCHER" && fault_info_type == "T_LATERAL_DIFF"){
                info.fault_info_lateral_module = fault_info_module;
                info.fault_info_lateral_type = fault_info_type;
                info.fault_info_lateral_action = fault_info_action;
                MFF_LOG_INFO("Fault info lateral occur action: %s", fault_info_action.c_str());
            }

            if(fault_info_type == "T_TRAFFIC_LIGHT_UNSURE"){
                info.fault_info_traffic_light_action = fault_info_action;
                MFF_LOG_INFO("unp_planning Fault info traffic_light %s", fault_info_action.c_str());
            }
            MFF_FOR_END
        }
    }

    // for tarfet lane center
    reader.Get<double>("trajectory_info.start_point_x", info.trajectory_info_start_point_x, std::numeric_limits<double>::max());
    reader.Get<double>("trajectory_info.end_point_x", info.trajectory_info_end_point_x, std::numeric_limits<double>::max());
    reader.Get<double>("trajectory_info.stop_point_x", info.trajectory_info_stop_point_x, std::numeric_limits<double>::max());
    reader.Get<std::vector<double>>("trajectory_info.polynomial_curve", info.trajectory_info_polynomial_curve, std::vector<double>());

    if(CM(IsCurrentInUNPActiveState)()){
        auto& hmi_trajectory_stop_point =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_info_struct;
        hmi_trajectory_stop_point.PlanningArray_.clear();
        std::vector<JsonReader> traj_points_arr;
        reader.Get<std::vector<JsonReader>>("trajectory_info.trajectory_points", traj_points_arr);
        size_t length = traj_points_arr.size() <= 41 ? traj_points_arr.size() : 41;
        MFF_LOG_DEBUG("%s, traj_points_arr length is %ld",__FUNCTION__, traj_points_arr.size());

        bool find_stop_point = false;
        for(size_t i = 0; i < length && !find_stop_point; ++i){
            TMAS::msf_define::PlanningStruct stop_point;
            traj_points_arr[i].Get<float>("x", stop_point.Point.x_f, 0.0);
            traj_points_arr[i].Get<float>("y", stop_point.Point.y_f, 0.0);

            if(!find_stop_point && almost_zero(stop_point.Point.x_f - info.trajectory_info_stop_point_x)){
            stop_point.Point.z_f = 1;
            find_stop_point = true;
            }else{
                stop_point.Point.z_f = 0;
            }
            // 轨迹线起点为后轴中心点，需要加上前保到后轴的距离
            if(CM(IsGearReverseApplied)()){
                stop_point.Point.x_f -= MREG_VAL_GET(vehicle_param).distance_from_rear_bumper_to_rear_axle;
            } else {
                stop_point.Point.x_f += (MREG_VAL_GET(vehicle_param).distance_from_front_bumper_to_front_axle + MREG_VAL_GET(vehicle_param).distance_from_rear_axle_to_front_axle);
            }
            MFF_LOG_DEBUG("traj stop point x %f, soa stop point x %f", info.trajectory_info_stop_point_x, stop_point.Point.x_f);
            MFF_LOG_IF(DEBUG, stop_point.Point.z_f, "find stop point");
            hmi_trajectory_stop_point.TimeStamp = (uint64_t)MREG_VAL_GET(current_timestamp_ms);
            hmi_trajectory_stop_point.PlanningArray_.emplace_back(stop_point);
        }
    }
    

    // for lane borrow info
    reader.Get<bool>("lane_borrow_info.state", info.lane_borrow_status, false);
    reader.Get<uint8_t>("lane_borrow_info.direction", info.lane_borrow_direction, 0);
    reader.Get<int32_t>("lane_borrow_info.object_id", info.lane_borrow_object_id, -1);

    reader.Get("pipo_info.po_status", info.pipo_info.po_status, static_cast<int>(-1));
    reader.Get("pipo_info.pi_status", info.pipo_info.pi_status, static_cast<int>(-1));
    reader.Get("pipo_info.pi_finished", info.pipo_info.pi_finished, false);

    reader.Get("uturn_info.is_in_uturn", info.uturn_info.is_in_uturn, false);

    reader.Get<uint8_t>("hdmap_ddld_mode", info.hdmap_ddld_mode, UINT8_MAX);

    // transfer lateral info to aurix
    MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved3 = 0;        // direction
    MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved4 = 0;        // object_id
    {
        std::vector<JsonReader> lateral_dodge_arr;
        reader.Get<std::vector<JsonReader>>("lateral_dodge_info_all", lateral_dodge_arr);
        size_t lateral_dodge_arr_size = lateral_dodge_arr.size();
        MFF_FOR_START(size_t i = 0; i < lateral_dodge_arr_size && i < 256; ++i){
            uint32_t lateral_dodge_object_id = 0;
            uint8_t lateral_dodge_direction = -1;

            lateral_dodge_arr[i].Get<uint8_t>("direction", lateral_dodge_direction, -1);
            lateral_dodge_arr[i].Get<uint32_t>("object_id", lateral_dodge_object_id, 0);

            if(lateral_dodge_object_id > 0 && lateral_dodge_direction != -1){
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved3 = lateral_dodge_direction;
                MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved4 = lateral_dodge_object_id;
                break;
            }
            MFF_FOR_END
        }
    }
    MFF_LOG_IF(DEBUG, MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved3 != 0, "MFF_RTE_FunctionResult_Internal reserved3 %u, reserved4 %u", MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved3, MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.reserved4);
    reader.Get<uint64_t>("narrow_road_info.narrow_road_warn_level", info.narrow_road_warn_level, 0);
    MFF_LOG_DEBUG("%s, narrow_road_warn_level: %ld",__FUNCTION__, info.narrow_road_warn_level);
    std::vector<JsonReader> cutin_takeover_requests;
    reader.Get<std::vector<JsonReader>>("cutin_takeover_request", cutin_takeover_requests);

    std::vector<uint64_t> cutin_object_ids;
    uint64_t cutin_object_id;
    MFF_FOR_START(auto& cutin_request : cutin_takeover_requests) {
        cutin_request.Get<uint64_t>("object_id", cutin_object_id);
        cutin_object_ids.push_back(cutin_object_id);
    MFF_FOR_END
    }
   
    info.is_cutin_takeover_request = !cutin_object_ids.empty();
    reader.Get<bool>("toll_station_info.warning_in_toll_station_flag", info.warning_in_toll_station_flag, false);
    reader.Get<float>("toll_station_info.dis_to_toll_channel_start", info.dis_to_toll_channel_start, std::numeric_limits<float>::max());
    reader.Get<uint8_t>("toll_station_info.toll_channel_selected_type", info.toll_channel_selected_type, 255);
    reader.Get<uint8_t>("toll_station_info.warning_no_tollpole_passing", info.warning_no_tollpole_passing, 255);
    reader.Get<uint8_t>("toll_station_info.warning_toll_side_vehicle_risk", info.warning_toll_side_vehicle_risk, 255);
    
    reader.Get<uint8_t>("etc_start_stop_request.status", info.etc_start_stop_request_status, 0);

    /*
    JsonReader toll_station_hmi_render_info;
    JsonReader toll_poles_info;
    std::vector<JsonReader> signs_info;
    float sign_point_x=std::numeric_limits<float>::max();
    JsonReader sign_position;
    reader.Get<JsonReader>("toll_station_hmi_render", toll_station_hmi_render_info);
    toll_station_hmi_render_info.Get<JsonReader>("toll_poles", toll_poles_info);
    toll_poles_info.Get<std::vector<JsonReader>>("signs", signs_info);
    signs_info[0].Get<JsonReader>("position", sign_position);
    sign_position.Get<float>("x", sign_point_x);
    MREG_VAL_GET(sign_point_x) = sign_point_x;
    MFF_LOG_INFO("sign_point_x %f",sign_point_x);*/
}

void ProcessMDebug(const std::shared_ptr<maf_std::Header>& data) {
    auto& target_lane_change_points = MREG_VAL_GET(target_lane_change_points);
    target_lane_change_points.clear();
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::vector<JsonReader> mdebug_arr;
    reader.Get<std::vector<JsonReader>>(NULL, mdebug_arr);
    if(MREG_VAL_GET(pose_info).egopose_map.empty()) return;
    uint64_t nearest_egopose_us = MREG_VAL_GET(pose_info).egopose_map.crbegin()->first;

    MFF_FOR_START (const auto& mdebug_reader : mdebug_arr){
        std::string data_id{""};
        mdebug_reader.Get<std::string>("data.id", data_id, "");
        if(data_id == "target lane"){
            std::vector<JsonReader> mdebug_arr_targetlane;
            mdebug_reader.Get<std::vector<JsonReader>>("data.polyline", mdebug_arr_targetlane);

            MFF_FOR_START (const auto& mdebug_target_point: mdebug_arr_targetlane){
                std::vector<float> point_json;
                mdebug_target_point.Get<std::vector<float>>(NULL, point_json);
                if(point_json.size() != 3) continue;
                Point3D target_lane_point_enu(point_json[0], point_json[1], point_json[2]);
                Point3D target_lane_point_car = BootToCar(target_lane_point_enu, nearest_egopose_us);
                maf_perception_interface::Point3f point_lane;
                point_lane.x = target_lane_point_car[0];
                point_lane.y = target_lane_point_car[1];
                point_lane.z = target_lane_point_car[2];
                target_lane_change_points.push_back(point_lane);
                MFF_FOR_END
            }
        }
        MFF_FOR_END
    }
    MFF_LOG_DEBUG("%s, target_lane_change_points SIZE is %ld", __FUNCTION__, target_lane_change_points.size());
    if(target_lane_change_points.size() < 2) return;
    MFF_LOG_DEBUG("%s, target_lane_change_points front x %f y %f z %f", __FUNCTION__, target_lane_change_points.front().x, target_lane_change_points.front().y, target_lane_change_points.front().z);
    MFF_LOG_DEBUG("%s, target_lane_change_points back x %f y %f z %f", __FUNCTION__, target_lane_change_points.back().x, target_lane_change_points.back().y, target_lane_change_points.back().z);

}

void ProcessMSDPlanningSwitchInfo(const std::shared_ptr<maf_std::Header>& data) {
    MFF_MCORE::ProcessMSDPlanningSwitchInfo(data);
    return;
}

void ProcessPlanningSwitchInfo(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    // process HMI data: trajectory info
    if(MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_NOT_READY)){
        auto& hmi_trajectory_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_obs_avdance_trck_info_struct;
        hmi_trajectory_info = {0};
        if (IsTrajectoryNeeded() && reader.HasKey("trajectory_info")) {
            hmi_trajectory_info.TimeStamp = data->stamp / 1000000; // ms
            hmi_trajectory_info.Active = 1;

            std::vector<float> poly_curve;
            reader.Get<std::vector<float>>("trajectory_info.polynomial_curve", poly_curve);
            if (poly_curve.size() >= 6) {
                hmi_trajectory_info.a0 = poly_curve[0];
                hmi_trajectory_info.a1 = poly_curve[1];
                hmi_trajectory_info.a2 = poly_curve[2];
                hmi_trajectory_info.a3 = poly_curve[3];
                hmi_trajectory_info.a4 = poly_curve[4];
                hmi_trajectory_info.a5 = poly_curve[5];
            }
            reader.Get<float>("trajectory_info.end_point_x", hmi_trajectory_info.end);

            float remain_distance;
            reader.Get<float>("trajectory_info.remaining_distance", remain_distance);
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                            remain_distance);

            MFF_LOG_DEBUG("Send Trajectory.");
        }
    }
}

void ProcessEgoMotion(const std::shared_ptr<maf_mla_localization::MLALocalization>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }

    MREG_VALMEM_GET(lpnp_report, is_localization_init) = true;
    auto &road_pose = MREG_VAL_GET(road_edge_pose);
    if(!CM(IsLPNPLocalizationValid)() && data -> status.status_info.common == 5){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).localization_valid_timestamp_ns = NOW_NS;
    }
    MREG_VALMEM_GET(lpnp_report, mla_egopose_status) = data -> status.status_info.common;
    if((data->orientation.available & data->orientation.MLA_QUATERNION_LOCAL)
        && (data->position.available & data->position.MLA_POSITION_LOCAL))
    {
        road_pose.x = data->position.position_local.x;
        road_pose.y = data->position.position_local.y;
        road_pose.z = data->position.position_local.z;
        road_pose.pitch = data->orientation.euler_local.pitch;
        road_pose.yaw = data->orientation.euler_local.yaw;
        road_pose.roll = data->orientation.euler_local.roll;
        road_pose.is_valid = true;
        MFF_LOG_DEBUG("RoadPose: x(%f),y(%f),z(%f),pitch(%f),yaw(%f),roll(%f)",road_pose.x,road_pose.y,road_pose.z,road_pose.pitch,road_pose.yaw,road_pose.roll);
    }else{
        road_pose.is_valid = false;
        MFF_LOG_DEBUG("RoadPose: MLA_QUATERNION_LOCAL(%d),MLA_POSITION_LOCAL(%d)",(data->orientation.available & data->orientation.MLA_QUATERNION_LOCAL),(data->position.available & data->position.MLA_POSITION_LOCAL));
    }

    // if (NOW_NS - data->header.stamp > 300000000) return;
    // MFF_LOG_DEBUG("Time diff between current time and ego pose: %lu - %lu = %lu.", NOW_NS,
    //            data->header.stamp, (NOW_NS - data->header.stamp));
    MREG_VAL_SET(current_mla_location, *data);
    auto& pose = MREG_VAL_GET(pose_info);
    auto& data_ipd_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic;
    pose.report_timestamp_ns = data->header.stamp;
    if (data->velocity.available & maf_mla_localization::MLAVelocity::MLA_VEL_LOCAL) {
        const auto& velocity = data->velocity.velocity_local;
        pose.current_speed = std::sqrt(velocity.vx * velocity.vx + velocity.vy * velocity.vy +
                                       velocity.vz * velocity.vz);
        // just for studying the speed difference
        // auto displayed_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd / 3.6;
        // MFF_LOG_INFO("calculated speed:%f, displayed speed:%f, ratio:%f.", pose.current_speed,
        //           displayed_speed, pose.current_speed / displayed_speed);
    }

    if (data->angular_velocity.available &
        maf_mla_localization::MLAAngularVelocity::MLA_ANGVEL_LOCAL) {
        const auto& angular_velocity = data->angular_velocity.angvelocity_local;
        pose.current_yaw_rate = angular_velocity.vz;
    }
    if(data->link_offset_infos.size() > 5){
        MREG_VAL_SET(egopose_link_offset_info_status, (uint8_t)data->link_offset_infos[5].status);
        MREG_VAL_SET(egopose_link_offset_info_roadid, data->link_offset_infos[5].link_id.id);
        MREG_VAL_SET(egopose_link_offset_info_offset, (double)(data->link_offset_infos[5].offset)/100);
        //MFF_LOG_INFO("status %d,id%d,offset%f,",(uint8_t)data->link_offset_infos[4].status,data->link_offset_infos[4].link_id.id,(double)data->link_offset_infos[4].offset);
    }
    double moved_distance = 0.0;
    if (data->orientation.available & maf_mla_localization::MLAOrientation::MLA_EULER_LOCAL &&
        data->position.available & maf_mla_localization::MLAPosition::MLA_POSITION_LOCAL) {
        const auto& position = data->position.position_local;
        if (pose.egopose_map.size() > 0) {
            double dx = position.x - pose.egopose_map.rbegin()->second.enu_origin.x();
            double dy = position.y - pose.egopose_map.rbegin()->second.enu_origin.y();
            double dz = position.z - pose.egopose_map.rbegin()->second.enu_origin.z();
            moved_distance = std::sqrt(dx * dx + dy * dy + dz * dz);
            pose.current_odometry += moved_distance;
        }
        pose.egopose_map[data->meta.timestamp_us].enu_origin =
            Point3D(position.x, position.y, position.z);
        const auto& orientation = data->orientation.euler_local;
        pose.current_yaw = orientation.yaw;
        pose.current_slope_degree = orientation.pitch * 180 / M_PI;
        pose.egopose_map[data->meta.timestamp_us].rotate_matrix =
            rollPitchYawToMatrix(orientation.roll, orientation.pitch, orientation.yaw).transpose();

        // update localmap
        //if (CM(IsCurrentInLPNPState)()) {
        //    MAPKIT->updatePosition(hdmap::mdk::Point3f(position.x, position.y, 0.0), orientation.yaw);
        // }
        // MFF_LOG_IF(ERROR, !ret, "MAPKIT: update position fail!");
        data_ipd_periodic.Pitchsecinfo = orientation.pitch;
        data_ipd_periodic.Rollsecinfo = orientation.yaw;
        data_ipd_periodic.HeadingAng = orientation.roll;
    } else {
        data_ipd_periodic.Pitchsecinfo = 0;
        data_ipd_periodic.Rollsecinfo = 0;
        data_ipd_periodic.HeadingAng = 0;
    }

    if (data->transform.available & maf_mla_localization::MLATransform::MLA_TRANSFORM_LLH_TO_BOOT) {
        const auto& transform = data->transform.transform_llh_to_boot;
        hdmap::mdk::TransformInfo transInfo(
            hdmap::mdk::Point(transform.transform_t.x, transform.transform_t.y,
                              transform.transform_t.z),
            std::vector<double>{transform.transform_q.w, transform.transform_q.x,
                                transform.transform_q.y, transform.transform_q.z});

        hdmap::mdk::Point origin(transform.transform_center.longitude,
                                 transform.transform_center.latitude,
                                 transform.transform_center.altitude);
       // bool ret = MAPKIT->updateTransform(origin, transInfo);
       // MFF_LOG_IF(ERROR, !ret, "MAPKIT: update transform fail!");
    }

    // accumulate length for abnormal lane case
    if (MREG_VALMEM_GET(lane_info, abnormal_lane)) {
        MREG_VALMEM_GET(lane_info, abnormal_lane_accumulated_length) += moved_distance;
        MFF_LOG_DEBUG("abnormal_lane len: %f.",
                      MREG_VALMEM_GET(lane_info, abnormal_lane_accumulated_length));
    }

    // accumulate length for abnormal width case
    if (MREG_VALMEM_GET(lane_info, abnormal_width)) {
        MREG_VALMEM_GET(lane_info, abnormal_width_accumulated_length) += moved_distance;
        MFF_LOG_DEBUG("abnormal_width len: %f.",
                      MREG_VALMEM_GET(lane_info, abnormal_width_accumulated_length));
    }

    // assuming boundary line missing by default when pose received
    auto& lane_boundary_missing_flag = MREG_VALMEM_GET(lane_info, lane_boundary_missing);
    auto& lane_boundary_missing_len =
        MREG_VALMEM_GET(lane_info, lane_boundary_missing_accumulated_length);
    auto& lane_boundary_missing_ts =
        MREG_VALMEM_GET(lane_info, lane_boundary_missing_start_timestamp_ns);
    if (lane_boundary_missing_flag) {
        lane_boundary_missing_len += moved_distance;
        // if vehicle is not moving after cp active, check timestamp would lead to false abort
        if (CM(IsVehicleStationary)() && CM(IsCurrentInPilotActiveState)()) {
            lane_boundary_missing_ts = data->header.stamp;
        }
        MFF_LOG_DEBUG("lane_boundary_missing len:%f.", lane_boundary_missing_len);
    } else {
        lane_boundary_missing_flag = true;
        lane_boundary_missing_len = 0.0;
        lane_boundary_missing_ts = data->header.stamp;
    }

    if (MREG_VALMEM_GET(lane_info, crossing_lane)) {
        MREG_VALMEM_GET(lane_info, crossing_lane_accumulated_length) += moved_distance;
        MFF_LOG_DEBUG("crossing_lane len:%f, already %lu ns.",
                      MREG_VALMEM_GET(lane_info, crossing_lane_accumulated_length),
                      NOW_NS - MREG_VALMEM_GET(lane_info, crossing_lane_start_timestamp_ns));
    }
    MREG_VAL_SET(VehDynYawRate, data->angular_velocity.angvelocity_local.vz);
    // get current road id
    const auto& road_id = data->road_lane_id_info.road_id.id;
    MREG_VAL_SET(current_road_full_id, data->road_lane_id_info.road_id);
    // MREG_VAL_SET(current_road_id, road_id);
    MREG_VAL_SET(current_lane_id, data->road_lane_id_info.lane_id);
    MFF_LOG_DEBUG("current_road_full_id  road id %d, lane id %d", MREG_VAL_GET(current_road_full_id).id,
                 MREG_VAL_GET(current_road_full_id).count);
    MFF_LOG_DEBUG("current_lane_id  road id %d, lane id %d", MREG_VAL_GET(current_lane_id).id,
                 MREG_VAL_GET(current_lane_id).count);
    // hack this function temp (only usefully for lpnp)
    // ProcessLocalMap();

    const auto now = NOW_US;
    // erase the egopose beyond 500ms
    MFF_FOR_START (auto iter = pose.egopose_map.begin(); iter != pose.egopose_map.end();) {
        if (now - iter->first > 500000) {
            iter = pose.egopose_map.erase(iter);
        } else {
            // the map is ordered by timestamp
            break;
        }
        MFF_FOR_END
    }


    if (CM(IsLpnpParkingModeMapping)()){
        auto& pos = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status8;
        pos.resize(1);
        pos[0].ReservedSubElement1 = data->road_lane_id_info.road_id.id;
        pos[0].ReservedSubElement2 = MREG_VALMEM_GET(lpnp_report, mapping_floor_number);
        pos[0].ReservedSubElement3 = data->position.position_local.x;
        pos[0].ReservedSubElement4 = data->position.position_local.y;
        pos[0].ReservedSubElement5 = data->position.position_local.z;
        pos[0].ReservedSubElement6 = data->orientation.euler_local.roll;
        pos[0].ReservedSubElement7 = data->orientation.euler_local.pitch;
        pos[0].ReservedSubElement8 = data->orientation.euler_local.yaw;
        MFF_LOG_DEBUG("VehPos_Mapping. map_id:%f. floor:%f. x:%f. y:%f. z:%f. roll:%f, pitch:%f. yaw:%f.",
                     pos[0].ReservedSubElement1,pos[0].ReservedSubElement2,
                     pos[0].ReservedSubElement3, pos[0].ReservedSubElement4, pos[0].ReservedSubElement5,
                     pos[0].ReservedSubElement6, pos[0].ReservedSubElement7, pos[0].ReservedSubElement8);

    }else if((MREG_VALMEM_GET(lpnp_report, cruising_ready_status) == 1) ||
        CM(IsCurrentInLPNPCruisingPreActive)() ||
        CM(IsLpnpParkingModeCruising)()){

        mff::ep33l::main::Pose map_to_boot{};
        map_to_boot.rotation.w = data -> transform.transform_avp_map_to_boot.transform_q.w;
        map_to_boot.rotation.x = data -> transform.transform_avp_map_to_boot.transform_q.x;
        map_to_boot.rotation.y = data -> transform.transform_avp_map_to_boot.transform_q.y;
        map_to_boot.rotation.z = data -> transform.transform_avp_map_to_boot.transform_q.z;
        map_to_boot.translation.x = data -> transform.transform_avp_map_to_boot.transform_t.x;
        map_to_boot.translation.y = data -> transform.transform_avp_map_to_boot.transform_t.y;
        map_to_boot.translation.z = data -> transform.transform_avp_map_to_boot.transform_t.z;

        maf_perception_interface::Point3d boot_position{};
        boot_position.x = data->position.position_local.x;
        boot_position.y = data->position.position_local.y;
        boot_position.z = data->position.position_local.z;

        maf_perception_interface::Point3d map_point = Boot2Map(boot_position, map_to_boot);

        mff::ep33l::main::Pose q_boot{};
        q_boot.rotation.w = data -> orientation.quaternion_local.w;
        q_boot.rotation.x = data -> orientation.quaternion_local.x;
        q_boot.rotation.y = data -> orientation.quaternion_local.y;
        q_boot.rotation.z = data -> orientation.quaternion_local.z;

        double yaw_in_map = GetYaw(map_to_boot, q_boot);

        // MFF_LOG_INFO("yaw_in_boot:%f. yaw_in_map:%f.",
        //               data->orientation.euler_local.yaw,yaw_in_map);

        static float curr_floor = 0;
        int curr_road_id = data->road_lane_id_info.road_id.id;
        //使用全局变量，监控地图更新
        int& old_road_id = MREG_VALMEM_GET(lpnp_report, old_road_id);
        if(old_road_id != curr_road_id){
            auto roadidMap = MREG_VALMEM_GET(lpnp_report, roadid_to_floor);
            if(roadidMap.find(curr_road_id)!= roadidMap.end()){
                curr_floor = roadidMap.find(curr_road_id)->second;
                MFF_LOG_INFO("%s curr_road_id = %d ,curr_floor = %lf",__FUNCTION__,curr_road_id,curr_floor);
                old_road_id = curr_road_id;
            }
        }

        auto parking_map = MREG_VALMEM_GET(lpnp_report, parking_map);
        float map_z = getMapZ(curr_road_id, curr_floor, parking_map);

        SetVehiclePosition(
            MREG_VAL_GET(lpnp_parking_lot_id),
            curr_floor,
            map_point.x,
            map_point.y,
            map_point.z
        );

        auto& pos = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status8;
        pos.resize(1);
        pos[0].ReservedSubElement1 = data->road_lane_id_info.road_id.id;
        pos[0].ReservedSubElement2 = curr_floor;
        pos[0].ReservedSubElement3 = map_point.x;
        pos[0].ReservedSubElement4 = map_point.y;
        if(!isIntegerFloat(curr_floor) || map_z == float_max)
        {
            pos[0].ReservedSubElement5 = map_point.z;
        }else{
            pos[0].ReservedSubElement5 = map_z;
        }
        pos[0].ReservedSubElement6 = data->orientation.euler_local.roll;
        pos[0].ReservedSubElement7 = data->orientation.euler_local.pitch;
        pos[0].ReservedSubElement8 = static_cast<float>(yaw_in_map);
        MFF_LOG_INFO("VehPos_Cruising. map_id:%f. floor:%f. x:%f. y:%f. z:%f. roll:%f, pitch:%f. yaw:%f.",
                     pos[0].ReservedSubElement1,pos[0].ReservedSubElement2,
                     pos[0].ReservedSubElement3, pos[0].ReservedSubElement4, pos[0].ReservedSubElement5,
                     pos[0].ReservedSubElement6, pos[0].ReservedSubElement7, pos[0].ReservedSubElement8);
    }else{
        // MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status8.clear();
        auto& pos = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status8;
        pos.resize(1);
        pos[0] = TMAS::msf_define::ReservedStructType3{0};
        pos[0].ReservedSubElement3 = data->position.position_local.x;
        pos[0].ReservedSubElement4 = data->position.position_local.y;
        pos[0].ReservedSubElement5 = data->position.position_local.z;
    }

}

void ProcessLocalizationResult(const std::shared_ptr<maf_mla_localization::MLALocalization>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_GET(MAF_LocalizationResult) = data;

    auto& soa_position_data = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct;
    soa_position_data = {0};
    auto& data_ipd_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic;

    soa_position_data.TimeStamp = data->header.stamp / 1000000;  // ms
    soa_position_data.Position.x_d = data->position.position_global.longitude;
    soa_position_data.Position.y_d = data->position.position_global.latitude;
    soa_position_data.Position.z_d = data->position.position_global.altitude;

    MFF_LOG_DEBUG(
        "Received LocalizationResult data: status.available: %u, status.status_info.common: %lu",
        data->status.available & maf_mla_localization::MLAStatus::MLA_STATUS_INFO,
        data->status.status_info.common);
    if ((data->status.available & maf_mla_localization::MLAStatus::MLA_STATUS_INFO) != 0 &&
        data->status.status_info.common >= 4 && data->status.status_info.common <= 8) {
        const auto& reports = MREG_VAL_GET(all_nodes_report);
        node_status::NodeType node_type = node_status::NodeType::MODULE_LOCATION;
        if (reports.find(node_type) != reports.end()) {
            soa_position_data.Status = static_cast<uint8_t>(reports.at(node_type).status);
            soa_position_data.Status_Extended =
                static_cast<uint64_t>(reports.at(node_type).detail_status);
        } else {
            soa_position_data.Status = 0x08;
            soa_position_data.Status_Extended = 0x0100;
        }

        soa_position_data.Quality = 99;
        soa_position_data.HD_Status = 0;      // HD available
        soa_position_data.CoordinateRef = 2;  // 0x1=wgs84, 0x2=gcj
        soa_position_data.MapVer = MREG_VAL_GET(mapver);

        soa_position_data.Yaw = data->orientation.euler_global.yaw;
        soa_position_data.Pitch = data->orientation.euler_global.pitch;
        soa_position_data.Roll = data->orientation.euler_global.roll;

        const uint16_t m_urid = static_cast<uint16_t>(data->road_lane_id_info.road_id.area_id);
        const uint32_t m_tileid = static_cast<uint32_t>(data->road_lane_id_info.road_id.map_id);
        const uint16_t m_lgid = static_cast<uint16_t>(data->road_lane_id_info.lane_id.id);
        const uint16_t m_laneseq = static_cast<uint16_t>(data->road_lane_id_info.lane_id.count);
        soa_position_data.Road_ID =
            (static_cast<uint64_t>(m_urid) << 48) | (static_cast<uint64_t>(m_tileid) << 16);
        soa_position_data.Lane_ID =
            (static_cast<uint64_t>(m_lgid) << 48) | (static_cast<uint64_t>(m_laneseq) << 32);

    } else {
        soa_position_data.Lane_ID = ~0;
        soa_position_data.Road_ID = ~0;
        soa_position_data.MapVer = ~0;
        soa_position_data.HD_Status = 1;  // HD not available
    }
    data_ipd_periodic.HDStatus = soa_position_data.HD_Status;
}

void ProcessVehicleServiceInfo(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->stamp > 300000000) return;
    static int previous_extreme_state = 0;
    static uint8_t previous_imcuToIPD_rsrv = 0;
    static uint8_t previous_easyLevel_click = 0;
    const uint8_t current_easyLevel_click = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->ICBVC_100ms_Group78_Reserved4;
    auto& info = MREG_VAL_GET(vehicleservice_info);
    // vehicle_service/info中的stamp单位为us
    info.report_timestamp_ns = data->stamp;
    auto& RWSGW_10ms_Group00_Reserve02 = MREG_VAL_GET(RWSGW_10ms_Group00_Reserve02);
    auto& extreme_drive_status = MREG_VAL_GET(extreme_drive_status);
    JsonReader reader(data->frame_id, JsonLib::kYYJson);;
    reader.Get<uint8_t>("throttle.status", info.throttle, 0);
    reader.Get<uint8_t>("brake.status", info.brake, 0);
    reader.Get<uint8_t>("steering.status", info.steering, 0);
	reader.Get<uint8_t>("steering.EPSAIPltAngRespStsInh", info.EPSAIPltAngRespStsInh,
                              0);

    // controller info, for  im_middleware
    auto& ctrl_info = MREG_VAL_GET(L_controller_info);
    ctrl_info.report_timestamp_ns = data->stamp;
    reader.Get<uint8_t>("eps_parking_resp", ctrl_info.eps_parking_resp);
    reader.Get<uint8_t>("eps_pilot_resp", ctrl_info.eps_pilot_resp);
    reader.Get<uint8_t>("rws_resp", ctrl_info.rws_resp);
    reader.Get<uint8_t>("ibs_parking_resp", ctrl_info.ibs_parking_resp);
    reader.Get<uint8_t>("ibs_pilot_resp", ctrl_info.ibs_pilot_resp);
    reader.Get<uint8_t>("imcu_parking_resp", ctrl_info.imcu_parking_resp);
    reader.Get<uint8_t>("imcu_pilot_resp", ctrl_info.imcu_pilot_resp);
    reader.Get<uint8_t>("scu_resp", ctrl_info.scu_resp);
    reader.Get<uint8_t>("bcm_resp", ctrl_info.bcm_resp);
    reader.Get<bool>("can_keep_lcc", ctrl_info.can_keep_lcc);
    reader.Get<uint8_t>("EPSAIPltAngRespStsInh", ctrl_info.eps_inh);
    reader.Get<bool>("vms_resp_timeout", ctrl_info.is_vms_resp_timeout, false);
    reader.Get<uint8_t>("RWSGW_10ms_Group00_Reserve02", RWSGW_10ms_Group00_Reserve02, 0);
    reader.Get<uint8_t>("IMCU_025ms_Group05_Reserve02", extreme_drive_status, 0);
    reader.Get<uint8_t>("RZCU_ZONE_10ms_Group64_Reserved1", ctrl_info.RZCU_ZONE_10ms_Group64_Reserved1, 0);
    reader.Get<uint8_t>("RZCU_ZONE_10ms_Group64_Reserved2", ctrl_info.RZCU_ZONE_10ms_Group64_Reserved2, 0);

    if (info.steering != 0) {
        TriggerEvent(MFF_MCORE::EVT_SteeringOverride);
        MFF_LOG_INFO("[MFF]>>SteeringOverride Happend!!!");
    }
    if (info.throttle == 1&&
            (CM(IsCurrentInActiveState)() || CM(IsCurrentInAPAParkingActive)())) {
        TriggerEvent(MFF_MCORE::EVT_ThrottleOverride);
        MFF_LOG_INFO("[MFF]>>ThrottleOverride Happend!!!");
    }
    if (info.brake != 0) {
        TriggerEvent(MFF_MCORE::EVT_BrakeOverride);
        MFF_LOG_INFO("[MFF]>>BrakeOverride Happend!!!");
    }

    // if not in active state, ignoring the override signal and keep updating the time
    if (info.throttle == 0 || !CM(IsCurrentInActiveState)()) {
        MREG_VAL_GET(throttle_override_started_sec) = NOW_S;
    }

    if(previous_extreme_state != extreme_drive_status){
        if(extreme_drive_status == 0 && previous_extreme_state == 2){
            MFF_LOG_INFO("[EXTREME_DRIVE]>>send reset to parkingfusion, because of state from 2 to 0");
            SendResetToParkingFusion();
        }
        if(((extreme_drive_status == 0 || extreme_drive_status == 3) && (previous_extreme_state == 2 || previous_extreme_state == 1))){
            MFF_LOG_INFO("[EXTREME_DRIVE]>>send reset to related modulse, because of state from 2/1 to 0/3");
            SendExtremeResetRequest();
        }
        previous_extreme_state = extreme_drive_status;
    }
    //原地掉头0x1 -0x0
    if(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->IMCUtoIPD_Rsrv01 != previous_imcuToIPD_rsrv){
        if(previous_imcuToIPD_rsrv == 1 && MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->IMCUtoIPD_Rsrv01 == 0){
            MFF_LOG_INFO("[U-Turn]>>send reset to  related modulse, because of IMCUtoIPD_Rsrv01 from 1 to 0");
            SendExtremeResetRequest();
        }
        previous_imcuToIPD_rsrv = MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->IMCUtoIPD_Rsrv01;
    }
    //一键调平 0x1,0x2, 0x3, 0x4 → 0x0, 0x3F
    if(previous_easyLevel_click != current_easyLevel_click){
        if((previous_easyLevel_click == 0x1 || previous_easyLevel_click == 0x2 || previous_easyLevel_click == 0x3 || previous_easyLevel_click == 0x4) &&
                (current_easyLevel_click == 0x0 || current_easyLevel_click == 0x3F)){
                    MFF_LOG_INFO("[OneClickLevel]>>send reset to  related modulse, because of easyLevel_click from %d to %d.", previous_easyLevel_click, current_easyLevel_click);
                    SendExtremeResetRequest();
        }
        previous_easyLevel_click = current_easyLevel_click;
    }

}

// void ProcessWorldModelInfo(std::shared_ptr<maf_std::Header>& data) {
//     // if (NOW_NS - data->stamp > 300000000) return;

//     auto& info = MREG_VAL_GET(worldmodel_info);
//     info.report_timestamp_ns = data->stamp;

//     JsonReader reader(data->frame_id, JsonLib::kYYJson);;
//     reader.Get<float>("destination_info.distance_to_destination",
//                            info.distance_to_destination);
//     reader.Get<float>("destination_info.distance_to_ramp_start",
//                            info.distance_to_ramp);
// }


void ProcessSysMFucMode(const std::shared_ptr<TMAS::msf_hmi::SysMToMFF>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if(MREG_VAL_GET(sentry_info_report).sentry_switch_flag){
        return;
    }
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, NOAQukSwRpt, data->NOAQukSwSts);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, NOASwRpt, data->NOASw);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, LaneChngCnfmSwRpt, data->LaneChngCnfmSw);

    // for APA report
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PrkingFucRpt, data->PrkingFucReq);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, APKCtlModeRpt, data->APKCtlMode);


    switch (data->ReservedParkingStsRequest[5]) {
            //1=Left;2=Right; 3= Back Left; 4=Back Right; 7=Forward
            //0x7=Left; 0x8=Right;  0x29=Back Left; 0x30=Back Right; 0x1E=Forward;
            //apaout_slot_type: 1 水平库位；2.垂直库位； 3.斜列
            case 0x7:
            if(MREG_VAL_GET(apaout_slot_type) == 1){
                MREG_VAL_GET(chosen_parking_out_direction) = 0x80;
            }else if(MREG_VAL_GET(apaout_slot_type) == 2 ||
                        MREG_VAL_GET(apaout_slot_type) == 3 ){
                MREG_VAL_GET(chosen_parking_out_direction) = 0x2;
            }
            break;
            case 0x8:
            if(MREG_VAL_GET(apaout_slot_type) == 1){
                MREG_VAL_GET(chosen_parking_out_direction) = 0x200;
            }else if(MREG_VAL_GET(apaout_slot_type) == 2 ||
                        MREG_VAL_GET(apaout_slot_type) == 3){
                MREG_VAL_GET(chosen_parking_out_direction) = 0x4;
            }
            break;
            case 0x29:
                MREG_VAL_GET(chosen_parking_out_direction) = 0x800;
                break;
            case 0x30:
                MREG_VAL_GET(chosen_parking_out_direction) = 0x1000;
                break;
            case 0x1E:
                MREG_VAL_GET(chosen_parking_out_direction) = 0x1;
                break;
            case 0x18:
                MREG_VAL_GET(chosen_parking_out_direction) = 0x10;
                break;
            case 0x19:
                MREG_VAL_GET(chosen_parking_out_direction) = 0x20;
                break;
            default:
                break;
    }


    // add timestamp to avoid multiple reset signals in short period...
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->SpdSet == 0x1 ||
         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[1] == 0x1) &&
        (NOW_NS - MREG_VAL_GET(reset_cruise_speed_timestamp)) > 500000000) {
        bool is_satisfied_to_set_slif_speed =
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info.SLIFSts >= 0x01 &&
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info.SLIFSts <= 0x03 &&
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info.SpdAstSysTrgtSpd > 0 &&
            std::abs((int)(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd -
                           MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).pilot_info.SpdAstSysTrgtSpd)) <=
                60;
        if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[1] == 0x1 &&
            is_satisfied_to_set_slif_speed) {
            // iACC set
            TriggerEvent("ResetToSLIFSpeed");
            MFF_LOG_INFO("ResetToSLIFSpeed By User!!! From L-sysm ReservedPilotStsRequest[1] == 1");
        } else if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->SpdSet == 0x1 && (CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInACCActiveState)())) {
            // Reset Cruise Speed
            TriggerEvent(MFF_MCORE::EVT_ResetCruiseSpeed);
            MFF_LOG_INFO("ResetCruiseSpeed!!! From L-sysm SpdSet == 1");
            MREG_VALMEM_GET(throttle_override_setspeed_info, setspeed_aurix_timestamp_ns) = NOW_NS;
        }
        MREG_VAL_SET(reset_cruise_speed_timestamp, NOW_NS);
    }
    if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[0] == 0x1) {
        // Update Cmd
        TriggerEvent("UpdateCmd");
        MFF_LOG_INFO("Update Cmd By User!!! From L-sysm ReservedPilotStsRequest[0] == 1");
    }

    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x01) == 0x01) {
        MFF_LOG_INFO("ABS error!!! From L-sysm AvtSts & 0x01 == 0x01");
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x02) == 0x02) {
        MFF_LOG_INFO("TCS error!!! From L-sysm AvtSts & 0x02 == 0x02");
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x04) == 0x04) {
        MFF_LOG_INFO("MSR error!!! From L-sysm AvtSts & 0x04 == 0x04");
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x08) == 0x08) {
        MFF_LOG_INFO("VSE error!!! From L-sysm AvtSts & 0x08 == 0x08");
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x40) == 0x40) {
        MFF_LOG_INFO("HDC Highway error!!! From L-sysm AvtSts & 0x40 == 0x40")
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x80) == 0x80) {
        MFF_LOG_IF(WARN, MREG_VALMEM_GET(mpilot_report, hmi_warning_hmi) != 0, "There is DriverToq!!! From L-sysm AvtSts & 0x80 == 0x80");
        if(!MREG_VALMEM_GET(mrm_report, is_special_scene_to_mrm_triggered)){
            TriggerEvent("HandsOnBySteeringIntervene");
        }
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x100) == 0x100) {
        MFF_LOG_INFO("HDC APA error!!! From L-sysm AvtSts & 0x100 == 0x100")
    }
    if ((MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts & 0x200) == 0x200) {
        if(MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) > 40){
            MFF_LOG_INFO("HOD error and driver takes over, quit to acc.");
            MREG_VALMEM_GET(hod_error_report, hod_error_need_quit) = true;
            MREG_VALMEM_GET(hod_error_report, hod_error_sent_msg) = false;
            MREG_VALMEM_GET(hod_error_report, hod_error_msg_count) = 0;
        }
    }
}

void ProcessDirectionIndicator(const std::shared_ptr<TMAS::msf_hmi::DircnIndPdu>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MFF_LOG_INFO("[MFF] => DircnIndPdu: lamp(L:%d, R:%d), flap signal(%d - %d).",
                  (uint8_t)data->LDircnIO, (uint8_t)data->RDircnIO, data->DircnIndLampSwSts,
                  data->DircnIndLampSwStsMntry);
    auto& left_lit = MREG_VAL_GET(left_lamp_lit_status);
    auto& last_left_lit_ts = MREG_VAL_GET(last_left_lamp_lit_on_timestamp);
    if (data->LDircnIO) {
        left_lit = true;
    } else if (left_lit) {
        last_left_lit_ts = NOW_NS;
        left_lit = false;
    }
    auto& right_lit = MREG_VAL_GET(right_lamp_lit_status);
    auto& last_right_lit_ts = MREG_VAL_GET(last_right_lamp_lit_on_timestamp);
    if (data->RDircnIO) {
        right_lit = true;
    } else if (right_lit) {
        last_right_lit_ts = NOW_NS;
        right_lit = false;
    }
    // DircnIndLampSwSts => 1: left solid flap; 2. right solid flap
    // DircnIndLampSwStsMntry =>
    // 1: slight flap to left, 2: solid flap to left;
    // 3: slight flap to right, 4: solid flap to right.
    // if DircnIndLampSwSts indicates it is a solid flap, needs to overwrite the value
    // because the DircnIndLampSwStsMntry jumps from a slight to a solid one sometimes
    auto& last_req = MREG_VAL_GET(current_lamp_request);
    auto current_req = data->DircnIndLampSwStsMntry;
    current_req =
        (data->DircnIndLampSwSts == 1) ? 2 : ((data->DircnIndLampSwSts == 2) ? 4 : current_req);
    if (current_req > 4) {
        last_req = 0;
        return;
    }
    // 重拨时在重拨信号前后可能会有一帧轻拨信号误报，所以处理轻拨信号时使用下降沿
    if (current_req == last_req) return;
    if (last_req == 2 && current_req == 1) return;  // 重拨信号后的轻拨信号为误报
    if (last_req == 4 && current_req == 3) return;
    if (current_req == 0 && last_req == 1) {  // 左轻拨信号回到0,下降沿触发
        TriggerEvent(MFF_MCORE::EVT_LeftIndicatorShortActivation);
        MFF_LOG_INFO("Left short indicator signal triggered...");
        if(CM(IsCurrentInFollowCPActiveState)()){
            MREG_VAL_GET(FollowCPReport).is_followcar_confirm = true;
        }
    } else if (current_req == 2) {
        TriggerEvent(MFF_MCORE::EVT_LeftIndicatorLongActivation);
        MFF_LOG_INFO("Left long indicator signal triggered...");
    } else if (current_req == 0 && last_req == 3) {  // 右轻拨信号回到0,下降沿触发
        TriggerEvent(MFF_MCORE::EVT_RightIndicatorShortActivation);
        MFF_LOG_INFO("Right short indicator signal triggered...");
        if(CM(IsCurrentInFollowCPActiveState)()){
            MREG_VAL_GET(FollowCPReport).is_followcar_confirm = true;
        }
    } else if (current_req == 4) {
        TriggerEvent(MFF_MCORE::EVT_RightIndicatorLongActivation);
        MFF_LOG_INFO("Right long indicator signal triggered...");
    }
    last_req = current_req;
}

void ProcessCruiseSetting(const std::shared_ptr<TMAS::msf_hmi::IcmPdu52>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if ((data->CCSwStsDistDecSwA && !MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsDistDecSwA) ||
        (data->CCSwStsDistIncSwA && !MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsDistIncSwA) ||
        (data->CCSwStsSpdDecSwA && !MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsSpdDecSwA) ||
        (data->CCSwStsSpdIncSwA && !MREG_VAL_GET(MFF_RTE_IcmPdu52_Internal)->CCSwStsSpdIncSwA)) {
        TriggerEvent("HandsOnByCruiseButton");
    }
    const auto& config = CFG_GET(pilot);

    MREG_VAL_SET(MFF_RTE_IcmPdu52_Internal, data);
    MFF_LOG_DEBUG(
        "[MFF] => ICMPdu52 processing: dist(dec, inc): (%d, %d), spd(dec, "
        "inc):(%d, %d).\n",
        (uint8_t)data->CCSwStsDistDecSwA, (uint8_t)data->CCSwStsDistIncSwA,
        (uint8_t)data->CCSwStsSpdDecSwA, (uint8_t)data->CCSwStsSpdIncSwA);

    if (data->CCSwStsSpdIncSwA) {
        uint16_t& count = MREG_VAL_GET(speed_inc_count);
        count++;
        if (count >= config.speed_long_press_min_frame_count &&
                    (count - config.speed_long_press_min_frame_count) % config.speed_long_press_trigger_frame_count ==
                        0) {
            if (CM(IsInStandStillWait)()) {
                MFF_LOG_INFO("trigger evt MPilotResumeRequest");
                TriggerEvent(MFF_MCORE::EVT_MPilotResumeRequest);
            } else {
                MFF_LOG_INFO("trigger evt CruiseSpeedIncLongPress");
                TriggerEvent(MFF_MCORE::EVT_CruiseSpeedIncLongPress);
            }
        }
    } else {
        uint16_t& count = MREG_VAL_GET(speed_inc_count);
        if (count > 0) {
            if (count < config.speed_long_press_min_frame_count) {
                if (CM(IsInStandStillWait)()) {
                    MFF_LOG_INFO("trigger evt MPilotResumeRequest");
                    TriggerEvent(MFF_MCORE::EVT_MPilotResumeRequest);
                } else {
                    MFF_LOG_INFO("trigger evt CruiseSpeedIncShortPress");
                    TriggerEvent(MFF_MCORE::EVT_CruiseSpeedIncShortPress);
                }
            }
            count = 0;
            // if (!CM(IsInStandStillWait)()) TriggerEvent(MFF_MCORE::EVT_SpeedPressReleased);
             if (!CM(IsInStandStillWait)()) {
                //set speed flag
                MREG_VAL_GET(np_set_speed_flag) = true;
                TriggerEvent(MFF_MCORE::EVT_SpeedPressReleased);
            }
        }
    }

    if (data->CCSwStsSpdDecSwA) {
        uint16_t& count = MREG_VAL_GET(speed_dec_count);
        count++;
        if (count >= config.speed_long_press_min_frame_count &&
            (count - config.speed_long_press_min_frame_count) % config.speed_long_press_trigger_frame_count ==
                0) {
            TriggerEvent(MFF_MCORE::EVT_CruiseSpeedDecLongPress);
        }
    } else {
        uint16_t& count = MREG_VAL_GET(speed_dec_count);
        if (count > 0) {
            if (count < config.speed_long_press_min_frame_count) TriggerEvent(MFF_MCORE::EVT_CruiseSpeedDecShortPress);
            count = 0;
            MREG_VAL_GET(np_set_speed_flag) = true;
            TriggerEvent(MFF_MCORE::EVT_SpeedPressReleased);
        }
    }

    if (data->CCSwStsDistIncSwA) {
        uint16_t& count = MREG_VAL_GET(time_distance_inc_count);
        count++;
        if (count == 1) {
            TriggerEvent(MFF_MCORE::EVT_IncreaseCruiseTimeDistance);
        } else if (count % 25 == 0) {
            TriggerEvent(MFF_MCORE::EVT_IncreaseCruiseTimeDistance);
        }
    } else if (MREG_VAL_GET(time_distance_inc_count) > 0) {
        MREG_VAL_SET(time_distance_inc_count, 0);
        TriggerEvent(MFF_MCORE::EVT_DisPressReleased);
    }

    if (data->CCSwStsDistDecSwA) {
        uint16_t& count = MREG_VAL_GET(time_distance_dec_count);
        count++;
        if (count == 1) {
            TriggerEvent(MFF_MCORE::EVT_DecreaseCruiseTimeDistance);
        } else if (count % 25 == 0) {
            TriggerEvent(MFF_MCORE::EVT_DecreaseCruiseTimeDistance);
        }
    } else if (MREG_VAL_GET(time_distance_dec_count) > 0) {
        MREG_VAL_SET(time_distance_dec_count, 0);
        TriggerEvent(MFF_MCORE::EVT_DisPressReleased);
    }

    MFF_LOG_DEBUG(
        "[MFF] => speed_inc_count:(%d) speed_dec_count(%d), time_distance_inc_count(%d), "
        "time_distance_dec_count(%d).\n",
        MREG_VAL_GET(speed_inc_count), MREG_VAL_GET(speed_dec_count),
        MREG_VAL_GET(time_distance_inc_count), MREG_VAL_GET(time_distance_dec_count));
}

void ProcessCameraFailsafeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // Get previous camera failsafe status
    MREG_VAL_SET(last_camera_status, MREG_VAL_GET(camera_status));
    const auto config = MREG_VAL_GET(mff_config);
    if (!config.camera_failsafe_turn_on) {
        return;
    }
    bool IsCheckSurroundCamera = (MREG_VAL_GET(image_failsafe_config) >> 2) & 1;
    MFF_FOR_START (auto& item : data->nodes_status) {
        if(!IsCheckSurroundCamera && (item.node_type == 0x33 || item.node_type == 0x36)) continue;
        if (item.node_type == 0x30) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR, item);
        } else if (item.node_type == 0x31) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE, item);
        } else if (item.node_type == 0x33) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT, item);
        } else if (item.node_type == 0x36) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT, item);
        } else if (item.node_type == 0x35) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID, item);
        } else if (item.node_type == 0x34) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR, item);
        } else if (item.node_type == 0x37) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR, item);
        } else if (item.node_type == 0x38) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE, item);
        } else if (item.node_type == 0x3A) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE, item);
        } else if (item.node_type == 0x39) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE, item);
        } else if (item.node_type == 0x3B) {
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE, item);
        } else {
            continue;
        }
        MFF_FOR_END
    }
}

void ProcessImageFailsafeCFDI() {
    using namespace maf_perception_interface;
    if (!CM(IsCurrentInActiveState)() && !CM(IsCurrentInAPAActiveState)() && !CM(IsCurrentInRADSParkingActive)()) {
        if (CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE))) {
            // can not enter highway function
            SetInfoForCFDI("ImageFailsafeWarning", 1);
        }
        if (CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE))) {
            // can not enter parking function
            SetInfoForCFDI("ImageFailsafeWarning", 4);
        }
    } else if (CM(IsCurrentInActiveState)()) {
        if (CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE))) {
            // will quit highway function
            SetInfoForCFDI("ImageFailsafeWarning", 2);
        }
        if (!CM(IsCurrentInACCActiveState)() &&
            (CM(IsCameraTurnsFailsafe)(
                 static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE)) ||
             CM(IsCameraTurnsFailsafe)(
                 static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE)) ||
             CM(IsCameraTurnsFailsafe)(
                 static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR)) ||
             CM(IsCameraTurnsFailsafe)(
                 static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR)))) {
            // can not lane-change
            SetInfoForCFDI("ImageFailsafeWarning", 3);
        }
    } else if (CM(IsCurrentInAPAActiveState)() || CM(IsCurrentInRADSParkingActive)()) {
        if (CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE)) ||
            CM(IsCameraTurnsFailsafe)(
                static_cast<uint8_t>(CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE))) {
            // will quit parking function
            SetInfoForCFDI("ImageFailsafeWarning", 5);
        }
    }
}

void ProcessSpeedLimitSign(const std::shared_ptr<maf_perception_interface::MLocPerception>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->stamp > 300000000) return;
    // get the switch status from what MFF sent.
    const auto& slif_sw = MREG_VAL_GET(MFF_RTE_SystemManagerResponse_Internal).SpdLmtMdlSwRpt;
    // 0 : NA, 1: OFF, 2: SLIF, 3: ISA
    if (slif_sw == 0x00 || slif_sw == 0x01) {
        return;
    }
    if ((data->traffic_sign_perception.available &
         maf_perception_interface::TrafficSignPerception::VISION_PERCEPTION_TRAFFIC_SIGN_RESULT) !=
        maf_perception_interface::TrafficSignPerception::VISION_PERCEPTION_TRAFFIC_SIGN_RESULT)
        return;

    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    static uint64_t last_limit_report_timestamp = 0;
    // map meaning: speed limit => votes
    static std::map<uint8_t, uint8_t> detected{};
    static std::map<uint8_t, uint8_t> undetected{};
    static bool fresh_new{true};
    auto now_us = NOW_US;
    // if the limit is reported 500ms ago, take as a new speed limit sign detected
    if (detected.size() > 0 && now_us - last_limit_report_timestamp > 500000) {
        detected.clear();
        undetected.clear();
        fresh_new = true;
        MFF_LOG_INFO("%s: cleared the detection history.", __FUNCTION__);
    }

    std::set<uint8_t> current_detects{};
    MFF_FOR_START (const auto& sign : data->traffic_sign_perception.traffic_signs) {
        if (!sign.is_speed_sign) continue;
        if (sign.score < 0.5) continue;

        if(sign.speed_type.value ==
            maf_perception_interface::SpeedSignTypeEnum::SPEED_SIGN_TYPE_HIGH_SPEED ||
            sign.speed_type.value ==
            maf_perception_interface::SpeedSignTypeEnum::SPEED_SIGN_TYPE_LOW_SPEED){
                MREG_VAL_GET(traffic_sign_speed_flag) = true;
            }
        uint8_t limit = 0;
        if (sign.speed_type.value ==
            maf_perception_interface::SpeedSignTypeEnum::SPEED_SIGN_TYPE_HIGH_SPEED) {
            const auto& val = sign.speed_num.value;
            limit = (val <= 8) ? (val * 5) : (val - 4) * 10;
        } else if (sign.speed_type.value ==
                   maf_perception_interface::SpeedSignTypeEnum::SPEED_SIGN_TYPE_DESPEED) {
            limit = UINT8_MAX;
        }
        // sanity check just in case
        if (limit == 0) continue;
        MFF_LOG_INFO("%s: speed limit sign detected: value(%d).", __FUNCTION__, limit);
        // reported a valid speed limit sign
        last_limit_report_timestamp = now_us;
        ++detected[limit];
        current_detects.emplace(limit);
        MFF_FOR_END
    }

    if (detected.empty()) {
        fresh_new = true;
        return;
    }
    uint8_t most_votes = 0;
    uint8_t most_voted_limit = 0;

    MFF_FOR_START (auto it = detected.begin(); it != detected.end();) {
        // if the sign is not found and accumulated missing time is exceeding 5 times
        if (current_detects.count(it->first) == 0 && ++undetected[it->first] >= 5) {
            MFF_LOG_INFO("%s: %d will be removed as no reporting anymore.", __FUNCTION__,
                         it->first);
            undetected.erase(it->first);
            it = detected.erase(it);
            continue;
        }
        // if same votes, then bigger value overwrites the smaller ones
        if (it->second >= most_votes) {
            most_votes = it->second;
            most_voted_limit = it->first;
        }
        ++it;
        MFF_FOR_END
    }

    // if the votes count of the most voted sign exceeds 5, then take it as a valid detection
    if (most_votes >= 5) {
        MFF_LOG_INFO("%s, among %ld candidates, reported speed limit (%d-%f) as potential.",
                     __FUNCTION__, detected.size(), most_voted_limit, cur_odo);
        auto& result = MREG_VAL_GET(speed_limits)[SpeedLimitSource::PERCEPTION];
        if (most_voted_limit > 0 && most_voted_limit != UINT8_MAX) {
            if (fresh_new || result.speed_limit != most_voted_limit) {
                result.is_new = true;
                result.speed_limit = most_voted_limit;
                result.start_position = cur_odo;
                fresh_new = false;
            }
            // if it is a reported limit, only update the end position
            result.end_position = cur_odo + MFF_MCORE::CalculateSLIFDistance(most_voted_limit);
        } else if (most_voted_limit == UINT8_MAX) {
            result.end_position = 0.0;
        }
    }
}

void ProcessDegradeControlData(const std::shared_ptr<TMAS::msf_hmi::VMSSafeToMFF>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_GET(MFF_RTE_DegradeControlIn_Internal) = data;
    static CmResult result = false;
    CmResult check = CM(IsDCFunctionalSafetyTriggered)();
    if (result.result() != check.result()) {
        result = check;
        if (result) {
            if (CM(IsMFFFunctionalSafetyTriggered)()) {
                SetInfoForCFDI("FunctionalSafety", 1);
            } else if (CM(IsControlFunctionalSafetyTriggered)()) {
                SetInfoForCFDI("FunctionalSafety", 2);
            } else {
                SetInfoForCFDI("FunctionalSafety", 128);
            }
            MFF_LOG_WARN("IsDCFunctionalSafetyTriggered check turns true: %d, %d.",
                         data->CrashInfo.reserved3[0],
                         data->CrashInfo.reserved3[1]);  // 缺少 data->reserved[8]
        } else {
            MFF_LOG_INFO("IsDCFunctionalSafetyTriggered check turns false.");
        }
    }
}

void ProcessADASPlanningStatus(const std::shared_ptr<maf_std::Header> &data){
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }

    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    uint8_t is_get_aes_status = 0;
    reader.Get<uint8_t>("aes.aes_mff_status", is_get_aes_status, 0);
    static bool  pre_aes_status = false;
    static bool  cur_aes_status = false;
    double aes_status = static_cast<double>(MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved4[42]);
    if(almost_equal(aes_status,1.0) || almost_equal(aes_status,2.0)){
        cur_aes_status = true;
    } else {
        cur_aes_status = false;
    }

    if((cur_aes_status == true && pre_aes_status == false )){
        SendAESStatus(1);
    } else if(cur_aes_status == false && pre_aes_status == true){
        SendAESStatus(0);
    } 

    if(cur_aes_status == true && is_get_aes_status == 0){
        SendAESStatus(1);
    } else if (cur_aes_status == false && is_get_aes_status == true){
        SendAESStatus(0);
    }
    pre_aes_status = cur_aes_status;
     MFF_LOG_DEBUG("is_get_aes_status %d,MREG_VAL_GET(MFF_RTE_AEBControlToMFFMonitor)->reserved4[42] %f,cur_aes_status %d,pre_aes_status %d",is_get_aes_status,aes_status,(uint8_t)cur_aes_status,pre_aes_status);
}

void ProcessFuncDiagData(const std::shared_ptr<TMAS::msf_hmi::FuncDiagSts>& data){
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (!CM(IsHODStatusOK)() && CM(IsCurrentInActiveState)() && !CM(IsCurrentInACCActiveState)() &&
        MREG_VAL_GET(HMI)->vehicle_speed_kph() >= 10.0){
        MREG_VAL_GET(hod_error_report).hod_error_in_active = true;
        MFF_LOG_INFO("HOD Error in active state. hod_error_start_timestamp_ns:%lu.",
                      MREG_VAL_GET(hod_error_report). hod_error_start_timestamp_ns);
    }else{
        MREG_VAL_GET(hod_error_report).hod_error_in_active = false;
        MREG_VAL_GET(hod_error_report). hod_error_start_timestamp_ns = NOW_NS;
    }
}

void CloseCEDisplay(){
    if(!CM(IsCurrentInUNPActiveState)() && !CM(IsCurrentStateInUnpFake)() && !CM(IsCurrentInPreactiveState)()){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat,
                                0);

    }
    MREG_VAL_GET(close_CEdisplay_started_millisec) = NOW_MS;
}

// Add for CE feature
void ProcessCEResult(const std::shared_ptr<maf_std::Header>& data) {
//     if (nullptr == data) {
//         MFF_LOG_ERROR("data is nullptr");
//         return;
//     }
//     MREG_VAL_GET(MFF_CE_Result) = data;
//     auto& ce_request = MREG_VAL_GET(MFF_CE_Request);
//     static int APConfiRat_result = 0;
//     static int CAMsgIndcr_result = 0;

//     if(CM(IsCurrentInHNPActiveState)()) {
//         if ((7 == MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts) ||
//             8 == MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts)) &&
//             (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AIPilotAudSw == 1)) {
//             ce_request.reset_flag = 0;
//             if (data->scene == maf_mff_ce::CE_Result::NORMAL) {
//                 if (data->alarm_level == maf_mff_ce::CE_Result::DATA_ERROR) {
//                     // MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                     //                 planning_control.pla_con_ap_confidence_struct
//                     //                     .APConfidenceInfoStruct_.APConfiRat,
//                     //                 0);
//                     CloseCEDisplay();
//                 } else {
//                     MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                                     planning_control.pla_con_ap_confidence_struct
//                                         .APConfidenceInfoStruct_.APConfiRat,
//                                     90);
//                     MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,other_info.CAMsgIndcr, 0);
//                 }
//             } else {
//                 if (data->alarm_level == maf_mff_ce::CE_Result::NORMAL_DRIVING) {
//                     MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                                     planning_control.pla_con_ap_confidence_struct
//                                         .APConfidenceInfoStruct_.APConfiRat,
//                                     90);
//                     MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,other_info.CAMsgIndcr, 0);
//                 } else if (data->alarm_level == maf_mff_ce::CE_Result::DANGER_WARNING) {
//                     MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                                     planning_control.pla_con_ap_confidence_struct
//                                         .APConfidenceInfoStruct_.APConfiRat,
//                                     60);
//                     MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,other_info.CAMsgIndcr, 0);
//                 } else if (data->alarm_level == maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER) {
//                     MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                                     planning_control.pla_con_ap_confidence_struct
//                                         .APConfidenceInfoStruct_.APConfiRat,
//                                     30);
//                     MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,other_info.CAMsgIndcr, 0);
//                     if (data->scene == maf_mff_ce::CE_Result::OFF_THE_RAMP) {
//                         // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 2);
//                     } else if (data->scene == maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE) {
//                         // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 1);
//                     } else if (data->scene == maf_mff_ce::CE_Result::LANE_CHANGE_FAILED) {
//                         // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 3);
//                     } else if (data->scene == maf_mff_ce::CE_Result::INTELLIGENT_AVOIDANCE) {
//                         MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 5);
//                     } else if (data->scene == maf_mff_ce::CE_Result::SHARP_TURN) {
//                         MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 4);
//                     } else if (data->scene == maf_mff_ce::CE_Result::CONE_COLLISION) {
//                         // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 8);
//                     } else if (data->scene == maf_mff_ce::CE_Result::THROUGH_THE_TUNNEL) {
//                         MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 6);
//                     }
//                 } else if (data->alarm_level == maf_mff_ce::CE_Result::DATA_ERROR) {
//                     CloseCEDisplay();
//                 }
//                 ce_request.AIPilotMsgIndcr = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr);
//             }
//         } else {
//             ce_request.reset_flag = 1;
//             CloseCEDisplay();
//         }

//         if (/*(0 != MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).ldw_info.FCWrnngSts) || */
//             (0 != MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).warning_info.RCWWrnng) ||
//             (2 == MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).warning_info.AIPilotWrnng_HMI ||
//             3 == MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).warning_info.AIPilotWrnng_HMI)) {
//             ce_request.reset_flag = 1;
//             CloseCEDisplay();
//         }
//         auto& info = MREG_VAL_GET(vehicleservice_info);
//         if(info.throttle == 1 && NOW_S - MREG_VAL_GET(throttle_override_started_sec) >= 0.1) {
//             CloseCEDisplay();
//         }
//         if(NOW_MS-MREG_VAL_GET(close_CEdisplay_started_millisec) <= 1000 && NOW_MS-MREG_VAL_GET(close_CEdisplay_started_millisec) > 0
//         && !CM(IsCurrentInUNPActiveState)() && !CM(IsCurrentStateInUnpFake)() && !CM(IsCurrentInPreactiveState)()){
//             MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
//                             planning_control.pla_con_ap_confidence_struct
//                                 .APConfidenceInfoStruct_.APConfiRat, 0);
//             MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0);
//         }
//     }
//     else {
//         ce_request.reset_flag = 1;
//     };

//     // MLOG START HERE
//     int APConfiRat_check =
//         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
//             .planning_control.pla_con_ap_confidence_struct.APConfidenceInfoStruct_.APConfiRat;

//     int CAMsgIndcr_check = MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.CAMsgIndcr;

//     if (APConfiRat_result != APConfiRat_check || CAMsgIndcr_result != CAMsgIndcr_check) {
//         APConfiRat_result = APConfiRat_check;
//         CAMsgIndcr_result = CAMsgIndcr_check;

//         MFF_LOG_DEBUG(
//             "%s, APConfiRat is (%d), other_info.CAMsgIndcr is (%d)", __FUNCTION__,
//             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
//                 .planning_control.pla_con_ap_confidence_struct.APConfidenceInfoStruct_.APConfiRat,
//             MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.CAMsgIndcr);
//     }

//     MFF_LOG_DEBUG("%s, current scene is (%d), current alarm level is (%d)", __FUNCTION__,
//                   data->scene, data->alarm_level);
//     MFF_LOG_DEBUG(
//         "%s, APConfiRat is (%d), CAMsgIndcr is (%d)", __FUNCTION__,
//         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal)
//             .planning_control.pla_con_ap_confidence_struct.APConfidenceInfoStruct_.APConfiRat,
//         MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.CAMsgIndcr);
        
}

static void ProcessHMIWidget(const std::shared_ptr<TMAS::msf_hmi::SysMToMFF>& data) {
    ////HMIwidget初始化
    MREG_VAL_GET(HMI)->set_is_aeb_active(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AEBSw == 4);

    if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw >= 0x2 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->NOAQukSwSts == 0x1 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->NOASw == 0x1 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->EndToEndPilotSw == 0x1) {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(true);
    }else if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw >= 0x2 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->NOAQukSwSts == 0x1 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->EndToEndPilotSw == 0x1) {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(true);
    }else if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw >= 0x2 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->NOAQukSwSts == 0x1 &&
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->NOASw == 0x1) {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(true);
    } else if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw >= 0x2) {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(true);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(true);
    } else if (MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw >= 0x1) {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(true);
    } else {
        MREG_VAL_GET(hmi_widget)->SetHnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetUnpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetCpSwitch(false);
        MREG_VAL_GET(hmi_widget)->SetAccSwitch(false);
    }
    SetBits(2, MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.ReservedControl24, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
    if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->mem_parking_to_mff.ReservedControl24 != 0x1)
    {
    MREG_VAL_GET(hmi_widget)->SetAccSwitch(false);
    }
}

void ProcessAEBControlToMFFMonitor(const std::shared_ptr<TMAS::msf_hmi::AEBControlToMFFMonitor> &data) {
    static uint8_t last_active_brake = 0x0;
    static uint64_t cool_time = NOW_S;

    MFF_LOG_INFO("ProcessAEB ControlT oMFFMonitor is called!!!,MREG_VAL_GET(meb_switch_conf_cloud):%d, MREG_VAL_GET(adas_meb_direction) :%d !", MREG_VAL_GET(meb_switch_conf_cloud), MREG_VAL_GET(adas_meb_direction));
    
    if (MREG_VAL_GET(meb_switch_conf_cloud)) {
        uint8_t current_active_brake = MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved4[43];
        if(0x4 == current_active_brake) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status30.ReservedSubElement_u8 = MREG_VAL_GET(adas_meb_direction); // MEB障碍物方向
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus25.ReservedSubElement_u8 = 0x01;// 打开ISC显示
        }

        uint64_t dur = NOW_S - cool_time;
        MFF_LOG_INFO("Get  current_active_brake : %d, last_active_brake:%d , dur_cooltime: %lu, memparking_meb_switch_Info: %d", current_active_brake, last_active_brake, dur, MREG_VAL_GET(memparking_meb_switch_Info));
        if(0x4 == last_active_brake && 0x4 != current_active_brake && NOW_S - cool_time > 5) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus25.ReservedSubElement_u8 = 0x0;// 关闭ISC显示  
        }

        cool_time = NOW_S;
        last_active_brake = current_active_brake;
    }
}

void ProcessLSystemManagerRequest(const std::shared_ptr<TMAS::msf_hmi::SysMToMFF>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_SET(previous_request_from_lsysm, *(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)));
    MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal) = data;

    ProcessHMIWidget(data);
    /// 设置行车（ACC CP HNP）的模式
    MREG_VAL_SET(func_mode, static_cast<MFF_MCORE::PilotFunctionMode>(
                                MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->Pilotchoose_Sw));

    ProcessSysMFucMode(data);
    if (CM(IsActiveCmdRecived)()) {
        // 按下进自动按钮重置double confirm的降级cp标志
        if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change)) {
            MREG_VALMEM_SET(double_confirm, is_cancel_navi_lane_change_success, false);
            MREG_VALMEM_SET(double_confirm, is_change_to_off_route_lane_success, false);
        }
        MFF_LOG_INFO("[MFF] =>Pilot Active Request triggered ..\n");
        if(!CM(IsCurrentInMpilotActiveState)()){
            MREG_VAL_GET(driver_request_pilotactive_time_ns) = NOW_NS;
            MFF_LOG_INFO("Driver request Pilot. update timestamp.");
        }
        // TriggerEvent("FollowCPActive");
        TriggerEvent(MFF_MCORE::EVT_MPilotActiveRequest);
    }
    if (CM(IsResumeCmdRecived)()) {
        MFF_LOG_INFO("[MFF] =>Pilot Resume Request triggered ..\n");
        if(!CM(IsCurrentInMpilotActiveState)()){
            MREG_VAL_GET(driver_request_pilotactive_time_ns) = NOW_NS;
            MFF_LOG_INFO("Driver request Pilot. update timestamp.");
        }
        TriggerEvent(MFF_MCORE::EVT_MPilotResumeRequest);
    }
    if (CM(IsQuitCmdRecived)()) {
        MFF_LOG_INFO("[MFF] =>Pilot Quit Request triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_MPilotQuitRequest);
    }
    if (CM(IsDownToAccCmdReceived)()) {
        MFF_LOG_INFO("[MFF] =>Pilot Down to ACC triggered ..\n");
        TriggerEvent("MPilotDownToAccRequest");
    }
    if (CM(IsLaneChangeConfirmOpenCmdRecived)() && !MREG_VAL_GET(confirm_lane_change_opened)) {
        if(CM(IsUNPNodeReady)()){
            MFF_LOG_INFO("[MFF] =>Lane Change Confirm Open Cmd trigger ..\n");
            TriggerEvent("LaneChangeConfirmOpen");
        }
    }
    if (CM(IsLaneChangeConfirmCloseCmdRecived)() && MREG_VAL_GET(confirm_lane_change_opened)) {
        if(CM(IsUNPNodeReady)()){
            MFF_LOG_INFO("[MFF] =>Lane Change Confirm Close Cmd trigger ..\n")
            TriggerEvent("LaneChangeConfirmClose");
        }
    }
    if (CM(RadsCancelCmd)()) {
        TriggerEvent("CancelCmdFromRads");
    }

    if (CM(IsRPAConfirmingFromAppRecived)()) {
        MREG_VAL_GET(rpa_confirming_from_app_timestamp_ns) = NOW_NS;
        MFF_LOG_INFO("[MFF] => IsRPAConfirmingFromAppRecived Cmd triggered ..\n");
        TriggerEvent("RPAConfirmingFromAppCmd");
    }

    if(CM(IsRPAConfirmingFromFicmInManualRecived)()){
        MFF_LOG_INFO("[MFF] => MobileConfirming Cmd in Manual triggered ..\n");
        if(CM(IsLpnpParkingModeCruising)()){
            if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING)){
                MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = true;
                TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingIn);
                TriggerEvent("ManualMobileConfirming");
                if(MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
                    TriggerEvent("ParkingNearbyConfrimingToRPAconfriming");
                    MFF_LOG_INFO("[MFF] => MobileConfirming Cmd in parkingnearby confriming triggered ..\n");
                }else{
                    TriggerEvent("CruisingCompleteBackToAPAStandby");
                    MFF_LOG_INFO("[MFF] => MobileConfirming Cmd in parkingnearby cannot activated ..\n");
                    MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = false;
                    MREG_VALMEM_SET(apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
                }
            }
        }
        TriggerEvent("ManualMobileConfirming");
        TriggerEvent("DIYMobileConfirming");
    }
    //快捷泊车
    if((CM(IsLiteAVPGearParkSuccess)()) && 
        (CM(IsRPAODDSatisfied)())){
        MFF_LOG_INFO("[MFF] => LiteAVP Confirming  Manual triggered ..\n");
        TriggerEvent("LiteAVPConfirming");
    }

    if(CM(IsRPAConfirmingFromFicmRecived)()){
        MREG_VAL_GET(rpa_confirming_from_ficm_timestamp_ns) = NOW_NS;
        MFF_LOG_INFO("[MFF] => MobileConfirming Cmd triggered ..\n");
        TriggerEvent("MobileConfirming");
        if(CM(IsLpnpParkingModeCruising)()){
            if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN)){
                TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingPaused);
                MFF_LOG_INFO("[MFF] => ParkingPaused Cmd in Remember parkingin triggered ..\n");
                MREG_VALMEM_GET(lpnp_report, cruising_in_swtich_to_rpa) = true;
            }
        }
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)){
            SendRPAMsg();
        }
        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING)){
            SendLPNPCruisingRequestToPlanning(NSPReqCmdEnum::STOP_WITH_GEAR_P);
            MFF_LOG_INFO("RPAConfirming, send stop for planning");
        }
    }

//快捷泊车暂停状态切换确认
    if(CM(IsLiteAVPConfirmingFromFicmRecived)() && CM(IsCurrentInAPAParkingPaused)()){
        MFF_LOG_INFO("[MFF] => LiteAVP Confirming  from pause triggered ..\n");
        TriggerEvent("LiteAVPConfirmingFromPause");
    }

    if (CM(IsRADSConfirmingCmdRecived)()) {
        MFF_LOG_INFO("[MFF] => IsRADSConfirmingCmdRecived Cmd triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_EnableRADS);
        if(MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)){
            SendRadsMsg();
        }
    }
    if (CM(IsRADSStartCruisingCmdRecived)() && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_55_LVP_PARKING_PREACTIVE)) {
        MFF_LOG_INFO("[MFF] =>RADS Start Cruising Request triggered ..\n");
        TriggerEvent("StartRADSCruising");
    }
    if (CM(IsRADSStartCruisingCmdRecived)() && MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING) &&
        CM(IsLpnpParkingModeMapping)()) {
        MFF_LOG_INFO("[MFF] =>RADS Start Cruising Request in LPNPMapping triggered ..\n");
        TriggerEvent("StartRADSCruising");
    }
    if (CM(IsRADSStopCruisingCmdRecived)() && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_37_AVPARKING)) {
        MFF_LOG_INFO("[MFF] =>RADS Stop Cruising Request triggered ..\n");
        TriggerEvent("StopRADSCruising");
    }
    if (CM(IsPauseCmdFromFicm)() && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_37_AVPARKING)) {
        MFF_LOG_INFO("[MFF] =>RADS Pause Cruising Request triggered ..\n");
        TriggerEvent("PauseRADSCruising");
    }
    if (CM(IsResumeCmdFromFicm)() &&
            (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_38_AVPARK_PAUSING))) {
        MFF_LOG_INFO("[MFF] =>RADS Continue Cruising Request triggered ..\n");
        TriggerEvent("ContinueRADSCruising");
    }
    MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,
        "[MFF] => Received SysMFucMode: PilotFucChoose:%d,PilotFucReq:%d,NOAQukSwSts:%d,NOASw:%d,EndToEndPilotSw:%d,"
        "ReservedParkingStsRequest([3]:%X,[4]:%X,[5]:%X,[0]:%d,[1]:%d,[2]:%u,[6]:%d, [7]:%d), LaneChngCnfmSw:%d,SpdSet:%d,AvtSts:%d,"
        "Pilotchoose_Sw:%d,ResPilotReq([0]:%d,[1]:%d,[2]:%d,[3]:%d),"
        "current_odometry:%f,"
        "standstill_wait normal:%d ,force:%d",
        data->PilotFucChoose, data->PilotFucReq, data->NOAQukSwSts, data->NOASw, data->EndToEndPilotSw,
        data->ReservedParkingStsRequest[3],data->ReservedParkingStsRequest[4],data->ReservedParkingStsRequest[5],
        data->ReservedParkingStsRequest[0],data->ReservedParkingStsRequest[1],data->ReservedParkingStsRequest[2],
        data->ReservedParkingStsRequest[6], data->ReservedParkingStsRequest[7],
        data->LaneChngCnfmSw, data->SpdSet, data->AvtSts,
        data->Pilotchoose_Sw, data->ReservedPilotStsRequest[0], data->ReservedPilotStsRequest[1],
        data->ReservedPilotStsRequest[2], data->ReservedPilotStsRequest[3],
        MREG_VAL_GET(pose_info).current_odometry,
        (int)MREG_VAL_GET(in_standstill_wait), (int)MREG_VAL_GET(in_force_stop_standstill_wait));
    // set mff APA state according to L-SysM state

    if (CM(IsAPARequestedFromFicm)() &&
        (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
        MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE))) {
        MFF_LOG_INFO("[MFF] => RequestAPASearchingIn triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingIn);
        if(MREG_VAL_GET(mff_ct_flag)){
            MFF_LOG_INFO("IM_Filter_CT, TrytoEnterAPA.");
            SendImFilterInfo("TrytoEnterAPA");
        }
    }
    // if ((CM(IsGearReverseApplied)() && CM(IsAPARequestedForWLC)()) &&
    //     MREG_VALMEM_GET(apa_report, ai_parking_state) ==
    //         static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)) {
    //     MFF_LOG_INFO("[MFF] => RequestManualWLC triggered ..\n");
    //     TriggerEvent(MFF_MCORE::EVT_RequestManualWLC);
    // }

    // slientparking use same event   todo!!!
    if (CM(IsInParkingScanning)() || CM(IsInParkingConfirming)()){
        MFF_LOG_INFO("[MFF] => SilentToSearchingin triggered ..\n");
        TriggerEvent("SilentToSearchingin");
    }

    if (CM(IsAPARequestedFromFicm)()){
        if(CM(IsInSilentParking)() ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)){
            SendAPAInMsg();
        }
    }

    if (CM(IsResumeCmdFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>RequestAPAParkingResume triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingResume);
    }



    if (CM(IsAPAParkinFromFicm)()) {
        if(!CM(IsApaParkingInCanBeActivated)()){
            MFF_LOG_ERROR("[MFF] =>RequestAPAParkingIn REQ, but  ApaParkingInCan not BeActivated\n");
        }else{
            MFF_LOG_INFO("[MFF] =>RequestAPAParkingIn triggered ..\n");
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingIn);
        }
    }
    if(CM(IsRPAParkinFromAPP)() && MREG_VALMEM_GET(apa_report, ai_parking_state) ==
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_44_CONFIRMING_MOBILE)){
        MFF_LOG_INFO("[MFF] =>IsRPAParkinFromAPP triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingInFromApp);
    }

    if(CM(IsRPAResumeParkinFromAPP)()){
        MFF_LOG_INFO("[MFF] =>IsRPAParkingResumeFromApp triggered ..\n");
        if(CM(IsApaModeApaIn)() || CM(IsApaModeAvpIn)()){
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
        }
        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingResumeFromApp);
    }

    if(CM(IsRPAResumeParkoutFromAPP)()){
        MFF_LOG_INFO("[MFF] =>IsRPAParkingResumeFromApp triggered ..\n");
        if(CM(IsApaModeRpaOut)()){
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingResumeFromApp);
            MFF_LOG_INFO("[MFF] =>RPAout IsRPAParkingResumeFromApp triggered ..\n");
        }
    }



    if (CM(IsAPAParkOutFromFicm)()) {
        bool check = false;
        const auto info = MREG_VAL_GET(cp_apa_planning_info);
        switch(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5]){
            case 0x7://left
                if((info.available_park_out_direction & 0xC2) != 0){
                    check = true;
                }
                break;
            case 0x8://right
                if((info.available_park_out_direction & 0x304) != 0){
                    check = true;
                }
                break;
            case 0x29://back left
                if(MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x800) != 0){
                    check = true;
                }
                break;
            case 0x30://back right
                if(MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x1000) != 0){
                    check = true;
                }
                break;
            case 0x1E://forward
                if((info.available_park_out_direction & 0x1) != 0){
                    check = true;
                }
                break;
            case 0x18://rear left
                if((info.available_park_out_direction & 0x10) != 0){
                    check = true;
                }
                break;
            case 0x19://rear right
                if((info.available_park_out_direction & 0x20) != 0){
                    check = true;
                }
                break;
            default:
                break;
        }
        if(true == check){
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingOut);
            MFF_LOG_INFO("[MFF] =>RequestAPAParkingOut triggered ..\n");
        }else{
            TriggerEvent("ExitSearchingOutFromICM");
            MFF_LOG_INFO("[MFF] =>ExitSearchingOutFromICM triggered ..because of dir is not content from ICM\n");
        }
    }
    //RPA OUT
    if (CM(IsRPAParkOutFromApp)()) {
        MFF_LOG_INFO("[MFF] =>EVT_RequestAPAParkingOutFromApp triggered ..\n");
        SetBits(4, MREG_VAL_GET(apaout_slot_type), MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
        switch(MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[5]){
            case 0x7://Left
                    SetBits(5, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                    SetBits(6, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            break;
            case 0x8://Right
                    SetBits(5, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                    SetBits(6, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            break;
            case 0x1E://Forward
                    SetBits(5, 3, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                    SetBits(6, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            break;
            case 0x29://back left
            case 0x34:
                    SetBits(5, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                    SetBits(6, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            break;
            case 0x30://back right
            case 0x33:
                    SetBits(5, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                    SetBits(6, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
            break;
            default:
            break;
        }

        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingOutFromApp);
    }

     if (CM(IsAPAOutRequestedFromFicm)() || CM(IsAPAOutRequestedFromFicmInColdMode)()) {
        MFF_LOG_INFO("[MFF] =>RequestAPASearchingOut triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingOut);
        if(!CM(IsAPAOutRequestedFromFicmInColdMode)() && (CM(IsInSilentParking)() ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE))){
            SendAPAOutMsg();
        }
    }

    //RPA out
    if (CM(IsRPAOutRequestedFromApp)() || CM(IsRPAOutRequestedFromAppInColdMode)()) {
        MFF_LOG_INFO("[MFF] =>EVT_RequestAPASearchingOutFromApp triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingOutFromApp);
        if(!CM(IsRPAOutRequestedFromAppInColdMode)() && (CM(IsInSilentParking)() ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE))){
            SendRPAOutMsg();
        }
    }


    if (CM(IsFastAPAFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>FastWLCParkingIn triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_EnterFastWLCParkingIn);
        TriggerEvent(MFF_MCORE::EVT_ActiveFastWLCParkingIn);
    }

    if (CM(IsPauseCmdFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>RequestAPAParkingPaused triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingPaused);
    }

//RPA pause from app
    if (CM(IsRPAPauseFromAPP)()) {
        MFF_LOG_INFO("[MFF] =>RequestAPAParkingPausedFromApp triggered ..\n");
        if(CM(IsApaModeApaIn)() || CM(IsApaModeAvpIn)()){
            MREG_VALMEM_SET(parking_report, apa_mode, ApaMode::RPA_IN);
        }
        TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingPausedFromApp);
    }

    if (CM(IsEPARequestFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>RequestEPAIn triggered ..\n");
        TriggerEvent("RequestEPA");
        if(CM(IsInSilentState)() ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY)){
            SendEPAMsg();
        }
    }

    if (CM(IsPauseCmdFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>RequestEPAPaused triggered ..\n");
        TriggerEvent("RequestEPAPaused");
    }

    if (CM(IsResumeCmdFromFicm)()) {
        MFF_LOG_INFO("[MFF] =>RequestEPAResume triggered ..\n");
        TriggerEvent("RequestEPAResume");
    }

    if (CM(IsEPAQuitFromOtherFunction)()) {
        MFF_LOG_INFO("[MFF] =>RequestEPAStopFromOtherFunction triggered ..\n");
        TriggerEvent("RequestEPAStopFromConfirming");
    }

    if (CM(IsAPAOutExitFromOtherFunction)()) {
        MFF_LOG_INFO("[MFF] =>IsAPAOutExitFromOtherFunction triggered ..\n");
        TriggerEvent("APAOutExitFromOtherFunction");
    }

    if (CM(IsAPAInExitFromOtherFunction)()) {
        MFF_LOG_INFO("[MFF] =>IsAPAInExitFromOtherFunction triggered ..\n");
        TriggerEvent("IsAPAInExitFromOtherFunction");
    }

    if (CM(IsNSPExitFromOtherFunction)()) {
        MFF_LOG_INFO("[MFF] =>IsNSPExitFromOtherFunction triggered ..\n");
        TriggerEvent("IsNSPExitFromOtherFunction");
    }

    if (CM(IsRadsExitFromOtherFunction)()) {
        MFF_LOG_INFO("[MFF] =>IsRadsExitFromOtherFunction triggered ..\n");
        TriggerEvent("IsRadsExitFromOtherFunction");
    }
    if ( MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_STANDBY)) {
        if(CM(IsEPARequestLeft)()){
            MFF_LOG_INFO("[MFF] =>RequestEPALeft...\n");
            MREG_VALMEM_SET(epa_info,epa_to_right,false);
            ProcessIMEPAInfo(MREG_VAL_GET(epa_line_info_cache));
        }
        if(CM(IsEPARequestRight)()){
            MFF_LOG_INFO("[MFF] =>RequestEPARight...\n");
            MREG_VALMEM_SET(epa_info,epa_to_right,true);
            ProcessIMEPAInfo(MREG_VAL_GET(epa_line_info_cache));
        }
        if(CM(IsEPAActiveRequestFromFicm)()){
            MFF_LOG_INFO("[MFF] =>RequestEPAActiveIn triggered ..\n");
            TriggerEvent("RequestEPAActive");
        }
    }

    if (CM(IsRPAQuitFromAPP)()) {
        MFF_LOG_INFO("[MFF] =>RequestAPAStopFromApp triggered ..\n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAStopFromApp);
    } else if ((CM(IsInParkingStandby)() || CM(IsInParkingOff)()) &&
               (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING) ||
               MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_12_SUMMONING))){
        MFF_LOG_INFO("[MFF] =>RequestAPAStopFromApp triggered .. because of receiving off/standby in \n");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAStopFromApp);
    }

    if (CM(IsStraightInOutPauseFromAPP)()) {
        if (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            CM(IsInSilentParking)()) {
            MFF_LOG_INFO("[MFF] => EnterStraightInOutFromApp triggered ..\n");
            TriggerEvent(MFF_MCORE::EVT_EnterStraightInOutFromApp);
        } else if (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                   static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_8_LINE_MOVE_PAUSING) &&
                   !CM(IsCurrentInAPAParkingActive)()) {
            MFF_LOG_INFO("[MFF] => StartStraightInOutFromApp triggered ..\n");
            MREG_VALMEM_SET(parking_report, rpa_type, MFF_MCORE::RpaType::VERTICAL_RPA);
            TriggerEvent(MFF_MCORE::EVT_StartStraightInOutFromApp);
        } else {
            MFF_LOG_INFO("[MFF] => RequestAPAParkingPausedFromApp triggered ..\n");
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingPausedFromApp);
        }
    }

    if (CM(IsStraightInOutMoveForwardFromAPP)()) {
        MREG_VALMEM_SET(parking_report, rpa_type, MFF_MCORE::RpaType::VERTICAL_RPA);
        MREG_VAL_SET(chosen_parking_out_direction,
            (uint32_t)maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_OUT);
        // MFF_LOG_INFO("[MFF] => MoveForwardFromApp triggered ..\n");
        // TriggerEvent(MFF_MCORE::EVT_MoveForwardFromApp);
        // 上跳沿检测，用于暂停时障碍物二次确认
        if((MREG_VAL_GET(previous_request_from_lsysm).PrkingFucReq == 4 &&
            MREG_VAL_GET(previous_request_from_lsysm).APKCtlMode == 3 &&
            MREG_VAL_GET(previous_request_from_lsysm).PrkingFucChoose == 7 &&
            MREG_VAL_GET(previous_request_from_lsysm).APKdircnReq == 0)){
            TriggerEvent(MFF_MCORE::EVT_ResumeStraightInOutFromApp);
            MFF_LOG_INFO("[MFF] => ResumeStraightInOut forward triggered ..\n");
            // TriggerEvent(MFF_MCORE::EVT_MoveForwardFromApp);
        }
    }

    if (CM(IsStraightInOutMoveBackwardFromAPP)()) {
        MREG_VALMEM_SET(parking_report, rpa_type, MFF_MCORE::RpaType::VERTICAL_RPA);
        MREG_VAL_SET(chosen_parking_out_direction,
            (uint32_t)maf_system_manager::ParkingDirectionType::PERPENDICULAR_REAR_OUT);
        // MFF_LOG_INFO("[MFF] => MoveBackwardFromApp triggered ..\n");
        // TriggerEvent(MFF_MCORE::EVT_MoveBackwardFromApp);
        // 上跳沿检测，用于暂停时障碍物二次确认
        if((MREG_VAL_GET(previous_request_from_lsysm).PrkingFucReq == 4 &&
            MREG_VAL_GET(previous_request_from_lsysm).APKCtlMode == 3 &&
            MREG_VAL_GET(previous_request_from_lsysm).PrkingFucChoose == 7 &&
            MREG_VAL_GET(previous_request_from_lsysm).APKdircnReq == 0)){
            TriggerEvent(MFF_MCORE::EVT_ResumeStraightInOutFromApp);
            MFF_LOG_INFO("[MFF] => ResumeStraightInOut backward triggered ..\n");
            // TriggerEvent(MFF_MCORE::EVT_MoveBackwardFromApp);
        }
    }

    if(CM(IsNSPPauseFromFicm)()){
        MFF_LOG_INFO("[MFF] => EVT_RequestNSPPaused triggered ..\n");
        TriggerEvent("EVT_RequestNSPPaused");
    }

    if(CM(IsNSPResumeFromFicm)()){
        MFF_LOG_INFO("[MFF] => EVT_RequestNSPResume triggered ..\n");
        TriggerEvent("EVT_RequestNSPResume");
    }

    if(CM(IsNSPRequestFromFicm)()){
        MFF_LOG_INFO("[MFF] => EVT_RequestNSP triggered ..\n");
        if(CM(IsNSPStandbyCanBeActivated)()){
            TriggerEvent("EVT_RequestNSP");
        }else if(CM(IsInSilentParking)() ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_45_PARKING_STANDBY) ||
            MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_1_PARKING_DISABLE)){
                           SendNSPMsg();
            }
    }

    if(CM(IsNSPActiveReqFromFicm)()){
        MFF_LOG_INFO("[MFF] => EVT_RequestNSPActive triggered ..\n");
        TriggerEvent("EVT_RequestNSPActive");
    }

//快捷泊车related
    if(CM(IsLiteAVPReqTriggerred)()){
        TriggerEvent("EVT_ActiveLiteAVP");
        MFF_LOG_INFO("[AVP]:ActiveLiteAVP triggerred!!");
    }
    
    uint8_t styleReceived = MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[3] & 0x07 ;
         /*
            Mapping:
            0 NA
            1 Safe                      0: AGGRESIVE
            2 Steady                    1: NORMAL
            3 Radical                   2: CONSERVATIVE
            4 self-Define
         */
        switch (styleReceived)
        {
        case  1:
            MREG_VAL_SET(converted_driving_style,2);
            break;
        case 0:
        case 2:
            MREG_VAL_SET(converted_driving_style,1);
            break;
        case 3:
            MREG_VAL_SET(converted_driving_style,0);
            break;
        default:
            break;
        }


    //lpnp
    if (CM(IsLPNPAPAParkinFromFicm)()){
        if(CM(IsCurrentInMappingActiveState)()){
            TriggerEvent("RequestAPAParkingInFromStandby");
            MFF_LOG_INFO("[MFF] =>RequestAPAParkingIn triggered in MappingActive..\n")
        }
    }

    if (CM(IsCurrentInAPAStandby)() && CM(IsCurrentInRADSStandby)() && CM(IsInSilentParking)() && CM(IsLPNPMappingCmd)()) {
        // start mapping
        MFF_LOG_INFO("[MFF] =>RequestMapping triggered ..\n")
        TriggerEvent(MFF_MCORE::EVT_RequestStartUserMapping);
    }else if ((CM(IsCurrentInAPAStandby)() && CM(IsCurrentInRADSStandby)() && CM(IsInSilentParking)()) &&
               (CM(IsLPNPCruisingActiveCmdFromSCU)() || CM(IsLPNPCruisingActiveCmd)())
                ) {
        //修复因拨杆进apa后，退出功能时lpnp_parking_warning文言未清零，导致之后进功能误发文言的异常
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
        if(CM(IsCarInParkingSpace)()){
            TriggerEvent("RequestCruisingInWaiting");
            MFF_LOG_INFO("[MFF] => Request Parkingout CruisingIn triggered ..\n");
        }
        // else if(CM(IsCurrentNearbyTargetParkingslots)() && !CM(IsInExtremeDriveState)() /*&& !CM(IsAirSuspensionAdjusting)()*/){
        //     TriggerEvent("RequestAPAParkingInFromStandbyNearbyTargetParkingslots");
        //     MFF_LOG_INFO("[MFF] => RequestCruising with slots triggered ..\n");
        // }
        else{
            MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,MREG_VALMEM_GET(apa_report, ai_parking_warning));
            TriggerEvent(MFF_MCORE::EVT_RequestCruising);
            MFF_LOG_INFO("[MFF] => RequestCruising without slots triggered ..\n");
            if(CM(IsCurrentInLPNPStandby)()){
                SendImFilterInfo("CannotEnterLPNPCruising");
            }
        }
    }

    if(CM(IsLPNPMappingCmd)() && MREG_VALMEM_GET(mff_config, lpnp_enable) && CM(IsLPNPSwitchOn)()){
        if(!CM(IsUnderGround)()){
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0], 0xC);
            MFF_LOG_INFO("MFF => LPNP:0xC, Not underground!");
        }else if(CM(IsCurrentInLPNPStandby)() && CM(IsCurrentInAPAStandby)()){
            LpnpMappingCmdWarning();
        }
    }
    if((CM(IsLPNPCruisingActiveCmdFromSCU)() || CM(IsLPNPCruisingActiveCmd)()) && 
        MREG_VALMEM_GET(mff_config, lpnp_enable) && CM(IsLPNPSwitchOn)() && CM(IsCurrentInLPNPStandby)()&& CM(IsCurrentInAPAStandby)()){
        LpnpCruisingCmdWarning();
    }

    if(CM(IsLPNPCruisingActiveCmd)()){
        if(CM(IsCurrentInLPNPCrusingParkingNearby)()){
        TriggerEvent(MFF_MCORE::EVT_RequestParkingDestination);
        MFF_LOG_INFO("[MFF] => RequestCruisingResume and cancel Autosearching triggered ..\n")
        }
        if(CM(IsCurrentInAPAParkingPaused)()){
            TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingResume);
            MFF_LOG_INFO("[MFF] => RequestCruising and RequestLPNPParkingResume triggered ..\n");
        }
    }

    if(CM(IsLPNPCruisingQuitCmdFromSCU)()){
        MFF_LOG_INFO("[MFF] =>RequestCruisingStop triggered From SCU..\n");
        TriggerEvent("CruisingStop");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAStop);
    }

    if(CM(IsParkingQuitCmdFromFicm)()){
        MFF_LOG_INFO("[MFF] =>Parking Exit Request triggered ..\n");
        TriggerEvent("ExitParking");
        TriggerEvent(MFF_MCORE::EVT_RequestAPAStop);
        if((MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING)) ||
           (MREG_VALMEM_GET(apa_report, ai_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM))){
                            MFF_LOG_INFO("APA Quit in state scanning or confirming.");
                            MREG_VALMEM_SET(apa_report, from_confirming_exit, true);
        }
        if(CM(IsCurrentInMappingActiveState)() && CM(IsCurrentInMaunalMapping)()){
            TriggerEvent(MFF_MCORE::EVT_RequestCancelMapping);
            MFF_LOG_INFO("[MFF] => Quit Mapping triggered ..\n");
        }
        if(CM(IsCurrentInLPNPActiveState)()){
            MFF_LOG_INFO("[MFF] =>RequestCruisingStop triggered ..\n");
            TriggerEvent("CruisingStop");
        }
        if((MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_96_DIY_Scaning)) ||
           (MREG_VALMEM_GET(apa_report, ai_parking_state) == static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_97_DIY_Confirming))){
                MFF_LOG_INFO("DIY APA Quit in state scanning or confirming.");
                MREG_VALMEM_SET(apa_report, ai_parking_state,static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_54_LVP_PREACTIVE));
        }
    }else if(CM(IsLPNPAutoSearchingCmd)()){
        if(!CM(IsCurrentNearbyTargetParkingslotsForAutoSearching)()){
            TriggerEvent(MFF_MCORE::EVT_RequestParkingNearby);
            MFF_LOG_INFO("[MFF] => RequestCruising autosearching triggered ..\n");
        }
        if(CM(IsCurrentInLPNPCrusingParkingNearby)() &&
          (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING))){
            TriggerEvent(MFF_MCORE::EVT_ContinueCruisingParkingNearby);
            MFF_LOG_INFO("[MFF] => Request continue scanning slots triggered ..\n");
        }
    }else if(CM(IsLPNPCruisingCmdFromParkingNearby)()){
        TriggerEvent(MFF_MCORE::EVT_RequestParkingDestination);
        MFF_LOG_INFO("[MFF] => RequestCruising from autosearching triggered ..\n");
    }else if(CM(IsCurrentInLPNPCrusingParkingNearby)()){
        if(CM(IsAPAParkinFromFicmInParkingNearby)() || CM(IsAPAParkinFromFicmInParkingNearbyWithVoice)()){
            TriggerEvent("RequestAPAParkingInFromStandby");
            MFF_LOG_INFO("[MFF] =>RequestAPAParkingIn triggered in ParkingNearby..\n")
        }
    }
    if(CM(IsMappingQuitFromFicm)()){
        TriggerEvent("MappingQuit");
        MFF_LOG_INFO("[MFF] => IsMappingQuitFromFicm triggered ..\n");
    }

    {
        uint32_t pma_status = (data->ReservedParkingStsRequest[1]) & 0xf;
        bool check = ((pma_status == 2) || (pma_status == 5) || (pma_status == 6));
        if (!check) {
            MREG_VAL_GET(PMA_error_start_time_ns) = NOW_NS;
        }
    }
}

void ProcessHighFrequencyPDU(const std::shared_ptr<TMAS::msf_hmi::HighFreqCanPdu>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    const auto& config = CFG_GET(pilot);
    if (data->DrvrStrgDlvrdToqV ||
        std::fabs(data->DrvrStrgDlvrdToq) < config.min_steering_intervene_torque) {
        MREG_VAL_SET(steering_intervene_start_timestamp, NOW_NS);
    }
    // beyond 1.2nm, keep 200ms, means driver in loop
    // if (NOW_NS - MREG_VAL_GET(steering_intervene_start_timestamp) >
    //     static_cast<uint64_t>(config.min_steering_intervene_debounce_time_sec * SEC_TO_NS)) {
    //     TriggerEvent("HandsOnBySteeringIntervene");
    //     MFF_LOG_INFO("HandsOnBySteeringIntervene.NOW_NS(%lu)-steering_start_ns(%lu).", NOW_NS,
    //                  MREG_VAL_GET(steering_intervene_start_timestamp));
    // }

    MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal) = data;
    MREG_VAL_GET(HMI)->set_vehicle_speed_kph(data->ClstrDspdVehSpd);
    MREG_VAL_GET(HMI)->set_steering_wheel_angle_gradient(data->StrgWhlAngGrd);
    MREG_VAL_GET(HMI)->set_steering_wheel_angle(data->StrgWhlAng);
    MREG_VAL_GET(HMI)->set_driver_hand_torque(std::fabs(data->DrvrStrgDlvrdToq));
    MREG_VAL_GET(HMI)->set_is_driver_hand_torque_valid(data->DrvrStrgDlvrdToqV == 0x0);
    MREG_VAL_GET(HMI)->set_brake_pedal_driver_applied_pressure(data->BrkPdlDrvrAppdPrs);
    MREG_VAL_GET(HMI)->set_is_brake_pedal_driver_applied_pressure_valid(data->BrkPdlDrvrAppdPrsV ==
                                                                        0x0);
    MREG_VAL_GET(HMI)->set_is_brake_pedal_applied(data->BrkPdlAppd);
    MREG_VAL_GET(HMI)->set_brake_pedal_applied_valid(data->BrkPdlAppdV);
    MREG_VAL_GET(HMI)->set_is_abs_active(data->ABSA);
    MREG_VAL_GET(HMI)->set_is_tcs_active(data->TCSA);
    MREG_VAL_GET(HMI)->set_is_vse_sys_active(data->VSESysA);
    MREG_VAL_GET(HMI)->set_vse_sts(data->VSESts);
    MREG_VAL_GET(HMI)->set_acceleration_actual_position(data->EPTAccelActuPos);
    MREG_VAL_GET(HMI)->set_is_acceleration_actual_position_valid(data->EPTAccelActuPosV == 0x0);
    MREG_VAL_GET(HMI)->set_is_hazard_warning_lights_on(data->VehHzrdMdSts == 0x1);
    MREG_VAL_GET(HMI)->set_gear_pos(data->TrShftLvrPos);
    MREG_VAL_GET(HMI)->set_is_gear_pos_valid(data->TrShftLvrPosV == 0x0);
    MFF_LOG_DEBUG("%s is called!!!\n TrShftLvrPosV is %d, TrShftLvrPos is %d, DrvrSbltAtcV is:%d, DrvrSbltAtc:%d", __FUNCTION__,
                 data->TrShftLvrPosV, data->TrShftLvrPos, data->DrvrSbltAtcV, data->DrvrSbltAtc);

    // if (data->EPS_010ms_Group00_Reserve03 == 2 ){
    //     MFF_LOG_INFO("eps_human_machine open!!!!");
    //     MREG_VAL_SET(eps_human_machine_close_timestamp_ms, NOW_MS);
    // }
    // else{
    //     MREG_VAL_SET(eps_human_machine_open_timestamp_ms, NOW_MS);
    // }
    // MFF_LOG_DEBUG("EPS_010ms_Group00_Reserve03 is %d, eps_human_machine_close_timestamp_ms is:%f,"
    //                " eps_human_machine_open_timestamp_ms:%f ",
    //              data->EPS_010ms_Group00_Reserve03, MREG_VAL_GET(eps_human_machine_close_timestamp_ms),
    //              MREG_VAL_GET(eps_human_machine_open_timestamp_ms));

    // last_eps_status = data->EPS_010ms_Group00_Reserve03;
	if ((MREG_VAL_GET(overspeedFlag) & 0x01) == 0x01 &&
        (data->ClstrDspdVehSpd - MREG_VAL_GET(target_speed_last) >
         config.over_speed.max_speed_difference_limit)) {
        if (MREG_VAL_GET(overspeed_level_1_timestamp_us) == 0) {
            MREG_VAL_SET(overspeed_level_1_timestamp_us, NOW_US);
            MFF_LOG_DEBUG(
                "[OverSpeed], overspeed!!!current_speed:%d, set_speed:%d, currenttime:%lu.",
                data->ClstrDspdVehSpd, MREG_VAL_GET(target_speed_last),
                MREG_VAL_GET(overspeed_level_1_timestamp_us));
        }
        if (NOW_US > MREG_VAL_GET(overspeed_level_1_timestamp_us) +
                         config.over_speed.max_speed_difference_time_limit * SEC_TO_US) {
            MREG_VAL_GET(overspeedFlag) |= 0x2;
            MFF_LOG_DEBUG("[OverSpeed], overspeed!!! over 5s.Flag:%d.",
                          MREG_VAL_GET(overspeedFlag));
        }
    } else {
        MREG_VAL_SET(overspeed_level_1_timestamp_us, 0);
        MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 1);
        MFF_LOG_DEBUG(
            "[OverSpeed], notoverspeed!!!current_speed:%d, set_speed:%d, currenttime:%lu.",
            data->ClstrDspdVehSpd, MREG_VAL_GET(target_speed_last),
            MREG_VAL_GET(overspeed_level_1_timestamp_us));
    }
    if ((MREG_VAL_GET(overspeedFlag) & 0x01) == 0x01 &&
        (data->ClstrDspdVehSpd - MREG_VAL_GET(target_speed_last) >
         config.over_speed.max_speed_difference_limit_condition_2) &&
         (MREG_VAL_GET(chassis_report_widget)->GetAcclerationOnWheel() >
         config.over_speed.max_accleration_limit_condition_2)) {
        if (MREG_VAL_GET(overspeed_level_2_timestamp_us) == 0) {
            MREG_VAL_SET(overspeed_level_2_timestamp_us, NOW_US);
            MFF_LOG_DEBUG(
                "[OverSpeed], overspeed_condition_2!!!current_speed:%d, set_speed:%d, "
                "currenttime:%lu.",
                data->ClstrDspdVehSpd, MREG_VAL_GET(target_speed_last),
                MREG_VAL_GET(overspeed_level_1_timestamp_us));
        }
        if (NOW_US >
            MREG_VAL_GET(overspeed_level_2_timestamp_us) +
                config.over_speed.max_speed_difference_time_limit_condition_2 * SEC_TO_US) {
            MREG_VAL_GET(overspeedFlag) |= 0x16;
            MFF_LOG_DEBUG("[OverSpeed], overspeed_condition_2!!! over 10s.Flag:%d.",
                          MREG_VAL_GET(overspeedFlag));
        }
    } else {
        MREG_VAL_SET(overspeed_level_2_timestamp_us, 0);
        MREG_VAL_GET(overspeedFlag) &= ~(uint8_t(1) << 4);
        MFF_LOG_DEBUG(
            "[OverSpeed], notoverspeed_condition_2!!!current_speed:%d, set_speed:%d, "
            "currenttime:%lu.",
            data->ClstrDspdVehSpd, MREG_VAL_GET(target_speed_last),
            MREG_VAL_GET(overspeed_level_2_timestamp_us));
    }

}

void ProcessIMNodesStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MFF_FOR_START (auto& node : data->nodes_status) {
        MFF_LOG_DEBUG("ProcessIMNodesStatus Received nodes status for module(%d, status: %d).", node.node_type,
                     node.status);
        auto node_type = static_cast<node_status::NodeType>(node.node_type);
        auto node_status = static_cast<node_status::Status>(node.status);
        auto& node_report = MREG_VAL_GET(im_all_nodes_report)[node_type];
        node_report.status = node_status;
        node_report.detail_status = static_cast<node_status::DetailStatus>(node.detail_status);
        node_report.task_type = static_cast<node_status::TaskType>(node.task_type);
        node_report.report_timestamp_ns = NOW_NS;
        if (node_status != node_status::Status::STOP &&
            node_status != node_status::Status::STOPPING &&
            node_status != node_status::Status::RUNNING_ERROR &&
            node_status != node_status::Status::PENDING) {
            node_report.last_normal_timestamp_ns = node_report.report_timestamp_ns;
            if (node_status != node_status::Status::RUNNING_WARNING) {
                node_report.warning_started_timestamp_ns = 0;
            } else if (node_report.warning_started_timestamp_ns == 0) {
                node_report.warning_started_timestamp_ns = node_report.last_normal_timestamp_ns;
            }
        }
        MFF_FOR_END
    }
}

void CheckMPAInitStatus(const std::shared_ptr<maf_framework_status::NodesStatus> &data){
    static bool init_result = false;
    if (nullptr == data) {
        MFF_LOG_ERROR("%s, data is nullptr", __FUNCTION__);
        return;
    }
    MFF_FOR_START (auto& node : data->nodes_status) {
        if (node.node_type ==
            static_cast<uint16_t>(node_status::NodeType::MODULE_VISION_PERCEPTION)) {
            if (node.detail_status == 0x0804 || node.detail_status == 0x0805) {
                MREG_VAL_GET(mpa_init_error) = true;
            } else {
                MREG_VAL_GET(mpa_init_error) = false;
            }
            MFF_LOG_DEBUG("%s, MODULE_VISION_PERCEPTION detail_status is %d", __FUNCTION__,
                          node.detail_status);
        }
        MFF_FOR_END
    }
    bool init_check = MREG_VAL_GET(mpa_init_error);
    if (init_result != init_check) {
        init_result = init_check;
        if (!init_result) {
            MFF_LOG_WARN("%s check turns false: %d.", __FUNCTION__, MREG_VAL_GET(mpa_init_error));
        } else {
            MFF_LOG_INFO("%s check turns TRUE: %d.", __FUNCTION__, MREG_VAL_GET(mpa_init_error));
        }
    }
}

void CheckFTPNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    static int nan_counter{0};
    static int ftp_ego_error_counter = 0;
    static uint16_t last_ftp_status{2};
    uint8_t image_weak_status = false;
    uint8_t image_strong_status = false;
    MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved1_Fct = 0;
    MFF_FOR_START (const auto& node : data->nodes_status) {
        if (node.node_type ==
            static_cast<uint16_t>(node_status::NodeType::MODULE_FUSION_PERCEPTION)) {
            if (node.status == static_cast<uint16_t>(node_status::Status::RUNNING_WARNING) &&
                (node.message == "model output nan")) {
                nan_counter++;
            } else {
                nan_counter = 0;
            }
            if (nan_counter >= 3) {
                MFF_LOG_ERROR("FTP report %d times NaN!", nan_counter);
                TriggerEvent(MFF_MCORE::EVT_NanOverTimes);
                MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved1_Fct = 1;
            }
            if (node.status == static_cast<uint16_t>(node_status::Status::RUNNING_ERROR) &&
                node.detail_status == 0xB916) {
                if(++ftp_ego_error_counter > 2){
                    MREG_VAL_SET(ftp_egopose_error, true);
                    MREG_VALMEM_SET(MFF_RTE_DiagnosticStatus_Internal, fusion_status, 1);
                    SendDiagnosticData();
                    ftp_ego_error_counter = ftp_ego_error_counter >1000 ? 3 : ftp_ego_error_counter;
                    MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToLdp.CAL_Reserved1_Fct = 1;
                }
            } else {
                MREG_VAL_SET(ftp_egopose_error, false);
                MREG_VALMEM_SET(MFF_RTE_DiagnosticStatus_Internal, fusion_status, 0);
                ftp_ego_error_counter = 0;
            }
            // Only trigger one time for CFDI
            if (node.status != last_ftp_status &&
                node.status == static_cast<uint16_t>(node_status::Status::RUNNING_ERROR)) {
                if (node.detail_status >= 0xB901 && node.detail_status <= 0xB904) {
                    SetInfoForCFDI("SystemFailure", 33);
                } else if (node.detail_status >= 0xB905 && node.detail_status <= 0xB908) {
                    SetInfoForCFDI("SystemFailure", 34);
                } else if (node.detail_status >= 0xB909 && node.detail_status <= 0xB912) {
                    SetInfoForCFDI("SystemFailure", 35);
                } else if (node.detail_status >= 0xB913 && node.detail_status <= 0xB914) {
                    SetInfoForCFDI("SystemFailure", 36);
                } else if (node.detail_status == 0xB915) {
                    SetInfoForCFDI("SystemFailure", 37);
                } else if (node.detail_status == 0xB916) {
                    SetInfoForCFDI("SystemFailure", 38);
                } else {
                    SetInfoForCFDI("SystemFailure", 32);
                }
            }
            last_ftp_status = node.status;
        }
        if(node.detail_status == 0xB970){
            image_weak_status = true;
            MFF_LOG_INFO("B970 detail_status:%d", image_weak_status);
        }
        if(node.detail_status == 0xB971){
            image_strong_status = true;
            MFF_LOG_INFO("B971 detail_status:%d", image_strong_status);
        }
        MFF_FOR_END
    }
    MREG_VAL_GET(image_failsafe_weak_status) = image_weak_status;
    MREG_VAL_GET(image_failsafe_strong_status) = image_strong_status;
}

void ProcessICMRequest(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg>& data) {
    static bool last_gear_is_r = false;
    static bool gear_changed_to_r = false;
    static double gear_change_to_r_startime_ms = NOW_MS;
    static uint8_t lock_slot_cmd = 0;

    const auto surnd_view = data->surnd_view_cam_ctrl_by_lvds;

    if (!last_gear_is_r && CM(IsGearReverseApplied)()) {
        gear_changed_to_r = true;
    }
    if (!CM(IsGearReverseApplied)()) {
        gear_change_to_r_startime_ms = NOW_MS;
    }
    if ((NOW_MS - gear_change_to_r_startime_ms) > 3000.0) {
        if (gear_changed_to_r && surnd_view.HDAVMCamr_F_LVDSReq == 0 &&
            surnd_view.HDAVMCamr_R_LVDSReq == 0 && surnd_view.HDAVMCamr_LH_LVDSReq == 0 &&
            surnd_view.HDAVMCamr_RH_LVDSReq == 0) {
            SetInfoForCFDI("ICMWarning", 1);
        }
        gear_changed_to_r = false;
    }
    last_gear_is_r = static_cast<bool>(CM(IsGearReverseApplied)());
     if(CM(IsFollowCpSwitchON)() && 
    data->drving_assistance_to_mff.follow_object_id == MREG_VAL_GET(follow_object).ID && MREG_VAL_GET(follow_object).ID != 0){
        MFF_LOG_INFO("[FollowCP] FollowCP Active Request,ID is %ld",data->drving_assistance_to_mff.follow_object_id);

        if((MFF_MCORE::IsStateCpStandby(MREG_VAL_GET(current_state)) ||
            MFF_MCORE::IsStateHnpStandby(MREG_VAL_GET(current_state)) ||
            MFF_MCORE::IsStateUnpStandby(MREG_VAL_GET(current_state))
            ) &&
           CM(IsOdFollowable)()){
            TriggerEvent("FollowCPActive");
            SetBits(1, 0x1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]));
            MFF_LOG_INFO("TRIGGER FollowCPActive ");
        } else if (CM(IsOdFollowable)() && CM(IsCurrentInPilotActiveState)()) {
            TriggerEvent("CPToFollowCP");
        } else if(!MREG_VAL_GET(FollowCPReport).is_gostraight && (MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr) != 0x11 && MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr) != 0x13 &&
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr) != 0x14)){
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x12);
            MFF_LOG_INFO("[FollowCP] FollowCP send msg 0x12");
        } else if(MREG_VALMEM_GET(start_stop_reminder_report, distance_to_stop_line) - MREG_VAL_GET(follow_object).Position.x_f < 4){
                MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr, 0x12);
                MFF_LOG_INFO("[FollowCP] FollowCP send msg 0x14");
        }
    }
    /*
    //add for lock_slot logic
    if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.reserved_struct_type.ReservedSubElement_u8 == 0x2 &&
            lock_slot_cmd != 0x2){
        SendRequestToParkingFusion(ParkFusionReqType::CLEAR_LOCK_SLOT);
    }else if(MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.reserved_struct_type.ReservedSubElement_u8 == 0x1 &&
        lock_slot_cmd != 0x1){
        SendRequestToParkingFusion(ParkFusionReqType::RECOVER_LOCK_SLOT);
    }
    lock_slot_cmd = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->park_veneer_assist.reserved_struct_type.ReservedSubElement_u8;
    */
}

void CleanLaneChangeMissed(){
    MREG_VAL_SET(is_latest_lane_change_point_downgrade, false);
    MREG_VAL_GET(ddld_hnp_lane_change_missed_inhibit_flag) = false;
    MREG_VAL_GET(ddld_unp_lane_change_missed_inhibit_flag) = false;
}

void ProcessSOAInput(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (CM(IsSDRouteSourceFromHmi)()) {
    MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[2] = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.reserved_switch2;
    // first check if there is an active navigation route
    const auto& soa_route_data = data->navisdmap_route;
    //070 P12L M1 DM1
    auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    if(vehicle_variant_config.CE_14 == 0x14){
        
        MFF_LOG_DEBUG("ProcessSOAInput [FrontWiper] FrontWiperMdSts is %d",data->wiper_wash_service.front_wiper_mode_sts);
    }
    auto& routes = MREG_VAL_GET(all_routes);
    auto& sdmap_limits = MREG_VAL_GET(sdmap_speed_limits);
    auto& sdmap_camera_limits = MREG_VAL_GET(sdmap_camera_speed_limits);
    if (!soa_route_data.empty() && routes.find(data->route_id) == routes.end()) {
        MREG_VAL_SET(last_get_route_time_ms, 0);
        MREG_VAL_SET(get_route_retry_times, 0);
        uint32_t route_id = data->route_id;
        // todo: below json is utterly unnecessary, and needs to make a change with SOA lib
        std::string raw_route{""};
        JsonReader reader(soa_route_data, JsonLib::kYYJson);
        // what we received from SOA interface
        // {"route" : "(BASE64 string from ICM)", "seq" : 2102503296}
        reader.Get("route", raw_route);

        // 1: Matching; 2: Routing; 11: ESR
        uint16_t mode{1};
        // if (MREG_VAL_GET(ddld_switch_on)) mode = 11;
        if (!raw_route.empty()) {
            MFF_LOG_INFO("Received a valid route string from navigation (id: %u, mode: %u)...",
                         route_id, mode);
            routes[route_id].send_count = 0;
            routes[route_id].mode = mode;

            JsonDoc doc{JsonLib::kYYJson};
            JsonObj request_route{doc};
            ignore_unused(request_route.Set("seq", route_id)
                              .Set("need_hd_coord", false)
                              .Set("route_data", raw_route.c_str()));

            if(CM(IsUNPSwitchOn)() && CM(IsHNPSwitchOn)()){

            }else if(CM(IsUNPSwitchOn)()){
                request_route.Set("np_mode", "UNP");
            }else if(CM(IsHNPSwitchOn)()){
                request_route.Set("np_mode", "HNP");
            }

            JsonObj route_to_mpp{doc};
            ignore_unused(route_to_mpp.Set("mode", mode).Set("request_route", request_route));
            routes[route_id].route_to_mpp = route_to_mpp.Dump();
            MFF_LOG_INFO("%s, route id %d, route_to_mpp is %s", __FUNCTION__, route_id, routes[route_id].route_to_mpp.c_str());
            MFF_MCORE::SendNavigationRoute(route_id);

            sdmap_limits.clear();
            sdmap_camera_limits.clear();
            CleanLaneChangeMissed();
        }
    } else if (soa_route_data.empty() && data->route_id > 0 &&
               routes.find(data->route_id) == routes.end()) {
        const auto& config = CFG_GET(pilot.odd);
        if (MREG_VAL_GET(get_route_retry_times) <= config.hnp_get_navi_retry_times &&
            MREG_VAL_GET(current_timestamp_ms) - MREG_VAL_GET(last_get_route_time_ms) >
                config.hnp_get_navi_retry_interval_sec * 1000) {
            MREG_VAL_SET(last_get_route_time_ms, MREG_VAL_GET(current_timestamp_ms));
            MREG_VAL_GET(get_route_retry_times) = MREG_VAL_GET(get_route_retry_times) + 1;
            SendSOARequest("GetNaviRoute");
        }
    } else if (data->route_id > 0 && data->route_id != MREG_VAL_GET(active_route_id)) {
        MFF_LOG_INFO("Received repeated route_id(%u).", data->route_id);
        MFF_MCORE::SendNavigationRoute(data->route_id);
        sdmap_limits.clear();
        sdmap_camera_limits.clear();
        CleanLaneChangeMissed();
    }

    const auto& navi = data->navi_to_mff;
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    // get speed limit from sdmap
    auto& last_boardsign_start_position = MREG_VAL_GET(last_boardsign_start_position);
    auto& last_sdmap_boardsign_limit = MREG_VAL_GET(last_sdmap_boardsign_limit);
    if (navi.navi_status == 0x1) {
        ClearOldSDLimits();
        std::string sd_limit_log{};
        // vector增加上限，防止拥堵时限速信息被无限制push
        if (sdmap_limits.size() <
            static_cast<size_t>(CFG_GET( pilot.sdmap_speed_limit_vector_size))) {
            // get speed limit from board sign
            MFF_FOR_START (const auto& sign : navi.warn_board_sign) {
                // if sign type is not MaxSpeedLimit, or no specified speed limit, then skip it
                if (sign.BoardSignType != 0x0A || sign.LimitSpeed == 0 || sign.LimitSpeed == 0xFF)
                    continue;
                double pos_start = cur_odo + sign.DistToBoardSign;
                SpeedLimitInfo limit{};
                limit.speed_limit = sign.LimitSpeed;
                limit.start_position = pos_start;
                sdmap_limits.push_back(limit);
                sd_limit_log += " [sign_limit: " + std::to_string((int)limit.speed_limit) +
                                ", start: " + std::to_string(sign.DistToBoardSign) +
                                ", Latitude: " + std::to_string(sign.Location.Latitude) +
                                ", Longitude: " + std::to_string(sign.Location.Longitude) + "]";
                MFF_FOR_END
            }
            // get speed limit from enforcement camera
            const auto& spd_lmt_cam = navi.spd_lmt_ele_eye;
            if (spd_lmt_cam.SpeedValue > 0 && spd_lmt_cam.SpeedValue != 0xFF) {
                double pos_start = cur_odo + spd_lmt_cam.Dist;
                SpeedLimitInfo limit{};
                limit.speed_limit = spd_lmt_cam.SpeedValue;
                limit.start_position = pos_start;
                sdmap_camera_limits.push_back(limit);
                // sdmap_limits.push_back(limit);
                sd_limit_log += " [eye_limit: " + std::to_string((int)limit.speed_limit) +
                                ", start: " + std::to_string(spd_lmt_cam.Dist) + "]";
            }

            /*屏蔽区间限速

            // get speed limit from interval enforcement camera (0xFF is the invalid value)
            const auto& interval_cam = navi.interval_camera;
            if (interval_cam.SpeedValue > 0 && interval_cam.SpeedValue != 0xFF) {
                double pos_start = cur_odo + interval_cam.dist;
                SpeedLimitInfo limit{};
                limit.speed_limit = interval_cam.SpeedValue;
                limit.start_position = pos_start;
                sdmap_limits.push_back(limit);
                sd_limit_log += " [camera_limit: " + std::to_string((int)limit.speed_limit)
                             + ", start: " + std::to_string(interval_cam.dist) + "]";
            }
            */
            if (!sd_limit_log.empty()){
                MFF_LOG_INFO("Cur_odo: %f. SDmap speed limits:%s", cur_odo, sd_limit_log.c_str());
            }
            std::sort(sdmap_limits.begin(), sdmap_limits.end(),
                      [](const SpeedLimitInfo& a, const SpeedLimitInfo& b) {
                          return a.start_position < b.start_position;
                      });
            std::sort(sdmap_camera_limits.begin(), sdmap_camera_limits.end(),
                      [](const SpeedLimitInfo& a, const SpeedLimitInfo& b) {
                          return a.start_position < b.start_position;
                      });
        }
        if (MREG_VALMEM_GET(hdmap_landmark_navi_report, is_in_ramp) || MREG_VALMEM_GET(ddld_landmark_navi_report, is_in_ramp)) {
            // 匝道内不使用sdmap限速信息，同时清空sd限速，出匝道后再接收
            sdmap_limits.clear();
            sdmap_camera_limits.clear();
            last_boardsign_start_position = 0;
            last_sdmap_boardsign_limit = 0;
            MFF_LOG_INFO("Entering ramp, clear sdmap limits!");
        }
    } else {
        sdmap_limits.clear();
        sdmap_camera_limits.clear();
    }
    // send navigation event to Planning
    SendNavigationEvent(data);
    
    if(data->tra_light_info.traffic_light.Navigationdirection == 0){
        MREG_VALMEM_SET(start_stop_reminder_report, navi_direction, 0x3);
        MREG_VALMEM_SET(start_msg_info, get_current_direction_from_navi, false);
    }else{
        MREG_VALMEM_SET(start_stop_reminder_report, navi_direction, data->tra_light_info.traffic_light.Navigationdirection);
        MREG_VALMEM_SET(start_msg_info, navi_direction, data->tra_light_info.traffic_light.Navigationdirection);
        MREG_VALMEM_SET(start_msg_info, get_current_direction_from_navi, true);
    }

    MREG_VAL_SET(current_road_class, static_cast<MFF_MCORE::RoadClass>(navi.cur_road_info.RoadClass));
    MREG_VAL_SET(L_current_road_form, navi.cur_road_info.RoadForm);
    if (navi.cur_road_info.RoadForm != 0xFF || navi.cur_road_info.RoadType != 0xFF) {
        MREG_VAL_SET(road_type, navi.cur_road_info.RoadType);
        // MREG_VAL_SET(road_class, navi.cur_road_info.RoadClass);
        MREG_VAL_SET(road_form, navi.cur_road_info.RoadForm);
    }

    if (navi.cur_road_info.RoadClass != 0xFF) {
        MFF_LOG_DEBUG("[DDLDUNP SetSpeed] road_class is %d.",navi.cur_road_info.RoadClass);
        MREG_VAL_SET(road_class, navi.cur_road_info.RoadClass);
    }

    static double last_construction_site_position = 0.0;

    // assuming navigation reports construction site 2km beforehand, add 1km buffer
    if (navi.cnstrctn_crd.CnstrctnRmnd_ == 0x02 && !MREG_VAL_GET(close_to_construction_site)) {
        MREG_VAL_SET(close_to_construction_site, true);
        last_construction_site_position = cur_odo;
        MFF_LOG_INFO("Construction site reported at %f.", cur_odo);
    } else if (navi.cnstrctn_crd.CnstrctnRmnd_ != 0x02 &&
               MREG_VAL_GET(close_to_construction_site) &&
               cur_odo - last_construction_site_position > 3000.0) {
        MREG_VAL_SET(close_to_construction_site, false);
        last_construction_site_position = 0.0;
    }

    if (navi.toll_station_info.TollStationDist > 0 &&
        navi.toll_station_info.TollStationDist < 1200.0 && !MREG_VAL_GET(close_to_toll_station)) {
        MREG_VAL_SET(close_to_toll_station, true);
        MFF_LOG_INFO("Toll station reported at %f.", cur_odo);
    } else if (MREG_VAL_GET(close_to_toll_station)) {
        MREG_VAL_SET(close_to_toll_station, false);
    }

    if (navi.tunnrl_remind > 0 && !MREG_VAL_GET(close_to_tunnel)) {
        MFF_LOG_INFO("Tunnel(%d) reported at %f.", navi.tunnrl_remind, cur_odo);
        MREG_VAL_SET(close_to_tunnel, true);
    } else if (MREG_VAL_GET(close_to_tunnel)) {
        MREG_VAL_SET(close_to_tunnel, false);
    }
    if ((MREG_VAL_GET(L_navigation_status) == 0x01) && (navi.navi_status != 0x01) && CM(IsSDRouteSourceFromHmi)()) {
        MFF_LOG_INFO("Navigation turns off, clear navigation route!");
        //MFF_MCORE::ClearNavigationRoute();
        if(navi.navi_status == 0x02 || navi.navi_status == 0x0){
            MFF_LOG_INFO("Navigation rerouting! navi_status:%d.", navi.navi_status);
            TriggerEvent("NaviRerouting");
        }

        CleanLaneChangeMissed();
    }

    static uint64_t navigation_off_count_timestamp_ms = 0;
    if (navi.navi_status == 0) {
        // if (navigation_off_count < 3) {
        //     navigation_off_count++;
        // }
    } else {
        navigation_off_count_timestamp_ms = MREG_VAL_GET(current_timestamp_ms);
    }
    MREG_VAL_SET(L_navigation_status_off, (MREG_VAL_GET(current_timestamp_ms) >= navigation_off_count_timestamp_ms + CFG_GET( pilot.sdmap_navigation_off_timeout_sec) * SEC_TO_MS) ? true : false);
    MFF_LOG_DEBUG("current navi_status is %d navigation_off_count_timestamp_ms:%ld. L_navigation_status_off:%d.", (uint8_t)navi.navi_status, navigation_off_count_timestamp_ms, MREG_VAL_GET(L_navigation_status_off));

    MREG_VAL_GET(L_navigation_status) = navi.navi_status;
    MFF_LOG_DEBUG("##########################ProcessSOAInput current navi_status is %d", (uint8_t)navi.navi_status);

    const auto sign_board_offset = CFG_GET(slif.sign_board_start_offset_m);
    const auto camera_start_offset_m = CFG_GET(slif.camera_start_offset_m);
    // handle speed limit from navigation
    // just in case navigation reports multiple types of speed limits in one message
    // we need to rule out the farer ones (10m is the threshold), same logic below
    SpeedLimitInfo found_limit{};
    MFF_FOR_START (const auto& sign : navi.warn_board_sign) {
        // if sign type is not MaxSpeedLimit, or no specified speed limit, then skip it
        if (sign.BoardSignType != 0x0A || sign.LimitSpeed == 0 || sign.LimitSpeed == 0xFF) continue;
        MFF_LOG_DEBUG("Navigation reported speed limits sign board (%d-%d-%f).", sign.LimitSpeed,
                      sign.DistToBoardSign, cur_odo);
        // just in case navigation reports multiple speed limits in one request
        // in this case we use the max speed limit at the nearest point
        double pos_start = cur_odo + sign.DistToBoardSign;
        if (found_limit.speed_limit > 0 && (pos_start - found_limit.start_position > 10.0 ||
                                            (pos_start - found_limit.start_position > -10.0 &&
                                             sign.LimitSpeed <= found_limit.speed_limit))) {
            // In these cases, sign is suppressed:
            //  1. the new sign is farer than the previous one;
            //  2. the new sign is close to the previous one, but has a equal or smaller value;
            continue;
        } else {
            found_limit.speed_limit = sign.LimitSpeed;
            found_limit.start_position = pos_start;
            found_limit.start_offset = sign_board_offset;
            found_limit.end_position = pos_start + MFF_MCORE::CalculateSLIFDistance(sign.LimitSpeed);
        }
        MFF_FOR_END
    }

    // speed limit enforcement camera
    const auto& spd_lmt_cam = navi.spd_lmt_ele_eye;
    if (spd_lmt_cam.SpeedValue > 0 && spd_lmt_cam.SpeedValue != 0xFF) {
        MFF_LOG_DEBUG("Navigation reported speed limit enforcement camera (%d-%d-%f).",
                      spd_lmt_cam.SpeedValue, spd_lmt_cam.Dist, cur_odo);
        double pos_start = cur_odo + spd_lmt_cam.Dist;
        if (found_limit.speed_limit == 0 || pos_start < found_limit.start_position) {
            found_limit.speed_limit = spd_lmt_cam.SpeedValue;
            found_limit.start_position = pos_start;
            found_limit.start_offset = camera_start_offset_m;
            found_limit.end_position = pos_start + MFF_MCORE::CalculateSLIFDistance(spd_lmt_cam.SpeedValue);
        }
    }

    // interval speed limit enforcement camera (0xFF is the invalid value)
    // const auto& interval_cam = navi.interval_camera;
    // if (interval_cam.SpeedValue > 0 && interval_cam.SpeedValue != 0xFF) {
    //     MFF_LOG_DEBUG("Navigation reported interval speed limit(%d-%d-%f, s:%f-%f, e:%f-%f).",
    //                   interval_cam.SpeedValue, interval_cam.dist, cur_odo,
    //                   interval_cam.Location_start.Longitude, interval_cam.Location_start.Latitude,
    //                   interval_cam.Location_end.Longitude, interval_cam.Location_end.Latitude);
    //     double pos_start = cur_odo + interval_cam.dist;
    //     if (found_limit.speed_limit == 0 || pos_start < found_limit.start_position) {
    //         found_limit.speed_limit = interval_cam.SpeedValue;
    //         found_limit.start_position = pos_start;
    //         found_limit.start_offset = camera_start_offset_m;
    //         // prior to use the geo coordinates to calculate the end distance
    //         const auto& lon1 = interval_cam.Location_start.Longitude;
    //         const auto& lat1 = interval_cam.Location_start.Latitude;
    //         const auto& lon2 = interval_cam.Location_end.Longitude;
    //         const auto& lat2 = interval_cam.Location_end.Latitude;
    //         if (IsLocationValid(lon1, lat1) && IsLocationValid(lon2, lat2)) {
    //             // very rough distance calculate, as the road can be curly
    //             found_limit.end_position =
    //                 pos_start + CalculateWGS84Distance(lon1, lat1, lon2, lat2);
    //         } else {
    //             found_limit.end_position =
    //                 pos_start + MFF_MCORE::CalculateSLIFDistance(interval_cam.SpeedValue);
    //         }
    //     }
    // }

    if (found_limit.speed_limit > 0) {
        MFF_LOG_DEBUG("%s reported potential speed limit(%d-(%f-%f)-%f-%f).", __FUNCTION__,
                      found_limit.speed_limit, found_limit.start_position, found_limit.start_offset,
                      found_limit.end_position, cur_odo);
        auto& cur_limit = MREG_VAL_GET(speed_limits)[SpeedLimitSource::SD_MAP];
        found_limit.is_new =
            (cur_limit.speed_limit != found_limit.speed_limit ||
             std::fabs(cur_limit.start_position - found_limit.start_position) > 20.0);

        // Replace the old speed limit with the new one when:
        // 1. No valid speed limit in the map ( value = 0 or passed the end position already);
        // 2. It is a known speed limit (update the start and end position data) !found_limit.is_new
        // ||
        // 3. The new speed limit needs to accepted now
        if (cur_limit.speed_limit == 0 || cur_limit.end_position <= cur_odo ||
            (found_limit.is_new &&
             found_limit.start_position - found_limit.start_offset <= cur_odo &&
             found_limit.end_position > cur_odo)) {
            cur_limit = found_limit;
            MFF_LOG_DEBUG("Updated current navigation speed limit.");
        }
    }

    //删除地图
    static std::atomic<int> deleting_map_phase {0}; //1: processing 2:failed_processing 3: success 4: failed_finished
    static auto delete_map_request = [](std::vector<uint64_t> delete_map_list) {
        const static uint64_t timeout_ms = 1000;
        deleting_map_phase = 1;
        uint32_t cmd_id = SendDeleteRequestToMapProvider(
            maf_system_manager::SystemCmdTypeEnum:: MAP_PROVIDER_DELETE_PARKING_LOT,
            delete_map_list);

        MREG_VAL_GET(command_responses)[cmd_id].response_map[ModuleType::MAP_PROVIDER] = false;
        MREG_VAL_GET(command_responses)[cmd_id].send_timestamp_ns = NOW_NS;

        if (!CM(IsCommandExecutedOK)(cmd_id, timeout_ms) || (cmd_id == 0)) {
            MFF_LOG_ERROR("delete map failed.");
            deleting_map_phase = 2;
        }
        if(deleting_map_phase == 1){
            deleting_map_phase = 3;
            MFF_LOG_INFO("Delete map success.");
        }else if(deleting_map_phase == 2){
            deleting_map_phase = 4;
            MFF_LOG_INFO("Delete map failed.");
        }
    };
    static MSignal<void(std::vector<uint64_t>)> delete_command{delete_map_request, EventLoop::Policy::async};
    if(data ->mem_parking_to_mff.map_id_list.size() > 0){
        MFF_LOG_INFO("map_id_list size:%lu.", data ->mem_parking_to_mff.map_id_list.size());
        delete_command.emit(data -> mem_parking_to_mff.map_id_list);
        MREG_VAL_GET(delete_map_id_list) = data -> mem_parking_to_mff.map_id_list;
    }
    if(deleting_map_phase > 2){
        MFF_LOG_INFO("Finish Deleting map, phase:%d.", deleting_map_phase.load());
        if(deleting_map_phase == 3){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_delete_result = 1;

            //删除的地图ID等于当前匹配的地图ID
            std::vector<uint64_t> mapIdList(MREG_VAL_GET(delete_map_id_list));
            if(std::find(mapIdList.begin(), mapIdList.end(), MREG_VAL_GET(nearest_parking_lot).id) != mapIdList.end()){
                auto cmd_id = MFF_MCORE::SendParkingInitRequestToLocalization(
                    maf_system_manager::ModuleControlCmdEnum::PAUSE);
                MFF_LOG_INFO("%s,The current matching map has been deleted.", __FUNCTION__);

                // for parking lot map query
                const auto& config = MREG_VAL_GET(mff_config);
                auto& current_gnss_location = MREG_VAL_GET(lpnp_mapping_reference_point);

                std::vector<uint32_t> parking_lot_id_list{};
                // query all parking lot in 1km radius
                uint32_t seq = MFF_MCORE::SendRequestToMapProvider(
                    maf_system_manager::SystemCmdTypeEnum::MAP_PROVIDER_QUERY_PARKING_LOT,
                    current_gnss_location.position.position_global,
                    config.parking.parking_lot_query_distance_for_init,
                    maf_system_manager::ParkingLotTypeEnum::BOTH, 0, parking_lot_id_list);
                MREG_VAL_SET(lpnp_query_local_map_seq, seq);
                MFF_LOG_INFO("\t delete current map. query mapprovider. cmd_id: (%u)",
                            MREG_VAL_GET(lpnp_query_local_map_seq));

            }
        }
        if(deleting_map_phase == 4){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_delete_result = 2;
        }
        deleting_map_phase = 0;
    }
    MFF_LOG_DEBUG("deleting_map_phase:%d.", deleting_map_phase.load());

    if(!data -> valet_paring.reserved_string9.empty()){
        const auto selected_info = data -> valet_paring.reserved_string9;
        MFF_LOG_INFO("Get User selected id: %s.", selected_info.c_str());
        JsonReader reader(selected_info, JsonLib::kYYJson);
        if(reader.HasKey("ChooseParkSpcInfo.ParkSpcID") && !CM(IsCurrentInAPAParkingOut)()){
            uint16_t parking_space_id = 0;
            reader.Get<uint16_t>("ChooseParkSpcInfo.ParkSpcID", parking_space_id);
            if(parking_space_id == 0xFFFF){
                MREG_VAL_GET(lpnp_map_parking_space_code) = INT32_MAX;
                SendPNPRoutingRequest(INT32_MAX);
            }else{
                if (MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start)) {
                    MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start) = false;
                    MFF_LOG_INFO("Get User selected id: %s, but ignored.", selected_info.c_str());
                } else {
                    MREG_VAL_GET(lpnp_map_parking_space_code) = static_cast<uint32_t>(parking_space_id);
                    SendPNPRoutingRequest(MREG_VAL_GET(lpnp_map_parking_space_code));
                }
            }
            MREG_VALMEM_GET(lpnp_report, map_routing_response) = false;
        }else{
            MFF_LOG_INFO("Get invalid ParkSpcID or in stateapaparkingout.");
        }
    }

    MREG_VAL_GET(MFF_RTE_SOAInput_Internal) = data;

    auto& traffic_light_city_openlist = MREG_VAL_GET(traffic_light_city_openlist);
    auto addressname = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->navi_to_mff.local_address.AddressName;
    if(!MREG_VAL_GET(trafficlight_city_openflag)){
        if(!addressname.empty()){
        MFF_LOG_DEBUG("map addressname %s ",addressname.c_str());
        auto it = std::find(traffic_light_city_openlist.begin(),traffic_light_city_openlist.end(),addressname.c_str());
        if(it != traffic_light_city_openlist.end()){
            MREG_VAL_GET(TrafficLightCityCfgFlag) = 1;
        }  else {
            MREG_VAL_GET(TrafficLightCityCfgFlag) = 0;
        }
        }
    }
    if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.reserved_switch1 == 1){
        MREG_VAL_GET(startstop_reminder_switch) = true;
    }else if (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.reserved_switch1 == 2){
        MREG_VAL_GET(startstop_reminder_switch) = false;
    }
    MFF_LOG_DEBUG("receive reserved_switch1: %d,startstop_reminder switch %d",MREG_VAL_GET(MFF_RTE_SOAInput_Internal)-> park_veneer_assist.reserved_switch1,MREG_VAL_GET(startstop_reminder_switch));
    /*
    auto& unp_function_city_openlist = MREG_VAL_GET(unp_function_city_openlist);
    if(!MREG_VAL_GET(unp_function_city_openflag)){
        if(!addressname.empty()){
        MFF_LOG_DEBUG("map addressname %s ",addressname.c_str());
        auto it = std::find(unp_function_city_openlist.begin(),unp_function_city_openlist.end(),addressname.c_str());
        if(it != unp_function_city_openlist.end()){
            MREG_VAL_GET(UNPSDShadowFlag) = 1;
        }  else {
            MREG_VAL_GET(UNPSDShadowFlag) = 0;
        }
        }
    }
    */
    // if (MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_STANDBY)){
    //     if (CM(IsEPAActiveRequestFromFicm)() &&
    //         MREG_VALMEM_GET(epa_info, park_phase) == static_cast<uint8_t>(LEPAPhase::EPA_STANDBY)){
    //         MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = data-> park_veneer_assist.parking_adjust_req.FrontWheelHorizontallyDis;
    //         MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = data-> park_veneer_assist.parking_adjust_req.RearWheelHorizontallyDis;
    //         MFF_LOG_INFO("[MFF] =>RequestEPAActiveIn triggered ..\n");
    //         TriggerEvent("RequestEPAActive");
    //     }
    // }
    // MREG_VALMEM_GET(epa_info,pre_front_wheel_horizontally_dis) = data-> park_veneer_assist.parking_adjust_req.FrontWheelHorizontallyDis;
    // MREG_VALMEM_GET(epa_info,pre_rear_wheel_horizontally_dis) = data-> park_veneer_assist.parking_adjust_req.RearWheelHorizontallyDis;
    // MFF_LOG_INFO("@@@front_wheal:%d.rear_wheel:%d.",
    // data-> park_veneer_assist.parking_adjust_req.FrontWheelHorizontallyDis,
    // data-> park_veneer_assist.parking_adjust_req.RearWheelHorizontallyDis);
    // MFF_LOG_INFO("@@@recorded, front_wheal:%d.rear_wheel:%d.",
    //         MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis),
    //         MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis));

    //sentry mode related
    if(data->abnormality_service.abn_det_req == 1 ||
        data->abnormality_service.abn_det_req == 3 ||
        data->abnormality_service.abn_det_req == 4){
        MREG_VAL_GET(sentry_info_report).sentry_switch_flag = true;
    }else if(data->abnormality_service.abn_det_req == 2){
        MREG_VAL_GET(sentry_info_report).sentry_switch_flag = false;
    }
    //To be delete, temp hack sentry_switch_flag
    // MREG_VAL_GET(sentry_info_report).sentry_switch_flag =
    //         MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedParkingStsRequest[7];

    if(MREG_VAL_GET(sentry_mode_settings).distance_in_cm != data->abnormality_service.abn_det_threshold_set_req.DistanceIN ||
        MREG_VAL_GET(sentry_mode_settings).distance_out_cm != data->abnormality_service.abn_det_threshold_set_req.DistanceOut ||
        MREG_VAL_GET(sentry_mode_settings).near_static_cancel_time_sec != data->abnormality_service.abn_det_threshold_set_req.StaticTime ||
        MREG_VAL_GET(sentry_mode_settings).far_cancel_time_sec != data->abnormality_service.abn_det_threshold_set_req.EventTime){
            MFF_LOG_INFO("receive from SOA new sentry settings, DistanceIN:%u, DistanceOut:%u, StaticTime:%u, EventTime:%u.",
                data->abnormality_service.abn_det_threshold_set_req.DistanceIN, data->abnormality_service.abn_det_threshold_set_req.DistanceOut, data->abnormality_service.abn_det_threshold_set_req.StaticTime, data->abnormality_service.abn_det_threshold_set_req.EventTime);
            MREG_VAL_GET(sentry_mode_settings).distance_in_cm = data->abnormality_service.abn_det_threshold_set_req.DistanceIN;
            MREG_VAL_GET(sentry_mode_settings).distance_out_cm = data->abnormality_service.abn_det_threshold_set_req.DistanceOut;
            MREG_VAL_GET(sentry_mode_settings).near_static_cancel_time_sec = data->abnormality_service.abn_det_threshold_set_req.StaticTime;
            MREG_VAL_GET(sentry_mode_settings).far_cancel_time_sec = data->abnormality_service.abn_det_threshold_set_req.EventTime;
            MREG_VAL_SET(sentry_need_reset_flag, true);
        }

    MFF_LOG_DEBUG("receive from SOA new sentry settings, DistanceIN:%u, DistanceOut:%u, StaticTime:%u, EventTime:%u.",
                data->abnormality_service.abn_det_threshold_set_req.DistanceIN, data->abnormality_service.abn_det_threshold_set_req.DistanceOut, data->abnormality_service.abn_det_threshold_set_req.StaticTime, data->abnormality_service.abn_det_threshold_set_req.EventTime);
    MFF_LOG_DEBUG("current sentry settings: DistanceIN:%u, DistanceOut:%u, StaticTime:%u, EventTime:%u.",
       MREG_VAL_GET(sentry_mode_settings).distance_in_cm,   MREG_VAL_GET(sentry_mode_settings).distance_out_cm, MREG_VAL_GET(sentry_mode_settings).near_static_cancel_time_sec, MREG_VAL_GET(sentry_mode_settings).far_cancel_time_sec);

    MREG_VAL_GET(memparking_meb_switch_Info) = data->mem_parking_to_mff.meb_switch_info;
    if(data->mem_parking_to_mff.ReservedControl11.ReservedSubElement_u32_1 != 0 && CM(IsCurrentInAPASearchingin)() && 
           ((MREG_VAL_GET(summary_park_conf) & 0x1) == 0x1) ){
        MREG_VAL_GET(parking_style_param).parking_style = data->mem_parking_to_mff.ReservedControl11.ReservedSubElement_u32_1;
        MFF_LOG_INFO("recv icb parking style:%u", data->mem_parking_to_mff.ReservedControl11.ReservedSubElement_u32_1);
    }
    ProcessEyedistance(data -> navi_to_mff.traffic_camera);

    //ihc camera
    ProcessTrafficEyedistance(data -> navi_to_mff.traffic_camera, MREG_VAL_GET(ihc_camera_info), 0x7);

    // std::string test_str = "[{\"Favor\":1,\"MapID\":2,\"ParkSpcID\":8}]";
    JsonReader::ErrorCode error_code;
    // JsonReader reader_control(test_str, JsonLib::kYYJson);


    //收藏车位
    uint8_t favor = 0;
    uint32_t parkSpcId = 0;
    JsonReader reader_control(data->mem_parking_to_mff.reserved_control35, JsonLib::kYYJson);
    std::vector<JsonReader> parkingSpace_arr;
    reader_control.Get<std::vector<JsonReader>>("FavorSpc", parkingSpace_arr);

    if(!parkingSpace_arr.empty()){
        MFF_LOG_INFO("CollectParkingSpaces data: %s .", data->mem_parking_to_mff.reserved_control35.c_str());
        JsonReader reader_end = parkingSpace_arr.back();
        if (reader_end.HasKey("Favor") && reader_end.HasKey("ParkSpcID")) {
            reader_end.Get<uint32_t>("ParkSpcID", parkSpcId);
            reader_end.Get<uint8_t>("Favor",favor);
            if(favor == 2){
                parkSpcId = UINT32_MAX;
            }
            MREG_VALMEM_GET(lpnp_report, user_select_parkspc_id) = parkSpcId;
        }
    }

    static auto collect_parkingspaces_request = [](int32_t parking_slot_id) {
        const static uint64_t timeout_ms = 1000;
        uint32_t cmd_id = MFF_MCORE::SendRequestToOnlineMapping((uint8_t)maf_system_manager::SysLPNPMappingCommand::START_USER_MODE, 
                                    0,"",parking_slot_id,maf_system_manager::SysLPNPMappingTaskType::PARK_OUT);
        if (!CM(IsCommandExecutedOK)(cmd_id, timeout_ms) || (cmd_id == 0)) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.control_req = 0;
            MFF_LOG_ERROR("collect parking spaces failed.");
        }else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.control_req = 1;
            MFF_LOG_INFO("collect parking spaces success.");
            MREG_VALMEM_GET(lpnp_report, user_collect_parking_spaces) = true;
        }
    };
    static MSignal<void(int32_t)> collect_command{collect_parkingspaces_request,EventLoop::Policy::async};
    if(0 != favor && 0 != parkSpcId){
        collect_command.emit(parkSpcId);
    };

    //ICM请求同步地图列表信息
    static auto icm_request_mapinfo = [&](uint32_t param) {
        const static uint64_t timeout_ms = 1000;
        maf_mla_localization::MLALocalization reference_point = MREG_VAL_GET(lpnp_mapping_reference_point);
            std::vector<uint32_t> parking_lot_id_list{};
        uint32_t cmd_id = MFF_MCORE::SendRequestToMapProvider(
            maf_system_manager::SystemCmdTypeEnum::MAP_PROVIDER_QUERY_PARKING_LOT,
            MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global,
            UINT32_MAX,
            maf_system_manager::ParkingLotTypeEnum::BOTH, 0, parking_lot_id_list,0);
            MREG_VAL_SET(icm_mapinfo_seq, cmd_id);
        MREG_VAL_GET(command_responses)[cmd_id].response_map[ModuleType::MAP_PROVIDER] = false;
        MREG_VAL_GET(command_responses)[cmd_id].send_timestamp_ns = NOW_NS;
        if (!CM(IsCommandExecutedOK)(cmd_id, timeout_ms) || (cmd_id == 0)) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedControl22Resp = 2;
            MFF_LOG_ERROR("requet mapinfo failed.");
        }else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedControl22Resp = 1;
            MFF_LOG_ERROR("requet mapinfo success.");
        }
    };
    static MSignal<void(int32_t)> reqeust_mapinfo_command{icm_request_mapinfo,EventLoop::Policy::async};
    if(data ->mem_parking_to_mff.reservedcontrol22 == 0x1){
        MFF_LOG_INFO("ICM requests synchronization of map list information");
        reqeust_mapinfo_command.emit(0);
    }

    static bool incredible_chassis_flag = false;
    if(incredible_chassis_flag == false){
        SetActiveRearWheelSwitchToPlanning();
        incredible_chassis_flag = 1;
    }

    static auto pre_ReservedSwitch7Req = 0;
    static bool pre_rwssts = false;
    bool rwssts = (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.RWSSts & 1) != 0;
    if(((rwssts != pre_rwssts) || (pre_ReservedSwitch7Req  != MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req))){
        SetActiveRearWheelSwitchToPlanning();
    }

    pre_ReservedSwitch7Req = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch7Req;
    pre_rwssts = rwssts;

    static auto pre_ReservedSwitch9 = 0;
    if(pre_ReservedSwitch9 != MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9){
        SendETCSwitchToPlanning();
    }
    pre_ReservedSwitch9 = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9;

    static uint8_t time_distance_last = MREG_VAL_GET(cruise_time_distance) + 1;
    auto timeDistance = MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch10;
    uint8_t& cur_distance = MREG_VAL_GET(cruise_time_distance);
    static uint8_t number = 0;
    
    if(time_distance_last != timeDistance && timeDistance != 0 && 
        NOW_S - MREG_VALMEM_GET(lpnp_report,mff_main_start_timestamp_s) > MREG_VALMEM_GET(mff_config, timedistance.start_time_max)){
        if(number < 3){
            number ++ ;
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,0);
            // TriggerEvent("WriteTimeDistance");
            MFF_LOG_INFO("ICM send time distance clear.");
            TriggerEvent(MFF_MCORE::EVT_DisPressReleased);
        }else{
            TriggerEvent("HandsOnByCruiseButton");
            cur_distance = timeDistance - 1;
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI,
                        timeDistance);
            TriggerEvent("WriteTimeDistance");
            time_distance_last = timeDistance;
            MFF_LOG_INFO("ICM request time distance: %d", timeDistance);
            number = 0;
            TriggerEvent(MFF_MCORE::EVT_DisPressReleased);
        }
    }
    MFF_LOG_DEBUG("[timedistance]mff_main_start_timestamp_s: %f", MREG_VALMEM_GET(lpnp_report,mff_main_start_timestamp_s));

    static uint32_t last_trafficjam_sts = 0;
    if (navi.traffic_jam.TrafficJamStatus != 0x4 && last_trafficjam_sts == 0x4) {
        MREG_VAL_GET(last_trafficjam_sts_flag) = true;
        MFF_LOG_INFO("last_trafficjam_sts从4跳非4.");
    }
    last_trafficjam_sts = navi.traffic_jam.TrafficJamStatus;
}
}


void ProcessEyedistance(const TMAS::msf_define::TrafficCamera& soa_trafficcamera){
    MFF_LOG_DEBUG("raw_data: dist:%d, lat:%f, lot:%f. type:%d.",
                 soa_trafficcamera.dist, soa_trafficcamera.Location.Latitude, soa_trafficcamera.Location.Longitude, soa_trafficcamera.type);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    static std::vector<mff::ep33l::main::TrafficCameraInfo> traffic_camera_list;
    bool is_old_traffic_camera = false;
    std::string traffic_camera_log{};
    MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera) = false;
    MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera) = false;
    MFF_FOR_START(auto& traffic_camera_info :traffic_camera_list){
        traffic_camera_info.dist = traffic_camera_info.dist + (traffic_camera_info.start_position - cur_odo);
        traffic_camera_info.start_position = cur_odo;
        if(almost_zero(traffic_camera_info.Latitude - soa_trafficcamera.Location.Latitude) &&
           almost_zero(traffic_camera_info.Longitude - soa_trafficcamera.Location.Longitude) &&
           soa_trafficcamera.type == 0x4){
            is_old_traffic_camera = true;
            traffic_camera_info.dist = soa_trafficcamera.dist;
            traffic_camera_info.start_position = cur_odo;
        }
        MFF_FOR_END
    }
    if(!is_old_traffic_camera && (soa_trafficcamera.type == 0x4)){
        mff::ep33l::main::TrafficCameraInfo traffic_camera_info;
        traffic_camera_info.dist = static_cast<double>(soa_trafficcamera.dist);
        traffic_camera_info.Latitude = soa_trafficcamera.Location.Latitude;
        traffic_camera_info.Longitude = soa_trafficcamera.Location.Longitude;
        traffic_camera_info.start_position = cur_odo;
        traffic_camera_list.push_back(traffic_camera_info);
        MFF_LOG_INFO("0415_:Get new traffic camera info, dist: %f, lat:%f, lot:%f, start_position:%f",
                    traffic_camera_info.dist, traffic_camera_info.Latitude,
                    traffic_camera_info.Longitude, traffic_camera_info.start_position);
    }

    std::sort(traffic_camera_list.begin(), traffic_camera_list.end(),
              [](const mff::ep33l::main::TrafficCameraInfo& a, const mff::ep33l::main::TrafficCameraInfo& b) {
                return a.dist < b.dist;
              });

    MFF_FOR_START(auto item = traffic_camera_list.begin(); item != traffic_camera_list.end(); ++item){
        auto& traffic_camera_info = *item;
        traffic_camera_log += " [bus_traffic_limit: " + std::to_string(traffic_camera_info.dist ) +
                                ", start_position: " + std::to_string(traffic_camera_info.start_position) +
                                ", Latitude: " + std::to_string(traffic_camera_info.Latitude) +
                                ", Longitude: " + std::to_string(traffic_camera_info.Longitude) + "]";
        MFF_FOR_END
    }
    if (!traffic_camera_log.empty()){
        MFF_LOG_EVERY_N(INFO, 10, "0415_:Cur_odo: %f. traffic camera bus info:%s", cur_odo, traffic_camera_log.c_str());
    }

    // 找到 traffic_camera_list[index-1].dist >0
    // 移除 traffic_camera_list[index-1].dist < -200.0
    size_t index = 0;
    size_t remove_index = 0;
    bool to_be_removed = false;
    MFF_FOR_START (index = 0; index < traffic_camera_list.size(); ++index) {
        if ((traffic_camera_list[index].dist < -200.0)){
            remove_index = index;
            to_be_removed = true;
        }
        if (traffic_camera_list[index].dist > 0) break;
        MFF_FOR_END
    }
    if(traffic_camera_list.empty()){
        MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera) = false;
        MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera) = false;
    }else if(index == 0){
        // all camera is front
        MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera) = true;
        MREG_VALMEM_GET(bus_lane_camera_info, front_dist) = traffic_camera_list[index].dist;
    }else if((index == traffic_camera_list.size()) && (traffic_camera_list[index -1].dist < 0)){
        //all camera is rear
        MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera) = true;
        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist) = traffic_camera_list[index - 1].dist;
    }else if((index >= 1) && (index < traffic_camera_list.size())){
        MREG_VALMEM_GET(bus_lane_camera_info, rear_dist) = traffic_camera_list[index - 1].dist;
        MREG_VALMEM_GET(bus_lane_camera_info, front_dist) = traffic_camera_list[index].dist;
        MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera) = true;
        MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera) = true;
    }

    if (to_be_removed) {
        remove_index += 1;
        traffic_camera_list.erase(traffic_camera_list.begin(), traffic_camera_list.begin() + remove_index);
    }

    MFF_LOG_DEBUG("rear_camera_dist:%f. front:%f.get_front_camera:%d. get_rear_camera:%d. size:%lu.",
            MREG_VALMEM_GET(bus_lane_camera_info, rear_dist),
            MREG_VALMEM_GET(bus_lane_camera_info, front_dist),
            MREG_VALMEM_GET(bus_lane_camera_info, get_front_camera),
            MREG_VALMEM_GET(bus_lane_camera_info, get_rear_camera),
            traffic_camera_list.size());

}

void ProcessTrafficEyedistance(const TMAS::msf_define::TrafficCamera& soa_trafficcamera,
                               mff::ep33l::main::BusLaneCameraInfo& global_camera_info,
                               int32_t traffic_eye_type){
    MFF_LOG_DEBUG("raw_data: dist:%d, lat:%f, lot:%f. type:%d.",
                 soa_trafficcamera.dist, soa_trafficcamera.Location.Latitude, soa_trafficcamera.Location.Longitude, soa_trafficcamera.type);
    const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
    auto& traffic_camera_list = global_camera_info.traffic_camera_list;
    bool is_old_traffic_camera = false;
    std::string traffic_camera_log{};
    global_camera_info.get_front_camera = false;
    global_camera_info.get_rear_camera = false;
    MFF_FOR_START(auto& traffic_camera_info :traffic_camera_list){
        traffic_camera_info.dist = traffic_camera_info.dist + (traffic_camera_info.start_position - cur_odo);
        traffic_camera_info.start_position = cur_odo;
        if(almost_zero(traffic_camera_info.Latitude - soa_trafficcamera.Location.Latitude) &&
           almost_zero(traffic_camera_info.Longitude - soa_trafficcamera.Location.Longitude) &&
           soa_trafficcamera.type == traffic_eye_type){
            is_old_traffic_camera = true;
            traffic_camera_info.dist = soa_trafficcamera.dist;
            traffic_camera_info.start_position = cur_odo;
        }
        MFF_FOR_END
    }
    if(!is_old_traffic_camera && (soa_trafficcamera.type == traffic_eye_type)){
        mff::ep33l::main::TrafficCameraInfo traffic_camera_info;
        traffic_camera_info.dist = static_cast<double>(soa_trafficcamera.dist);
        traffic_camera_info.Latitude = soa_trafficcamera.Location.Latitude;
        traffic_camera_info.Longitude = soa_trafficcamera.Location.Longitude;
        traffic_camera_info.start_position = cur_odo;
        traffic_camera_list.push_back(traffic_camera_info);
        MFF_LOG_INFO("traffic_eye_type:%d. Get new traffic camera info, dist: %f, lat:%f, lot:%f, start_position:%f",
                    traffic_eye_type,
                    traffic_camera_info.dist, traffic_camera_info.Latitude,
                    traffic_camera_info.Longitude, traffic_camera_info.start_position);
    }

    std::sort(traffic_camera_list.begin(), traffic_camera_list.end(),
              [](const mff::ep33l::main::TrafficCameraInfo& a, const mff::ep33l::main::TrafficCameraInfo& b) {
                return a.dist < b.dist;
              });

    MFF_FOR_START(auto item = traffic_camera_list.begin(); item != traffic_camera_list.end(); ++item){
        auto& traffic_camera_info = *item;
        traffic_camera_log += " [traffic_limit: " + std::to_string(traffic_camera_info.dist ) +
                                ", start_position: " + std::to_string(traffic_camera_info.start_position) +
                                ", Latitude: " + std::to_string(traffic_camera_info.Latitude) +
                                ", Longitude: " + std::to_string(traffic_camera_info.Longitude) + "]";
        MFF_FOR_END
    }
    if (!traffic_camera_log.empty()){
        MFF_LOG_INFO("traffic_eye_type:%d, Cur_odo: %f. traffic camera bus info:%s",
                      traffic_eye_type, cur_odo, traffic_camera_log.c_str());
    }

    // 找到 traffic_camera_list[index-1].dist >0
    // 移除 traffic_camera_list[index-1].dist < -200.0
    size_t index = 0;
    size_t remove_index = 0;
    bool to_be_removed = false;
    MFF_FOR_START (index = 0; index < traffic_camera_list.size(); ++index) {
        if ((traffic_camera_list[index].dist < -200.0)){
            remove_index = index;
            to_be_removed = true;
        }
        if (traffic_camera_list[index].dist > 0) break;
        MFF_FOR_END
    }
    if(traffic_camera_list.empty()){
        global_camera_info.get_front_camera = false;
        global_camera_info.get_rear_camera = false;
    }else if(index == 0){
        // all camera is front
        global_camera_info.get_front_camera = true;
        global_camera_info.front_dist = traffic_camera_list[index].dist;
    }else if((index == traffic_camera_list.size()) && (traffic_camera_list[index -1].dist < 0)){
        //all camera is rear
        global_camera_info.get_rear_camera = true;
        global_camera_info.rear_dist = traffic_camera_list[index - 1].dist;
    }else if((index >= 1) && (index < traffic_camera_list.size())){
        global_camera_info.rear_dist = traffic_camera_list[index - 1].dist;
        global_camera_info.front_dist = traffic_camera_list[index].dist;
        global_camera_info.get_front_camera = true;
        global_camera_info.get_rear_camera = true;
    }

    if (to_be_removed) {
        remove_index += 1;
        traffic_camera_list.erase(traffic_camera_list.begin(), traffic_camera_list.begin() + remove_index);
    }

    MFF_LOG_DEBUG("traffic_eye_type:%d. rear_camera_dist:%f. front:%f.get_front_camera:%d. get_rear_camera:%d. size:%lu.",
            traffic_eye_type,
            global_camera_info.rear_dist,
            global_camera_info.front_dist,
            global_camera_info.get_front_camera,
            global_camera_info.get_rear_camera,
            traffic_camera_list.size());

}

void ProcessPersonlizedRegulaSpeed(const std::shared_ptr<TMAS::msf_hmi::RegulationSpeed> &data){
    MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal) = data;
    uint8_t fix = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed;
    uint8_t per = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per;
    uint8_t mode = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode;
    bool &personlized_active = MREG_VAL_GET(personlized_active);
    static uint8_t last_fix = 0;
    static uint8_t last_mode = 0;
    static uint8_t last_per = 0;
    if ((fix != last_fix || mode != last_mode || per != last_per)){
        personlized_active = true;
        MFF_LOG_INFO("MFF recv SOA send Regulation speed fix(%d),per(%d),mode(%d)", fix, per,
                      mode);
        TriggerEvent("WriteRegularSpeed");
        last_fix = fix;
        last_mode = mode;
        last_per = per;
    }
    // adjust the cruise speed in cpactive
    if ((CM(IsCurrentInHNPActiveState)() || CM(IsCurrentInUNPActiveState)()) && MREG_VAL_GET(regula_speed_status) && personlized_active){
        personlized_active = false;
        // const auto& cur_odo = MREG_VAL_GET(pose_info).current_odometry;
        auto& current_cruise_speed = MREG_VAL_GET(cruise_speed);
        auto current_cruise_time_distance = MREG_VAL_GET(cruise_time_distance);
        auto& last_map_speed = MFF_MCORE::IsStateHdmapHnpState(MREG_VAL_GET(current_state))
                                   ? MREG_VAL_GET(last_hdmap_map_speed)
                                   : MREG_VAL_GET(last_ddld_map_speed);
        const auto map_speed = GetSpeedLimit(MFF_MCORE::IsStateDdldHnpState(MREG_VAL_GET(current_state)),static_cast<bool>(CM(IsCurrentInHNPActiveState)()));
        uint8_t target_speed = map_speed.speed;
        if (target_speed == last_map_speed || target_speed == 0) return;

        last_map_speed = target_speed;
        // current_cruise_speed = -1;

        auto& highway_config = CFG_GET(pilot);
        // sanity check just in case
        if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(target_state)) || CM(IsCurrentInUNPActiveState)()){
            if(CM(IsCurrentDrivingOnHighway)()){
                target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
            }else{
                target_speed = clamp(target_speed, highway_config.unp.unp_min_cruise_speed_kph, highway_config.unp.unp_max_cruise_speed_kph);
            }
        }else if(MFF_MCORE::IsStateHnpActive(MREG_VAL_GET(target_state)) || CM(IsCurrentInHNPActiveState)()){
            target_speed = clamp(target_speed, highway_config.min_cruise_speed_kph, highway_config.max_cruise_speed_kph);
        }
        current_cruise_speed = target_speed;
        MFF_LOG_INFO("MFF recv Regulation speed(%d)",target_speed);
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI,
                        current_cruise_speed);
        SendCruiseSpeedAndTimeDistance(target_speed, current_cruise_time_distance);
    } else {
        MFF_LOG_DEBUG("regula HNP acive(%d),status(%d),personlized_active(%d)",
                     (bool)CM(IsCurrentInHNPActiveState)(), MREG_VAL_GET(regula_speed_status),
                     personlized_active);
    }

};

void ProcessHmiAppReportData(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("[%s] data ptr is null!", __FUNCTION__);
        return;
    }

    JsonReader reader(data->frame_id, JsonLib::kMJson);
    std::string cmd = reader.GetString("cmd");
    if (cmd == "hmi_sd_route_switch_request") {
        if (reader.HasKey("data.command")) {
            std::string command{};
            reader.Get<std::string>("data.command", command);
            if (command == "sd_route_source") {
                auto& sd_route_source = MREG_VAL_GET(sd_route_source);
                reader.Get<uint8_t>("data.param.value", sd_route_source);
                MFF_LOG_INFO(
                    "[%s] sd_route_source: %d.", __FUNCTION__, sd_route_source);
            }
        }
    }
}

void ProcessInternalNaviRoutingRequest(const
    std::shared_ptr<maf_framework_status::RoutingRequest>& data) {
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (data->json_path.empty()) return;

    // what we received from internal navigation App:
    // {
    //     "request_route" : { "route_data" : {...}, "seq" : 0},
    //     "mode" : 2
    // }
    JsonReader reader(data->json_path, JsonLib::kYYJson);;
    int route_id, mode;
    // what we received from SOA interface
    // {"route" : "(BASE64 string from ICM)", "seq" : 2102503296}
    reader.Get("request_route.seq", route_id, -1);
    // 1: Matching; 2: Routing
    reader.Get("mode", mode, 2);
    MFF_LOG_INFO("Received a route from internal navigation APP(%u-%u-%s).", route_id, mode,
                 data->json_path.c_str());
    if (route_id >= 0) {
        auto& routes = MREG_VAL_GET(all_routes);
        routes[route_id].send_count = 0;
        routes[route_id].mode = mode;
        routes[route_id].route_to_mpp = data->json_path;
        MFF_MCORE::SendNavigationRoute(route_id);
    }
}

void ProcessMapManagerResponse(
    const std::shared_ptr<maf_system_manager::SysMapManagerResponse>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (data->request_seq == 0 || data->route_response.empty()) {
        MFF_LOG_ERROR("Invalid response (%d - %s) was received from map provider",
                      data->request_seq, data->route_response.c_str());
        return;
    }
    uint32_t cmd_id = data->request_seq;
    auto& processing = MREG_VAL_GET(processing_routes);
    if (processing.find(cmd_id) == processing.end()) {
        MFF_LOG_ERROR("The responded seq(%d) from map provider is not recognized...", cmd_id);
        return;
    }
    uint32_t route_id = processing.at(cmd_id);
    processing.erase(cmd_id);
    auto& route = MREG_VAL_GET(all_routes)[route_id];
    // just in case the route was sent twice and the response for the first request was received
    // after the sencond request sent
    if (!route.response.empty() && route.response_code == 0) {
        MFF_LOG_WARN("A good response for the route (%u) was received already...", route_id);
        return;
    }
    route.response_processed = true;
    if (data->type == maf_system_manager::SysMapManagerResponse::JSON) {
        JsonReader reader(data->route_response, JsonLib::kYYJson);;
        reader.Get<uint16_t>("error_code", route.response_code, 0);
        reader.Get("response", route.response);
        if (route.response_code > 0) {
            std::string error_msg;
            reader.Get("error_message", error_msg);
            MFF_LOG_ERROR("Error (%u - %s) ocurred at map provider while processing route(%u - %s)",
                          route.response_code, error_msg.data(), route_id,
                          route.route_to_mpp.data());
        } else {
            MFF_LOG_INFO("Send response to SOA for route(%u).", route_id);
            MREG_VAL_GET(MFF_RTE_MFFToSOA_Internal).odd_service = route.response;
            SendSOANaviResponse();
            if (ENABLE(pilot, unp, double_confirm_in_intersection_turn_and_lane_change)) {
                MREG_VALMEM_SET(double_confirm, is_cancel_navi_lane_change_success, false);
                MREG_VALMEM_SET(double_confirm, is_change_to_off_route_lane_success, false);
            }
        }
        // mjson::Json esr_json;
        // reader.Get<mjson::Json>("response.esr", esr_json);
    }
}

void ProcessRecorderEvent(const std::shared_ptr<maf_recorder::EventV2>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    if (data->name == "imu_collision" || data->name == "airbag_collision") {
        MFF_LOG_WARN("Get High Piror Recorder, name is %s.", data->name.c_str());
        TriggerEvent(MFF_MCORE::EVT_CollisionHappened);
        MREG_VAL_SET(collision_happen, true);
    }
}
// 触发cfdi ICMWarning 2
void CheckCameraStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("%s, data is nullptr", __FUNCTION__);
        return;
    }

    uint16_t camera_bit_status = 0;
    uint16_t camera_fps_error = 0;
    MFF_FOR_START (const auto& node : data->nodes_status) {
        if (node.node_type ==
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_MID) ||
            node.node_type <
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FAR) ||
            node.node_type >
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FISHEYE)) {
            continue;
        }
        if (node.node_type ==
            static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FAR)) {
            GET_CAMERA_STATUS(0);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_WIDE)) {
            GET_CAMERA_STATUS(1);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FRONT)) {
            GET_CAMERA_STATUS(2);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_REAR)) {
            GET_CAMERA_STATUS(3);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_MID)) {
            GET_CAMERA_STATUS(4);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FRONT)) {
            GET_CAMERA_STATUS(5);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_REAR)) {
            GET_CAMERA_STATUS(6);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FISHEYE)) {
            GET_CAMERA_STATUS(7);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_FISHEYE)) {
            GET_CAMERA_STATUS(8);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FISHEYE)) {
            GET_CAMERA_STATUS(9);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FISHEYE)) {
            GET_CAMERA_STATUS(10);
        }
        MFF_FOR_END
    }
    // 11个相机未发生故障 && 五个相机帧率为0 && MPA模型加载失败--删除该场景
    // 开机时间 故障时间
    double wait_for_boot = CFG_GET( ipdreset.wait_for_boot);
    double wait_for_camera = CFG_GET( ipdreset.wait_for_camera);
    // 上电60s内，四个环视相机帧率为0且连续持续300次 30s
    static uint16_t fisheye_error = 0;
    static uint16_t fisheye_normal = 0;
    if ((camera_fps_error & 0x0780) == 0x0780) {
        fisheye_error++;
        fisheye_normal = 0;
    } else {
        fisheye_error = 0;
        fisheye_normal++;
    }
    if ((fisheye_error > (uint16_t)(wait_for_camera * 10) &&
         MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(timestamp_mffstart) < wait_for_boot &&
         MREG_VAL_GET(current_timestamp_s) > MREG_VAL_GET(timestamp_mffstart))) {
        SetInfoForCFDI("ICMWarning", 2);
        // 重启倒计时开始
        if (CFG_GET( ipdreset.reset_on)) {
            if (MREG_VAL_GET(timestamp_resetcfdi) < 1e-2) MREG_VAL_GET(timestamp_resetcfdi) = NOW_S;
        }
        fisheye_error = 0;
        MFF_LOG_WARN("%s, camera_bit_status is %d, camera_fps_error is %d\n", __FUNCTION__,
                     camera_bit_status, camera_fps_error);
    }
    if (camera_fps_error) {
        MFF_LOG_DEBUG("%s, camera_bit_status is %d, camera_fps_error is %d\n", __FUNCTION__,
                      camera_bit_status, camera_fps_error);
    }

    // // 上电60s内，相机帧率正常30s，写入flag为0
    // if (MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(timestamp_mffstart) < wait_for_boot &&
    //     MREG_VAL_GET(current_timestamp_s) > MREG_VAL_GET(timestamp_mffstart) &&
    //     fisheye_normal == (uint16_t)(wait_for_camera * 10)) {
    //     RewriteResetFlag(0);
    //     auto curr_flag = GetResetStatus();
    //     if (curr_flag != 0) {
    //         MFF_LOG_ERROR("%s, RewriteResetFlag error, current flag is %u", __FUNCTION__,
    //                       curr_flag);
    //     } else {
    //         MFF_LOG_INFO("%s, RewriteResetFlag normal, current flag is %u", __FUNCTION__,
    //                      curr_flag);
    //     }
    // }
}

void CheckCameraConnectionStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data){
    if (nullptr == data) {
        MFF_LOG_ERROR("%s, data is nullptr", __FUNCTION__);
        return;
    }
    static bool error_display_status = false;
    uint8_t camera_status_group0 = 0,
            camera_status_group1 = 0,
            camera_status_group2 = 0,
            camera_status_360 = 0;

    uint8_t camera_id = 0;

    static std::map<std::string,uint64_t> map_camera_timestamp;

    static bool camera_group0_flag = false,
            camera_group1_flag =false,
            camera_group2_flag =false,
            camera_360_flag =false;
            
    MFF_FOR_START (const auto& node : data->nodes_status) {
        if (node.node_type ==
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_MID) ||
            node.node_type <
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FAR)) {
            continue;
        }
        uint8_t detail_status = (uint8_t)(node.detail_status & 0x00ff);
        MFF_LOG_DEBUG("%s, camera status :%d,%d", __FUNCTION__,detail_status,node.detail_status);
        //group0
        if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FISHEYE)) {
            camera_status_group0 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_FRONT_FISHEYE:%d", __FUNCTION__,camera_status_group0);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_FISHEYE)) {
            camera_status_group0 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_REAR_FISHEYE:%d", __FUNCTION__,camera_status_group0);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FISHEYE)) {
            camera_status_group0 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_LEFT_FISHEYE:%d", __FUNCTION__,camera_status_group0);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FISHEYE)) {
            camera_status_group0 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_RIGHT_FISHEYE:%d", __FUNCTION__,camera_status_group0);
        }
        //group1
        if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_WIDE)) {
            camera_status_group1 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_FRONT_WIDE:%d", __FUNCTION__,camera_status_group1);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_REAR)) {
            camera_status_group1 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_LEFT_REAR:%d", __FUNCTION__,camera_status_group1);
        } 
        // else if (node.node_type ==
        //            static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_MID)) {
        //     camera_status += detail_status == 0x13 ? 1 : 0;
        //     camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID;
        //     MFF_LOG_INFO("%s, camera status :CAMERA_SOURCE_REAR_MID", __FUNCTION__);
        // } 
        else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_REAR)) {
            camera_status_group1 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_RIGHT_REAR:%d", __FUNCTION__,camera_status_group1);
        }
        //group2
        if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FAR)) {
            camera_status_group2 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_FRONT_FAR:%d", __FUNCTION__,camera_status_group2);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FRONT)) {
            camera_status_group2 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_LEFT_FRONT:%d", __FUNCTION__,camera_status_group2);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_MID)) {
            camera_status_group2 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_REAR_MID:%d", __FUNCTION__,camera_status_group2);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FRONT)) {
            camera_status_group2 += detail_status == 0x13 ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_RIGHT_FRONT:%d", __FUNCTION__,camera_status_group2);
        }
        // auto& camera_status = MREG_VAL_GET(camera_status)[camera_id];
        //360
        if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FISHEYE)) {
            camera_status_360 += detail_status == 0x1D ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_FRONT_FISHEYE:%d", __FUNCTION__,camera_status_360);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_FISHEYE)) {
            camera_status_360 += detail_status == 0x1D ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_REAR_FISHEYE:%d", __FUNCTION__,camera_status_360);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FISHEYE)) {
            camera_status_360 += detail_status == 0x1D ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_LEFT_FISHEYE:%d", __FUNCTION__,camera_status_360);
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FISHEYE)) {
            camera_status_360 += detail_status == 0x1D ? 1 : 0;
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE;
            MFF_LOG_DEBUG("%s, camera status :CAMERA_SOURCE_RIGHT_FISHEYE:%d", __FUNCTION__,camera_status_360);
        }
        MFF_FOR_END
    }
    //累积3S
    if(camera_status_group0 == 4 && !camera_group0_flag){
        map_camera_timestamp["group0"] = NOW_S;
        camera_group0_flag =true;
    }
    if(camera_status_group1 == 3 && !camera_group1_flag){
        map_camera_timestamp["group1"] = NOW_S;
        camera_group1_flag =true;
    }
    if(camera_status_group2 == 4 && !camera_group2_flag){
        map_camera_timestamp["group2"] = NOW_S;
        camera_group2_flag =true;
    }

    if(camera_status_360 == 4 && !camera_360_flag){
        map_camera_timestamp["360"] = NOW_S;
        camera_360_flag = true;
    }
    if(camera_status_360 != 4){
        auto& all_cameras = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).IM_360_display_error_0xb320;
        all_cameras.Display_software_error = 0;
        all_cameras.IM_360_Error_2 = 0;
    }

    auto& camera_node_status = MREG_VAL_GET(camera_status)[camera_id];

    if(camera_360_flag && NOW_S - map_camera_timestamp["360"] >= 3){
        //B320
        auto& all_cameras = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal).IM_360_display_error_0xb320;
        all_cameras.Display_software_error = 1;
        all_cameras.IM_360_Error_2 = 1;
        camera_360_flag =false;
        MFF_LOG_INFO("%s, camera 360 reset DID.", __FUNCTION__);
    }
    
    if((camera_group2_flag && NOW_S - map_camera_timestamp["group2"] >= 3) || 
    (camera_group1_flag && NOW_S - map_camera_timestamp["group1"] >= 3) ||
    (camera_group0_flag && NOW_S - map_camera_timestamp["group0"] >= 3) || error_display_status){
        camera_node_status.camera_bit_status |= 0x0040;
        SetDIDCameraError(0,camera_node_status.camera_bit_status);
        camera_group2_flag =false;
        camera_group1_flag =false;
        camera_group0_flag =false;
        error_display_status = true;
        MFF_LOG_INFO("%s, camera group reset DID.", __FUNCTION__);
    }
    MFF_LOG_DEBUG("%s, camera status timestamp:(%ld,%ld,%ld,%ld),flag(%d,%d,%d,%d).", __FUNCTION__,
    map_camera_timestamp["group0"],map_camera_timestamp["group1"],map_camera_timestamp["group2"],map_camera_timestamp["360"],
    camera_group0_flag,camera_group1_flag,camera_group2_flag,camera_360_flag);
};

void ProcessEgoMotionNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MFF_FOR_START (const auto& node : data->nodes_status) {
        if(node.node_type == static_cast<uint16_t>(node_status::NodeType::MODULE_EGOMOTION) &&
            node.detail_status == static_cast<uint16_t>(node_status::DetailStatus::DDPF_ROLL_PITCH_ERROR)){
                MREG_VAL_GET(egomotion_inhibit_od_timeout_timestamp_s) = MREG_VAL_GET(current_timestamp_s);
                MFF_LOG_WARN("[%s][%f] Ego motion node status: %#X", __FUNCTION__, MREG_VAL_GET(egomotion_inhibit_od_timeout_timestamp_s), (uint16_t)node.detail_status);
            }
        MFF_FOR_END
    }
}

void ProcessCameraNodeStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    static bool is_hw_change_processed = false;
    bool is_hw_changed = false;
    std::string changed_camera_ids{""};

    ResetCameraDIDAndFuncStatus();
    // SetDIDB031Camera45Status(UINT8_MAX, 0x0);
    MFF_FOR_START (const auto& node : data->nodes_status) {
        // add MODULE_CAMERA_SERVICE node status for PLAC
        if (node.node_type == static_cast<uint16_t>(node_status::NodeType::MODULE_CAMERA_SERVICE) && data->header.frame_id == "calib") {
            auto node_type = static_cast<node_status::NodeType>(node.node_type);
            auto node_status = static_cast<node_status::Status>(node.status);
            auto& node_report = MREG_VAL_GET(all_nodes_report)[node_type];
            node_report.status = node_status;
            node_report.detail_status = static_cast<node_status::DetailStatus>(node.detail_status);
            node_report.task_type = static_cast<node_status::TaskType>(node.task_type);
            node_report.report_timestamp_ns = NOW_NS;
            if (node_status != node_status::Status::STOP &&
                node_status != node_status::Status::STOPPING &&
                node_status != node_status::Status::RUNNING_ERROR &&
                node_status != node_status::Status::PENDING) {
                node_report.last_normal_timestamp_ns = node_report.report_timestamp_ns;
                if (node_status != node_status::Status::RUNNING_WARNING) {
                    node_report.warning_started_timestamp_ns = 0;
                } else if (node_report.warning_started_timestamp_ns == 0) {
                    node_report.warning_started_timestamp_ns = node_report.last_normal_timestamp_ns;
                }
            }
        }
        uint8_t camera_id = 0xFF;
        // if DetailStatus == CAMERA_OK means the node status represents heartbeat rather than
        // camera status, ignore it
        if (node.detail_status == static_cast<uint16_t>(node_status::DetailStatus::CAMERA_OK) ||
            node.node_type ==
                static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_MID)) {
            continue;
        }
        if (node.node_type ==
            static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FAR)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_WIDE)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FRONT)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_REAR)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_MID)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_MID;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FRONT)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_REAR)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_FRONT_FISHEYE)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_REAR_FISHEYE)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_LEFT_FISHEYE)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE;
        } else if (node.node_type ==
                   static_cast<uint16_t>(node_status::NodeType::SENSOR_CAMERA_RIGHT_FISHEYE)) {
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE;
        } else if (node.node_type == 0xEA) {
            //借用BEV作DMS相机
            camera_id = maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV;
            MFF_LOG_INFO("[临时测试]DMS相机");
        }
        if (camera_id != 0XFF)
        {
            MFF_LOG_DEBUG("ProcessCameraNodeStatus node_type : %d, detail_status : %d",node.node_type,node.detail_status);
            SetCameraStatusFromNodestatus(node.detail_status, camera_id);

            if ((uint8_t)(node.detail_status & 0x00ff) == 0x15) {
                is_hw_changed = true;
                changed_camera_ids += std::to_string(camera_id);
                changed_camera_ids += " ";
            }
        }
        
        MFF_FOR_END
    }
    // got camera hardware changed
    if (is_hw_changed && !is_hw_change_processed) {
        const auto& log_file = CFG_GET(calib.persistent_log);
        MFF_LOG_INFO("Write persistent log for hardware exchange to file(%s).", log_file.data());

        // write persitent log
        std::fstream persistent_log;
        persistent_log.open(log_file, std::ios::out | std::ios::app);
        const std::string current_mode = ReadCalibrationFlag();
        if (persistent_log.is_open() && persistent_log.good()) {
            MFF_LOG_INFO("Persistent log file opened OK.");
            persistent_log << MFF_MCORE::GetCurrentDateString()
                           << " - detected HW exchange for cameras(" << changed_camera_ids
                           << "), and calibration flag is: " << current_mode << "." << std::endl;
            persistent_log.flush();
            persistent_log.sync();
        } else {
            MFF_LOG_INFO("Persistent log file opened not OK.");
        }
        // change CALIB_STATUS flag
        // when system is in normal mode, then change the mode to aftersales AC mode
        // if in other mode, then keep the original mode
        CalibrationStatus target_mode = GetCalibrationStatus();
        target_mode = (target_mode == CalibrationStatus::CALIBRATED)
                          ? CalibrationStatus::AFTERSALES_AC
                          : target_mode;
        MFF_LOG_INFO("Camera HW change detected(%s), switch CALIB mode from %s to %d.",
                     changed_camera_ids.data(), current_mode.data(),
                     static_cast<uint8_t>(target_mode));
        if (RewriteCalibrationResult(target_mode) && (GetCalibrationStatus() == target_mode)) {
            // inform camera service to update intrinsic parameters
            RequestCameraService(
                maf_system_manager::SystemCmdTypeEnum::CAMERA_SERVICE_UPDATE_INTRINSIC);
            is_hw_change_processed = true;
        } else {
            MFF_LOG_ERROR("Failed to write CALIB_STATUS file.");
        }

        // write persitent log
        if (persistent_log.is_open() && persistent_log.good()) {
            persistent_log << MFF_MCORE::GetCurrentDateString()
                           << " - calibration flag after HW exchange is: " << ReadCalibrationFlag()
                           << "." << std::endl;

            persistent_log.flush();
            persistent_log.sync();
        }
    }

    static uint16_t camsts_bit_result[14] = {0};
    static uint8_t camsts_calib_result[14] = {0};
    auto camera_status_check = MREG_VAL_GET(camera_status);
    MFF_FOR_START (auto iter = camera_status_check.begin(); iter != camera_status_check.end(); ++iter) {
        if (camsts_bit_result[iter->first] != iter->second.camera_bit_status) {
            camsts_bit_result[iter->first] = iter->second.camera_bit_status;

            if (iter->second.camera_bit_status == 0) {
                MFF_LOG_ERROR("%s, CAMERA_%d OK", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0001) == 0x0001) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : LOCK_LOST", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0002) == 0x0002) {
            }
            if ((iter->second.camera_bit_status & 0x0010) == 0x0010) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : INIT_FAIL", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0020) == 0x0020) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : SEDERS_LOCK", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0008) == 0x0008) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : DELAY", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0080) == 0x0080) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : h264 encode error", __FUNCTION__, iter->first);
            }
            if ((iter->second.camera_bit_status & 0x0100) == 0x0100) {
            }
            if ((iter->second.camera_bit_status & 0x0040) == 0x0040) {
                MFF_LOG_ERROR("%s, CAMERA_%d error : CAMERAS_TIMESYNC_ERROR", __FUNCTION__, iter->first);
            }
        }
        if (camsts_calib_result[iter->first] != (uint8_t)iter->second.calib_status) {
            camsts_calib_result[iter->first] = (uint8_t)iter->second.calib_status;
            if (iter->second.calib_status == CameraCalibStatusType::OK) {
                MFF_LOG_INFO("%s, CAMERA_%d : calib OK", __FUNCTION__, iter->first);
            } else {
                MFF_LOG_ERROR("%s, CAMERA_%d error : CALIBRATION_FAILED/NOT_CALIBRATED",
                              __FUNCTION__, iter->first);
            }
        }
        MFF_FOR_END
    }
}

void ProcessMapVer(const std::shared_ptr<maf_std::Header>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    std::string version;
    JsonReader reader(data->frame_id, JsonLib::kYYJson);;
    reader.Get("release_name", version);
    if (version.empty()) {
        MFF_LOG_WARN("Can't get mapver, empty string!");
        return;
    }

    if (version.at(0) != 'v' && version.at(0) != 'V') {
        MFF_LOG_WARN("Can't analysis mapver: %s, not start with v/V!", version.c_str());
        return;
    }
    std::istringstream versionstream(version.substr(1) + ".");
    std::string subversion;
    uint64_t& mapver = MREG_VAL_GET(mapver);
    mapver = 0;
    MFF_FOR_START (uint8_t i = 0; i < 3; ++i) {
        if (!std::getline(versionstream, subversion, '.') || subversion.empty()) {
            MFF_LOG_WARN("Can't analysis mapver: %s, not enough subversion!", version.c_str());
            return;
        }
        uint64_t subv = static_cast<uint64_t>(std::stoi(subversion));
        mapver |= subv << (16 * (3 - i));
        MFF_FOR_END
    }
    MFF_LOG_INFO("Get MapVer: %lu, raw string: %s!", mapver, version.c_str());
}

void ProcessAfterSalesACResult(const std::shared_ptr<maf_calib_interface::AceResults>& data) {
    MREG_VAL_GET(MAF_AfterSalesACResult) = data;
    if (data->camera_calib_report.available) {
        MREG_VAL_SET(ace_result_update, true);
    }
    if (data->error_code.value == 10 && data->camera_calib_report.available) {
        SendSOARequest("UpdateWeather");
        SetInfoForCFDI("OnlineCalibResult", 0);
    }
}

// Dutch: Following 3 APIs are copied form worldmodel
Eigen::Matrix3d rollPitchYawToMatrix(double roll, double pitch, double yaw) {
    auto cy = std::cos(yaw);
    auto cp = std::cos(pitch);
    auto cr = std::cos(roll);
    auto sy = std::sin(yaw);
    auto sp = std::sin(pitch);
    auto sr = std::sin(roll);

    Eigen::Matrix3d ret;
    ret << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr;
    return ret;
}

Point3D BootToCar(const Point3D& point, const uint64_t& egopose_timestamp_us) {
    const auto& pose_map = MREG_VAL_GET(pose_info).egopose_map;
    if (pose_map.find(egopose_timestamp_us) != pose_map.end()) {
        return pose_map.at(egopose_timestamp_us).rotate_matrix *
               (point - pose_map.at(egopose_timestamp_us).enu_origin);
    } else if (pose_map.size() > 0) {
        MFF_LOG_WARN(
            "BootToCar: Cannot find the pose data at given time(%lu) in the map, use the latest.",
            egopose_timestamp_us);
        return pose_map.rbegin()->second.rotate_matrix *
               (point - pose_map.rbegin()->second.enu_origin);
    } else {
        MFF_LOG_WARN("BootToCar: Cannot find any pose data in the map for timestamp:%lu.",
                     egopose_timestamp_us);
        return Point3D();
    }
}

Point3D CarToBoot(const Point3D& point, const uint64_t& egopose_timestamp_us) {
    const auto& pose_map = MREG_VAL_GET(pose_info).egopose_map;
    if (pose_map.find(egopose_timestamp_us) != pose_map.end()) {
        return (pose_map.at(egopose_timestamp_us).rotate_matrix.transpose() * point).eval() +
               pose_map.at(egopose_timestamp_us).enu_origin;
    } else if (pose_map.size() > 0) {
        MFF_LOG_WARN(
            "CarToBoot: Cannot find the pose data at given time(%lu) in the map, use the latest.",
            egopose_timestamp_us);
        return (pose_map.rbegin()->second.rotate_matrix.transpose() * point).eval() +
               pose_map.rbegin()->second.enu_origin;
    } else {
        MFF_LOG_WARN("CarToBoot: Cannot find any pose data in the map for timestamp:%lu.",
                     egopose_timestamp_us);
        return Point3D();
    }
}

bool IsLocationValid(double lon, double lat) {
    return (lon >= 73.5 && lon <= 135) && (lat >= 4 && lat <= 53.5);
}

double CalculateWGS84Distance(double lon_a, double lat_a, double lon_b, double lat_b) {
    double delta_lon = (lon_a - lon_b) * M_PI / 180;
    double delta_lat = (lat_a - lat_b) * M_PI / 180;
    double a =
        sin(delta_lat / 2) * sin(delta_lat / 2) +
        cos(lat_a * M_PI / 180) * cos(lat_b * M_PI / 180) * sin(delta_lon / 2) * sin(delta_lon / 2);
    double angle = 2 * std::atan2(sqrt(a), sqrt(1 - a));
    return double(kEarthRadiusByM * angle);
};

std::vector<std::tuple<float, float, float>> FilterRoadEdgePoint(std::map<uint32_t, std::vector<std::tuple<float, float, float>>> &data,uint32_t ID,std::vector<std::tuple<float, float, float>> iter)
{
    std::vector<std::tuple<float, float, float>> v_new_data;
    if(!iter.empty()){
        MFF_LOG_DEBUG("FilterRoadEdgePoint:The current data is empty and is not processed!");
        return v_new_data;
    }
    //拿到第一个数据  首
    float begin_y = std::get<1>(iter.front());
    MFF_FOR_START (auto item = data.begin(); item != data.end(); ++item){
        MFF_LOG_DEBUG("First ID (%d),begin_y(%d),size(%ld)",item->first,ID,item->second.size());
        if (item->second.size()>0){
            //排除第一个跟自己完全相同的
            if (item->first==ID){
                data.erase(item);
                continue;
            }
            //拿到最后一个数据  尾
            float last_y = std::get<1>(item->second.back());
            MFF_LOG_DEBUG("First V-newData last_y (%f),begin_y(%f)",last_y,begin_y);
            // 清除data数据中相同的数据以及能匹配上的数据，将拼接的数据返回
            if (std::abs(std::abs(std::abs(begin_y) - std::abs(last_y))) <= 1.00 && begin_y >= last_y){
                v_new_data.insert(v_new_data.end(), item->second.begin(), item->second.end());
                v_new_data.insert(v_new_data.end(), iter.begin(), iter.end());
                data.erase(item);
                return v_new_data;
            }else if(std::abs(std::abs(std::abs(begin_y) - std::abs(last_y))) <= 1.00 && begin_y < last_y) {
                v_new_data.insert(v_new_data.end(), iter.begin(), iter.end());
                v_new_data.insert(v_new_data.end(), item->second.begin(), item->second.end());
                data.erase(item);
                return v_new_data;
            }
        }
        MFF_FOR_END
    }
    return v_new_data;
}

std::map<uint32_t, std::vector<std::tuple<float, float, float>>> FillPosition(std::map<uint32_t, std::vector<std::tuple<float, float, float>>> data) {
    std::map<uint32_t, std::vector<std::tuple<float, float, float>>> result;
    std::set<uint32_t> mergedKeys;
    MFF_FOR_START (const auto item : data)
    {
        const std::vector<std::tuple<float, float, float>>& prev_values = item.second;
        const uint32_t prev_key = item.first;
        MFF_FOR_START (auto ptr_it : data)
        {
            const std::vector<std::tuple<float, float, float>>& ptr_it_value = ptr_it.second;
            const uint32_t ptr_it_key = ptr_it.first;
            if (prev_key == ptr_it_key)
            {
                continue;
            }else{
                if(std::abs(std::get<1>(prev_values.front())-std::get<1>(ptr_it_value.back())) < 0.5f ||
                std::abs(std::get<1>(prev_values.back())-std::get<1>(ptr_it_value.front())) < 0.5f){
                    uint32_t key = ptr_it_key + prev_key;
                    if (result.find(key) == result.end())
                    {
                        // std::tuple<float, float, float> point = std::make_tuple(car_x, car_y, car_z);
                        result[key] = std::vector<std::tuple<float, float, float>>{ptr_it_value.front(),ptr_it_value.back()};
                        // result[key].insert(result[key].end(),ptr_it_value.begin(),ptr_it_value.end());
                        // result[key].insert(result[key].end(),prev_values.begin(),prev_values.end());
                        mergedKeys.insert(ptr_it_key);
                        mergedKeys.insert(prev_key);
                    }
                }else{
                    if (result.find(prev_key) == result.end())
                    {
                        result[prev_key] = std::vector<std::tuple<float, float, float>>{prev_values.front(),prev_values.back()};
                        // result[prev_key].insert(result[prev_key].end(),prev_values.begin(),prev_values.end());
                    }
                }
            }
            MFF_FOR_END
        }
        MFF_FOR_END
    }
    MFF_FOR_START (const auto& key : mergedKeys)
    {
        result.erase(key);
        MFF_FOR_END
    }

    if(data.size() != result.size()){
        result = FillPosition(result);
    }
    return result;
}

inline Eigen::Matrix4d car_to_enu_transform_matrix(const RoadEdgePose &pose) {
  Eigen::Matrix4d matrix;
  double cosyaw = cos(pose.yaw);
  double sinyaw = sin(pose.yaw);
  double cospitch = cos(pose.pitch);
  double sinpitch = sin(pose.pitch);
  double cosroll = cos(pose.roll);
  double sinroll = sin(pose.roll);

  matrix(0, 0) = cosyaw * cospitch;
  matrix(0, 1) = cosyaw * sinroll * sinpitch - cosroll * sinyaw;
  matrix(0, 2) = sinyaw * sinroll + cosyaw * cosroll * sinpitch;
  matrix(0, 3) = pose.x;

  matrix(1, 0) = cospitch * sinyaw;
  matrix(1, 1) = cosyaw * cosroll + sinyaw * sinroll * sinpitch;
  matrix(1, 2) = cosroll * sinyaw * sinpitch - cosyaw * sinroll;
  matrix(1, 3) = pose.y;

  matrix(2, 0) = -sinpitch;
  matrix(2, 1) = cospitch * sinroll;
  matrix(2, 2) = cosroll * cospitch;
  matrix(2, 3) = pose.z;

  matrix(3, 0) = 0.0f;
  matrix(3, 1) = 0.0f;
  matrix(3, 2) = 0.0f;
  matrix(3, 3) = 1.0f;
  return matrix;
}

void ProcessRoadEdgeData(const std::shared_ptr<maf_perception_interface::RoadLinePerception>& data)
{
    //云端配置文件确认是否开启RB显示
    if(!MREG_VAL_GET(enhance_status) || CM(IsCurrentInUNPActiveState)() || IsEPAStandby(MREG_VAL_GET(current_apa_state))){
        return;
    }
    uint8_t point_size = CFG_GET( road_edge.point_size);
    uint8_t point_range_x = CFG_GET( road_edge.max_point_range_x);
    uint8_t point_range_y = CFG_GET( road_edge.max_point_range_y);
    uint8_t interpolation_distance = CFG_GET( road_edge.interpolation_distance);
    std::map<uint32_t, std::vector<std::tuple<float, float, float>>> id_points_map;
    auto &road_pose = MREG_VAL_GET(road_edge_pose);
    if (!road_pose.is_valid){
        return;
    }
    Eigen::Matrix4d vehicle2World =car_to_enu_transform_matrix(road_pose);
    Eigen::Matrix4d world2Vehicle = vehicle2World.inverse();
    MFF_FOR_START (const auto& lane : data->road_edge_perception.road_edges) {
        if (lane.points_3d_x.size() != lane.points_3d_y.size() || lane.points_3d_x.size() != lane.points_3d_z.size() || lane.lidar_roadedge_type.value >= 2) {
            continue;
        }
        if(lane.points_3d_x.size() <= point_size){
            continue;
        }
        std::pair<std::vector<double>,std::vector<double>> point_road_edge;
        // MFF_LOG_DEBUG("RoadEdge ID:(%d),angle:(%f)",lane.track_id,abs(MREG_VALMEM_GET(chassis_info,steering_wheel_angle) * 180 / 3.14));
        MFF_FOR_START (size_t i = 0; i < lane.points_3d_x.size(); ++i) {

            float car_x = world2Vehicle(0, 0) * lane.points_3d_x[i] +
                    world2Vehicle(0, 1) * lane.points_3d_y[i] +
                    world2Vehicle(0, 2) * lane.points_3d_z[i] +
                    world2Vehicle(0, 3);

            float car_y = world2Vehicle(1, 0) * lane.points_3d_x[i] +
                    world2Vehicle(1, 1) * lane.points_3d_y[i] +
                    world2Vehicle(1, 2) * lane.points_3d_z[i] +
                    world2Vehicle(1, 3);

            float car_z = world2Vehicle(2, 0) * lane.points_3d_x[i] +
                    world2Vehicle(2, 1) * lane.points_3d_y[i] +
                    world2Vehicle(2, 2) * lane.points_3d_z[i] +
                    world2Vehicle(2, 3);

            MFF_LOG_DEBUG("RoadEdge: world2Vehicle(0, 0)(%f) world2Vehicle(0, 1)(%f) world2Vehicle(0, 2)(%f) world2Vehicle(0, 3)(%f)", world2Vehicle(0, 0),world2Vehicle(0, 1),world2Vehicle(0, 2),world2Vehicle(0, 3));
            MFF_LOG_DEBUG("RoadEdge: world2Vehicle(1, 0)(%f) world2Vehicle(1, 1)(%f) world2Vehicle(1, 2)(%f) world2Vehicle(1, 3)(%f)", world2Vehicle(1, 0),world2Vehicle(1, 1),world2Vehicle(1, 2),world2Vehicle(1, 3));
            MFF_LOG_DEBUG("RoadEdge: self-car: x(%f) y(%f) power-on:rb_x(%f) rb_y(%f)", car_x,car_y,lane.points_3d_x[i],lane.points_3d_y[i]);
            //车前方50m 纵向坐标小于10m
            if ((point_range_x < car_x || car_x < 0.00) || std::abs(car_y) > point_range_y) {
                continue;
            }
            point_road_edge.first.push_back(car_x);
            point_road_edge.second.push_back(car_y);
            // std::tuple<float, float, float> point = std::make_tuple(car_x, car_y, car_z);
            // if (id_points_map.find(lane.track_id) == id_points_map.end()) {
            //     MFF_LOG_DEBUG( "RoadEdge:  not map ,add data,track ID(%d),point x(%f)!",lane.track_id,std::get<0>(point));
            //     id_points_map[lane.track_id] = std::vector<std::tuple<float, float, float>>{point};
            // } else {
            //     MFF_LOG_DEBUG( "RoadEdge:  track_id add new !");
            //     id_points_map[lane.track_id].push_back(point);
            // }
            MFF_FOR_END
        }
        Eigen::Vector4d coeffs;
        if(point_road_edge.first.size() == 2){
            Eigen::VectorXd coeffs_fit = PolyFit(point_road_edge.first, point_road_edge.second, 1);
            coeffs << coeffs_fit(0), coeffs_fit(1), 0.0, 0.0;
        }else if(point_road_edge.first.size() > 2){
            Eigen::VectorXd coeffs_fit = PolyFit(point_road_edge.first, point_road_edge.second, 2);
            coeffs << coeffs_fit(0), coeffs_fit(1), coeffs_fit(2), 0.0;
        }else{
            continue;
        }
        std::sort(point_road_edge.first.begin(), point_road_edge.first.end(), []( double& a, double& b) {
            return a < b;
        });
        //min_x - max_x
        MFF_FOR_START (unsigned int offset_x = 0; offset_x < std::ceil(double(std::abs(point_road_edge.first.front() - point_road_edge.first.back()))); offset_x = offset_x + interpolation_distance)
        {
            double point_x = point_road_edge.first.front() + offset_x;
            double point_y = coeffs(0) + coeffs(1)*point_x + coeffs(2) * std::pow(point_x,2);
            std::tuple<float, float, float> point = std::make_tuple(point_x, point_y, 0);
            if (id_points_map.find(lane.track_id) == id_points_map.end()) {
                id_points_map[lane.track_id] = std::vector<std::tuple<float, float, float>>{point};
            } else {
                id_points_map[lane.track_id].push_back(point);
            }
            MFF_LOG_DEBUG("RoadEdge: car_x: x(%f),car_y(%f)", point_x,point_y);
            MFF_FOR_END
        }
        MFF_FOR_END
    }
    if (id_points_map.empty()){
        MFF_LOG_DEBUG( "RoadEdge:  id_points_map is Null!");
        return;
    }

    std::vector<std::tuple<float, float, float,uint32_t>> left_point, right_point;
    MFF_FOR_START (const auto& pair : id_points_map){
        MFF_FOR_START (auto& element : pair.second){
            std::tuple<float, float, float,uint32_t> point = std::make_tuple(std::get<0>(element), std::get<1>(element),std::get<2>(element), pair.first);
            if (std::get<1>(element) > 0){
                left_point.push_back(point);
            }
            else{
                right_point.push_back(point);
            }
            MFF_FOR_END
        }
        MFF_FOR_END
    }
    // for(auto paie : left_point){
    //     std::sort(pair.second.begin(), pair.second.end(), []( std::tuple<float, float, float>& a, std::tuple<float, float, float>& b) {
    //         return std::get<1>(a) < std::get<1>(b);
    //     });
    // }
    // MFF_LOG_INFO("RoadEdge:  left_point size is %d, right_point size is %d",left_point.size(),right_point.size());
    std::map<uint32_t, std::vector<std::tuple<float, float, float,uint32_t>>> left_point_map,right_point_map;
    int interval = CFG_GET( road_edge.splice_interval);
    MFF_FOR_START (auto point : left_point){
        left_point_map[(std::get<0>(point))/interval].push_back(point);
        MFF_FOR_END
    }
    // for(auto item : left_point_map){
    //     MFF_LOG_INFO("RoadEdge: left map id:%d",item.first);
    //     for(auto item_ptr : item.second){
    //         MFF_LOG_INFO("RoadEdge: map left area x(%f),y(%f)", std::get<0>(item_ptr),std::get<1>(item_ptr));
    //     }
    // }
    MFF_FOR_START (auto point : right_point){
        right_point_map[(std::get<0>(point))/interval].push_back(point);
        MFF_FOR_END
    }
    // for(auto item : right_point_map){
    //     MFF_LOG_INFO("RoadEdge: right map id:%d",item.first);
    //     for(auto item_ptr : item.second){
    //         MFF_LOG_INFO("RoadEdge: map right area x(%f),y(%f)", std::get<0>(item_ptr),std::get<1>(item_ptr));
    //     }
    // }
    MFF_FOR_START (int key = 0; key <= 50/interval; ++key){
        if (right_point_map.find(key) == right_point_map.end()){
            right_point_map[key].push_back(std::make_tuple<float,float,float>(99.99,-99.99,99.99,0));
        }
        if (left_point_map.find(key) == left_point_map.end()){
            left_point_map[key].push_back(std::make_tuple<float,float,float>(99.99,99.99,99.99,0));
        }
        MFF_FOR_END
    }

    auto& hmi_road_edge_array = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList;
    std::vector<TMAS::msf_define::Point3F> left_point_list;
    std::vector<TMAS::msf_define::Point3F> right_point_list;
    hmi_road_edge_array.clear();
    float splice_distance = 0;
    float last_left_point_y = 500;
    float last_left_point_x = 0;
    uint32_t last_left_track_id = 0;
    float f_left_point_y = -500;
    float f_left_point_x = 0;
    float f_left_point_z = 0;
    float f_left_track_id = 0;
    bool f_left_point_valid = true;
    bool last_left_point_valid = false;
    uint8_t left_brk_flag = 0;
    MFF_FOR_START (auto& pair : left_point_map){
        std::sort(pair.second.begin(), pair.second.end(), []( std::tuple<float, float, float,uint32_t>& a, std::tuple<float, float, float,uint32_t>& b) {
            return std::abs(std::get<1>(a)) < std::abs(std::get<1>(b));
        });
        if (std::abs(std::get<1>(pair.second[0])) > 50 ){
            continue;
        }
        // float two_point_distance = sqrt(pow((std::get<1>(pair.second[0]) - last_left_point_y),2) + pow((std::get<0>(pair.second[0]) - last_left_point_x),2));
        // MFF_LOG_INFO("RoadEdge: left last point y(%f),y(%f),distance(%f)", last_left_point_y,std::abs(std::get<1>(pair.second[0])),two_point_distance);
        // if (std::get<0>(pair.second[0])<= CFG_GET( road_edge.splice_distance_a1)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a1);
        // }else if(std::get<0>(pair.second[0]) <= CFG_GET( road_edge.splice_distance_a2) &&
        // std::get<0>(pair.second[0]) > CFG_GET( road_edge.splice_distance_a1)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a2);
        // }
        // else if(std::get<0>(pair.second[0]) <= CFG_GET( road_edge.splice_distance_a3) &&
        // std::get<0>(pair.second[0]) > CFG_GET( road_edge.splice_distance_a2)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a3);
        // }
        float splice_distance_x = CFG_GET( road_edge.splice_distance_x);
        float splice_distance_y = CFG_GET( road_edge.splice_distance_y);
        float distance_y = std::abs(std::get<1>(pair.second[0]) - last_left_point_y );
        float distance_x = std::abs(std::get<0>(pair.second[0]) - last_left_point_x );
        if (std::abs(std::get<1>(pair.second[0])) < 50 ){
            if ((std::abs(last_left_point_y) < 50 && distance_x <= splice_distance_x && distance_y <= splice_distance_y) || std::abs(last_left_point_y) > 400 || last_left_track_id == std::get<3>(pair.second[0])){
                TMAS::msf_define::Point3F road_edge_point_left;
                road_edge_point_left.x_f = std::get<0>(pair.second[0]);
                road_edge_point_left.y_f = std::get<1>(pair.second[0]);
                road_edge_point_left.z_f = std::get<2>(pair.second[0]);
                MFF_LOG_DEBUG("RoadEdge: left self-car: x(%f) y(%f)", road_edge_point_left.x_f,road_edge_point_left.y_f);
                left_point_list.push_back(road_edge_point_left);
                // soa_left_roadedge_point.SingleRoadEdgePointString.push_back(q);
                last_left_point_valid = true;
                left_brk_flag = 0;
                last_left_point_y = std::get<1>(pair.second[0]);
                last_left_point_x = std::get<0>(pair.second[0]);
                last_left_track_id = std::get<3>(pair.second[0]);
                if(!f_left_point_valid){
                    f_left_point_y = 0;
                    f_left_point_x = 0;
                    f_left_track_id = 0;
                    f_left_point_valid = true;
                }
            }else{
                left_brk_flag += 1;
                last_left_point_valid = false;
                //保留第一个格子未通过赛选的点
                if (f_left_point_valid){
                    f_left_point_y = std::get<1>(pair.second[0]);
                    f_left_point_x = std::get<0>(pair.second[0]);
                    f_left_track_id = std::get<3>(pair.second[0]);
                    f_left_point_valid = false;
                }
            }
        }
        else{
            left_brk_flag += 1;
            last_left_point_valid = false;
            last_left_point_y = 500;
        }

        // 中间有连续两个无效点且不是第一个点，则认为断点，结束
        if (last_left_point_valid == false && !left_point_list.empty() && left_brk_flag >= 2){
            if(left_point_list.size() >= 2){
                // std::tuple<float, float, float> start_point =
                //     std::make_tuple(left_point_list.front().x_f, left_point_list.front().y_f, left_point_list.front().z_f);
                // id_points_map[1].push_back(start_point);
                // std::tuple<float, float, float> end_point =
                //     std::make_tuple(left_point_list.back().x_f, left_point_list.back().y_f, left_point_list.back().z_f);
                // id_points_map[1].push_back(end_point);
                TMAS::msf_define::RoadEdgePointStringType soa_left_roadedge_point{};
                soa_left_roadedge_point.RoadEdgeLocation = -1;
                soa_left_roadedge_point.RoadEdgeType = 2; // 路沿type 2
                uint64_t left_road_ID = left_point_list.front().x_f / interval * 100 + 10 * left_point_list.back().x_f / interval + 1;
                soa_left_roadedge_point.RoadEdgeID = left_road_ID;
                soa_left_roadedge_point.SingleRoadEdgePointString.push_back(left_point_list.front());
                soa_left_roadedge_point.SingleRoadEdgePointString.push_back(left_point_list.back());
                hmi_road_edge_array.push_back(soa_left_roadedge_point);
            }
            left_point_list.clear();

            //当前两个点是否有点数据(空-点/点-空)
            if(!f_left_point_valid){
                //记录当前点，以当前点作为起点
                TMAS::msf_define::Point3F road_edge_point_left;
                road_edge_point_left.x_f = f_left_point_x;
                road_edge_point_left.y_f = f_left_point_y;
                road_edge_point_left.z_f = f_left_point_z;
                left_point_list.push_back(road_edge_point_left);
                //存放当前点
                last_left_point_y = f_left_point_y;
                last_left_point_x = f_left_point_x;
                last_left_track_id = f_left_track_id;
                //确认是否是两个点的数据(点-点)
                if (std::abs(last_left_point_y) <= 50){
                    //计算这两个点的绝对距离
                    // float point_distance =sqrt(pow((std::get<1>(pair.second[0]) - f_left_point_y),2) + pow((std::get<0>(pair.second[0]) - f_left_point_x),2));
                    float splice_distance_x = CFG_GET( road_edge.splice_distance_x);
                    float splice_distance_y = CFG_GET( road_edge.splice_distance_y);
                    float distance_y = std::abs(std::get<1>(pair.second[0]) - last_left_point_y );
                    float distance_x = std::abs(std::get<0>(pair.second[0]) - last_left_point_x );
                    //判断满足距离和ID的条件
                    if((distance_x <= splice_distance_x && distance_y <= splice_distance_y) || f_left_track_id == std::get<3>(pair.second[0])){
                        //添加第二个点
                        TMAS::msf_define::Point3F road_edge_point_left_second;
                        road_edge_point_left_second.x_f = std::get<0>(pair.second[0]);
                        road_edge_point_left_second.y_f = std::get<1>(pair.second[0]);
                        road_edge_point_left_second.z_f = std::get<2>(pair.second[0]);
                        left_point_list.push_back(road_edge_point_left_second);
                        //存放当前点
                        last_left_point_y = std::get<1>(pair.second[0]);
                        last_left_point_x = std::get<0>(pair.second[0]);
                        last_left_track_id = std::get<3>(pair.second[0]);
                    }
                }
            }

            if(std::abs(std::get<1>(pair.second[0])) < 50){
                TMAS::msf_define::Point3F road_edge_point_left;
                road_edge_point_left.x_f = std::get<0>(pair.second[0]);
                road_edge_point_left.y_f = std::get<1>(pair.second[0]);
                road_edge_point_left.z_f = std::get<2>(pair.second[0]);
                left_point_list.push_back(road_edge_point_left);
            }
            left_brk_flag = 0;
        }
        MFF_FOR_END
    }
    if(left_point_list.size()>=2){
        // std::tuple<float, float, float> start_point =
        //     std::make_tuple(left_point_list.front().x_f, left_point_list.front().y_f, left_point_list.front().z_f);
        // id_points_map[1].push_back(start_point);
        // std::tuple<float, float, float> end_point =
        //     std::make_tuple(left_point_list.back().x_f, left_point_list.back().y_f, left_point_list.back().z_f);
        // id_points_map[1].push_back(end_point);
        TMAS::msf_define::RoadEdgePointStringType soa_left_roadedge_point{};
        soa_left_roadedge_point.RoadEdgeLocation = -1;
        soa_left_roadedge_point.RoadEdgeType = 2; // 路沿type 2
        uint64_t left_road_ID = left_point_list.front().x_f / interval * 100 + 10 * left_point_list.back().x_f / interval + 1;
        soa_left_roadedge_point.RoadEdgeID = left_road_ID;
        soa_left_roadedge_point.SingleRoadEdgePointString.push_back(left_point_list.front());
        soa_left_roadedge_point.SingleRoadEdgePointString.push_back(left_point_list.back());
        hmi_road_edge_array.push_back(soa_left_roadedge_point);
        left_point_list.clear();
    }
    float last_right_point_y = -500;
    float last_right_point_x = 0;
    float last_right_track_id = 0;
    float f_right_point_y = -500;
    float f_right_point_x = 0;
    float f_right_point_z = 0;
    float f_right_track_id = 0;
    bool f_right_point_valid = true;
    bool last_right_point_valid = false;
    uint8_t right_brk_flag = 0;
    MFF_FOR_START ( auto& pair : right_point_map){
        std::sort(pair.second.begin(), pair.second.end(), []( std::tuple<float, float, float,uint32_t>& a, std::tuple<float, float, float,uint32_t>& b) {
            return std::abs(std::get<1>(a)) < std::abs(std::get<1>(b));
        });
        if (std::abs(std::get<1>(pair.second[0])) > 50 ){
            continue;
        }
        // if (std::get<0>(pair.second[0])<= CFG_GET( road_edge.splice_distance_a1)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a1);
        // }else if(std::get<0>(pair.second[0]) <= CFG_GET( road_edge.splice_distance_a2) &&
        // std::get<0>(pair.second[0]) > CFG_GET( road_edge.splice_distance_a1)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a2);
        // }
        // else if(std::get<0>(pair.second[0]) <= CFG_GET( road_edge.splice_distance_a3) &&
        // std::get<0>(pair.second[0]) > CFG_GET( road_edge.splice_distance_a2)){
        //     splice_distance = CFG_GET( road_edge.splice_distance_a3);
        // }
        // float two_point_distance =sqrt(pow((std::get<1>(pair.second[0]) - last_right_point_y),2) + pow((std::get<0>(pair.second[0]) - last_right_point_x),2));
        float splice_distance_x = CFG_GET( road_edge.splice_distance_x);
        float splice_distance_y = CFG_GET( road_edge.splice_distance_y);
        float distance_y = std::abs(std::get<1>(pair.second[0]) - last_right_point_y );
        float distance_x = std::abs(std::get<0>(pair.second[0]) - last_right_point_x );
        MFF_LOG_DEBUG("RoadEdge: right last point y(%f) y(%f)", last_right_point_y,std::abs(std::get<1>(pair.second[0])));
        if (std::abs(std::get<1>(pair.second[0])) < 50 ){
            if((std::abs(last_right_point_y) < 50 && distance_x <= splice_distance_x && distance_y <= splice_distance_y) ||
                std::abs(last_right_point_y) > 400 || last_right_track_id == std::get<3>(pair.second[0])){
                TMAS::msf_define::Point3F road_edge_point_right;
                road_edge_point_right.x_f = std::get<0>(pair.second[0]);
                road_edge_point_right.y_f = std::get<1>(pair.second[0]);
                road_edge_point_right.z_f = std::get<2>(pair.second[0]);
                MFF_LOG_DEBUG("RoadEdge: right self-car: x(%f) y(%f)", road_edge_point_right.x_f,road_edge_point_right.y_f);
                right_point_list.push_back(road_edge_point_right);
                // soa_right_roadedge_point.SingleRoadEdgePointString.push_back(road_edge_point_right);
                last_right_point_valid = true;
                right_brk_flag = 0;
                //保留当前通过筛选的点
                last_right_point_y = std::get<1>(pair.second[0]);
                last_right_point_x = std::get<0>(pair.second[0]);
                last_right_track_id = std::get<3>(pair.second[0]);
                if(!f_right_point_valid){
                    f_right_point_y = 0;
                    f_right_point_x = 0;
                    f_right_track_id = 0;
                    f_right_point_valid = true;
                }
            }else{
                //第几次匹配失败
                right_brk_flag += 1;
                last_right_point_valid = false;
                //保留第一个格子未通过赛选的点
                if (f_right_point_valid ){
                    f_right_point_y = std::get<1>(pair.second[0]);
                    f_right_point_x = std::get<0>(pair.second[0]);
                    f_right_track_id = std::get<3>(pair.second[0]);
                    f_right_point_valid = false;
                }
            }
        }
        else{
            right_brk_flag += 1;
            last_right_point_valid = false;
            last_right_point_y = -500;
        }
        // 中间有连续两个无效点且不是第一个点，则认为3m内断点，则结束
        if (last_right_point_valid == false && !right_point_list.empty() && right_brk_flag >= 2){
            //当前筛选后的起始点塞进soa中
            if(right_point_list.size() >= 2){
                // std::tuple<float, float, float> start_point =
                //     std::make_tuple(right_point_list.front().x_f, right_point_list.front().y_f, right_point_list.front().z_f);
                // id_points_map[2].push_back(start_point);
                // std::tuple<float, float, float> end_point =
                //     std::make_tuple(right_point_list.back().x_f, right_point_list.back().y_f, right_point_list.back().z_f);
                // id_points_map[2].push_back(end_point);
                TMAS::msf_define::RoadEdgePointStringType soa_right_roadedge_point{};
                soa_right_roadedge_point.RoadEdgeLocation = 1;
                soa_right_roadedge_point.RoadEdgeType = 2; // 路沿type 2
                uint64_t right_road_ID = right_point_list.front().x_f / interval * 100 + 10 * right_point_list.back().x_f / interval + 2;
                soa_right_roadedge_point.RoadEdgeID = right_road_ID;
                soa_right_roadedge_point.SingleRoadEdgePointString.push_back(right_point_list.front());
                soa_right_roadedge_point.SingleRoadEdgePointString.push_back(right_point_list.back());
                hmi_road_edge_array.push_back(soa_right_roadedge_point);
            }
            //清空数据用于下次存取
            right_point_list.clear();
            //当前两个点是否有点数据(空-点/点-空)
            if(!f_right_point_valid){
                //记录当前点，以当前点作为起点
                TMAS::msf_define::Point3F road_edge_point_right;
                road_edge_point_right.x_f = f_right_point_x;
                road_edge_point_right.y_f = f_right_point_y;
                road_edge_point_right.z_f = f_right_point_z;
                right_point_list.push_back(road_edge_point_right);
                //存放当前点
                last_right_point_y = f_right_point_y;
                last_right_point_x = f_right_point_x;
                last_right_track_id = f_right_track_id;
                //确认是否是两个点的数据(点-点)
                if (std::abs(last_right_point_y) <= 50){
                    //计算这两个点的绝对距离
                    // float point_distance =sqrt(pow((std::get<1>(pair.second[0]) - f_right_point_y),2) + pow((std::get<0>(pair.second[0]) - f_right_point_x),2));
                    float splice_distance_x = CFG_GET( road_edge.splice_distance_x);
                    float splice_distance_y = CFG_GET( road_edge.splice_distance_y);
                    float distance_y = std::abs(std::get<1>(pair.second[0]) - last_right_point_y );
                    float distance_x = std::abs(std::get<0>(pair.second[0]) - last_right_point_x );
                    //判断满足距离和ID的条件
                    if((distance_x <= splice_distance_x && distance_y <= splice_distance_y) || f_right_track_id == std::get<3>(pair.second[0])){
                        //添加第二个点
                        TMAS::msf_define::Point3F road_edge_point_right_second;
                        road_edge_point_right_second.x_f = std::get<0>(pair.second[0]);
                        road_edge_point_right_second.y_f = std::get<1>(pair.second[0]);
                        road_edge_point_right_second.z_f = std::get<2>(pair.second[0]);
                        right_point_list.push_back(road_edge_point_right_second);
                        //存放当前点
                        last_right_point_y = std::get<1>(pair.second[0]);
                        last_right_point_x = std::get<0>(pair.second[0]);
                        last_right_track_id = std::get<3>(pair.second[0]);
                    }
                }
            }
            //(空-空)不做处理
            right_brk_flag = 0;
            f_right_point_valid = true;
        }
        MFF_FOR_END
    }
    if(right_point_list.size()>=2){
        // std::tuple<float, float, float> start_point =
        //     std::make_tuple(right_point_list.front().x_f, right_point_list.front().y_f, right_point_list.front().z_f);
        // id_points_map[2].push_back(start_point);
        // std::tuple<float, float, float> end_point =
        // std::make_tuple(right_point_list.back().x_f, right_point_list.back().y_f, right_point_list.back().z_f);
        // id_points_map[2].push_back(end_point);
        TMAS::msf_define::RoadEdgePointStringType soa_right_roadedge_point{};
        soa_right_roadedge_point.RoadEdgeLocation = 1;
        soa_right_roadedge_point.RoadEdgeType = 2; // 路沿type 2
        uint64_t right_road_ID = right_point_list.front().x_f / interval * 100 + 10 * right_point_list.back().x_f / interval + 2;
        soa_right_roadedge_point.RoadEdgeID = right_road_ID;
        soa_right_roadedge_point.SingleRoadEdgePointString.push_back(right_point_list.front());
        soa_right_roadedge_point.SingleRoadEdgePointString.push_back(right_point_list.back());
        hmi_road_edge_array.push_back(soa_right_roadedge_point);
        right_point_list.clear();
    }
    // for(auto item : id_points_map){
    //     MFF_LOG_INFO("RoadEdgeID:%d",item.first);
    // }
    // SendRBData(id_points_map);
    // MFF_LOG_INFO("RoadEdge: point_size(%d),interval(%d) splice_distance(%f)", point_size, interval, splice_distance);
    // for(auto item : hmi_road_edge_array){
    //     for(auto ptr : item.SingleRoadEdgePointString){
    //         MFF_LOG_ERROR("=================RoadEdge x:%f,y:%f,id:%ld,loc:%d",ptr.x_f,ptr.y_f,item.RoadEdgeID,item.RoadEdgeLocation);
    //     }
    // }
};

void ProcessFusionGroundLine(const std::shared_ptr<maf_perception_interface::FusionGroundLineResult> &data){
    auto& hmi_road_edge_array = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_edge_info.RoadEdgeList;
    if(!IsEPAStandby(MREG_VAL_GET(current_apa_state))){
        MFF_LOG_DEBUG("RoadEdge ERROR:state not ai_parking_state.");
        return;
    }
    std::vector<TMAS::msf_define::Point3F> groudline_point_list;
    TMAS::msf_define::RoadEdgePointStringType soa_roadedge_point{};
    hmi_road_edge_array.clear();
    auto &road_pose = MREG_VAL_GET(road_edge_pose);
    if (!road_pose.is_valid){
        return;
    }
    std::map<uint32_t, std::vector<std::tuple<float, float, float>>> id_points_map;
    Eigen::Matrix4d vehicle2World =car_to_enu_transform_matrix(road_pose);
    Eigen::Matrix4d world2Vehicle = vehicle2World.inverse();
    MFF_LOG_DEBUG("RoadEdge: ground_line_data: size(%ld)", data->ground_line.ground_line_data.size());
    MFF_FOR_START (auto item : data->ground_line.ground_line_data){
        MFF_LOG_DEBUG("RoadEdge: local_points_fusion: size(%ld)", item.local_points_fusion.size());
        // if(item.type.value != 2 || item.type.value != 4){
        //     continue;
        // }
        MFF_FOR_START (auto ground_line : item.local_points_fusion){
            float car_x = world2Vehicle(0, 0) * ground_line.x +
                    world2Vehicle(0, 1) * ground_line.y +
                    world2Vehicle(0, 2) * ground_line.z +
                    world2Vehicle(0, 3);
            float car_y = world2Vehicle(1, 0) * ground_line.x +
                    world2Vehicle(1, 1) * ground_line.y +
                    world2Vehicle(1, 2) * ground_line.z +
                    world2Vehicle(1, 3);
            float car_z = world2Vehicle(2, 0) * ground_line.x +
                    world2Vehicle(2, 1) * ground_line.y +
                    world2Vehicle(2, 2) * ground_line.z +
                    world2Vehicle(2, 3);
            MFF_LOG_DEBUG("RoadEdge: world2Vehicle(0, 0)(%f) world2Vehicle(0, 1)(%f) world2Vehicle(0, 2)(%f) world2Vehicle(0, 3)(%f)", world2Vehicle(0, 0),world2Vehicle(0, 1),world2Vehicle(0, 2),world2Vehicle(0, 3));
            MFF_LOG_DEBUG("RoadEdge: world2Vehicle(1, 0)(%f) world2Vehicle(1, 1)(%f) world2Vehicle(1, 2)(%f) world2Vehicle(1, 3)(%f)", world2Vehicle(1, 0),world2Vehicle(1, 1),world2Vehicle(1, 2),world2Vehicle(1, 3));
            MFF_LOG_DEBUG("RoadEdge: self-car: x(%f) y(%f),car_x(%f),car_y(%f)", car_x,car_y,ground_line.x,ground_line.y);
            if (std::abs(car_x) > 3.00) {
                continue;
            }
            TMAS::msf_define::Point3F road_edge_point;
            road_edge_point.x_f = car_x;
            road_edge_point.y_f = car_y;
            road_edge_point.z_f = car_z;
            groudline_point_list.push_back(road_edge_point);
            std::tuple<float, float, float> point = std::make_tuple(car_x, car_y, car_z);
            if (id_points_map.find(item.track_id) == id_points_map.end()) {
                // MFF_LOG_DEBUG( "RoadEdge:  not map ,add data,track ID(%d),point x(%f)!",lane.track_id,std::get<0>(point));
                id_points_map[item.track_id] = std::vector<std::tuple<float, float, float>>{point};
            } else {
                // MFF_LOG_DEBUG( "RoadEdge:  track_id add new !");
                id_points_map[item.track_id].push_back(point);
            }
            MFF_FOR_END
        }
        MFF_FOR_END
    }
    if(!groudline_point_list.empty()){
            std::sort(groudline_point_list.begin(), groudline_point_list.end(), []( TMAS::msf_define::Point3F& a, TMAS::msf_define::Point3F& b) {
            return a.x_f < b.x_f;
        });
        auto l_edge_type = MREG_VALMEM_GET(epa_info,left_edge_type);
        auto r_edge_type = MREG_VALMEM_GET(epa_info,right_edge_type);
        if (MREG_VALMEM_GET(epa_info,epa_to_right)){
            soa_roadedge_point.RoadEdgeLocation = 1;
            switch (r_edge_type){
                case 1:
                    soa_roadedge_point.RoadEdgeType = 6;
                    break;
                case 4:
                    soa_roadedge_point.RoadEdgeType = 2;
                    break;
                default:
                    soa_roadedge_point.RoadEdgeType = 0;
                    break;
            }
        }
        else{
            soa_roadedge_point.RoadEdgeLocation = -1;
            switch (l_edge_type){
                case 1:
                    soa_roadedge_point.RoadEdgeType = 6;
                    break;
                case 4:
                    soa_roadedge_point.RoadEdgeType = 2;
                    break;
                default:
                    soa_roadedge_point.RoadEdgeType = 0;
                    break;
            }

        }

        soa_roadedge_point.RoadEdgeID =  static_cast<uint64_t> (MREG_VAL_GET(current_timestamp_ms));
        soa_roadedge_point.StartPoint = groudline_point_list.front();
        soa_roadedge_point.EndPoint = groudline_point_list.back();
        soa_roadedge_point.SingleRoadEdgePointString.push_back(groudline_point_list.front());
        soa_roadedge_point.SingleRoadEdgePointString.push_back(groudline_point_list.back());
        // std::tuple<float, float, float> start_point =
        // std::make_tuple(groudline_point_list.front().x_f, groudline_point_list.front().y_f, groudline_point_list.front().z_f);
        // id_points_map[2].push_back(start_point);
        // std::tuple<float, float, float> end_point =
        // std::make_tuple(groudline_point_list.back().x_f, groudline_point_list.back().y_f, groudline_point_list.back().z_f);
        // id_points_map[2].push_back(end_point);
        // SendRBData(id_points_map);
        hmi_road_edge_array.push_back(soa_roadedge_point);
        MFF_LOG_INFO("RoadEdge: epa_to_right:(%d),RoadEdgeType:(%d)",MREG_VALMEM_GET(epa_info,epa_to_right),soa_roadedge_point.RoadEdgeType);
    }
}

void FillInHMIRoadMarker(const maf_perception_interface::Lane& lane, TMAS::msf_define::RoadMarkStruct& markers) {
    TMAS::msf_define::RoadMarkInfoStruct hmi_road_mark{};
    hmi_road_mark.RoadMark_Type = 0x4;
    hmi_road_mark.Roadmark_ID = lane.track_id;
    hmi_road_mark.RoadMarkHeading = 0;
    MFF_FOR_START (size_t idx = 0; idx < lane.points_3d_x.size(); ++idx) {
        hmi_road_mark.Geometry.emplace_back();
        hmi_road_mark.Geometry.back().x_f = lane.points_3d_x[idx];
        hmi_road_mark.Geometry.back().y_f = lane.points_3d_y[idx];
        hmi_road_mark.Geometry.back().z_f = lane.points_3d_z[idx];
        MFF_FOR_END
    }
    MREG_VAL_SET(cdc_speed_bump_confidence, lane.score);
    MREG_VAL_SET(cdc_speed_bump_distance, lane.stopline_depth);
    markers.RoadMarkArray_.push_back(hmi_road_mark);
}

void FillInHMILaneLines(const maf_perception_interface::Lane& lane, TMAS::msf_define::LaneLineStruct& lines) {
    if (lane.coefficient_bv.empty()) return;
    const auto& ldw = MREG_VAL_GET(adas_status).ldwp.ldw_planning_status;
    const auto& ldp = MREG_VAL_GET(adas_status).ldwp.ldp_planning_status;
    const auto& L_ldp = MREG_VAL_GET(MFF_RTE_LdpMonitorToMFF);
    TMAS::msf_define::LaneInfoStruct hmi_line{};
    hmi_line.Lane_ID_1 = lane.track_id;
    hmi_line.Lane_C0_1 = lane.coefficient_bv[0];
    hmi_line.Lane_C1_1 = lane.coefficient_bv[1];
    hmi_line.Lane_C2_1 = lane.coefficient_bv[2];
    hmi_line.Lane_C3_1 = 0.0;

    hmi_line.Lane_location_1 = lane.index;

    static double cofficient_0_index_right = 0;
    static double cofficient_0_index_left = 0;
    static bool is_bigger_than_1_right = false;
    static bool is_bigger_than_1_left = false;
    const auto& current_timestamp = MREG_VAL_GET(current_timestamp_ms);
    if (lane.index == 1) {
        MFF_LOG_DEBUG("@@@@@@@@@@@@@@ right, last:%f, current:%f, difference: %f.",
                      cofficient_0_index_right, lane.coefficient_bv[0],
                      std::abs(cofficient_0_index_right - lane.coefficient_bv[0]));
        if (std::abs(cofficient_0_index_right - lane.coefficient_bv[0]) > 1) {
            MREG_SET(hmi_lane_timestep_ms_right, current_timestamp);
            is_bigger_than_1_right = true;
        } else if (is_bigger_than_1_right &&
                   (current_timestamp - MREG_VAL_GET(hmi_lane_timestep_ms_right)) > 500) {
            is_bigger_than_1_right = false;
        }
        cofficient_0_index_right = lane.coefficient_bv[0];
    } else if (lane.index == -1) {
        MFF_LOG_DEBUG("@@@@@@@@@@@@@@ left, last:%f, current:%f, difference: %f.",
                      cofficient_0_index_left, lane.coefficient_bv[0],
                      std::abs(cofficient_0_index_left - lane.coefficient_bv[0]));
        if (std::abs(cofficient_0_index_left - lane.coefficient_bv[0]) > 1) {
            MREG_SET(hmi_lane_timestep_ms_left, current_timestamp);
            is_bigger_than_1_left = true;
        } else if (is_bigger_than_1_left &&
                   (current_timestamp - MREG_VAL_GET(hmi_lane_timestep_ms_left)) > 500) {
            is_bigger_than_1_left = false;
        }
        cofficient_0_index_left = lane.coefficient_bv[0];
    }
    // 0x01: white, manual drive
    // 0x02: red, ldw activated
    // 0x03: yellow, acc activated
    // 0x04: blue, pilot activated
    // 0x05: green, NOA activated
    // 0x06: gray, LDP activated
    hmi_line.Lane_color_1 = 0x01;  // by default, it is set to white
    // acc model & pilot model active
    if (lane.index == 1 || lane.index == -1) {
        if (CM(IsCurrentInACCActiveState)()) {
            hmi_line.Lane_color_1 = 0x3;
        } else if (CM(IsCurrentInPilotActiveState)()) {
            hmi_line.Lane_color_1 = 0x4;
        } else if (CM(IsCurrentInHNPActiveState)()) {
            hmi_line.Lane_color_1 = 0x5;
        }

        if (L_ldp->Reserved_19 > 0 &&
            ((is_bigger_than_1_left &&
              (current_timestamp - MREG_VAL_GET(hmi_lane_timestep_ms_left)) < 500) ||
             (is_bigger_than_1_right &&
              (current_timestamp - MREG_VAL_GET(hmi_lane_timestep_ms_left)) < 500))) {
            MFF_LOG_DEBUG("HMI_Lane debounce.");
        }

        else if (L_ldp->Reserved_19 > 0) {
            // Reserved_19 : LDW_LDP_Enbl
            MFF_LOG_DEBUG("L LDP active !!! LDW_LDP_Enbl:%f .", L_ldp->Reserved_19);
            uint8_t ldp_reserved19 = uint8_t(L_ldp->Reserved_19);
            MFF_LOG_DEBUG("L_ldp->Reserved_19:%d.", ldp_reserved19);
            if (ldp_reserved19 == 8 && lane.index == -1) {
                hmi_line.Lane_color_1 = 0x6;
            } else if (ldp_reserved19 == 16 && lane.index == 1) {
                hmi_line.Lane_color_1 = 0x6;
            }
            if (ldp_reserved19 == 2 && lane.index == -1) {
                hmi_line.Lane_color_1 = 0x2;
            } else if (ldp_reserved19 == 4 && lane.index == 1) {
                hmi_line.Lane_color_1 = 0x2;
            }

            //elk
            if (ldp_reserved19 == 32 && lane.index == -1) {
                hmi_line.Lane_color_1 = 0x7;
            } else if (ldp_reserved19 == 64 && lane.index == 1) {
                hmi_line.Lane_color_1 = 0x7;
            }

        } else {
            if (ldp == 1 && lane.index == -1) {
                hmi_line.Lane_color_1 = 0x6;
            } else if (ldp == 2 && lane.index == 1) {
                hmi_line.Lane_color_1 = 0x6;
            }
            if (ldw == 1 && lane.index == -1) {
                hmi_line.Lane_color_1 = 0x2;
            } else if (ldw == 2 && lane.index == 1) {
                hmi_line.Lane_color_1 = 0x2;
            }
        }
    }
    // 0x01 solid, 0x02 dashed
    hmi_line.Lane_MarkerType_1 =
        (lane.lane_type.value == 1 || lane.lane_type.value == 0) ? 0x02 : 0x01;
    hmi_line.Lane_RoadEdge_1 = 1;
    hmi_line.Lane_ViewRangeStart_1 = lane.points_3d_x.back();
    hmi_line.Lane_ViewRangeEnd_1 = lane.points_3d_x.front();
    // below values possibly not used yet
    hmi_line.Lane_ID_2 = lane.track_id;
    hmi_line.Lane_C0_2 = 0.0;
    hmi_line.Lane_C1_2 = 0.0;
    hmi_line.Lane_C2_2 = 0.0;
    hmi_line.Lane_C3_2 = 0.0;
    hmi_line.Lane_color_2 = 1;
    hmi_line.Lane_location_2 = -1;
    hmi_line.Lane_MarkerType_2 = 0x1;
    hmi_line.Lane_RoadEdge_2 = 1;
    hmi_line.Lane_ViewRangeEnd_2 = 0;
    lines.LaneLineArray_.push_back(hmi_line);
}

double GetPolyLaneYCoordinate(const std::vector<float>& coefficients, const double& x) {
    const int dim = coefficients.size();
    double y = 0.0;
    MFF_FOR_START (int idx = int(dim - 1); idx >= 0; --idx) {y = y * x + coefficients[idx];MFF_FOR_END}
    MFF_LOG_DEBUG("GetPolyLaneYCoordinate x:%f, y:%f.", x, y);
    return y;
}

uint64_t GetNearestPoseTimestamp(uint64_t observation_time) {
    const auto& pose_map = MREG_VAL_GET(pose_info).egopose_map;
    uint64_t egopose_timestamp = 0;
    MFF_FOR_START (auto iter = pose_map.begin(); iter != pose_map.end(); ++iter) {
        if (iter->first + kEgoPoseTimestampSearchStep >= observation_time) {
            egopose_timestamp = iter->first;
            break;
        }
        MFF_FOR_END
    }
    if (egopose_timestamp == 0 ||
        (egopose_timestamp >= observation_time && egopose_timestamp - observation_time > 50000)) {
        MFF_LOG_IF(ERROR, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,
            "Cannot find accurate pose data for the given observation time (%lu us - %lu us).",
            egopose_timestamp, observation_time);
        egopose_timestamp = 0;
    }
    return egopose_timestamp;
}

Point3D GetPositionOffsetAtTime(const Point3D& position, uint64_t egopose_timestamp) {
    if (egopose_timestamp == 0) return position;

    const auto& pose_map = MREG_VAL_GET(pose_info).egopose_map;
    // front axle center position in enu
    Point3D front_axle_center_in_ENU = CarToBoot(position, pose_map.rbegin()->first);
    // the nearest egopose position relative to front axle center in car
    return BootToCar(front_axle_center_in_ENU, egopose_timestamp);
}

Point3D GetFrontBumperOffset(uint64_t egopose_timestamp) {
    const auto& veh_param = MREG_VAL_GET(vehicle_param);
    float origin_to_front_bumper =
        veh_param.vehicle_length - veh_param.distance_from_rear_bumper_to_rear_axle;
    const Point3D front_bumper_center{origin_to_front_bumper, 0, 0};
    return GetPositionOffsetAtTime(front_bumper_center, egopose_timestamp);
}

Point3D GetFrontAxelCenterOffset(uint64_t egopose_timestamp) {
    const auto& veh_param = MREG_VAL_GET(vehicle_param);
    const Point3D front_axle_center{veh_param.distance_from_rear_axle_to_front_axle, 0, 0};
    return GetPositionOffsetAtTime(front_axle_center, egopose_timestamp);
}


// return yaw in radian
double GetBoundaryYawAtX(const maf_perception_interface::Lane& lane, double x) {
    if (lane.points_3d_x.size() <= 1 || lane.points_3d_x.back() - lane.points_3d_x[0] < 1.0)
        return 0.0;
    double first_x = x - 0.5;
    double second_x = x + 0.5;
    if (lane.points_3d_x[0] > first_x) {
        first_x = lane.points_3d_x[0];
        second_x = first_x + 1.0;
    }
    if (lane.points_3d_x.back() < second_x) {
        second_x = lane.points_3d_x.back();
        first_x = second_x - 1.0;
    }
    double first_y = GetPolyLaneYCoordinate(lane.coefficient_bv, first_x);
    double second_y = GetPolyLaneYCoordinate(lane.coefficient_bv, second_x);
    return std::atan2(second_y - first_y, second_x - first_x);
}

double GetDistancePointToSegment(const Point3D& point, const Point3D& segment_start,
                                 const Point3D& segment_end) {
    const Point3D start_to_point = point - segment_start;
    const Point3D start_to_end = segment_end - segment_start;
    const double len_sqr = start_to_end.squaredNorm();
    // in case segment_start is very close to segment_end
    // depends on the precision, threshold 0.01 could be too large
    if (len_sqr <= 0.01) return start_to_point.norm();
    // extend the segment to a line, parameterized as 's + t * (e - s)'
    // t is how far along the line segement from start to end
    // for example if t is 0, then it is the segment start itself
    // if t is less than 0 or greater than 1, then the point falls outside of the segment
    // if we project 'point' onto the line, then t shall be: [(p-s)dot(e-s)]/|e-s|^2
    // however we need to restrict t in [0, 1] so it won't go outside of the segment
    const double t =
        std::max(0.0, std::min(1.0, double(start_to_point.dot(start_to_end)) / len_sqr));
    const Point3D projected_point = segment_start + t * start_to_end;
    MFF_LOG_DEBUG(
        "GetDistancePointToSegment: len_sqr=%f, t=%f. x1 =%f, y1=%f, x2=%f, y2=%f, x3=%f, "
        "y3=%f.",
        len_sqr, t, point.x(), point.y(), segment_start.x(), segment_start.y(), segment_end.x(),
        segment_end.y());
    return (point - projected_point).norm();
}

double GetLaneWidthAtX(const maf_perception_interface::Lane& left_lane,
                       const maf_perception_interface::Lane& right_lane, double left_yaw,
                       double right_yaw, double x) {
    // 1. get left and right y cooridnates at x:
    double left_y = GetPolyLaneYCoordinate(left_lane.coefficient_bv, x);
    double right_y = GetPolyLaneYCoordinate(right_lane.coefficient_bv, x);
    double ori_dist = left_y - right_y;

    // negative yaw => turn right => right boundary search backwards, left boundary search forwards
    // positive yaw => turn left => right boundary search forwards, left boundary search backwards
    // 2. calculate distance from left point to right boundary and vice versa
    double right_offset_x = x + ori_dist * std::sin(right_yaw);
    double right_offset_y = GetPolyLaneYCoordinate(right_lane.coefficient_bv, right_offset_x);
    double left_to_right_boundary =
        GetDistancePointToSegment(Point3D(x, left_y, 0.0), Point3D(x, right_y, 0.0),
                                  Point3D(right_offset_x, right_offset_y, 0.0));

    double left_offset_x = x + ori_dist * std::sin(-left_yaw);
    double left_offset_y = GetPolyLaneYCoordinate(left_lane.coefficient_bv, left_offset_x);
    double right_to_left_boundary =
        GetDistancePointToSegment(Point3D(x, right_y, 0.0), Point3D(x, left_y, 0.0),
                                  Point3D(left_offset_x, left_offset_y, 0.0));

    MFF_LOG_DEBUG("ori_dist: %f, left_to_right_boundary: %f, right_to_left_boundary: %f.", ori_dist,
                  left_to_right_boundary, right_to_left_boundary);
    return std::min(left_to_right_boundary, right_to_left_boundary);
}

double GetLaneWidthAtXNew(const maf_landmark::LaneBoundaryNode& left_lane,
                       const maf_landmark::LaneBoundaryNode& right_lane, double left_yaw,
                       double right_yaw, double x) {
    return MFF_MCORE::GetLaneWidthAtXNew(left_lane, right_lane, left_yaw, right_yaw, x);
}

void CheckEgoLaneStatus(const maf_perception_interface::RoadLinePerception& road_lines,
                        uint64_t egopose_timestamp, int left_boundary_idx, int right_boundary_idx,
                        int ego_center_idx) {
    const auto& odd_config = CFG_GET( pilot.odd);
    Point3D front_bumper = GetFrontBumperOffset(egopose_timestamp);
    if (left_boundary_idx == -1 || right_boundary_idx == -1 || ego_center_idx == -1) {
        // In WM process, if one boundary is missing, a reference line will still be deduced,
        // but reported lane width is invalid, so not much useful.
        MFF_LOG_DEBUG("No boundaries detected, at %lu.", road_lines.header.stamp);

        // in case of keeping detecting the abnormal lane in the cross
        MREG_VALMEM_SET(lane_info, abnormal_lane, false);
        MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
        // if no valid boundaries, reset width related check to avoid case mentioned above
        MREG_VALMEM_SET(lane_info, abnormal_width, false);
        MREG_VALMEM_SET(lane_info, abnormal_width_accumulated_length, 0.0);
        return;
    }

    // find valid boundaries
    const float& center_start_x = road_lines.lane_perception.lanes.at(ego_center_idx).points_3d_x[0];
    const auto& left_lane = road_lines.lane_perception.lanes.at(left_boundary_idx);
    const auto& right_lane = road_lines.lane_perception.lanes.at(right_boundary_idx);
    float start_x = std::max(left_lane.points_3d_x[0], right_lane.points_3d_x[0]);
    float end_x = std::min(left_lane.points_3d_x.back(), right_lane.points_3d_x.back());
    MREG_VALMEM_SET(lane_info, lane_end_point_x, end_x);

    MFF_LOG_DEBUG("Boundary check: start:%f,bumper:%f,end:%f, at: %lu.", start_x, front_bumper.x(),
                  end_x, road_lines.header.stamp);
    if (front_bumper.x() - center_start_x >= 0.0 &&
        end_x - front_bumper.x() > odd_config.lane_boundary_missing.min_endpoint_distance_m) {
        MREG_VALMEM_SET(lane_info, lane_boundary_missing, false);
    } else {
        MFF_LOG_DEBUG(
            "Boundary missing (start:%f) before bumper(%f), or len is too short(end:%f), at: %lu.",
            start_x, front_bumper.x(), end_x, road_lines.header.stamp);
        // if not enough boundary, width related check result is probably not that helpful
        MREG_VALMEM_SET(lane_info, abnormal_lane, false);
        MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
        MREG_VALMEM_SET(lane_info, abnormal_width, false);
        MREG_VALMEM_SET(lane_info, abnormal_width_accumulated_length, 0.0);
        MREG_VALMEM_SET(lane_info, lane_boundary_missing, true);
        return;
    }

    // todo: calculate curvature
    MFF_LOG_DEBUG("CheckEgoLaneStatus: starts to check lane status at %lu.",
                  road_lines.header.stamp);
    // Check lane boundary yaw at bumper
    double left_yaw = GetBoundaryYawAtX(left_lane, front_bumper.x());
    double right_yaw = GetBoundaryYawAtX(right_lane, front_bumper.x());
    double abs_yaw_angle = std::max(std::abs(left_yaw), std::abs(right_yaw)) * 180 / M_PI;
    MFF_LOG_DEBUG("CheckEgoLaneStatus: The boundary yaw(abs) is :%f (l:%f, r:%f).", abs_yaw_angle,
                  left_yaw * 180 / M_PI, right_yaw * 180 / M_PI);
    if (abs_yaw_angle > odd_config.relative_angle.max_degree_between_egocar_and_refline) {
        if (!MREG_VALMEM_GET(lane_info, is_angle_offset_overlimit)) {
            MREG_VALMEM_SET(lane_info, angle_offset_overlimit_start_timestamp_ns, NOW_NS);
        }
        MREG_VALMEM_SET(lane_info, is_angle_offset_overlimit, true);
        MFF_LOG_WARN("The lane boundary yaw (in local cooridnate system):%f is over 5 degree!",
                     abs_yaw_angle);
    } else if (MREG_VALMEM_GET(lane_info, is_angle_offset_overlimit)) {
        MREG_VALMEM_SET(lane_info, is_angle_offset_overlimit, false);
    }

    // Calculate lane width at bumper

    double lane_width =
        GetLaneWidthAtX(left_lane, right_lane, left_yaw, right_yaw, front_bumper.x());
    MREG_VALMEM_SET(lane_info, lane_width, lane_width);
    MFF_LOG_DEBUG("CheckEgoLaneStatus: check lane width at bumper: %f.", lane_width);
    // strict before cp, loose after cp
    float max_width = MFF_MCORE::IsStateCpActive(MREG_VAL_GET(current_state))
                          ? odd_config.abnormal_width.max_lane_width_m_after_cp_active
                          : odd_config.abnormal_width.max_lane_width_m_before_cp_active;
    if (lane_width >= odd_config.abnormal_width.min_lane_width_m && lane_width <= max_width) {
        MREG_VALMEM_SET(lane_info, abnormal_width, false);
        MREG_VALMEM_SET(lane_info, abnormal_width_accumulated_length, 0.0);
    } else if (!MREG_VALMEM_GET(lane_info, abnormal_width)) {
        MREG_VALMEM_SET(lane_info, abnormal_width, true);
        MREG_VALMEM_SET(lane_info, abnormal_width_start_timestamp_ns, road_lines.header.stamp);
        MFF_LOG_INFO("Lane width is too narrow or too broad, the width is %f, at %lu.", lane_width,
                     road_lines.header.stamp);
    }

    double ttr_x = std::max(
        odd_config.abnormal_lane.min_ttr_point_x_dis,
        odd_config.abnormal_lane.ttr_width_ratio * MREG_VALMEM_GET(pose_info, current_speed));

    if (ttr_x - end_x <= odd_config.abnormal_lane.tolerent_dis_between_ttr_to_end) {
        double ttr_left_yaw = GetBoundaryYawAtX(left_lane, ttr_x);
        double ttr_right_yaw = GetBoundaryYawAtX(right_lane, ttr_x);
        double ttr_lane_width =
            GetLaneWidthAtX(left_lane, right_lane, ttr_left_yaw, ttr_right_yaw, ttr_x);
        MREG_VALMEM_SET(lane_info, ttr_lane_width, ttr_lane_width);
        MFF_LOG_DEBUG("CheckEgoLaneStatus: check abnormal lane at ttr: %f.", ttr_lane_width);
        if (ttr_lane_width >= odd_config.abnormal_lane.level_1_min_ttr_width_m) {
            MREG_VALMEM_SET(lane_info, abnormal_lane, false);
            MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
        } else if (!MREG_VALMEM_GET(lane_info, abnormal_lane)) {
            MREG_VALMEM_SET(lane_info, abnormal_lane, true);
            MREG_VALMEM_SET(lane_info, abnormal_lane_start_timestamp_ns, road_lines.header.stamp);
            MFF_LOG_INFO(
                "Lane width is shrinking ahead, are we on a merging lane? ttr_lane_width:%f at "
                "%lu.",
                ttr_lane_width, road_lines.header.stamp);
        }
    } else {
        // if detection result is too short, then we skip the check
        MREG_VALMEM_SET(lane_info, abnormal_lane, false);
        MREG_VALMEM_SET(lane_info, abnormal_lane_accumulated_length, 0.0);
        MFF_LOG_INFO("Lane Boundary is too short(%f), and skip abnormal lane check, at %lu.", end_x,
                     road_lines.header.stamp);
    }
    if (ego_center_idx >= 0) {
        MREG_VALMEM_SET(lane_info, distance_to_ego_lane_center_m,
                std::fabs(road_lines.lane_perception.lanes.at(ego_center_idx).coefficient_bv[0]));
    }
}

bool IsTargetLaneStable(const maf_perception_interface::Lane& ego,
                        const maf_perception_interface::Lane& target) {
    if (ego.coefficient_bv.empty() || target.coefficient_bv.empty()) return false;
    const auto& config = CFG_GET(pilot);
    const auto points_x = target.points_3d_x;
    const float line_gap = std::fabs(target.coefficient_bv[0] - ego.coefficient_bv[0]);
    return (points_x.front() < config.max_stable_lane_start_dis &&
            points_x.back() > config.min_stable_lane_end_dis &&
            line_gap > config.min_stable_lane_to_ego_dis &&
            line_gap < config.max_stable_lane_to_ego_dis);
    }

void LaneChangeStatusCheck(
    const std::shared_ptr<maf_perception_interface::RoadLinePerception>& data) {
    // lane_cnt in lanes
    int32_t lane_cnt = -1;
    // key: lane boundary track_id; value: lane boundary index
    std::map<uint32_t, int32_t> boundary_track_id_2_index_map;
    // key: lane boundary index, value: lane boundary track_id
    std::map<int32_t, uint32_t> boundary_index_2_track_id_map;
    // key: left lane boundary index; value: lane index (centeral line represents lane)
    std::map<int32_t, int32_t> left_boundary_2_lane_map;
    // step 1: calc mapping table between lane_index and lane track_id, and mapping table between
    // left_lane_index of center_lane and lane_cnt
    MFF_FOR_START (const auto& lane : data->lane_perception.lanes) {
        // only process result from F50
        if (lane.camera_source.value !=
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_MID ||
            lane.is_failed_3d || lane.points_3d_x.size() != lane.points_3d_y.size())
            continue;
        if (!lane.is_centerline && lane.index != 0) {
            boundary_track_id_2_index_map[lane.track_id] = lane.index;
            boundary_index_2_track_id_map[lane.index] = lane.track_id;
        }
        MFF_FOR_END
    }
    MFF_FOR_START (const auto& lane : data->lane_perception.lanes) {
        lane_cnt++;
        // only process result from F50
        if (lane.camera_source.value !=
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_FRONT_MID ||
            lane.is_failed_3d || lane.points_3d_x.size() != lane.points_3d_y.size())
            continue;
        // ???
        if (lane.is_centerline && lane.index == 0) {
            std::string track_id_str;
            JsonReader reader(data->lane_perception.reserved_infos[lane_cnt], JsonLib::kYYJson);;
            reader.Get("left_lane", track_id_str, std::string("-1"));
            int track_id = std::stoi(track_id_str);
            if (track_id >= 0) {
                left_boundary_2_lane_map[boundary_track_id_2_index_map[track_id]] = lane_cnt;
                if (boundary_track_id_2_index_map[track_id] == -1) {
                    MREG_VALMEM_SET(lane_info, curvature, MFF_MCORE::CalculateLaneCurvature(lane, 20.0));
                }
            }
        }
        MFF_FOR_END
    }

    // debug string, and can be deleted afterwards
    std::string debug_output = "trackid2index:";
    MFF_FOR_START (auto& item : boundary_track_id_2_index_map) {
        debug_output += "(" + std::to_string(item.first) + "," + std::to_string(item.second) + ")";
        MFF_FOR_END
    }
    debug_output += "; index2trackid:";
    MFF_FOR_START (auto& item : boundary_index_2_track_id_map) {
        debug_output += "(" + std::to_string(item.first) + "," + std::to_string(item.second) + ")";
        MFF_FOR_END
    }
    debug_output += "; leftindex2lanecnt:";
    MFF_FOR_START (auto& item : left_boundary_2_lane_map) {
        debug_output += "(" + std::to_string(item.first) + "," + std::to_string(item.second) + ")";
        MFF_FOR_END
    }
    MFF_LOG_DEBUG("lane_cnt:%d, %s.", lane_cnt, debug_output.data());

    // ego center lane: -1 is the left boundary of ego lane
    auto ego_lane = left_boundary_2_lane_map.find(-1);

    // first check left lane whether it is stable or not
    if (ego_lane == left_boundary_2_lane_map.end() ||
        ego_lane == left_boundary_2_lane_map.begin()) {
        // if ego lane not found, or it is the most left lane, then no left lane
        MREG_VALMEM_SET(lane_info, left_lane_detected, false);
        MREG_VALMEM_SET(lane_info, left_lane_failing_timestamp_ns, NOW_NS);
    } else {
        MREG_VALMEM_SET(lane_info, left_lane_detected, true);
        auto left_lane = std::prev(ego_lane);
        const auto& ego = data->lane_perception.lanes[ego_lane->second];
        const auto& left = data->lane_perception.lanes[left_lane->second];
        if (!IsTargetLaneStable(ego, left)) {
            MREG_VALMEM_SET(lane_info, left_lane_failing_timestamp_ns, NOW_NS);
            MFF_LOG_DEBUG(
                "left lane is not stable:x_front:%f, x_back:%f, y_origin:%f; ego y_origin:%f.",
                left.points_3d_x.front(), left.points_3d_x.back(), left.coefficient_bv[0],
                ego.coefficient_bv[0]);
        }
    }

    if (ego_lane == left_boundary_2_lane_map.end() ||
        std::next(ego_lane) == left_boundary_2_lane_map.end()) {
        // if ego lane not found, or its next is the end, then no right lane
        MREG_VALMEM_SET(lane_info, right_lane_detected, false);
        MREG_VALMEM_SET(lane_info, right_lane_failing_timestamp_ns, NOW_NS);
    } else {
        MREG_VALMEM_SET(lane_info, right_lane_detected, true);
        auto right_lane = std::next(ego_lane);
        const auto& ego = data->lane_perception.lanes[ego_lane->second];
        const auto& right = data->lane_perception.lanes[right_lane->second];
        if (!IsTargetLaneStable(ego, right)) {
            MREG_VALMEM_SET(lane_info, right_lane_failing_timestamp_ns, NOW_NS);
            MFF_LOG_DEBUG(
                "right lane is not stable:x_front:%f, x_back:%f, y_origin:%f; ego y_origin:%f.",
                right.points_3d_x.front(), right.points_3d_x.back(), right.coefficient_bv[0],
                ego.coefficient_bv[0]);
        }
    }
}

double CalculateCornerToObjectDistance(
    const Point3D& corner, const maf_perception_interface::PerceptionFusionObjectData& object) {
    // the distance is calculated in a 2D plain, so rotation_matrix applies the same rule
    // this rotate_matrix is how does object car rotate in ego car point of view
    Eigen::Matrix3d rotate_matrix = rollPitchYawToMatrix(0.0, 0.0, object.relative_heading_yaw);
    Point3D object_center = Point3D(object.relative_position.x, object.relative_position.y, 0.0);
    double x_offset = object.shape.length / 2;
    double y_offset = object.shape.width / 2;
    // calculate four corners in ego coordinate system (with rotating)
    // upper left corner
    Point3D point_a = (rotate_matrix * Point3D(x_offset, y_offset, 0.0)).eval() + object_center;
    // upper right corner
    Point3D point_b = (rotate_matrix * Point3D(x_offset, -y_offset, 0.0)).eval() + object_center;
    // lower left corner
    Point3D point_c = (rotate_matrix * Point3D(-x_offset, y_offset, 0.0)).eval() + object_center;
    // lower right corner
    Point3D point_d = (rotate_matrix * Point3D(-x_offset, -y_offset, 0.0)).eval() + object_center;

    double dist_1 = GetDistancePointToSegment(corner, point_a, point_b);
    double dist_2 = GetDistancePointToSegment(corner, point_a, point_c);
    double dist_3 = GetDistancePointToSegment(corner, point_b, point_d);
    double dist_4 = GetDistancePointToSegment(corner, point_c, point_d);
    MFF_LOG_DEBUG("Object %lu - x:%f, y:%f, a:%f, l:%f, w:%f.", object.track_id,
                  object.relative_position.x, object.relative_position.y,
                  object.relative_heading_yaw, object.shape.length, object.shape.width);
    MFF_LOG_DEBUG("Object 4 Corners: fl(%f,%f) - fr(%f,%f) - rl(%f,%f) - rr(%f,%f).", point_a.x(),
                  point_a.y(), point_b.x(), point_b.y(), point_c.x(), point_c.y(), point_d.x(),
                  point_d.y());
    MFF_LOG_DEBUG("Distances are: %f - %f - %f - %f.", dist_1, dist_2, dist_3, dist_4);

    return std::min({dist_1, dist_2, dist_3, dist_4});
}

void MapDistanceToHMIValue(double distance, uint8_t& hmi_val) {
    uint8_t val{0};
    if (distance >= 1.5 && distance < 2.5) {
        val = 3;
    } else if (distance >= 0.5 && distance < 1.5) {
        val = 2;
    } else if (distance < 0.5) {
        val = 1;
    }
    if (val > hmi_val) hmi_val = val;
}

/*
void ProcessCornerCollisionWarning(
    const maf_perception_interface::PerceptionFusionObjectData& object,
    maf_mff_soa::SOA_ObstacleDistStruct& hmi_corners) {
    const auto& veh_config = MREG_VAL_GET(vehicle_param);
    static Point3D ego_left_front{
        veh_config.vehicle_length - veh_config.distance_from_rear_bumper_to_rear_axle,
        veh_config.vehicle_width / 2.0, 0.0};
    static Point3D ego_right_front{
        veh_config.vehicle_length - veh_config.distance_from_rear_bumper_to_rear_axle,
        -veh_config.vehicle_width / 2.0, 0.0};
    static Point3D ego_left_rear{-veh_config.distance_from_rear_bumper_to_rear_axle,
                                 veh_config.vehicle_width / 2.0, 0.0};
    static Point3D ego_right_rear{-veh_config.distance_from_rear_bumper_to_rear_axle,
                                  -veh_config.vehicle_width / 2.0, 0.0};
    static double ego_center_x =
        veh_config.vehicle_length / 2.0 - veh_config.distance_from_rear_bumper_to_rear_axle;
    static double ego_center_y = 0.0;
    if (object.relative_position.x >= ego_center_x && object.relative_position.y >= ego_center_y) {
        double dis = CalculateCornerToObjectDistance(ego_left_front, object);
        MapDistanceToHMIValue(dis, hmi_corners.FrtLeftObstacleDist);
    } else if (object.relative_position.x >= ego_center_x &&
               object.relative_position.y < ego_center_y) {
        double dis = CalculateCornerToObjectDistance(ego_right_front, object);
        MapDistanceToHMIValue(dis, hmi_corners.FrtRightObstacleDist);
    } else if (object.relative_position.x < ego_center_x &&
               object.relative_position.y >= ego_center_y) {
        double dis = CalculateCornerToObjectDistance(ego_left_rear, object);
        MapDistanceToHMIValue(dis, hmi_corners.RearLeftObstacleDist);
    } else if (object.relative_position.x < ego_center_x &&
               object.relative_position.y < ego_center_y) {
        double dis = CalculateCornerToObjectDistance(ego_right_rear, object);
        MapDistanceToHMIValue(dis, hmi_corners.RearRightObstacleDist);
    }
}
*/
void ProcessObjectLaneInfo(const maf_perception_interface::PerceptionFusionObjectData& object) {
    // assuming a normal lane_width
    double lane_width = 3.5;
    double obj_x = object.relative_position.x;
    double obj_y = object.relative_position.y;

    const auto& left = MREG_VAL_GET(left_lanebounday);
    const auto& right = MREG_VAL_GET(right_lanebounday);
    double left_y = GetPolyLaneYCoordinate(left, obj_x);
    double right_y = GetPolyLaneYCoordinate(right, obj_x);
    if (left.size() < 3 && right.size() >= 3) {
        // only right lane boundary
        left_y = right_y + lane_width;
    } else if (right.size() < 3 && left.size() >= 3) {
        // only right lane boundary exists
        right_y = left_y - lane_width;
    } else if (right.size() < 3 && left.size() < 3) {
        // both left and right boundaries don't exist
        left_y = 1.75;
        right_y = -1.75;
    } else {
        // both boundaries exist, then recalculate lane width
        lane_width = left[0] - right[0];
        // sanity check just to filter the extreme cases
        if (lane_width <= 2.0) lane_width = 3.5;
    }

    // right lane => negative y value
    // left lane => positive y value.
    if (obj_y < left_y + lane_width && obj_y >= left_y) {
        // object in left lane
    } else if (obj_y > right_y - lane_width && obj_y <= right_y) {
        // object in right lane
    } else if (obj_y < left_y && obj_y > right_y) {
        // object in ego lane
    }
}

void ClearSpeedLimitOnTurnOrUturn() {
    if (MREG_VAL_GET(drive_slide_window).turn_corner) {
        if (!MREG_VAL_GET(speed_limit_clear_during_turn)) {
            MFF_LOG_INFO("%s: limit normal drive in %f", __FUNCTION__, MREG_VAL_GET(current_timestamp_ms));
            MREG_VAL_SET(speed_limit_clear_during_turn, true);
            MREG_VAL_GET(speed_limits)[SpeedLimitSource::PERCEPTION] = {};
            MREG_VAL_GET(speed_limits)[SpeedLimitSource::SD_MAP] = {};
            MREG_VAL_GET(speed_limits)[SpeedLimitSource::HD_MAP] = {};
            MFF_LOG_INFO("limit clear all speed limit");
        }
    } else if (MREG_VAL_GET(speed_limit_clear_during_turn)){
        MREG_VAL_SET(speed_limit_clear_during_turn, false);
        MFF_LOG_INFO("%s: limit turn corner in %f", __FUNCTION__, MREG_VAL_GET(current_timestamp_ms));
    }
}

void SendNavigationEvent(const std::shared_ptr<TMAS::msf_hmi::SOAInMsg>& soa_input_info) {
    const auto navi_info = soa_input_info->navi_to_mff;
    const auto traf_info = soa_input_info->tra_light_info;
    JsonDoc doc{JsonLib::kYYJson};

    JsonObj current_location{doc};
    current_location.Set("latitude", navi_info.location_struct.Latitude);
    current_location.Set("longitude", navi_info.location_struct.Longitude);

    JsonObj current_road_info{doc};
     (current_road_info.Set("road_class", navi_info.cur_road_info.RoadClass)
                      .Set("road_form", navi_info.cur_road_info.RoadForm)
                      .Set("road_type", navi_info.cur_road_info.RoadType)
                      .Set("main_side_road_status", navi_info.main_side_road)
                      .Set("current_speed_limit", navi_info.lng_brdg_rmnd)
                      .Set("curroad_limit_speed", navi_info.currroad_limit_speed)
                      .Set("road_ownership", navi_info.road_owner_ship));
    

    JsonArr lane_guidance_list{doc};
    MFF_FOR_START (auto& item : navi_info.lane_info_at_next_intscn_arry) {
        lane_guidance_list.PushBack(item.LaneGudcAtNextIntscn_);
        MFF_FOR_END
    }
    JsonArr highlight_lane_list{doc};
    MFF_FOR_START (auto& item : navi_info.lane_info_at_next_intscn_arry) {
        highlight_lane_list.PushBack(item.HghLghtSts_);
        MFF_FOR_END
    }
    JsonObj next_intersection{doc};
    next_intersection.Set("number_of_lanes", navi_info.num_of_lane_of_next_intscn);
    next_intersection.Set("highlight_lane_list", highlight_lane_list);
    next_intersection.Set("lane_guidance_list", lane_guidance_list);



    JsonArr curvature_list{doc};
    JsonArr latitude_list{doc};
    JsonArr longitude_list{doc};
    MFF_FOR_START (auto& item : navi_info.road_curve) {
        curvature_list.PushBack(item.Curve);
        latitude_list.PushBack(item.Location.Latitude);
        longitude_list.PushBack(item.Location.Longitude);
        MFF_FOR_END
    }
    JsonObj road_curve{doc};
    road_curve.Set("curvature_list", curvature_list);
    road_curve.Set("latitude_list", latitude_list);
    road_curve.Set("longitude_list", longitude_list);

    JsonArr sign_type_list{doc};
    JsonArr speed_limit_list{doc};
    JsonArr distance_to_sign_list{doc};
    MFF_FOR_START (auto& item : navi_info.warn_board_sign) {
        sign_type_list.PushBack(item.BoardSignType);
        speed_limit_list.PushBack(item.LimitSpeed);
        distance_to_sign_list.PushBack(item.DistToBoardSign);
        MFF_FOR_END
    }
    JsonObj warning_sign_board{doc};
    warning_sign_board.Set("sign_type_list", sign_type_list);
    warning_sign_board.Set("speed_limit_list", speed_limit_list);
    warning_sign_board.Set("distance_to_sign_list", distance_to_sign_list);

    JsonObj traffic_jam{doc};
    (traffic_jam.Set("status", navi_info.traffic_jam.TrafficJamStatus)
                      .Set("length", navi_info.traffic_jam.TrafficJamDist)
                      .Set("distance_to_jam", navi_info.traffic_jam.DistToTrafficJam));
    MREG_VAL_GET(navi_info_TrafficJam_Status) = navi_info.traffic_jam.TrafficJamStatus;
    MREG_VAL_GET(navi_info_DistToTrafficjam) = navi_info.traffic_jam.DistToTrafficJam;

    JsonArr construction_site_latitude_list{doc};
    JsonArr construction_site_longitude_list{doc};
    MFF_FOR_START (auto& item : navi_info.cnstrctn_crd.CnstrctnCrdList_) {
        construction_site_latitude_list.PushBack(item.Latitude);
        construction_site_longitude_list.PushBack(item.Longitude);
        MFF_FOR_END
    }
    JsonObj construction_site{doc};
    construction_site.Set("status", navi_info.cnstrctn_crd.CnstrctnRmnd_);
    construction_site.Set("latitude_list", construction_site_latitude_list);
    construction_site.Set("longitude_list", construction_site_longitude_list);

    JsonObj speed_limit_camera{doc};
    (speed_limit_camera.Set("speed_limit", navi_info.spd_lmt_ele_eye.SpeedValue)
                      .Set("distance", navi_info.spd_lmt_ele_eye.Dist));

    JsonObj interval_camera{doc};
    (interval_camera.Set("speed_limit", navi_info.interval_camera.SpeedValue)
                      .Set("distance", navi_info.interval_camera.dist)
                      .Set("start_lat", navi_info.interval_camera.Location_start.Latitude)
                      .Set("start_long", navi_info.interval_camera.Location_start.Longitude)
                      .Set("end_lat", navi_info.interval_camera.Location_end.Latitude)
                      .Set("end_long", navi_info.interval_camera.Location_end.Longitude));


    JsonArr traffic_light_list{doc};
    MFF_FOR_START (size_t i = 0 ;i<traf_info.traffic_light.TrafficLightList.size();i++){
        JsonObj traffic_light{doc};
        traffic_light.Set("vehicle_longitude", traf_info.traffic_light.TrafficLightList[i].Vehiclelongitude);
        traffic_light.Set("vehicle_latitude", traf_info.traffic_light.TrafficLightList[i].Vehiclelatitude);
        traffic_light.Set("traffic_light_longitude", traf_info.traffic_light.TrafficLightList[i].Trafficlightlongitude);
        traffic_light.Set("traffic_light_latitude", traf_info.traffic_light.TrafficLightList[i].Trafficlightlatitude);
        traffic_light.Set("traffic_light_type", traf_info.traffic_light.TrafficLightList[i].Trafficlighttype);
        traffic_light.Set("traffic_light_status", traf_info.traffic_light.TrafficLightList[i].Trafficlightstatus);
        traffic_light.Set("remain_time", traf_info.traffic_light.TrafficLightList[i].Remaintime);
        traffic_light_list.PushBack(traffic_light);
        MFF_FOR_END
    }


    JsonObj traffic_light_sts{doc};
    (traffic_light_sts.Set("status", navi_info.traffic_light_sts.status)
                      .Set("dist", navi_info.traffic_light_sts.dist));

    JsonObj navigation_direction{doc};
    (navigation_direction.Set("direction", traf_info.traffic_light.Navigationdirection));

    JsonObj relative_location_on_route{doc};
    relative_location_on_route.Set("link_id", navi_info.unp_link_offset.UNPLinkID);
    relative_location_on_route.Set("link_index", navi_info.unp_link_offset.UNPLinkIndex);
    relative_location_on_route.Set("offset", navi_info.unp_link_offset.UNPLinkOffset);

    uint8_t origin_icon_type_value = 0 ;
    switch(navi_info.guide_action)
    {
        case 0x1:
            origin_icon_type_value = 2;       //左转
            break;
        case 0x2:
            origin_icon_type_value = 3;       //右转
            break;
        case 0x3:
            origin_icon_type_value = 4;       //向左前方行驶
            break;
        case 0x4:
            origin_icon_type_value = 5;       //向右前方行驶
            break;
        case 0x5:
            origin_icon_type_value = 6;       //向左后方行驶
            break;
        case 0x6:
            origin_icon_type_value = 7;       //向右后方行驶
            break;
        case 0x7:
            origin_icon_type_value = 8;       //左转调头
            break;
        case 0x8:
            origin_icon_type_value = 9;       //直行
            break;
        case 0x9:
            origin_icon_type_value = 109;       //前方道路靠左行驶
            break;
        case 0xA:
            origin_icon_type_value = 110;       //前方道路靠右行驶
            break;
        case 0xB:
            origin_icon_type_value = 111;       //三分歧左边行驶
            break;
        case 0xC:
            origin_icon_type_value = 112;       //三分歧中间行驶
            break;
        case 0xD:
            origin_icon_type_value = 113;       //三分歧右边行驶
            break;
        case 0xE:
            origin_icon_type_value = 114;       //两直行靠左
            break;
        case 0xF:
            origin_icon_type_value = 115;       //两直行靠右
            break;
        case 0x10:
            origin_icon_type_value = 116;       //三直行靠左
            break;
        case 0x11:
            origin_icon_type_value = 117;       //三直行靠中间
            break;
        case 0x12:
            origin_icon_type_value = 118;       //三直行靠右
            break;
        case 0x13:
            origin_icon_type_value = 11;       //进入环岛
            break;
        case 0x14:
            origin_icon_type_value = 15;       //目的地
            break;
        default :
            origin_icon_type_value = 0;        //无基本导航动作
            break;
    }
    JsonObj root{doc};
    root.Set("current_location", current_location);
    root.Set("current_road_info", current_road_info);
    root.Set("next_intersection", next_intersection);
    root.Set("road_curve", road_curve);
    root.Set("distance_to_next_guidance", navi_info.navi_dest.eta);    //distance_to_next_guidance  ->> navi_dest.eta
    root.Set("warning_sign_board", warning_sign_board);
    root.Set("distance_to_toll_station", navi_info.toll_station_info.TollStationDist);
    root.Set("distance_to_ramp", navi_info.ramp_rmnd);
    root.Set("traffic_jam", traffic_jam);
    root.Set("tunnel_reminder", navi_info.tunnrl_remind);
    root.Set("construction_site", construction_site);
    root.Set("speed_limit_camera", speed_limit_camera);
    root.Set("interval_camera", interval_camera);
    root.Set("navi_road_direction_of_next_intersection", navi_info.dircn_of_next_intscn);
    root.Set("navi_road_traffic_light_sts", traffic_light_sts);
    root.Set("traffic_light_info", traffic_light_list);
    root.Set("navigation_direction", navigation_direction);
    root.Set("distance_to_destination", navi_info.dist_to_Dsttn);
    root.Set("origin_icon_type",origin_icon_type_value);
    root.Set("relative_location_on_route",relative_location_on_route);
    root.Set("tts_text",navi_info.unp_tts.UNPTextstring.c_str());
    root.Set("tbt_proto", MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Name.c_str());

    MFF_LOG_DEBUG("tbt_proto is set to: %s", MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Name.c_str());
    if(navi_info.unp_off_course == 0){
        root.Set("navi_status", (bool)CM(IsSDRouteSourceFromPad)() ? 1 : navi_info.navi_status);
    } else {
        root.Set("navi_status", 4);
    }

    auto& data_ipd_periodic = MREG_VAL_GET(MFF_RTE_SOADataUpload_Internal).IPD_Periodic;
    data_ipd_periodic.CrntRoadClass = navi_info.cur_road_info.RoadClass;
    // data_ipd_periodic.CrntLoctnRoadCurve = navi_info.road_curve;

    MFF_MCORE::SendNavigationInfo(root.Dump());
    
}

void GetMFFCommitID() {
    std::string mff_commit_file = "/app/m/.trace/system_snapshot.yaml";
    std::ifstream config_file(mff_commit_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load system_snapshot file: %s!", mff_commit_file.c_str());
        return;
    }

    YAML::Node config = YAML::LoadFile(mff_commit_file);
    if (config["modules"]) {
        int count = config["modules"].size();
        MFF_FOR_START (int i = 0; i < count; ++i) {
            if (config["modules"][i]["name"]) {
                auto name = config["modules"][i]["name"].as<std::string>();
                if (name == "MFF" || name == "mff") {
                    if (config["modules"][i]["git_commit"]) {
                        MFF_LOG_INFO("Current MFF commit ID is %s",
                                     config["modules"][i]["git_commit"].as<std::string>().c_str());
                    } else {
                        MFF_LOG_WARN("System_snapshot file lack key [modules][git_commit]!");
                    }
                    if (config["modules"][i]["git_branch"]) {
                        MFF_LOG_INFO("Current MFF branch is %s",
                                     config["modules"][i]["git_branch"].as<std::string>().c_str());
                    } else {
                        MFF_LOG_WARN("System_snapshot file lack key [modules][git_branch]!");
                    }
                    break;
                }
            } else {
                MFF_LOG_WARN("System_snapshot file lack key [modules][name]!");
            }
            MFF_FOR_END
        }
    } else {
        MFF_LOG_WARN("System_snapshot file lack key [modules]!");
    }
}

void GetVehicleParam(std::string vehicle_param_file) {
    auto& vehicle_param_config = MREG_VAL_GET(vehicle_param);
    std::ifstream config_file(vehicle_param_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load the vehicle param from config file: %s!",
                     vehicle_param_file.c_str());
        return;
    }

    YAML::Node config = YAML::LoadFile(vehicle_param_file);
    if (config["param"]) {
        if (config["param"]["vehicle_length"]) {
            vehicle_param_config.vehicle_length = config["param"]["vehicle_length"].as<double>();
        }
        if (config["param"]["vehicle_width"]) {
            vehicle_param_config.vehicle_width = config["param"]["vehicle_width"].as<double>();
        }
        if (config["param"]["distance_from_rear_bumper_to_rear_axle"]) {
            vehicle_param_config.distance_from_rear_bumper_to_rear_axle =
                config["param"]["distance_from_rear_bumper_to_rear_axle"].as<double>();
        }
        if (config["param"]["distance_from_front_bumper_to_front_axle"]) {
            vehicle_param_config.distance_from_front_bumper_to_front_axle =
                config["param"]["distance_from_front_bumper_to_front_axle"].as<double>();
        }
        if (config["param"]["wheel_radius_rear_left"]) {
            vehicle_param_config.wheel_radius_rear_left =
                config["param"]["wheel_radius_rear_left"].as<double>();
        }
        if (config["param"]["wheel_radius_rear_right"]) {
            vehicle_param_config.wheel_radius_rear_right =
                config["param"]["wheel_radius_rear_right"].as<double>();
        }
        vehicle_param_config.distance_from_rear_axle_to_front_axle =
            vehicle_param_config.vehicle_length -
            (vehicle_param_config.distance_from_rear_bumper_to_rear_axle +
             vehicle_param_config.distance_from_front_bumper_to_front_axle);
    }

    MFF_LOG_INFO(
        "Vehicle Param Get : vehicle_length:%f,vehicle_width:%f,rr_dis:%f,ff_dis:%f,rf_dis:%f, wheel_radius_rear_left:%f, wheel_radius_rear_right:%f.",
        vehicle_param_config.vehicle_length, vehicle_param_config.vehicle_width,
        vehicle_param_config.distance_from_rear_bumper_to_rear_axle,
        vehicle_param_config.distance_from_front_bumper_to_front_axle,
        vehicle_param_config.distance_from_rear_axle_to_front_axle,
        vehicle_param_config.wheel_radius_rear_left,
        vehicle_param_config.wheel_radius_rear_right);
}

void GetWheelParam(std::string wheel_param_file) {
    auto& wheel_param_config = MREG_VAL_GET(wheel_param);
    std::ifstream config_file(wheel_param_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load the wheel param from config file: %s!", wheel_param_file.c_str());
        return;
    }

    YAML::Node config = YAML::LoadFile(wheel_param_file);
    if (config["wheel_radius_front_left"]) {
        wheel_param_config.wheel_radius_front_left = config["wheel_radius_front_left"].as<double>();
    }
    if (config["wheel_radius_front_right"]) {
        wheel_param_config.wheel_radius_front_right = config["wheel_radius_front_right"].as<double>();
    }

    if (config["wheel_radius_rear_left"]) {
        wheel_param_config.wheel_radius_rear_left = config["wheel_radius_rear_left"].as<double>();
    }
    if (config["wheel_radius_rear_right"]) {
        wheel_param_config.wheel_radius_rear_right = config["wheel_radius_rear_right"].as<double>();
    }

    MFF_LOG_INFO(
        "Wheel Param Get : wheel_radius_front_left:%f, wheel_radius_front_right:%f, wheel_radius_rear_left:%f,wheel_radius_rear_right:%f.",
        wheel_param_config.wheel_radius_front_left, wheel_param_config.wheel_radius_front_right,
        wheel_param_config.wheel_radius_rear_left, wheel_param_config.wheel_radius_rear_right);
}

uint64_t GetLidarLastCalibTimestampSec(std::string lidar_calib_result_file) {
    uint64_t utc_timestamp_sec = static_cast<uint64_t>(MREG_VAL_GET(current_timestamp_s));
    std::ifstream config_file(lidar_calib_result_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load the lidar calib result from config file: %s!",
                     lidar_calib_result_file.c_str());
        return utc_timestamp_sec;
    }

    YAML::Node config = YAML::LoadFile(lidar_calib_result_file);
    if (config["MLC_calib_date"]) {
        std::string utc_timestamp_str = config["MLC_calib_date"].as<std::string>();
        utc_timestamp_sec = LidarCalibSecToUnixTimestamp(utc_timestamp_str) == (uint64_t)-1 ? utc_timestamp_sec : LidarCalibSecToUnixTimestamp(utc_timestamp_str);
        MFF_LOG_INFO("utc_timestamp_str is %s, utc_timestamp_sec is %ld", utc_timestamp_str.c_str(), utc_timestamp_sec);
    }

    return utc_timestamp_sec;
}
void ResetPowerDownResettableConfig(std::string config_file_path){
    auto& reader = MREG_VAL_GET(powerdown_resettable_config_mjson);
    // write default time_distance to config_file_path
    mjson::Json::object resettable_config_info{};
    resettable_config_info["time_distance"] = 2;  // default time_distance level 4
    resettable_config_info["confirm_lane_change_switch"] = "OFF";   // default confirm_lane_change_status OFF
    resettable_config_info["regula_speed_fixed"] = 0;
    resettable_config_info["regula_speed_per"] = 0;
    resettable_config_info["regula_speed_mode"] = 0;
    resettable_config_info["is_mph_used"] = "OFF";
    resettable_config_info["fcta_sts"] = 1;
    resettable_config_info["default_enter_lpnp"] = "OFF";
    reader = mjson::Reader((mjson::Json)resettable_config_info);
    MFF_LOG_INFO("[MFF] => ============================ Fixed ============================");
    std::string resettable_config = ((mjson::Json)resettable_config_info).dump();
    std::ofstream resettable_config_file(config_file_path);
    resettable_config_file << resettable_config;
    resettable_config_file.flush();
    resettable_config_file.close();
}

void GetPowerDownResettableConfig(std::string config_file_path) {
    MFF_LOG_INFO("[MFF] Start  GetPowerDownResettableConfig !!!!!");
    std::ifstream cf_stream{config_file_path};
    auto& reader = MREG_VAL_GET(powerdown_resettable_config_mjson);
    if (!cf_stream.good()) {
        // get directory from config_file_path
        const size_t last_slash_idx = config_file_path.find_last_of('/');
        std::string file_path =
            std::string::npos != last_slash_idx ? config_file_path.substr(0, last_slash_idx) : "";
        // mkdir dir
        std::istringstream path_stream(file_path);
        std::string dir_path = "/";
        std::string dir;
        while (std::getline(path_stream, dir, '/')) {
            dir_path += dir + std::string("/");
            if (access(dir_path.c_str(), F_OK | W_OK | R_OK) == -1) {
                bool res = mkdir(dir_path.c_str(), S_IRWXU | S_IRGRP | S_IROTH);
                if (!res) {
                    MFF_LOG_ERROR("[MFF] %s =>create directory failed!", __FUNCTION__);
                    break;
                }
            }
        }
        ResetPowerDownResettableConfig(config_file_path);
        return;
    }
    std::string cf_string((std::istreambuf_iterator<char>(cf_stream)),
                          (std::istreambuf_iterator<char>()));
    std::string error = "";
    mjson::Json json = mjson::Json::parse(cf_string, error);
    if (!error.empty()) {
        MFF_LOG_ERROR("[MFF] %s =>parse resettable config failed : %s!", __FUNCTION__,
                      error.c_str());
        ResetPowerDownResettableConfig(config_file_path);
        return;
    }
    bool json_file_ok = false;
    if (!json.has_key("time_distance")) {
        json["time_distance"] = 2;
        // MREG_VAL_GET(cruise_time_distance_widget)->SetCruiseTimeDistanceByPersistIndex(2); //此时SystemInit已被调用
        MREG_VAL_SET(cruise_time_distance, 2);
    } else {
        json_file_ok = true;
        MREG_VAL_SET(cruise_time_distance, static_cast<uint8_t>(json["time_distance"].int_value()));
        MFF_LOG_INFO("GetPowerDownResettableConfig time disatance:%d.",
                     MREG_VAL_GET(cruise_time_distance));
    }

    if (!json.has_key("fcta_sts")) {
        json["fcta_sts"] = 1;
        MREG_VAL_SET(cur_fcta_sts, 1);
    } else {
        json_file_ok = true;
        MREG_VAL_SET(cur_fcta_sts, static_cast<uint8_t>(json["fcta_sts"].int_value()));
        MFF_LOG_INFO("GetPowerDownResettableConfig fctasts:%d.",
                     MREG_VAL_GET(cur_fcta_sts));
    }

    if (!json.has_key("regula_speed_fixed")) {
        json["regula_speed_fixed"] = 0;
    } else {
        json_file_ok = true;
        auto &regulaSpeed_fixed = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Fixed;
        regulaSpeed_fixed = static_cast<uint8_t>(json["regula_speed_fixed"].int_value());
        MFF_LOG_INFO("GetPowerDownResettableConfig fixed :%d.",regulaSpeed_fixed);
    }
    if (!json.has_key("regula_speed_per")) {
        json["regula_speed_per"] = 0;
    } else {
        json_file_ok = true;
        auto &regulaSpeed_per = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Per;
        regulaSpeed_per = static_cast<uint8_t>(json["regula_speed_per"].int_value());
        MFF_LOG_INFO("GetPowerDownResettableConfig Per :%d.",regulaSpeed_per);
    }
    if (!json.has_key("regula_speed_mode")) {
        json["regula_speed_mode"] = 0;
    } else {
        json_file_ok = true;
        auto &regulaSpeed_mode = MREG_VAL_GET(MFF_RTE_SOARegulaSpeed_Internal)->Mode;
        regulaSpeed_mode = static_cast<uint8_t>(json["regula_speed_mode"].int_value());
        MFF_LOG_INFO("GetPowerDownResettableConfig mode :%d.",regulaSpeed_mode);
    }
    if (!json.has_key("confirm_lane_change_switch")) {
        json["confirm_lane_change_switch"] = "OFF";
    } else {
        json_file_ok = true;
        if ("OFF" == json["confirm_lane_change_switch"].string_value()) {
            MREG_VAL_SET(confirm_lane_change_opened, false);
        } else if("ON" == json["confirm_lane_change_switch"].string_value()) {
            MREG_VAL_SET(confirm_lane_change_opened, true);
        }
    }
    if (!json.has_key("is_mph_used")) {
        json["is_mph_used"] = "OFF";
    } else {
        json_file_ok = true;
        if ("OFF" == json["is_mph_used"].string_value()) {
            MREG_VAL_SET(is_mph_used, false);
        } else if ("ON" == json["is_mph_used"].string_value()){
            MREG_VAL_SET(is_mph_used, true);
        }
    }

    if (!json.has_key("default_enter_lpnp")) {
        json["default_enter_lpnp"] = "OFF";
    } else {
        json_file_ok = true;
        if ("OFF" == json["default_enter_lpnp"].string_value()) {
            MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
        } else if ("ON" == json["default_enter_lpnp"].string_value()) {
            MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, true);
        }
        MFF_LOG_INFO("GetPowerDownResettableConfig default_enter_lpnp :%d.",MREG_VALMEM_GET(lpnp_data, default_enter_lpnp));
    }

    if(!json_file_ok) {
        MFF_LOG_ERROR("[MFF] File has not any of all keys!!!");
        ResetPowerDownResettableConfig(config_file_path);
    } else {
        reader = mjson::Reader(json);
    }

}


void GetLPNPReferencePoint(std::string config_file_path) {
    MFF_LOG_INFO("[MFF] Start  GetLPNPReferencePoint !!!!!");
    std::ifstream cf_stream{config_file_path};
    if (!cf_stream.good()) {
        // get directory from config_file_path
        const size_t last_slash_idx = config_file_path.find_last_of('/');
        std::string file_path =
            std::string::npos != last_slash_idx ? config_file_path.substr(0, last_slash_idx) : "";
        // mkdir dir
        std::istringstream path_stream(file_path);
        std::string dir_path = "/";
        std::string dir;
        while (std::getline(path_stream, dir, '/')) {
            dir_path += dir + std::string("/");
            if (access(dir_path.c_str(), F_OK | W_OK | R_OK) == -1) {
                bool res = mkdir(dir_path.c_str(), S_IRWXU | S_IRGRP | S_IROTH);
                if (!res) {
                    MFF_LOG_ERROR("[MFF] %s =>create directory failed!", __FUNCTION__);
                    break;
                }
            }
        }
        MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
        SetParkingLotReferencePointWithJson(MREG_VAL_GET(lpnp_mapping_reference_point));
        return;
    }
    std::string cf_string((std::istreambuf_iterator<char>(cf_stream)),
                          (std::istreambuf_iterator<char>()));
    std::string error = "";
    mjson::Json json = mjson::Json::parse(cf_string, error);
    if (!error.empty()) {
        MFF_LOG_ERROR("[MFF] %s =>parse lpnp reference point failed : %s!", __FUNCTION__,
                      error.c_str());
        MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
        SetParkingLotReferencePointWithJson(MREG_VAL_GET(lpnp_mapping_reference_point));
        return;
    }
    MFF_LOG_INFO("GetLPNPReferencePoint: %s.", cf_string.c_str());
    JsonReader reader(cf_string, JsonLib::kYYJson);
    if(IsLPNPReferencePointInJsonKeyValid(reader)){
        auto& reference_point = MREG_VAL_GET(lpnp_mapping_reference_point);
        reader.Get<double>("position.position_global_longitude", reference_point.position.position_global.longitude);
        reader.Get<double>("position.position_global_latitude", reference_point.position.position_global.latitude);
        reader.Get<double>("position.position_global_altitude", reference_point.position.position_global.altitude);
        reader.Get<uint8_t>("position.available", reference_point.position.available);
        reader.Get<double>("orientation.euler_global_yaw", reference_point.orientation.euler_global.yaw);
        reader.Get<double>("orientation.quaternion_global_w", reference_point.orientation.quaternion_global.w);
        reader.Get<double>("orientation.quaternion_global_z", reference_point.orientation.quaternion_global.z);
        reader.Get<uint8_t>("orientation.available", reference_point.orientation.available);
        reader.Get<uint64_t>("meta.timestamp_us", reference_point.meta.timestamp_us);
        reader.Get<uint64_t>("meta.seq", reference_point.meta.seq);
        MFF_LOG_INFO("%s: longitude = %.10lf, latitude = %.10lf, altitude = %.10lf", __FUNCTION__,
                 reference_point.position.position_global.longitude,
                 reference_point.position.position_global.latitude,
                 reference_point.position.position_global.altitude);
        if(reference_point.position.position_global.longitude < 0.1){
            MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
            MFF_LOG_INFO("Invalid position. abort default lpnp.");
        }
    }else{
        MREG_VALMEM_SET(lpnp_data, default_enter_lpnp, false);
        SetParkingLotReferencePointWithJson(MREG_VAL_GET(lpnp_mapping_reference_point));
    }
}


bool IsLPNPReferencePointInJsonKeyValid(JsonReader json){
    if( json.HasKey("position.position_global_longitude") && json.HasKey("position.position_global_latitude") &&
        json.HasKey("position.position_global_altitude") && json.HasKey("position.available") &&
        json.HasKey("orientation.euler_global_yaw") && json.HasKey("orientation.quaternion_global_w") &&
        json.HasKey("orientation.quaternion_global_z") && json.HasKey("orientation.available") &&
        json.HasKey("meta.timestamp_us") && json.HasKey("meta.seq")){
            return true;
    }else{
        MFF_LOG_INFO("Keys in LPNPReferencePoint json file is invalid.");
        return false;
    }
}

bool LoadVehicleVariantConfiguration(std::string config_file_path) {
    std::ifstream cf_stream(config_file_path);
    auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);

    if (!cf_stream.good()) {
        MFF_LOG_WARN("Can't load the vehicle param from config file: %s!",
                     config_file_path.c_str());
        // use env_variable to distinguish amce and bcar
        char* msd_car_name = getenv("MSD_CAR_NAME");
        if (!msd_car_name) {
            MFF_LOG_ERROR("MFF: can't get MSD_CAR_NAME env variable!");
            char msd_car_name_default[] = "LAMCE";
            msd_car_name = msd_car_name_default;
        }
        if (!strcmp(msd_car_name, "LS7")) {
            vehicle_variant_config.CE_14 = 2;
        }
        if (!strcmp(msd_car_name, "LAMCE")) {
            vehicle_variant_config.CE_14 = 3;
        }
        return false;
    }
    std::string cf_string((std::istreambuf_iterator<char>(cf_stream)),
                          (std::istreambuf_iterator<char>()));

    JsonReader reader(cf_string, JsonLib::kYYJson);;
    reader.Get("CE10", vehicle_variant_config.CE_10);

    reader.Get("CE11", vehicle_variant_config.CE_11);

    reader.Get("CE12", vehicle_variant_config.CE_12);

    reader.Get("CE14", vehicle_variant_config.CE_14);

    reader.Get("CE17", vehicle_variant_config.CE_17);

    reader.Get("CE1B", vehicle_variant_config.CE_1B);

    if (vehicle_variant_config.CE_14 == 0) {
        char* msd_car_name = getenv("MSD_CAR_NAME");
        if (!msd_car_name) {
            MFF_LOG_ERROR("MFF: can't get MSD_CAR_NAME env variable!");
            char msd_car_name_default[] = "LS7";
            msd_car_name = msd_car_name_default;
        }
        if (!strcmp(msd_car_name, "LS7")) {
            vehicle_variant_config.CE_14 = 2;  // bcar
        }
        if (!strcmp(msd_car_name, "LAMCE")) {
            vehicle_variant_config.CE_14 = 3;  // amce
        }
    }

    if (vehicle_variant_config.CE_14 == 0) {
        if (vehicle_variant_config.CE_11 == 1) {
            vehicle_variant_config.CE_14 = 2;  // bcar
        } else {
            vehicle_variant_config.CE_14 = 3;  // amce
        }
    }

    if(0x2 == vehicle_variant_config.CE_14 || 0x6 == vehicle_variant_config.CE_14 ||
       0x7 == vehicle_variant_config.CE_14 || 0x13 == vehicle_variant_config.CE_14){
        MREG_VAL_GET(current_car_type) = static_cast<uint8_t>(CarType::S11L);
    }else if(0x3 == vehicle_variant_config.CE_14 || 0x8 == vehicle_variant_config.CE_14 ||
             0x9 == vehicle_variant_config.CE_14 || 0xB == vehicle_variant_config.CE_14){
        MREG_VAL_GET(current_car_type) = static_cast<uint8_t>(CarType::P11L);
    }else if(0x4 == vehicle_variant_config.CE_14 || 0xC == vehicle_variant_config.CE_14 ||
             0xD == vehicle_variant_config.CE_14 || 0xE == vehicle_variant_config.CE_14){
        MREG_VAL_GET(current_car_type) = static_cast<uint8_t>(CarType::S12L);
    }else if(0x5 == vehicle_variant_config.CE_14 || 0x10 == vehicle_variant_config.CE_14 ||
             0x11 == vehicle_variant_config.CE_14 || 0x14 == vehicle_variant_config.CE_14 ){
        MREG_VAL_GET(current_car_type) = static_cast<uint8_t>(CarType::P12L);
    }else{
        MREG_VAL_GET(current_car_type) = static_cast<uint8_t>(CarType::S12L);
    }
    MREG_VAL_GET(current_ce_14) = vehicle_variant_config.CE_14;

    // modify speed for AM3
    if(0xB == vehicle_variant_config.CE_14){
        MREG_VALMEM_GET(mff_config, pilot).max_func_speed_kph_before_active = MREG_VALMEM_GET(mff_config, pilot).am3_max_func_speed_kph_before_active;
        MREG_VALMEM_GET(mff_config, pilot).max_func_speed_kph_after_active = MREG_VALMEM_GET(mff_config, pilot).am3_max_func_speed_kph_after_active;
        MREG_VALMEM_GET(mff_config, pilot).over_speed_warning_kph = MREG_VALMEM_GET(mff_config, pilot).am3_over_speed_warning_kph;
        MREG_VALMEM_GET(mff_config, pilot).max_cruise_speed_kph = MREG_VALMEM_GET(mff_config, pilot).am3_max_cruise_speed_kph;

        MFF_LOG_INFO("AM3 max_func_speed_kph_before_active:%ld,max_func_speed_kph_after_active:%ld,over_speed_warning_kph:%ld,max_cruise_speed_kph:%ld",
                     MREG_VALMEM_GET(mff_config, pilot).max_func_speed_kph_before_active,
                     MREG_VALMEM_GET(mff_config, pilot).max_func_speed_kph_after_active,
                     MREG_VALMEM_GET(mff_config, pilot).over_speed_warning_kph,
                     MREG_VALMEM_GET(mff_config, pilot).max_cruise_speed_kph
        )

    }


    MFF_LOG_INFO(
        "VehicleVariantConfiguration,CE_10:%d,CE_11:%d,CE_12:%d,CE_14:%d,CE_17:%d,CE_1B:%d",
        vehicle_variant_config.CE_10, vehicle_variant_config.CE_11, vehicle_variant_config.CE_12,
        vehicle_variant_config.CE_14, vehicle_variant_config.CE_17, vehicle_variant_config.CE_1B);
    vehicle_variant_config.load_sucess = true;
    return true;
}

void GetMFFMonitor(std::string mff_monitor_file) {
    auto& ct_flag = MREG_VAL_GET(mff_ct_flag);
    std::ifstream config_file(mff_monitor_file);
    if (!config_file.good()) {
        MFF_LOG_WARN("Can't load the vehicle param from config file: %s!",
                     mff_monitor_file.c_str());
        return;
    }

    YAML::Node config = YAML::LoadFile(mff_monitor_file);
    if (config["sysmanager"]) {
        if (config["sysmanager"]["CT_Flag"]) {
            ct_flag = config["sysmanager"]["CT_Flag"].as<int>();
        }
    }

    MFF_LOG_INFO("MFF CT Flag : mff_ct_flag:%d.", static_cast<uint8_t>(ct_flag));
}



uint8_t GetTrafficLightChangeStatus(uint64_t &timeStamp,uint8_t &last_status,uint8_t status,bool &is_yellowTored)
{
    if(is_yellowTored && status == 0){
        is_yellowTored = false;
        timeStamp = 0;
    }
    if((last_status == 0x04 || last_status == 0x06) && (status == 0x03 || status == 0x05)){
        timeStamp =NOW_S;
        is_yellowTored = true;
    }
    if(NOW_S - timeStamp >= 3 && (status == 0x03 || status == 0x05) && timeStamp != 0){
        is_yellowTored = false;
        timeStamp = 0;
        return 0x02;
    }
    MFF_LOG_DEBUG("GetTrafficLightChangeStatus NOW_S(%f) - timeStamp(%ld)",NOW_S,timeStamp);
    if(!is_yellowTored){
        //绿灯跳转只能是黄灯
        if((last_status == 0x04 || last_status == 0x06) && last_status != status && status!=0){
            return 0x03;
        }else if(last_status == 0x02 && (status== 0x03 || status== 0x05)){
            return 0x02;//红灯不能跳黄灯,调黄灯维持红灯
        }else{
            return status;
        }
    }
    return status;
};

//SOA                                       IPD
// 0x0=Unknow status            TRAFFIC_LIGHT_STATUS_UNKNOWN
// 0x1=Always off               TRAFFIC_LIGHT_STATUS_OFF
// 0x2=Always red               TRAFFIC_LIGHT_STATUS_RED
// 0x3=Always yellow            TRAFFIC_LIGHT_STATUS_YELLOW
// 0x4=Always green             TRAFFIC_LIGHT_STATUS_GREEN
// 0x5=Yellow blinking          TRAFFIC_LIGHT_STATUS_YELLOW_BLINKING
// 0x6=Green blinking           TRAFFIC_LIGHT_STATUS_GREEN_BLINKING
// 0x7=Red blinking             TRAFFIC_LIGHT_STATUS_RED_BLINKING
// 0x8=Other status             TRAFFIC_LIGHT_STATUS_OTHER
uint8_t GetSoaTrafficLightStatus(const maf_perception_interface::TrafficLightStatusEnum& light){
    uint8_t result{};
    switch (light.value) {
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN:
            result = 0x0;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_OFF:
            result = 0x1;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED:
            result = 0x2;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW:
            result = 0x3;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN:
            result = 0x4;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW_BLINKING:
            result = 0x5;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN_BLINKING:
            result = 0x6;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED_BLINKING:
            result = 0x7;
            break;
        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_OTHER:
            result = 0x8;
            break;
        default:
            result = 0x0;
            break;
    }
    return result;
}

void ProcessTrafficLight(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data)
{
    std::string occlusion = "occlusion";
    auto trafficlightsingleframe = data ->traffic_light_perception_result.physical_traffic_light_single_frame;
    MFF_FOR_START (size_t i = 0;i< trafficlightsingleframe.size();i++){
        if(trafficlightsingleframe[i].reserved_info.compare(occlusion)){
            MREG_VALMEM_SET(start_stop_reminder_report,is_traffic_light_occlusion, 0);
        } else{
            MREG_VALMEM_SET(start_stop_reminder_report,is_traffic_light_occlusion, 1);
            MFF_LOG_INFO("set is_traffic_light_occlusion 1");
            break;
        }
        MFF_FOR_END
    }
    bool get_traffic_light = false;
    if(data -> available){
        MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
            if((iter.pattern.value == maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW ||
                iter.pattern.value == maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW ||
                iter.pattern.value == maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW ||
                iter.pattern.value == maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_UTURN) &&
               (iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED ||
                iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW ||
                iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN ||
                iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW_BLINKING ||
                iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN_BLINKING)){
                    get_traffic_light = true;
                    MFF_LOG_DEBUG("ProcessTrafficLight, get traffic light. pattern:%d. status:%d.",
                                static_cast<uint8_t>(iter.pattern.value),static_cast<uint8_t>(iter.status.value));
                    break;
            }
            MFF_FOR_END
        }
    }

    bool has_straight_light = false;
    MREG_VALMEM_SET(start_msg_info, current_red_light, false);
    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW ||
            iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_SOLID_CIRCLE){
            if((iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN) &&
                MREG_VALMEM_GET(start_msg_info, pre_straight_red_light) && CM(IsVehicleStationary)()){
                MREG_VALMEM_SET(start_msg_info, red_to_green, true);
                MREG_VALMEM_SET(start_msg_info, red_to_green_start_timestamp_ns, NOW_NS);
                MFF_LOG_INFO("Traffic light turns from red to green when vehicle is stationary. timestamp_ns:%lu.",
                            MREG_VALMEM_GET(start_msg_info, red_to_green_start_timestamp_ns));
            }
            if(iter.status.value == maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED){
                MREG_VALMEM_SET(start_msg_info, current_red_light, true);
                MREG_VALMEM_SET(start_msg_info, pre_straight_red_light, true);
                MREG_VALMEM_SET(start_msg_info, red_to_green, false);
            }else{
                MREG_VALMEM_SET(start_msg_info, pre_straight_red_light, false);
            }
            has_straight_light = true;
        }
        MFF_FOR_END
    }
    if(!has_straight_light){
        MREG_VALMEM_SET(start_msg_info, pre_straight_red_light, false);
    }

    MREG_VALMEM_GET(SilentParking, get_traffic_light) = get_traffic_light;
    auto &traffic_hight=MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_traffic_light;
    traffic_hight.TrafficLightArray_.clear();
    traffic_hight.TrafficLightArray_={{},{},{}};
    uint8_t trafficlight_delay_ms = CFG_GET(rollback.trafficlight_delay_ms);
    const auto &status = MREG_VAL_GET(unp_planning_info).intersection_passing_direction;
    auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW)
        {
            static bool is_left_ylowTored =false;
            static uint64_t left_timestamp = 0;//误检目标
            static uint64_t left_delay_timestamp = 0; //目标丢失延时显示
            static uint8_t left_status = 0;
            TMAS::msf_define::TrafficLightInfoStruct traffic;
            uint8_t traffic_light_left_sts = GetSoaTrafficLightStatus(iter.status);
            traffic.Status=GetTrafficLightChangeStatus(left_timestamp,left_status,traffic_light_left_sts,is_left_ylowTored);
            if(NOW_S - left_delay_timestamp <=trafficlight_delay_ms && traffic.Status == 0 && left_status != 0){
                traffic.Status = left_status;
            }else{
                left_delay_timestamp = NOW_S;
            }
            if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))){
                traffic.is_Current_Lane = (status == 4 || status == 8  ? 0x00 : 0x01);
                if(traffic.is_Current_Lane == 0){
                    traffic.Pattern = 0x1;
                }else{
                    traffic.Pattern = 0x0;
                }
            }else{
                traffic.Pattern = 0x1;
            }
            traffic.TimeCount=iter.duration;
            traffic.Trafficlightdisplayform = 2;
            traffic_hight.TrafficLightArray_[0]=traffic;
            left_status = traffic.Status;
        }
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW ||
        iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_SOLID_CIRCLE)
        {
            static bool is_up_ylowTored =false;
            static uint64_t up_timestamp = 0;
            static uint64_t up_delay_timestamp = 0; //目标丢失延时显示
            static uint8_t up_status = 0;
            uint8_t traffic_light_up_sts = GetSoaTrafficLightStatus(iter.status);
            TMAS::msf_define::TrafficLightInfoStruct traffic;
            traffic.Status=GetTrafficLightChangeStatus(up_timestamp,up_status,traffic_light_up_sts,is_up_ylowTored);
            if(NOW_S - up_delay_timestamp <=trafficlight_delay_ms && traffic.Status == 0 && up_status != 0){
                traffic.Status = up_status;
            }else{
                up_delay_timestamp = NOW_S;
            }
            if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))){
                traffic.is_Current_Lane = (status == 1 ? 0x00 : 0x01);
                if(traffic.is_Current_Lane == 0){
                    traffic.Pattern = 3;
                }else{
                    traffic.Pattern = 0;
                }
            }else{
                traffic.Pattern = 0x3;
            }
             if(MREG_VAL_GET(debounce_strategy_manager)["Manual_Red_Light_Warning_Keep"] && 
                (vehicle_variant_config.CE_14 == 0X14 || vehicle_variant_config.CE_14 == 0X15 
                || vehicle_variant_config.CE_14 == 0X16 || vehicle_variant_config.CE_14 == 0X17 || vehicle_variant_config.CE_14 == 0X18)){
                traffic.Status = 7;
                MFF_LOG_INFO("set traffic.Status  7");
            }


            traffic.TimeCount=iter.duration;
            traffic.Trafficlightdisplayform = 2;
            traffic_hight.TrafficLightArray_[1]=traffic;
            up_status = traffic.Status;
        }
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW)
        {
           static bool is_right_ylowTored =false;
            static uint64_t right_timestamp = 0;
            static uint64_t right_delay_timestamp = 0; //目标丢失延时显示
            static uint8_t right_status = 0;
            uint8_t traffic_light_right_sts = GetSoaTrafficLightStatus(iter.status);
            TMAS::msf_define::TrafficLightInfoStruct traffic;
            traffic.Status=GetTrafficLightChangeStatus(right_timestamp,right_status,traffic_light_right_sts,is_right_ylowTored);
            if(NOW_S - right_delay_timestamp <=trafficlight_delay_ms && traffic.Status == 0 && right_status != 0){
                traffic.Status = right_status;
            }else{
                right_delay_timestamp = NOW_S;
            }
            if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))){
                traffic.is_Current_Lane = (status == 2 ? 0x00 : 0x01);
                if(traffic.is_Current_Lane == 0){
                    traffic.Pattern = 2;
                }else{
                    traffic.Pattern = 0;
                }
            }else{
                traffic.Pattern = 0x2;
            }
            traffic.Trafficlightdisplayform = 2;
            traffic.TimeCount=iter.duration;
            traffic.Trafficlightdisplayform = 0x2;
            traffic_hight.TrafficLightArray_[2]=traffic;
            right_status = traffic.Status;
        }
        MFF_FOR_END
    }
    if(MFF_MCORE::IsStateUnpActive(MREG_VAL_GET(current_state))){
        MFF_FOR_START (auto &item : traffic_hight.TrafficLightArray_){
            if(item.is_Current_Lane == 0 && item.Status == 0 && item.Pattern!= 2){
                if(traffic_hight.TrafficLightArray_[1].Status != 0){
                    item.Status = traffic_hight.TrafficLightArray_[1].Status;
                    MFF_LOG_INFO("traffic light status(%d)",item.Status);
                }else{
                    item.Pattern = 0;
                }
            }else{
                MFF_LOG_DEBUG("traffic_light_decision status(%d),pattern(%d)",item.Status,item.Pattern);
            }
            MFF_FOR_END
        }
    }
    // 方向盘角度超过50°  车道线消失  D档  实际车速vehspdAvg≥5kph（TBD）
    if(std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()) > 50.0 &&  MREG_VALMEM_GET(lane_info, lane_boundary_missing) &&
        CM(IsGearDriveApplied)() && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd >= CFG_GET(rollback.trafficlight_speed_min)){
        traffic_hight.TrafficLightArray_.clear();
        MFF_LOG_WARN("Traffic lights are suppressed by steering wheel angle(%f) and lane(%d).",
           std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()),MREG_VALMEM_GET(lane_info, lane_boundary_missing));
    }
    //B car in not unp
    if(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysOpnlMd == 3){
        MFF_LOG_INFO("SysOpnlMd(%d)",MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->SysOpnlMd);
        traffic_hight.TrafficLightArray_.clear();
    }
    //停止线<= 60
    if(CM(IsCurrentInUNPActiveState)() && MREG_VAL_GET(unp_planning_info).distance_to_intersection_stop_line > 60.0) {
        traffic_hight.TrafficLightArray_.clear();
    };
    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.physical_traffic_light_single_frame){
            float min_x = 0xFFFFFFFF;
            MFF_FOR_START (const auto &traffic_light_frame : iter.bulb){
                TMAS::msf_define::TrafficLightInfoStruct soa_traffic_light_info{};
                soa_traffic_light_info.Position.x_f = iter.location_bv.x;
                if(soa_traffic_light_info.Position.x_f < min_x){
                    min_x = soa_traffic_light_info.Position.x_f;
                }
                MFF_FOR_END
            }
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_traffic_light.DistToTrafficLight = min_x;
            MFF_FOR_END
    }

    if(MREG_VAL_GET(cloud_config).phylightfuc){
        MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.physical_traffic_light_single_frame){
            MFF_LOG_DEBUG("1110_traffic_light: bulb_size:%lu. bulb_num:%d.", iter.bulb.size(), iter.bulb_num);
            MFF_FOR_START (const auto &traffic_light_frame : iter.bulb){
                TMAS::msf_define::TrafficLightInfoStruct soa_traffic_light_info{};
                soa_traffic_light_info.Position.x_f = iter.location_bv.x;
                soa_traffic_light_info.Position.y_f = iter.location_bv.y;
                soa_traffic_light_info.Position.z_f = iter.location_bv.z;
                soa_traffic_light_info.Trafficlightdisplayform = 0x1;
                soa_traffic_light_info.Trafficlightphysicalstructure = iter.group_shape_type.value;
                uint8_t onoff = 0;
                uint8_t status = 0;
                uint8_t pattern = 0;
                if(traffic_light_frame.onoff.size() > 0){
                    onoff = traffic_light_frame.onoff.back().value;
                }
                if(traffic_light_frame.status.size() > 0){
                    status = traffic_light_frame.status.back().value;
                }
                if(traffic_light_frame.pattern.size() > 0){
                    pattern = traffic_light_frame.pattern.back().value;
                }
                MFF_LOG_DEBUG("1110_traffic_light: pattern:%d. status:%d. onoff:%d.", pattern, status, onoff);
                if(onoff == 0 && iter.bulb_num == 1){
                    soa_traffic_light_info.Map_ID = traffic_light_frame.bulb_id;
                    switch (status){
                        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED: //red
                            soa_traffic_light_info.Status = 0x2;
                            break;
                        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_YELLOW: //yellow
                            soa_traffic_light_info.Status = 0x3;
                            break;
                        case maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN: //green
                            soa_traffic_light_info.Status = 0x4;
                            break;
                        default: //unknown
                            soa_traffic_light_info.Status = 0x0;
                            break;

                    }
                    switch (pattern){
                        case maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW: //left arrow
                            soa_traffic_light_info.Pattern = 0x1;
                            break;
                        case maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW: //right arrow
                            soa_traffic_light_info.Pattern = 0x2;
                            break;
                        case maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW:  //up arrow
                            soa_traffic_light_info.Pattern = 0x3;
                            break;
                        case maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_SOLID_CIRCLE: //circle
                            soa_traffic_light_info.Pattern = 0x4;
                            break;
                        default:
                            soa_traffic_light_info.Pattern = 0x0;
                            break;
                    }
                }

                traffic_hight.TrafficLightArray_.push_back(soa_traffic_light_info);
                MFF_FOR_END
            }
            MFF_FOR_END
        }
        MFF_LOG_DEBUG("1110_traffic_light: receieve light_size:%lu. sent size:%lu.",
                 data -> traffic_light_perception_result.physical_traffic_light_single_frame.size(),
                 traffic_hight.TrafficLightArray_.size());
    }
    if(MREG_VALMEM_GET(cloud_config, startstop_reminder) && !MREG_VAL_GET(sentry_info_report).sentry_switch_flag){
        ProcessTrafficDataForStartStopReminder(data);
    }
    if(MREG_VALMEM_GET(cloud_config, start_reminder_ddld) && !MREG_VAL_GET(sentry_info_report).sentry_switch_flag){
        ProcessTrafficDataForStartReminder(data);
    }
}

void ProcessTrafficDataForStartReminder(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data){

    const auto traffic_light_data = data -> traffic_light_perception_result.traffic_light_decision;

    bool get_left_light = false;
    bool get_right_light = false;
    auto& traffic_light_map = MREG_VALMEM_GET(start_msg_info, TrafficLightStatus);
    traffic_light_map.clear();
    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW){
            if(iter.status.value != maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN){
                get_right_light = true;
            }
        }
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW){
            if(iter.status.value != maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN){
                get_left_light = true;
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW] = iter.status.value;
            }
        }
        MFF_FOR_END
    }



    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW){
            traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW] = iter.status.value;
        }

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW){
            if(get_right_light){
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW] = iter.status.value;
            }else{
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW] =
                                                                 maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN;
            }
        }

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_SOLID_CIRCLE){
            if(get_left_light){
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW] = iter.status.value;
            }else{
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW] = iter.status.value;
                traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW] = iter.status.value;
            }
        }
        MFF_LOG_DEBUG("trafficlight status left : %d, up : %d , right: %d .",traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW],
                    traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW],traffic_light_map[maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW]);
        MFF_FOR_END

    }

    bool red_to_green = false;

    if(MREG_VALMEM_GET(start_msg_info, get_current_direction_from_navi)){
        if(MREG_VALMEM_GET(start_msg_info, get_current_direction_from_roadmark) && !CM(IsDirectionMatchedInStartMsg)()){
            red_to_green = IsTrafficLightTurnToGreenInCurrentDirection(true);   //收到导航方向和通行方向，但是不一致，按照roadmark为准
        }else{
            red_to_green = IsTrafficLightTurnToGreenInCurrentDirection(false);  //收到导航方向，除了上述情况，以导航方向为准
        }
    }else{
        if(MREG_VALMEM_GET(start_msg_info, get_current_direction_from_roadmark)){
            red_to_green = IsTrafficLightTurnToGreenInCurrentDirection(true);   //没收到导航方向，以roadmark为准
        }else{
            MREG_VALMEM_GET(start_msg_info, navi_direction) = 0x3;
            red_to_green = IsTrafficLightTurnToGreenInCurrentDirection(false);   //两个方向都未收到，以直行为准
        }
    }

    if(red_to_green){
        MREG_VALMEM_GET(start_msg_info, red_to_green_ddld) = true;
        MFF_LOG_INFO("[StartMsg] current direction turns from red to green.");
    }
    if(!MREG_VALMEM_GET(start_msg_info, current_green_light_ddld)){
        MREG_VALMEM_GET(start_msg_info, red_to_green_ddld) = false;
        MREG_VALMEM_GET(start_msg_info, red_to_green_start_timestamp_ns_ddld) = NOW_NS;
    }

}

bool IsTrafficLightTurnToGreenInCurrentDirection(bool based_on_roadmark){
    bool result = false;
    static std::map<uint8_t, uint8_t> previousTrafficLights;
    const auto& trafficLights = MREG_VALMEM_GET(start_msg_info, TrafficLightStatus);
    static std::map<uint8_t, uint8_t> roadmark_direction_to_trafficlight =
        {{maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_GO_STRAIGHT,maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW},
         {maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_RIGHT,maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW},
         {maf_landmark::RoadMarkNodeTypeEnum::ROAD_MARK_TYPE_GUIDE_ARROW_TURN_LEFT,maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW}};

    static std::map<uint8_t, uint8_t> navi_direction_to_trafficlight =
        {{5, maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW},
         {4, maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW},
         {3, maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW},
         {2, maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW},
         {1, maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW}};

    auto& current_green_light_ddld = MREG_VALMEM_GET(start_msg_info, current_green_light_ddld);
    current_green_light_ddld = false;

    if(based_on_roadmark){
        // 遍历车道箭头中的行驶方向
        MFF_FOR_START (const uint8_t direction_landmark : MREG_VALMEM_GET(start_msg_info, current_direction_ddld)) {
            if (roadmark_direction_to_trafficlight.find(direction_landmark) == roadmark_direction_to_trafficlight.end()){
                continue;
            }
            uint8_t direction = roadmark_direction_to_trafficlight[direction_landmark];
            // 检查对应行驶方向的交通灯状态是否由红灯变为绿灯（上升沿触发）
            if (trafficLights.find(direction) != trafficLights.end() && trafficLights.count(direction) > 0) {
                MFF_LOG_INFO("[StartMsg] roadmark direction %d ",direction);
                bool current_green_light = (trafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN);
                bool pre_red_light = true;
                if(previousTrafficLights.find(direction) != previousTrafficLights.end()){
                    pre_red_light = (previousTrafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED);
                }
                if(!current_green_light_ddld){
                    current_green_light_ddld = (trafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN);
                }
                if(current_green_light && pre_red_light){
                    result = true; // 如果存在一个行驶方向的交通灯由红灯变为绿灯，则可以行驶
                    break;
                }
            }
            MFF_FOR_END
        }
    }else{
        const auto& navi_direction = MREG_VALMEM_GET(start_msg_info, navi_direction);
        if (navi_direction_to_trafficlight.find(navi_direction) != navi_direction_to_trafficlight.end()){
            uint8_t direction = navi_direction_to_trafficlight[navi_direction];
            if (trafficLights.find(direction) != trafficLights.end() && trafficLights.count(direction) > 0) {
                bool current_green_light = (trafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN);
                bool pre_red_light = true;
                if(previousTrafficLights.find(direction) != previousTrafficLights.end()){
                    pre_red_light = (previousTrafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_RED);
                }
                if(current_green_light && pre_red_light){
                    result = true; // 如果行驶方向的交通灯由红灯变为绿灯，则可以行驶
                }
                current_green_light_ddld = (trafficLights.at(direction) ==
                                maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN);
            }
        }
    }
    previousTrafficLights = trafficLights; // 更新前一次的交通灯状态

    return result;
}


void ProcessTrafficDataForStartStopReminder(const std::shared_ptr<maf_perception_interface::TrafficLightPerception> &data){

    MREG_VALMEM_SET(start_stop_reminder_report, straight_light_status, maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN);
    MREG_VALMEM_SET(start_stop_reminder_report, left_light_status, maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN);
    MREG_VALMEM_SET(start_stop_reminder_report, right_light_status, maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN);

    const auto traffic_light_data = data -> traffic_light_perception_result.traffic_light_decision;
    bool get_left_light = false;
    bool get_right_light = false;
    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW){
            if(iter.status.value != maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN){
                get_right_light = true;
            }
        }
        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW){
            if(iter.status.value != maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_UNKNOWN){
                get_left_light = true;
            }
        }
        MFF_FOR_END
    }


    MFF_FOR_START (const auto &iter : data->traffic_light_perception_result.traffic_light_decision){
        if ((iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_LEFT_ARROW) && !get_left_light){
            MREG_VALMEM_SET(start_stop_reminder_report, left_light_status, iter.status.value);
        }

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_UP_ARROW){
            MREG_VALMEM_SET(start_stop_reminder_report, straight_light_status, iter.status.value);
        }

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_RIGHT_ARROW){
            if(get_right_light){
                MREG_VALMEM_SET(start_stop_reminder_report, right_light_status, iter.status.value);
            }else{
                MREG_VALMEM_SET(start_stop_reminder_report, right_light_status, maf_perception_interface::TrafficLightStatusEnum::TRAFFIC_LIGHT_STATUS_GREEN);
            }
        }

        if (iter.pattern.value==maf_perception_interface::TrafficLightPatternEnum::TRAFFIC_LIGHT_PATTERN_SOLID_CIRCLE){
            if(get_left_light){
                MREG_VALMEM_SET(start_stop_reminder_report, straight_light_status, iter.status.value);
            }else{
                MREG_VALMEM_SET(start_stop_reminder_report, straight_light_status, iter.status.value);
                MREG_VALMEM_SET(start_stop_reminder_report, left_light_status, iter.status.value);
            }

        }
        MFF_FOR_END
    }

    MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status) =
                GetDirectionTrafficLight(MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));
    MFF_LOG_DEBUG("straight:%d. left:%d. right:%d. currrent_light:%d. direction:%d.",
                MREG_VALMEM_GET(start_stop_reminder_report, straight_light_status),
                MREG_VALMEM_GET(start_stop_reminder_report, left_light_status),
                MREG_VALMEM_GET(start_stop_reminder_report, right_light_status),
                MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status),
                MREG_VALMEM_GET(start_stop_reminder_report, planning_direction));


    if(CM(IsGreenLightAboutOver)()){
        MFF_LOG_INFO("Green Light is about over.");
        MREG_VALMEM_SET(start_stop_reminder_report, green_light_is_about_over, true);
        MREG_VALMEM_SET(start_stop_reminder_report, green_light_turns_timestamp_ms, NOW_NS);
    }
    if(NOW_NS - MREG_VALMEM_GET(start_stop_reminder_report, green_light_turns_timestamp_ms) > 3.0 * SEC_TO_MS){
        MREG_VALMEM_SET(start_stop_reminder_report, green_light_is_about_over, false);
    }

    MREG_VALMEM_GET(start_stop_reminder_report, pre_direction_light_status) =
            MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status);

    if(!CM(IsTrafficBlockedStartTimeCounter)()){
        MREG_VALMEM_SET(start_stop_reminder_report, traffic_light_blocked_timestamp_ms, NOW_MS);
    }else{
        MFF_LOG_INFO("start_stop_reminder: traffic light is blocked or unknown. %f.",
                    MREG_VALMEM_GET(start_stop_reminder_report, traffic_light_blocked_timestamp_ms));
        MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked) = true;
    }
    if (MREG_VALMEM_GET(start_stop_reminder_report, traffic_light_blocked_timestamp_ms) + 10.0 * SEC_TO_MS <= NOW_MS){
        MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked_overtime) = true;
        MFF_LOG_INFO("Traffic light is blocked over 10s.");
    }
    if (!CM(IsVehicleStationary)()){
        MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked) = false;
        MREG_VALMEM_GET(start_stop_reminder_report, is_traffic_light_blocked_overtime) = false;
    }

    if (!CM(IsCurrentYellowLight)()){
        MREG_VALMEM_SET(start_stop_reminder_report, yellow_light_start_timestamp_ns, NOW_NS);
    }
}

uint8_t GetDirectionTrafficLight(uint8_t direction){
    uint8_t light_status = 255;
    switch (direction){
        case 0:     //straight
            light_status = MREG_VALMEM_GET(start_stop_reminder_report, straight_light_status);
            break;
        case 1:     //left
            light_status = MREG_VALMEM_GET(start_stop_reminder_report, left_light_status);
            break;
        case 2:     //right
            light_status = MREG_VALMEM_GET(start_stop_reminder_report, right_light_status);
            break;
    }
    static std::vector<uint8_t> light_status_vector {};

    light_status_vector.push_back(light_status);

    const auto pre_light_status = MREG_VALMEM_GET(start_stop_reminder_report, current_direction_light_status);

    if(light_status_vector.size() > 3){
        light_status_vector.erase(light_status_vector.begin());
    }

    bool current_traffic_light_robust = true;

    MFF_FOR_START (const auto& status : light_status_vector) {
        if(status != light_status){
            current_traffic_light_robust = false;
            MFF_LOG_INFO("traffic light is changing. waiting for debounce...");
        }
        MFF_FOR_END
    }

    MFF_LOG_DEBUG("traffic_light_vector, size:%lu. robust:%d.", light_status_vector.size(), current_traffic_light_robust);

    if(!current_traffic_light_robust){
        light_status = pre_light_status;
    }

    return light_status;
}

uint8_t GetWarningType(uint8_t warning_type){
    static std::vector<uint8_t> warning_type_vector {};

    warning_type_vector.push_back(warning_type);

    const auto pre_warning_type = MREG_VALMEM_GET(start_stop_reminder_report, pre_warning_type);

    if(warning_type_vector.size() > static_cast<size_t>(MREG_VAL_GET(mff_config).traffic_light_warning_type_timer)){
        warning_type_vector.erase(warning_type_vector.begin());
    }

    bool current_warning_type_robust = true;

    MFF_FOR_START (const auto& status : warning_type_vector) {
        if(status != warning_type){
            current_warning_type_robust = false;
            MFF_LOG_INFO("warning type is changing. waiting for debounce...");
        }
        MFF_FOR_END
    }

    MFF_LOG_DEBUG("warning_type_vector, size:%lu. robust:%d.", warning_type_vector.size(), current_warning_type_robust);

    if(!current_warning_type_robust){
        warning_type = pre_warning_type;
    }

    return warning_type;
}

bool GetFFFConfig(std::string config_file) {
    auto& hnp_switch = MREG_VAL_GET(hnp_switch);
    auto& unp_switch = MREG_VAL_GET(unp_switch);
    auto& rpa_in_switch = MREG_VAL_GET(rpa_in_switch);
    auto& parkout_back_switch = MREG_VAL_GET(parkout_back_switch);
    auto& nrp_switch = MREG_VAL_GET(nrp_switch);
    auto& parkout_allow_takeover = MREG_VAL_GET(parkout_allow_takeover);
    auto& mechanica_slot = MREG_VAL_GET(mechanica_slot);
    auto& config = MREG_VAL_GET(mff_config);
    auto& cloud_config = MREG_VAL_GET(cloud_config);
    auto& lidar_online_calib_switch = MREG_VAL_GET(lidar_online_calib_switch);
    bool parking_style = false;
    auto& incredible_chassis_switch_info = MREG_VAL_GET(incredible_chassis_switch);
    auto& summary_park = MREG_VAL_GET(summary_park_conf);
    std::ifstream cf_stream{config_file};
    if (!cf_stream.good()) {
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]) = ((hnp_switch ? 1 : 2) | ((unp_switch ? 1 : 2) << 4));
        SetBits(0, 2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[19]));
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]) |= 0x300;
        MFF_LOG_WARN("Failed to load fff config file:(%s), use default config!",
                     config_file.c_str());
        return false;
    }
    std::string cf_string((std::istreambuf_iterator<char>(cf_stream)),
                          (std::istreambuf_iterator<char>()));
    JsonReader reader(cf_string, JsonLib::kYYJson);;

    // get hnp switch
    reader.Get("noa_conf.function_enable", hnp_switch, false);
    reader.Get("unp_conf.unp_function_state", unp_switch, false);
    MFF_LOG_INFO("Get unp switch from fff config file: %d!", unp_switch);
    MFF_LOG_INFO("Get hnp switch from fff config file: %d!", hnp_switch);

    MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]) = ((hnp_switch ? 1 : 2) | ((unp_switch ? 1 : 2) << 4));

    // get_driving_style_switch
    bool driving_style_switch = false;
    reader.Get("mff_conf.drive_style", driving_style_switch, false);
    SetBits(0, (driving_style_switch ? 1 : 2), MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[19]));
    MFF_LOG_INFO("Get driving style switch from fff config file : %d! , reserved[19]= %d", driving_style_switch,
                (uint16_t)MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[19]) );

    reader.Get("mff_conf.rpa_in_switch", rpa_in_switch, false);
    MFF_LOG_INFO("Get rpa_in_switch from fff config file : %d.", rpa_in_switch);

    reader.Get("mff_conf.parkout_back_switch", parkout_back_switch, false);
    MFF_LOG_INFO("Get parkout_back_switch from fff config file : %d.", parkout_back_switch);

    reader.Get("mff_conf.nrp", nrp_switch, false);
    MFF_LOG_INFO("Get nrp_switch from fff config file : %d.", nrp_switch);

    reader.Get("mff_conf.parkout_allow_takeover", parkout_allow_takeover, false);
    MFF_LOG_INFO("Get parkout_allow_takeover from fff config file : %d.", parkout_allow_takeover);

    reader.Get("mff_conf.mechanica_slot", mechanica_slot, false);
    MFF_LOG_INFO("Get mechanica_slot from fff config file : %d.", mechanica_slot);
    
    reader.Get("mff_conf.summary_park", summary_park, (uint8_t)0);
    MFF_LOG_INFO("Get summary_park from fff config file : %d.", summary_park);


    bool IMADAutoDrvData_switch = false;
    reader.Get("mff_conf.IMADAutoDrvData", IMADAutoDrvData_switch, false);
    MREG_VAL_GET(IMADAutoDrvData_switch) = IMADAutoDrvData_switch;
    MFF_LOG_INFO("Get IMADAutoDrvData_switch from fff config file: %d!", (bool)MREG_VAL_GET(IMADAutoDrvData_switch));

    uint16_t cp_np_speed_alert = 0;
    if (reader.HasKey("mff_conf.cp_np_speed_alert")) {
        reader.Get<uint16_t>("mff_conf.cp_np_speed_alert", cp_np_speed_alert, 0);
        MFF_LOG_INFO("Get cp_np_speed_alert from fff config file: %d!", cp_np_speed_alert);
    }
    
    MREG_VAL_GET(CPOverSpeedAlertSw) = (cp_np_speed_alert&0x1) == 1;
    MREG_VAL_GET(NPOverSpeedAlertSw) = (cp_np_speed_alert&0x2) == 2;
    MREG_VAL_GET(HMODownGradeAlertSw) = (cp_np_speed_alert&8) == 8;
    bool turn_light_switch = false;
    reader.Get("mff_conf.TurnLightFunctionState", turn_light_switch, false);
    if (turn_light_switch == true){
        MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[3] |= 0x10;
    } else {
         MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[3] &= 0xEF;
    }
    MFF_LOG_INFO("Get turn_light_switch from fff config file : %d. CAL_Reserved_uint8[3] %d", turn_light_switch,MREG_VAL_GET(MFF_RTE_CalMFFToAdapte_Internal).CalMFFToSysM.CAL_Reserved_uint8[3]);
    reader.Get("mff_conf.parking_style", parking_style, false);
    MFF_LOG_INFO("Get parking_style from fff config file : %d.", parking_style);

    reader.Get("mff_conf.rsonlinecalib", lidar_online_calib_switch, 0);
    MFF_LOG_INFO("Get lidar_online_calib_switch from fff config file : %d.", lidar_online_calib_switch);

    bool fcta_switch = false;
    reader.Get("mff_conf.FCTA_Func", fcta_switch, false);
    MREG_VAL_GET(fcta_fun_switch) = fcta_switch;
    MFF_LOG_INFO("Get FCTA_FUNC from fff config file: %d!", (bool)MREG_VAL_GET(fcta_fun_switch));

    bool special_parkingslot_switch = false;
    reader.Get("mff_conf.special_parkingslot", special_parkingslot_switch, false);
    MREG_VAL_GET(special_parkingslot_switch) = special_parkingslot_switch;
    MFF_LOG_INFO("Get special_parkingslot_switch from fff config file: %d!", (bool)MREG_VAL_GET(special_parkingslot_switch));
    
    bool diy_parkingslot_switch = false;
    reader.Get("mff_conf.DIYParking_Slot", diy_parkingslot_switch, false);
    MREG_VAL_GET(diy_parkingslot_switch) = diy_parkingslot_switch;
    MFF_LOG_INFO("Get diy_parkingslot_switch from fff config file: %d!", (bool)MREG_VAL_GET(diy_parkingslot_switch));

    bool start_reminder_switch = false;
    reader.Get("mff_conf.start_reminder", start_reminder_switch, false);
    cloud_config.start_reminder_ddld = start_reminder_switch;
    MREG_VAL_GET(start_reminder_switch) = start_reminder_switch;
    MFF_LOG_INFO("Get start reminder switch from fff config file: %d!, reserved[10]= %d", MREG_VAL_GET(start_reminder_switch),
                (uint16_t)MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]));

    // 发送给ICM 可以拿到云端配置
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.reserved_struct_type1.ReservedSubElement_u8 = 1;

    bool ETC_Preferred_switch = false;
    reader.Get("mff_conf.ETCPreferredState", ETC_Preferred_switch, false);
    MREG_VALMEM_SET(mff_config_switch, ETCpreferredstate, ETC_Preferred_switch);
    MFF_LOG_INFO("Get ETCPreferredState from fff config file: %d!", ETC_Preferred_switch);

    bool confluence_lane_change_switch = false;
    reader.Get("mff_conf.ConfluenceLaneChangeState", confluence_lane_change_switch, false);
    MREG_VALMEM_SET(mff_config_switch, confluencelanechangestate, confluence_lane_change_switch);
    MFF_LOG_INFO("Get ConfluenceLaneChangeState from fff config file: %d!", confluence_lane_change_switch);

    bool take_advantage_avoid_switch = false;
    reader.Get("mff_conf.TakeAdvantageAvoidState", take_advantage_avoid_switch, false);
    MREG_VALMEM_SET(mff_config_switch, takeadvantageavoidstate, take_advantage_avoid_switch);
    MFF_LOG_INFO("Get TakeAdvantageAvoidState from fff config file: %d!", take_advantage_avoid_switch);

    bool lane_change_avoid_switch = false;
    reader.Get("mff_conf.LaneChangeAvoidState", lane_change_avoid_switch, false);
    MREG_VALMEM_SET(mff_config_switch, lanechangeavoidstate, lane_change_avoid_switch);
    MFF_LOG_INFO("Get LaneChangeAvoidState from fff config file: %d!", lane_change_avoid_switch);

    SetMFFConfigSwitchToPlanning();

    uint8_t tpms_diag_flag = 0;
    reader.Get<uint8_t>("mff_conf.TPMS_Diag",tpms_diag_flag, 0);
    MREG_VAL_GET(tpms_diag_switch) = tpms_diag_flag;
    MFF_LOG_INFO("Get TPMS_Diag from fff config file: %d!", tpms_diag_flag);

    reader.Get("mff_conf.Incredible_Chassis",incredible_chassis_switch_info,0);
    MFF_LOG_INFO("et Incredible_Chassis from fff config file: %d!", incredible_chassis_switch_info);

    bool startstop_reminder_switch = false;
    reader.Get("mff_conf.startstop_reminder", startstop_reminder_switch, false);
    cloud_config.startstop_reminder = startstop_reminder_switch;
    if (startstop_reminder_switch == true){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.startstop_reminder = true;
    } else {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.startstop_reminder = false;
        MFF_LOG_INFO("Get startstop_reminder_switch from fff config file : %d",MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.startstop_reminder);
    }
    //读取云端配置红绿灯启停适用城市信息
    std::string trafficlightcitylist;
    reader.Get("mff_conf.TrafficLightCityList", trafficlightcitylist, std::string("-1"));
    std::vector<int8_t> TrafficLightCityList;
    TrafficLightCityList.assign(trafficlightcitylist.begin(),trafficlightcitylist.end());
    // ASCII 码转化成 十进制
    MFF_FOR_START (size_t i=0;i<TrafficLightCityList.size();i++){
        if(TrafficLightCityList[i]==49){
            TrafficLightCityList[i]=1;
        } else{
            TrafficLightCityList[i]=0;
        }
        MFF_FOR_END
    }
    // 反转Vetor 数据
    std::reverse(TrafficLightCityList.begin(),TrafficLightCityList.end());

    // 获取云端配置中开启城市的index
    MFF_LOG_INFO("TrafficLightCityList size:  %ld, begin: %d, end: %d",TrafficLightCityList.size(),TrafficLightCityList[0],TrafficLightCityList[TrafficLightCityList.size()-1]);
    auto& traffic_light_city_openlist_index = MREG_VAL_GET(traffic_light_city_openlist_index);
    traffic_light_city_openlist_index.clear();
    if(TrafficLightCityList[0] == 0){
        MFF_FOR_START (size_t i = 1;i < TrafficLightCityList.size();i++){
            if(TrafficLightCityList[i]==1){
                uint16_t openlist_index = static_cast<uint16_t>(i) - 1;
                traffic_light_city_openlist_index.push_back(openlist_index);
            }
            MFF_FOR_END
        }
        MREG_VAL_GET(trafficlight_city_openflag) = false;
    } else {
        MREG_VAL_GET(TrafficLightCityCfgFlag) = 1;
        MREG_VAL_GET(trafficlight_city_openflag) = true;
        MFF_LOG_INFO("TrafficLightCityCfgFlag %d",MREG_VAL_GET(TrafficLightCityCfgFlag));
    }

    if(start_reminder_switch == false){
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]) |= 0x200;
    } else {
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]) |= 0x100;
    }

    if(parking_style == true){
        SetBits(7, 1, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]));
    }else{
        SetBits(7, 0, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]));
    }

    MFF_LOG_INFO("Get startstop reminder switch from fff config file: %d!, reserved[10]= %d", cloud_config.startstop_reminder,
                (uint16_t)MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]));
    /*
    bool UNP_SDShadow_switch = false;
    reader.Get("mff_conf.UNPSDShadowState", UNP_SDShadow_switch, false);
    MFF_LOG_INFO("0711 UNPSDShadowState %d",UNP_SDShadow_switch);
    if(UNP_SDShadow_switch == false){
        MREG_VAL_GET(UNPSDShadowFlag ) = 0;
    } else {
        //读取云端配置适用城市信息
        std::string unpfunctioncityList;
        reader.Get("mff_conf.UNPFunctionCityList", unpfunctioncityList, std::string("-1"));
        std::vector<int8_t> UNPFunctionCityList;
        UNPFunctionCityList.assign(unpfunctioncityList.begin(),unpfunctioncityList.end());
        // ASCII 码转化成 十进制
        MFF_FOR_START (size_t i=0;i<UNPFunctionCityList.size();i++){
            if(UNPFunctionCityList[i]==49){
                UNPFunctionCityList[i]=1;
            } else{
                UNPFunctionCityList[i]=0;
            }
            MFF_FOR_END
        }
        // 反转Vetor 数据
        std::reverse(UNPFunctionCityList.begin(),UNPFunctionCityList.end());

        // 获取云端配置中开启城市的index
        MFF_LOG_INFO("UNPFunctionCityList size:  %ld, begin: %d, end: %d",UNPFunctionCityList.size(),UNPFunctionCityList[0],UNPFunctionCityList[UNPFunctionCityList.size()-1]);
        auto& unp_function_city_openlist_index = MREG_VAL_GET(unp_function_city_openlist_index);
        unp_function_city_openlist_index.clear();
        if(UNPFunctionCityList[0] == 0){
            MFF_FOR_START (size_t i = 1;i < UNPFunctionCityList.size();i++){
                if(UNPFunctionCityList[i]==1){
                    uint16_t openlist_index = static_cast<uint16_t>(i) - 1;
                    unp_function_city_openlist_index.push_back(openlist_index);
                }
            MFF_FOR_END
            }
            MREG_VAL_GET(unp_function_city_openflag) = false;
        } else {
        MREG_VAL_GET(UNPSDShadowFlag) = 1;
        MREG_VAL_GET(unp_function_city_openflag) = true;
        MFF_LOG_INFO("UNPSDShadowFlag %d",MREG_VAL_GET(UNPSDShadowFlag));
        }
    }
    */
    double max_speed_difference_limit = config.pilot.over_speed.max_speed_difference_limit;
    reader.Get(
        "filters_tasks.speed_exception_filter.logic_config.mff_safetyfunction.max_"
        "speed_difference_limit",
         config.pilot.over_speed.max_speed_difference_limit, max_speed_difference_limit);
    MFF_LOG_INFO("From fff config file,max_speed_difference_limit: %f!",
                 config.pilot.over_speed.max_speed_difference_limit);
    double max_speed_difference_time_limit =
        config.pilot.over_speed.max_speed_difference_time_limit;
    reader.Get(
        "filters_tasks.speed_exception_filter.logic_config.mff_safetyfunction.max_"
        "speed_difference_time_limit",
        config.pilot.over_speed.max_speed_difference_time_limit, max_speed_difference_time_limit);
    MFF_LOG_INFO("From fff config file,max_speed_difference_time_limit: %f!",
                 config.pilot.over_speed.max_speed_difference_time_limit);
    double max_accleration_limit = config.pilot.over_speed.max_accleration_limit;
    reader.Get(
        "filters_tasks.speed_exception_filter.logic_config.mff_safetyfunction.max_"
        "accleration_limit",
        config.pilot.over_speed.max_accleration_limit, max_accleration_limit);
    MFF_LOG_INFO("From fff config file,max_accleration_limit: %f!",
                 config.pilot.over_speed.max_accleration_limit);
    double max_accleration_time_limit = config.pilot.over_speed.max_accleration_time_limit;
    reader.Get(
        "filters_tasks.speed_exception_filter.logic_config.mff_safetyfunction.max_"
        "accleration_time_limit",
        config.pilot.over_speed.max_accleration_time_limit, max_accleration_time_limit);
    MFF_LOG_INFO("From fff config file,max_accleration_time_limit: %f!",
                 config.pilot.over_speed.max_accleration_time_limit);
    bool safetymodule_enable = config.pilot.over_speed.safetymodule_enable;
    reader.Get(
        "filters_tasks.speed_exception_filter.logic_config.mff_safetyfunction.safetymodule_enable",
        config.pilot.over_speed.safetymodule_enable, safetymodule_enable);
    MFF_LOG_INFO("From fff config file,safetymodule_enable: %d!",
                 config.pilot.over_speed.safetymodule_enable);


    /************************************************************************************************************/
                                                /* start: get scene config */

    // scene_multipeople_config
    int64_t number_of_people_multipeople = config.scene_config.scene_multipeople_config.number_of_people;
    reader.Get("mff_conf.scene_config.scene_multipeople_config.number_of_people",
                    config.scene_config.scene_multipeople_config.number_of_people, number_of_people_multipeople);
    MFF_LOG_INFO("[scene_multipeople_config] : Get number_of_people from fff config file: %ld.",
                config.scene_config.scene_multipeople_config.number_of_people);

    int64_t duration_time_multipeople = config.scene_config.scene_multipeople_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_multipeople_config.duration_time",
                    config.scene_config.scene_multipeople_config.duration_time, duration_time_multipeople);
    MFF_LOG_INFO("[scene_multipeople_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_multipeople_config.duration_time);

    // scene_openroad_config
    int64_t ego_speed_openroad = config.scene_config.scene_openroad_config.ego_speed;
    reader.Get("mff_conf.scene_config.scene_openroad_config.ego_speed",
                    config.scene_config.scene_openroad_config.ego_speed, ego_speed_openroad);
    MFF_LOG_INFO("[scene_openroad_config] : Get ego_speed from fff config file: %ld km/h.",
                config.scene_config.scene_openroad_config.ego_speed);

    int64_t duration_time_openroad = config.scene_config.scene_openroad_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_openroad_config.duration_time",
                    config.scene_config.scene_openroad_config.duration_time, duration_time_openroad);
    MFF_LOG_INFO("[scene_openroad_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_openroad_config.duration_time);

    // scene_trafficjam_config
    int64_t ego_speed_trafficjam = config.scene_config.scene_trafficjam_config.ego_speed;
    reader.Get("mff_conf.scene_config.scene_trafficjam_config.ego_speed",
                    config.scene_config.scene_trafficjam_config.ego_speed, ego_speed_trafficjam);
    MFF_LOG_INFO("[scene_trafficjam_config] : Get ego_speed from fff config file: %ld km/h.",
                config.scene_config.scene_trafficjam_config.ego_speed);

    int64_t duration_time_trafficjam = config.scene_config.scene_trafficjam_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_trafficjam_config.duration_time",
                    config.scene_config.scene_trafficjam_config.duration_time, duration_time_trafficjam);
    MFF_LOG_INFO("[scene_trafficjam_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_trafficjam_config.duration_time);

    int64_t vehicle_distance = config.scene_config.scene_trafficjam_config.vehicle_distance;
    reader.Get("mff_conf.scene_config.scene_trafficjam_config.vehicle_distance",
                    config.scene_config.scene_trafficjam_config.vehicle_distance, vehicle_distance);
    MFF_LOG_INFO("[scene_trafficjam_config] : Get vehicle_distance from fff config file: %ld m.",
                config.scene_config.scene_trafficjam_config.vehicle_distance);

    // scene_wheelbarrow_config
    int64_t number_of_people_wheelbarrow = config.scene_config.scene_wheelbarrow_config.number_of_people;
    reader.Get("mff_conf.scene_config.scene_wheelbarrow_config.number_of_people",
                    config.scene_config.scene_wheelbarrow_config.number_of_people, number_of_people_wheelbarrow);
    MFF_LOG_INFO("[scene_wheelbarrow_config] : Get number_of_people from fff config file: %ld.",
                config.scene_config.scene_wheelbarrow_config.number_of_people);

    int64_t duration_time_wheelbarrow = config.scene_config.scene_wheelbarrow_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_wheelbarrow_config.duration_time",
                    config.scene_config.scene_wheelbarrow_config.duration_time, duration_time_wheelbarrow);
    MFF_LOG_INFO("[scene_wheelbarrow_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_wheelbarrow_config.duration_time);

    int64_t wheelbarrow_distance = config.scene_config.scene_wheelbarrow_config.wheelbarrow_distance;
    reader.Get("mff_conf.scene_config.scene_wheelbarrow_config.wheelbarrow_distance",
                    config.scene_config.scene_wheelbarrow_config.wheelbarrow_distance, wheelbarrow_distance);
    MFF_LOG_INFO("[scene_wheelbarrow_config] : Get wheelbarrow_distance from fff config file: %ld m.",
                config.scene_config.scene_wheelbarrow_config.wheelbarrow_distance);

    // scene_runninglane_config
    int64_t pedestrian_speed = config.scene_config.scene_runninglane_config.pedestrian_speed;
    reader.Get("mff_conf.scene_config.scene_runninglane_config.pedestrian_speed",
                    config.scene_config.scene_runninglane_config.pedestrian_speed, pedestrian_speed);
    MFF_LOG_INFO("[scene_runninglane_config] : Get pedestrian_speed from fff config file: %ld km/h.",
                config.scene_config.scene_runninglane_config.pedestrian_speed);

    int64_t pedestrian_running = config.scene_config.scene_runninglane_config.pedestrian_running;
    reader.Get("mff_conf.scene_config.scene_runninglane_config.pedestrian_running",
                    config.scene_config.scene_runninglane_config.pedestrian_running, pedestrian_running);
    MFF_LOG_INFO("[scene_runninglane_config] : Get pedestrian_running from fff config file: %ld.",
                config.scene_config.scene_runninglane_config.pedestrian_running);

    int64_t duration_time_runninglane = config.scene_config.scene_runninglane_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_runninglane_config.duration_time",
                    config.scene_config.scene_runninglane_config.duration_time, duration_time_runninglane);
    MFF_LOG_INFO("[scene_runninglane_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_runninglane_config.duration_time);

    // scene_highway_config
    int64_t ego_speed_highway = config.scene_config.scene_highway_config.ego_speed;
    reader.Get("mff_conf.scene_config.scene_highway_config.ego_speed",
                    config.scene_config.scene_highway_config.ego_speed, ego_speed_highway);
    MFF_LOG_INFO("[scene_highway_config] : Get ego_speed from fff config file: %ld km/h.",
                config.scene_config.scene_highway_config.ego_speed);

    int64_t duration_time_highway = config.scene_config.scene_highway_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_highway_config.duration_time",
                    config.scene_config.scene_highway_config.duration_time, duration_time_highway);
    MFF_LOG_INFO("[scene_highway_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_highway_config.duration_time);

    // scene_driverlane_config
    int64_t duration_time_driverlane = config.scene_config.scene_driverlane_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_driverlane_config.duration_time",
                    config.scene_config.scene_driverlane_config.duration_time, duration_time_driverlane);
    MFF_LOG_INFO("[scene_driverlane_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_driverlane_config.duration_time);

    // scene_overspeed_config
    int64_t duration_time_overspeed = config.scene_config.scene_overspeed_config.duration_time;
    reader.Get("mff_conf.scene_config.scene_overspeed_config.duration_time",
                    config.scene_config.scene_overspeed_config.duration_time, duration_time_overspeed);
    MFF_LOG_INFO("[scene_overspeed_config] : Get duration_time from fff config file: %ld s.",
                config.scene_config.scene_overspeed_config.duration_time);

    int64_t speed_threshold = config.scene_config.scene_overspeed_config.speed_threshold;
    reader.Get("mff_conf.scene_config.scene_overspeed_config.speed_threshold",
                    config.scene_config.scene_overspeed_config.speed_threshold, speed_threshold);
    MFF_LOG_INFO("[scene_overspeed_config] : Get speed_threshold from fff config file: %ld km/h.",
                config.scene_config.scene_overspeed_config.speed_threshold);

    // frames_threshold
    double frames_threshold = config.scene_config.frames_threshold;
    reader.Get("mff_conf.scene_config.frames_threshold",
                    config.scene_config.frames_threshold, frames_threshold);
    MFF_LOG_INFO("[scene_config] : Get frames_threshold from fff config file: %f.",
                config.scene_config.frames_threshold);

                                           /* end: get scene config */
    /************************************************************************************************************/


    reader.Get("mff_conf.image_failsafe_switch_over_brightness",
                    CameraStatus::image_failsafe_switch.over_brightness, false);
    MFF_LOG_INFO("Get image_failsafe_switch_over_brightness from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.over_brightness);
    reader.Get("mff_conf.image_failsafe_switch_over_darkness",
                    CameraStatus::image_failsafe_switch.over_darkness, false);
    MFF_LOG_INFO("Get image_failsafe_switch_over_darkness from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.over_darkness);
    reader.Get("mff_conf.image_failsafe_switch_full_blockage",
                    CameraStatus::image_failsafe_switch.full_blockage, false);
    MFF_LOG_INFO("Get image_failsafe_switch_full_blockage from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.full_blockage);
    reader.Get("mff_conf.image_failsafe_switch_water_blockage",
                    CameraStatus::image_failsafe_switch.water_blockage, false);
    MFF_LOG_INFO("Get image_failsafe_switch_water_blockage from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.water_blockage);
    reader.Get("mff_conf.image_failsafe_switch_dirty_blockage",
                    CameraStatus::image_failsafe_switch.dirty_blockage, false);
    MFF_LOG_INFO("Get image_failsafe_switch_dirty_blockage from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.dirty_blockage);
    reader.Get("mff_conf.image_failsafe_switch_out_of_calibration",
                    CameraStatus::image_failsafe_switch.out_of_calibration, false);
    MFF_LOG_INFO("Get image_failsafe_switch_out_of_calibration from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.out_of_calibration);
    reader.Get("mff_conf.image_failsafe_switch_heavy_blur",
                    CameraStatus::image_failsafe_switch.heavy_blur, false);
    MFF_LOG_INFO("Get image_failsafe_switch_heavy_blur from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.heavy_blur);
    reader.Get("mff_conf.image_failsafe_switch_others",
                    CameraStatus::image_failsafe_switch.others, false);
    MFF_LOG_INFO("Get image_failsafe_switch_others from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.others);
    reader.Get("mff_conf.image_failsafe_switch_dazzle_light",
                    CameraStatus::image_failsafe_switch.dazzle_light, false);
    MFF_LOG_INFO("Get image_failsafe_switch_dazzle_light from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.dazzle_light);

    reader.Get("mff_conf.image_failsafe_warning_switch",
                    CameraStatus::image_failsafe_switch.warning_switch, false);
    MFF_LOG_INFO("Get image_failsafe_switch_warning_switch from fff config file: %d!",
                 CameraStatus::image_failsafe_switch.warning_switch);
    auto& regula_speed_state = MREG_VAL_GET(regula_speed_status);
    reader.Get("noa_conf.regula_speed_state", regula_speed_state, false);
    MFF_LOG_INFO("regula_speed_state From noa_conf.regula_speed_state: %d", (uint8_t)regula_speed_state);
    auto &enhance_status = MREG_VAL_GET(enhance_status);
    reader.Get("mff_conf.PilotEnhance_RBDisplay",
                    enhance_status, false);
    MFF_LOG_INFO("Pilot enhance RB From mff_conf.PilotEnhance_RBDisplay: %d", (uint8_t)enhance_status);

    auto &rearmidcam_failspeed = MREG_VAL_GET(rearmidcam_failspeed);
    reader.Get("mff_conf.rearMidCam_failSpeed",
                    rearmidcam_failspeed, false);
    MFF_LOG_INFO("Pilot enhance RB From mff_conf.rearMidCam_failSpeed: %d", (uint8_t)rearmidcam_failspeed);

    bool hmo_switch_turn_on = config.hmo_switch_turn_on;
    reader.Get("mff_conf.HumanCoDriving", config.hmo_switch_turn_on, hmo_switch_turn_on);
    MFF_LOG_INFO("hmo_switch_turn_on From fff config file,hmo_switch_turn_on: %d!", config.hmo_switch_turn_on);

    reader.Get("mff_conf.AccSetSpd", cloud_config.AccSetSpd, false);
    MFF_LOG_INFO("AccSetSpd From fff config file,AccSetSpd: %d!", cloud_config.AccSetSpd);
    reader.Get("mff_conf.phylightfuc", cloud_config.phylightfuc, false);
    MFF_LOG_INFO("phylightfuc From fff config file,phylightfuc: %d!", cloud_config.phylightfuc);

    //read elk send to Adapter
    bool elk_switch = false;
    reader.Get("mff_conf.ELK_SolidLine_CFDI",cloud_config.ELK_SolidLine,false);
    reader.Get("mff_conf.ELK_Func", elk_switch, false);
    SetBits(5, elk_switch?0x1:0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]));
    MFF_LOG_INFO("elk_switch :%d,SetBits MFF_RTE_SystemManagerResponse_Internal.reserved[10]:0x%x ,mff_conf.ELK_SolidLine_CFDI:%d.",
    elk_switch, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[10]),cloud_config.ELK_SolidLine);

    uint16_t elk_inhst = 0;
    reader.Get<uint16_t>("mff_conf.ELK_FunInhSt", elk_inhst, 0);
    MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[24]) = elk_inhst;
    MFF_LOG_INFO("elk_inhst :%d,MFF_RTE_SystemManagerResponse_Internal.reserved[24]:0x%x.", elk_inhst,
                  MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[24]));

    bool lpnp_enable = config.lpnp_enable;
    reader.Get("mff_conf.lpnp_switch", config.lpnp_enable, lpnp_enable);
    MFF_LOG_INFO("mff_conf.lpnp_switch From fff config file,lpnp_switch: %d!", config.lpnp_enable);

    reader.Get("mff_conf.shortcut_rpa_in_switch", MREG_VAL_GET(quick_apa_report).cloud_switch, false);
    MFF_LOG_INFO("mff_conf.shortcut_rpa_in_switch From fff config file,shortcut_rpa_in_switch: %d!", MREG_VAL_GET(quick_apa_report).cloud_switch);

    reader.Get<uint16_t>("mff_conf.Image_Failsafe_Patch_Alarm", MREG_VAL_GET(image_failsafe_config), 0);
    MFF_LOG_INFO("mff_conf.Image_Failsafe_Patch_Alarm From fff config file,image_failsafe_config: %d;", MREG_VAL_GET(image_failsafe_config));
    
    //读取环岛、掉头配置
    uint16_t np_special_function = 0;
    reader.Get<uint16_t>("mff_conf.np_special_function", np_special_function, 0);
    MFF_LOG_INFO("mff_conf.np_special_function From fff config file,np_special_function: %d!", np_special_function);
    uint16_t roundabout_function = (np_special_function & 0x01) >> 0;
    uint16_t uturn_function = (np_special_function & 0x02) >> 1;
    uint16_t np_special_function_bit3_value = (np_special_function & 0x08) >> 3;
    MREG_VAL_GET(np_special_function_bit3_value) = np_special_function_bit3_value;
    
    auto& sd_unp_open_odd_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.sd_unp_open_odd_type_list);
    auto has_round = std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), 105); 
    //add 105
    if((1 == roundabout_function) && has_round == sd_unp_open_odd_type_list.end() ){
        sd_unp_open_odd_type_list.push_back(105);
        MFF_LOG_INFO(" sd_unp_open_odd_type_list add 105");
    }
    //add 106
    auto has_uturn = std::find(sd_unp_open_odd_type_list.begin(), sd_unp_open_odd_type_list.end(), 106); 
    if((1 == uturn_function) && has_uturn == sd_unp_open_odd_type_list.end() ){
        sd_unp_open_odd_type_list.push_back(106);
        MFF_LOG_INFO(" sd_unp_open_odd_type_list add 106");
    }

    reader.Get<uint16_t>("mff_conf.dynamic_construction", MREG_VAL_GET(dynamic_construction), 0);
    MFF_LOG_INFO("mff_conf.dynamic_construction From fff config file,dynamic_construction: %d!", MREG_VAL_GET(dynamic_construction));
     
    reader.Get("mff_conf.l3_vehicle_infor_decelerate", MREG_VAL_GET(l3_vehicle_infor_decelerate), false);
    MFF_LOG_INFO("mff_conf.l3_vehicle_infor_decelerate From fff config file,l3_vehicle_infor_decelerate: %d!", MREG_VAL_GET(l3_vehicle_infor_decelerate));
    
    reader.Get("mff_conf.MEB_Func", MREG_VAL_GET(meb_switch_conf_cloud), false);
    MFF_LOG_INFO("Get meb_switch_conf_cloud from fff config file: %d!", MREG_VAL_GET(meb_switch_conf_cloud));

    return true;
    //hack cloud config
    // cloud_config.phylightfuc = true;
    // MFF_LOG_INFO("hack physical light cloud config.");
}

void GetAreaList(std::string config_file) {
    std::ifstream cf_stream{config_file};
    if (!cf_stream.good()) {
        MFF_LOG_WARN("Failed to load AreaList file:(%s), use default config!",
                     config_file.c_str());
        return;
    }
    std::string cf_string((std::istreambuf_iterator<char>(cf_stream)),
                          (std::istreambuf_iterator<char>()));
    JsonReader reader(cf_string, JsonLib::kYYJson);
    std::vector<JsonReader> arealist_arr;
    reader.Get<std::vector<JsonReader>>(NULL, arealist_arr);
    auto& traffic_light_city_openlist_index = MREG_VAL_GET(traffic_light_city_openlist_index);
    MFF_LOG_INFO("traffic_light_city_openlist_index size %ld",traffic_light_city_openlist_index.size());
    auto& traffic_light_city_openlist = MREG_VAL_GET(traffic_light_city_openlist);
    traffic_light_city_openlist.clear();

    MFF_FOR_START (const auto& arealist_reader : arealist_arr){
        static size_t index = 0;
        std::string city_name{""};
        arealist_reader.Get<std::string>("name", city_name, "");
        if(traffic_light_city_openlist_index.empty()) {
            return ;
        }
        if(find(traffic_light_city_openlist_index.begin(),traffic_light_city_openlist_index.end(),index) != traffic_light_city_openlist_index.end()){
            traffic_light_city_openlist.push_back(city_name.c_str());
            MFF_LOG_INFO("traffic_light_city_openlist city name : %s",city_name.c_str());
        }
        index++;
        MFF_FOR_END
    }
    MFF_LOG_INFO("traffic_light_city_openlist size %ld",traffic_light_city_openlist.size());

    auto& unp_function_city_openlist_index = MREG_VAL_GET(unp_function_city_openlist_index);
    MFF_LOG_INFO("unp_function_city_openlist_index size %ld",unp_function_city_openlist_index.size());
    auto& unp_function_city_openlist = MREG_VAL_GET(unp_function_city_openlist);
    unp_function_city_openlist.clear();

    MFF_FOR_START (const auto& arealist_reader : arealist_arr){
        static size_t index = 0;
        std::string city_name{""};
        arealist_reader.Get<std::string>("name", city_name, "");
        if(unp_function_city_openlist.empty()) {
            return ;
        }
        if(find(unp_function_city_openlist_index.begin(),unp_function_city_openlist_index.end(),index) != unp_function_city_openlist_index.end()){
            unp_function_city_openlist.push_back(city_name.c_str());
            MFF_LOG_INFO("unp_function_city_openlist_index city name : %s",city_name.c_str());
        }
        index++;
        MFF_FOR_END
    }
    MFF_LOG_INFO("unp_function_city_openlist_index size %ld",unp_function_city_openlist_index.size());
}

void GetLidarOnlineCalibStatus(){
    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    // // 获得上次激光雷达标定时间 (后续上线)
    // auto& lidar_calib_last_timestamp_sec = MREG_VAL_GET(lidar_calib_last_timestamp_sec);
    // std::string left_lidar_calib_result_file = MREG_VAL_GET(mff_config).left_lidar_calib_result_file;
    // lidar_calib_last_timestamp_sec.push_back(GetLidarLastCalibTimestampSec(left_lidar_calib_result_file));
    // if(lidar_num == 2){
    //     std::string right_lidar_calib_result_file = MREG_VAL_GET(mff_config).right_lidar_calib_result_file;
    //     lidar_calib_last_timestamp_sec.push_back(GetLidarLastCalibTimestampSec(right_lidar_calib_result_file));
    // }
    // 获取当前是否处于在线标定中
    GetLidarOnlineCalibrationRunning();

}

void ProcessMFFDebugger(const std::shared_ptr<maf_std::Header>& data){
    JsonReader reader(data->frame_id, JsonLib::kYYJson);;
    std::string request_type{};
    reader.Get("req_type", request_type, std::string("unknown"));
    if(request_type == "overwrite" || request_type == "overwrite_undo"){
        ((MFF_MCORE::StateRoot*)MREG_VAL_GET(mff_root))->CommonConditionModify(data->frame_id);
    }else if(request_type == "event"){
        SM_LOCKGUARD();
        std::string event{};
        reader.Get("event_name", event, std::string("unknown"));
        MFF_LOG_INFO("Received event_name: %s",event.c_str());
        if(event != "unknown"){((MFF_MCORE::StateRoot*)MREG_VAL_GET(mff_root))->evt_exec(event);}
    }else if(request_type == "condition"){
        std::string ret = ((MFF_MCORE::StateRoot*)MREG_VAL_GET(mff_root))->CommonConditionStatus();
        MFF_LOG_INFO("Get condition: %s.", ret.c_str());
    }else if(request_type == "update_aurix_request"){
        SM_LOCKGUARD();
        auto data = std::make_shared<TMAS::msf_hmi::SysMToMFF>();
        reader.Get<uint32_t>("detail_req.PilotFucChoose", data->PilotFucChoose, 0);
        reader.Get<uint32_t>("detail_req.PrkingFucChoose", data->PrkingFucChoose, 0);
        reader.Get<uint8_t>("detail_req.PilotFucReq", data->PilotFucReq, 0);
        reader.Get<uint8_t>("detail_req.PrkingFucReq", data->PrkingFucReq, 0);
        reader.Get<uint8_t>("detail_req.APKCtlMode", data->APKCtlMode, 0);
        reader.Get<uint8_t>("detail_req.APKdircnReq", data->APKdircnReq, 0);
        ProcessLSystemManagerRequest(data);
    }else if(request_type == "enable_maf_response"){
        SM_LOCKGUARD();

        {
            auto &all_responses = MREG_VAL_GET(command_responses);
            MFF_FOR_START (auto& responses : all_responses){
                MFF_FOR_START (auto& response : responses.second.response_map){
                    response.second = true;
                    MFF_FOR_END
                }
                MFF_FOR_END
            }
        }
        {
            auto &all_responses = MREG_VAL_GET(im_command_responses);
            MFF_FOR_START (auto& responses : all_responses){
                MFF_FOR_START (auto& response : responses.second.response_map){
                    response.second = true;
                    MFF_FOR_END
                }
                MFF_FOR_END
            }
        }
        MREG_VAL_SET(save_env_info_response, true);
        MREG_VAL_SET(reset_parking_fusion_response, true);
    }else if(request_type == "disable_maf_response"){
        SM_LOCKGUARD();
        {
            auto &all_responses = MREG_VAL_GET(command_responses);
            MFF_FOR_START (auto& responses : all_responses){
                MFF_FOR_START (auto& response : responses.second.response_map){
                    response.second = false;
                    MFF_FOR_END
                }
                MFF_FOR_END
            }
        }
        {
            auto &all_responses = MREG_VAL_GET(im_command_responses);
            MFF_FOR_START (auto& responses : all_responses){
                MFF_FOR_START (auto& response : responses.second.response_map){
                    response.second = false;
                    MFF_FOR_END
                }
                MFF_FOR_END
            }
        }
        MREG_VAL_SET(save_env_info_response, false);
        MREG_VAL_SET(reset_parking_fusion_response, false);
    }
}

void ProcessMSDPlanningPlan(const std::shared_ptr<maf_planning::Planning> &data){
    MFF_MCORE::ProcessMSDPlanningPlan(data);
    const auto info = MREG_VAL_GET(cp_apa_planning_info);
    static uint32_t last_available_parkout_dir = 0;
    static uint32_t last_recommend_parkout_dir = 0;
    if(MREG_VALMEM_GET(cp_apa_planning_info, parking_wlc_slot) != 2){
        MREG_VALMEM_SET(wlc_report, wlc_entering_parking_slot_start_time_ms, NOW_MS);
    }
    if(info.available_park_out_direction !=UINT32_MAX && (info.available_park_out_direction != last_available_parkout_dir || info.recommend_park_out_direction != last_recommend_parkout_dir)){
        MFF_LOG_INFO("recv available_park_out_direction:%u, recommend_park_out_direction:%u",
                    info.available_park_out_direction, info.recommend_park_out_direction);
        last_available_parkout_dir = info.available_park_out_direction;
        last_recommend_parkout_dir = info.recommend_park_out_direction;
        //reset PakngOutDirEnb for rpa out when out dir has changed,  avoid to receive opposite dir
        MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb = 0;
        /*other_info.PakngOutDirEnb for RPA out
            bit0-3:
            0x1=PakngOutDirEnb_1_FlDirectionAble;——左前
            0x2=PakngOutDirEnb_2_FrDirectionAble;——右前
            0x4=PakngOutDirEnb_4_RlDirectionAble;——左后
            0x8=PakngOutDirEnb_8_RrDirectionAble;——右后
            bit4-7:
            0x1=ParkngSpc0ID_0x1;——推荐左前
            0x2=ParkngSpc0ID_0x2;——推荐右前
            0x4=ParkngSpc0ID_0x4;——推荐左后
            0x8=ParkngSpc0ID_0x8;——推荐右后
        */

        //Left Dir
        if((info.available_park_out_direction & 0xC2) != 0){
            setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 0);
            if((info.recommend_park_out_direction & 0xC2) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts = 0x2;
                setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 4);
            }
            else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts = 0x1;
                setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 4);
            }
        }
        else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts = 0;
            setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 0);
        }

        //Right Dir
        if((info.available_park_out_direction & 0x304) != 0){
            setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 1);
            if((info.recommend_park_out_direction & 0x304) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =  0x2;
                setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 5);
            }else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =  0x1;
                setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 5);
            }
        }
        else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =  0;
            setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 1);
        }

        //Back Right
        if(MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x1000) != 0){
            if((info.recommend_park_out_direction & 0x300) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
                    0x6;
            }else {
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
                        (info.available_park_out_direction & 0x300) != 0 ? 0x5 : 0x3;
            }
        }

        //Back left
        if(MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x800) != 0){
             if((info.recommend_park_out_direction & 0xC0) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
                    0x6;
            }else {
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
                        (info.available_park_out_direction & 0xC0) != 0 ?  0x5 : 0x3;
            }
        }

        //rear left
        if((info.available_park_out_direction & 0x10) != 0){
            if((info.recommend_park_out_direction & 0x10) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRLDircnSts =  0x2;
            }else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRLDircnSts =  0x1;
            }
        }
        else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRLDircnSts =  0;
        }

        //rear right
        if((info.available_park_out_direction & 0x20) != 0){
            if((info.recommend_park_out_direction & 0x20) != 0){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRRDircnSts =  0x2;
            }else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRRDircnSts =  0x1;
            }
        }
        else{
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRRDircnSts =  0;
        }

        //rpaout back left
        if((MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x800) != 0) ||
                (info.available_park_out_direction & 0x10) != 0){
            setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 2);
        }else{
            setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 2);
        }

        //rpaout back right
        if((MREG_VAL_GET(parkout_back_switch) && (info.available_park_out_direction & 0x1000) != 0) ||
                (info.available_park_out_direction & 0x20) != 0){
            setBitToOne(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 3);
        }else{
            setBitToZero(MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb, 3);
        }

        MFF_LOG_INFO("ParkingOutFLDircnSts:%d, ParkingOutFRDircnSts:%d, ParkingOutRRDircnSts:%d,ParkingOutRLDircnSts:%d, PakngOutDirEnb:%d", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts,
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts,
             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRRDircnSts,
             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutRLDircnSts,
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).other_info.PakngOutDirEnb);

        // if((info.available_park_out_direction & 0x1000) != 0){
        //     if((info.recommend_park_out_direction & 0x300) != 0){
        //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
        //             0x6;
        //     }else {
        //         if((info.available_park_out_direction & 0x300) != 0){
        //             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
        //                 0x5;
        //         }else{
        //             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts =
        //                 0x3;
        //         }
        //     }

        // }

        // if((info.available_park_out_direction & 0x800) != 0){
        //      if((info.recommend_park_out_direction & 0xC0) != 0){
        //         MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
        //             0x6;
        //     }else {
        //         if((info.available_park_out_direction & 0xC0) != 0){
        //             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
        //                 0x5;
        //         }else{
        //             MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts =
        //                 0x3;
        //         }
        //     }

        // }

        // MFF_LOG_INFO("ParkingOutFLDircnSts:%d, ParkingOutFRDircnSts:%d", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFLDircnSts,
        //     MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_out_dircn_struct.ParkingOutFRDircnSts);

        /*send sysM slot type according to park out dir,
        if available dir is PERPENDICULAR_FRONT/PERPENDICULAR_FRONT_LEFT/PERPENDICULAR_FRONT_RIGHT,
        current parkout slot type is PERPENDICULAR,
        else if available dir is PARALLEL_LEFT/PARALLEL_RIGHT,
        the slot type is PARALLEL*/
        //0x1:Parallel, 0x2:Perpendicular, 0x0:Unavailable
        // if((info.available_park_out_direction & 0x7) != 0){
        //     MREG_VAL_SET(apaout_slot_type, 2);
        // }
        // else if((info.available_park_out_direction & 0x1BC0) != 0){
        //     MREG_VAL_SET(apaout_slot_type, 1);
        // }
        // else{
        //     MREG_VAL_SET(apaout_slot_type, 0);
        // }
        // if(CM(IsCurrentInAPASearchingout)()){
        //     MREG_VAL_GET(apaout_slot_type) = GetParkOutSlotType();
        //     MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parkng_out_rcm =  MREG_VAL_GET(apaout_slot_type);
        // }
    }
    /*
    static bool isAvailableParkoutDir = false;
    bool checkDir = (info.available_park_out_direction !=UINT32_MAX) && ((info.available_park_out_direction & 0x3C7) != 0);
    if(true == MREG_VAL_GET(parkout_dir_need_debounce) &&
        (MREG_VAL_GET(current_timestamp_ms) - MREG_VAL_GET(parkout_dir_debounce_start_time_ms)  >
                                CFG_GET(max_parkout_dir_debounce_time_ms))){
                                    MREG_VAL_SET(parkout_dir_need_debounce, false);
     }

    if(checkDir != isAvailableParkoutDir){
        isAvailableParkoutDir = checkDir;
        MREG_VAL_SET(available_parkout_dir_flag, isAvailableParkoutDir);
        if(false == checkDir){
            MREG_VAL_SET(parkout_dir_need_debounce, true);
            MREG_VAL_SET(parkout_dir_debounce_start_time_ms, NOW_MS);
        }
        else{
            MREG_VAL_SET(parkout_dir_need_debounce, false);
        }
    }
    */
}

void ProcessMDEnableSignalCmd(const std::shared_ptr<maf_std::Header>& data){
    MFF_MCORE::ProcessMDEnableSignalCmd(data);
    //暂时添加该打印以验证md输出内容, 验证md链路正常后删除
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    std::vector<int> error_code_list;
    reader.Get<std::vector<int>>("error_code", error_code_list);
    if(!error_code_list.empty()){
        MFF_LOG_INFO("%s: %s", __FUNCTION__, data->frame_id.c_str());
    }
}

// executed at the end of every cycle to clear up
void RegistryRoutineEndingTask() {
    // reset
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.LaneChngSts_HMI, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr, 0);
    MREG_VALMEM_SET(MFF_RTE_DLPResult_Internal, DspWidthlnCndSts_Veh_HMI, 0);

    MREG_VALMEM_GET(mpilot_report, functioning_warning).clear();
    MREG_VALMEM_SET(mpilot_report, functioning_warning_hmi, 0);
    MREG_VALMEM_SET(mpilot_report, need_wait, false);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, FollowCarRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, FCTAActRpt, 0);
    MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[0], 0);
    // MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, reserved[2], 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.RCWWrnng, 0);
    // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI, 0);
    MREG_VAL_SET(cdc_speed_bump_confidence, 0.0);
    MREG_VAL_SET(cdc_speed_bump_distance, 0.0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, other_info.AIScnEngn, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,other_info.CAMsgIndcr, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,lidarctrl_info.RLidarSts, 0);
    MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal,lidarctrl_info.LLidarSts, 0);

    MREG_VALMEM_SET(start_msg_info, start_msg, 0);

    const auto& timeout_ms = CFG_GET( max_response_wait_time_ms);
    if (MREG_VAL_GET(current_timestamp_ms) > MREG_VAL_GET(last_hq_speed_stamp_ms) + timeout_ms) {
        MREG_VAL_GET(ddld_hq_report).speed_limit = 0;
        MREG_VAL_GET(ddld_hq_report).start_position = 0.0;
    }

    // UNP下默认发三级,
    if(CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 90);
    }else if(!CM(IsCurrentInPreactiveState)() && !CM(IsCurrentInHNPActiveState)()){    // preactive状态下不更新 HNP状态下不更新
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 0);
    }

    MREG_VALMEM_SET(start_msg_info, start_msg, 0);

    // UNP下默认发三级
    if(CM(IsCurrentInUNPActiveState)()){
        MREG_VALMEM_SET(MFF_RTE_SOAOutput_Internal,
                                planning_control.pla_con_ap_confidence_struct
                                    .APConfidenceInfoStruct_.APConfiRat, 90);
    }

    // MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI, 0);

    // resend SD map navigation routes which weren't responded by map provider in 30s
    // retry 5 times and then skip it
    auto& routes = MREG_VAL_GET(all_routes);
    auto& route_id = MREG_VAL_GET(active_route_id);
    if (routes.find(route_id) != routes.end()) {
        auto& route = routes[route_id];
        if (!route.response_processed && route.send_count < 5 &&
            NOW_NS - route.request_timestamp > 30000000000) {
            // erase the old cmd from processing map
            auto& processing = MREG_VAL_GET(processing_routes);
            MFF_FOR_START (const auto& item : processing) {
                if (item.second == route_id) {
                    processing.erase(item.first);
                    break;
                }
                MFF_FOR_END
            }
            MFF_MCORE::SendNavigationRoute(route_id);
        }
    }

    // reset the cfdi_info
    // auto& cfdi_info = MREG_VAL_GET(cfdi_info);
    // CFDIInfoMap().swap(cfdi_info);
}

void PrintLog() {
    uint64_t apa_log_counter = MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIParkngSts) +
                               MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, parking_info.AIParkngDsp) * 1000;
    if (MREG_VALMEM_GET(log_control, apa_state_log_counter) != apa_log_counter) {
        MFF_LOG_INFO("APA: ai_parking_state:%d ai_parking_warning:%d apa_mode:%d\n",
                     MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIParkngSts),
                     MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, parking_info.AIParkngDsp),
                     (int)MREG_VALMEM_GET(parking_report, apa_mode));
        MREG_VALMEM_SET(log_control, apa_state_log_counter, apa_log_counter);
    }

    apa_log_counter = (int)MREG_VAL_GET(suggested_parking_slot_id) +
                      (int)MREG_VAL_GET(chassis_report_widget)->GetCurrentGear() * 1000 +
                      (int)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMDrvrDetSts * 10000 +
                      (CM(IsDoorClosed)() ? 0 : 1) * 100000 + MREG_VAL_GET(suggested_parking_slot_id) * 1000000;
    if (MREG_VALMEM_GET(log_control, apa_state_log_counter2) != apa_log_counter) {
        MFF_LOG_INFO(
            "APA: state-> gear:%d driver:%d door_open:%d "
            " suggest_slot_id:%d, chosen_slot_code:%d, chosen_slot_id:%d",
            (int)MREG_VAL_GET(chassis_report_widget)->GetCurrentGear(),
            (int)MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMDrvrDetSts, CM(IsDoorClosed)() ? 0 : 1,
            (int)MREG_VAL_GET(suggested_parking_slot_id),
            (int)MREG_VAL_GET(chosen_parking_slot_code),
            (int)MREG_VAL_GET(chosen_parking_slot_id));
        MREG_VALMEM_SET(log_control, apa_state_log_counter2, apa_log_counter);
    }
    if(CM(IsCurrentInAPAState)()){
        MFF_LOG_INFO("RADS_Cur_state:%s, apa_status:%s. ",
        MREG_VAL_GET(rads_info).current_state ? MREG_VAL_GET(rads_info).current_state->name_get().c_str(): "no_state",
        MREG_VAL_GET(apa_status).c_str());
    }

    if (MREG_VALMEM_GET(epa_info, park_phase) > 0) {
         // print EPA info
        MFF_LOG_INFO("EPA: state-> ."
                "epa_phase:%d. AutodDrvngCndNotst:%d.front_dis:%d.rear_dis:%d. cneter_dis:%d."
                "move_to_right:%d.epa_mode:%d.adjust_sts:%d.",
                 static_cast<uint8_t>(MREG_VALMEM_GET(epa_info, park_phase)),
                 MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0]),
                 MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis,
                 MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis,
                 MREG_VALMEM_GET(epa_info,center_distance), MREG_VALMEM_GET(epa_info,epa_to_right),
                 MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis,
                 MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts);
    }
    
    MFF_LOG_DEBUG("CM(IsPNPPlanningReady)() IS %d CM(IsEnableAutoDriveReady)() is %d  CM(IsAutoDriveReady)() is %d IsPNPPlanningCompleteOk IS %d",
        static_cast<bool>(CM(IsPNPPlanningReady)()), static_cast<bool>(CM(IsEnableAutoDriveReady)()), static_cast<bool>(CM(IsAutoDriveReady)()), static_cast<bool>(CM(IsPNPPlanningCompleteOk)()));
    MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag, 
        "[%lu]\tCur_state:%s, Cur_apa_state:%s, tar_state:%s, "
        "previous_state:%s, sent=> "
        "FucScopeRpt:%d, "
        "PilotFucStsRpt:%d, PilotFucRpt:%d, AIPilotSysSts:%d,"
        "cruise_dis:%d, cruise_speed:%f, "
        "lane_change_info:(cp:(type:%u,status:%u,condition:%u,fail_reason:%u), "
        "hnp:(type:%u,status:%u,condition:%u,fail_reason:%u,merge:%f, hmi_type:%u,con_type:%u), "
        "unp:(type:%u,status:%u,condition:%u,fail_reason:%u,merge:%f, hmi_type:%u,con_type:%u, left: %u, right:%u)), "
        "CoDriving:(is_in_cod_mode:%d. pre_co_satisfied:%d.co_sent_msg_frame:%d. co_sent_msg_start_timestamp_ns:%lu),"
        "NOALightBlnkIndcr:%d, AIPilotMsgIndcr:%d, AIPiloTIntervQuit_HMI:%d, CAMsgIndcr: %d, "
        "AIPilotWrnng_HMI:%d,reserved[0]:%d,fault_info:%d,AutodDrvngCndNotst:%d,"
        "autohold_sys_sts:%d, adasactive:%d, speed(m/s):%f, dis_speed:%d, steering_angle:%f,"
        "is_auto_mode:%d,has_car_ahead:%d,voice_speed:%d,voice_distance:%d, "
        "road_type:%d,road_class:%d,"
        "road_form:%d, lane_count:%d,CnscutLaneChngCmpdNum:%u, "
        "CnscutLaneChngNum:%u, KeepPTRdyReq:%d,"
        "DrvrStrgDlvrdToq:%f,"
        "reserved[1]:%d, reserved[2]:%u, reserved[16]:%u , reserved[20]:%u ,ReservedPilotStsRequest[5]%u, epa_angle:%f, car longitude:%f, car latitude:%f,chosen_parking_out_direction:%d,ego_parking_slot_id:%d, apaout_slot_type:%d, MdOfPwrMd:%d, BCMtoIPD_Rsrv01:%d, IMCUtoIPD_Rsrv01:%d.\n",
        NOW_NS,
        (MREG_VAL_GET(current_state) ? MREG_VAL_GET(current_state)->name_get().c_str()
                                     : "no_state"),
        (MREG_VAL_GET(current_apa_state) ? MREG_VAL_GET(current_apa_state)->name_get().c_str()
                                     : "no_state"),
        (MREG_VAL_GET(target_state) ? MREG_VAL_GET(target_state)->name_get().c_str() : "no_state"),
        (MREG_VAL_GET(previous_state) ? MREG_VAL_GET(previous_state)->name_get().c_str()
                                      : "no_state"),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, FucScopeRpt),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSeldTrgtDistLvl_HMI),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotDrvrSelTrgtSpd_HMI),
        MREG_VALMEM_GET(cp_apa_planning_info, lane_change_type),
        MREG_VALMEM_GET(cp_apa_planning_info, lane_change_status),
        MREG_VALMEM_GET(cp_apa_planning_info, lane_change_condition_status),
        MREG_VALMEM_GET(cp_apa_planning_info, lane_change_fail_reason),
        MREG_VALMEM_GET(hnp_planning_info, lane_change_type),
        MREG_VALMEM_GET(hnp_planning_info, lane_change_status),
        MREG_VALMEM_GET(hnp_planning_info, lane_change_condition_status),
        MREG_VALMEM_GET(hnp_planning_info, lane_change_fail_reason),
        MREG_VALMEM_GET(hnp_planning_info, distance_to_merge_point),
        MREG_VALMEM_GET(hnp_planning_info, hmi_lane_change_type),
        MREG_VALMEM_GET(hnp_planning_info, concrete_request_type), 
        MREG_VALMEM_GET(unp_planning_info, lane_change_type),
        MREG_VALMEM_GET(unp_planning_info, lane_change_status),
        MREG_VALMEM_GET(unp_planning_info, lane_change_condition_status),
        MREG_VALMEM_GET(unp_planning_info, lane_change_fail_reason),
        MREG_VALMEM_GET(unp_planning_info, distance_to_merge_point),
        MREG_VALMEM_GET(unp_planning_info, hmi_lane_change_type),
        MREG_VALMEM_GET(unp_planning_info, concrete_request_type),
        MREG_VALMEM_GET(unp_planning_info, left_lane_status),
        MREG_VALMEM_GET(unp_planning_info, right_lane_status),
        MREG_VALMEM_GET(co_driving_info, is_in_cod_mode),
        MREG_VALMEM_GET(co_driving_info, pre_co_satisfied),
        MREG_VALMEM_GET(co_driving_info, co_sent_msg_frame),
        MREG_VALMEM_GET(co_driving_info, co_sent_msg_start_timestamp_ns),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.NOALightBlnkIndcr),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPilotMsgIndcr),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.AIPiloTIntervQuit_HMI),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.CAMsgIndcr),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.AIPilotWrnng_HMI),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[0]),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysFltSts),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, warning_info.reserved[0]),
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->AutoHoldSysSts,
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->AvtSts,
        MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS(),
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd,
        std::fabs(MREG_VAL_GET(chassis_report_widget)->GetSteeringWheelAngleByDegree()),
        CM(IsAutoDriveReady)() ? 1 : 0, MREG_VALMEM_GET(obstacle_info, has_car_ahead) ? 1 : 0,
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_CriSpdValu,
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->VceCntrl_DistanLevl, MREG_VAL_GET(road_type),
        MREG_VAL_GET(road_class), MREG_VAL_GET(road_form),MREG_VAL_GET(speed_limit_info_ddld).lane_count,
        //MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Code,MREG_VAL_GET(MFF_RTE_SOAWeather_Internal)->Name,
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngCmpdNum),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, pilot_info.CnscutLaneChngNum),
        MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, view_info.KeepPTRdyReq),
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq,
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[1]),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[2]),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]),
        MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[20]),
        MREG_VAL_GET(MFF_RTE_SystemManagerRequest_Internal)->ReservedPilotStsRequest[5],
        MREG_VALMEM_GET(epa_info,epa_angle),
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.Position.x_d,
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).position_service.pos_ego_pos_struct.Position.y_d,
        MREG_VAL_GET(chosen_parking_out_direction),
        MREG_VAL_GET(ego_parking_slot_id),
        MREG_VAL_GET(apaout_slot_type),
        MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->MdOfPwrMd,
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BCMtoIPD_Rsrv01,
        MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->IMCUtoIPD_Rsrv01
    );

    if(CFG_GET(lpnp_enable)&& 
        MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp) && CM(IsUnderGround)()){
        MFF_LOG_INFO("[MFF] => lpnp_state: %d, apa_state: %d, lpnp_parking_mode:%d, sent_can_state: %d. sent_sysm_state:%d."
            "lpnp_parking_warning:0x%x. apa_parking_warning:0x%x. sent_warning: 0x%x."
            "parking_lot_num: %lu, parking_space_code:%d, parking_space_id:%d."
            "underground:%d. sent_sysm_underground_status:%d."
            "Mapping switch:%d, Crusing switch:%d. rebuild_mapping switch:%d. current_running_mode:%d."
            "apa_can_exit:%d. rads_can_exit:%d. lpnp_can_exit:%d. match_status:%d. parking_lot_type:%d. mapping_status:%d."
            "target_parking_slot_available:%d.mla_egopose_status:%lu,TgtParkngSpcID_HMI:%u,distance_to_endpoint_of_map:%f.distance_to_target_park:%f",
                MREG_VALMEM_GET(lpnp_report, lpnp_parking_state),
                MREG_VALMEM_GET(apa_report, ai_parking_state),
                static_cast<uint8_t>(MREG_VALMEM_GET(lpnp_report, lpnp_parking_mode)),
                MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, system_state_info.AIParkngSts),
                MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, PrkingFucStsRpt),
                MREG_VALMEM_GET(lpnp_report, lpnp_parking_warning),
                MREG_VALMEM_GET(apa_report, ai_parking_warning),
                MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, parking_info.AIParkngDsp),
                MREG_VAL_GET(parking_lot_num),
                MREG_VAL_GET(lpnp_map_parking_space_code),
                MREG_VAL_GET(lpnp_mapping_parking_space_id),
            static_cast<bool>(CM(IsUnderGround)()), MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[4]),
            (int)MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, other_info.reserved2),
            (int)MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, parking_info.RembParkngInMapngResp),
            (int)MREG_VALMEM_GET(MFF_RTE_FunctionResult_Internal, view_info.BtmFilgDspCmd),
            static_cast<uint8_t>(MREG_VAL_GET(current_running_mode)),
            static_cast<bool>(CM(IsAPACanExit)()), static_cast<bool>(CM(IsRadsCanExit)()), static_cast<bool>(CM(IsLPNPCanExit)()),
            MREG_VAL_GET(pnp_planning_info).match_status,
            static_cast<uint8_t>(MREG_VALMEM_GET(parking_report, parking_lot_type)),
            MREG_VALMEM_GET(lpnp_mapping_info, mapping_status),
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.parking_spc_available,
            MREG_VALMEM_GET(lpnp_report, mla_egopose_status),
            MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.TgtParkngSpcID_HMI,
            MREG_VALMEM_GET(lpnp_report,distance_to_endpoint_of_map),
            MREG_VALMEM_GET(lpnp_report,distance_to_target_park));
    }
}

void InitDebounceManager(){
    auto& debounce_strategy_manager = MREG_VAL_GET(debounce_strategy_manager);
    // 增加新的debounce策略
    debounce_strategy_manager.Add("VEHICLE_STATIONARY", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedMPS() < 0.3;
    }, 200});

    debounce_strategy_manager.Add("SLOP_NEED_WARNING", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) > 3.0;
    }, 500});

    debounce_strategy_manager.Add("HIGHWAY_CHANGE_POINT_QUIT_WARNNING", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsDdldHnpRetainLaneChangePointMissedOnce)());
    }, 500});

    debounce_strategy_manager.Add("HIGHWAY_CHANGE_POINT_QUIT", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["HIGHWAY_CHANGE_POINT_QUIT_WARNNING"];
    }, 1500});

    debounce_strategy_manager.Add("IS_DRIVER_BELT_OK_OVER_TIME_QUIT", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsDriverBeltOk)());
    }, 100});

    debounce_strategy_manager.Add("LIDAR_FAILSAFE_ERROR", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::any_of(MREG_VAL_GET(lidar_block_flags).begin(), MREG_VAL_GET(lidar_block_flags).end(), [](bool lidar_failsafe){
            return lidar_failsafe;
        });
    }, 5000});
    //雷达遮挡2s后
    debounce_strategy_manager.Add("LIDAR_FAILSAFE_WARN_DELAY", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::any_of(MREG_VAL_GET(lidar_block_flags).begin(), MREG_VAL_GET(lidar_block_flags).end(), [](bool lidar_failsafe){
            return lidar_failsafe;
        });
    }, 2000});
    //雷达遮挡报警3s
    debounce_strategy_manager.Add("LIDAR_FAILSAFE_WARN_TIMING", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["LIDAR_FAILSAFE_WARN_DELAY"];
    }, 3000});

    debounce_strategy_manager.Add("IS_NEAR_SERVICE_AREA_ODD", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(is_near_service_area_odd);
    }, 300});

    debounce_strategy_manager.Add("IS_NEAR_SERVICE_AREA_ODD_OVERTIME", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(is_near_service_area_odd);
    }, 1000});

    debounce_strategy_manager.Add("Manual_Red_Light_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsTrafficLightRedNeedToRemind)());
    }, 2000});

    debounce_strategy_manager.Add("CP_ABNORMAL_LANE", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCpRetainAbnormalLane)());
    }, 300});
    
    debounce_strategy_manager.Add("CP_ABNORMAL_LANE_Reset", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsCpRetainAbnormalLane)());
    }, 400});
    
    debounce_strategy_manager.Add("CP_Degration_Abnormal_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCpDegradationInfoAbnormal)());
    }, 300});

    debounce_strategy_manager.Add("CP_Degration_Abnormal_Reset", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsCpDegradationInfoAbnormal)());
    }, 400});
    
    debounce_strategy_manager.Add("CP_Degration_Abnormal_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(CM(IsCpDegradationInfoAbnormal)());
    }, 10000});

    debounce_strategy_manager.Add("UNP_Uturn_Disable_Warning", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(unp_planning_info).disable_uturn_info_is_disable;
    }, 500});

    debounce_strategy_manager.Add("LaneChane_AIPilotMsgIndcr_195_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsLaneChaneAIPilotMsgIndcr195)());
    }, 300});

    debounce_strategy_manager.Add("LaneChane_AIPilotMsgIndcr_46_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsLaneChaneAIPilotMsgIndcr46)());
    }, 300});

    // 维持1s
    debounce_strategy_manager.Add("UNP_Unexpected_Lane_Change_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsUnexpectedLandChangOnNP)());
    }, 8000});

    //发送3帧，冷却30s, pre-off map path.
    debounce_strategy_manager.Add("UNP_LaneChangeNotSuccessful_BeforeLatestPoint_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(CM(IsLanChangeNotSuccessfulBeforeLatestPoint)());
    }, 30000});

    debounce_strategy_manager.Add("UNP_LaneChangeNotSuccessful_BeforeLatestPoint_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsLanChangeNotSuccessfulBeforeLatestPoint)());
    }, 300});

    //发送3帧，冷却30s, off map path.
    debounce_strategy_manager.Add("UNP_Vehicle_Off_Map_Path_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(CM(IsVehicleOffMapPath)());
    }, 30000});

    debounce_strategy_manager.Add("UNP_Vehicle_Off_Map_Path_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsVehicleOffMapPath)());
    }, 300});

    //发送3帧
    debounce_strategy_manager.Add("RWS_Auto_DrivingFn_Status_Error_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsErrorFuncDiagRWSSts)() && CM(IsCurrentInActiveState)());
    }, 300});

    // 满足条件3s后
    debounce_strategy_manager.Add("RWS_Auto_DrivingFn_Status_Error_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsErrorFuncDiagRWSSts)() && CM(IsCurrentInActiveState)());
    }, 3000});

    //溜坡提醒
    debounce_strategy_manager.Add("SLIP_WAY_WARNING_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsSlipWay)());
    }, 1000});
    debounce_strategy_manager.Add("CLEAR_SLIP_WAY_WARNING", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(!CM(IsSlipWay)());
    }, 200});
    //发送3帧后冷却30s
    debounce_strategy_manager.Add("UNP_NARROW_ROAD_REMINDER_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(CM(IsUNPDrivingOnUrban)()) && MREG_VAL_GET(unp_planning_info).narrow_road_warn_level == 1;
    }, 30000});
    
    debounce_strategy_manager.Add("UNP_NARROW_ROAD_REMINDER_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsUNPDrivingOnUrban)()) && MREG_VAL_GET(unp_planning_info).narrow_road_warn_level == 1;
    }, 300});
    // //强提醒
    // debounce_strategy_manager.Add("PILOT_IMAGE_FAILSAFE_STRONG_REMIND_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
    //     return MREG_VAL_GET(image_failsafe_strong_status) && (MREG_VAL_GET(image_failsafe_config) >> 1) & 1;
    // }, 3000});

    // debounce_strategy_manager.Add("PILOT_IMAGE_FAILSAFE_STRONG_REMIND_TIMING", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
    //     return MREG_VAL_GET(image_failsafe_strong_status) && MREG_VAL_GET(image_failsafe_config);
    // }, 3200});

    //弱提醒
    debounce_strategy_manager.Add("PILOT_IMAGE_FAILSAFE_WEAK_REMIND_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(image_failsafe_weak_status) && MREG_VAL_GET(image_failsafe_config) & 1;
    }, 300});

    debounce_strategy_manager.Add("PILOT_IMAGE_FAILSAFE_WEAK_REMIND_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(image_failsafe_weak_status) && MREG_VAL_GET(image_failsafe_config) & 1;
    }, 30000});

    debounce_strategy_manager.Add("UNP_Turn_tnproceted_Warning", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsUNPUnprotectedLeftTurnInIntersection)() || CM(IsUNPNoLightTurnInIntersection)());
    }, 500});

    debounce_strategy_manager.Add("UNP_Turn_tnproceted_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["UNP_Turn_tnproceted_Warning"];
    }, 300});

    debounce_strategy_manager.Add("UNP_Turn_tnproceted_Warning_Cooling", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["UNP_Turn_tnproceted_Warning"];
    }, 15000});

    debounce_strategy_manager.Add("POTENTIAL_COLLISION_RISK_KEEP", DebounceType::Debounce_Strategy_Keep, {[]() -> bool {
        return static_cast<bool>(CM(IsCurrentInNPActiveState)() && MREG_VAL_GET(unp_planning_info).has_potential_collision_risk);
    }, 300}); 
    debounce_strategy_manager.Add("RELEASE_ACCELERATOR_PEDAL_To_RedLight_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return !(bool)CM(IsNeedReleaseAcceleratorPedalToRedLight)();
    }, 15000});

    debounce_strategy_manager.Add("Send_Planning_Stop", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsCameraErrorOvertimeToInLaneBake)());
    }, 200});
    debounce_strategy_manager.Add("POTENTIAL_COLLISION_RISK_COOL", DebounceType::Debounce_Strategy_Cool, {[]() -> bool {
        return static_cast<bool>(CM(IsCurrentInNPActiveState)() && MREG_VAL_GET(unp_planning_info).has_potential_collision_risk);
    }, 30000}); 

    debounce_strategy_manager.Add("CP_Degradation_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCPDegradationWarning)());
    }, 3000});

    debounce_strategy_manager.Add("CP_Degradation_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsCPDegradationWarning)());
    }, 3200});

    debounce_strategy_manager.Add("ABS_TCS_ERROR_NEED_QUIT", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsABSOrTCSError)());
    }, 1500});

    debounce_strategy_manager.Add("Np_Limited_Msg_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsNpLimitedMsg)());
    }, 6000});

    debounce_strategy_manager.Add("Np_Limited_Msg_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Np_Limited_Msg_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Np_Limited_Msg_Timing", DebounceType::Debounce_Strategy_Timing, {[]() -> bool {
        return MREG_VAL_GET(debounce_strategy_manager)["Np_Limited_Msg_Keep"];
    }, 300}); 

    debounce_strategy_manager.Add("HMO_Active_Warning_KEEP", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsInHMOMode)());
    }, 1000});

    debounce_strategy_manager.Add("HMO_Active_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsInHMOMode)());
    }, 1200});

   debounce_strategy_manager.Add("Approach_Tool_Station_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsApproachingTollStation)());
    }, 500});

    debounce_strategy_manager.Add("Approach_Tool_Station_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Approach_Tool_Station_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Approach_Tool_Station_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Approach_Tool_Station_Delay"];
    }, 60000});

    debounce_strategy_manager.Add("ETCPreferredSwReq_On_Manual_Request_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsWarningInToolStation)() && (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 ==2));
    }, 300});

    debounce_strategy_manager.Add("ETCPreferredSwReq_On_Manual_Request_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["ETCPreferredSwReq_On_Manual_Request_Delay"];
    }, 300});

    debounce_strategy_manager.Add("ETCPreferredSwReq_On_ETC_Request_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsWarningInToolStation)() && (MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->drving_assistance_to_mff.ReservedSwitch9 ==1));
    }, 300});

    debounce_strategy_manager.Add("ETCPreferredSwReq_On_ETC_Request_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["ETCPreferredSwReq_On_ETC_Request_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Etc_Start_Stop_Remind_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsNeedEtcStartStopRemind)());
    }, 2000});

    debounce_strategy_manager.Add("Etc_Start_Stop_Remind_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Etc_Start_Stop_Remind_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Entering_Toll_Station_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsEnteringTollStationToEtc)());
    }, 300});

    debounce_strategy_manager.Add("Entering_Toll_Station_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Entering_Toll_Station_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Delay"];
    }, 60000});

    debounce_strategy_manager.Add("Entering_Toll_Station_Manual_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsEnteringTollStationToManual)()) ;
    }, 300});

    debounce_strategy_manager.Add("Entering_Toll_Station_Manual_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Entering_Toll_Station_Manual_Delay"];
    }, 300});

    debounce_strategy_manager.Add("Passing_Toll_Station_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsPassingTollStation)());
    }, 300});

    debounce_strategy_manager.Add("Passing_Toll_Station_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Passing_Toll_Station_Delay"];
    }, 300});

    debounce_strategy_manager.Add("NP_OverSpeedReminder_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsNPOverSpeedReminder)());
    }, 300});
    
    //冷却 10s
    debounce_strategy_manager.Add("NP_OverSpeedReminder_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(CM(IsNPOverSpeedReminder)());
    }, 10000});

    debounce_strategy_manager.Add("CP_OverSpeedReminder_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsVehicleOverCPSpeedLimit)());
    }, 300});

    //tmps 
    debounce_strategy_manager.Add("TPMS_Warning_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsTirPressWarning)());
    }, 500});

    debounce_strategy_manager.Add("TPMS_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(tpms_warning_flag);
    }, 3000});

    debounce_strategy_manager.Add("TPMS_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(tpms_warning_flag);
    }, 3200});
    
    //收到故障计时3s退UNP
    debounce_strategy_manager.Add("UNP_ACTIVE_DEMOTE", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return !static_cast<bool>(CM(IsMDCanRetainUNPOnce)());
    }, 3000});
    //有MD故障并且在UNP状态时 发送三帧报警 
    debounce_strategy_manager.Add("UNP_ACTIVE_DEMOTE_MD_REMIND", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCurrentInUNPActiveState)()) && !static_cast<bool>(CM(IsMDCanRetainUNPOnce)());
    }, 350});

    debounce_strategy_manager.Add("HNP_Fog_Set_Speed_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RrFogLghtOn;
    }, 30000});

    debounce_strategy_manager.Add("IsSendRouteOverLimitFiveSeconds", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return  (MREG_VAL_GET(current_timestamp_s) - MREG_VAL_GET(send_route_mode_time)) > 5 && !static_cast<bool>(CM(IsRoutingComplete)());
    }, 300});

    debounce_strategy_manager.Add("Rb_Warn_Detour_Brake_Keep", DebounceType::Debounce_Strategy_Keep, {[]() -> bool {
        return static_cast<bool>(CM(IsCurrentInNPActiveState)() && MREG_VAL_GET(unp_planning_info).rb_risk_hmi);
    }, 3000});

    debounce_strategy_manager.Add("Rb_Warn_Detour_Brake_Timing", DebounceType::Debounce_Strategy_Timing, {[]() -> bool {
        return static_cast<bool>(CM(IsCurrentInNPActiveState)() && MREG_VAL_GET(unp_planning_info).rb_risk_hmi);
    }, 3000});

    debounce_strategy_manager.Add("Rb_Warn_Detour_Brake_Cool", DebounceType::Debounce_Strategy_Cool, {[]() -> bool {
        return MREG_VAL_GET(debounce_strategy_manager)["Rb_Warn_Detour_Brake_Timing"];
    }, 15000});

    debounce_strategy_manager.Add("HNP_Wiper_Set_Speed_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts == 5 || MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts == 6;
    }, 30000});

    debounce_strategy_manager.Add("HNP_Beam_Set_Speed_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn || MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn;
    }, 30000});
    //收到故障计时3s退HNP
    debounce_strategy_manager.Add("HNP_ACTIVE_DEMOTE", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return !static_cast<bool>(CM(IsMDCanRetainHNPOnce)());
    }, 3000});
    //有MD故障并且在UNP状态时 发送三帧报警 
    debounce_strategy_manager.Add("HNP_ACTIVE_DEMOTE_MD_REMIND", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCurrentInHNPActiveState)()) && !static_cast<bool>(CM(IsMDCanRetainHNPOnce)());
    }, 350});

    //左右雷达其中一个有故障 并且在UNP激活状态时 发送三帧报警
    debounce_strategy_manager.Add("UNP_ACTIVE_DEMOTE_LIDAR_REMIND", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsCurrentInUNPActiveState)()) && static_cast<bool>(CM(IsUnpRestrainLidarErrorFromMD)());
    }, 350});
    //人驾拨杆报警3帧
    debounce_strategy_manager.Add("UNP_DEMOTE_LIDAR_REMIND", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(lidar_warning) && static_cast<bool>(CM(IsUnpRestrainLidarErrorFromMD)());
    }, 350});
    debounce_strategy_manager.Add("Throttle_Override_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return (static_cast<bool>(CM(IsThrottleOverride)()))&&
        (MREG_VAL_GET(driver_request_pilotactive_time_ns) + 3.0 * SEC_TO_NS < NOW_NS);
    }, 300});

    debounce_strategy_manager.Add("Throttle_Override_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return (static_cast<bool>(CM(IsThrottleOverride)()))&&
        (MREG_VAL_GET(driver_request_pilotactive_time_ns) + 3.0 * SEC_TO_NS < NOW_NS);
    }, 300});

    debounce_strategy_manager.Add("Throttle_Override_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Throttle_Override_Timing"];
    }, 3000});

    debounce_strategy_manager.Add("NP_Dynamic_Occupation_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsDynamicConstruction)());
    }, 3000});

    debounce_strategy_manager.Add("NP_Dynamic_Occupation_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsDynamicConstruction)());
    }, 100});

    debounce_strategy_manager.Add("NP_Dynamic_Occupation_Warning_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsDynamicConstruction)());
    }, 500});

    debounce_strategy_manager.Add("NP_Dynamic_Occupation_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Delay"];
    }, 3000});

    debounce_strategy_manager.Add("NP_Dynamic_Occupation_Warning_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["NP_Dynamic_Occupation_Warning_Timing"];
    }, 30000});

    debounce_strategy_manager.Add("NP_No_Dynamic_Occupation_Warning_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsNotDynamicConstruction)());
    }, 500});

    debounce_strategy_manager.Add("Control_Failsafe_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsControlFailsafe)());
    }, 500});

    debounce_strategy_manager.Add("Control_Failsafe_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Control_Failsafe_Delay"];
    }, 500});

    debounce_strategy_manager.Add("Control_Failsafe_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Control_Failsafe_Delay"];
    }, 3000});

    debounce_strategy_manager.Add("NP_Traffic_Jam_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsTrafficJamBad)());
    }, 2000});

    debounce_strategy_manager.Add("NP_Traffic_Jam_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Delay"];
    }, 3000});
    //冷却30s
    debounce_strategy_manager.Add("NP_Traffic_Jam__Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam_Delay"];
    }, 3000});
    debounce_strategy_manager.Add("NP_Traffic_Jam_Warning_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["NP_Traffic_Jam__Timing"];
    }, 30000});

    debounce_strategy_manager.Add("NP_No_TrafficJamBad_Warning_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsNotTrafficJamBad)());
    }, 500});
    
    debounce_strategy_manager.Add("FCTA_Warn_Type_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return MREG_VAL_GET(fcta_warn_type) == 0;
    }, 200});

    debounce_strategy_manager.Add("NP_Abnormal_Degradation_Warning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(abnormal_downgrade_acc_flag);
    }, 2000});

    debounce_strategy_manager.Add("NP_Abnormal_Degradation_Warning_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(abnormal_downgrade_acc_flag);
    }, 2000});

    debounce_strategy_manager.Add("Warning_Tollpole_Passing_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsWarningTollpolePassing)());
    }, 300});

    debounce_strategy_manager.Add("Warning_Tollpole_Passing_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Warning_Tollpole_Passing_Delay"];
    }, 3000});

    debounce_strategy_manager.Add("Warning_Tollpole_Passing_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Warning_Tollpole_Passing_Delay"];
    }, 3200});

    debounce_strategy_manager.Add("Latest_Lane_Change_Point_Remind_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsLatestLaneChangePointRemind)());
    }, 500});

    debounce_strategy_manager.Add("Latest_Lane_Change_Point_Remind_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Latest_Lane_Change_Point_Remind_Delay"];
    }, 15000});


    debounce_strategy_manager.Add("Latest_Lane_Change_Point_Remind_Downgrade", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsLatestLaneChangePointDowngrade)());
    }, 500});

    debounce_strategy_manager.Add("Is_Not_Follow_The_Navigation_Route", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsNotFollowNavigationRoute)());
    }, 500});

    debounce_strategy_manager.Add("Missing_Ramp_Remind_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsMissingRampRemind)());
    }, 500});

    debounce_strategy_manager.Add("Missing_Ramp_Remind_Cool", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Missing_Ramp_Remind_Delay"];
    }, 15000});

    debounce_strategy_manager.Add("Missing_Ramp_Downgrade", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(CM(IsMissingRampDowngrade)());
    }, 500});
    debounce_strategy_manager.Add("RELEASE_ACCELERATOR_PEDAL_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return static_cast<bool>(!CM(IsNeedReleaseAcceleratorPedal)());
    }, 15000});

    debounce_strategy_manager.Add("Lane_Borrow_Info_COOL", DebounceType::Debounce_Strategy_Cool, {[]()->bool{
        return MREG_VAL_GET(unp_planning_info).lane_borrow_status == true;
    }, 30000});

    //dms提醒 第一次发送400ms
    debounce_strategy_manager.Add("DMS_No_Reaction_Warnning_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return static_cast<bool>(CM(IsDriverNoReactionWarnning)());
    }, 300});

    debounce_strategy_manager.Add("Hands_Off_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return static_cast<bool>(!CM(IsHandsOn)() && std::fabs(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq) < MREG_VAL_GET(mff_config).hands_off_drvr_strg_dlvrd_toq);
    }, 3000});

    debounce_strategy_manager.Add("Hands_On_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(CM(IsHandsOn)() || CM(IsManuallyTakeOver)());
    }, 100});

    debounce_strategy_manager.Add("Crossing_Lane_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return static_cast<bool>(!CM(IsCrossLane)() || CM(IsManuallyTakeOver)());
    }, 100});

    //人机共驾 碰撞降级ACC 后自动升级
    debounce_strategy_manager.Add("Is_ACC_Auto_UpGrade_Keep", DebounceType::Debounce_Strategy_Keep, {[]()->bool{
        return MREG_VAL_GET(is_need_to_acc_with_hmo_warning_flag) && static_cast<bool>(CM(IsCurrentInPilotActiveState)() || CM(IsCurrentInUNPActiveState)());
    }, 1000});

    debounce_strategy_manager.Add("Is_ACC_Auto_UpGrade_Timing", DebounceType::Debounce_Strategy_Timing, {[]()->bool{
        return MREG_VAL_GET(debounce_strategy_manager)["Is_ACC_Auto_UpGrade_Keep"];
    }, 1100});

    debounce_strategy_manager.Add("Manual_TakeOver_Drvr_Strg_Dlvrd_Toq_Delay", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrStrgDlvrdToq) > MREG_VAL_GET(mff_config).manual_takeover_drvr_strg_dlvrd_toq;
    }, 200});

    
    debounce_strategy_manager.Add("EPA_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) > 5.0;
    }, 300});
    debounce_strategy_manager.Add("APA_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.max_slope_degree);
    }, 300});
    debounce_strategy_manager.Add("RPA_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking).max_rpa_slope_degree;
    }, 300});
    debounce_strategy_manager.Add("LPNP_RETAIN_MAPPING_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.max_lpnp_retain_mapping_slope_degree);
    }, 300});
    debounce_strategy_manager.Add("LPNP_ENTER_MAPPING_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.max_lpnp_enter_mapping_slope_degree);
    }, 300});
    debounce_strategy_manager.Add("LPNP_RETAIN_CRUISING_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.max_lpnp_retain_cruising_slope_degree);
    },300});
    debounce_strategy_manager.Add("LPNP_ENTER_CRUISING_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.max_lpnp_enter_cruising_slope_degree);
    }, 300});   
    debounce_strategy_manager.Add("RADS_SLOP_OVER_THRESHOLD_CONDITION", DebounceType::Debounce_Strategy_Delay, {[]()->bool{
        return std::fabs(MREG_VALMEM_GET(pose_info, current_slope_degree)) >
                 CFG_GET(parking.rads.max_rads_slope_degree);
    }, 300});
}   


void InitRegistry() {
    hdmap::mdk::HorizonConfig config{};
    config.trans_from_map_ = false;
    //MAPKIT = hdmap::mdk::HorizonKit::create(config);
    auto& all_status = MREG_VAL_GET(camera_status);
    CameraStatus init_status{CameraStatusType::OK, CameraCalibStatusType::OK};
    all_status[CameraSourceEnum::CAMERA_SOURCE_FRONT_FAR] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_FRONT_WIDE] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_LEFT_FRONT] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_LEFT_REAR] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_REAR_MID] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_RIGHT_FRONT] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_RIGHT_REAR] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_FRONT_FISHEYE] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_LEFT_FISHEYE] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_RIGHT_FISHEYE] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_REAR_FISHEYE] = init_status;
    all_status[CameraSourceEnum::CAMERA_SOURCE_BEV] = init_status;

    MREG_VAL_GET(speed_limits)[SpeedLimitSource::PERCEPTION] = {};
    MREG_VAL_GET(speed_limits)[SpeedLimitSource::SD_MAP] = {};
    MREG_VAL_GET(speed_limits)[SpeedLimitSource::HD_MAP] = {};
    MREG_VAL_GET(speed_limits)[SpeedLimitSource::ESR] = {};

    // camera cfdi
    MREG_VAL_GET(timestamp_mffstart) = NOW_S; // sec
    MREG_VAL_GET(timestamp_cameraservice) = NOW_S;

    MREG_VAL_GET(sdmap_speed_limits).reserve(1000);
    MREG_VAL_GET(sdmap_camera_speed_limits).reserve(1000);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.env_road_mark_struct.RoadMarkArray_.resize(26);

    MREG_VAL_GET(smooth_object_arrary).ObjectArray_.clear();

    MREG_VAL_GET(lidar_block_flags).resize(2);

    // These messages will send out every cycle to keep RTE and SOA node updated
    MREG_EXEC_ADD([]() -> bool { return true; },
                  []() -> void {
                    FUNCTION_COSTTIME_MONITOR(
                      //for lpnp
                      if(CFG_GET( lpnp_enable)){
                        MFF_MCORE::QueryParkingLotMapEveryMinute();
                        // 防止gnss不再发送topic导致消星失败
                        if(NOW_MS - MREG_VAL_GET(gnss_data_cache)->header.stamp * 0.000001 > 0.8 * SEC_TO_MS){
                            ProcessSensorGnssRtk(MREG_VAL_GET(gnss_data_cache));
                        }
                      }
                      SendDIDMessage();
                      SendDiagnosticData();
                      // publish PMA request
                      SendPMARequest();
                    //   SendResetEnvRequest();
                      SendFuncTMToCan();
                      SendCalMFFToAdapter();
                    //   SendDLPRes();  // 合并到了Dt_RECORD_MFFToCanAdapter里面
                      SendSOAOutput();
                      SendSOADataUploadOutput();
                      MFF_MCORE::SendMFFInfo();
                      SendMFFInfoV2();
                      SendHmiAppInfo();
                      SendCERequest();
                      SendSuspensionReport();
                      SendLidarAck();
                      // publish uss searching
                      //   SendUssRequest();
                      SendFotaInfo();
                      SendControllerRequest();
                      CheckSafetyModuleStatus();
                      SendMainFuncManagerToSysM();
                      SendSentryStatusInfo();
                      SendSuppressCameraDetectionRequest();
                      //发送DIY角点数据
                      SendParkingFusionSelfSelectedParkingSlot();
                      // PrintLog  RegistryRoutineEndingTask 放在最后
                      SendAPAIntelligentDrivingTripReport();
                      SendParkStyleSetRequest();
                      SendMEBRequest();
                      //新增函数必须写在PrintLog()之前！！！
                      PrintLog();
                      RegistryRoutineEndingTask();)
                  });
}

//***************IM new add below****************
struct LimitedRange {
    double x_min{};
    double x_max{};
    double y_min{};
    double y_max{};
};

struct ELKObjInfo {
    uint8_t vehicle_type{};
    double relative_position_x{};
    double relative_position_y{};
    double relative_velocity_x{};
    double relative_velocity_y{};
};

void ProcessELKObject(const std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data) {
    /* construct limited range */
    static LimitedRange left_limited_range{};
    static LimitedRange right_limited_range{};

    static bool has_inited_config{false};
    if (!has_inited_config) {
        const auto &range_length = CFG_GET(elk.obj_select_range.length);
        const auto &range_width = CFG_GET(elk.obj_select_range.width);
        MFF_LOG_INFO("[%s]: Get limited range params: length{%lf}, width{%lf}.", 
            __func__, range_length, range_width);

        const auto &vehicle_param_config = MREG_VAL_GET(vehicle_param);
        const auto half_width = vehicle_param_config.vehicle_width / 2.0;
        const auto x_center = vehicle_param_config.vehicle_length / 2.0
            - vehicle_param_config.distance_from_rear_bumper_to_rear_axle;

        left_limited_range.x_min = x_center - range_length / 2.0;
        left_limited_range.x_max = x_center + range_length / 2.0;
        left_limited_range.y_min = half_width;
        left_limited_range.y_max = half_width + range_width;

        right_limited_range.x_min = x_center - range_length / 2.0;
        right_limited_range.x_max = x_center + range_length / 2.0;
        right_limited_range.y_min = -(half_width + range_width);
        right_limited_range.y_max = -half_width;

        has_inited_config = true;
    }


    /* clear global interface */
    auto &reserved_ldp = MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, ReservedLDPLDWResponse);
    MFF_FOR_START (auto &ele : reserved_ldp) {
        ele = 0;
        MFF_FOR_END
    }
    auto &reserved_avp = MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reservedAVPfloat);
    MFF_FOR_START (auto &ele : reserved_avp) {
        ele = 0.0;
        MFF_FOR_END
    }


    /* select objects */
    std::vector<ELKObjInfo> left_objs{};
    std::vector<ELKObjInfo> right_objs{};
    MFF_FOR_START (const auto &object : data->perception_fusion_objects_data) {
        // object's type must be vehicle or bicyclist, tricyclist
        bool is_veh = (object.type_info.type.value == ObjectTypeEnum::OBJECT_TYPE_VEHICLE);
        bool is_bicyc = (object.type_info.type.value == ObjectTypeEnum::OBJECT_TYPE_VRU &&
                            object.type_info.vru_type.value == VRUTypeEnum::VRU_TYPE_BICYCLIST);
        bool is_tricyc = (object.type_info.type.value == ObjectTypeEnum::OBJECT_TYPE_VRU &&
                            object.type_info.vru_type.value == VRUTypeEnum::VRU_TYPE_TRICYCLIST);
        if (!is_veh && !is_bicyc && !is_tricyc) {
            continue;
        }

        // cal object type info
        uint8_t obj_type_info{0};
        if (is_veh) {
            obj_type_info = object.type_info.type.value * 10 + object.type_info.vehicle_type.value;
        } else if (is_bicyc || is_tricyc) {
            obj_type_info = object.type_info.type.value * 10 + object.type_info.vru_type.value;
        }

        // vehicle must be in limited range
        auto is_inside_rec = [](const LimitedRange &limited_range, const Point3d &pos) {
            return ((pos.x >= limited_range.x_min && pos.x <= limited_range.x_max) &&
                    (pos.y >= limited_range.y_min && pos.y <= limited_range.y_max));
        };
        bool is_in_left_range = is_inside_rec(left_limited_range, object.relative_position);
        bool is_in_right_range = is_inside_rec(right_limited_range, object.relative_position);
        if (!is_in_left_range && !is_in_right_range) {
            continue;
        }

        ELKObjInfo elk_obj_info{};
        elk_obj_info.vehicle_type = obj_type_info;
        elk_obj_info.relative_position_x = object.relative_position.x;
        elk_obj_info.relative_position_y = object.relative_position.y;
        elk_obj_info.relative_velocity_x = object.relative_velocity.x;
        elk_obj_info.relative_velocity_y =  object.relative_velocity.y;

        if (is_in_left_range) {
            left_objs.emplace_back(elk_obj_info);
        } else if (is_in_right_range) {
            right_objs.emplace_back(elk_obj_info);
        }

        MFF_FOR_END
    }


    /* pub res if here is roi objects */
    if (!left_objs.empty()) {
        std::sort(left_objs.begin(), left_objs.end(), [](const ELKObjInfo &a, const ELKObjInfo &b) {
            return a.relative_position_y < b.relative_position_y;
        });

        const auto &left_obj_a = left_objs[0];
        reserved_ldp[0] = left_obj_a.vehicle_type;
        reserved_avp[0] = left_obj_a.relative_position_x;
        reserved_avp[1] = left_obj_a.relative_position_y;
        reserved_avp[2] = left_obj_a.relative_velocity_x;
        reserved_avp[3] = left_obj_a.relative_velocity_y;

        if (left_objs.size() >= 2) {
            const auto &left_obj_b = left_objs[1];
            reserved_ldp[1] = left_obj_b.vehicle_type;
            reserved_avp[6] = left_obj_b.relative_position_x;
            reserved_avp[7] = left_obj_b.relative_position_y;
            reserved_avp[8] = left_obj_b.relative_velocity_x;
            reserved_avp[9] = left_obj_b.relative_velocity_y;
        }
    }

    if (!right_objs.empty()) {
        std::sort(right_objs.begin(), right_objs.end(), [](const ELKObjInfo &a, const ELKObjInfo &b) {
            return a.relative_position_y < b.relative_position_y;
        });

        const auto &right_obj_a = right_objs[0];
        reserved_ldp[2] = right_obj_a.vehicle_type;
        reserved_avp[12] = right_obj_a.relative_position_x;
        reserved_avp[13] = right_obj_a.relative_position_y;
        reserved_avp[14] = right_obj_a.relative_velocity_x;
        reserved_avp[15] = right_obj_a.relative_velocity_y;

        if (right_objs.size() >= 2) {
            const auto &right_obj_b = right_objs[1];
            reserved_ldp[3] = right_obj_b.vehicle_type;
            reserved_avp[18] = right_obj_b.relative_position_x;
            reserved_avp[19] = right_obj_b.relative_position_y;
            reserved_avp[20] = right_obj_b.relative_velocity_x;
            reserved_avp[21] = right_obj_b.relative_velocity_y;
        }
    }
}

static inline float NormalizeAngle(float angle) {
    if (angle > M_PI) {
        angle -= 2 * M_PI;
    } else if (angle < -M_PI) {
        angle += 2 * M_PI;
    }

    return angle;
}

static inline double CaculateRelativeDistance(maf_perception_interface::Point3d relative_position) {
    return std::sqrt(relative_position.x * relative_position.x + relative_position.y * relative_position.y);  // do not consider z
}

static inline double CaculateAbsoluteSpeed(maf_perception_interface::Vector3d velocity) {
    return std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y) * MS_TO_KMH;  // m/s -> km/h
}


void ProcessHighlightScene(const std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data) {
    /* get scene config */
    // get scene_multipeople_config
    const static uint16_t set_multipeople_pedes_count =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_multipeople_config.number_of_people));
    const static uint64_t set_multipeople_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_multipeople_config.duration_time) * SEC_TO_MICRO);

    // get scene_openroad_config
    const static uint16_t set_openroad_ego_speed =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_openroad_config.ego_speed));
    const static uint64_t set_openroad_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_openroad_config.duration_time) * SEC_TO_MICRO);

    // get scene_trafficjam_config
    const static uint16_t set_trafficjam_ego_speed =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_trafficjam_config.ego_speed));
    const static uint64_t set_trafficjam_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_trafficjam_config.duration_time) * SEC_TO_MICRO);
    const static uint16_t set_trafficjam_distance =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_trafficjam_config.vehicle_distance));

    // get scene_wheelbarrow_config
    const static uint16_t set_wheelbarrow_pedes_count =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_wheelbarrow_config.number_of_people));
    const static uint64_t set_wheelbarrow_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_wheelbarrow_config.duration_time) * SEC_TO_MICRO);
    const static uint16_t set_wheelbarrow_distance =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_wheelbarrow_config.wheelbarrow_distance));

    // get scene_runninglane_config
    const static uint16_t set_runninglane_pedes_speed =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_runninglane_config.pedestrian_speed));
    const static uint16_t set_runninglane_pedes_count =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_runninglane_config.pedestrian_running));
    const static uint64_t set_runninglane_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_runninglane_config.duration_time) * SEC_TO_MICRO);

    // get scene_highway_config
    const static uint16_t set_highway_ego_speed =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_highway_config.ego_speed));
    const static uint64_t set_highway_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_highway_config.duration_time) * SEC_TO_MICRO);

    // get scene_driverlane_config
    const static uint64_t set_driverlane_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_driverlane_config.duration_time) * SEC_TO_MICRO);

    // get scene_overspeed_config
    const static uint16_t set_overspeed_threshold =
        static_cast<uint16_t>(CFG_GET( scene_config.scene_overspeed_config.speed_threshold));
    const static uint64_t set_overspeed_duration_us =
        static_cast<uint64_t>(CFG_GET( scene_config.scene_overspeed_config.duration_time) * SEC_TO_MICRO);


    /* define debounce variable */
    // multi people scene
    static uint64_t start_multipeople_time_us = 0;
    static bool is_waiting_multipeople = false;

    // open road scene
    static uint64_t start_openroad_time_us = 0;
    static bool is_waiting_openroad = false;

    // traffic jam scene
    static uint64_t start_trafficjam_time_us = 0;
    static bool is_waiting_trafficjam = false;

    // wheelbarrow scene
    static uint64_t start_wheelbarrow_time_us = 0;
    static bool is_waiting_wheelbarrow = false;

    // running lane scene
    static uint64_t start_runninglane_time_us = 0;
    static bool is_waiting_runninglane = false;

    // highway scene
    static uint64_t start_highway_time_us = 0;
    static bool is_waiting_highway = false;

    // driver lane scene
    static uint64_t start_driverlane_time_us = 0;
    static bool is_waiting_driverlane = false;

    // overspeed scene
    static uint64_t start_overspeed_time_us = 0;
    static bool is_waiting_overspeed = false;


    /* get current perception res */
    uint64_t curr_time_us = MTIME()->timestamp().us();
    auto curr_ego_speed = MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->ClstrDspdVehSpd;  // km/h?

    uint16_t vehicle_count = 0;
    uint16_t jam_veh_count = 0;
    uint16_t vru_count = 0;
    uint16_t pedestrian_count = 0;
    uint16_t front_pedes_count = 0;
    uint16_t running_pedes_count = 0;
    uint16_t nearby_wheelbarrow_count = 0;

    MFF_FOR_START (const auto &obj : data->perception_fusion_objects_data) {
        auto relative_dis = CaculateRelativeDistance(obj.relative_position);

        auto yaw_normalized = NormalizeAngle(obj.relative_heading_yaw);
        auto is_in_front = (yaw_normalized >= -M_PI / 2) && (yaw_normalized <= M_PI / 2);

        auto absolute_speed = CaculateAbsoluteSpeed(obj.velocity);

        if (obj.type_info.type.value == 1) {  // vehicle
            vehicle_count++;

            if (is_in_front) {
                if (relative_dis <= set_trafficjam_distance) {
                    jam_veh_count++;
                }
            }
        } else if (obj.type_info.type.value == 2) {  // vru
            vru_count++;

            if (obj.type_info.vru_type.value == 1) {  // pedestrian
                pedestrian_count++;

                if (is_in_front) {  // front pedestrian
                    front_pedes_count++;
                }

                if (absolute_speed > set_runninglane_pedes_speed) {  // running pedestrian
                    running_pedes_count++;
                }
            } else if (obj.type_info.vru_type.value == 4) {
                if (relative_dis <= set_wheelbarrow_distance) {  // nearby wheelbarrow
                    nearby_wheelbarrow_count++;
                }
            }
        }
        MFF_FOR_END
    }


    /* check scene */
    uint8_t lane_sts = 0x00;
    uint8_t assist_hmi_sts = 0x00;
    // multi people scene
    if (front_pedes_count >= set_multipeople_pedes_count) {
        if (!is_waiting_multipeople) {
            start_multipeople_time_us = curr_time_us;
            is_waiting_multipeople = true;
        }

        if (curr_time_us - start_multipeople_time_us >= set_multipeople_duration_us) {
            lane_sts |= 0x01;
            is_waiting_multipeople = false;
            MFF_LOG_INFO("[%s] : Detect multi people scene.", __func__);
        }
    } else {
        is_waiting_multipeople = false;
    }

    // open road scene
    auto veh_vru_count = vehicle_count + vru_count;
    if (veh_vru_count == 0 && curr_ego_speed > set_openroad_ego_speed) {
        if (!is_waiting_openroad) {
            start_openroad_time_us = curr_time_us;
            is_waiting_openroad = true;
        }

        if (curr_time_us - start_openroad_time_us >= set_openroad_duration_us) {
            lane_sts |= 0x02;
            is_waiting_openroad = false;
            MFF_LOG_INFO("[%s] : Detect open road scene.", __func__);
        }
    } else {
        is_waiting_openroad = false;
    }

    // traffic jam scene
    if ((jam_veh_count > 0) && (curr_ego_speed > 0 && curr_ego_speed < set_trafficjam_ego_speed)) {
        if (!is_waiting_trafficjam) {
            start_trafficjam_time_us = curr_time_us;
            is_waiting_trafficjam = true;
        }

        if (curr_time_us - start_trafficjam_time_us >= set_trafficjam_duration_us) {
            lane_sts |= 0x04;
            is_waiting_trafficjam = false;
            MFF_LOG_INFO("[%s] : Detect traffic jam scene.", __func__);
        }
    } else {
        is_waiting_trafficjam = false;
    }

    // wheelbarrow scene
    if ((pedestrian_count < set_wheelbarrow_pedes_count) &&
        (nearby_wheelbarrow_count > 0)) {
        if (!is_waiting_wheelbarrow) {
            start_wheelbarrow_time_us = curr_time_us;
            is_waiting_wheelbarrow = true;
        }

        if (curr_time_us - start_wheelbarrow_time_us >= set_wheelbarrow_duration_us) {
            lane_sts |= 0x08;
            is_waiting_wheelbarrow = false;
            MFF_LOG_INFO("[%s] : Detect wheelbarrow scene.", __func__);
        }
    } else {
        is_waiting_wheelbarrow = false;
    }

    // running lane scene
    if (running_pedes_count >= set_runninglane_pedes_count) {
        if (!is_waiting_runninglane) {
            start_runninglane_time_us = curr_time_us;
            is_waiting_runninglane = true;
        }

        if (curr_time_us - start_runninglane_time_us >= set_runninglane_duration_us) {
            lane_sts |= 0x10;
            is_waiting_runninglane = false;
            MFF_LOG_INFO("[%s] : Detect running lane scene.", __func__);
        } else {
            is_waiting_runninglane = false;
        }
    }

    // highway scene
    if (curr_ego_speed > set_highway_ego_speed) {
        if (!is_waiting_highway) {
            start_highway_time_us = curr_time_us;
            is_waiting_highway = true;
        }

        if (curr_time_us - start_highway_time_us >= set_highway_duration_us) {
            lane_sts |= 0x20;
            is_waiting_highway = false;
            MFF_LOG_INFO("[%s] : Detect highway scene.", __func__);
        }
    } else {
        is_waiting_highway = false;
    }

    // driver lane scene
    if (CM(IsCrossingLane)(false)) {
        if (!is_waiting_driverlane) {
            start_driverlane_time_us = curr_time_us;
            is_waiting_driverlane = true;
        }

        if (curr_time_us - start_driverlane_time_us >= set_driverlane_duration_us) {
            lane_sts |= 0x40;
            is_waiting_driverlane = false;
            MFF_LOG_INFO("[%s] : Detect driver lane scene.", __func__);
        }
    } else {
        is_waiting_driverlane = false;
    }

    // overspeed scene
    if (curr_ego_speed > set_overspeed_threshold) {
        if (!is_waiting_overspeed) {
            start_overspeed_time_us = curr_time_us;
            is_waiting_overspeed = true;
        }

        if (curr_time_us - start_overspeed_time_us >= set_overspeed_duration_us) {
            assist_hmi_sts |= 0x01;
            is_waiting_overspeed = false;
            MFF_LOG_INFO("[%s] : Detect overspeed scene.", __func__);
        }
    } else {
        is_waiting_overspeed = false;
    }

    // fail safe scenes
    auto camera_status = MREG_VAL_GET(camera_status);  // MREG_SIG(camera_status, mff::ep33l::main::CameraStatusMap)
    // dirty blockage scene
    MFF_FOR_START (const auto &cam : camera_status) {
        if (cam.second.failsafe_status== CameraFailsafeType::DIRTY_BLOCKAGE) {
            assist_hmi_sts |= 0x02;
            MFF_LOG_INFO("[%s] : Detect dirty blockage scene.", __func__);
            break;
        }
        MFF_FOR_END
    }
    // heavy blur scene
    MFF_FOR_START (const auto &cam : camera_status) {
        if (cam.second.failsafe_status == CameraFailsafeType::HEAVY_BLUR) {
            assist_hmi_sts |= 0x04;
            MFF_LOG_INFO("[%s] : Detect heavy blur scene.", __func__);
            break;
        }
        MFF_FOR_END
    }
    // out of calibration scene
    MFF_FOR_START (const auto &cam : camera_status) {
        if (cam.second.failsafe_status == CameraFailsafeType::OUT_OF_CALIBRATION) {
            assist_hmi_sts |= 0x08;
            MFF_LOG_INFO("[%s] : Detect out of calibration scene.", __func__);
            break;
        }
        MFF_FOR_END
    }


    /* send scene trigger signal to CFDI*/
    uint32_t trigger_signal = ((assist_hmi_sts << 8) | lane_sts);
    if (trigger_signal != 0x0000) {
        SetInfoForCFDI("scene", trigger_signal);
        MFF_LOG_INFO("[%s] : Send scene trigger signal: 0x%04x to CFDI.", __func__, trigger_signal);
    }


    /* write AutoLaneChangeHMISts and TrafficLightAssistHMISts for SOA*/
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.auto_lane_change_hmi_sts = lane_sts;  // update global variables in each fucntion call
    if (lane_sts != 0) {
        MFF_LOG_INFO("[%s] : Send auto_lane_change_hmi_sts: %u to mff_soa.", __func__, lane_sts);
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.traffic_light_assist_hmi_sts = assist_hmi_sts;
    if (assist_hmi_sts != 0) {
        MFF_LOG_INFO("[%s] : Send traffic_light_assist_hmi_sts: %u to mff_soa.", __func__, assist_hmi_sts);
    }


    /* debug print*/

    MFF_LOG_DEBUG("[%s] Object detection statistic results: \
    {vehicle_count: %u}; \
    {jam_veh_count: %u}; \
    {vru_count: %u}; \
    {pedestrian_count: %u}; \
    {front_pedes_count: %u}; \
    {running_pedes_count: %u}; \
    {nearby_wheelbarrow_count: %u}."
    , __func__
    , vehicle_count, jam_veh_count, vru_count, pedestrian_count
    , front_pedes_count, running_pedes_count, nearby_wheelbarrow_count);

    MFF_LOG_DEBUG("[%s] Ego-vehicle status: \
    {curr_ego_speed: %u}; \
    {IsCrossingLane: %u}."
    , __func__
    , curr_ego_speed, (bool)CM(IsCrossingLane)(false));

    /* debug print*/
}

void ProcessHighlightModelOutput(const std::shared_ptr<maf_std::Header> &data) {
    if (data == nullptr) {
        MFF_LOG_ERROR("[%s]: Data is null.", __func__);
        return;
    }

    std::string error;
    auto model_output_json = mjson::Json::parse(data->frame_id, error);
    if (!error.empty()) {
        MFF_LOG_ERROR("[%s]: Parse frame_id '%s' failed: %s.", __func__, data->frame_id.c_str(), error.c_str());
        return;
    }

    mjson::Reader model_output_reader(model_output_json);
    model_output_reader.expand_environment_varialbe();
    auto scene = model_output_reader.get<uint8_t>("scene", false, 255);
    auto score = model_output_reader.get<float>("score", false, 0.0);
    auto camera_id = model_output_reader.get<uint8_t>("camera_id", false, 0);

    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display1 = static_cast<uint32_t>(scene);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display2 = score * 1000;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.high_light_moment_display.HighLightMoment_Display3 = static_cast<uint32_t>(camera_id);
    MREG_VAL_SET(light_state,true);
    MFF_LOG_INFO("[%s]: Send highlight model output res to mff_soa: scene: %u, score: %f.",
                    __func__, scene, score);
}

void ProcessIMPlanningInfo(const std::shared_ptr<maf_std::Header>& data) {
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // if (NOW_NS - data->stamp > 300000000) return;
    // auto& info = MREG_VAL_GET(im_planning_info);
    // info.report_timestamp_ns = data->stamp;

    JsonReader reader(data->frame_id, JsonLib::kYYJson);

    int64_t epa_obstacle_id = -1;
    float epa_obstacle_rel_dist = 0.0;
    bool epa_obstacle_is_static = true;
    // process apa obstacle info
    auto& epa_obstacle_ahead = MREG_VALMEM_GET(epa_info, epa_obstacle_ahead);
    reader.Get<bool>("cipv_info.lead_one_blocked", epa_obstacle_ahead, false);

    auto& epa_obstacle_appear_once = MREG_VALMEM_GET(epa_info, epa_obstacle_appear_once);
    reader.Get<bool>("cipv_info.block_flag", epa_obstacle_appear_once, false);

    if(MREG_VALMEM_GET(epa_info, park_phase) > static_cast<uint8_t>(LEPAPhase::PLANNING_OK)){
        auto& hmi_trajectory_info =
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).planning_control.pla_con_obs_avdance_trck_info_struct;
        hmi_trajectory_info = {0};
        if (reader.HasKey("trajectory_info")) {
            hmi_trajectory_info.TimeStamp = data->stamp / 1000000; // ms
            hmi_trajectory_info.Active = 1;

            std::vector<float> poly_curve;
            reader.Get<std::vector<float>>("trajectory_info.polynomial_curve", poly_curve);
            if (poly_curve.size() >= 6) {
                hmi_trajectory_info.a0 = poly_curve[0];
                hmi_trajectory_info.a1 = poly_curve[1];
                hmi_trajectory_info.a2 = poly_curve[2];
                hmi_trajectory_info.a3 = poly_curve[3];
                hmi_trajectory_info.a4 = poly_curve[4];
                hmi_trajectory_info.a5 = poly_curve[5];
            }
            reader.Get<float>("trajectory_info.end_point_x", hmi_trajectory_info.end);
            float remain_distance;
            reader.Get<float>("trajectory_info.remaining_distance", remain_distance);
            MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, parking_info.AutodDrvngRestDist_HMI,
                            remain_distance);
        }
    }
}

void ProcessIMEPAInfo(const std::shared_ptr<maf_std::Header> &data){
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    // MFF_LOG_INFO("received epa_line_info.");
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    int l_f_dis = 0;
    int l_r_dis = 0;
    int r_f_dis = 0;
    int r_r_dis = 0;
    auto& l_edge_type = MREG_VALMEM_GET(epa_info,left_edge_type);
    auto& r_edge_type = MREG_VALMEM_GET(epa_info,right_edge_type);
    reader.Get<int>("l_f_dis", l_f_dis, 0);
    reader.Get<int>("l_r_dis", l_r_dis, 0);
    reader.Get<int>("r_f_dis", r_f_dis, 0);
    reader.Get<int>("r_r_dis", r_r_dis, 0);
    reader.Get<uint8_t>("left_type", l_edge_type, 255);
    reader.Get<uint8_t>("right_type", r_edge_type, 255);
    MFF_LOG_INFO("received epa_line_info.l_f_dis:%d.l_r_dis:%d.r_f_dis:%d.r_r_dis:%d,received edge_type, left_type:%d, right_type:%d.",l_f_dis,l_r_dis,r_f_dis,r_r_dis,l_edge_type, r_edge_type);
    // MFF_LOG_INFO("received edge_type, left_type:%d, right_type:%d.", l_edge_type, r_edge_type);
        int8_t move_dis = 15;
        //0x1: fixed distance, 0x2: not fixed distance straighten
        if(IsEPAStandby(MREG_VAL_GET(current_apa_state))){
            if(MREG_VALMEM_GET(epa_info,epa_to_right)){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.DirectionRecommended = 0x2;
                if((r_f_dis == 255) && (r_r_dis == 255)){//not get available edge distance
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = move_dis;
                    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = move_dis;
                    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                    MREG_VALMEM_GET(epa_info,center_distance) = move_dis;
                    MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                    // MFF_LOG_INFO("epa_line_info is unavilable.");
                }else if(((r_f_dis > 0) && (r_r_dis > 0)) || ((r_f_dis < -100) && (r_r_dis < -100))){//within safety distance or over 100cm
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = move_dis;
                    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = move_dis;
                    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                    MREG_VALMEM_GET(epa_info,center_distance) = move_dis;
                    MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                    // MFF_LOG_INFO("epa_line_info is within safety distance or over 100cm.");
                }else{
                    CalculateEPADistance2Version(static_cast<double>(r_f_dis), static_cast<double>(r_r_dis), true);
                    if(CM(IsEPARelativeYawOutofRange)(static_cast<double>(r_f_dis), static_cast<double>(r_r_dis), true)){
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = move_dis;
                        MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = move_dis;
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = move_dis;
                        MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = move_dis;
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                        MREG_VALMEM_GET(epa_info,center_distance) = move_dis;
                        MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                        // MFF_LOG_INFO("epa_line_info is outof yaw range.");
                    }else{
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x2;
                        MREG_VALMEM_GET(epa_info,epa_angle) = CalculateEPAAngle(static_cast<double>(r_f_dis), static_cast<double>(r_r_dis), true);
                    }
                }
            }else{
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.park_adjust_rcmnd.DirectionRecommended = 0x1;
                if((l_f_dis == 255) && (l_r_dis == 255)){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = -move_dis;
                    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = -move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = -move_dis;
                    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = -move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                    MREG_VALMEM_GET(epa_info,center_distance) = - move_dis;
                    MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                    MFF_LOG_INFO("epa_line_info is unavilable.");
                }else if(((l_f_dis < 0) && (l_r_dis < 0)) || ((l_f_dis > 100) && (l_r_dis > 100))){
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = -move_dis;
                    MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = -move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = -move_dis;
                    MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = -move_dis;
                    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                    MREG_VALMEM_GET(epa_info,center_distance) = - move_dis;
                    MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                    MFF_LOG_INFO("epa_line_info is within safety distance or over 100cm.");
                }else{
                    CalculateEPADistance2Version(static_cast<double>(l_f_dis), static_cast<double>(l_r_dis), false);
                    if(CM(IsEPARelativeYawOutofRange)(static_cast<double>(l_f_dis), static_cast<double>(l_r_dis), false)){
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = - move_dis;
                        MREG_VALMEM_GET(epa_info,front_wheel_horizontally_dis) = - move_dis;
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = - move_dis;
                        MREG_VALMEM_GET(epa_info,rear_wheel_horizontally_dis) = - move_dis;
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
                        MREG_VALMEM_GET(epa_info,center_distance) = - move_dis;
                        MREG_VALMEM_GET(epa_info,epa_angle) = 0.0;
                        MFF_LOG_INFO("epa_line_info is outof yaw range.");
                    }else{
                        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x2;
                        MREG_VALMEM_GET(epa_info,epa_angle) = CalculateEPAAngle(static_cast<double>(l_f_dis), static_cast<double>(l_r_dis), false);
                    }
                }
            }
            auto& aiparking_roadedge = MREG_VAL_GET(MFF_SOA_FusionGroundLine);
            ProcessFusionGroundLine(aiparking_roadedge);
        }
}

void ProcessParkingFusionManualApaParkingIn(const std::shared_ptr<maf_std::Header> &data){
    if(nullptr == data){
        MFF_LOG_ERROR("ProcessParkingFusionManualApaParkingIn data is nullptr");
        return;
    }

    std::string command{};
    std::string reason{};
    int slot_type = 0, slot_id = 0;

    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    reader.Get<std::string>("command", command, "");
    reader.Get<std::string>("reason", reason, "");
    reader.Get<int>("slot_type", slot_type, 0);
    reader.Get<int>("slot_id", slot_id, 0);

    if(!reason.empty() || !command.empty()){
        MFF_LOG_INFO("ProcessParkingFusionManualApaParkingIn command:%s, reason:%s, slot_type:%d, slot_id:%d",
                 command.c_str(), reason.c_str(), slot_type, slot_id);
        if(!command.compare("activate")){
            MREG_VAL_SET(apa_status, "manual_apa_parking_in");    SendStatusToParkingFusion(ParkingFusionRequestStatus::MANUAL_APA_PARKING_IN);

            MFF_LOG_INFO("set manual_apa_parking_in status: %s", MREG_VAL_GET(apa_status).c_str());
        }
        else if(!command.compare("complete")){
            if(!reason.compare("success") && IsValidSlotType(slot_type)){
                SendSaveEnviromentInfoRequst();
                MFF_LOG_INFO("Manual APA parkin success, SendSaveEnviromentInfoRequst!!");
            }
            else{
                MREG_VAL_SET(send_reset_flag, true);
                MREG_VAL_GET(enter_reset_flag_odo) = MREG_VAL_GET(pose_info).current_odometry;
                SetBits(0, 0x2, MREG_VALMEM_GET(MFF_RTE_SystemManagerResponse_Internal, reserved[16]));
                MFF_LOG_INFO("Manual APA parkin fail, reason %s, SendResetToParkingFusion!!", reason.c_str() );
            }
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
        }
        else if(!command.compare("abort")){
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
            MFF_LOG_INFO("abort command received Manual APA parkin.");
        }
    }
}

void ProcessParkFusionEnvResponse(const std::shared_ptr<maf_std::Header> &data, ParkFusionEnvResponseType type){
       if(nullptr == data || type == ParkFusionEnvResponseType::NONE){
        MFF_LOG_ERROR("ProcessParkFusionEnvResponse data is nullptr");
        return;
    }

    std::string  success = "success", fail = "fail";
    bool result = false;

    if(success == data->frame_id){
        result = true;
    }
    else if(fail == data->frame_id){
        result = false;
    }
    else{
        MFF_LOG_ERROR(" receive fault string from parkFusion env response,str:%s, type:%d.",
        data->frame_id.c_str(), (int)type);
        return;
    }
    if(ParkFusionEnvResponseType::SAVE == type){
        MREG_VAL_SET(save_env_info_response, result);
        MFF_LOG_INFO(" recv save_env_info_response, result is :%d", result);
        //保存环境信息请求，收到success回复之后，需要发送清除缓存的请求
        if(true == result){
            //收到成功之后，设置为wait_in默认状态
            MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
            // SendResetToParkingFusion();
            MREG_VAL_SET(send_reset_flag, true);
            MREG_VAL_GET(enter_reset_flag_odo) = MREG_VAL_GET(pose_info).current_odometry;
            if(CM(IsCurrentInMappingActiveState)()){
                MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_parking_timestamp_ns = NOW_NS;
                TriggerEvent(MFF_MCORE::EVT_RequestAPASearchingOut);
                MFF_LOG_INFO("Finish Parking and Trigger searchingout.");
            }
        }
    }
    else if(ParkFusionEnvResponseType::RESET == type){
        MREG_VAL_SET(reset_parking_fusion_response, result);
        MFF_LOG_INFO("recv reset_parking_fusion_response, result is :%d", result);
    }

}

void ProcessParkingFusoinNodesStatus(const std::shared_ptr<maf_framework_status::NodesStatus>& data){
    MFF_FOR_START (auto& node : data->nodes_status) {
        if(node.detail_status == 0xF6FE){
            MFF_LOG_DEBUG("Received nodes status for module(%d, status: %d, detail_status:%d). message:%s.", node.node_type,
                        node.status, node.detail_status, node.message.c_str());
            auto node_type = static_cast<node_status::NodeType>(node.node_type);
            auto node_status = static_cast<node_status::Status>(node.status);
            auto& node_report = MREG_VAL_GET(all_nodes_report)[node_type];
            node_report.status = node_status;
            node_report.detail_status = static_cast<node_status::DetailStatus>(node.detail_status);
            node_report.task_type = static_cast<node_status::TaskType>(node.task_type);
            node_report.report_timestamp_ns = NOW_NS;
            if (node_status != node_status::Status::STOP &&
                node_status != node_status::Status::STOPPING &&
                node_status != node_status::Status::RUNNING_ERROR &&
                node_status != node_status::Status::PENDING) {
                node_report.last_normal_timestamp_ns = node_report.report_timestamp_ns;
                if (node_status != node_status::Status::RUNNING_WARNING) {
                    node_report.warning_started_timestamp_ns = 0;
                } else if (node_report.warning_started_timestamp_ns == 0) {
                    node_report.warning_started_timestamp_ns = node_report.last_normal_timestamp_ns;
                }
            }
        }
        MFF_FOR_END
    }
}

void ProcessIMModuleResponse(const ModuleType module, uint32_t command_id, bool result) {
    auto& all_resp_map = MREG_VAL_GET(im_command_responses);
    if (all_resp_map.find(command_id) != all_resp_map.end() &&
        all_resp_map.at(command_id).response_map.find(module) !=
            all_resp_map.at(command_id).response_map.end()) {
        MFF_LOG_INFO("ProcessIMModuleResponse. Received response for cmd (%d) from module(%d): (%d)..", command_id,
                     static_cast<int>(module), (int)result);
        all_resp_map.at(command_id).response_map.at(module) = result;
    }
}

void ProcessIMModuleStatus(const std::shared_ptr<maf_framework_status::ModuleStatus>& data) {
    uint8_t module_type = data->module_type.value;
    auto& status_map = MREG_VAL_GET(im_all_module_status);
    status_map[module_type].report_timestamp_ns = data->header.stamp;
    status_map[module_type].status = data->status;
    status_map[module_type].detail_status = data->detail_status;
    status_map[module_type].message = data->message;
}

void ProcessFusionParkingSlotMapping(const std::shared_ptr<maf_std::Header>& data){
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    if (CM(IsCurrentInLPNPState)()) {
        // 获取自车所在车位的lpnp/pnp地图id和感知车位id
        auto& ego_map_parking_slot_id = MREG_VAL_GET(ego_map_parking_slot_id);
        auto& ego_fusion_parking_slot_id = MREG_VAL_GET(ego_fusion_parking_slot_id);
        reader.Get("ego_map_slot_id", ego_map_parking_slot_id, uint32_t(0));
        reader.Get("ego_perception_slot_id", ego_fusion_parking_slot_id, uint32_t(0));
        MFF_LOG_INFO("%s,ego_map_slot_id = %d,ego_perception_slot_id = %d",__FUNCTION__,ego_map_parking_slot_id,ego_fusion_parking_slot_id);
    }

    if (CM(IsCurrentInLPNPCruising)() || CM(IsCurrentInLPNPStandby)()||CM(IsCurrentInLPNPCrusingParkingNearby)()) {
        auto& fusion_parking_space_id = MREG_VAL_GET(lpnp_mapping_parking_space_id);
        std::string lpnp_map_parking_space_id = std::to_string(MREG_VAL_GET(lpnp_map_parking_space_code));
        
        // Assign fusion_parking_space_id if lpnp_map_parking_space_id (key) is found
        reader.Get(lpnp_map_parking_space_id.c_str(), fusion_parking_space_id, uint32_t(0));
        // TODO@cc parking fusion 在v4.2.13后对于无效值不再输出，待项目上都升级到v4.2.13后, 删除下方判断
        // Discard invalid values
        const uint32_t kMinInvalidParkingSpaceId = 10000;
        if (fusion_parking_space_id > kMinInvalidParkingSpaceId) {
            fusion_parking_space_id = 0;
        }
        MFF_LOG_INFO("%s: lpnp_map_parking_space_id = %s, fusion_parking_space_id = %d", __FUNCTION__,
                     lpnp_map_parking_space_id.c_str(), fusion_parking_space_id);
    }

    {
        JsonReader reader(data->frame_id, JsonLib::kYYJson);
        std::vector<std::string> keys = reader.GetKeys();
        auto& during_cruising_parking_lot_map = MREG_VALMEM_GET(lpnp_report, during_cruising_parking_lot_map); // parking_slot_track_id: map_id
        during_cruising_parking_lot_map.clear();
        MFF_FOR_START(auto key: keys){
            uint32_t parking_slot_track_id;
            reader.Get(key.c_str(), parking_slot_track_id, uint32_t(0));
            if (std::all_of(key.begin(), key.end(), ::isdigit)) {
                during_cruising_parking_lot_map[parking_slot_track_id] = std::stoi(key);
                MFF_LOG_DEBUG("Get key map_code:%s. space_id:%d.", key.c_str(), parking_slot_track_id);
            }
            MFF_FOR_END;
        }

    }
    if((CM(IsCurrentInLPNPStandby)() && CM(IsCurrentInAPAStandby)() && CM(IsCurrentInRADSStandby)()) ||
        CM(IsLpnpParkingModeCruising)()){
            MFF_LOG_INFO("%s. %s.", __FUNCTION__, data->frame_id.c_str());
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.ReservedStatus32 = data->frame_id.c_str();

    if(MREG_VAL_GET(lpnp_mapping_parking_space_id) == 0){
        MREG_VALMEM_SET(parking_report, parking_space_status,LPNPParkingSpaceStatus::SPACE_NOT_JUDGE);
    }

}

void ProcessPerceptionLandmarkData(const std::shared_ptr<maf_perception_interface::RoadLinePerception>& data){

    auto& stop_line_reports = MREG_VAL_GET(stop_line_report);
    stop_line_reports.clear();
    StopLineReport stop_line_report_tmp{};
    MFF_FOR_START (size_t idx = 0; idx < data->lane_perception.lanes.size(); idx++) {
        const auto& lane = data->lane_perception.lanes.at(idx);
        if(lane.is_horizontal_line){
            long sum_x = 0;
            long sum_y = 0;
            long sum_z = 0;
            int stopline_size = lane.points_3d_x.size();
            MFF_FOR_START (int i = 0; i < stopline_size ; ++i){
                sum_x += lane.points_3d_x[i];
                sum_y += lane.points_3d_y[i];
                sum_z += lane.points_3d_z[i];
                MFF_FOR_END
            }

            float center_point_x= sum_x / (stopline_size);

            if(center_point_x < 0 || center_point_x > 100 ){
                continue;
            }
            stop_line_report_tmp.center_point.resize(2);
            stop_line_report_tmp.center_point[0].x= lane.points_3d_x[0];
            MFF_LOG_INFO("stop_line_report_tmp.center_point.x %f",lane.points_3d_x[0]);
            stop_line_report_tmp.center_point[0].y= lane.points_3d_y[0];
            stop_line_report_tmp.center_point[0].z= lane.points_3d_z[0];
            stop_line_report_tmp.center_point[1].x= lane.points_3d_x[stopline_size-1];
            stop_line_report_tmp.center_point[1].y= lane.points_3d_y[stopline_size-1];
            stop_line_report_tmp.center_point[1].z= lane.points_3d_z[stopline_size-1];
            stop_line_report_tmp.id.id = lane.track_id;
            float angle_temp =
            std::atan2(lane.points_3d_y[stopline_size - 1] - lane.points_3d_y[0],
                        lane.points_3d_x[stopline_size - 1] - lane.points_3d_x[0]);
            stop_line_report_tmp.angle = angle_temp > 0 ? angle_temp : angle_temp + M_PI;
            stop_line_reports.push_back(stop_line_report_tmp);

        }
        MFF_FOR_END
    }
    if(!stop_line_reports.empty()){
        std::sort(stop_line_reports.begin(), stop_line_reports.end(),
        [](StopLineReport a, StopLineReport b){
            return std::abs(a.center_point[0].x) < std::abs(b.center_point[0].x);
        });
    }

    // MFF_LOG_INFO("ProcessPerceptionLandmarkData stop_line_reports size() is %ld", stop_line_reports.size());
}

void ProcessLPNPMappingInfo(const std::shared_ptr<maf_system_manager::LPNPMappingInfo>& data) {
    if(nullptr == data){
        MFF_LOG_ERROR("data is nullptr");
        return;
    }

    if(!CFG_GET( lpnp_enable)){
        return;
    }

    auto& info = MREG_VAL_GET(lpnp_mapping_info);
    info.failure_case =  data->failure_case.value;
    JsonReader reader_slot(data->header.frame_id, JsonLib::kYYJson);
    reader_slot.Get("is_in_slot", info.is_in_slot, 0);

    MFF_MCORE::ProcessLPNPMappingInfo(data);
    MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).update_mapping_status_timestamp_ns = NOW_NS;


    //计算楼层
    const auto summary = data -> summary;
    JsonReader reader(summary, JsonLib::kYYJson);

    auto& mapping_max_floor_number = MREG_VALMEM_GET(lpnp_report, mapping_max_floor_number);
    auto& mapping_min_floor_number = MREG_VALMEM_GET(lpnp_report, mapping_min_floor_number);

    MREG_VALMEM_GET(lpnp_report, mapping_floor_number) = data->floor_id;

    //计算总楼层
    const auto current_floor_number = MREG_VALMEM_GET(lpnp_report, mapping_floor_number);

    if (current_floor_number > mapping_max_floor_number){
        mapping_max_floor_number = current_floor_number;
    }
    if (current_floor_number < mapping_min_floor_number){
        mapping_min_floor_number = current_floor_number;
        MFF_LOG_INFO("mapping min_floor:%f.", mapping_min_floor_number);
    }

    if(reader.HasKey("total_distance")){
        reader.Get<float>("total_distance", MREG_VALMEM_GET(lpnp_report, total_learning_distance), 0.0);
        MFF_LOG_INFO("mapping total distance:%f.", MREG_VALMEM_GET(lpnp_report, total_learning_distance));
    }

    if(CM(IsLpnpParkingModeMapping)()){
        //学习距离
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_buld_map_dstnc = static_cast<uint16_t>(data->learning_distance);

        //减速带数量
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.passed_spd_bmp_cnt = static_cast<uint8_t>(data->speed_bump_num);
        MFF_LOG_DEBUG("speed_bump_num:%d.", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.passed_spd_bmp_cnt);

        //验图百分比
        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_61_MAP_CHECK)){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status6.ReservedSubElement_u8 = data->path_verify_rate;
        }

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts2 = std::floor(std::abs(mapping_min_floor_number));
        MFF_LOG_INFO("Mapping total floor:%d. min_floor:%f.",
                      MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts2, mapping_min_floor_number);

    }

    //for hmi display
    static std::set<uint64_t> parking_space_id{};
    if(CM(IsLpnpParkingModeMapping)()){

        //for hmi debug
        mjson::Json::object &landmarks_info = MREG_VAL_GET(landmarks_info_object);
        mjson::Json::array mapping_pillar_array;
        mjson::Json::array speed_bumper_array{};
        mjson::Json::array wall_array{};
        mjson::Json::array parking_slot_array{};


        //auto& hmi_list = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).env_fusion_model.road_obstacle_struct.RoadObstacleArray_;
        //hmi_list.clear();
        auto& hmi_trajectory_point_list =
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.mem_parking_map_buld_hstry_path.PathString;
        auto& hmi_parking_slot_list =
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_parking_spc_struct.ParkingSpcList;
        hmi_trajectory_point_list.clear();
        if(CM(IsLpnpParkingModeMapping)() &&
           (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE))){
                hmi_parking_slot_list.clear();
        }
        MFF_FOR_START (auto& live_map_element : data->live_map) {
            /*
            //pillar
            MFF_FOR_START (auto& pillar: live_map_element.pillars){
                if (pillar.points.size() != 4)
                    continue;
                maf_mff_soa::SOA_RoadObstacleInfo hmi_pillar = {};
                hmi_pillar.Type = 6;
                hmi_pillar.Geometry.resize(4);
                hmi_pillar.Geometry[0].x_f = pillar.points[0].x;
                hmi_pillar.Geometry[0].y_f = pillar.points[0].y;
                hmi_pillar.Geometry[0].z_f = pillar.points[0].z;
                hmi_pillar.Geometry[1].x_f = pillar.points[1].x;
                hmi_pillar.Geometry[1].y_f = pillar.points[1].y;
                hmi_pillar.Geometry[1].z_f = pillar.points[1].z;
                hmi_pillar.Geometry[2].x_f = pillar.points[2].x;
                hmi_pillar.Geometry[2].y_f = pillar.points[2].y;
                hmi_pillar.Geometry[2].z_f = pillar.points[2].z;
                hmi_pillar.Geometry[3].x_f = pillar.points[3].x;
                hmi_pillar.Geometry[3].y_f = pillar.points[3].y;
                hmi_pillar.Geometry[3].z_f = pillar.points[3].z;
                hmi_list.push_back(hmi_pillar);
                MFF_LOG_INFO("0421 LPNP hmi_pillar size %ld ",hmi_list.size());

                //debug hmi
                if(CFG_GET( lpnp_hmi_debug)){
                    std::vector<maf_perception_interface::Point3f> one_pillar_points;
                    MFF_FOR_START(const auto geometry: hmi_pillar.Geometry){
                        maf_perception_interface::Point3f point{};
                        point.x = geometry.x_f;
                        point.y = geometry.y_f;
                        point.z = geometry.z_f;
                        one_pillar_points.push_back(point);
                        MFF_FOR_END;
                    }
                    FeedMFR(one_pillar_points, mapping_pillar_array);
                }
                MFF_FOR_END
            }

            //speed bumper
            MFF_FOR_START (auto& speed_bumper: live_map_element.speed_bumps){
                if (speed_bumper.points.size() != 2)
                    continue;
                maf_mff_soa::SOA_RoadObstacleInfo hmi_speed_bumper = {};
                hmi_speed_bumper.Type = 4;
                hmi_speed_bumper.Geometry.resize(2);
                hmi_speed_bumper.Geometry[0].x_f = speed_bumper.points[0].x;
                hmi_speed_bumper.Geometry[0].y_f = speed_bumper.points[0].y;
                hmi_speed_bumper.Geometry[0].z_f = speed_bumper.points[0].z;
                hmi_speed_bumper.Geometry[1].x_f = speed_bumper.points[1].x;
                hmi_speed_bumper.Geometry[1].y_f = speed_bumper.points[1].y;
                hmi_speed_bumper.Geometry[1].z_f = speed_bumper.points[1].z;
                hmi_list.push_back(hmi_speed_bumper);
                MFF_LOG_INFO("0421 LPNP hmi_speed_bumper size %ld ",hmi_list.size());

                //debug hmi
                if(CFG_GET( lpnp_hmi_debug)){
                    std::vector<maf_perception_interface::Point3f> one_speed_bumper_points;
                    MFF_FOR_START(const auto geometry: hmi_speed_bumper.Geometry){
                        maf_perception_interface::Point3f point{};
                        point.x = geometry.x_f;
                        point.y = geometry.y_f;
                        point.z = geometry.z_f;
                        one_speed_bumper_points.push_back(point);
                        MFF_FOR_END;
                    }
                    FeedMFR(one_speed_bumper_points, speed_bumper_array);
                }
                MFF_FOR_END
            }

            //wall
            MFF_FOR_START (auto& wall: live_map_element.walls){
                if (wall.points.size() < 4)
                    continue;
                maf_mff_soa::SOA_RoadObstacleInfo hmi_wall = {};
                hmi_wall.Type = 8;
                hmi_wall.Geometry.resize(4);
                hmi_wall.Geometry[0].x_f = wall.points[0].x;
                hmi_wall.Geometry[0].y_f = wall.points[0].y;
                hmi_wall.Geometry[0].z_f = wall.points[0].z;
                hmi_wall.Geometry[1].x_f = wall.points[1].x;
                hmi_wall.Geometry[1].y_f = wall.points[1].y;
                hmi_wall.Geometry[1].z_f = wall.points[1].z;
                hmi_wall.Geometry[2].x_f = wall.points[2].x;
                hmi_wall.Geometry[2].y_f = wall.points[2].y;
                hmi_wall.Geometry[2].z_f = wall.points[2].z;
                hmi_wall.Geometry[3].x_f = wall.points[3].x;
                hmi_wall.Geometry[3].y_f = wall.points[3].y;
                hmi_wall.Geometry[3].z_f = wall.points[3].z;
                hmi_list.push_back(hmi_wall);
                MFF_LOG_INFO("0421 LPNP hmi_wall size %ld ",hmi_list.size());


                //debug hmi
                if(CFG_GET( lpnp_hmi_debug)){
                    std::vector<maf_perception_interface::Point3f> one_wall_points;
                    MFF_FOR_START(const auto geometry: hmi_wall.Geometry){
                        maf_perception_interface::Point3f point{};
                        point.x = geometry.x_f;
                        point.y = geometry.y_f;
                        point.z = geometry.z_f;
                        one_wall_points.push_back(point);
                        MFF_FOR_END;
                    }
                    FeedMFR(one_wall_points, wall_array);
                }


                MFF_FOR_END
            }


            //trajctrory_point
            MFF_FOR_START (auto& trajectory_point: live_map_element.trajectory_points){
                TMAS::msf_define::Point3F hmi_trajectory_point = {};
                hmi_trajectory_point.x_f = trajectory_point.x;
                hmi_trajectory_point.y_f = trajectory_point.y;
                hmi_trajectory_point.z_f = trajectory_point.z;
                hmi_trajectory_point_list.push_back(hmi_trajectory_point);
                MFF_LOG_INFO("0421 LPNP hmi_trajectory_point size %ld ",hmi_list.size());
                MFF_FOR_END
            }
            */
            if(!live_map_element.trajectory_points.empty()){
                TMAS::msf_define::Point3F hmi_trajectory_point = {};
                hmi_trajectory_point.x_f = live_map_element.trajectory_points[0].x;
                hmi_trajectory_point.y_f = live_map_element.trajectory_points[0].y;
                hmi_trajectory_point.z_f = live_map_element.trajectory_points[0].z;
                hmi_trajectory_point_list.push_back(hmi_trajectory_point);
                MFF_LOG_DEBUG("0421 LPNP start_point x:%f ,y %f, z%f ",hmi_trajectory_point_list[0].x_f,hmi_trajectory_point_list[0].y_f,hmi_trajectory_point_list[0].z_f);
            }

            //parking_slot


            MFF_FOR_START (auto& slot: live_map_element.psd_map){
                parking_space_id.insert(slot.id);
                if (slot.corners.size() != 4)
                    continue;
                TMAS::msf_define::ParkingSpcInfoStruct hmi_slot = {};
                hmi_slot.x1 = slot.corners[0].x;
                hmi_slot.y1 = slot.corners[0].y;
                hmi_slot.x2 = slot.corners[1].x;
                hmi_slot.y2 = slot.corners[1].y;
                hmi_slot.x3 = slot.corners[2].x;
                hmi_slot.y3 = slot.corners[2].y;
                hmi_slot.x4 = slot.corners[3].x;
                hmi_slot.y4 = slot.corners[3].y;
                hmi_slot.x = (hmi_slot.x1 + hmi_slot.x2 + hmi_slot.x3 + hmi_slot.x4) / 4;
                hmi_slot.y = (hmi_slot.y1 + hmi_slot.y2 + hmi_slot.y3 + hmi_slot.y4) / 4;
                float vec_x = (hmi_slot.x1 + hmi_slot.x4) / 2 - (hmi_slot.x2 + hmi_slot.x3) / 2;
                float vec_y = (hmi_slot.y1 + hmi_slot.y4) / 2 - (hmi_slot.y2 + hmi_slot.y3) / 2;
                hmi_slot.ParkngSpcAng = MFF_MCORE::CalculateAtan2Degree(vec_x, vec_y);
                // this can be very bad if the track_id is exceeding the maximum value of uint32_t
                hmi_slot.ParkngSpcID = (uint32_t)slot.id;
                switch (slot.status.value){
                case maf_system_manager::ParkingSpaceStatusEnum::NO_INFORMATION:
                        hmi_slot.ParkngSpcSts = 0;
                        break;
                case maf_system_manager::ParkingSpaceStatusEnum::PARKING_SPACE_VACANT:
                        hmi_slot.ParkngSpcSts = 1;
                        break;
                case maf_system_manager::ParkingSpaceStatusEnum::PARKING_SPACE_OCCUPIED:
                        hmi_slot.ParkngSpcSts = 2;
                        break;
                case maf_system_manager::ParkingSpaceStatusEnum::PARKING_SPACE_HIGHLIGHT:
                        break;

                }
                // hmi_parking_slot_list.push_back(hmi_slot);

                //debug hmi
                if(CFG_GET( lpnp_hmi_debug)){
                    std::vector<maf_perception_interface::Point3f> one_parkingslot_points;
                    MFF_FOR_START(const auto geometry: slot.corners){
                        maf_perception_interface::Point3f point{};
                        point.x = geometry.x;
                        point.y = geometry.y;
                        point.z = geometry.z;
                        one_parkingslot_points.push_back(point);
                        MFF_FOR_END;
                    }
                    FeedMFR(one_parkingslot_points, parking_slot_array);
                }


                MFF_FOR_END
            }

            MFF_FOR_END
        }
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts3 = static_cast<uint16_t>(parking_space_id.size());
        MFF_LOG_INFO(" trajectory_point_size:%lu. parking_space_size:%d.",
                       hmi_trajectory_point_list.size(), MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts3);

        //debug hmi
        if(CFG_GET( lpnp_hmi_debug)){
            landmarks_info["mapping_pillar_array"] = mapping_pillar_array;
            landmarks_info["mapping_speed_bumper_array"] = speed_bumper_array;
            landmarks_info["mapping_wall_array"] = wall_array;
            landmarks_info["mapping_parking_slot_array"] = parking_slot_array;
        }
    }else{
        if(!parking_space_id.empty()){
            parking_space_id.clear();
        }
    }


}

void ProcessPNPPlanningInfo(const std::shared_ptr<maf_std::Header>& data){
    MFF_MCORE::ProcessPNPPlanningInfo(data);
    auto& info = MREG_VAL_GET(pnp_planning_info);
    auto& nsp_info = MREG_VAL_GET(nsp_info_report);

    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    if (reader.HasKey("cruising_info")) {
        reader.Get<uint8_t>("cruising_info.cruising_type", info.cruising_type);
    }
    if (reader.HasKey("interaction")) {
        reader.Get<bool>("interaction.yield_to_pedestrian", info.yield_to_pedestrian);
        reader.Get<bool>("interaction.avoid_vehicle", info.avoid_vehicle);
        reader.Get<bool>("interaction.yield_to_obstacle", info.yield_to_obstacle);
        reader.Get<bool>("interaction.wait_vehicle", info.wait_vehicle);
        reader.Get<bool>("interaction.avoid_obstacle",info.avoid_obstacle);
        MFF_LOG_IF(INFO,
        info.yield_to_pedestrian|| info.avoid_vehicle||info.yield_to_obstacle||info.wait_vehicle||info.avoid_obstacle,
        "yield_to_pedestrian:%d, avoid_vehicle:%d,yield_to_obstacle:%d,wait_vehicle:%d,avoid_obstacle:%d.",
        info.yield_to_pedestrian,info.avoid_vehicle,info.yield_to_obstacle,info.wait_vehicle,info.avoid_obstacle);
    }
    //NSP related
    if (reader.HasKey("nrp_info.width_mode")) {
        reader.Get<uint8_t>("nrp_info.width_mode", nsp_info.width_mode);
    }
    if(reader.HasKey("nrp_info.entrance.left_point")){
        reader.Get<float>("nrp_info.entrance.left_point.local_x", nsp_info.entrance_left_point.x, 0);
        reader.Get<float>("nrp_info.entrance.left_point.local_y", nsp_info.entrance_left_point.y, 0);
    }
    if(reader.HasKey("nrp_info.entrance.right_point")){
        reader.Get<float>("nrp_info.entrance.right_point.local_x", nsp_info.entrance_right_point.x, 0);
        reader.Get<float>("nrp_info.entrance.right_point.local_y", nsp_info.entrance_right_point.y, 0);
    }
    if(reader.HasKey("nrp_info.entrance.heading")){
        reader.Get<float>("nrp_info.entrance.heading", nsp_info.entrance_heading);
    }
    if(reader.HasKey("nrp_info.distance_traveled")){
        reader.Get<float>("nrp_info.distance_traveled", nsp_info.distance_traveled);
    }
    if(reader.HasKey("nrp_info.simple_obstruction")){
        reader.Get<bool>("nrp_info.simple_obstruction", nsp_info.obstruction);
    }
    if(reader.HasKey("nrp_info.prepare_to_complete")){
        reader.Get<bool>("nrp_info.prepare_to_complete", nsp_info.prepare_to_complete);
    }

    if(reader.HasKey("nrp_info.ready_for_detect")){
        reader.Get<bool>("nrp_info.ready_for_detect", nsp_info.ready_for_detect);
    }
    if(reader.HasKey("accumlation_info.accumlation_distance")){
        reader.Get<float>("accumlation_info.accumlation_distance", info.accumlation_distance);
    }

    if(reader.HasKey("distination_info.distance_to_destination")){
        reader.Get<float>("distination_info.distance_to_destination", info.distance_to_destination);
    }
    if(nsp_info.obstruction == true){
        if(MREG_VALMEM_GET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns) == 0){
            MREG_VALMEM_SET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns, NOW_NS);
            MFF_LOG_INFO("NSP obstruction begin!!!")
        }
    }else{
        if(MREG_VALMEM_GET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns) != 0){
            MREG_VALMEM_SET(apa_time_counter, nsp_obstacle_exist_start_timestamp_ns, 0);
            MFF_LOG_INFO("NSP obstruction end!!!")
        }
    }

    if(reader.HasKey("lateral_avoid_num_info.avoid_vru_num")){
        reader.Get("lateral_avoid_num_info.avoid_vru_num", info.avoid_vru_num);
    }
    if(reader.HasKey("lateral_avoid_num_info.avoid_vehicle_num")){
        reader.Get("lateral_avoid_num_info.avoid_vehicle_num", info.avoid_vehicle_num);
    }
    if(reader.HasKey("passed_num_info.passed_turns_num")){
        reader.Get("passed_num_info.passed_turns_num", info.passed_turns_num);
    }
    if(reader.HasKey("passed_num_info.passed_speed_bumps_num")){
        reader.Get("passed_num_info.passed_speed_bumps_num", info.passed_speed_bumps_num);
    }
    if(reader.HasKey("passed_num_info.passed_slopes_num")){
        reader.Get("passed_num_info.passed_slopes_num", info.passed_slopes_num);
    }

    if(reader.HasKey("recommended_parkout_direction")){
        reader.Get("recommended_parkout_direction",info.recommend_park_out_direction);
        MREG_VALMEM_GET(lpnp_report, lpnp_park_out_direction) = info.recommend_park_out_direction;
        MFF_LOG_DEBUG("recommended_parkout_direction:%d",info.recommend_park_out_direction);
    }

    if(reader.HasKey("warning.removed_ddobs_collision")){
        reader.Get<bool>("warning.removed_ddobs_collision", info.removed_ddobs_collision);
        if(info.removed_ddobs_collision)
        {
            info.removed_ddobs_collision_count ++;
        }
        else
        {
            info.removed_ddobs_collision_count = 0;
        }
        MFF_LOG_DEBUG("removed_ddobs_collision_count:%d",info.removed_ddobs_collision_count);
    }
    else{
        info.removed_ddobs_collision_count = 0;
        MFF_LOG_INFO("NO warning.removed_ddobs_collision signal!!!")
    }

    if(CFG_GET( lpnp_enable)){
        // MFF_LOG_INFO("accumlation_distance:%f,avoid_vru_num:%d,avoid_vehicle_num:%d,passed_turns_num:%d,"
        //             "passed_speed_bumps_num:%d,passed_slopes_num:%d, distance_to_park:%f.",
        //             MREG_VAL_GET(pnp_planning_info).accumlation_distance,
        //             MREG_VAL_GET(pnp_planning_info).avoid_vru_num,
        //             MREG_VAL_GET(pnp_planning_info).avoid_vehicle_num,
        //             MREG_VAL_GET(pnp_planning_info).passed_turns_num,
        //             MREG_VAL_GET(pnp_planning_info).passed_speed_bumps_num,
        //             MREG_VAL_GET(pnp_planning_info).passed_slopes_num,
        //             MREG_VALMEM_GET(lpnp_report, distance_to_park));
    }


    if(nsp_info.prepare_to_complete == true){
        if(MREG_VALMEM_GET(apa_time_counter, nsp_complete_start_timestamp_ns) == 0){
            MREG_VALMEM_SET(apa_time_counter, nsp_complete_start_timestamp_ns, NOW_NS);
            MFF_LOG_INFO("NSP prepare_to_complete begin!!!")
        }
    }else{
        if(MREG_VALMEM_GET(apa_time_counter, nsp_complete_start_timestamp_ns) != 0){
            MREG_VALMEM_SET(apa_time_counter, nsp_complete_start_timestamp_ns, 0);
            MFF_LOG_INFO("NSP prepare_to_complete end!!!")
        }
    }
    MFF_LOG_DEBUG("nsp info width_mode:%d, entrance.left_point.x:%f, entrance_left_point.y:%f,entrance_right_point.x:%f, nsp_info.entrance_right_point.y:%f, entrance_heading:%f, distance_traveled:%f,obstruction:%d,prepare_to_complete:%d",
            nsp_info.width_mode, nsp_info.entrance_left_point.x, nsp_info.entrance_left_point.y,
            nsp_info.entrance_right_point.x, nsp_info.entrance_right_point.y, nsp_info.entrance_heading,
            nsp_info.distance_traveled, nsp_info.obstruction, nsp_info.prepare_to_complete);
}

void ProcessMagicCarpetResult(const std::shared_ptr<maf_perception_interface::MagicCarpetResult>& data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }
    std::vector<float> speed_limit_left;
    std::vector<float> speed_limit_right;
    speed_limit_left.clear();
    speed_limit_right.clear();
    if(!data->left_front_objects.empty()){
        MFF_FOR_START (const auto& object : data->left_front_objects) {
            if(object.type == 2){
                speed_limit_left.push_back(object.longitude_distance_m);
            MFF_FOR_END
            }
        } 
    }
    float left_speed_limit_min_dis = std::numeric_limits<float>::max();
    if(!speed_limit_left.empty()){
        MREG_VAL_GET(road_profile_shock_detected_l) = 0;
        MREG_VAL_GET(road_profile_shock_confidence_l) = 0;
        MFF_FOR_START (const auto& left_dis : speed_limit_left) {
            if(left_speed_limit_min_dis > left_dis){
                left_speed_limit_min_dis = left_dis;
            }
        MFF_FOR_END
        }
        MREG_VAL_GET(r_p_shock_dist_l) = 0;

    } else {
        MREG_VAL_GET(road_profile_shock_detected_l) = 0;
        MREG_VAL_GET(road_profile_shock_confidence_l) = 0;
        MREG_VAL_GET(r_p_shock_dist_l) = 0;
    }
    


    if(!data->right_front_objects.empty()){
        MFF_FOR_START (const auto& object : data->right_front_objects) {
            if(object.type == 2){
                speed_limit_right.push_back(object.longitude_distance_m);
            MFF_FOR_END
        }
    } 
    }
    float right_speed_limit_min_dis = std::numeric_limits<float>::max();
    if(!speed_limit_right.empty()){
        MREG_VAL_GET(road_profile_shock_detected_r) = 0;
        MREG_VAL_GET(road_profile_shock_confidence_r) = 0;
        MFF_FOR_START (const auto& right_dis : speed_limit_right) {
            if(right_speed_limit_min_dis > right_dis){
                right_speed_limit_min_dis = right_dis;
            }
        MFF_FOR_END
        }
        MREG_VAL_GET(r_p_shock_dist_r) = 0;

    } else {
        MREG_VAL_GET(road_profile_shock_detected_r) = 0;
        MREG_VAL_GET(road_profile_shock_confidence_r) = 0;
        MREG_VAL_GET(r_p_shock_dist_r) = 0;
    }
    

}

void ProcessADASPerception(const std::shared_ptr<maf_perception_interface::ADASPerception>& data) {
    if (data->available == 0) {
        MFF_LOG_IF(INFO, !MREG_VAL_GET(sentry_info_report).sentry_switch_flag,"%s: adas_perception ihc unavailable", __FUNCTION__);
        MREG_VAL_GET(adas_status).ihc.error = true;
        return;
    }
    // maf_perception_interface::ADBInfo adb_info{};
    adb_adaptor::ADBInfo adb_info{};

    bool res = MREG_VAL_GET(adb_inst).get_adb_info(
        MREG_VAL_GET(perception_object_report), MREG_VAL_GET(object_perception),
        data, adb_info,
        std::sqrt(MREG_VAL_GET(current_mla_location).angular_velocity.angvelocity_local.vx *
                      MREG_VAL_GET(current_mla_location).angular_velocity.angvelocity_local.vx +
                  MREG_VAL_GET(current_mla_location).angular_velocity.angvelocity_local.vy *
                      MREG_VAL_GET(current_mla_location).angular_velocity.angvelocity_local.vy),
        MREG_VAL_GET(current_mla_location).angular_velocity.angvelocity_local.vz);

    MREG_VAL_GET(adas_status).ihc.error = false;
    MREG_VAL_GET(adas_status).ihc.hb_enable = (adb_info.ihc_info.ihc_highbeam_on == 1 ? 1 : 0);
    if (MREG_VAL_GET(adas_status).ihc.hb_enable != 1) {
        MREG_VAL_SET(ihc_highbeam_starttime_ns, NOW_NS);
    }else{
        MFF_LOG_INFO("%s: adas_perception=%d, adb_ihc_beam_on:%d.", __FUNCTION__,
                    data->adas_perception_result.ihc_highbeam_on, adb_info.ihc_info.ihc_highbeam_on);
    }
    MFF_LOG_DEBUG("%s: adas_perception=%d, adb_ihc_beam_on:%d.", __FUNCTION__,
                    data->adas_perception_result.ihc_highbeam_on, adb_info.ihc_info.ihc_highbeam_on);
}

void ProcessPerceptionADBInfo(const std::shared_ptr<maf_perception_interface::ADBInfo>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("data is nullptr");
        return;
    }
    MREG_VAL_GET(adas_status).ihc.hb_enable = (data->ihc_info.ihc_highbeam_on == 1 ? 1 : 0);
    MREG_VAL_GET(adas_status).ihc.error = false;
    if (MREG_VAL_GET(adas_status).ihc.hb_enable != 1) {
        MREG_VAL_SET(ihc_highbeam_starttime_ns, NOW_NS);
    }else{
        MFF_LOG_INFO("%s: adb_ihc_beam_on:%d.", __FUNCTION__,data->ihc_info.ihc_highbeam_on);
    }
    MFF_LOG_DEBUG("%s: adb_ihc_beam_on:%d.", __FUNCTION__,data->ihc_info.ihc_highbeam_on);
}
//sentryMode related
void ProcessSentryDetectionData(const
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }
    static uint64_t sentry_alarm_start_debounce_ns = 0;
    static bool last_sentry_alarm = false;//add 3s debounce when from alarm to none alarm
    bool check_realtime_alarm = false;
    SentryModeObjectInfo sentryObjInfo;
    auto& sentry_info_map = MREG_VAL_GET(sentry_object_info_map);
    auto& object_moving_info_map =  MREG_VAL_GET(object_moving_info_map);
    std::vector<uint64_t> object_id_vec;
    if(MREG_VAL_GET(sentry_need_reset_flag)){
        sentry_info_map.clear();
        MREG_VAL_SET(sentry_need_reset_flag, false);
    }

    MFF_FOR_START (const auto& object : data->perception_fusion_objects_data) {
        if (!(object.type_info.type.value == 1 ||
             object.type_info.type.value == 2)){
            continue;
        }else{
            object_id_vec.push_back(object.track_id);
            if(object_moving_info_map.find(object.track_id) == object_moving_info_map.end()){
                object_moving_info_map.insert({object.track_id, 0});
            }
        }
        MFF_FOR_END
    }

    //delete element from object moving_info_map when element is not exist  in object_id_vec
    MFF_FOR_START(auto iter = object_moving_info_map.begin(); iter != object_moving_info_map.end();){
        if(std::find(object_id_vec.begin(), object_id_vec.end(), iter->first) == object_id_vec.end()){
            iter = object_moving_info_map.erase(iter);
        }else{
            ++iter;
        }
        MFF_FOR_END
    }

    MFF_FOR_START (const auto& object : data->perception_fusion_objects_data) {
        if (!(object.type_info.type.value == 1 ||
             object.type_info.type.value == 2)){
            continue;
        }else{
            sentryObjInfo = UpdateSentryObjInfo(object);
            auto sentry_iter = sentry_info_map.find(sentryObjInfo.track_id);
            if(sentry_iter == sentry_info_map.end()){
                //if object is in regionA and is not static, not in sentry map, then insert the element into sentry map
                if(sentryObjInfo.is_in_region_a &&  !sentryObjInfo.is_static){
                    sentry_info_map.insert({sentryObjInfo.track_id, sentryObjInfo});
                }
            }
            //if object is in sentry map, then update sentry info
            else{
                sentry_iter->second.is_in_region_a = sentryObjInfo.is_in_region_a;
                // sentry_iter->second.is_in_region_b_not_in_a = sentryObjInfo.is_in_region_b_not_in_a;
                if(sentry_iter->second.is_in_region_a){
                    if(sentry_iter->second.is_static != sentryObjInfo.is_static){
                        if(sentryObjInfo.is_static){
                            sentry_iter->second.static_start_timestamp_ns = NOW_NS;
                        }else{
                            sentry_iter->second.is_static_overtime_in_a = false;
                        }
                        sentry_iter->second.is_static = sentryObjInfo.is_static;
                    }
                    else if(sentry_iter->second.is_static){
                        sentry_iter->second.is_static_overtime_in_a = (NOW_NS  > sentry_iter->second.static_start_timestamp_ns  +
                                 static_cast<uint64_t>(MREG_VAL_GET(sentry_mode_settings).near_static_cancel_time_sec * SEC_TO_NS));
                    }
                        sentry_iter->second.is_in_region_b_not_in_a = false;
                        sentry_iter->second.is_overtime_in_b_not_in_a = false;
                }else if(sentryObjInfo.is_in_region_b_not_in_a ){
                    sentry_iter->second.is_static_overtime_in_a = false;
                    sentry_iter->second.is_static = false;
                    if(sentryObjInfo.is_in_region_b_not_in_a != sentry_iter->second.is_in_region_b_not_in_a){
                        sentry_iter->second.cross_into_b_from_a_start_timestamp_ns = NOW_NS;
                        sentry_iter->second.is_in_region_b_not_in_a = sentryObjInfo.is_in_region_b_not_in_a;
                    }else{
                        sentry_iter->second.is_overtime_in_b_not_in_a = (NOW_NS > sentry_iter->second.cross_into_b_from_a_start_timestamp_ns +
                            static_cast<uint64_t>(MREG_VAL_GET(sentry_mode_settings).far_cancel_time_sec * SEC_TO_NS));
                    }
                }else{
                    MFF_LOG_DEBUG("erase ID:%lu from sentry map", sentry_iter->second.track_id);
                    sentry_info_map.erase(sentry_iter);
                }
            }
        }
        MFF_FOR_END
    }//end of for all perception_fusion_objects_data

    bool is_exist = false;

    // for(auto sentry_item : sentry_info_map){
    //     is_exist = std::any_of(data->perception_fusion_objects_data.begin(), data->perception_fusion_objects_data.end(),
    //                 [&](const maf_perception_interface::PerceptionFusionObjectData& obj){
    //                     return sentry_item.first == obj.track_id;
    //                 });
    //     if(!is_exist){
    //         sentry_info_map.erase(sentry_item.first);
    //         MFF_LOG_INFO("sentry erase obj_id:%lu,because object is missing", sentry_item.first);
    //     }
    // }

    MFF_FOR_START(auto iter = sentry_info_map.begin(); iter != sentry_info_map.end(); ){
        is_exist = std::any_of(data->perception_fusion_objects_data.begin(), data->perception_fusion_objects_data.end(),
                    [&](const maf_perception_interface::PerceptionFusionObjectData& obj){
                        return iter->first == obj.track_id;
                    });
        if(is_exist){
            MFF_LOG_DEBUG("sentry map id :%lu is exit in current parkingfusion", iter->first);
            ++iter;
        }else{
            MFF_LOG_DEBUG("sentry map erase id :%lu because missing in current parkingfusion", iter->first);
            sentry_info_map.erase(iter);
            break;
        }
        MFF_FOR_END
    }

    if(sentry_info_map.empty()){
        check_realtime_alarm = false;
    }else{
        MFF_FOR_START(auto sentry_elm : sentry_info_map){
            if((sentry_elm.second.is_in_region_a && !sentry_elm.second.is_static_overtime_in_a) ||
                    (sentry_elm.second.is_in_region_b_not_in_a && !sentry_elm.second.is_overtime_in_b_not_in_a)){
                        check_realtime_alarm = true;
                        break;
                }
            MFF_FOR_END
        }

        MFF_FOR_START(auto sentry_elm : sentry_info_map){
            MFF_LOG_DEBUG("sentrymap info track_id:%lu, is_in_region_a:%d, is_in_region_b_not_in_a:%d, is_static:%d, is_static_overtime_in_a:%d, is_overtime_in_b_not_in_a:%d, static_start_timestamp_ns:%lu..",
            sentry_elm.second.track_id, sentry_elm.second.is_in_region_a, sentry_elm.second.is_in_region_b_not_in_a, sentry_elm.second.is_static,
            sentry_elm.second.is_static_overtime_in_a, sentry_elm.second.is_overtime_in_b_not_in_a, sentry_elm.second.static_start_timestamp_ns);
            MFF_FOR_END
        }
    }

    if(check_realtime_alarm != last_sentry_alarm){
        if(!check_realtime_alarm){
            sentry_alarm_start_debounce_ns = NOW_NS;
        }
        last_sentry_alarm = check_realtime_alarm;
    }
    if(check_realtime_alarm ||
        (!check_realtime_alarm && (NOW_NS < sentry_alarm_start_debounce_ns + static_cast<uint64_t>(3 * SEC_TO_NS)))){
            MREG_VAL_GET(sentry_info_report).sentry_alarm_flag = true;
    }else{
            MREG_VAL_GET(sentry_info_report).sentry_alarm_flag = false;
    }

}

void ProcessSSMCurrentState(const
    std::shared_ptr<maf_system_manager::SsmCurrentState> &data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }

/*
    NONE = 0xFF,  // 无效状态
    INIT = 0,      // 初始状态
    SHUTDOWN = 1,  // 下电状态
    NORMAL = 2,   // 正常状态
    AD = 3,       // 智驾状态
    SENTINEL = 4,  // 哨兵状态
    PLCA = 5,   // 产线标定状态
    SLCA = 6,   // 售后标定状态
    // 解决编译问题，参考LHUAS的定义
    CALIB_PLAC_CAMERA = 9,  // 产线相机标定状态
    CALIB_PLAC_LIDAR = 10,  // 产线激光雷达标定状态
    CALIB_ACE_CAMERA = 11,  // ACE相机标定状态
    CALIB_ACE_LIDAR = 12    // ACE激光雷达标定状态*/
    MREG_VAL_GET(ssm_current_state) = data->state.value;
}
void ProcessMapProviderParkingResponse(const std::shared_ptr<maf_system_manager::SysMapProviderParkingResponse>& data){
    MFF_MCORE::ProcessMapProviderParkingResponse(data);
    if (data->request_seq == MREG_VAL_GET(lpnp_query_map_seq)) {
        if (data->parking_lot_lists.empty()) {
            MFF_LOG_INFO("%s query map empty", __FUNCTION__);
            MREG_VAL_GET(parking_lot_lists).clear();
            return;
        }
        MREG_VAL_GET(parking_lot_lists) = data->parking_lot_lists;
        if(CM(IsLpnpParkingModeMapping)()){
            // find the nearest parking lot
            size_t min_dist_index = 0;
            MFF_FOR_START (size_t i = 1; i < data->parking_lot_lists.size(); ++i) {
                if (data->parking_lot_lists[i].dist < data->parking_lot_lists[min_dist_index].dist)
                    min_dist_index = i;
                    MFF_FOR_END
            }

            const auto& parking_lot = data->parking_lot_lists[min_dist_index];
            MREG_VAL_GET(nearest_parking_lot) = parking_lot;
            GetMapCoordinateTransformation(MREG_VAL_GET(nearest_parking_lot));
            SendICMMapProviderHMI(MREG_VAL_GET(nearest_parking_lot));


            //发送路线学习完成卡片
            JsonDoc doc{JsonLib::kYYJson};
            JsonObj MapInfo{doc};
            JsonObj root{doc};
            std::string mapname = std::to_string(MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_detail_info.MapID) + "号地图";
            MapInfo.Set("MapID", MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_detail_info.MapID);
            MapInfo.Set("MapName", mapname.c_str());
            MapInfo.Set("MapLatitude", MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global.latitude);
            MapInfo.Set("MapLongitude", MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global.longitude);
            MapInfo.Set("MapLength", MREG_VALMEM_GET(lpnp_mapping_info, learning_distance));
            MapInfo.Set("MapParkSpcCnt", MREG_VALMEM_GET(lpnp_report, map_provider_parkingspc_count));
            MapInfo.Set("MapFloorCnt", MREG_VALMEM_GET(lpnp_report, max_floor_number));
            // MapInfo.Set("ParkingSpcID", MREG_VAL_GET(lpnp_map_parking_space_code));
            MapInfo.Set("MapSpndTime",  (uint16_t)(MREG_VAL_GET(current_timestamp_ms)- MREG_VALMEM_GET(lpnp_data, lpnp_mapping_active_startime_ms) / SEC_TO_MS));
            MapInfo.Set("BuildTime", MREG_VALMEM_GET(lpnp_report, build_time));
            MapInfo.Set("DefaultSpcID", MREG_VALMEM_GET(lpnp_report, default_spc_id));
            MFF_LOG_INFO("%s, output mapBuildTime:%lu ,targetPrkId %d",__FUNCTION__,MREG_VALMEM_GET(lpnp_report, build_time),MREG_VALMEM_GET(lpnp_report, default_spc_id));
            {
                JsonDoc doc{JsonLib::kYYJson};
                JsonArr dstntn_list{doc};
                dstntn_list.PushBack(MREG_VALMEM_GET(lpnp_report, end_point).x);
                dstntn_list.PushBack(MREG_VALMEM_GET(lpnp_report, end_point).y);
                dstntn_list.PushBack(MREG_VALMEM_GET(lpnp_report, end_point).z);
                MapInfo.Set("Dstntn", dstntn_list);
            }
            root.Set("MapInfo", MapInfo);
            MFF_LOG_INFO("Send MapInfo :[%s]",root.Dump());
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).valet_parking.reserved_status2 = root.Dump();


            if (INT32_MAX != MREG_VAL_GET(lpnp_map_parking_space_code)) {
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_1 = MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.map_detail_info.MapID;
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_2 = MREG_VAL_GET(lpnp_map_parking_space_code);

                MFF_LOG_INFO("Finish mapping. MapId:%d. space_id:%d.",
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_1,
                            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_2);
            }

            if (maf_system_manager::ParkingLotTypeEnum::LPNP == MREG_VAL_GET(nearest_parking_lot).type.type) {
                MFF_LOG_INFO("%s: this parking lot map type is LPNP", __FUNCTION__);
                MREG_VALMEM_SET(parking_report, parking_lot_type, MFF_MCORE::ParkingLotType::LPNP);
            } else if (maf_system_manager::ParkingLotTypeEnum::PNP == MREG_VAL_GET(nearest_parking_lot).type.type) {
                MFF_LOG_INFO("%s: this parking lot map type is PNP", __FUNCTION__);
                MREG_VALMEM_SET(parking_report, parking_lot_type, MFF_MCORE::ParkingLotType::PNP);
            }

            MREG_VAL_GET(lpnp_map_parking_space_code) = MREG_VAL_GET(nearest_parking_lot).parking_space_id;

            MFF_LOG_INFO(
                "QueryParkingLotMap, dist: %.2lf, id: %u, parking_lot_position: (%.10lf, "
                "%.10lf, %.10lf), parking_space_id:%u",
                MREG_VAL_GET(nearest_parking_lot).dist, MREG_VAL_GET(nearest_parking_lot).id,
                MREG_VAL_GET(nearest_parking_lot).position.latitude, MREG_VAL_GET(nearest_parking_lot).position.longitude,
                MREG_VAL_GET(nearest_parking_lot).position.altitude, MREG_VAL_GET(lpnp_map_parking_space_code));

        }
        if(MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) == 1){
            auto& parking_lot_lists = data -> parking_lot_lists;
            if (!parking_lot_lists.empty()) {
                float min_dist = std::numeric_limits<float>::max();
                auto& nearest_parking_lot_id = MREG_VAL_GET(lpnp_parking_lot_id);
                const auto& current_gnss_location = MREG_VAL_GET(lpnp_mapping_reference_point).position.position_global;
                for (size_t i = 0; i < parking_lot_lists.size(); ++i) {
                    float dist = MFF_MCORE::CalDistanceLatLon(current_gnss_location.latitude,
                                                current_gnss_location.longitude,
                                                parking_lot_lists[i].position.latitude,
                                                parking_lot_lists[i].position.longitude);
                    parking_lot_lists[i].dist = dist;
                    if (dist < min_dist) {
                        min_dist = dist;
                        nearest_parking_lot_id = parking_lot_lists[i].id;
                        MREG_VAL_GET(nearest_parking_lot) = parking_lot_lists[i];
                    }
                }
            }
            MREG_VALMEM_GET(lpnp_report, query_map_phase_cold_start) = 2;
        }
    }else if(data->request_seq == MREG_VAL_GET(icm_mapinfo_seq)){
        JsonDoc doc{JsonLib::kYYJson};
        JsonObj MapInfo{doc};
        JsonArr reasonArr{doc};
        std::string mapname;
        MFF_FOR_START (const auto& parking_lot_obj : data->parking_lot_lists) {
            JsonObj MapInfo{doc};
            mapname = std::to_string(parking_lot_obj.id) + "号地图";
            MapInfo.Set("MapID",parking_lot_obj.id);
            MapInfo.SetCpy("MapName", mapname.c_str());
            MapInfo.Set("MapLatitude", parking_lot_obj.position.latitude);
            MapInfo.Set("MapLongitude", parking_lot_obj.position.longitude);
            MapInfo.Set("MapLength", parking_lot_obj.trajectory_length);
            // MapInfo.Set("ParkingSpcID", parking_lot_obj.parking_space_id);

            std::string renderdata("");
            renderdata = parking_lot_obj.render_data;
            JsonReader reader(renderdata, JsonLib::kYYJson);
            JsonReader mapinfo;
            reader.Get<JsonReader>("info", mapinfo);
            size_t map_provider_parkingspc_count = 0;
            mapinfo.Get<size_t>("psdNumber",map_provider_parkingspc_count);
            MapInfo.Set("MapParkSpcCnt", map_provider_parkingspc_count);
            uint8_t max_floor_number = 0;
            mapinfo.Get<uint8_t>("floorNumber",max_floor_number);
            MapInfo.Set("MapFloorCnt", max_floor_number);
            uint64_t map_build_time = 0;
            mapinfo.Get<uint64_t>("mapBuildTime",map_build_time);
            MapInfo.Set("BuildTime", map_build_time);

            JsonReader target_prk;
            int32_t default_space_id = 0;
            uint16_t DefaultSpcID = 0;
            mapinfo.Get<JsonReader>("targetPrk",target_prk);
            target_prk.Get<int32_t>("targetPrkId",default_space_id);
            DefaultSpcID = default_space_id > UINT16_MAX ? UINT16_MAX: default_space_id;
            MapInfo.Set("DefaultSpcID", DefaultSpcID);

            {
                JsonReader learningEndPoint;
                mapinfo.Get("learningEnd",learningEndPoint);
                maf_perception_interface::Point3d end_point{};
                learningEndPoint.Get<double>("x", end_point.x, 0.0);
                learningEndPoint.Get<double>("y", end_point.y, 0.0);
                learningEndPoint.Get<double>("z", end_point.z, 0.0);
                JsonArr dstntn_list{doc};
                dstntn_list.PushBack(end_point.x);
                dstntn_list.PushBack(end_point.y);
                dstntn_list.PushBack(end_point.z);
                MapInfo.Set("Dstntn", dstntn_list);
            }
            reasonArr.PushBack(MapInfo);
            MFF_FOR_END
        }
        MFF_LOG_INFO("requet mapinfo success,reasonArr = %s.",reasonArr.Dump());
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reservedstatus30 =reasonArr.Dump();
    }

}

void ProcessEgomotionResetResponse(const std::shared_ptr<maf_std::Header>& data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }
    std::string result;
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    reader.Get<std::string>("success", result);
    if(result == "True"){
        MREG_VAL_SET(get_egomotion_response_flag, true);
    }
    MFF_LOG_INFO("ResetResponse: %s.",data->frame_id.c_str());
}

void ProcessVisionPerceptionResetResponse(const std::shared_ptr<maf_std::Header>& data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }
    std::string result;
    JsonReader reader(data->frame_id, JsonLib::kYYJson);
    reader.Get<std::string>("success", result);
    if(result == "True"){
        MREG_VAL_SET(get_vision_perception_response_flag, true);
    }
    MFF_LOG_INFO("ProcessVisionPerceptionResetResponse: %s.",data->frame_id.c_str());
}

void ProcessHDMapHorizon(const std::shared_ptr<maf_hdmap::LocalMap>& data) {
    uint8_t flag = data->LocalMap_data.available;
    bool ret = true;
    /*
    if (CM(IsCurrentInLPNPState)()) {
        MAPKIT->reset();
        if (flag & maf_hdmap::LocalMapData::MDM) {
            ret = MAPKIT->updateHorizon(data->LocalMap_data.mdm.data, 1);
        } else if (flag & maf_hdmap::LocalMapData::ANDM) {
            ret = MAPKIT->updateHorizon(data->LocalMap_data.andm.data, 2);
        }

        // 很多山头会判断两外两种情况并更新，实际上误解了地图的用法，处理了反而出问题
        MFF_LOG_INFO("%s: updateHorizon ret = %d, flag = %d", __FUNCTION__, ret, flag);
    }*/

    MFF_LOG_IF(WARN, !ret, "update horizon fail");
    return;
}

void SendNavigationInfo(const std::shared_ptr<maf_tbt::NavigationInfo>& navigation_info) {
    MREG_PUBLISH(MAF_NavigationTBTInfoOvrd, *navigation_info);
}

void ProcessNaviTBTInfo(const std::shared_ptr<maf_tbt::NavigationInfo>& data) {
    MREG_VAL_SET(hmi_navi_status, data->navi_status.value);
    if (CM(IsHmiNavigationOn)()) { // TODO: @cz judgement source by hmi-service
        mff::ep33l::main::SendNavigationInfo(data);
    }
}


void ProcessSensorGnssRtk(const std::shared_ptr<maf_gps_imu::MLAGnss>& data){

    bool last_in_parking_lot_state = MREG_VAL_GET(parking_lot_judge_widget).is_in_parking_lot();
    MFF_MCORE::ProcessSensorGnssRtk(data);
    bool current_in_parking_lot_state = MREG_VAL_GET(parking_lot_judge_widget).is_in_parking_lot();
    if (!last_in_parking_lot_state && current_in_parking_lot_state) {
        MFF_LOG_INFO("ep33l enter parking lot");
        // enter parking lot
        MREG_VALMEM_GET(lpnp_report, through_slope_enter_lpnp) = true;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus14.ReservedSubElement_u8 = 1;
    } else if (last_in_parking_lot_state && !current_in_parking_lot_state) {
        MFF_LOG_INFO("ep33l exit parking lot");
        // exit parking lot
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus14.ReservedSubElement_u8 = 0;
        if(MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start)){
            MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start) = false;
        }
    }

}

void ProcessIMADASResultData(const 
    std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult> &data){
    if (nullptr == data) {
            MFF_LOG_ERROR("IMADASResult data is nullptr");
            return;
    }
    auto obj_datas = data->perception_fusion_objects_data;
    auto reserved_info_0 = data->reserved_infos[0];
    auto& mff_to_adas =  MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal).ctrl_fun_info;

    for(int i = 0; i < 14; i++){
        mff_to_adas.Reserved_float32[i] = obj_datas[i].relative_velocity.x;
        mff_to_adas.Reserved_float32[i + 14] = obj_datas[i].relative_velocity.y;

        mff_to_adas.Reserved_sint16[i] = obj_datas[i].relative_acceleration.x;
        mff_to_adas.Reserved_sint16[i + 14] = obj_datas[i].relative_acceleration.y;

        mff_to_adas.Reserved_float32[i + 28] = obj_datas[i].velocity_relative_to_ground.x;
        mff_to_adas.Reserved_float32[i + 42] = obj_datas[i].velocity_relative_to_ground.y;

        mff_to_adas.Reserved_sint16[i + 28] = obj_datas[i].relative_heading_yaw;
        mff_to_adas.Reserved_float32[i + 56] = obj_datas[i].relative_position.x;
        mff_to_adas.Reserved_float32[i + 70] = obj_datas[i].relative_position.y;

        mff_to_adas.Reserved_uint16[i] = obj_datas[i].track_id;
        mff_to_adas.Reserved_uint32[i] = obj_datas[i].shape.length;
        mff_to_adas.Reserved_uint32[i + 14] = obj_datas[i].shape.width;

        mff_to_adas.Reserved_uint8[i] = obj_datas[i].type_info.type.value;
        mff_to_adas.Reserved_uint8[i + 14] = obj_datas[i].score;
        mff_to_adas.Reserved_uint8[i + 28] = obj_datas[i].available;
    }
    //process resevedinfo [0-6]
    JsonReader reader(reserved_info_0, JsonLib::kYYJson);
    std::vector<JsonReader> reserved_infos;
    std::vector<uint8_t> reserved_uint8_t;
    std::vector<uint16_t> reserved_uint16_t;
    std::vector<int> reserved_int;
    std::vector<int32_t> reserved_int32_t;
    std::vector<float> reserved_float;

    std::string reserved_name;
    reader.Get<std::vector<JsonReader>>("reserved_infos", reserved_infos);
    for(auto reserve_info : reserved_infos){
        reserve_info.Get<std::string>("name", reserved_name, "");
        if(reserved_name == "reserved_infos0_uint8_58"){
            reserve_info.Get<std::vector<uint8_t>>("content", reserved_uint8_t);
            std::copy(reserved_uint8_t.begin(), reserved_uint8_t.end(), mff_to_adas.Reserved_uint8.begin() + 42);
        }else if(reserved_name == "reserved_infos1_uint16_86"){
            reserve_info.Get<std::vector<uint16_t>>("content", reserved_uint16_t);
            std::copy(reserved_uint16_t.begin(), reserved_uint16_t.end(), mff_to_adas.Reserved_uint16.begin() + 14);
        }else if(reserved_name == "reserved_infos2_sint16"){
            reserve_info.Get<std::vector<int>>("content", reserved_int);
            std::copy(reserved_int.begin(), reserved_int.end(), mff_to_adas.Reserved_sint16.begin() + 42);
        }else if(reserved_name == "reserved_infos2_uint32"){
            reserve_info.Get<std::vector<int32_t>>("content", reserved_int32_t);
            std::copy(reserved_int32_t.begin(), reserved_int32_t.end(), mff_to_adas.Reserved_uint32.begin() + 28);
        }else if(reserved_name == "reserved_infos2_float32"){
            reserve_info.Get<std::vector<float>>("content", reserved_float);
            std::copy(reserved_float.begin(), reserved_float.end(), mff_to_adas.Reserved_float32.begin() + 84);
        }
    }

    MREG_PUBLISH(MFF_RTE_MFFToCtlFunc_Internal, MREG_VAL_GET(MFF_RTE_MFFToCtlFunc_Internal));
    MFF_LOG_DEBUG("process im adas reservedinfo:%s", reserved_info_0.c_str());
}

void ProcessMapProviderNaviInfoData(const std::shared_ptr<maf_std::Header>& data){
    if (nullptr == data) {
            MFF_LOG_ERROR("data is nullptr");
            return;
    }
    JsonReader reader(data->frame_id, JsonLib::kYYJson);

    reader.Get<uint8_t>("dynamic_occupation_lane.type",MREG_VAL_GET(occupation_lane_type));
    reader.Get<uint32_t>("dynamic_occupation_lane.distance",MREG_VAL_GET(occupation_lane_distance));
    reader.Get<float>("dynamic_occupation_lane.confidence",MREG_VAL_GET(occupation_lane_confidence));


    //记录occupation_lane_type从非0跳0
    static uint8_t last_dynamic_occupation = 0;
    if(MREG_VAL_GET(occupation_lane_type) == 0 && last_dynamic_occupation != 0 ) {
        MREG_VAL_GET(last_dynamic_occupation_flag) = true;
        MFF_LOG_INFO("occupation_lane_type从非0跳0.");
    }
    last_dynamic_occupation = MREG_VAL_GET(occupation_lane_type);
    

    reader.Get<uint8_t>("time_restrict_lane.type.value",MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_type);

    reader.Get<uint32_t>("time_restrict_lane.length",MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_length);
    std::vector<uint8_t> time_restrict_lane_restrict_lanes_info;
    reader.Get<std::vector<uint8_t>>("time_restrict_lane.restrict_lanes",time_restrict_lane_restrict_lanes_info);
    MREG_VAL_GET(time_restrict_lane_info).time_restrict_lane_restrict_lanes_flag = (std::find(time_restrict_lane_restrict_lanes_info.begin(), time_restrict_lane_restrict_lanes_info.end(), 1) != time_restrict_lane_restrict_lanes_info.end());

    MFF_LOG_DEBUG("ProcessMapProviderNaviInfoData: %s.",data->frame_id.c_str());

}

void ProcessMEBObjects(const std::shared_ptr<maf_adas::StaticObstacleCollision> &data){
    static uint8_t last_active_brake = 0x0;
    static uint64_t cool_time = NOW_S;
    auto& aebcontrol_msg = MREG_VAL_GET(MAF_RTE_MFFToAEBControlInfo_Internal);

    if(MREG_VAL_GET(meb_switch_conf_cloud)){
        bool meb_brake_req = data->meb_brake_req;
        bool meb_warn_req = data->meb_warn_req;
        int meb_direction = data->direction.value;
        MREG_VAL_GET(adas_meb_direction) = meb_direction;
        uint8_t current_active_brake = MREG_VAL_GET(MFF_RTE_AEBMonitor_Internal)->reserved4[43];
        if(0x4 == current_active_brake) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.reserved_type_status30.ReservedSubElement_u8 = meb_direction; // MEB障碍物方向
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus25.ReservedSubElement_u8 = 0x01;// 打开ISC显示
            cool_time = NOW_S;
        }

        uint64_t dur = NOW_S - cool_time;
        if(0x4 == last_active_brake && 0x4 != current_active_brake && NOW_S - cool_time > 5) {
           MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus25.ReservedSubElement_u8 = 0x0;// 关闭ISC显示
           cool_time = NOW_S;
        }

        aebcontrol_msg.reserved3[3] = MREG_VAL_GET(memparking_meb_switch_Info);  // 0x2: brake 0x1: warn 0x0: off
        aebcontrol_msg.reserved3[2] = meb_direction == 1 || meb_direction == 5 || meb_direction == 7 ? 0x1 : 
                                      meb_direction == 4 || meb_direction == 6 || meb_direction == 8 ? 0x2 : 
                                      meb_direction == 2 ? 0x3 :
                                      meb_direction == 3 ? 0x4 : 0x0;
        
        aebcontrol_msg.reserved3[1] = meb_warn_req ? 0x1 : 0x2;
        aebcontrol_msg.reserved3[0] = meb_brake_req ? 0x1 : 0x2;
       
        MFF_LOG_IF(INFO, meb_brake_req != 0,"Get current_active_brake : %d, last_active_brake:%d , dur_cooltime: %lu, meb_brake_req:%d, meb_warn_req:%d, meb_direction:%d, Publish aebcontrol_msg reserved3 3-%d, 2-%d, 1-%d, 0-%d", \
                      current_active_brake, last_active_brake, dur, \
                      meb_brake_req, meb_warn_req, meb_direction, \
                      aebcontrol_msg.reserved3[3], aebcontrol_msg.reserved3[2], aebcontrol_msg.reserved3[1], aebcontrol_msg.reserved3[0]);

        last_active_brake = current_active_brake;
        // MREG_PUBLISH(MAF_RTE_MFFToAEBControlInfo_Internal, aebcontrol_msg);

    }
}

void ProcessDMSData(const std::shared_ptr<maf_dms::DMS>& data) {

    if (nullptr == data) {
        MFF_LOG_ERROR("DMS Data is nullptr");
        return;
    }
    auto dms_result = data->dms_frame_result;
    auto& dms_res = MREG_VALMEM_GET(perception_vision_dms,dms_frame_result);

    
    // //记录分心无反应时刻
    // if (dms_result.dms_distraction_result.distraction_level_type.value != 3) {
    //     MREG_VAL_GET(dms_no_reaction_distraction_timestamp_ns) = NOW_NS;
    //     MFF_LOG_INFO("[临时测试]非无反应分心，更新时间戳.")
    // }
    // //记录疲劳无反应时刻
    // if (dms_result.dms_drowsiness_result.drowsiness_level_type.value != 3) {
    //     MREG_VAL_GET(dms_no_reaction_drowsiness_timestamp_ns) = NOW_NS;
    //     MFF_LOG_INFO("[临时测试]非无反应疲劳，更新时间戳.")
    // }
    //接收maf的dowse/distract/abnaction报警信号
    auto& daa = MREG_VAL_GET(adas_status).daa;
    daa.drowsiness_level_type =
        data->dms_frame_result.dms_drowsiness_result.drowsiness_level_type.value;
    daa.distraction_level_type =
        data->dms_frame_result.dms_distraction_result.distraction_level_type.value;
    daa.eyelimit_level_type =
        data->dms_frame_result.func_limited_result.function_limited_type.value;
    daa.camoclu_level_type = data->fusa.occlusion_status.value;

    JsonReader reader(data->header.frame_id, JsonLib::kYYJson);
    reader.Get<uint16_t>("DMSAbnormalActionResult.abnormal_action_type",daa.abnaction_level_type);


    const auto& drowse_level_map = CFG_GET(daa.drowse.drowse_level_map);
    const auto& distraction_level_map = CFG_GET(daa.distraction.distraction_level_map);
    const auto& abnaction_level_map = CFG_GET(daa.abnaction.abnaction_level_map);
    const auto& eyelimit_level_map = CFG_GET(daa.eyelimit.eyelimit_level_map);
    const auto& camoclu_level_map = CFG_GET(daa.camoclu.camoclu_level_map);
    if (eyelimit_level_map.count(daa.eyelimit_level_type)) {
        daa.eyelimit_hmi_level_type_raw =
            static_cast<uint16_t>(eyelimit_level_map.at(daa.eyelimit_level_type));
    } else {
        daa.eyelimit_hmi_level_type_raw = 0;
    }
    if (camoclu_level_map.count(daa.camoclu_level_type)) {
        daa.camoclu_hmi_level_type_raw =
            static_cast<uint16_t>(camoclu_level_map.at(daa.camoclu_level_type));
    } else {
        daa.camoclu_hmi_level_type_raw = 0;
    }


    if (drowse_level_map.count(daa.drowsiness_level_type)) {
        daa.drowsiness_hmi_level_type_raw =
            static_cast<uint16_t>(drowse_level_map.at(daa.drowsiness_level_type));
    } else {
        daa.drowsiness_hmi_level_type_raw = 0;
    }
    if (distraction_level_map.count(daa.distraction_level_type)) {
        daa.distraction_hmi_level_type_raw =
            static_cast<uint16_t>(distraction_level_map.at(daa.distraction_level_type));
    } else {
        daa.distraction_hmi_level_type_raw = 0;
    }
    daa.abnaction_hmi_level_type_raw = 0;
    for (const auto& item : abnaction_level_map) {
        auto level = item.second;
        if (daa.abnaction_level_type & static_cast<uint16_t>(item.first)) {
            if (level > daa.abnaction_hmi_level_type_raw) {
                daa.abnaction_hmi_level_type_raw = static_cast<uint16_t>(level);
            }
        }
    }


    uint16_t abnormal_action_type = 0;
    reader.Get<uint16_t>("DMSAbnormalActionResult.abnormal_action_type",abnormal_action_type);
    MFF_LOG_DEBUG("[20250620]abnormal_action_type : %d",abnormal_action_type);
    MREG_VAL_GET(abnormal_action_type) = abnormal_action_type;

    dms_res.dms_gaze_roi_result.gaze_roi_zone.value = dms_result.dms_gaze_roi_result.gaze_roi_zone.value;


    dms_res.dms_drowsiness_result.drowsiness_level_type.value = dms_result.dms_drowsiness_result.drowsiness_level_type.value;
    dms_res.dms_distraction_result.distraction_level_type.value = dms_result.dms_distraction_result.distraction_level_type.value;

    dms_res.func_limited_result.function_limited_type.value = dms_result.func_limited_result.function_limited_type.value;
    // reader.Get<uint8_t>("DMSAbnormalActionResult.abnormal_action_type",MREG_VAL_GET(abnormal_action_type),255);
    // dms_res.dms_head_result.position_head_wcs.x = dms_result.dms_head_result.position_head_wcs.x;
    // dms_res.dms_head_result.position_head_wcs.y = dms_result.dms_head_result.position_head_wcs.y;
    // dms_res.dms_head_result.position_head_wcs.z = dms_result.dms_head_result.position_head_wcs.z;
    // dms_res.dms_head_result.position_head_wcs = dms_result.dms_head_result.position_head_wcs;//眉心坐标
    // dms_res.func_limited_result.function_limited_type.value = dms_result.func_limited_result.function_limited_type.value;//功能受限
    
    

    MFF_LOG_INFO("ProcessDMSData: drowsiness_level_type %d, distraction_level_type %d, DMSAbnormalActionResult: %s, function_limited_type %d,"
                "eyelimit_level_type %d,camoclu_hmi_level_type %d",
                dms_result.dms_drowsiness_result.drowsiness_level_type.value, dms_result.dms_distraction_result.distraction_level_type.value,
                data->header.frame_id.c_str(),dms_result.func_limited_result.function_limited_type.value, 
                daa.eyelimit_level_type,daa.camoclu_level_type);

}

void ProcessDMSNodesStatusData(const std::shared_ptr<maf_framework_status::NodesStatus>& data) {
    if (nullptr == data) {
        MFF_LOG_ERROR("DMS Data is nullptr");
        return;
    }
    //DMS相机软件故障
    //收不到dms相机故障，将dms相机状态置ok
    if(MREG_VAL_GET(camera_status).find(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV) != MREG_VAL_GET(camera_status).end()) {
        MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status = CameraFailsafeType::OK;
    }

    MFF_FOR_START (auto& item : data->nodes_status) {
        if((item.node_type == 0x33 || item.node_type == 0x36)) continue;
        MFF_LOG_DEBUG("相机类型: %d. status: %d.", item.node_type, item.status);
        if (item.node_type == 0x1A) {
            MFF_LOG_DEBUG("[临时测试]DMS相机故障, node_type: %d",item.node_type);
            SetCameraFailsafeStatus(
                maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV, item);
        } else {
            continue;
        }
        MFF_FOR_END
    }

}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
