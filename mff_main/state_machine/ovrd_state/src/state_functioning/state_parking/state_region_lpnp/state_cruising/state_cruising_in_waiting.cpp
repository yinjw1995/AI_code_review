#include "core_mlog_macro.h"
#include "state/state_cruising_in_waiting.h"
#include "utils_common.h"

#include "core_utils_common.hpp"
#include "utils/json.h"
#include <Eigen/Dense>
#include "mjson/mjson.hpp"
#include "core_mjson_helper.h"

#include <utility>  //std::pair
#include <cmath>    //std::tan
#include <numeric>  //std::accumulate

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;
using mff::core::common::mjson_calm_down;

// 储最近车位信息。
struct closetPsdInfo {
    uint32_t psdId = 0;
    std::vector<uint32_t> associatedRoadIds = {};
    Eigen::Vector2d psdCenter = Eigen::Vector2d::Zero();
    double psdLength = 0.0;
    double psdWidth = 0.0;
    std::vector<Eigen::Vector2d> shortSideMidpoints = {Eigen::Vector2d::Zero(),Eigen::Vector2d::Zero()};
};

StateCruisingInWaiting::StateCruisingInWaiting(const std::string& name) : MFFState(name) {
    actor_cond_add(100, "CruisingInWaitParkingOutDirectionTimeOut",
                   BUILD_CONDITION(CondWaitParkingOutDirection()),
                   BUILD_ACTION(ActWaitParkingOutDirection()));

    actor_cond_add(
        100, "Prevent_Bug",
        BUILD_CONDITION(ConditionPreventBug()),
        BUILD_ACTION(ActionPreventBug();));
}

StateCruisingInWaiting& StateCruisingInWaiting::instance() {
    static StateCruisingInWaiting instance{"StateCruisingInWaiting"};
    return instance;
}

void StateCruisingInWaiting::on_enter() {
    MREG_VAL_SET(current_state, this);
    MFF_LOG_INFO("[MFF] => LPNP: Enter %s.\n", MREG_VAL_GET(current_state)->name_get().data());

    wait_parking_out_direction_ = true;
    wait_parking_out_direction_start_time_ = NOW_MUNIT;
}
void StateCruisingInWaiting::on_exit() {
    MREG_VAL_SET(previous_state, this);
    has_executed_lpnp_park_out_direction_ = false; 
}

bool StateCruisingInWaiting::CondWaitParkingOutDirection() {
    return wait_parking_out_direction_;
}

bool StateCruisingInWaiting::isWaitParkingOutDirectionTimedOut() {
    const auto maxWaitParkingOutDirectionTimeNs =
        MREG_VALMEM_GET(mff_config, parking)
           .pnp.lpnp_out.parking_out
           .max_wait_planning_parking_out_direction_time;
    return  NOW_MUNIT> (wait_parking_out_direction_start_time_ + maxWaitParkingOutDirectionTimeNs);
}


void StateCruisingInWaiting::ActWaitParkingOutDirection() {
    if (isWaitParkingOutDirectionTimedOut()) {
        MFF_LOG_INFO(
            "[MFF] => LPNP_OUT %s: wait parking out direction time out",
            __FUNCTION__);

        
        has_executed_lpnp_park_out_direction_ = false;
        MFF_LOG_INFO("[LPNP_OUT]: wait parking out direction time out");

        TriggerEvent("QuitCruisingInWaiting");
    } else {
        const auto& available_park_out_direction =
            MREG_VALMEM_GET(cp_apa_planning_info, available_park_out_direction);
        // 检查是否已经执行过LpnpChooseParkingOutDirection()
        if (!has_executed_lpnp_park_out_direction_) {
            if(MREG_VALMEM_GET(mff_config, recommend_parkout_direction_switch))
            {
                lpnp_park_out_direction_ = MREG_VALMEM_GET(pnp_planning_info,recommend_park_out_direction);
            }
            else{
            lpnp_park_out_direction_ = LpnpChooseParkingOutDirection();
            }
            
            has_executed_lpnp_park_out_direction_ = true;
            MFF_LOG_INFO("[LPNP_OUT] => [Front:1 Left:2 Right:4 PARALLEL_LEFT_OUT:64 PARALLEL_RIGHT_OUT:256] Lpnp_Park_OUT_Direction : %u",lpnp_park_out_direction_);
        }

        MFF_LOG_INFO("[LPNP_OUT] => wait parking out direction %d", available_park_out_direction);
        
        MREG_VALMEM_GET(lpnp_report, available_park_out_direction) = MREG_VALMEM_GET(cp_apa_planning_info, available_park_out_direction);
        MFF_LOG_INFO("[pre_LPNP_OUT] => available_park_out_direction %d", MREG_VALMEM_GET(lpnp_report, available_park_out_direction));        

        if (available_park_out_direction & (uint32_t)lpnp_park_out_direction_) {
            has_executed_lpnp_park_out_direction_ = false;
            wait_parking_out_direction_ = false;

            MREG_VAL_GET(chosen_parking_out_direction) = (uint32_t)lpnp_park_out_direction_;

            if(CM(IsApaParkingOutCanBeActivated)() && CM(IsApaModeApaOut)()){
                TriggerEvent(MFF_MCORE::EVT_RequestAPAParkingOut);
            }else{
                MFF_LOG_INFO("ParkingOutCannotActive");
                TriggerEvent("QuitCruisingInWaiting");
            }
        }
    }
}

bool StateCruisingInWaiting::ConditionPreventBug(){
    const auto kMaxWaitParkoutDirectionTime =
        MREG_VALMEM_GET(mff_config, parking).pnp.lpnp_out.parking_out
            .max_wait_planning_parking_out_direction_time + mff::utils::sec(3);
    
    return (NOW_MUNIT > wait_parking_out_direction_start_time_ +
                   kMaxWaitParkoutDirectionTime) && 
            (!(static_cast<bool>(CM(IsCurrentInAPAPreactive)()) || static_cast<bool>(CM(IsCurrentInAPAParkingOut)()) || 
               static_cast<bool>(CM(IsCurrentInAPAParkingStopping)()) || static_cast<bool>(CM(IsCurrentInAPAParkingPaused)())));
}

void StateCruisingInWaiting::ActionPreventBug(){
    MFF_LOG_INFO("Find serious Problem.");
    MFF_MCORE::SendParkingRequestToPlanning(
                         (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    TriggerEvent("QuitCruisingInWaiting");
}

static double calculateSignedAngle(const Eigen::Vector2d& vector1, const Eigen::Vector2d& vector2) {
    double angleRad = std::atan2(vector2.y(), vector2.x()) - std::atan2(vector1.y(), vector1.x());
    double angleDeg = angleRad * (180.0 / M_PI);

    // Normalize the angle to be within [-180, 180] range
    while (angleDeg > 180.0) angleDeg -= 360.0;
    while (angleDeg < -180.0) angleDeg += 360.0;

    return angleDeg;
}

//计算两个向量对应的直线夹角(0到90°)
static double angleBetweenLines(const Eigen::Vector2d& v1, const Eigen::Vector2d& v2) {
    // 计算单位向量
    Eigen::Vector2d unit_v1 = v1.normalized();
    Eigen::Vector2d unit_v2 = v2.normalized();

    // 计算两个单位向量的点积
    double dot_product = unit_v1.dot(unit_v2);

    // 计算夹角的余弦值并确保其在[-1, 1]范围内，防止计算误差导致异常
    double cos_angle = std::max(-1.0, std::min(dot_product, 1.0));

    double angle_radians = std::acos(cos_angle);
    double angle_degrees = angle_radians * (180.0 / M_PI);

    // 由于点积可能返回锐角（acute）或钝角（obtuse），我们需要取最小角度
    return std::min(angle_degrees, 180.0 - angle_degrees);
}

//计算点到直线(用直线上一点和方向向量表示)的距离
static double pointToLineDistance(const Eigen::Vector2d& point, const Eigen::Vector2d& linePoint, const Eigen::Vector2d& lineVector) {
    // 计算线点到点的向量
    Eigen::Vector2d pointVector = point - linePoint;

    // 在二维空间中，交叉乘积变成了一个标量值（在三维空间中它是一个向量）
    // 这个值等于两个向量构成的平行四边形的面积
    double crossProductMagnitude = lineVector.x() * pointVector.y() - lineVector.y() * pointVector.x();

    // 计算直线向量的长度
    double lineVectorMagnitude = lineVector.norm();

    // 使用交叉乘积的模除以线向量的模计算距离
    double distance = std::abs(crossProductMagnitude) / lineVectorMagnitude;

    return distance;
}

//判断车位是否是水平车位，如果车位的长边和附近的road接近平行，就认为是水平车位
static bool isHorizontalParkingSpace(
    const closetPsdInfo& closetPsd,
    const Eigen::Vector2d& averageVector,
    const std::vector<double>& xRoad,
    const std::vector<double>& yRoad,
    Eigen::Vector2d& nearestRoadCenter )
{
    Eigen::Vector2d longestEdgeVector = closetPsd.shortSideMidpoints[0] - closetPsd.shortSideMidpoints[1];
    double angle = angleBetweenLines(longestEdgeVector, averageVector);
    Eigen::Vector2d closestRoadCenter(0,0);
    bool isHorizontal = 0;
    double distThreshold = closetPsd.psdWidth / 2;
    Eigen::Vector2d psdCenter = closetPsd.psdCenter;
    if (angle <= 20) {
        std::vector<std::pair<Eigen::Vector2d, double>> distances;

        // 与zip相等的操作，前提是x_road和y_road具有相同的大小
        for (size_t i = 0; i < xRoad.size(); ++i) {
            Eigen::Vector2d roadCenter(xRoad[i], yRoad[i]);
            double distance = pointToLineDistance(roadCenter, psdCenter, longestEdgeVector);
            distances.emplace_back(roadCenter, distance);
        }

        // 根据到直线的距离排序
        std::sort(distances.begin(), distances.end(), [](const auto& a, const auto& b) {
            return a.second < b.second;
        });

        // 获取最近的5个点及其到直线的距离
        std::vector<std::pair<Eigen::Vector2d, double>> closestCenters(
            distances.begin(), distances.begin() + std::min(5, static_cast<int>(distances.size())));

        // 找出这些点中离psd_center最近的点
        if (closestCenters.empty()) {
            return isHorizontal;
        }
        auto closestPsdCenter = *std::min_element(
            closestCenters.begin(), closestCenters.end(), [&psdCenter](const auto& a, const auto& b) {
                return (a.first - psdCenter).norm() < (b.first - psdCenter).norm();
            });

        //closestRoadCenter是到 过psdCenter，方向向量为longestEdgeVector的直线，距离最近的5个roadCenter中,到psdCenter距离最近的点;
        //minDistance是所有roadCenter到过psdCenter，方向向量为longestEdgeVector的直线的最小距离
        double minDistance = distances.front().second;
        closestRoadCenter = closestPsdCenter.first;

        if (minDistance > distThreshold) {
            isHorizontal = 1;
        } else {
            double distanceToPsdCenter = (closestRoadCenter - psdCenter).norm();
            if (distanceToPsdCenter >= 2 * closetPsd.psdLength) {
                isHorizontal = 1;
            }
        }
    }

    // 如果找到了最近的路中心，则更新nearestRoadCenter
    if (closestRoadCenter.norm() > 0) {
        nearestRoadCenter = closestRoadCenter;
        MFF_LOG_INFO("[LPNP_OUT] => closestRoadCenter : [ %f , %f ]",closestRoadCenter.x(),closestRoadCenter.y());
    }

    return isHorizontal;
}

static bool determineForwardFlag(
    const closetPsdInfo& closetPsd,
    const std::vector<double>& xRoad,
    const std::vector<double>& yRoad,
    const Eigen::Vector2d& nearestRoadCenter)
{
    // Initialize the forward flag
    bool forwardFlag = 0;

    // Ensure there are at least 5 points to form segments
    if (xRoad.size() < 5 || yRoad.size() < 5) {
        return forwardFlag;
    }

    Eigen::Vector2d psdCenter = closetPsd.psdCenter;

    Eigen::Vector2d nearestMidpointToRoadCenter;
    //取出泊出的短边中点
    if((closetPsd.shortSideMidpoints[0] - nearestRoadCenter).norm() < (closetPsd.shortSideMidpoints[1] - nearestRoadCenter).norm()){
        nearestMidpointToRoadCenter = closetPsd.shortSideMidpoints[0];
    } else {
        nearestMidpointToRoadCenter = closetPsd.shortSideMidpoints[1];
    }

    //车位中心指向泊出的短边中点
    Eigen::Vector2d vectorPsdToNearestMidpoint = nearestMidpointToRoadCenter - psdCenter;

    size_t totalPoints = xRoad.size();

    // Iterate over road points, selecting segments of 5 consecutive points
    for (size_t startIdx = 0; startIdx <= totalPoints - 5; ++startIdx) {
        // Compute vectors within this segment of 5 points and calculate average vector
        Eigen::Vector2d sum(0.0, 0.0);
        for (size_t i = startIdx; i < startIdx + 4; ++i) { // Use 4 here to get vectors between 5 points
            Eigen::Vector2d vector(xRoad[i+1] - xRoad[i], yRoad[i+1] - yRoad[i]);
            sum += vector;
        }
        Eigen::Vector2d averageVector = sum / 4.0; // We have exactly 4 vectors between 5 points

        // Calculate signed angle between PSD vector and average road vector
        double isForwardAngle = calculateSignedAngle(vectorPsdToNearestMidpoint, averageVector);

        // Check angle within threshold
        if (std::abs(isForwardAngle) <= 10) {
            // Third point of the segment is the middle one
            size_t middleIdx = startIdx + 2;
            Eigen::Vector2d roadMiddlePoint(xRoad[middleIdx], yRoad[middleIdx]);

            // Calculate distance from PSD center to the line defined by road's middle point and average vector
            double distanceToLine = pointToLineDistance(psdCenter, roadMiddlePoint, averageVector);

            // Check distance within threshold
            if (distanceToLine <= closetPsd.psdWidth) {
                MFF_LOG_INFO("[LPNP_OUT] => isForwardAngle : %f ,distanceToLine : %f ", isForwardAngle,distanceToLine);
                forwardFlag = 1;
                break; // No need to continue if the condition is met
            }
        }
    }

    return forwardFlag;
}


static uint32_t determineParkOutDirection(const closetPsdInfo& closetPsd, const mjson::Json::array& roads)
{
    uint32_t park_out_direction = maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_RIGHT_OUT;
    if (closetPsd.psdLength==0.0)
    {
        return park_out_direction;
    }

    std::vector<double> xRoad, yRoad;

    for (const auto& road : roads) {  // 确保 roads 是 mjson::Json::array 类型
        if (road.is_object()) {
            mjson::Reader road_reader(road);
            uint32_t currentRoadId;
            mjson_calm_down<uint32_t>(road_reader, "roadId", currentRoadId);

            for (const auto& associatedId : closetPsd.associatedRoadIds) {
                if (currentRoadId == associatedId) {
                    mjson::Json::array roadCenters{};
                    mjson_calm_down<mjson::Json::array>(road_reader, "roadCenter", roadCenters);

                    for (const auto& centerPointJson : roadCenters) {
                        if (centerPointJson.is_object()) {
                            mjson::Reader centerPointReader(centerPointJson);
                            double x, y;
                            mjson_calm_down<double>(centerPointReader, "point.x", x);
                            mjson_calm_down<double>(centerPointReader, "point.y", y);
                            xRoad.push_back(x);
                            yRoad.push_back(y);
                        }
                    }
                }
            }
        }
    }

    if (xRoad.empty() || yRoad.empty()) {
        return park_out_direction;
    }

    // 找到离车位中心点最近的道路中心点
    Eigen::Vector2d nearestRoadCenter;
    float minDistance = std::numeric_limits<float>::max();
    size_t nearestIndex = 0;
    for (size_t i = 0; i < xRoad.size(); ++i) {
        float distance = (Eigen::Vector2d(xRoad[i], yRoad[i]) - closetPsd.psdCenter).norm();
        if (distance < minDistance) {
            minDistance = distance;
            nearestIndex = i;
            nearestRoadCenter.x() = xRoad[i];
            nearestRoadCenter.y() = yRoad[i];
        }
    }

    // 计算从车位中心指向最近道路中心的向量
    Eigen::Vector2d vectorPsdToRoad = nearestRoadCenter - closetPsd.psdCenter;

    //计算最近道路中心点前后10个点之间的平均向量，用以表示轨迹方向
    std::vector<Eigen::Vector2d> vectors;
    for (int index = static_cast<int>(nearestIndex) - 10; index < static_cast<int>(nearestIndex) + 10; ++index) {
        // 确保索引在合法范围内
        if (index >= 0 && index < static_cast<int>(xRoad.size()) - 1) {
            Eigen::Vector2d vector(xRoad[index + 1] - xRoad[index],
                            yRoad[index + 1] - yRoad[index]);
            vectors.push_back(vector);
        }
    }

    // 计算所有向量的平均值,表示轨迹方向
    Eigen::Vector2d sumVectors(0, 0);
    for (const auto& vec : vectors) {
        sumVectors += vec;
    }
    Eigen::Vector2d averageVector = sumVectors / vectors.size();

    // 计算有向夹角
    double angle = calculateSignedAngle(vectorPsdToRoad, averageVector);
    MFF_LOG_INFO("[LPNP_OUT]=> angle : %f ",angle);

    // 确定泊出方向
    if (angle > 0) {
        park_out_direction = maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_LEFT_OUT; // 向左
    } 
    else {
        park_out_direction = maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_RIGHT_OUT;  // 向右
    }

    // 判断是否是水平车位
    bool horizontalFlag = isHorizontalParkingSpace(closetPsd , averageVector , xRoad , yRoad , nearestRoadCenter);
    MFF_LOG_INFO("[LPNP_OUT] => is horizontal?? : %d ",horizontalFlag);

    // 如果是水平车位,则根据angle来输出水平左泊或水平右泊
    if (horizontalFlag) {
        if (angle > 0) {
            park_out_direction = maf_system_manager::ParkingDirectionType::PARALLEL_RIGHT_OUT; // 水平向右
        } 
        else {
            park_out_direction = maf_system_manager::ParkingDirectionType::PARALLEL_LEFT_OUT;  // 水平向左
        }
        return park_out_direction;
    }

    //判断车辆是否需要向前泊出
    bool forwardFlag = determineForwardFlag(closetPsd, xRoad, yRoad, nearestRoadCenter);
    MFF_LOG_INFO("[LPNP_OUT] => forwardFlag : %d ",forwardFlag);

    if (forwardFlag) {
        park_out_direction = maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_OUT; //向前
    }

    return park_out_direction;
}

static std::pair<mjson::Json::array, mjson::Json::array> ProcessParkingLotList(const std::string& render_data) {
    GET_A_COOL_READER(reader, render_data);
    mjson::Json::array floor_array{};
    mjson_calm_down<mjson::Json::array>(reader, "floor", floor_array);

    mjson::Json::array all_psd_array{};
    mjson::Json::array all_road_array{};

    // 遍历每一个floor元素
    for (const auto& floor : floor_array) {
        mjson::Reader parking_lot_reader(floor);

        // 获取当前floor的psd和road节点
        mjson::Json::array psd_array{};
        mjson::Json::array road_array{};
        mjson_calm_down<mjson::Json::array>(parking_lot_reader, "psd", psd_array);
        mjson_calm_down<mjson::Json::array>(parking_lot_reader, "road", road_array);

        // 将当前floor的psd和road添加到总数组中
        for (const auto& psd : psd_array) {
            all_psd_array.push_back(psd);  // 使用push_back来添加元素
        }
        for (const auto& road : road_array) {
            all_road_array.push_back(road);  // 使用push_back来添加元素
        }
    }

    return {all_psd_array, all_road_array};
}

static Eigen::Vector3d GetCurAvpmapPos(){
    const auto& current_location_pos = MREG_VAL_GET(current_mla_location).position.position_local;
    const auto& transform_avp_map_to_boot = MREG_VAL_GET(current_mla_location).transform.transform_avp_map_to_boot;
    const auto& transform_q = transform_avp_map_to_boot.transform_q;
    const auto& transform_t = transform_avp_map_to_boot.transform_t;
    Eigen::Quaterniond q(transform_q.w, transform_q.x, transform_q.y, transform_q.z);
    Eigen::Vector3d t(transform_t.x, transform_t.y, transform_t.z);
    Eigen::Vector3d pos_boot(current_location_pos.x, current_location_pos.y, current_location_pos.z);

    // 计算逆变换下的平移向量（在原始旋转下，平移的相反方向）
    Eigen::Vector3d t_inv = -(q.conjugate() * t);

    // 使用逆变换矩阵将车辆坐标从 boot 转换到 avp_map
    Eigen::Vector3d current_avp_map_pos = q.conjugate() * pos_boot + t_inv;

    return current_avp_map_pos;
}

static closetPsdInfo GetClosetPsdInfo(const Eigen::Vector3d& current_avp_map_pos, const mjson::Json::array& parkingSpaces){
    closetPsdInfo closetPsd;
    double minDistance = std::numeric_limits<double>::max(); // 初始化最小距离为最大可能值
    std::vector<double> x_closetPsd, y_closetPsd;

    for (const auto& psd : parkingSpaces) {
        if (psd.is_object()) {
            mjson::Reader psd_reader(psd);

            uint32_t currentPsdId;
            mjson_calm_down<uint32_t>(psd_reader, "psdId", currentPsdId);
            std::vector<uint32_t> associatedRoadIds;
            mjson_calm_down<std::vector<uint32_t>>(psd_reader, "roadId", associatedRoadIds);
            std::vector<double> x_psd, y_psd, z_psd; // 添加了用于存储 Z 坐标的向量
            mjson::Json::array points{};
            mjson_calm_down<mjson::Json::array>(psd_reader, "points", points);
            for (const auto& point : points) {
                if (point.is_object()) {
                    mjson::Reader point_reader(point);
                    double x, y, z; // 添加了 Z 坐标
                    mjson_calm_down<double>(point_reader, "x", x);
                    mjson_calm_down<double>(point_reader, "y", y);
                    mjson_calm_down<double>(point_reader, "z", z); // 获取 Z 坐标
                    x_psd.push_back(x);
                    y_psd.push_back(y);
                    z_psd.push_back(z); // 存储 Z 坐标
                }
            }

            // 计算中心点坐标
            double psdCenterX = std::accumulate(x_psd.begin(), x_psd.end(), 0.0) / x_psd.size();
            double psdCenterY = std::accumulate(y_psd.begin(), y_psd.end(), 0.0) / y_psd.size();
            double psdCenterZ = std::accumulate(z_psd.begin(), z_psd.end(), 0.0) / z_psd.size(); // 计算 Z 轴的中心坐标
            Eigen::Vector2d psdCenter(psdCenterX, psdCenterY);

            // 计算中心点和当前位置的距离（包括 Z 轴）
            double distance = std::sqrt(
                std::pow(psdCenterX - current_avp_map_pos.x(), 2) +
                std::pow(psdCenterY - current_avp_map_pos.y(), 2) +
                std::pow(psdCenterZ - current_avp_map_pos.z(), 2) // 包括 Z 轴的差值
            );

            // 更新最近的车位 ID 和最小距离
            if (distance < minDistance) {
                minDistance = distance;
                x_closetPsd = x_psd;
                y_closetPsd = y_psd;

                closetPsd.psdId = currentPsdId;
                closetPsd.associatedRoadIds = associatedRoadIds;
                closetPsd.psdCenter = psdCenter;
            }
        }
    }

    // 计算每条边的中点坐标
    std::vector<Eigen::Vector2d> midpoints;
    for (size_t i = 0; i < x_closetPsd.size(); ++i) {
        size_t next_i = (i + 1) % x_closetPsd.size();
        Eigen::Vector2d midpoint((x_closetPsd[i] + x_closetPsd[next_i]) / 2, (y_closetPsd[i] + y_closetPsd[next_i]) / 2);
        midpoints.push_back(midpoint);
    }

    // 计算每个中点到中心点的距离，并找出最远和最近的中点
    std::vector<double> distances;
    for (const auto& midpoint : midpoints) {
        distances.push_back((midpoint - closetPsd.psdCenter).norm());
    }

    std::vector<size_t> sortedIdx(distances.size());
    std::iota(sortedIdx.begin(), sortedIdx.end(), 0); // Fill with 0, 1, 2, ...
    std::sort(sortedIdx.begin(), sortedIdx.end(), 
            [&distances](size_t i1, size_t i2) { return distances[i1] < distances[i2]; });

   // 取离中心点较远的两个中点索引，即短边中点
    std::vector<Eigen::Vector2d> shortSideMidpoints = {midpoints[sortedIdx[sortedIdx.size() - 2]], midpoints[sortedIdx[sortedIdx.size() - 1]]};
    closetPsd.shortSideMidpoints = shortSideMidpoints;

    // 计算两个短边中点之间的距离，即车位的长
    closetPsd.psdLength = (shortSideMidpoints[0] - shortSideMidpoints[1]).norm();

    // 取离中心点较近的两个中点索引
    std::vector<Eigen::Vector2d> longSideMidpoints = {midpoints[sortedIdx[0]], midpoints[sortedIdx[1]]};

    // 计算两个长边中点之间的距离，即车位的宽
    closetPsd.psdWidth = (longSideMidpoints[0] - longSideMidpoints[1]).norm();

    MFF_LOG_INFO("[LPNP_OUT] => minDistance : %f",minDistance);
    return closetPsd;
}


uint32_t StateCruisingInWaiting::LpnpChooseParkingOutDirection(){

    const auto &nearest_parking_lot_id = MREG_VAL_GET(lpnp_parking_lot_id);
    const auto &parking_lot_lists = MREG_VAL_GET(parking_lot_lists);

    uint32_t park_out_direction = maf_system_manager::ParkingDirectionType::PERPENDICULAR_FRONT_RIGHT_OUT;

    for (size_t i = 0; i < parking_lot_lists.size(); ++i) {
        if (nearest_parking_lot_id == parking_lot_lists[i].id) {

            auto result = ProcessParkingLotList(parking_lot_lists[i].render_data);

            auto psd_array = result.first;
            auto road_array = result.second;

            if(psd_array.empty() || road_array.empty()){
                MFF_LOG_INFO("[LPNP_OUT] => warning! psd_array or road_array is empty!");
                break;
            }

            Eigen::Vector3d current_avp_map_pos = GetCurAvpmapPos();
            MFF_LOG_INFO("[LPNP_OUT] => current_avp_map_pos : [%f ,%f ,%f]",current_avp_map_pos.x(),current_avp_map_pos.y(),current_avp_map_pos.z());
            closetPsdInfo closetPsd = GetClosetPsdInfo(current_avp_map_pos, psd_array);
            MFF_LOG_INFO("[LPNP_OUT] => closetPsdInfo: psdId : %u  psdCenter : [%f, %f] ,psdWidth : %f, psdLength : %f",closetPsd.psdId, closetPsd.psdCenter.x() , closetPsd.psdCenter.y() ,closetPsd.psdWidth, closetPsd.psdLength);
            // 确定出口方向
            park_out_direction = determineParkOutDirection(closetPsd, road_array);

            break;
        }
    }

    return park_out_direction;
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff