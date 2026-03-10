#pragma once
#include <list>
#include "mjson/mjson.hpp"
#include "mtime_core/mtime.h"
#include "mlog_macro.h"
#include "mlog_core/mlog.h"
#include <vector>
#include <queue>

//#include "maf_mff_ce.h"
//#include "mffmsg_common.h"
#include "maf_interface/maf_mff_ce.h"

#include "maf_interface.h"  //根据docker环境文件修改

#include "line_segment2d.h"
#include "rapidjson_helper.h"

namespace mff {
namespace ep33l {
namespace ce {
  
#define MAX_STRING_LENGTH 1024*80 //解析NPPLANNINGINFO信息允许的最大字符串长度，其值为正常测试值5倍左右
#define MAX_RFLINE_NUM 1000 //接收到的参考线点size最大值，避免vector存储申请内存过大

using MLALocalizationPtr = std::shared_ptr<maf_mla_localization::MLALocalization>;
using FusionPtr = std::shared_ptr<maf_perception_interface::PerceptionFusionObjectResult>;
using MSDPlanningPtr = std::shared_ptr<maf_planning::Planning>;
using NPPlanningPtr = std::shared_ptr<maf_std::Header>;

struct Position {
  double x;
  double y;
  double z;
};

struct LaneChangeInfo {
  int type;
  int status;
  int direction;
  int trigger_reason;
  int fail_reason;
};

struct RampInfo {
  float distance_to_ramp_start;
  float distance_to_ramp_end;
};

struct current_lane_info {
  int lc_map_decison;
  float lc_map_decision_offset;
  float dis_to_need_merge_point;
  int type;
};

static constexpr int MAX_POINTS_NUM = 100;

struct ReferecePointsInfo {
  Position points[MAX_POINTS_NUM];
  int length;
};

class StatusAnalyzer {
public:
  //StatusAnalyzer() = delete;

  explicit StatusAnalyzer() ;

  //explicit StatusAnalyzer(const mjson::Json& config);

  ~StatusAnalyzer();

  void init(const mjson::Json& config);

  void processVehicleData(const MLALocalizationPtr& egopose_data);

  void processLTunnel(const MLALocalizationPtr& egopose_data);

  void processEgopose(const MLALocalizationPtr& egopose_data);

  void processChangeLaneF(const NPPlanningPtr& planning_info);

  void processCutInAvoidence(const MLALocalizationPtr& egopose_data);

  void processRamp(const NPPlanningPtr& planning_info);

  void processMerge(const NPPlanningPtr& planning_info);

  void processPlanningInfo(const NPPlanningPtr& planning_info);

  void processAvoid();

  void processCone(const MSDPlanningPtr& planning_data , const FusionPtr& fusion_data);

  maf_mff_ce::CE_Result analyzeResult();

  void clearResults();

  void clearLastResults();

  void reSetCE(maf_mff_ce::CE_Result result);

  void updateLastResultTriggerTime();
  
  void processOthers(std::shared_ptr<maf_mff_ce::CE_Result> &data);

private:
  mjson::Json config_;
  std::list<maf_mff_ce::CE_Result> results_;
  maf_mff_ce::CE_Result default_result_;
  maf_perception_interface::Point3f cur_enu_point_;
  maf_mff_ce::CE_Result last_result_;

  uint64_t last_result_trigger_time_;
  uint64_t warning_keep_time_threshold_;
  uint64_t error_keep_time_threshold_;
  float cur_speed_;
  Position cur_pos_ = {};
  double cur_yaw_ = { 0.0 };
  bool cur_speed_available;
  bool cur_pos_available;
  bool cur_yaw_available;
  float lateral_acceleration_;
  float lon_acceleration_;
  float avg_kappas_;
  std::queue<double> avg_kappas_10_;

  float sharp_turn_danger_warning_threshold_;
  float sharp_turn_take_over_threshold_;
  float cun_in_acc_warning_threshold_;
  float cun_in_acc_take_over_threshold_;
  float cone_warning_threshold_;
  float cone_take_over_threshold_;
  float cl_waitting_time_warning_threshold_;
  float cl_waitting_time_take_over_threshold_;
  float avoid_time_warning_threshold_; 
  float avoid_time_take_over_threshold_;
  float avoid_l_threshold_;

  bool is_lane_changing_;
  LaneChangeInfo lane_change_info_;
  uint64_t lane_change_begin_time_us_;
  uint64_t last_lane_change_time_us_;
  uint64_t lane_change_ready_last_time_us_;

  RampInfo ramp_info_;
  current_lane_info current_lane_info_;

  int cur_speed_disable_count_;
  int cur_pos_disable_count_;
  int cur_yaw_disable_count_;

  float onto_ramp_dis_threshold_;
  float off_ramp_dis_threshold_;

  float onto_ramp_take_over_ttc_threshold_;
  float onto_ramp_danger_warning_ttc_threshold_;
  float off_ramp_take_over_ttc_threshold_;
  float off_ramp_danger_warning_ttc_threshold_;

  float cia_up_20_warning_threshold_;
  float cia_up_20_take_over_threshold_;
  float cia_under_5_warning_threshold_;
  float cia_under_5_take_over_threshold_;
  float cia_5_20_warning_threshold_;
  float cia_5_20_take_over_threshold_;

  std::vector<LineSegment2d> center_lane_segments_;
  std::vector<Vec2d> center_refline_points_;
  std::vector<LineSegment2d> trajecoty_segments_;
  std::vector<Vec2d> trajectory_points_;
  std::vector<double> accumulated_s_;
  std::vector<double> traj_accumulated_s_;
  bool refline_available_;
  bool last_in_danger_;
  uint64_t avoid_begin_time_us_;
  bool enable_use_lt_function_;
  int avoid_car_num_;

  int sharp_turn_cnt_;
  int cia_cnt_;
  int ramp_cnt_;
  int merge_cnt_;
  int cone_cnt_;
  int avoid_cnt_;
  int lt_cnt_;
  int cl_cnt_;
  int nomal_cnt_;


private:
  // template <typename T>
  // bool is_same_point(const T& a, const T& b);

  // Position coordinate_transformation(const Position& pos) const;

  // float calculateDistance2D(const Position& p1, const Position& p2);

  // float calculateClosestDistance2D(const Position& target, const Position& p1,
  //                                  const Position& p2);

  // bool isBetweenPoints2D(const Position& target, const Position& p1,
  //                        const Position& p2);

  bool isCone(const maf_perception_interface::ObjectTypeInfo& type_info);

  bool toCenterLaneSL(const Vec2d &point , double *s, double *l);
  bool toTrajectorySL(const Vec2d &point ,double *s, double *l);
  double ComputeKappa(const  std::vector<Vec2d>& xy_points);
};

}  // namespace ce
}  // namespace ep33l
}  // namespace mff
