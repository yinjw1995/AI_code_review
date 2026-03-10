#include "status_analyzer.h"
#include <cmath>
#include "rapidjson_helper.h"
namespace mff {
namespace ep33l {
namespace ce {

// StatusAnalyzer::StatusAnalyzer(const mjson::Json& config)
//   : config_(config),
// }
StatusAnalyzer::StatusAnalyzer(){}
void StatusAnalyzer::init(const mjson::Json& config) {    
  MFF_LOG_INFO("CE: StatusAnalyzer Init");   
  last_result_trigger_time_ = 0;
  // warning_keep_time_threshold_ = 1000000;
  // error_keep_time_threshold_ = 3000000;
  default_result_.scene = maf_mff_ce::CE_Result::NORMAL;
  default_result_.alarm_level = maf_mff_ce::CE_Result::NORMAL_DRIVING;
  cur_speed_ = 1.0e-6;
  cur_speed_available = false;
  cur_pos_available = false;
  cur_yaw_available = false;
  is_lane_changing_ = false;
  cur_speed_disable_count_ = 0;
  cur_pos_disable_count_ = 0;
  cur_yaw_disable_count_ = 0;
  // onto_ramp_dis_threshold_ = 30;
  // off_ramp_dis_threshold_ = 15;
  center_lane_segments_.clear();
  refline_available_ = false;
  last_in_danger_ = false;
  
  ramp_info_.distance_to_ramp_start = 9999;
  ramp_info_.distance_to_ramp_end =  9999;

  avg_kappas_ = 0.0;

  last_result_ = default_result_;

  sharp_turn_cnt_ = 0;
  cia_cnt_ = 0;
  ramp_cnt_ = 0;
  cone_cnt_ = 0;
  avoid_cnt_ = 0;
  lt_cnt_ = 0;
  cl_cnt_ = 0;
  nomal_cnt_ = 0;
  merge_cnt_ = 0;
  enable_use_lt_function_ = false;
  avoid_car_num_ = -1;


  auto reader = mjson::Reader(config);
  onto_ramp_take_over_ttc_threshold_
    = reader.get<float>("onto_ramp_take_over_ttc_threshold");
  onto_ramp_danger_warning_ttc_threshold_
    = reader.get<float>("onto_ramp_danger_warning_ttc_threshold");
  off_ramp_take_over_ttc_threshold_
    = reader.get<float>("off_ramp_take_over_ttc_threshold");
  off_ramp_danger_warning_ttc_threshold_
    = reader.get<float>("off_ramp_danger_warning_ttc_threshold");
  sharp_turn_danger_warning_threshold_
    = reader.get<float>("sharp_turn_danger_warning_threshold");
  sharp_turn_take_over_threshold_
    = reader.get<float>("sharp_turn_take_over_threshold");
  cone_warning_threshold_
    = reader.get<float>("cone_warning_threshold");
  cone_take_over_threshold_
    = reader.get<float>("cone_take_over_threshold");
  cl_waitting_time_warning_threshold_
    = reader.get<float>("cl_waitting_time_warning_threshold");
  cl_waitting_time_take_over_threshold_
    = reader.get<float>("cl_waitting_time_take_over_threshold");
  avoid_time_warning_threshold_
    = reader.get<float>("avoid_time_warning_threshold");
  avoid_time_take_over_threshold_
    = reader.get<float>("avoid_time_take_over_threshold");
  onto_ramp_dis_threshold_
    = reader.get<float>("onto_ramp_dis_threshold");
  off_ramp_dis_threshold_
    = reader.get<float>("off_ramp_dis_threshold");
  avoid_l_threshold_
    = reader.get<float>("avoid_l_threshold");
  warning_keep_time_threshold_
    =reader.get<float>("warning_keep_time_threshold");
  error_keep_time_threshold_
    = reader.get<float>("error_keep_time_threshold");
  cia_up_20_warning_threshold_
    = reader.get<float>("cia_up_20_warning_threshold");
  cia_up_20_take_over_threshold_
    = reader.get<float>("cia_up_20_take_over_threshold");
  cia_under_5_warning_threshold_
    = reader.get<float>("cia_under_5_warning_threshold");
  cia_under_5_take_over_threshold_
    = reader.get<float>("cia_under_5_take_over_threshold");
  cia_5_20_warning_threshold_
    = reader.get<float>("cia_5_20_warning_threshold");
  cia_5_20_take_over_threshold_
    = reader.get<float>("cia_5_20_take_over_threshold");
  enable_use_lt_function_
    = reader.get<bool>("enable_use_lt_function");

  MFF_LOG_INFO("%s, onto_ramp_take_over_ttc_threshold is (%f)", __FUNCTION__, onto_ramp_take_over_ttc_threshold_);
  MFF_LOG_INFO("%s, onto_ramp_danger_warning_ttc_threshold is (%f)", __FUNCTION__, onto_ramp_danger_warning_ttc_threshold_);
  MFF_LOG_INFO("%s, off_ramp_take_over_ttc_threshold is (%f)", __FUNCTION__, off_ramp_take_over_ttc_threshold_);
  MFF_LOG_INFO("%s, off_ramp_danger_warning_ttc_threshold is (%f)", __FUNCTION__, off_ramp_danger_warning_ttc_threshold_);
  MFF_LOG_INFO("%s, sharp_turn_danger_warning_threshold is (%f)", __FUNCTION__, sharp_turn_danger_warning_threshold_);
  MFF_LOG_INFO("%s, sharp_turn_take_over_threshold is (%f)", __FUNCTION__, sharp_turn_take_over_threshold_);
  MFF_LOG_INFO("%s, cone_warning_threshold is (%f)", __FUNCTION__, cone_warning_threshold_);
  MFF_LOG_INFO("%s, cone_take_over_threshold is (%f)", __FUNCTION__, cone_take_over_threshold_);
  MFF_LOG_INFO("%s, cl_waitting_time_warning_threshold is (%f)", __FUNCTION__, cl_waitting_time_warning_threshold_);
  MFF_LOG_INFO("%s, cl_waitting_time_take_over_threshold is (%f)", __FUNCTION__, cl_waitting_time_take_over_threshold_);
  MFF_LOG_INFO("%s, avoid_time_warning_threshold is (%f)", __FUNCTION__,avoid_time_warning_threshold_);
  MFF_LOG_INFO("%s, avoid_time_take_over_threshold is (%f)", __FUNCTION__, avoid_time_take_over_threshold_);
  MFF_LOG_INFO("%s, onto_ramp_dis_threshold is (%f)", __FUNCTION__, onto_ramp_dis_threshold_);
  MFF_LOG_INFO("%s, off_ramp_dis_threshold is (%f)", __FUNCTION__, off_ramp_dis_threshold_);
  MFF_LOG_INFO("%s, avoid_l_threshold is (%f)", __FUNCTION__, avoid_l_threshold_);
  MFF_LOG_INFO("%s, warning_keep_time_threshold is (%lu)", __FUNCTION__,warning_keep_time_threshold_);
  MFF_LOG_INFO("%s, error_keep_time_threshold is (%lu)", __FUNCTION__, error_keep_time_threshold_);
  MFF_LOG_INFO("%s, cia_up_20_warning_threshold is (%f)", __FUNCTION__, cia_up_20_warning_threshold_);
  MFF_LOG_INFO("%s, cia_up_20_take_over_threshold is (%f)", __FUNCTION__, cia_up_20_take_over_threshold_);
  MFF_LOG_INFO("%s, cia_under_5_warning_threshold is (%f)", __FUNCTION__, cia_under_5_warning_threshold_);
  MFF_LOG_INFO("%s, cia_under_5_take_over_threshold is (%f)", __FUNCTION__, cia_under_5_take_over_threshold_);
  MFF_LOG_INFO("%s, cia_5_20_warning_threshold is (%f)", __FUNCTION__, cia_5_20_warning_threshold_);
  MFF_LOG_INFO("%s, cia_5_20_take_over_threshold is (%f)", __FUNCTION__, cia_5_20_take_over_threshold_);
  MFF_LOG_INFO("%s, enable_use_lt_function is (%d)", __FUNCTION__, enable_use_lt_function_);
}

StatusAnalyzer::~StatusAnalyzer() = default;

// maf_mff_ce::CE_Result StatusAnalyzer::analyzeResult() {
//   maf_mff_ce::CE_Result res;
//   uint64_t gap_time = MTIME()->timestamp().us() - last_result_trigger_time_;
//   if (results_.empty()) {
//     if (static_cast<int>(last_result_.alarm_level)
//           == static_cast<int>(maf_mff_ce::CE_Result::DANGER_WARNING)
//         && gap_time < warning_keep_time_threshold_) {
//        MFF_LOG_INFO("%s, warnning gap time is (%lu)", __FUNCTION__,gap_time);
//       res = last_result_;
//     } else if (static_cast<int>(last_result_.alarm_level)
//                  == static_cast<int>(maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER)
//                && gap_time < error_keep_time_threshold_) {
//       MFF_LOG_INFO("%s, taker over gap time is (%lu)", __FUNCTION__,gap_time);
//       res = last_result_;
//     } else {
//       last_result_ = default_result_;
//       res = default_result_;
//     }
//   } else {
//     maf_mff_ce::CE_Result result;
//     int lowest_level = static_cast<int>(maf_mff_ce::CE_Result::NORMAL_DRIVING) + 1;
//     int lowest_scene_level = static_cast<int>(maf_mff_ce::CE_Result::NORMAL) + 50;
//     for (const auto& r : results_) {
//       auto alarm_level = static_cast<int>(r.alarm_level);
//       auto scene_level = static_cast<int>(r.scene);
//       if(alarm_level == lowest_level && scene_level < lowest_scene_level){
//         result = r;
//         lowest_level = alarm_level;
//         lowest_scene_level = scene_level;
//       }else if (alarm_level < lowest_level) {
//         result = r;
//         lowest_level = alarm_level;
//         lowest_scene_level = scene_level;
//       }
//     }
//     if ((static_cast<int>(last_result_.alarm_level)
//           == static_cast<int>(maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER)
//         && static_cast<int>(result.alarm_level)
//              == static_cast<int>(maf_mff_ce::CE_Result::DANGER_WARNING)
//         && gap_time < error_keep_time_threshold_) || (static_cast<int>(last_result_.alarm_level)
//           == static_cast<int>(maf_mff_ce::CE_Result::DANGER_WARNING) && static_cast<int>(last_result_.scene)
//           == static_cast<int>(maf_mff_ce::CE_Result::LANE_CHANGE_FAILED)
//         && static_cast<int>(result.alarm_level)
//              >= static_cast<int>(maf_mff_ce::CE_Result::DANGER_WARNING)
//         && gap_time < error_keep_time_threshold_)) {
//       res = last_result_;
//     } else {
//       res = result;
//       last_result_ = result;
//       last_result_trigger_time_ = MTIME()->timestamp().us();
//     }
//     clearResults();
//   }
//   return res;
// }

void StatusAnalyzer::updateLastResultTriggerTime(){
  last_result_trigger_time_ = MTIME()->timestamp().us();
}

maf_mff_ce::CE_Result StatusAnalyzer::analyzeResult() {
  maf_mff_ce::CE_Result res;
  uint64_t gap_time = MTIME()->timestamp().us() - last_result_trigger_time_;
  if(gap_time  < 3000000){
    MFF_LOG_DEBUG("%s, gap_time is (%lu) ms,keep last result", __FUNCTION__,gap_time/1000);
    res = last_result_;
    clearResults();
    return res;
  }
  if (results_.empty()){
    res = default_result_;
    last_result_ = default_result_;
    nomal_cnt_++;
    if(nomal_cnt_ > 100) nomal_cnt_ =10;
    if(nomal_cnt_ == 1)last_result_trigger_time_ = MTIME()->timestamp().us();
    clearResults();
    return res;
  }
  nomal_cnt_ = 0;
  maf_mff_ce::CE_Result result;
  int lowest_level = static_cast<int>(maf_mff_ce::CE_Result::NORMAL_DRIVING) + 1;
  int lowest_scene_level = static_cast<int>(maf_mff_ce::CE_Result::NORMAL) + 50;
  for (const auto& r : results_) {
    auto alarm_level = static_cast<int>(r.alarm_level);
    auto scene_level = static_cast<int>(r.scene);
    if(alarm_level == lowest_level && scene_level < lowest_scene_level){
      result = r;
      lowest_level = alarm_level;
      lowest_scene_level = scene_level;
    }else if (alarm_level < lowest_level) {
      result = r;
      lowest_level = alarm_level;
      lowest_scene_level = scene_level;
    }
  }
  res = result;
  last_result_ = result;
  last_result_trigger_time_ = MTIME()->timestamp().us();
  clearResults();
  return res;
}

void StatusAnalyzer::clearResults() { results_.clear(); }

void StatusAnalyzer::reSetCE(maf_mff_ce::CE_Result result) {
    sharp_turn_cnt_ = 0;
    cia_cnt_ = 0;
    ramp_cnt_ = 0;
    cone_cnt_ = 0;
    avoid_cnt_ = 0;
    lt_cnt_ = 0;
    cl_cnt_ = 0;
    nomal_cnt_ = 0;
    merge_cnt_ = 0;
    last_in_danger_ = false;
    last_result_ = result;
    ramp_info_.distance_to_ramp_start = 9999;
    ramp_info_.distance_to_ramp_end =  9999;
    avg_kappas_ = 0.0;
    avg_kappas_10_ = std::queue<double>();
    lane_change_info_.status = -1;
    is_lane_changing_ = false;
    avoid_car_num_ = 0;
}

void StatusAnalyzer::clearLastResults() { last_result_ = default_result_; }

//Update
void StatusAnalyzer::processVehicleData(const MLALocalizationPtr& egopose_data){
  if(egopose_data == nullptr){
    MFF_LOG_ERROR("CE: egopose_data is null");
    return;
  }
  if (egopose_data->velocity.available
      & maf_mla_localization::MLAVelocity::MLA_VEL_LOCAL) {
    const auto& v = egopose_data->velocity.velocity_local;
    cur_speed_ = std::sqrt(v.vx * v.vx + v.vy * v.vy);
    // data protection
    cur_speed_ = cur_speed_ < 1.0e-6 ? 1.0e-6 : cur_speed_;
    cur_speed_available = true;
    cur_speed_disable_count_ = 0;
  }else{
    cur_speed_available = false;
    cur_speed_disable_count_++;
    if(cur_speed_disable_count_ > 100){
      cur_speed_disable_count_ = 1;
    }
  }

  if (egopose_data->position.available
      & maf_mla_localization::MLAPosition::MLA_POSITION_LOCAL) {
    cur_pos_.x = egopose_data->position.position_local.x;
    cur_pos_.y = egopose_data->position.position_local.y;
    cur_pos_.z = egopose_data->position.position_local.z;
    cur_pos_available = true;
    cur_pos_disable_count_ = 0;
  }else{
    cur_speed_available = false;
    cur_pos_disable_count_++;
    if(cur_pos_disable_count_ > 100){
      cur_pos_disable_count_ = 1;
    }
  }

  if (egopose_data->orientation.available
      & maf_mla_localization::MLAOrientation::MLA_EULER_LOCAL) {
    cur_yaw_ = egopose_data->orientation.euler_local.yaw;
    cur_yaw_available = true;
    cur_yaw_disable_count_ = 0;
  }else{
    cur_yaw_available = false;
    cur_yaw_disable_count_++;
    if(cur_yaw_disable_count_ > 100){
      cur_yaw_disable_count_ = 1;
    }
  }  
}

void StatusAnalyzer::processPlanningInfo(const NPPlanningPtr& planning_info) {
  MFF_LOG_DEBUG("%s, CE_LT: lt_cnt_ is (%d)", __FUNCTION__,lt_cnt_);
  MFF_LOG_DEBUG("%s, CE_CLF: cl_cnt_ is (%d)", __FUNCTION__,cl_cnt_);
  MFF_LOG_DEBUG("%s, CE_CIA: cia_cnt_ is (%d)", __FUNCTION__,cia_cnt_);
  MFF_LOG_DEBUG("%s, CE_R: ramp_cnt_ is (%d)", __FUNCTION__,ramp_cnt_);
  MFF_LOG_DEBUG("%s, CE: merge_cnt_ is (%d)", __FUNCTION__,merge_cnt_);
  MFF_LOG_DEBUG("%s, CE_ST: sharp_turn_cnt_ is (%d)", __FUNCTION__,sharp_turn_cnt_);
  MFF_LOG_DEBUG("%s, CE_AVOID: avoid_cnt_ is (%d)", __FUNCTION__,avoid_cnt_);
  MFF_LOG_DEBUG("%s, CE_C: cone_cnt_ is (%d)", __FUNCTION__,cone_cnt_);
  MFF_LOG_DEBUG("%s, CE: nomal_cnt_ is (%d)", __FUNCTION__,nomal_cnt_);
  current_lane_info_.dis_to_need_merge_point = -1; 
  current_lane_info_.type = -1;
  center_refline_points_.clear();
  center_lane_segments_.clear();
  accumulated_s_.clear();

  if(planning_info == nullptr){
	MFF_LOG_ERROR("CE: planning_info is null");
    return;
  }
  //length check
  int NPPlanninginfolength = -1;
  NPPlanninginfolength = planning_info->frame_id.length();
  if((0 == NPPlanninginfolength) || (NPPlanninginfolength >= MAX_STRING_LENGTH)){
    MFF_LOG_INFO("%s, NPPlanninginfo length is (%d)", __FUNCTION__,NPPlanninginfolength);
    return;
  }

  refline_available_ = false;
  current_lane_info_.type = -1;
  avoid_car_num_ = -1;

  INIT_RJSON_READER(reader, planning_info->frame_id);

  rjson::ParseJSON<float>(reader, "need_merge_info.distance", current_lane_info_.dis_to_need_merge_point, -1);
  rjson::ParseJSON<int>(reader, "need_merge_info.type", current_lane_info_.type, 0);
  MFF_LOG_DEBUG("%s, dis_to_need_merge_point is (%f)", __FUNCTION__, current_lane_info_.dis_to_need_merge_point);
  MFF_LOG_DEBUG("%s, type is (%d)", __FUNCTION__, current_lane_info_.type);
  //update avoid info
  rjson::ParseJSON(reader, "lateral_dodge_info.object_id", avoid_car_num_, -1);
  if(avoid_car_num_ >= 0) MFF_LOG_DEBUG("%s, avoid car id is (%d)", __FUNCTION__, avoid_car_num_);  
  //update center_lane_segments_
  rjson::ParseJSON<int>(reader, "virtual_lane_info.current_lane_info.lc_map_decision",
                              current_lane_info_.lc_map_decison, 0);
  rjson::ParseJSON<float>(reader, "virtual_lane_info.current_lane_info.lc_map_decision_offset",
                           current_lane_info_.lc_map_decision_offset, -1);

  MFF_LOG_DEBUG("%s, lc_map_decision_offset is (%f)", __FUNCTION__, current_lane_info_.lc_map_decision_offset);
  MFF_LOG_DEBUG("%s, lc_map_decision is (%d)", __FUNCTION__, current_lane_info_.lc_map_decison);
  const rapidjson::Value* result_point = rjson::FindKey(reader, "virtual_lane_info.current_lane_info.lane_point_position");  
  if(result_point->Size()<= MAX_RFLINE_NUM){
    for(size_t i = 0; i < result_point->Size(); ++i){
      const rapidjson::Value& point = (*result_point)[i];
      double x = point["x"].GetDouble();
      double y = point["y"].GetDouble();
      Vec2d pos;
      pos.set_x(x);
      pos.set_y(y);
      center_refline_points_.push_back(pos);
    }
  }

  if(center_refline_points_.size() > 3) refline_available_ = true;
  double s = 0;
  for (size_t i = 0; i + 1 < center_refline_points_.size(); ++i) {
    center_lane_segments_.emplace_back(center_refline_points_[i], center_refline_points_[i + 1]);
    s += center_lane_segments_.back().length();
    accumulated_s_.push_back(s);
  }
  
  //update map matched info
  rjson::ParseJSON<float>(reader, "ramp_info.distance_to_ramp_start", ramp_info_.distance_to_ramp_start,9999);
  rjson::ParseJSON<float>(reader, "ramp_info.distance_to_ramp_end", ramp_info_.distance_to_ramp_end,9999);  
  MFF_LOG_DEBUG("%s, distance_to_ramp_start is (%f)", __FUNCTION__, ramp_info_.distance_to_ramp_start);
  MFF_LOG_DEBUG("%s, distance_to_ramp_end is (%f)", __FUNCTION__, ramp_info_.distance_to_ramp_end);
  rjson::ParseJSON<int>(reader, "lane_change_info.status", lane_change_info_.status,
                              -1);
  rjson::ParseJSON<int>(reader, "lane_change_info.direction", lane_change_info_.direction,
                             -1);
  rjson::ParseJSON<int>(reader, "lane_change_info.fail_reason", lane_change_info_.fail_reason,
                              -1);
  rjson::ParseJSON<int>(reader, "lane_change_info.type", lane_change_info_.type,
                             -1);
  rjson::ParseJSON<int>(reader, "lane_change_info.trigger_reason", lane_change_info_.trigger_reason,
                             -1);
  // current lane change finished
  if (lane_change_info_.fail_reason == -1
      && lane_change_info_.status == 4) {
    is_lane_changing_ = false;
    return;
  }
  last_lane_change_time_us_ = MTIME()->timestamp().us();
  if (!is_lane_changing_) {
    is_lane_changing_ = true;
    lane_change_begin_time_us_ = MTIME()->timestamp().us();
  }
  if( lane_change_info_.status == -1){
    is_lane_changing_ = false;
    lane_change_ready_last_time_us_ = MTIME()->timestamp().us();
  }
  if(is_lane_changing_ && lane_change_info_.status == 5){
    lane_change_ready_last_time_us_ = MTIME()->timestamp().us();
  }
  if(is_lane_changing_ && lane_change_info_.status == 6){
    is_lane_changing_ = false;
  }
  if(lane_change_info_.status == 2){
    lane_change_ready_last_time_us_ = MTIME()->timestamp().us();
  }
  END_RJSON_READER();
}


void StatusAnalyzer::processLTunnel(const MLALocalizationPtr& egopose_data) {  
  if(!enable_use_lt_function_)return;
  if(egopose_data == nullptr){
	MFF_LOG_ERROR("CE_LT: egopose_data is null");
    lt_cnt_ = 0;
    return;
  }        
  //隧道
  MFF_LOG_DEBUG("%s, egopose_data status_info is (%lu)", __FUNCTION__, egopose_data->status.status_info.common);
  if(egopose_data->status.status_info.common == 0 || egopose_data->status.status_info.common == 1 || egopose_data->status.status_info.common == 2 || egopose_data->status.status_info.common == 3){
      lt_cnt_ = 0;
      return;
  }
  if(!(egopose_data->status.status_info.common == 4 || egopose_data->status.status_info.common == 5)){
    lt_cnt_++;
    maf_mff_ce::CE_Result result{};
    result.timestamp_ns = MTIME()->timestamp().us();
    result.scene = maf_mff_ce::CE_Result::THROUGH_THE_TUNNEL;
    result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
    if(lt_cnt_ >= 100) lt_cnt_ = 5;
    if(lt_cnt_ >=5)results_.emplace_back(result);
    return;
  }
  lt_cnt_ = 0;
}

void StatusAnalyzer::processChangeLaneF(const NPPlanningPtr& planning_info){               //changelane
  if(planning_info == nullptr){
	  MFF_LOG_ERROR("CE_CLF: planning_info is null");
    cl_cnt_ = 0;
    return;
  }
  maf_mff_ce::CE_Result result{};
  if(is_lane_changing_){
    MFF_LOG_DEBUG("%s, lane_change_info_.status is (%d)", __FUNCTION__, lane_change_info_.status);
  
    // if(lane_change_info_.status == 2){
    //   result.timestamp_ns = MTIME()->timestamp().us();
    //   result.scene = maf_mff_ce::CE_Result::LANE_CHANGE_FAILED;
    //   result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
    //   cl_cnt_ = 5;
    //   if(cl_cnt_ > 100) cl_cnt_ = 5;
    //   if(cl_cnt_ >= 5) results_.emplace_back(result);
    //   return;
    // }
    if(lane_change_info_.status == 0){
      uint64_t gap_time = MTIME()->timestamp().us() - lane_change_ready_last_time_us_;
      MFF_LOG_DEBUG("%s, gap_time is (%lu)", __FUNCTION__,gap_time/1000000);
      if(gap_time >= cl_waitting_time_warning_threshold_ && gap_time <= cl_waitting_time_take_over_threshold_){
        result.timestamp_ns = MTIME()->timestamp().us();
        result.scene = maf_mff_ce::CE_Result::LANE_CHANGE_FAILED;
        result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
        cl_cnt_++;
        if(cl_cnt_ > 100) cl_cnt_ = 5;
        if(cl_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
      if(gap_time > cl_waitting_time_take_over_threshold_){
        result.timestamp_ns = MTIME()->timestamp().us();
        result.scene = maf_mff_ce::CE_Result::LANE_CHANGE_FAILED;
        result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        cl_cnt_++;
        if(cl_cnt_ > 100) cl_cnt_ = 5;
        if(cl_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }
  }
  cl_cnt_ = 0;
}

void StatusAnalyzer::processCutInAvoidence(const MLALocalizationPtr& egopose_data){  //cut in
  if(egopose_data == nullptr &&!cur_speed_available){
	MFF_LOG_ERROR("CE_CIA: egopose_data is null or cur_speed is not available");
    cia_cnt_ = 0;
    return;
  }
  if (egopose_data->acceleration.available
      & maf_mla_localization::MLAAcceleration::MLA_ACC_LOCAL) {
    lon_acceleration_ = egopose_data->acceleration.acceleration_local.ax * 9.80665;
    MFF_LOG_DEBUG("%s, lon_acceleration_ is (%f)", __FUNCTION__,lon_acceleration_);
    MFF_LOG_DEBUG("%s, cur_speed is (%f)", __FUNCTION__,cur_speed_);
    maf_mff_ce::CE_Result result{};
    result.timestamp_ns = MTIME()->timestamp().us();
    if(cur_speed_ >= 20){
      if(lon_acceleration_ <= - 3.5 *cia_up_20_take_over_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }else if(lon_acceleration_ <= - 3.5 * cia_up_20_warning_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }else if (cur_speed_ <= 5){
      if(lon_acceleration_ <= - 5 * cia_under_5_take_over_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }else if(lon_acceleration_ <= - 5 * cia_under_5_warning_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }else{
      if(lon_acceleration_ <= (0.1*cur_speed_ - 5.5)* cia_5_20_take_over_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }else if(lon_acceleration_ <= (0.1*cur_speed_ - 5.5) * cia_5_20_warning_threshold_){
        result.scene = maf_mff_ce::CE_Result::CUT_IN_AVOIDANCE;
        result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
        cia_cnt_++;
        if(cia_cnt_ > 100) cia_cnt_ = 5;
        if(cia_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }
  }
  cia_cnt_ = 0;
}

void StatusAnalyzer::processMerge(const NPPlanningPtr& planning_info){
  if(planning_info == nullptr){
	  MFF_LOG_ERROR("CE_M: planning_info is null");
    merge_cnt_ = 0;
    return;
  }
  if( current_lane_info_.dis_to_need_merge_point <= 0 || current_lane_info_.dis_to_need_merge_point > 2000){
    MFF_LOG_ERROR("CE_M: dis_to_need_merge_point is not available");
    merge_cnt_ = 0;
    return;
  }
  if(cur_speed_ <= 0){
    MFF_LOG_ERROR("CE_M: cur_speed <= 0");
    merge_cnt_ = 0;
    return;
  }
  if(current_lane_info_.type != 1){
    MFF_LOG_ERROR("CE_M: no type or type != 1");
    merge_cnt_ = 0;
    return;
  }
  if(lane_change_info_.status == 1 || lane_change_info_.status == 4){
    MFF_LOG_ERROR("CE_M: change lane status 1 or 4");
    merge_cnt_ = 0;
    return;
  }
  maf_mff_ce::CE_Result result{};
  result.timestamp_ns = MTIME()->timestamp().us();
  double ttc = 20;
  result.scene = maf_mff_ce::CE_Result::OFF_THE_RAMP;
    MFF_LOG_ERROR("CE_R:MERGE");
    if(cur_speed_available){
      ttc = current_lane_info_.dis_to_need_merge_point /cur_speed_ ;
      MFF_LOG_ERROR("%s, merge ttc is (%f)", __FUNCTION__,ttc);
      if(ttc < off_ramp_danger_warning_ttc_threshold_ && ttc > 0){
        if(ttc < off_ramp_take_over_ttc_threshold_){
          result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        }else{
          result.alarm_level =  maf_mff_ce::CE_Result::DANGER_WARNING;
        }
        merge_cnt_++;
        if(merge_cnt_ > 100) ramp_cnt_ = 5;
        if(merge_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }
    // if(current_lane_info_.dis_to_need_merge_point <= off_ramp_dis_threshold_){
    //   result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
    //   merge_cnt_++;
    //   if(merge_cnt_ > 100) ramp_cnt_ = 5;
    //   if(merge_cnt_ >= 5) results_.emplace_back(result);
    //   return;
    // }
  
  merge_cnt_ = 0;
}

void StatusAnalyzer::processRamp(const NPPlanningPtr& planning_info){          //ramp
  if(planning_info == nullptr){
	  MFF_LOG_ERROR("CE_R: planning_info is null");
    ramp_cnt_ = 0;
    return;
  }
  if( current_lane_info_.lc_map_decision_offset < 0 || current_lane_info_.lc_map_decision_offset > 2000){
    MFF_LOG_ERROR("CE_R: lc_map_decision_offset is not available");
    ramp_cnt_ = 0;
    return;
  }
  if(cur_speed_ <= 0){
    MFF_LOG_ERROR("CE_R: cur_speed <= 0");
    ramp_cnt_ = 0;
    return;
  }
  if(current_lane_info_.lc_map_decison <= 0){
    MFF_LOG_ERROR("CE_R: no need change lane for ramp");
    ramp_cnt_ = 0;
    return;
  }
  maf_mff_ce::CE_Result result{};
  result.timestamp_ns = MTIME()->timestamp().us();
  double ttc = 20;
  if(ramp_info_.distance_to_ramp_start <= 2000 && ramp_info_.distance_to_ramp_start >= 0){
    result.scene = maf_mff_ce::CE_Result::ONTO_THE_RAMP;
    MFF_LOG_ERROR("CE_R:ON RAMP");
    if(cur_speed_available){
      ttc = current_lane_info_.lc_map_decision_offset /( cur_speed_ * current_lane_info_.lc_map_decison);
      MFF_LOG_ERROR("%s, on ramp fix ttc is (%f)", __FUNCTION__,ttc);
      if(ttc < onto_ramp_danger_warning_ttc_threshold_ && ttc > 0){
        if(ttc < onto_ramp_take_over_ttc_threshold_){
          result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        }else{
          result.alarm_level =  maf_mff_ce::CE_Result::DANGER_WARNING;
        }
        ramp_cnt_++;
        if(ramp_cnt_ > 100) ramp_cnt_ = 5;
        if(ramp_cnt_ >= 5) results_.emplace_back(result);
        return;
      }
    }
    if(current_lane_info_.lc_map_decision_offset <= onto_ramp_dis_threshold_ * current_lane_info_.lc_map_decison){
      result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
      ramp_cnt_++;
      if(ramp_cnt_ > 100) ramp_cnt_ = 5;
      if(ramp_cnt_ >= 5) results_.emplace_back(result);
      return;
    }
  }
  ramp_cnt_ = 0;
}

void StatusAnalyzer::processEgopose(const MLALocalizationPtr& egopose_data) {  
  if(egopose_data == nullptr){
	MFF_LOG_ERROR("CE_ST: egopose_data is null");
    sharp_turn_cnt_ = 0;
    return;
  }       
  //sharp turn
  if (egopose_data->acceleration.available
      & maf_mla_localization::MLAAcceleration::MLA_ACC_LOCAL) {
    lateral_acceleration_ = egopose_data->acceleration.acceleration_local.ay;
    MFF_LOG_DEBUG("%s, lateral_acceleration is (%f)", __FUNCTION__,lateral_acceleration_);
    // judge sharp turn scene by lateral acceleration
    if (!is_lane_changing_
        && (std::abs(lateral_acceleration_)
            > sharp_turn_danger_warning_threshold_)) {
      maf_mff_ce::CE_Result result{};
      result.timestamp_ns = MTIME()->timestamp().us();
      result.scene = maf_mff_ce::CE_Result::SHARP_TURN;
      if (std::abs(lateral_acceleration_) > sharp_turn_take_over_threshold_) {
        result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
        sharp_turn_cnt_++;
      } else {
        result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
        sharp_turn_cnt_++;
      }
      MFF_LOG_INFO("%s, lateral_acceleration is (%f)", __FUNCTION__,lateral_acceleration_);
      if(sharp_turn_cnt_ > 100) sharp_turn_cnt_ = 5;
      if(sharp_turn_cnt_ >= 5) results_.emplace_back(result);
      return;
    }
    sharp_turn_cnt_ = 0;
  }
    // float warnning_speed_threshold = std::sqrt( sharp_turn_danger_warning_threshold_/(avg_kappas_+0.000001));
    // float take_over_speed_threshold =std::sqrt( sharp_turn_take_over_threshold_/(avg_kappas_+0.000001));
    // MFF_LOG_DEBUG("%s, sharp turn warnning speed request is (%f)", __FUNCTION__,warnning_speed_threshold);
    // MFF_LOG_DEBUG("%s, sharp turn take over speed request is (%f)", __FUNCTION__,take_over_speed_threshold);
    // if(cur_speed_>= warnning_speed_threshold){
    //   maf_mff_ce::CE_Result result{};
    //   result.timestamp_ns = MTIME()->timestamp().us();
    //   result.scene = maf_mff_ce::CE_Result::SHARP_TURN;
    //   result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
    //   if(cur_speed_>= take_over_speed_threshold) result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
    //   sharp_turn_cnt_++;
    //   if(sharp_turn_cnt_ > 100) sharp_turn_cnt_ = 5;
    //   if(sharp_turn_cnt_ >= 5) results_.emplace_back(result);
    //   return;
    // }
    // sharp_turn_cnt_ = 0;
  }

void StatusAnalyzer::processAvoid() {                                                    //avoid
  if(avoid_car_num_ < 1){
    avoid_cnt_ = 0;
    return;
  }
  if(!is_lane_changing_ && cur_pos_available && refline_available_){
    Vec2d cur_pos;
    cur_pos.set_x(cur_pos_.x);
    cur_pos.set_y(cur_pos_.y);
    double s = 0;
    double l = 0;
    if(toCenterLaneSL(cur_pos,&s,&l)){
	  MFF_LOG_DEBUG("%s, Avoid distance l is (%f)", __FUNCTION__,l);
      if(last_in_danger_ && std::abs(l) >= avoid_l_threshold_){
        uint64_t gap_time = MTIME()->timestamp().us() - avoid_begin_time_us_;
		MFF_LOG_DEBUG("%s, gap_time is (%lu)", __FUNCTION__,gap_time);
        if(gap_time > avoid_time_warning_threshold_){
          maf_mff_ce::CE_Result result{};
          result.timestamp_ns = MTIME()->timestamp().us();
          result.scene = maf_mff_ce::CE_Result::INTELLIGENT_AVOIDANCE;
          result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
          if(gap_time > avoid_time_take_over_threshold_){
            result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
          }
          avoid_cnt_++;
          if(avoid_cnt_ > 100) avoid_cnt_ = 5;
          if(avoid_cnt_ >= 4) results_.emplace_back(result);
          MFF_LOG_INFO("%s, Avoid distance l is (%f)", __FUNCTION__,l);
          MFF_LOG_INFO("%s, gap_time is (%lu)", __FUNCTION__,gap_time);
          return;
        }
      }       
      if (!last_in_danger_ && std::abs(l) >= avoid_l_threshold_){
        avoid_begin_time_us_ = MTIME()->timestamp().us();
        last_in_danger_ = true;
      }
      if(std::abs(l) < avoid_l_threshold_){
        last_in_danger_ = false;
        avoid_cnt_ = 0;
      }     
    }
    return;
  }
  last_in_danger_ = false;
  avoid_cnt_ = 0;
}

void StatusAnalyzer::processCone(const MSDPlanningPtr& planning_data , const FusionPtr& fusion_data){
  if(planning_data == nullptr || fusion_data == nullptr){
	MFF_LOG_ERROR("CE_C: msd planning_data or fusion data is null");
    cone_cnt_ = 0;
    return;
  }
  trajecoty_segments_.clear();
  trajectory_points_.clear();
  for(const auto& trajectory_data : planning_data->trajectory.path){
    Vec2d trajectory_point;
    trajectory_point.set_x(trajectory_data.position_enu.x);
    trajectory_point.set_y(trajectory_data.position_enu.y);
    trajectory_points_.push_back(trajectory_point);
  }
  double s =0;
  traj_accumulated_s_.clear();
  if(trajectory_points_.size() < 2){
	  MFF_LOG_ERROR("CE_C: trajectory_points_ size <2");
    cone_cnt_ = 0;
    return;
  }
  for(size_t i = 0; i + 1 < trajectory_points_.size(); ++i) {
      trajecoty_segments_.emplace_back(trajectory_points_[i], trajectory_points_[i + 1]);
      s += trajecoty_segments_.back().length();
      traj_accumulated_s_.push_back(s);
  }

  for(const auto& object_data : fusion_data->perception_fusion_objects_data) {
    if(isCone(object_data.type_info)) { 
      Vec2d cone_pos;
      cone_pos.set_x(object_data.position.x);
      cone_pos.set_y(object_data.position.y);
      double s = 0;
      double l = 0;
      if(toTrajectorySL(cone_pos,&s,&l)){
        if(s < 5)continue;
        MFF_LOG_DEBUG("%s, Cone l is (%f)", __FUNCTION__,l);
        MFF_LOG_DEBUG("%s, Cone s is (%f)", __FUNCTION__,s);
        if(std::abs(l) <= cone_warning_threshold_){
          maf_mff_ce::CE_Result result{};
          result.timestamp_ns = MTIME()->timestamp().us();
          result.scene = maf_mff_ce::CE_Result::CONE_COLLISION;
          result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
          if(std::abs(l) <= cone_take_over_threshold_){
            result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
          }
          cone_cnt_++;
		      MFF_LOG_INFO("%s, Cone l is (%f)", __FUNCTION__,l);
          if(cone_cnt_ > 100) cone_cnt_ = 5;
          if(cone_cnt_ >= 5) results_.emplace_back(result);
          return;
        }
      }
    } 
  }
  cone_cnt_ = 0;
}

void StatusAnalyzer::processOthers(std::shared_ptr<maf_mff_ce::CE_Result> &data){
  if(data == nullptr){
	MFF_LOG_ERROR("CE_C: ce other scene data is null");
    return;
  }
  maf_mff_ce::CE_Result result{};
  result.timestamp_ns = MTIME()->timestamp().us();
  result.scene = maf_mff_ce::CE_Result::OTHERS;
  uint8 APMI = data->AIPilotMsgIndcr;
  if(APMI == 0x43 || APMI == 0x39 || APMI == 0x58){
    result.alarm_level = maf_mff_ce::CE_Result::DANGER_WARNING;
    results_.emplace_back(result);
  }
  if(APMI == 0x57 || APMI == 0x3E || APMI == 0x0E || APMI == 0x0F || APMI == 0x66 || APMI == 0x2B || APMI == 0x63 || APMI == 0x59 || APMI == 0x5A){
    result.alarm_level = maf_mff_ce::CE_Result::REMIND_TO_TAKE_OVER;
    results_.emplace_back(result);
  }  
}

//util

// template <typename T>
// bool StatusAnalyzer::is_same_point(const T& a, const T& b) {
//   return std::abs(a.x - b.x) < 1.0e-6 && std::abs(a.y - b.y) < 1.0e-6
//          && std::abs(a.z - b.z) < 1.0e-6;
// }

// Position StatusAnalyzer::coordinate_transformation(const Position& pos) const {
//   float cy = std::cos(-cur_yaw_);
//   float sy = std::sin(-cur_yaw_);
//   Position result{};
//   result.x = (pos.x - cur_pos_.x) * cy - (pos.y - cur_pos_.y) * sy;
//   result.y = (pos.x - cur_pos_.x) * sy + (pos.y - cur_pos_.y) * cy;
//   result.z = pos.z - cur_pos_.z;
//   return result;
// }

// float StatusAnalyzer::calculateDistance2D(const Position& p1,
//                                           const Position& p2) {
//   return std::sqrt((p1.x - p2.x) * (p1.x - p2.x)
//                    + (p1.y - p2.y) * (p1.y - p2.y));
// }

// float StatusAnalyzer::calculateClosestDistance2D(const Position& target,
//                                                  const Position& p1,
//                                                  const Position& p2) {
//   Position pedal{};
//   if (std::abs(p1.x - p2.x) < 1.0e-6) {
//     pedal.x = p1.x;
//     pedal.y = target.y;
//   } else if (std::abs(p1.y - p2.y) < 1.0e-6) {
//     pedal.x = target.x;
//     pedal.y = p1.y;
//   } else {
//     double k = (p2.y - p1.y) / (p2.x - p1.x);
//     pedal.x = (k * k * p1.x + k * (target.y - p1.y) + target.x) / (k * k + 1);
//     pedal.y = k * (pedal.x - p1.x) + p1.y;
//   }
//   if (isBetweenPoints2D(pedal, p1, p2)) {
//     return calculateDistance2D(target, pedal);
//   } else {
//     return std::min(calculateDistance2D(target, p1),
//                     calculateDistance2D(target, p2));
//   }
// }

// bool StatusAnalyzer::isBetweenPoints2D(const Position& target,
//                                        const Position& p1, const Position& p2) {
//   if (std::abs(p1.x - p2.x) < 1.0e-6) {
//     return (target.y > p1.y && target.y < p2.y)
//            || (target.y < p1.y && target.y > p2.y);
//   } else {
//     return (target.x > p1.x && target.x < p2.x)
//            || (target.x < p1.x && target.x > p2.x);
//   }
// }

bool StatusAnalyzer::isCone(
  const maf_perception_interface::ObjectTypeInfo& type_info) {
  bool condition1 = false;
  bool condition2 = false;
  for (const auto& p : type_info.type_properties) {
    if (p.value
        == maf_perception_interface::ObjectTypePropertyEnum::
             PROPERTY_OBJECT_TYPE_ENUM) {
            condition1 = true;  
    }
    if (p.value
        == maf_perception_interface::ObjectTypePropertyEnum::
             PROPERTY_TRAFFIC_BARRIER_TYPE_ENUM) {
            condition2 = true;  
    }
  }
  if(condition1&&condition2&&(type_info.traffic_barrier_type.value == maf_perception_interface::TrafficBarrierTypeEnum::TRAFFIC_BARRIER_TYPE_CONE)){
    return true;
  }
  return false;
}

bool StatusAnalyzer::toCenterLaneSL(const Vec2d &point , double *s, double *l) {
  if (center_lane_segments_.empty()) {
    return false;
  }
  double min_dist = std::numeric_limits<double>::infinity();
  int seg_num = center_lane_segments_.size();
  int min_index = 0;
  for (int i = 0; i < seg_num; ++i) {
    const double distance = center_lane_segments_[i].DistanceSquareTo(point);
    if (distance < min_dist) {
      min_index = i;
      min_dist = distance;
    }
  }
  min_dist = std::sqrt(min_dist);
  const auto &nearest_seg = center_lane_segments_[min_index];
  const auto prod = nearest_seg.ProductOntoUnit(point);
  const auto proj = nearest_seg.ProjectOntoUnit(point);
  if (min_index == 0) {
    *s = std::min(proj, nearest_seg.length());
    if (proj < 0) {
      *l = prod;
    } else {
      *l = (prod > 0.0 ? 1 : -1) * min_dist;
    }
  } else if (min_index == seg_num - 1) {
    *s = accumulated_s_[min_index] + std::max(0.0, proj);
    if (proj > 0) {
      *l = prod;
    } else {
      *l = (prod > 0.0 ? 1 : -1) * min_dist;
    }
  } else {
    *s = accumulated_s_[min_index] +
                    std::max(0.0, std::min(proj, nearest_seg.length()));
    *l = (prod > 0.0 ? 1 : -1) * min_dist;
  }
  return true;
}


bool StatusAnalyzer::toTrajectorySL(const Vec2d &point , double *s, double *l) {
  if (trajecoty_segments_.empty()) {
    return false;
  }
  double min_dist = std::numeric_limits<double>::infinity();
  int seg_num = trajecoty_segments_.size();
  int min_index = 0;
  for (int i = 0; i < seg_num; ++i) {
    const double distance = trajecoty_segments_[i].DistanceSquareTo(point);
    if (distance < min_dist) {
      min_index = i;
      min_dist = distance;
    }
  }
  min_dist = std::sqrt(min_dist);
  const auto &nearest_seg = trajecoty_segments_[min_index];
  const auto prod = nearest_seg.ProductOntoUnit(point);
  const auto proj = nearest_seg.ProjectOntoUnit(point);
  if (min_index == 0) {
    *s = std::min(proj, nearest_seg.length());
    if (proj < 0) {
      *l = prod;
    } else {
      *l = (prod > 0.0 ? 1 : -1) * min_dist;
    }
  } else if (min_index == seg_num - 1) {
    *s = traj_accumulated_s_[min_index] + std::max(0.0, proj);
    if (proj > 0) {
      *l = prod;
    } else {
      *l = (prod > 0.0 ? 1 : -1) * min_dist;
    }
  } else {
    *s =traj_accumulated_s_[min_index] +
                    std::max(0.0, std::min(proj, nearest_seg.length()));
    *l = (prod > 0.0 ? 1 : -1) * min_dist;
  }
  return true;
}


double StatusAnalyzer::ComputeKappa(
    const  std::vector<Vec2d>& xy_points) {
  std::vector<double> accumulated_s;
  std::vector<double>  kappas;

  kappas.clear();
  accumulated_s.clear();
 
  if (xy_points.size() < 2) {
    return 0;
  }

  Vec2d cur_pos;
  cur_pos.set_x(cur_pos_.x);
  cur_pos.set_y(cur_pos_.y);
  double s = 0;
  double l = 0;
  if(!toCenterLaneSL(cur_pos,&s,&l)){
    MFF_LOG_DEBUG("CE_kappas: SL ERROR");
    return 0;
  }




  std::vector<double> y_over_s_first_derivatives;
  std::vector<double> x_over_s_first_derivatives;
  std::vector<double> y_over_s_second_derivatives;
  std::vector<double> x_over_s_second_derivatives;
  
  std::size_t points_size = xy_points.size();

  // Get linear interpolated s for dkappa calculation
  double distance = 0.0;
  accumulated_s.push_back(distance);
  double fx = xy_points[0].x();
  double fy = xy_points[0].y();
  double nx = 0.0;
  double ny = 0.0;
  double start_index = 0;
  double end_index = 0;
  for (std::size_t i = 1; i < points_size; ++i) {
    nx = xy_points[i].x();
    ny = xy_points[i].y();
    double end_segment_s =
        std::sqrt((fx - nx) * (fx - nx) + (fy - ny) * (fy - ny));
    accumulated_s.push_back(end_segment_s + distance);
    if(start_index ==0 && end_segment_s + distance > s) start_index = i;
    if(end_index == 0 && end_segment_s + distance > s +50) end_index =i;
    distance += end_segment_s;
    fx = nx;
    fy = ny;
  }

  MFF_LOG_DEBUG("%s, start_index is (%f)", __FUNCTION__,start_index);
  MFF_LOG_DEBUG("%s, end_index is (%f)", __FUNCTION__,end_index);

  if(end_index == 0|| start_index == end_index|| start_index > end_index){
    MFF_LOG_DEBUG("CE_kappas: INDEX ERROR");
    return 0;
  }

  // Get finite difference approximated first derivative of y and x respective
  // to s for kappa calculation
  for (std::size_t i = 0; i < points_size; ++i) {
    double xds = 0.0;
    double yds = 0.0;
    if (i == 0) {
      xds = (xy_points[i + 1].x() - xy_points[i].x()) /
            (accumulated_s.at(i + 1) - accumulated_s.at(i));
      yds = (xy_points[i + 1].y() - xy_points[i].y()) /
            (accumulated_s.at(i + 1) - accumulated_s.at(i));
    } else if (i == points_size - 1) {
      xds = (xy_points[i].x() - xy_points[i - 1].x()) /
            (accumulated_s.at(i) - accumulated_s.at(i - 1));
      yds = (xy_points[i].y() - xy_points[i - 1].y()) /
            (accumulated_s.at(i) - accumulated_s.at(i - 1));
    } else {
      xds = (xy_points[i + 1].x() - xy_points[i - 1].x()) /
            (accumulated_s.at(i + 1) - accumulated_s.at(i - 1));
      yds = (xy_points[i + 1].y() - xy_points[i - 1].y()) /
            (accumulated_s.at(i + 1) - accumulated_s.at(i - 1));
    }
    x_over_s_first_derivatives.push_back(xds);
    y_over_s_first_derivatives.push_back(yds);
  }

  // Get finite difference approximated second derivative of y and x respective
  // to s for kappa calculation
  for (std::size_t i = 0; i < points_size; ++i) {
    double xdds = 0.0;
    double ydds = 0.0;
    if (i == 0) {
      xdds =
          (x_over_s_first_derivatives[i + 1] - x_over_s_first_derivatives[i]) /
          (accumulated_s.at(i + 1) - accumulated_s.at(i));
      ydds =
          (y_over_s_first_derivatives[i + 1] - y_over_s_first_derivatives[i]) /
          (accumulated_s.at(i + 1) - accumulated_s.at(i));
    } else if (i == points_size - 1) {
      xdds =
          (x_over_s_first_derivatives[i] - x_over_s_first_derivatives[i - 1]) /
          (accumulated_s.at(i) - accumulated_s.at(i - 1));
      ydds =
          (y_over_s_first_derivatives[i] - y_over_s_first_derivatives[i - 1]) /
          (accumulated_s.at(i) - accumulated_s.at(i - 1));
    } else {
      xdds = (x_over_s_first_derivatives[i + 1] -
              x_over_s_first_derivatives[i - 1]) /
             (accumulated_s.at(i + 1) - accumulated_s.at(i - 1));
      ydds = (y_over_s_first_derivatives[i + 1] -
              y_over_s_first_derivatives[i - 1]) /
             (accumulated_s.at(i + 1) - accumulated_s.at(i - 1));
    }
    x_over_s_second_derivatives.push_back(xdds);
    y_over_s_second_derivatives.push_back(ydds);
  }

  for (std::size_t i = 0; i < points_size; ++i) {
    double xds = x_over_s_first_derivatives[i];
    double yds = y_over_s_first_derivatives[i];
    double xdds = x_over_s_second_derivatives[i];
    double ydds = y_over_s_second_derivatives[i];
    double kappa =
        (xds * ydds - yds * xdds) /
        (std::sqrt(xds * xds + yds * yds) * (xds * xds + yds * yds) + 1e-6);
    kappas.push_back(kappa);
  }
  double avg_kappas = 0;
  if(kappas.size() <1 ){
    return 0;
  }
  for(int i = start_index;i < end_index;i++){
    avg_kappas += std::fabs( kappas[i]);
  } 
  avg_kappas = avg_kappas/(end_index - start_index + 1);
  return avg_kappas;
}

}  // namespace ce
}  // namespace ep33l
}  // namespace mff
