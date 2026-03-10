#pragma once

#include "core_mff_state.h"

#include <fstream>

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateAftersalesAC : public MFF_MCORE::MFFState {
   public:
    static StateAftersalesAC& instance();

    void on_enter() override;
    void on_exit() override;

    virtual ~StateAftersalesAC() = default;

    void RespondTo6A01();
    void RespondTo6A04();

   private:
    // don't allow building new objects except itself
    StateAftersalesAC(const std::string& name);

    void PreCheck();
    void StartCalibration();
    void RespondTo6A02();
    void RespondTo6A02ForIMU();
    void RespondTo6A02ForCamera();

    // lidar 
    void LidarStartCalib();
    void RequestLidarResult();


    uint32_t camera_id_;
    std::atomic<bool> lidar_ok_to_continue_;
    std::atomic<bool> ok_to_continue_;
    std::atomic<bool> process_finished_;
    std::atomic<bool> ace_started_ok_;
    // file for recording persistent logs
    std::fstream persistent_log_;
    MSignal<> pre_check_;
    MSignal<> start_ace_;
    
    MSignal<> lidar_start_calib;
    MSignal<> request_lidar_result_;



    // ace for lidar


    bool ok_to_set_cfdi_ = false;
    bool is_imu_calibration_ = false;
    bool is_camera_calibration_ = false;

    void RequestACELidarMode();
    void RequestACELidarcalibrationResult();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
