#pragma once

#include "core_mff_state.h"

#include <fstream>

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StatePLAC : public MFF_MCORE::MFFState {
   public:
    static StatePLAC& instance();

    void on_enter() override;
    void on_exit() override;

    virtual ~StatePLAC() = default;

    void RespondTo5A01();

   private:
    // don't allow building new objects except itself
    StatePLAC(const std::string& name);

    // declare condition here ...
    // for those which needs to be reused, register it with SMCOND_SET so others can get it
    std::atomic<bool> ok_to_continue_;

    // file for recording persistent logs
    std::fstream persistent_log_;

    MSignal<> pre_check_;
    void PreCheck();
    void StartLidarCalibration();
    void RequestLidarResult();
    MSignal<> start_plac_;
    std::atomic<bool> process_finished_;
    std::atomic<bool> plac_process_ok_;
    //NEW FOR LIDAR
    MSignal<> start_lidar_plac_;
    MSignal<> request_lidar_result_;
    std::atomic<bool> lidar_ok_to_continue_;

    bool ok_to_set_cfdi_ = false;
    void StartCalibration();

    // declare action here ...
    void RespondTo5A02();
    void RespondTo5A03();
    void RespondTo5A04();
    void RespondTo6A03();

    void RequestLidarMode(uint8_t lidar_id);
    void RequestLidarcalibrationResult(uint8_t lidar_id);
    
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
