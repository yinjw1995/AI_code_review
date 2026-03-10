#include "core_mlog_macro.h"
#include "utils_common.h"
#include "state/state_aftersales_ac.h"
#include "utils/core_common_api.h"
#include "utils/common_api.h"

#include <unistd.h>

namespace mff {
namespace ep33l {
namespace main {

StateAftersalesAC::StateAftersalesAC(const std::string& name)
    : MFFState(name),
      camera_id_(0),
      ok_to_continue_(true),
      process_finished_(false),
      ace_started_ok_(true) {
    // 6A01 process is mounted under parent state
    actor_evt_add(100, "6A02Request", BUILD_CONDITION(ok_to_continue_.load()),
                 BUILD_ACTION(RespondTo6A02();));

    pre_check_.connect(this, &StateAftersalesAC::PreCheck, EventLoop::Policy::async);
    start_ace_.connect(this, &StateAftersalesAC::StartCalibration, EventLoop::Policy::async);

    lidar_start_calib.connect(this, &StateAftersalesAC::LidarStartCalib, EventLoop::Policy::async);
    request_lidar_result_.connect(this, &StateAftersalesAC::RequestLidarResult,
                                  EventLoop::Policy::async);
}

void StateAftersalesAC::on_enter() {
    MREG_VAL_SET(current_state, this);
    
    // set DM & DC by setting status
    SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);

    if (persistent_log_.is_open()) {
        MFF_LOG_INFO("AftersalesAC: persistent log file handler was opened before.");
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void StateAftersalesAC::on_exit() {
    if (persistent_log_.is_open()) {
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void StateAftersalesAC::RespondTo6A02(){
    if (!is_imu_calibration_ && !is_camera_calibration_ &&
        MREG_VAL_GET(MFF_RTE_6A02Request_Internal)->Routine_Control_Type == 0x01) {
        if (MREG_VAL_GET(MFF_RTE_6A02Request_Internal)->Start_online_calibration_and_get_result == 0x01 &&
            MREG_VAL_GET(MFF_RTE_6A02Request_Internal)->First_Group_Configure_camera_options == 0x00 &&
            MREG_VAL_GET(MFF_RTE_6A02Request_Internal)->Second_Group_Configure_camera_options == 0x00) {
            is_imu_calibration_ = true;
        } else {
            is_camera_calibration_ = true;
        }
    }

    if (is_imu_calibration_) {
        RespondTo6A02ForIMU();
    } else {
        RespondTo6A02ForCamera();
    }
}

void StateAftersalesAC::RespondTo6A01() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A01Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    // reset the process flag so that to support repeatedly calibration
    ok_to_continue_ = true;

    auto& log_file = CFG_GET(calib.persistent_log);
    bool in_calib_mode = (MREG_VAL_GET(current_state) == &StateAftersalesAC::instance());
    if (!persistent_log_.is_open() && !log_file.empty()) {
        MFF_LOG_INFO("Write persistent log to file(%s).", log_file.data());
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("Persistent log file opened OK.");
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag before AftersalesAC("
                            << (in_calib_mode ? "entered" : "not entered")
                            << "): " << ReadCalibrationFlag() << "." << std::endl;
            // though std::endl will flush the cache, but still we call the flush to assure result
            persistent_log_.flush();
            persistent_log_.sync();
        } else {
            MFF_LOG_INFO("Persistent log file opened not OK.");
        }
    }

    if (in_calib_mode && request->Routine_Control_Type == 3) {
        ok_to_set_cfdi_ = true;
        // in calibration mode, handle response for routine 3 in async mode
        pre_check_.emit();
    } else {
        TMAS::msf_hmi::Routine_Enter_Online_EOL_mode_0x6A01_Response response{};
        response.Enter_Online_EOL_mode_feedback = request->Enter_Online_EOL_mode;
        response.Routine_status = 0x00;
        response.RetVal = 0x00;
        response.Routine_Control_Type = request->Routine_Control_Type;
        response.First_Group_Camera_working_status = 0xFF;
        response.Second_Group_Camera_working_status = 0x07;
        if (!in_calib_mode) {
            // system is not in correct calibration mode
            if (request->Routine_Control_Type == 1) {
                // for routine 1, rewrite the CALIB_STATUS
                RewriteCalibrationResult(CalibrationStatus::AFTERSALES_AC);
                if (GetCalibrationStatus() != CalibrationStatus::AFTERSALES_AC) {
                    MFF_LOG_ERROR("Failed to set the CALIB_STATUS to aftersale AC!");
                    response.Routine_status = 0x02;
                    ok_to_continue_ = false;
                }else {
                    if (persistent_log_.is_open() && persistent_log_.good()) {
                        persistent_log_ << MFF_MCORE::GetCurrentDateString()
                                        << " - change calibration flag to "
                                        << ReadCalibrationFlag() << "." << std::endl;
                        // though std::endl will flush the cache, but still we call the flush to assure result
                        persistent_log_.flush();
                        persistent_log_.sync();
                    }
                }
            } else {
                // for routine 3 return 0x02 by default in non-calibratoin mode
                // 0x02 => entering online calibration mode abort
                response.Routine_status = 0x02;
            }
        }
        // if not in calib mode or routine_type !=1 directly response
        MFF_LOG_INFO("%s responded with status(%d).", __FUNCTION__, response.Routine_status);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A01("
                            << int(request->Routine_Control_Type)
                            << "), and responded: " << int(response.Routine_status) << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        }
        Send6A01Response(response);
    }
}

void StateAftersalesAC::RespondTo6A02ForIMU() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A02Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response response{};
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.Start_online_calibration_and_get_result_feedback =
        request->Start_online_calibration_and_get_result;
    // set default value for the response
    response.RetVal = 0;
    response.Online_Calibration_result = 0x01;
    response.Calibration_progress = 0;
    response.First_Group_camera_angle_result = 0x00;
    response.Second_Group_camera_angle_result = 0x00;
    if (request->Routine_Control_Type == 1) {
        // clear the response for easy repeatedly testing
        MREG_VAL_GET(MAF_AfterSalesACResult) = std::make_shared<maf_calib_interface::AceResults>();
        response.Online_Calibration_result = 0x00;
        start_ace_.emit();
    } else if ((request->Routine_Control_Type == 3) && process_finished_.load()) {
        const auto& result = MREG_VAL_GET(MAF_AfterSalesACResult);
        const auto& report = result->imu_calib_report;
        if (!ace_started_ok_.load()) {
            // ACE failed to enter calibration mode
            response.Online_Calibration_result = 0x03;
        } else {
            if (result->error_code.value == maf_calib_interface::AceTotalErrorCodeEnum::ACE_OK) {
                if (report.available) {
                    if (report.post_processing_progress < 99.99) {
                        response.Calibration_progress = uint8_t(report.post_processing_progress);
                        response.Online_Calibration_result = 0x01;
                    } else {
                        if (RewriteCalibrationResult(CalibrationStatus::CALIBRATED) &&
                            GetCalibrationStatus() == CalibrationStatus::CALIBRATED){
                            response.Online_Calibration_result = 0x00;
                            response.Calibration_progress = 100;
                        } else {
                            // 0x40: OUTPUT_FAILED
                            response.Online_Calibration_result = 0x40;
                        }
                    }
                }
            } else if (result->error_code.value != maf_calib_interface::AceTotalErrorCodeEnum::IMU_CALIB_FAILED) {
                if (report.available) {
                    // calibration is still ongoing and reported progress
                    response.Calibration_progress = uint8_t(report.post_processing_progress);
                    response.Online_Calibration_result = result->error_code.value;      
                }
            } else {
                // calibration failed... by default assign a default 0xFF
                response.Online_Calibration_result = 0xFF;
                if (result->error_code.value == 0) {
                    response.Online_Calibration_result = 0x03;
                } else if (report.error_code.value >= 1000 && report.error_code.value <= 1004) {
                    // 0x50 - 0x54
                    response.Online_Calibration_result = report.error_code.value - 920;
                } else if (report.error_code.value >= 2016 && report.error_code.value <= 2020) {
                    // 0x60 - 0x64
                    response.Online_Calibration_result = report.error_code.value - 1920;
                } else if (report.error_code.value >= 3000 && report.error_code.value <= 3017) {
                    // 0x70 - 0x81
                    response.Online_Calibration_result = report.error_code.value - 2888;
                } else if (report.error_code.value >= 4000 && report.error_code.value <= 4008) {
                    // 0x90 - 0x98
                    response.Online_Calibration_result = report.error_code.value - 3856;
                } else if (report.error_code.value >= 5000 && report.error_code.value <= 5009) {
                    // 0xa0 - 0xa9
                    response.Online_Calibration_result = report.error_code.value - 4840;
                } 
            }
        }

        if (ok_to_set_cfdi_) {
            if(response.Online_Calibration_result != 0x00 && response.Online_Calibration_result != 0x01){
                MREG_VAL_SET(aftersales_ac_error_code, response.Online_Calibration_result);
                SetInfoForCFDI("AftersalesCalibResult", 4);
                ok_to_set_cfdi_ = false;
            }else if(response.Online_Calibration_result == 0x00){
                SetInfoForCFDI("AftersalesCalibResult", 5);
                ok_to_set_cfdi_ = false;
            }
        }
    }

    MFF_LOG_INFO(
        "%s process finished: total error code:%d, imu calib error code:%d, progress-get:%f, "
        "progress-send:%d, result-send:%d", __FUNCTION__,
        (int)MREG_VAL_GET(MAF_AfterSalesACResult)->error_code.value,
        (int)MREG_VAL_GET(MAF_AfterSalesACResult)->imu_calib_report.error_code.value,
        MREG_VAL_GET(MAF_AfterSalesACResult)->imu_calib_report.post_processing_progress,
        (int)response.Calibration_progress, (int)response.Online_Calibration_result);

    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A02 for IMU calib("
                        << int(request->Routine_Control_Type) 
                        << "), and responded: " << int(response.Online_Calibration_result) << ", "
                        << int(response.Calibration_progress) << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
    Send6A02Response(response);
}

void StateAftersalesAC::RespondTo6A02ForCamera() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A02Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    TMAS::msf_hmi::Routine_Start_online_calibration_and_get_result_0x6A02_Response response{};
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.Start_online_calibration_and_get_result_feedback =
        request->Start_online_calibration_and_get_result;
    // set default value for the response
    response.RetVal = 0;
    response.Online_Calibration_result = 0x01;
    response.Calibration_progress = 0;
    response.First_Group_camera_angle_result = 0xFF;
    response.Second_Group_camera_angle_result = 0x07;
    if (request->Routine_Control_Type == 1) {
        // clear the response for easy repeatedly testing
        MREG_VAL_GET(MAF_AfterSalesACResult) = std::make_shared<maf_calib_interface::AceResults>();
        // convert the input to camera_id bit
        camera_id_ = 0;
        MFF_FOR_START (const auto& item : kFirstCameraGroupMap) {
            if (request->First_Group_Configure_camera_options & item.second.first) {
                camera_id_ |= (1 << item.first);
            }
            MFF_FOR_END
        }
        MFF_FOR_START (const auto& item : kSecondCameraGroupMap) {
            if (request->Second_Group_Configure_camera_options & item.second.first) {
                camera_id_ |= (1 << item.first);
            }
            MFF_FOR_END
        }
        MFF_LOG_INFO("%s received calibration request for camera(%d).", __FUNCTION__, camera_id_);
        SetCameraCalibStatus(camera_id_, CameraCalibStatusType::NOT_CALIBRATED);
        response.Online_Calibration_result = 0x00;
        start_ace_.emit();
    } else if (request->Routine_Control_Type == 3 && process_finished_.load()) {
        if (!ace_started_ok_.load()) {
            // ACE failed to enter calibration mode
            response.Online_Calibration_result = 0x02;
            SetCameraCalibStatus(camera_id_, CameraCalibStatusType::CALIBRATION_FAILED);
        } else {
            const auto& result = MREG_VAL_GET(MAF_AfterSalesACResult);
            const auto& report = result->camera_calib_report;
            SetDIDB350CameraDiff(report.camera_calib_data);
            if (result->error_code.value == maf_calib_interface::AceTotalErrorCodeEnum::ACE_OK) {
                if (report.available) {
                    if (report.post_processing_progress < 99.99) {
                        // calibration is still ongoing and reported progress
                        response.Calibration_progress = uint8_t(report.post_processing_progress);
                    } else {
                        // if calibration is successful then write result to file
                        // double check if the calibration file was successfully written
                        if (RewriteCalibrationResult(CalibrationStatus::CALIBRATED) &&
                            GetCalibrationStatus() == CalibrationStatus::CALIBRATED) {
                            response.Online_Calibration_result = 0x00;
                            response.Calibration_progress = 100;
                            SetCameraCalibStatus(camera_id_, CameraCalibStatusType::OK);
                        } else {
                            // 0x04: OUTPUT_FAILED
                            response.Online_Calibration_result = 0x04;
                            SetCameraCalibStatus(camera_id_,
                                                 CameraCalibStatusType::CALIBRATION_FAILED);
                        }
                    }
                } else {
                    SetCameraCalibStatus(camera_id_, CameraCalibStatusType::CALIBRATION_FAILED);
                }
            } else {
                // calibration failed... by default assign a default 0xFF
                response.Online_Calibration_result = 0xFF;
                //add reserve bit                                     thus change 45 => 51
                if (result->error_code.value >= 20 && result->error_code.value <= 51) {
                    // 0x02 - 0x19
                    response.Online_Calibration_result = result->error_code.value - 18;
                    SetCameraCalibStatus(camera_id_, CameraCalibStatusType::CALIBRATION_FAILED);
                } else if (report.error_code.value >= 1000 && report.error_code.value <= 1016) {
                    // 0x28 - 0x38
                    response.Online_Calibration_result = report.error_code.value - 960;
                    SetCameraCalibStatus(camera_id_, CameraCalibStatusType::CALIBRATION_FAILED);
                } else {
                    // for other case the error was only found for specific camera(s)
                    MFF_FOR_START (const auto& info : report.camera_calib_data) {
                        uint8_t code_offset = 0;
                        if (kFirstCameraGroupMap.count(info.camera_name.value) == 1) {
                            code_offset = kFirstCameraGroupMap.at(info.camera_name.value).second;
                        } else if (kSecondCameraGroupMap.count(info.camera_name.value) == 1) {
                            code_offset = kSecondCameraGroupMap.at(info.camera_name.value).second;
                        } else {
                            // just in case of stupid mistake
                            continue;
                        }
                        SetCameraCalibStatus(uint32_t(1 << info.camera_name.value),
                                             CameraCalibStatusType::CALIBRATION_FAILED);
                        // for each camera there are only 5 errors defined (1 not used)
                        if (info.error_code.value ==
                            maf_calib_interface::CamCalibDetailedErrorCodeEnum::
                                LARGE_DEVIATION_IN_DESIGNED_ROTATION) {
                            if (kFirstCameraGroupMap.count(info.camera_name.value) == 1) {
                                response.First_Group_camera_angle_result &=
                                    ~(kFirstCameraGroupMap.at(info.camera_name.value).first);
                            } else if (kSecondCameraGroupMap.count(info.camera_name.value) == 1) {
                                response.Second_Group_camera_angle_result &=
                                    ~(kSecondCameraGroupMap.at(info.camera_name.value).first);
                            }
                            if (response.First_Group_camera_angle_result == 0xFF &&
                                response.Second_Group_camera_angle_result == 0x07) {
                                MFF_LOG_ERROR(
                                    "ACE Reported LARGE_DEVIATION_IN_DESIGNED_ROTATION error, but "
                                    "didn't report which camera.");
                            }
                            response.Online_Calibration_result = 0x39;
                        } else if (info.error_code.value ==
                                   maf_calib_interface::CamCalibDetailedErrorCodeEnum::
                                       CAM_SET_INIT_PARAM_FAILED) {
                            // 0x50 - 0x5A
                            response.Online_Calibration_result = 0x4F + code_offset;
                            break;
                        } else if (info.error_code.value ==
                                   maf_calib_interface::CamCalibDetailedErrorCodeEnum::
                                       CAM_LOWER_FREQUENCY) {
                            // 0x5B - 0x65
                            response.Online_Calibration_result = 0x5A + code_offset;
                            break;
                        } else if (info.error_code.value ==
                                   maf_calib_interface::CamCalibDetailedErrorCodeEnum::
                                       CAM_INSUFFICIENT_TRACKING_FEATURE_SINGLE) {
                            // 0x66 - 0x70
                            response.Online_Calibration_result = 0x65 + code_offset;
                            break;
                        } else if (info.error_code.value ==
                                   maf_calib_interface::CamCalibDetailedErrorCodeEnum::
                                       CAM_INSUFFICIENT_UPDATING_FEATURE_SINGLE) {
                            // 0x71 - 0x7B
                            response.Online_Calibration_result = 0x70 + code_offset;
                            break;
                        }
                        MFF_FOR_END
                    }  // loop through all camera's report info
                }      // check calibration error code
            }          // check if routine is finished
        }              // check if ace is in processing
        
        MFF_FOR_START (const auto& item : MREG_VAL_GET(camera_status)) {
            if (!item.second.IsReady()) {
                response.Online_Calibration_result = 0x90;
                break;
            }
            MFF_FOR_END
        }

        if(response.Online_Calibration_result != 0x01) RequestCameraService(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_CALIBRATION_STOP);
        if (ok_to_set_cfdi_) {
            if(response.Online_Calibration_result != 0x00 && response.Online_Calibration_result != 0x01){
                MREG_VAL_SET(aftersales_ac_error_code, response.Online_Calibration_result);
                SetInfoForCFDI("AftersalesCalibResult", 2);
                ok_to_set_cfdi_ = false;
            }else if(response.Online_Calibration_result == 0x00){
                SetInfoForCFDI("AftersalesCalibResult", 3);
                ok_to_set_cfdi_ = false;
            }
        }
    }                  // check routine type

    MFF_LOG_INFO(
        "%s process finished, result:%d, progress:%d, first angle result:%d, second angle "
        "result:%d.",
        __FUNCTION__, response.Online_Calibration_result, response.Calibration_progress,
        response.First_Group_camera_angle_result, response.Second_Group_camera_angle_result);
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A02 for camera calib("
                        << int(request->Routine_Control_Type)
                        << "), and responded: " << int(response.Online_Calibration_result) << ", "
                        << int(response.Calibration_progress) << ", "
                        << int(response.First_Group_camera_angle_result) << ", "
                        << int(response.Second_Group_camera_angle_result) << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
        if (request->Routine_Control_Type == 3 && response.Online_Calibration_result != 0x01) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag after AftersalesAC: " << ReadCalibrationFlag()
                            << "." << std::endl;
            persistent_log_.flush();
            // sync the file IO just to make sure content is written to file.
            persistent_log_.sync();
            // sleep 1s just in case OS takes time to write to disk
            // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    }
    SetDIDB031ACEStatus(response);
    Send6A02Response(response);
}

void StateAftersalesAC::PreCheck() {
    TMAS::msf_hmi::Routine_Enter_Online_EOL_mode_0x6A01_Response response{};
    {
        SM_LOCKGUARD();
        const auto& request = MREG_VAL_GET(MFF_RTE_6A01Request_Internal);
        response.Enter_Online_EOL_mode_feedback = request->Enter_Online_EOL_mode;
        response.Routine_status = 0x00;
        response.RetVal = 0x00;
        response.Routine_Control_Type = request->Routine_Control_Type;
        response.First_Group_Camera_working_status = 0xFF;
        response.Second_Group_Camera_working_status = 0x07;

        if (!CM(IsDoorClosed)()) {
            MFF_LOG_ERROR("AftersalesAC: door status check failed.");
            response.Routine_status = 0x04;
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
        } else if (!CM(IsGearDriveApplied)() && !CM(IsGearNeutralApplied)()) {
            MFF_LOG_ERROR("AftersalesAC: gear status check failed.");
            response.Routine_status = 0x06;
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
            //AirSuspension isn't normal => 0x8
        }else if (!CM(IsAirSuspensionNormal)()){
            MFF_LOG_ERROR("AftersalesAC: AirSuspension status check failed.");
            response.Routine_status = 0x08;
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
        }else if (!CM(IsAirSuspensionCalib)()){
            MFF_LOG_ERROR("AftersalesAC: check AirSuspension status is on calib failed.");
            response.Routine_status = 0x09;
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
        }else if (!CM(IsAirSuspensionSuccess)()){
            MFF_LOG_ERROR("AftersalesAC: check AirSuspension status isn't fault failed.");
            response.Routine_status = 0x0A;
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
        }
    }
    if (ok_to_continue_.load()) {
        if (!CM(IsCameraReadyForCalib)()) {
            SM_LOCKGUARD();
            MFF_LOG_ERROR("AftersalesAC: camera status check failed.");
            response.Routine_status = 0x02;
            MFF_FOR_START (const auto& item : MREG_VAL_GET(camera_status)) {
                if (!item.second.IsReady()) {
                    if (kFirstCameraGroupMap.count(item.first) == 1) {
                        response.First_Group_Camera_working_status &=
                            ~(kFirstCameraGroupMap.at(item.first).first);
                    } else if (kSecondCameraGroupMap.count(item.first) == 1) {
                        response.Second_Group_Camera_working_status &=
                            ~(kSecondCameraGroupMap.at(item.first).first);
                    }
                }
                MFF_FOR_END
            }
            // if no error reported for a specific camera then set error for all
            // for example CS init failed and no error reported for camera
            if (response.First_Group_Camera_working_status == 0xFF &&
                response.Second_Group_Camera_working_status == 0x07) {
                response.First_Group_Camera_working_status = 0x00;
                response.Second_Group_Camera_working_status = 0x00;
            }
            ok_to_continue_ = false;
            SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);
        }
    }

    if (ok_to_set_cfdi_) {
        if(response.Routine_status != 0x00){
            SetInfoForCFDI("AftersalesCalibResult", 1);
            ok_to_set_cfdi_ = false;
        }
    }

    {
        SM_LOCKGUARD();
        Send6A01Response(response);
        MFF_LOG_INFO("RespondTo6A01 responded with status(%d).", response.Routine_status);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - received 6A01(3), and responded: "
                            << int(response.Routine_status) << std::endl;
            persistent_log_.flush();
        }
    }
}

void StateAftersalesAC::StartCalibration() {
    process_finished_ = false;
    ace_started_ok_ = true;
    const static uint64_t running_mode_timeout_ms = CFG_GET(calib.ace_running_mode_wait_time_ms);
    const static uint64_t timeout_ms =  CFG_GET(max_response_wait_time_ms);
    // zero step: Request camera service start
    uint32_t cmd_id{0};
    if (!is_imu_calibration_){
        {
            SM_LOCKGUARD();
            cmd_id = RequestACECameraServiceStart(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_CALIBRATION_START);
        }
        if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, static_cast<uint64_t>(timeout_ms * 5))) {
            MFF_LOG_ERROR("Request camera sevice for ACE failed.");
            ace_started_ok_ = false;
            process_finished_ = true;
            return;
        }
    }

    // first step: wake up ACE to work, then trigger the calibration request
    {
        SM_LOCKGUARD();
        cmd_id = EnableCalibrationModule(RunningMode::ACE, ControlCmd::START);
    }
    if (cmd_id == 0 || !CM(IsACERunningModeCommandExecutedOK)(cmd_id, running_mode_timeout_ms)) {
        MFF_LOG_ERROR("Switch running mode for ACE failed.");
        ace_started_ok_ = false;
        process_finished_ = true;
        return;
    }

    // second step: send START command to ACE with camera id.
    {
        SM_LOCKGUARD();
        if (is_imu_calibration_) {
            cmd_id = RequestACE(maf_system_manager::SystemCmdTypeEnum::ACE_IMU_CALIBRATION_START);
        } else {
            cmd_id = RequestACE(maf_system_manager::SystemCmdTypeEnum::ACE_CAMERA_CALIBRATION_START, camera_id_);
        }
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("Start ACE calibration failed.");
        ace_started_ok_ = false;
        process_finished_ = true;
        return;
    }
    MFF_LOG_INFO("Start ACE calibration success.");
    ace_started_ok_ = true;
    process_finished_ = true;
}

void StateAftersalesAC::RespondTo6A04() {
    // process 6A04
    const auto& request = MREG_VAL_GET(MFF_RTE_6A04Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);

    bool in_calib_mode = (MREG_VAL_GET(current_state) == &StateAftersalesAC::instance());

    auto& log_file = MREG_VALMEM_GET(mff_config, calib.persistent_log);
    if (!persistent_log_.is_open() && !log_file.empty()) {
        MFF_LOG_INFO("Write persistent log to file(%s).", log_file.data());
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("Persistent log file opened OK.");
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag before AftersalesAC("
                            << (in_calib_mode ? "entered" : "not entered")
                            << "): " << ReadCalibrationFlag() << "." << std::endl;
            // though std::endl will flush the cache, but still we call the flush to assure result
            persistent_log_.flush();
            persistent_log_.sync();
        } else {
            MFF_LOG_INFO("Persistent log file opened not OK.");
        }
    }
    if (request->Routine_Control_Type == 1) {
        LoadVehicleVariantConfiguration(MREG_VAL_GET(mff_config).vehicle_configure_file);
        if (!in_calib_mode) {
            TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response response{};
            response.Routine_Control_Type = request->Routine_Control_Type;
            response.RetVal = 0x00;
            response.Start_online_calibration_for_sales_feedback = 0x00;

            RewriteCalibrationResult(CalibrationStatus::AFTERSALES_AC);
            if (GetCalibrationStatus() != CalibrationStatus::AFTERSALES_AC) {
                MFF_LOG_ERROR("Failed to set the CALIB_STATUS to aftersale AC!");
                response.Start_online_calibration_for_sales_feedback = 0x81;
            } else {
                MFF_LOG_INFO("Succeed to set the CALIB_STATUS to aftersale AC!");
                response.Start_online_calibration_for_sales_feedback = 0x80;
            }
            Send6A04Response(response);
            if (persistent_log_.is_open() && persistent_log_.good()) {
                persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A04("
                                << int(request->Routine_Control_Type)
                                << "), and responded: " << int(response.Start_online_calibration_for_sales_feedback) << std::endl;
                persistent_log_.flush();
                persistent_log_.sync();
            }
        } else {
            lidar_start_calib.emit();
        }
    } else if (in_calib_mode && request->Routine_Control_Type == 3) {
        if (lidar_ok_to_continue_.load()) {
            request_lidar_result_.emit();
            MFF_LOG_INFO("LidarACE: 6A04 Routine type 3; Continue to request lidar result");
        } else {
            MFF_LOG_ERROR("LidarACE: 6A04 Routine type 3; Fail to request lidar result");
        }
    }
}

void StateAftersalesAC::LidarStartCalib() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A04Request_Internal);

    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response response{};
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0x0;
    response.Start_online_calibration_for_sales_feedback = 0x0;
    lidar_ok_to_continue_ = true;
    MFF_LOG_INFO("%s, start to pre check", __FUNCTION__);
    printf("%s, start to pre check\n", __FUNCTION__);

    {
        if ((!CM(IsAirSuspensionNormal)())||(!CM(IsAirSuspensionCalib)())||(!CM(IsAirSuspensionSuccess)()))
        {
            MFF_LOG_ERROR("ACE Lidar: Air Suspension status check failed.")
            response.Start_online_calibration_for_sales_feedback |= 0x04;
            lidar_ok_to_continue_ = false;
        }
        
        // SM_LOCKGUARD();
        if (!CM(CheckIMUStatus)()) {
            MFF_LOG_ERROR("ACE Lidar: IMU status check failed.")
            response.Start_online_calibration_for_sales_feedback |= 0x08;
            lidar_ok_to_continue_ = false;
        }

        if (CM(IsLidarError)(0)) {
            MFF_LOG_ERROR("ACE Lidar: left lidar status check failed.");
            response.Start_online_calibration_for_sales_feedback |= 0x10;
            lidar_ok_to_continue_ = false;
        }

        if (CM(IsLidarError)(1)) {
            MFF_LOG_ERROR("ACE Lidar: right lidar status check failed.");
            response.Start_online_calibration_for_sales_feedback |= 0x20;
            lidar_ok_to_continue_ = false;
        }

        const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
        const auto lidar_num = vehicle_variant_config.CE_10;
        if(0 == lidar_num){
            MFF_LOG_ERROR("ACE Lidar: no lidar to start calib.");
            response.Start_online_calibration_for_sales_feedback |= 0x40;
            lidar_ok_to_continue_ = false;
        }
    }

    if (!lidar_ok_to_continue_.load()) {
        Send6A04Response(response);
        MFF_LOG_ERROR(
            "%s: PreCheck Error-responded with error == (%d) and Routine_Control_Type == "
            "(%d).",
            __FUNCTION__, response.Start_online_calibration_for_sales_feedback,
            response.Routine_Control_Type);
        SendImFilterInfo("AfterSaleResult", 1);
        SetInfoForCFDI("AfterSaleResult", 1);

    } else {
        MFF_LOG_INFO("LidarACE: %s handles mode request with lidar id == (%d).", __FUNCTION__,
                     request->Start_online_calibration_for_sales);

        RequestACELidarMode();
        MFF_LOG_INFO("ACE:RequestACELidarMode is trigger!!!");
    }
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A04("
                        << int(request->Routine_Control_Type) << ")."
                        << "ace lidar : " << int(request->Start_online_calibration_for_sales)
                        << ", and Lidar Env Check: " << int(response.Start_online_calibration_for_sales_feedback) << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
}

void StateAftersalesAC::RequestLidarResult() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A04Request_Internal);
    MFF_LOG_INFO("LidarACE: %s handles mode request with lidar id == (%d).", __FUNCTION__,
                 request->Start_online_calibration_for_sales);

    RequestACELidarcalibrationResult();
    
    MFF_LOG_INFO("ACE:RequestACELidarcalibrationResult is trigger!!!");
}

void StateAftersalesAC::RequestACELidarMode() {
    msf_lidar::LidarModeRequest lidar_request{};
    const auto& request = MREG_VAL_GET(MFF_RTE_6A04Request_Internal);
    const uint8_t lidar_id = request->Start_online_calibration_for_sales;
    MREG_VAL_GET(calib_lidar_id) = lidar_id;

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;
    const auto& lidar_scenario = vehicle_variant_config.CE_1B >> 8;
    MFF_LOG_INFO("ACE:LidarReq to LidarService: lidar_scenario == (%d).", lidar_scenario);

    lidar_request.mode.value = msf_lidar::LidarMode::AfterSale_Calibration_Mode;
    lidar_request.id.value =
        lidar_id == 0   ? (lidar_num == 1 ? msf_lidar::LidarID::Middle_Left : msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right )
        : lidar_id == 1 ? msf_lidar::LidarID::Middle_Left
        : lidar_id == 2 ? msf_lidar::LidarID::Middle_Right
                        : msf_lidar::LidarID::None;
    MFF_LOG_INFO("ACE:LidarReq to LidarService: lidar id == (%d).", lidar_request.id.value);

    lidar_request.scenario.value = lidar_scenario;
    
    MREG_PUBLISH(MSF_LidarModeRequest, lidar_request);

    bool step_check = false;
    uint32_t count = 0;
    // wait lidarservice response 500ms
    while (++count <= 10) {
        {
            SM_LOCKGUARD();
            const auto& lidar_mode_response = MREG_VAL_GET(MSF_LidarModeResponse);
            if (lidar_mode_response->lidar_mode_resp.size() > 0) {
                step_check = true;
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response response{};
    // response for 6A04
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0x0;

    if (step_check == true) {
        // auto& lidar_id_resp = MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].id.value;
        MFF_LOG_INFO("Receive Lidar Service resp: LidarID == (%d) LidarMode == (%d).",
                     MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].id.value,
                     MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].mode.value);

        // receive lidar service response in 500ms++
        if (lidar_request.id.value ==
            MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].id.value) {
            MFF_LOG_INFO("MFF:recieve lidar response correctly lidar_id = %d",
                         lidar_request.id.value);
            response.Start_online_calibration_for_sales_feedback = 0x00;
        } else {
            MFF_LOG_INFO(
                "MFF:recieve lidar response incorrently! the request to lidar == %d,\
                    the response to lidar == %d respectively",
                lidar_request.id.value,
                MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].id.value);
            response.Start_online_calibration_for_sales_feedback = 0X00;
        }

    } else {
        // timeout for lidar service
        MFF_LOG_INFO(
            "sorry,MFF recieve lidar mode response out of time ! response default :all lidars");
        response.Start_online_calibration_for_sales_feedback = 0X00;
    }
    Send6A04Response(response);
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A04("
                        << int(request->Routine_Control_Type) << ")."
                        << "ace lidar : " << int(request->Start_online_calibration_for_sales)
                        << ", Ack : " << step_check << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
    MFF_LOG_INFO(
        "LidarResp: responded with Start_online_calibration_for_sales_feedback == (%d) and "
        "Routine_Control_Type == (%d).",
        response.Start_online_calibration_for_sales_feedback, response.Routine_Control_Type);
}

void StateAftersalesAC::RequestACELidarcalibrationResult() {
    msf_lidar::LidarCalibrationResultRequest lidar_calib_request{};

    const auto& request = MREG_VAL_GET(MFF_RTE_6A04Request_Internal);
    auto& lidar_id = MREG_VAL_GET(calib_lidar_id);

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    lidar_calib_request.type.value = msf_lidar::LidarCalibrationType::AfterSale_Calibration;
    MFF_LOG_INFO("%s: LidarCalibReq to LidarService: type == (%d).", __FUNCTION__,
                 lidar_calib_request.type.value);
    lidar_calib_request.id.value =
        lidar_id == 0   ? (lidar_num == 1 ? msf_lidar::LidarID::Middle_Left : msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right)
        : lidar_id == 1 ? msf_lidar::LidarID::Middle_Left
        : lidar_id == 2 ? msf_lidar::LidarID::Middle_Right
                        : msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right;

    MFF_LOG_INFO("%s: LidarCalibReq to LidarService: lidar id == (%d).", __FUNCTION__, lidar_id);
    printf("root publish MSF_LidarCalibrationResultRequest\n");
    
    MREG_PUBLISH(MSF_LidarCalibrationResultRequest, lidar_calib_request);
    bool step_check = false;
    uint32_t count = 0;
    // wait lidarservice response 500ms
    while (++count <= 10) {
        {
            SM_LOCKGUARD();
            const auto& lidar_calib_result = MREG_VAL_GET(MSF_LidarCalibrationResultResponse);
            printf("result response size %ld\n", lidar_calib_result->calib_result_res.size());
            if (lidar_calib_result->calib_result_res.size() == 2) {
                step_check = true;
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_for_sales_0x6A04_Response response{};
    response.RetVal = 0;
    response.Routine_Control_Type = request->Routine_Control_Type;
    
    uint32_t left_lidar_result = 0, right_lidar_result = 0;

    if (step_check == true) {
        // response DSC
        //  receive lidar service response in 500ms
        MFF_LOG_INFO("STEP CHECK IS TRUE");
        printf("STEP CHECK IS TRUE\n");
        const uint8_t& lidar_cali_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                           ->calib_result_res[0]
                                           .calib_result.value;

        auto& DSC_content = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                ->calib_result_res[0]
                                .horizont_result.value;  // DSC content

        const uint8_t& lidar_rotation_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                               ->calib_result_res[0]
                                               .rotation_result.value;
        const uint8_t& lidar_cali_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                            ->calib_result_res[1]
                                            .calib_result.value;

        const uint8_t& lidar_rotation_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                                ->calib_result_res[1]
                                                .rotation_result.value;
        auto lidar_canmsg_result =
            (MREG_VAL_GET(MSF_LidarCalibrationResultResponse)->calib_result_res[0].canmsg_result +
             MREG_VAL_GET(MSF_LidarCalibrationResultResponse)->calib_result_res[1].canmsg_result) ==
                    0
                ? 0
                : 1;

        auto& lidar_progress = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                   ->calib_result_res[1]
                                   .horizont_result.value;
        MFF_LOG_INFO(
            "Receive Lidar Service resp: lidar_cali_result_left == (%d)  lidar_rotation_result_left ==(%d) \
                                                    lidar_cali_result_right == (%d) lidar_rotation_result_right == (%d) lidar_canmsg_result == (%d).",
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[0]
                .calib_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[0]
                .rotation_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[1]
                .calib_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[1]
                .rotation_result.value,
            lidar_canmsg_result);

        MFF_LOG_INFO(
            "success response mode request for lidar  in time! now send response to lidar.");

        response.Online_Calibration_result1 = lidar_cali_result_left;
        response.Online_Calibration_result2 = DSC_content;
        response.Online_Calibration_result3 = lidar_rotation_result_left;
        response.Online_Calibration_result4 = lidar_canmsg_result;
        response.Online_Calibration_result5 = lidar_cali_result_right;
        response.Online_Calibration_result6 = lidar_progress;
        response.Online_Calibration_result7 = lidar_rotation_result_right;

        left_lidar_result = (uint32_t)lidar_cali_result_left + (uint32_t)(lidar_rotation_result_left << 8);
        right_lidar_result = (uint32_t)lidar_cali_result_right + (uint32_t)(lidar_rotation_result_right << 8);

        if (lidar_id == 0 && lidar_num == 1 && (1 == left_lidar_result)) {
            RewriteCalibrationResult(CalibrationStatus::CALIBRATED);
            if (GetCalibrationStatus() != CalibrationStatus::CALIBRATED) {
                MFF_LOG_ERROR(
                    "Succeed to aftersale AC LEFT(only) , But Failed to set the CALIB_STATUS to "
                    "aftersale AC!");
                response.Online_Calibration_result1 = 0x10;
                response.Online_Calibration_result5 = 0x10;
            } else {
                MFF_LOG_INFO(
                    "Succeed to aftersale AC LEFT(only) , And Succeed to set the CALIB_STATUS "
                    "to aftersale "
                    "AC!");
            }
            SendImFilterInfo("AfterSaleResult", 3);
            SetInfoForCFDI("AfterSaleResult", 3);

        } else if (lidar_id == 0 && lidar_num != 1 && (1 == left_lidar_result && 1 == right_lidar_result)) {
            RewriteCalibrationResult(CalibrationStatus::CALIBRATED);
            if (GetCalibrationStatus() != CalibrationStatus::CALIBRATED) {
                MFF_LOG_ERROR(
                    "Succeed to aftersale AC LEFT and RIGHT, But Failed to set the CALIB_STATUS to "
                    "aftersale AC!");
                response.Online_Calibration_result1 = 0x10;
                response.Online_Calibration_result5 = 0x10;
            } else {
                MFF_LOG_INFO(
                    "Succeed to aftersale AC LEFT and RIGHT, And Succeed to set the CALIB_STATUS "
                    "to aftersale "
                    "AC!");
            }
            SendImFilterInfo("AfterSaleResult", 3);
            SetInfoForCFDI("AfterSaleResult", 3);

        }else if (lidar_id == 1 && 1 == left_lidar_result) {
            RewriteCalibrationResult(CalibrationStatus::CALIBRATED);
            if (GetCalibrationStatus() != CalibrationStatus::CALIBRATED) {
                MFF_LOG_ERROR(
                    "Succeed to aftersale AC LEFT, But Failed to set the CALIB_STATUS to aftersale "
                    "AC!");
                response.Online_Calibration_result1 = 0x10;

            } else {
                MFF_LOG_INFO(
                    "Succeed to aftersale AC LEFT, And Succeed to set the CALIB_STATUS to "
                    "aftersale "
                    "AC!");
            }
            SendImFilterInfo("AfterSaleResult", 3);
            SetInfoForCFDI("AfterSaleResult", 3);
        } else if (lidar_id == 2 && 1 == right_lidar_result) {
            RewriteCalibrationResult(CalibrationStatus::CALIBRATED);
            if (GetCalibrationStatus() != CalibrationStatus::CALIBRATED) {
                MFF_LOG_ERROR(
                    "Succeed to aftersale AC RIGHT, But Failed to set the CALIB_STATUS to "
                    "aftersale AC!");
                response.Online_Calibration_result5 = 0x10;

            } else {
                MFF_LOG_INFO(
                    "Succeed to aftersale AC RIGHT, And Succeed to set the CALIB_STATUS to "
                    "aftersale "
                    "AC!");
            }
            SendImFilterInfo("AfterSaleResult", 3);
            SetInfoForCFDI("AfterSaleResult", 3);
        } else if((left_lidar_result != 0x0 && left_lidar_result != 0x1) || (right_lidar_result != 0x0 && right_lidar_result != 0x1)) {
            MFF_LOG_ERROR("Failed to aftersale AC LEFT or RIGHT");
            SendImFilterInfo("AfterSaleResult", 2);
            SetInfoForCFDI("AfterSaleResult", 2);
        }

        MFF_LOG_INFO(
            "LidarCalibResponse to LidarService: \nonline_calibration_result1 == %d,\n\
                                                          online_calibration_result2 == %d,\n\
                                                          online_calibration_result3 == %d,\n\
                                                          online_calibration_result4 == %d,\n\
                                                          online_calibration_result5 == %d,\n\
                                                          online_calibration_result6 == %d,\n\
                                                          online_calibration_result7 == %d\n",
            response.Online_Calibration_result1, response.Online_Calibration_result2,
            response.Online_Calibration_result3, response.Online_Calibration_result4,
            response.Online_Calibration_result5, response.Online_Calibration_result6,
            response.Online_Calibration_result7);

    } else {
        // timeout for lidar service
        // response 0 to DSC 待定
        MFF_LOG_INFO(
            "failure response mode request for lidar  in time! now send response 0 to lidar.");
        response.Online_Calibration_result1 = 0;
        response.Online_Calibration_result2 = 0;
        response.Online_Calibration_result3 = 0;
        response.Online_Calibration_result4 = 0;
        response.Online_Calibration_result5 = 0;
        response.Online_Calibration_result6 = 0;
        response.Online_Calibration_result7 = 0;
        MFF_LOG_INFO(
            "LidarCalibResponse to LidarService: \nonline_calibration_result1 == %d,\n\
                                                          online_calibration_result2 == %d,\n\
                                                          online_calibration_result3 == %d,\n\
                                                          online_calibration_result4 == %d,\n\
                                                          online_calibration_result5 == %d,\n\
                                                          online_calibration_result6 == %d,\n\
                                                          online_calibration_result7 == %d\n",
            response.Online_Calibration_result1, response.Online_Calibration_result2,
            response.Online_Calibration_result3, response.Online_Calibration_result4,
            response.Online_Calibration_result5, response.Online_Calibration_result6,
            response.Online_Calibration_result7);
        SendImFilterInfo("AfterSaleResult", 2);
        SetInfoForCFDI("AfterSaleResult", 2);
    }
    // return seq;
    printf("send 6a04 response!!!\n");
    SetDIDACELidarRep(response);
    Send6A04Response(response);

    // write perssient log
    if (persistent_log_.is_open() && persistent_log_.good() && (left_lidar_result != 0x0 || right_lidar_result != 0x0)) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A04("
                        << int(request->Routine_Control_Type) << ")."
                        << "ACE lidar: " << int(request->Start_online_calibration_for_sales)
                        << ", and Lidar Result: " 
                        << int(response.Online_Calibration_result1) << ", "
                        << int(response.Online_Calibration_result2) << ", "
                        << int(response.Online_Calibration_result3) << ", "
                        << int(response.Online_Calibration_result4) << ", "
                        << int(response.Online_Calibration_result5) << ", "
                        << int(response.Online_Calibration_result6) << ", "
                        << int(response.Online_Calibration_result7) << ", "
                        << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
}


StateAftersalesAC& StateAftersalesAC::instance() {
    static StateAftersalesAC instance{"StateAftersalesAC"};
    return instance;
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff