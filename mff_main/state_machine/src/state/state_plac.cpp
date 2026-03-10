#include "core_mlog_macro.h"
#include "utils_common.h"
#include "state/state_plac.h"
#include <algorithm>  // std::fill
#include "utils/core_common_api.h"

#include <chrono>
#include <thread>
#include <unistd.h>

namespace mff {
namespace ep33l {
namespace main {

StatePLAC::StatePLAC(const std::string& name)
    : MFFState(name), ok_to_continue_(true), process_finished_(false), plac_process_ok_(true) {
    actor_evt_add(100, "5A02Request", BUILD_CONDITION(ok_to_continue_.load()),
                 BUILD_ACTION(RespondTo5A02();));
    actor_evt_add(100, "5A03Request", BUILD_CONDITION(ok_to_continue_.load()),
                 BUILD_ACTION(MFF_LOG_INFO("5A03Request ACTION start!!!"); RespondTo5A03();));
    actor_evt_add(100, "5A04Request", BUILD_CONDITION(ok_to_continue_.load()),
                 BUILD_ACTION(MFF_LOG_INFO("5A04Request ACTION start!!!");
                              printf("5A04Request ACTION start!!!\n"); RespondTo5A04();));
    // lidar
    actor_evt_add(100, "6A03Request", SMCOND_TRUE,
                 BUILD_ACTION(MFF_LOG_INFO("stateplac 6A03Request is trigger!!!");
                              std::cout << "stateplac 6A03Request is trigger!!!" << std::endl;
                              RespondTo6A03();));
    pre_check_.connect(this, &StatePLAC::PreCheck, EventLoop::Policy::async);
    start_plac_.connect(this, &StatePLAC::StartCalibration, EventLoop::Policy::async);
    // lidar
    start_lidar_plac_.connect(this, &StatePLAC::StartLidarCalibration, EventLoop::Policy::async);
    request_lidar_result_.connect(this, &StatePLAC::RequestLidarResult, EventLoop::Policy::async);
}

void StatePLAC::on_enter() {
    MREG_VAL_SET(current_state, this);
    // set 'not calibrated' error for camera and IMU
    // set DID
    SetDIDIMUStatus(0x07);
    SetDIDB030CameraStatus(UINT8_MAX, 0x0f);
    // set DM & DC by setting status
    MREG_VAL_SET(imu_status, 0x07);
    SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::NOT_CALIBRATED);

    // lidar: set DTC DID
    auto& dm_msg = MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal);
    auto& did_msg_lidar = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
    SetDIDLidarStatus(did_msg_lidar.Lida_EOL_calibration_status_0xb007, UINT8_MAX, 0x02);
    std::fill(std::begin(dm_msg.lidar_status), std::end(dm_msg.lidar_status), 0x02);

    if (persistent_log_.is_open()) {
        MFF_LOG_INFO("PLAC: persistent log file handler was opened before.");
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void StatePLAC::on_exit() {
    if (persistent_log_.is_open()) {
        persistent_log_.flush();
        persistent_log_.close();
        persistent_log_.clear();
        persistent_log_.sync();
    }
}

void StatePLAC::RespondTo5A01() {
    ok_to_set_cfdi_ = true;
    const auto& request = MREG_VAL_GET(MFF_RTE_5A01Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    // reset the process flag so that to support repeatedly calibration
    ok_to_continue_ = true;
    TMAS::msf_hmi::Routine_Enter_Factory_EOL_mode_0x5A01_Response response{};
    response.Factory_EOL_mode_request_feedback = request->Enter_Factory_EOL_mode;
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.Routine_status = 0x00;
    response.RetVal = 0;
    response.First_Group_Camera_working_status = 0xFF;
    response.Second_Group_Camera_working_status = 0x07;

    auto& log_file = CFG_GET(calib.persistent_log);
    bool in_calib_mode = (MREG_VAL_GET(current_state) == &StatePLAC::instance());
    if (!persistent_log_.is_open() && !log_file.empty()) {
        MFF_LOG_INFO("Write persistent log to file(%s).", log_file.data());
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("Persistent log file opened OK.");
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag before Camera PLAC("
                            << (in_calib_mode ? "entered" : "not entered")
                            << "): " << ReadCalibrationFlag() << "." << std::endl;
            // though std::endl will flush the cache, but still we call the flush to assure result
            persistent_log_.flush();
            persistent_log_.sync();
        } else {
            MFF_LOG_INFO("Persistent log file opened not OK.");
        }
    }

    if (!in_calib_mode) {
        if (request->Routine_Control_Type == 1) {
            // for routine 1, rewrite the CALIB_STATUS
            RewriteCalibrationResult(CalibrationStatus::PLAC);

            if (GetCalibrationStatus() != CalibrationStatus::PLAC) {
                MFF_LOG_ERROR("Failed to set the CALIB_STATUS to PLAC!");
                response.Routine_status = 0xFF;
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
    // if system is in correct calibration status, do nothing => directly response

    MFF_LOG_INFO("%s responded with status(%d).", __FUNCTION__, response.Routine_status);
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 5A01("
                        << int(request->Routine_Control_Type)
                        << "), and responded: " << int(response.Routine_status) << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
    Send5A01Response(response);
}

void StatePLAC::RespondTo5A02() {
    const auto& request = MREG_VAL_GET(MFF_RTE_5A02Request_Internal);
    MFF_LOG_INFO("PLAC: %s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    TMAS::msf_hmi::Routine_Write_Calibration_station_info_0x5A02_Response response{};
    response.Write_Calibration_station_info_feedback = request->Write_Calibration_station_info;
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0x00;
    response.Routine_status = 0x00;

    if(request->Routine_Control_Type == 1){
        MREG_VAL_GET(camera_plac_site) = request->Write_Calibration_station_info;
    }

    MFF_LOG_INFO("PLAC: %s responded with status(%d).", __FUNCTION__, response.Routine_status);
    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 5A02("
                        << int(request->Routine_Control_Type) << ")" << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
    Send5A02Response(response);
}

bool IsLightOn() {
    const auto now = MREG_VAL_GET(current_timestamp_ns);
    MFF_LOG_INFO(
        "PLAC - check light status: dip: %d, main: %d, now: %lu, left: %lu, right: %lu, revs: "
        "%d.",
        uint8_t(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn),
        uint8_t(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn), now,
        MREG_VAL_GET(last_left_lamp_lit_on_timestamp), MREG_VAL_GET(last_right_lamp_lit_on_timestamp),
        uint8_t(MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RevsLghtOn));
    return (MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DipdBeamLghtOn ||
            MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->MainBeamLghtOn ||
            MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RevsLghtOn ||
            now - MREG_VAL_GET(last_left_lamp_lit_on_timestamp) < 600000000 ||
            now - MREG_VAL_GET(last_right_lamp_lit_on_timestamp) < 600000000);
}


void StatePLAC::RespondTo5A03() {
    const auto& request = MREG_VAL_GET(MFF_RTE_5A03Request_Internal);
    MFF_LOG_INFO("%s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    if (request->Routine_Control_Type == 1) {
        TMAS::msf_hmi::Routine_Check_Factoory_calibration_environment_0x5A03_Response response{};
        response.Check_Factoory_calibration_environment_feedback =
            request->Check_Factoory_calibration_environment;
        response.Routine_Control_Type = request->Routine_Control_Type;
        response.RetVal = 0x00;
        response.Routine_status = 0x00;
        response.First_Group_Camera_working_status = 0xFF;
        response.Second_Group_Camera_working_status = 0x07;

        MFF_LOG_INFO("PLAC: %s responded with status(%d).", __FUNCTION__, response.Routine_status);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 5A03("
                            << int(request->Routine_Control_Type) << ")" << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        }
        Send5A03Response(response);
    } else if (request->Routine_Control_Type == 3) {
        MFF_LOG_INFO("request routine type is %d", request->Routine_Control_Type);
        MFF_LOG_INFO("precheck emit start!");
        // handle the routine 3 in asyn thread as some check may take time
        pre_check_.emit();
        MFF_LOG_INFO("precheck emit end!");
    }
}

void StatePLAC::RespondTo5A04() {
    const auto& request = MREG_VAL_GET(MFF_RTE_5A04Request_Internal);
    MFF_LOG_INFO("PLAC: %s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    printf("PLAC: 5a04 handle!!!000000000000000000\n");

    printf("PLAC: 5a04 handle!!!11111111111\n");

    TMAS::msf_hmi::Routine_Start_Factory_Calibration_and_get_result_0x5A04_Response response{};
    response.Start_calibration_and_get_result_feedback = request->Start_calibration_and_get_result;
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0x00;
    // by default ongoing
    // byte 1: Camera Calibration overall Result
    response.Calibration_result = 0x01;
    // byte 2: IMU Calibration Result
    response.First_Group_camera_result = 0x07;
    // byte 3: First group camera result
    response.Second_Group_camera_result = 0xFF;
    // byte 4: Second group camera result
    response.First_Group_angle_range = 0x07;
    // byte 5: Production log status
    response.Second_Group_angle_range = 0x00;
    printf("PLAC: 5a04 handle!!!22222222222\n");

    if (request->Routine_Control_Type == 1) {
        printf("PLAC: 5a04 handle!!!33333333333333333\n");

        // clear the response for easy repeatedly testing
        MREG_VAL_GET(MAF_PLACCameraResult) =
            std::make_shared<maf_calib_interface::PlacCamCalibResults>();
        response.Calibration_result = 0x00;
        start_plac_.emit();
    } else if (request->Routine_Control_Type == 3 && process_finished_.load()) {
        if (!plac_process_ok_.load()) {
            // PLAC failed to complete calibration
            response.Calibration_result = 0x02;
            // set DM & DC (DID is not set because no matching error code)
            SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::CALIBRATION_FAILED);
            MREG_VAL_SET(imu_status, 0x05);
        } else {
            response.Calibration_result = 0x00;
            // handle camera calibration result

            const auto& camera_result = MREG_VAL_GET(MAF_PLACCameraResult)->calib_info;
            SetDIDB350CameraDiff(camera_result);

            MFF_FOR_START (const auto& info : camera_result) {
                if (kFirstCameraGroupMap.count(info.camera_name.value) == 1) {
                    if (info.error_code.value != 0x00) {
                        // first group:any camera calibration failed
                        response.Second_Group_camera_result &=
                            ~(kFirstCameraGroupMap.at(info.camera_name.value).first);
                    }
                } else if (kSecondCameraGroupMap.count(info.camera_name.value) == 1) {
                    if (info.error_code.value != 0x00) {
                        // second group : any camera calibration failed
                        response.First_Group_angle_range &=
                            ~(kSecondCameraGroupMap.at(info.camera_name.value).first);
                    }
                }
                // set DID
                SetDIDB030CameraStatus(info.camera_name.value, info.error_code.value);
                // set DM & DC
                SetCameraCalibStatus(
                    uint32_t(1 << info.camera_name.value),
                    (info.error_code.value == 0x00 ? CameraCalibStatusType::OK
                                                   : CameraCalibStatusType::CALIBRATION_FAILED));

                if (response.Calibration_result == 0x00 && info.error_code.value != 0x00)
                    response.Calibration_result = 0x02;
                MFF_FOR_END
            }

            {
                // handle IMU calibration result
                auto imu_error_code = static_cast<uint8_t>(
                    MREG_VAL_GET(MAF_PLACIMUResult)->calib_info.at(0).imu_error_code.value);
                if (imu_error_code != 0x00) {
                    response.First_Group_camera_result = (imu_error_code);
                } else {
                    response.First_Group_camera_result = 0x00;
                }
                // set DID
                SetDIDIMUStatus(imu_error_code);
                // set DM & DC
                MREG_VAL_SET(imu_status, imu_error_code);
            }

            // if calibration is successful then write result to file
            // double check if the calibration file was successfully written
            if (response.Calibration_result == 0x00 && response.First_Group_camera_result == 0x00) {
                if (!RewriteCalibrationResult(CalibrationStatus::CALIBRATED) ||
                    GetCalibrationStatus() != CalibrationStatus::CALIBRATED) {
                    response.Calibration_result = 0xFF;
                    // set DID
                    SetDIDB030CameraStatus(UINT8_MAX, 0x02);
                    SetDIDIMUStatus(0x05);
                    // set DM & DC
                    SetCameraCalibStatus(UINT32_MAX, CameraCalibStatusType::CALIBRATION_FAILED);
                    MREG_VAL_SET(imu_status, 0x05);
                }
            }
        }
        if(response.Calibration_result != 0x01) RequestCameraService(maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_STOP);
        if (ok_to_set_cfdi_) {
            if(response.Calibration_result != 0x00 && response.Calibration_result != 0x71){
                SetInfoForCFDI("PLACResult", 2);
                ok_to_set_cfdi_ = false;
            }else if(response.Calibration_result == 0x00){
                SetInfoForCFDI("PLACResult", 3);
                ok_to_set_cfdi_ = false;
            }
        }
    }

    MFF_LOG_INFO(
        "PLAC: %s responded with status: Camera Calibration overall Result: %d, "
        "IMU Calibration Result: %d, First group camera result: %d, Second group camera result: "
        "%d, "
        "Production log status: %d).",
        __FUNCTION__, response.Calibration_result, response.First_Group_camera_result,
        response.Second_Group_camera_result, response.First_Group_angle_range,
        response.Second_Group_angle_range);

    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 5A04("
                        << int(request->Routine_Control_Type)
                        << "), and responded: " << int(response.Calibration_result) << ", "
                        << int(response.First_Group_camera_result) << ", "
                        << int(response.First_Group_angle_range) << ", "
                        << int(response.Second_Group_camera_result) << ", "
                        << int(response.Second_Group_angle_range) << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
        if (request->Routine_Control_Type == 3 && response.Calibration_result != 0x71) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag after PLAC: " << ReadCalibrationFlag()
                            << "." << std::endl;
            persistent_log_.flush();
            // sync the file IO just to make sure content is written to file.
            persistent_log_.sync();
            // sleep 1s just in case OS takes time to write to disk
            // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    }
    Send5A04Response(response);
}

void StatePLAC::RespondTo6A03() {
    MFF_LOG_INFO("respone 6a03!!!\n");
    const auto& request = MREG_VAL_GET(MFF_RTE_6A03Request_Internal);
    MFF_LOG_INFO("LidarPLAC: %s handles request with routine control type(%d).", __FUNCTION__,
                 request->Routine_Control_Type);
    // 1st TODO: how to set calib_status for lidar!!!

    auto& log_file = MREG_VALMEM_GET(mff_config, calib.persistent_log);
    bool in_calib_mode = (MREG_VAL_GET(current_state) == &StatePLAC::instance());
    if (!persistent_log_.is_open() && !log_file.empty()) {
        MFF_LOG_INFO("Write persistent log to file(%s).", log_file.data());
        persistent_log_.open(log_file, std::ios::out | std::ios::app);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            MFF_LOG_INFO("Persistent log file opened OK.");
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - read calibration flag before Lidar PLAC("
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
        ok_to_set_cfdi_ = true;
        // TODO PreCheck
        //发signal5，收signal6
        start_lidar_plac_.emit();
    } else if (request->Routine_Control_Type == 3) {
        // reset DID message and DM message for lidar
        // auto& dm_msg = MREG_VAL_GET(MFF_RTE_DiagnosticStatus_Internal);
        // auto& did_msg = MREG_VAL_GET(MFF_RTE_DIDMessage_Internal);
        // // MREG_VAL_GET(MSF_LidarStatusReport) =
        // std::make_shared<msf_lidar::LidarStatusReport>();
        // // MREG_VAL_GET(MSF_LidarCalibrationResultResponse) =
        // std::make_shared<msf_lidar::LidarCalibrationResultResponse>(); const auto& lidar_status =
        // MREG_VAL_GET(MSF_LidarStatusReport)->status; const auto& lidar_result =
        // MREG_VAL_GET(MSF_LidarCalibrationResultResponse)->calib_result_res;
        if (lidar_ok_to_continue_.load()) {
            request_lidar_result_.emit();
            MFF_LOG_INFO("LidarPLAC: 6A03 Routine type 3; Continue to request lidar result");
        } else {
            MFF_LOG_ERROR("LidarPLAC: 6A03 Routine type 3; Fail to request lidar result");
        }
    }
}

void StatePLAC::StartLidarCalibration() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A03Request_Internal);
    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_EOL_0x6A03_Response response{};
    // response to 6A03 if precheck is false
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0;
    lidar_ok_to_continue_ = true;
    {
        // Pre Check for Lidar
        SM_LOCKGUARD();
        if (!CM(IsGearNeutralApplied)()) {
            MFF_LOG_ERROR("PLAC Lidar: gear status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x01;
            lidar_ok_to_continue_ = false;
        }
        if (IsLightOn() || MREG_VAL_GET(left_lamp_lit_status) ||
            MREG_VAL_GET(right_lamp_lit_status) ||
            MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->VehHzrdMdSts) {
            MFF_LOG_ERROR("PLAC Lidar: lamp status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x02;
            lidar_ok_to_continue_ = false;
        }

        if (!CM(IsDoorClosed)()) {
            MFF_LOG_ERROR("PLAC Lidar: door status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x04;
            lidar_ok_to_continue_ = false;
        }
        // 胎压检查
        if (MREG_VAL_GET(MFF_RTE_DiagnosticReport_Internal)->detailFbdRsn.TPMSSts & 0x1) {
            MFF_LOG_ERROR("PLAC Lidar: TPMS status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x08;
            lidar_ok_to_continue_ = false;
        }

        // 空气悬架检查
        if (!CM(IsAirSuspensionNormal)()) {
            MFF_LOG_ERROR("PLAC Lidar: air suspension check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x10;
            lidar_ok_to_continue_ = false;
        }

        // 左雷达状态检查 id 0 左
        if (CM(IsLidarError)(0)) {
            MFF_LOG_ERROR("PLAC Lidar: left lidar status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x20;
            lidar_ok_to_continue_ = false;
        }

        // 右雷达状态检查  id 1 右
        if (CM(IsLidarError)(1)) {
            MFF_LOG_ERROR("PLAC Lidar: right lidar status check failed.");
            response.Start_online_calibration_EOL_feedback |= 0x40;
            lidar_ok_to_continue_ = false;
        }

        const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
        const auto lidar_num = vehicle_variant_config.CE_10;
        if(0 == lidar_num){
            MFF_LOG_ERROR("PLAC Lidar: no lidar to start calib.");
            response.Start_online_calibration_EOL_feedback |= 0x80;
            lidar_ok_to_continue_ = false;

        }
    }

    if (response.Start_online_calibration_EOL_feedback) {
        Send6A03Response(response);
        MFF_LOG_INFO("LidarResp: PreCheck Error-responded with error == (%d) and Routine_Control_Type == (%d).",
                     response.Start_online_calibration_EOL_feedback, response.Routine_Control_Type);
        if(ok_to_set_cfdi_){
            SendImFilterInfo("EOLResult", 1);
            SetInfoForCFDI("EOLResult", 1);
            ok_to_set_cfdi_ = false;
        }
        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A03("
                            << int(response.Routine_Control_Type) << ") " 
                            << "Lidar " << int(request->Start_online_calibration_EOL) << " "
                            << "Check Failed : [" << int(response.Start_online_calibration_EOL_feedback) << "]"
                            << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        }
    } else {
        uint8_t lidar_id = request->Start_online_calibration_EOL;
        MFF_LOG_INFO("LidarPLAC: handles request with lidar id == (%d).", lidar_id);
        RequestLidarMode(lidar_id);
        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A03("
                            << int(response.Routine_Control_Type) << ") " 
                            << "Lidar " << int(request->Start_online_calibration_EOL) << " "
                            << "Check Succeeded : [" << int(response.Start_online_calibration_EOL_feedback) << "]"
                            << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        }
    }
}

// NEW FOR LIDAR
void StatePLAC::RequestLidarMode(uint8_t lidar_id) {
    msf_lidar::LidarModeRequest lidar_request{};
    const auto& request = MREG_VAL_GET(MFF_RTE_6A03Request_Internal);

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    // request for lidar service
    lidar_request.mode.value = msf_lidar::LidarMode::EOL_Calibration_Mode;
    lidar_request.id.value =
        lidar_num == 1 ? msf_lidar::LidarID::Middle_Left 
                      : msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right;
    MFF_LOG_INFO("LidarReq to LidarService: lidar id == (%d).", lidar_request.id.value);

    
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

    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_EOL_0x6A03_Response response{};
    // response for 6A03
    response.Routine_Control_Type = request->Routine_Control_Type;
    response.RetVal = 0;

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
            response.Start_online_calibration_EOL_feedback = 0x0;
        } else {
            MFF_LOG_INFO(
                "MFF:recieve lidar response incorrently! the request to lidar == %d,\
                    the response to lidar == %d respectively",
                lidar_request.id.value,
                MREG_VAL_GET(MSF_LidarModeResponse)->lidar_mode_resp[0].id.value);
            response.Start_online_calibration_EOL_feedback = 0x0;
        }

    } else {
        // timeout for lidar service
        MFF_LOG_INFO(
            "sorry,MFF recieve lidar mode response out of time ! response default :all lidars");
        response.Start_online_calibration_EOL_feedback = 0x0;
    }
    Send6A03Response(response);
    MFF_LOG_INFO("LidarResp: responded with lidar id == (%d) and Routine_Control_Type == (%d).",
                 response.Start_online_calibration_EOL_feedback, response.Routine_Control_Type);

    if (persistent_log_.is_open() && persistent_log_.good()) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A03("
                        << int(response.Routine_Control_Type) << ") " 
                        << "Lidar " << int(request->Start_online_calibration_EOL) << " "
                        << "Ack : " << int(step_check) << ""
                        << std::endl;
        persistent_log_.flush();
        persistent_log_.sync();
    }
}

void StatePLAC::RequestLidarResult() {
    const auto& request = MREG_VAL_GET(MFF_RTE_6A03Request_Internal);
    uint8_t lidar_id = request->Start_online_calibration_EOL;
    {
        MFF_LOG_INFO("LidarPLAC: calibration result request with lidar id == (%d).", lidar_id);
        RequestLidarcalibrationResult(lidar_id);
    }
}

void StatePLAC::RequestLidarcalibrationResult(uint8_t lidar_id) {
    // request for lidar service
    msf_lidar::LidarCalibrationResultRequest lidar_calib_request{};
    const auto& request = MREG_VAL_GET(MFF_RTE_6A03Request_Internal);

    const auto& vehicle_variant_config = MREG_VAL_GET(vehvarconfig);
    const auto lidar_num = vehicle_variant_config.CE_10;

    lidar_calib_request.type.value = msf_lidar::LidarCalibrationType::EOL_Calibration;
    MFF_LOG_INFO("%s: LidarCalibReq to LidarService: type == (%d).", __FUNCTION__,
                 lidar_calib_request.type.value);

    lidar_calib_request.id.value =
         lidar_num == 1 ? msf_lidar::LidarID::Middle_Left 
                      : msf_lidar::LidarID::Middle_Left + msf_lidar::LidarID::Middle_Right;

    MFF_LOG_INFO("%s: LidarCalibReq to LidarService: lidar id == (%d).", __FUNCTION__,
                 lidar_calib_request.id.value);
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
    TMAS::msf_hmi::Routine_Start_online_calibration_Lidar_EOL_0x6A03_Response response{};
    response.RetVal = 0;
    response.Routine_Control_Type = request->Routine_Control_Type;

    // lidar progress 
    uint8_t lidar_progress = 0;
    if (MREG_VAL_GET(MSF_LidarStatusReport)->status.size() == 2) {
        auto left_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[0].calib_progress;
        auto right_progress = MREG_VAL_GET(MSF_LidarStatusReport)->status[1].calib_progress;
        lidar_progress = (lidar_num == 1 ? left_progress : (left_progress + right_progress) / 2);
    }

    uint32_t left_lidar_result = 0, right_lidar_result = 0;
    if (step_check == true) {
        // response DSC
        //  receive lidar service response in 500ms
        MFF_LOG_INFO("STEP CHECK IS TRUE");
        printf("STEP CHECK IS TRUE\n");
        const uint8_t& lidar_cali_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                           ->calib_result_res[0]
                                           .calib_result.value;
        const uint8_t& lidar_horizont_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                               ->calib_result_res[0]
                                               .horizont_result.value;
        const uint8_t& lidar_rotation_result_left = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                               ->calib_result_res[0]
                                               .rotation_result.value;
        const uint8_t& lidar_cali_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                            ->calib_result_res[1]
                                            .calib_result.value;
        const uint8_t& lidar_horizont_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                                ->calib_result_res[1]
                                                .horizont_result.value;
        const uint8_t& lidar_rotation_result_right = MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                                                ->calib_result_res[1]
                                                .rotation_result.value;
        MFF_LOG_INFO(
            "Receive Lidar Service resp: lidar_cali_result_left == (%d) lidar_horizont_result_left == (%d) lidar_rotation_result_left ==(%d) \
                                                    lidar_cali_result_right == (%d)  lidar_horizont_result_right == (%d) lidar_rotation_result_right == (%d).",
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[0]
                .calib_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[0]
                .horizont_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[0]
                .rotation_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[1]
                .calib_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[1]
                .horizont_result.value,
            MREG_VAL_GET(MSF_LidarCalibrationResultResponse)
                ->calib_result_res[1]
                .rotation_result.value);

        MFF_LOG_INFO(
            "success response mode request for lidar  in time! now send response to lidar.");

        

        printf("success response mode request for lidar  in time! now send response to lidar.\n");
        response.Online_Calibration_result1 = lidar_cali_result_left;
        response.Online_Calibration_result2 = lidar_horizont_result_left;
        response.Online_Calibration_result3 = lidar_rotation_result_left;
        response.Online_Calibration_result4 = lidar_progress;
        response.Online_Calibration_result5 = lidar_cali_result_right;
        response.Online_Calibration_result6 = lidar_horizont_result_right;
        response.Online_Calibration_result7 = lidar_rotation_result_right;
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

        left_lidar_result = (uint32_t)lidar_cali_result_left + (uint32_t)(lidar_horizont_result_left << 8) + (uint32_t)(lidar_rotation_result_left << 16);
        right_lidar_result = (uint32_t)lidar_cali_result_right + (uint32_t)(lidar_horizont_result_right << 8) + (uint32_t)(lidar_rotation_result_right << 16);
        
        if((MREG_VAL_GET(vehvarconfig).CE_10 == 2 && (left_lidar_result == 0x1) && (right_lidar_result == 0x1)) ||
                (MREG_VAL_GET(vehvarconfig).CE_10 == 1 && (left_lidar_result == 0x1))){
            SendImFilterInfo("EOLResult", 3);
            SetInfoForCFDI("EOLResult", 3);
        }else if((MREG_VAL_GET(vehvarconfig).CE_10 == 2 && (left_lidar_result != 0x0 || right_lidar_result != 0x0)) ||
                (MREG_VAL_GET(vehvarconfig).CE_10 == 1 && (left_lidar_result != 0x0))){
            SendImFilterInfo("EOLResult", 2);
            SetInfoForCFDI("EOLResult", 2);
        }

    } else {
        // timeout for lidar service
        MFF_LOG_INFO(
            "failure response mode request for lidar  in time! now send response 0 to lidar.");
        printf("failure response mode request for lidar  in time! now send response 0 to lidar.\n");
        response.Online_Calibration_result1 = 0;
        response.Online_Calibration_result2 = 0;
        response.Online_Calibration_result3 = 0;
        response.Online_Calibration_result4 = lidar_progress;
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
    }
    // return seq;
    printf("send 6a03 response!!!\n");
    Send6A03Response(response);
    if (persistent_log_.is_open() && persistent_log_.good() && (left_lidar_result != 0x0 || right_lidar_result != 0x0)) {
        persistent_log_ << MFF_MCORE::GetCurrentDateString() << " - received 6A03("
                        << int(response.Routine_Control_Type) << ") " 
                        << "Lidar " << int(request->Start_online_calibration_EOL) << " "
                        << "Ack : " << step_check << " Result "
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

StatePLAC& StatePLAC::instance() {
    static StatePLAC instance{"StatePLAC"};
    return instance;
}


void StatePLAC::PreCheck() {
    TMAS::msf_hmi::Routine_Check_Factoory_calibration_environment_0x5A03_Response response{};
    {
        SM_LOCKGUARD();
        const auto& request = MREG_VAL_GET(MFF_RTE_5A03Request_Internal);
        response.Check_Factoory_calibration_environment_feedback =
            request->Check_Factoory_calibration_environment;
        response.Routine_Control_Type = request->Routine_Control_Type;
        response.RetVal = 0x00;
        response.Routine_status = 0x00;
        response.First_Group_Camera_working_status = 0xFF;
        response.Second_Group_Camera_working_status = 0x07;

        if (!CM(IsDoorClosed)()) {
            MFF_LOG_ERROR("PLAC: door status check failed.");
            response.Routine_status |= 0x01;
            ok_to_continue_ = false;
        } 
        if (!CM(IsGearNeutralApplied)()) {
            MFF_LOG_ERROR("PLAC: gear status check failed.");
            response.Routine_status |= 0x02;
            ok_to_continue_ = false;
        }
        if (IsLightOn()) {
            MFF_LOG_ERROR("PLAC: lamp status check failed.");
            response.Routine_status |= 0x04;
            ok_to_continue_ = false;
        }
        if (!CM(IsAirSuspensionNormal)()) {
            MFF_LOG_ERROR("PLAC: air suspension check failed.");
            response.Routine_status |= 0x08;
            ok_to_continue_ = false;
        }
        if (!CM(IsDoorClosed)() || !CM(IsGearNeutralApplied)() || IsLightOn() || !CM(IsAirSuspensionNormal)()) {
            if (ok_to_set_cfdi_) {
                SetInfoForCFDI("PLACResult", 1);
                ok_to_set_cfdi_ = false;
            }
        }
    }

    // the following 2 asyn checks take time, and they have lock inside
    if (ok_to_continue_.load()) {
        if (!CM(IsCameraReadyForCalib)()) {
            SM_LOCKGUARD();
            MFF_LOG_ERROR("PLAC: camera status check failed.");
            // response.Routine_status = 0x02;
            MFF_FOR_START (const auto& item : MREG_VAL_GET(camera_status)) {
                if (!item.second.IsReady() || !item.second.IsFailsafeReady()) {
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
            if (response.First_Group_Camera_working_status == 0xFF &&
                response.Second_Group_Camera_working_status == 0x07) {
                response.First_Group_Camera_working_status = 0x00;
                response.Second_Group_Camera_working_status = 0x00;
            }
            ok_to_continue_ = false;
            if (ok_to_set_cfdi_) {
                SetInfoForCFDI("PLACResult", 1);
                ok_to_set_cfdi_ = false;
            }
        } 
        if (!CM(CheckIMUStatus)()) {
            MFF_LOG_ERROR("PLAC: IMU status check failed.");
            response.Routine_status |= 0x10;
            ok_to_continue_ = false;
            if (ok_to_set_cfdi_) {
                SetInfoForCFDI("PLACResult", 1);
                ok_to_set_cfdi_ = false;
            }
        }
    }

    {
        SM_LOCKGUARD();

        printf("ok_to_continue is %d\n", ok_to_continue_ == true ? 1 : 0);
        MFF_LOG_INFO("ok_to_continue is %d", ok_to_continue_ == true ? 1 : 0);
        MFF_LOG_INFO(
            "PLAC: RespondTo5A03 responded with status(%d).First Group Camera working status is "
            "(%d),Second Group Camera working status is (%d)",
            response.Routine_status, response.First_Group_Camera_working_status,
            response.Second_Group_Camera_working_status);

        if (persistent_log_.is_open() && persistent_log_.good()) {
            persistent_log_ << MFF_MCORE::GetCurrentDateString()
                            << " - received 5A03(3), and responded: "
                            << int(response.Routine_status) << std::endl;
            persistent_log_.flush();
            persistent_log_.sync();
        }
        Send5A03Response(response);
        MFF_LOG_INFO("PLAC: RespondTo5A03 DONE");
    }
    MFF_LOG_INFO("PLAC: RespondTo5A03 DONE done");
}

bool CheckNodeReport(node_status::NodeType node) {
    uint32_t count = 0;
    MFF_LOG_INFO("PLAC: checknodereport is trigger !!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    // wait at most 45s for the process
    while (++count <= 1800) {
        {
            SM_LOCKGUARD();
            //camera service 在线标定时10s间隔发送node status，连续二次标定时避免由于cache秒回，使用完重置node status
            //plac以20hz发送node status，同样使用完重置node status
            if (MREG_VAL_GET(all_nodes_report).find(node) != MREG_VAL_GET(all_nodes_report).end()) {
                const auto& current_status = MREG_VAL_GET(all_nodes_report).at(node).status;
                if (current_status == node_status::Status::COMPLETE_SUCCEEDED) {
                    MFF_LOG_INFO("PLAC: %s %d executed succeeded.", __FUNCTION__,
                                 static_cast<uint16_t>(node));
                    MREG_VAL_GET(all_nodes_report).at(node).status = node_status::Status::RUNNING;
                    MFF_LOG_INFO("PLAC: Reset %d as RUNNING.", static_cast<uint16_t>(node));
                    return true;
                } else if (current_status == node_status::Status::COMPLETE_FAILED) {
                    // if it is PLAC, even failed then return true to parse the calibration result
                    MFF_LOG_ERROR("PLAC: %s %d executed failed.", __FUNCTION__,
                                  static_cast<uint16_t>(node));
                    MREG_VAL_GET(all_nodes_report).at(node).status = node_status::Status::RUNNING;
                    MFF_LOG_INFO("PLAC: Reset %d as RUNNING.", static_cast<uint16_t>(node));
                    return ((node == node_status::NodeType::MODULE_PLAC) ? true : false);
                }
                MFF_LOG_INFO("PLAC: %s status is %d.", __FUNCTION__, static_cast<uint16_t>(current_status));
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

void StatePLAC::StartCalibration() {
    process_finished_ = false;
    plac_process_ok_ = true;
    const static uint64_t timeout_ms = CFG_GET(max_response_wait_time_ms);
    uint32_t cmd_id{0};

    printf("PLAC: 5a04 handle!!!44444444444444\n");

    {
        SM_LOCKGUARD();
        cmd_id = RequestCameraService(
            maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_START);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("PLAC: image generate request executed failed.");
        plac_process_ok_ = false;
        process_finished_ = true;
        return;
    }
    printf("PLAC: 5a04 handle!!!5555555555555\n");

    if (CheckNodeReport(node_status::NodeType::MODULE_CAMERA_SERVICE)) {
        MFF_LOG_INFO("PLAC: image generated successfully!");
        SM_LOCKGUARD();
        RequestCameraService(maf_system_manager::SystemCmdTypeEnum::CAMERA_PLAC_IMAGE_GENERATE_STOP);
    } else {
        MFF_LOG_ERROR("PLAC: image generated failed!");
        plac_process_ok_ = false;
        process_finished_ = true;
        return;
    }
    printf("PLAC: 5a04 handle!!!666666666666666666\n");

    {
        SM_LOCKGUARD();
        cmd_id = RequestPLAC(true);
    }
    if (cmd_id == 0 || !CM(IsCommandExecutedOK)(cmd_id, timeout_ms)) {
        MFF_LOG_ERROR("PLAC: calibration request executed failed.");
        plac_process_ok_ = false;
        process_finished_ = true;
        return;
    }
    printf("PLAC: 5a04 handle!!!77777777777777777\n");

    if (CheckNodeReport(node_status::NodeType::MODULE_PLAC)) {
        MFF_LOG_INFO("PLAC: calibration processed successfully!");
        SM_LOCKGUARD();
        RequestPLAC(false);
    } else {
        MFF_LOG_ERROR("PLAC: calibration processed failed!");
        plac_process_ok_ = false;
        process_finished_ = true;
        return;
    }
    printf("PLAC: 5a04 handle!!!8888888888888888888\n");

    bool is_orin_N = (0x40 == (MREG_VAL_GET(vehvarconfig).CE_12 & 0x40));
    bool step_check = false;
    uint32_t count = 0;
    while (++count <= 100) {
        {
            SM_LOCKGUARD();
            const auto& camera_result = MREG_VAL_GET(MAF_PLACCameraResult);
            const auto& imu_result = MREG_VAL_GET(MAF_PLACIMUResult);
            if (NOW_NS - camera_result->header.stamp < 45000000000 &&
                NOW_NS - imu_result->header.stamp < 45000000000 &&
                ((!is_orin_N && camera_result->calib_info.size() >= 11) || (is_orin_N && camera_result->calib_info.size() >= 9)) && 
                imu_result->calib_info.size() >= 1) {
                step_check = true;
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (!step_check) {
        plac_process_ok_ = false;
        process_finished_ = true;
        MFF_LOG_ERROR("PLAC: Couldn't receive valid calibration results in time.");
    } else {
        plac_process_ok_ = true;
        process_finished_ = true;
        MFF_LOG_INFO("PLAC: calibration results were well received!");
    }
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff