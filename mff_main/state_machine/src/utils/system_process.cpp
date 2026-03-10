/*****************************************************
 *  此部分用于解耦系统级的一些功能
 *
 * **************************************************/
#include "core_mlog_macro.h"
#include "const_define.h"
#include "utils_common.h"
#include "utils/core_common_api.h"
#include "utils/core_system_process.h"
#include "utils/ovrd_body_report_widget.h"
#include "common_macro.h"
#include "utils/ovrd_chassis_report_widget.h"

namespace mff {
namespace ep33l {
namespace main {

int SystemInit()
{
    int iRet = MFF_MCORE::SystemInit();
    if (iRet != 0) {
        return iRet;
    }    
    GetMFFCommitID();
    GetVehicleParam(CFG_GET(vehicle_param_file));
    GetWheelParam(CFG_GET(wheel_param_file));
    GetMFFMonitor(CFG_GET(mff_monitor));
    GetPowerDownResettableConfig(CFG_GET(pilot.power_down_file.file_path));
    if(MREG_VALMEM_GET(lpnp_data, default_enter_lpnp)){
        GetLPNPReferencePoint(MREG_VALMEM_GET(mff_config, pilot.lpnp_refercence_point_config_file));
        MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start) = true;
        MFF_LOG_INFO("%s,set ignore_user_selected_id_when_cold_start = %d",__FUNCTION__,MREG_VALMEM_GET(lpnp_report, ignore_user_selected_id_when_cold_start));
    }
    GetFFFConfig(CFG_GET(fff_config_file));
    if(GetFFFConfig(CFG_GET(fff_config_file)) == false){
        CFG_GET(fff_config_file) = "/opt/m/share/fff/filter_framework.json";
        MFF_LOG_INFO("read old mff config");
        GetFFFConfig(CFG_GET(fff_config_file));
    }
    GetAreaList(CFG_GET(areaList_file));
    MFF_FOR_START (int i = 0; i< 10; i++){
        if(LoadVehicleVariantConfiguration(CFG_GET(vehicle_configure_file))){break;}   // 读取DID配置文件，一定要在最开始
        MFF_FOR_END
    }

    // get online calib shadow mode
    std::string& turn_off_shadow_mode = CFG_GET(turn_off_shadow_mode);
    MREG_VAL_SET(turn_off_shadow_mode, turn_off_shadow_mode == "TRUE");
    MFF_LOG_INFO("turn_off_shadow_mode=[%d] turn_off_shadow_mode_env_var=[%s]",
                 MREG_VAL_GET(turn_off_shadow_mode), turn_off_shadow_mode.c_str());

    // get mff info switch
    std::string& mff_info_switch_env = CFG_GET(mff_info_switch);
    MREG_VAL_SET(mff_info_switch, mff_info_switch_env != "OFF");
    MFF_LOG_INFO("mff_info_switch=[%d] mff_info_switch_env_var=[%s]", MREG_VAL_GET(mff_info_switch),
                 mff_info_switch_env.c_str());


    MREG_VAL_GET(init_save_env_status) = GetSaveEnvStatus();
    if(true){
        MREG_VAL_SET(save_env_info_response, true);
        MREG_VAL_SET(send_reset_flag, true);
        MREG_VAL_GET(enter_reset_flag_odo) = MREG_VAL_GET(pose_info).current_odometry;
    }
    MFF_LOG_INFO("init get saveEnv status is:%d, current_odometry:%f", MREG_VAL_GET(init_save_env_status), 
                        MREG_VAL_GET(pose_info).current_odometry);

    GetLidarOnlineCalibStatus();
    // GET_IMAGE_FAILSAFE_SWITCH(OVER_BRIGHTNESS, over_brightness);
    // GET_IMAGE_FAILSAFE_SWITCH(OVER_DARKNESS, over_darkness);
    // GET_IMAGE_FAILSAFE_SWITCH(FULL_BLOCKAGE, full_blockage);
    // GET_IMAGE_FAILSAFE_SWITCH(DIRTY_BLOCKAGE, dirty_blockage);
    // GET_IMAGE_FAILSAFE_SWITCH(OUT_OF_CALIBRATION, out_of_calibration);
    // GET_IMAGE_FAILSAFE_SWITCH(HEAVY_BLUR, heavy_blur);
    // GET_IMAGE_FAILSAFE_SWITCH(OTHERS, others);
    // GET_IMAGE_FAILSAFE_SWITCH(DAZZLE_LIGHT, dazzle_light);
    // register action in global registry which will be excuted when MREG_EXEC() triggered
    InitRegistry();
    InitDebounceManager();
    auto calib_status = GetCalibrationStatus();
    // check if system is calibrated or not at startup
    MREG_VAL_GET(current_calib_status) = (uint8_t)calib_status;
    if (calib_status == CalibrationStatus::CALIBRATED) {
        MFF_MCORE::TriggerEvent(MFF_MCORE::EVT_EnterSystemNormal);
        MREG_VAL_SET(init_timestamp_us, NOW_US);
    } else if (calib_status == CalibrationStatus::PLAC) {
        MFF_MCORE::TriggerEvent(MFF_MCORE::EVT_EnterSystemPLAC);
    } else if (calib_status == CalibrationStatus::AFTERSALES_AC) {
        MFF_MCORE::TriggerEvent(MFF_MCORE::EVT_EnterSystemAftersalesAC);
    }
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts = 1;

    MREG_VAL_GET(body_report_widget) = std::make_shared<OvrdBodyReportWidget>();
    // register overrided chassis report widget
    MREG_VAL_SET(chassis_report_widget, std::make_shared<OvrdChassisReportWidget>());

    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status5.ReservedSubElement_u8 = 1;

    return 0;
}

int SystemRunOnce()
{
    // mtime::MStructTime datetime = MTIME()->timestamp().date();
    CheckNodesHealth();
    CheckSystemClockJittering();
    //  update all signal debounce trigger result
    //  UpdateDebounceTrigger();   core 里已经有了
    //  run the state machine from root
    int ret = MFF_MCORE::SystemRunOnce();
    if (ret != 0) {
        MFF_LOG_INFO("SystemRunOnce ret = %d", ret);
    }
    MonitorCameraService();
    DebounceManagerUpdate();
    if (CM(IsCurrentInAPAStandby)() || !CM(IsCurrentInAPAState)()) {
        if (!CM(IsInSilentParking)() && CM(IsLpnpParkingModeNone)()) {
            MREG_VAL_GET(suggested_parking_slot_id) = 0;  // reset suggested_parking_slot_id
        }
    }

    if (MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPS_010ms_Group00_Reserve03 == 2 ){
        MFF_LOG_INFO("eps_human_machine open!!!!");
        MREG_VAL_SET(eps_human_machine_close_timestamp_ms, NOW_MS);   
    }
    else{
        MREG_VAL_SET(eps_human_machine_open_timestamp_ms, NOW_MS);
    }
    MFF_LOG_DEBUG("EPS_010ms_Group00_Reserve03 is %d, eps_human_machine_close_timestamp_ms is:%f,"
                   " eps_human_machine_open_timestamp_ms:%f ",
                 MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->EPS_010ms_Group00_Reserve03, MREG_VAL_GET(eps_human_machine_close_timestamp_ms), 
                 MREG_VAL_GET(eps_human_machine_open_timestamp_ms));

    auto& ignore_odd_close_type_list = MREG_VALMEM_GET(mff_config, pilot.odd.ignore_odd_close_type_list);
    auto iter_201 = std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), 201);
    if(iter_201 != ignore_odd_close_type_list.end() && !CM(IsUNPSwitchOn)()){
        // Map包含201，UNP开关关闭，需要删除201
        ignore_odd_close_type_list.erase(iter_201);
    }else if(iter_201 == ignore_odd_close_type_list.end() && CM(IsUNPSwitchOn)()){
        // Map不包含201，UNP开关开启，需要增加201
        ignore_odd_close_type_list.push_back(201);
    }

    auto iter_202 = std::find(ignore_odd_close_type_list.begin(), ignore_odd_close_type_list.end(), 202);
    if(iter_202 != ignore_odd_close_type_list.end() && !CM(IsHNPSwitchOn)()){
        // Map包含202，HNP开关关闭，需要删除202
        ignore_odd_close_type_list.erase(iter_202);
    }else if(iter_202 == ignore_odd_close_type_list.end() && CM(IsHNPSwitchOn)()){
        // Map不包含202，HNP开关开启，需要增加202
        ignore_odd_close_type_list.push_back(202);
    }
    
    MFF_LOG_DEBUG("ignore_odd_close_type_list IS %s", concatenateContainerToString(ignore_odd_close_type_list).c_str());


    return 0;
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
