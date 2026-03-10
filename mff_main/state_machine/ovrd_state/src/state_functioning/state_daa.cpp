#include "core_common_macro.h"
#include "mff/utils.hpp"
#include "core_utils_common.hpp"
#include "generated_registry.h"
#include "ovrd_state/state_daa.h"

namespace mff {
namespace ep33l {
namespace main {


std::unordered_map<uint32_t, uint8_t> gaze_roi_mapping {
    {1, 0x1}, {2, 0x2}, {3, 0x3}, {4, 0x4}, {5, 0x5}, {6, 0x6},
    {7, 0x7}, {8, 0x8}, {9, 0x9}, {10, 0xA}, {11, 0xB}, {12, 0xC},
    {13, 0xD}, {14, 0xE}, {15, 0xF}, {16, 0x10}, {17, 0x11}, {18, 0x12},
    {19, 0x13},
};

CmResult OvrdStateRegionDrowse::CondOff2On() { return CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionDrowse::CondOn2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionDrowse::CondOn2Failure() { return CM(IsFailureDMS)(); }
CmResult OvrdStateRegionDrowse::CondFailure2On() { return !CM(IsFailureDMS)(); }
CmResult OvrdStateRegionDrowse::CondFailure2Off() { return !CM(IsOnHighVoltage)(); }

void OvrdStateRegionDAA::Init() {
    MFF_MCORE::StateRegionDAA::Init();
    actor_cond_add(1, "DAARoutineTask",SMCOND_TRUE, BUILD_ACTION(OvrdStateRegionDAA::RoutineTask()));   
}
void OvrdStateRegionDAA::RoutineTask() {
    MFF_LOG_DEBUG("Enter OvrdStateRegionDAA RoutineTask!DMS开关等级: %d.", MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet);
    if(0x5 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet ||
        0x4 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet ) {
        static bool was_restric_flag = false;
        static bool func_restore_flag = false;
        //从功能受限到功能正常后，后续再报功能受限不再发送受限报警
        if(was_restric_flag && (0 == MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).func_limited_result.function_limited_type.value) ) {
            //记录从功能受限恢复到功能正常标志
            func_restore_flag = true;
        }
        //功能受限
        if (0 == MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).func_limited_result.function_limited_type.value) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSFunctionRestrictedStatus = 0x2;
            MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出功能受限报警: 功能正常.");
        } else if (1 == MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).func_limited_result.function_limited_type.value && !func_restore_flag) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSFunctionRestrictedStatus = 0x3;
            was_restric_flag = true;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出功能受限报警: 功能受限.");
        } else {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSFunctionRestrictedStatus = 0x0;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出功能受限报警: 功能不可用.");
        }
        //相机遮挡
        if(MREG_VAL_GET(camera_status).find(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV) != MREG_VAL_GET(camera_status).end()) {
            if ((MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::CAMERA_OBSTRUCTION)) {
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraObstructionStatus = 0x1;
                MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: 相机遮挡.");
            } else {
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraObstructionStatus = 0x2;
                MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: 相机未遮挡.");
            }
        }        

        //DMS算法故障
        if( (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::LOCK_LOST)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::INIT_FAIL)  ||
            (MREG_VAL_GET(camera_status)[maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV].function_status == CameraStatusType::SEDERS_LOCK)  ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_RATE_ABNORMAL) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_FREEZE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_TEARING) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_OVEREXPOSURE) ||
            (MREG_VAL_GET(camera_status).at(maf_perception_interface::CameraSourceEnum::CAMERA_SOURCE_BEV).failsafe_status == CameraFailsafeType::FRAME_UNDEREXPOSURE)
            ) {
            //DMS相机硬件故障
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x6;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: DMS图像故障/DMS 摄像头故障.");

        } else {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x1;
            MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: 未检测到DMS算法图像故障.");
        }
        /*
        if(IsValueInVector(MREG_VAL_GET(dms_nodes_status), static_cast<uint16_t>(0x1A03)) || 
            IsValueInVector(MREG_VAL_GET(dms_nodes_status), static_cast<uint16_t>(0X1A02)) || 
            IsValueInVector(MREG_VAL_GET(dms_nodes_status), static_cast<uint16_t>(0X1A01)) || 
            IsValueInVector(MREG_VAL_GET(dms_nodes_status), static_cast<uint16_t>(0x1A37)) || 
            IsValueInVector(MREG_VAL_GET(dms_nodes_status), static_cast<uint16_t>(0x1A36)) || 
            IsValueInVector(MREG_VAL_GET(camera_detail_status_map), static_cast<uint16_t>(0xEA17)) || 
            IsValueInVector(MREG_VAL_GET(camera_detail_status_map), static_cast<uint16_t>(0xEA18)) || 
            IsValueInVector(MREG_VAL_GET(camera_detail_status_map), static_cast<uint16_t>(0xEA13))) {
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x6;
                MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: DMS图像故障/DMS 摄像头故障.");
        } else {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x1;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF故障检测输出: 未检测到DMS算法图像故障.");
        }
        */

        //DMS开关反馈
        if(0x5 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus26.ReservedSubElement_u8 = 0x5;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] DMS 开关请求反馈: sensitive灵敏.");

        } else if(0x4 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus26.ReservedSubElement_u8 = 0x4;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] DMS 开关请求反馈 standard标准.");
        }

    } else {
        //报警抑制
        MFF_LOG_DEBUG("DMS Switch OFF. all function can not use .");

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraObstructionStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x0;

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 0x0;
        if(0x0 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.ReservedStatus26.ReservedSubElement_u8 = 0x6;
        }
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] DMS 开关请求反馈: 开关关闭，所有报警信号均不输出 .");



    }

    //隐私开关反馈
    if(0x1 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.CabinPrivacyModeSet) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.OutPrivacyModeStatus = 0x01;
        MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] Send to SOA Privacy Switch response: turn on(0x1). All dms warnning can not use .");

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraObstructionStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraErrorStatus = 0x0;

        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 0x0;
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 0x0;
        MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] 全域隐私开关请求反馈: 隐私开关打开，所有报警信号均不输出 .");
    } else if(0x2 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.CabinPrivacyModeSet) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).drvi_assist.OutPrivacyModeStatus = 0x02;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] 全域隐私开关请求反馈:  隐私开关关闭.");
        
    }

    //驾驶员注视区域改为常发
    SendGazeRoiZoneToSOA();
    //TODO：当前架构SOA没有眉心矩阵
    // MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DriverSightHeight = 
    //     MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_head_result.position_head_wcs;

}

void  OvrdStateRegionDAA::SendGazeRoiZoneToSOA() {
   //驾驶员注视分心区域
    auto it = gaze_roi_mapping.find(MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_gaze_roi_result.gaze_roi_zone.value);
    if (it != gaze_roi_mapping.end()) {
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DriverSightArea = it->second;
        MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员注视区域: %d.", it->second);
    }    

}

void OvrdStateRegionDrowse::RoutineTask() {
    MFF_MCORE::StateRegionDrowse::RoutineTask();
    MFF_LOG_DEBUG("OvrdStateRegionDrowse RoutineTask  drowse region.");
    if(MREG_VAL_GET(adas_status).daa.drowse_state == MFF_MCORE::AdasState::kActive) {
        if(0x5 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet) {
            MFF_LOG_DEBUG("DMSMainSwSet is sensitive.");
            if(MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 1){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 3;
                MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI疲劳报警等级: 中度疲劳.");
            } 
        }

        if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 2){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 4;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI疲劳报警等级: 重度疲劳.");
        } else if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 3) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 5;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI疲劳报警等级: 无反应驾驶员疲劳.");
        }
    }else if(MREG_VAL_GET(adas_status).daa.drowse_state == MFF_MCORE::AdasState::kPassive) {
        //drowse不可用
        MFF_LOG_DEBUG("DMS Drowse can not use .");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 0;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出HMI疲劳报警等级: 信号不可用.");
    }

    if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_drowsiness_result.drowsiness_level_type.value == 0){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.FatigueMonitorStatus = 1;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出HMI疲劳报警等级: 不疲劳.");
    }

}


void OvrdStateDrowseOn::Init() {
    MFF_MCORE::StateDrowseOn::Init();
    auto state_standby{substate_get(MFF_MCORE::NAME_STATE_DROWSESTANDBY)};
    auto state_active{substate_get(MFF_MCORE::NAME_STATE_DROWSEACTIVE)};

    trans_cond_add(state_standby, state_active, 2, "OvrdDrowseStandby2Active",
                  BUILD_CONDITION(CondStandby2Active()), nullptr);

    trans_cond_add(state_active, state_standby, 1, "DrowseActive2Standby",
                   BUILD_CONDITION(CondActive2Standby()), nullptr);
}

void OvrdStateDrowseOn::on_enter(){
    MFF_MCORE::StateDrowseOn::on_enter();
    MFF_LOG_DEBUG("Enter OvrdStateDrowse on state.");


}

CmResult OvrdStateDrowseOn::CondActive2Standby() {
    return CM(IsDrowseStandbyDMS)();
}

CmResult OvrdStateDrowseOn::CondPassive2Standby() {
    const auto& cm_lock = CFG_GET(daa.drowse.lock.cm);

    return CM_ENABLE(IsDrowseNotLocked, cm_lock)() &&
           CM_ENABLE(IsDistractionNotLocked, cm_lock)() &&
           CM(IsGearDriveApplied)() && 
           CM(IsVehicleSpeedSatisfiedDMS)() && 
           CM(IsDMSSwitchOn)() && 
           !CM(IsCabinPrivacySwitchOn)();
}

CmResult OvrdStateDrowseOn::CondStandby2Passive() {
    const auto& cm_lock = CFG_GET(daa.drowse.lock.cm);

    return !CM_ENABLE(IsDrowseNotLocked, cm_lock)() ||
           !CM_ENABLE(IsDistractionNotLocked, cm_lock)() || 
           !CM(IsGearDriveApplied)() || 
           !CM(IsVehicleSpeedSatisfiedDMS)() || 
           !CM(IsDMSSwitchOn)() ||
           CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateDrowseOn::CondStandby2Active() {

    return CM(IsDrowseActiveDMS)();
}



CmResult OvrdStateDrowseOn::CondActive2Passive() {
    const auto& cm_lock = CFG_GET(daa.drowse.lock.cm);

    return !CM_ENABLE(IsDistractionNotLocked, cm_lock)() || 
            !CM(IsGearDriveApplied)() || 
            !CM(IsVehicleSpeedSatisfiedDMS)() || 
            !CM(IsDMSSwitchOn)() || 
            CM(IsCabinPrivacySwitchOn)();

}


CmResult OvrdStateRegionDistraction::CondOff2On() { return CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionDistraction::CondOn2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionDistraction::CondOn2Failure() { return CM(IsFailureDMS)(); }
CmResult OvrdStateRegionDistraction::CondFailure2On() { return !CM(IsFailureDMS)(); }
CmResult OvrdStateRegionDistraction::CondFailure2Off() { return !CM(IsOnHighVoltage)(); }


void OvrdStateRegionDistraction::RoutineTask() {
    MFF_MCORE::StateRegionDistraction::RoutineTask();
    MFF_LOG_DEBUG("OvrdStateRegionDistraction RoutineTask distraction region.");

    if(MREG_VAL_GET(adas_status).daa.distraction_state == MFF_MCORE::AdasState::kActive) {
        if(0x5 == MREG_VAL_GET(MFF_RTE_SOAInput_Internal)->personalization_data_service.DMSMainSwSet) {
            MFF_LOG_DEBUG("DMSMainSwSet is sensitive.");
            if(MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 1){
                MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 4;
                MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI分心报警等级: 短时分心报警.");
            } 
        }
        if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 2){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 3;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI分心报警等级: 长时分心报警.");

        } else if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 3) {
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 5;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出HMI分心报警等级: 无反应驾驶员分心报警.");
        }
    }else if(MREG_VAL_GET(adas_status).daa.distraction_state == MFF_MCORE::AdasState::kPassive) {
        //distraction不可用
        MFF_LOG_DEBUG("DMS Distraction can not use.");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 0;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出HMI分心报警等级: 信号不可用.");

    }

    if (MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value == 0){
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 2;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出HMI分心报警等级: 未视线分心报警.");

    }


}

void OvrdStateDistractionOn::Init() {
    MFF_MCORE::StateDistractionOn::Init();
    auto state_standby{substate_get(MFF_MCORE::NAME_STATE_DISTRACTIONSTANDBY)};
    auto state_active{substate_get(MFF_MCORE::NAME_STATE_DISTRACTIONACTIVE)};

    trans_cond_add(state_active, state_standby, 1, "DistractionActive2Standby",
                   BUILD_CONDITION(CondActive2Standby()), nullptr);

    trans_cond_add(state_standby, state_active, 2, "DistractionStandbyToActive",
                  BUILD_CONDITION(CondStandby2Active()), nullptr);
}

void OvrdStateDistractionOn::on_enter(){
    MFF_MCORE::StateDistractionOn::on_enter();
    MFF_LOG_DEBUG("Enter OvrdStateDistractionOn on state.");
    // // 
    // MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.SightDistractionMonitorStatus = 
    //                 MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value;
    // MFF_LOG_INFO("Enter Distraction On state.SightDistractionMonitorStatus: %d ",
    //                 MREG_VALMEM_GET(perception_vision_dms,dms_frame_result).dms_distraction_result.distraction_level_type.value);
}


CmResult OvrdStateDistractionOn::CondActive2Standby() {
    return CM(IsDistractStandbyDMS)();
}

CmResult OvrdStateDistractionOn::CondPassive2Standby() {
    const auto& cm_lock = CFG_GET(daa.distraction.lock.cm);

    return CM_ENABLE(IsDistractionNotLocked, cm_lock)() &&
           CM_ENABLE(IsDrowseNotLocked, cm_lock)() && 
           CM(IsGearDriveApplied)() && CM(IsVehicleSpeedSatisfiedDMS)() && 
           CM(IsDirectionLghtOffDMS)() && CM(IsDMSSwitchOn)() &&
           CM(IsSteeringAngleWithinDMS)() && 
           !CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateDistractionOn::CondStandby2Passive() {
    const auto& cm_lock = CFG_GET(daa.distraction.lock.cm);

    return !CM_ENABLE(IsDistractionNotLocked, cm_lock)() ||
           !CM_ENABLE(IsDrowseNotLocked, cm_lock)() || 
           !CM(IsGearDriveApplied)() || !CM(IsVehicleSpeedSatisfiedDMS)() || 
           !CM(IsDirectionLghtOffDMS)() || !CM(IsDMSSwitchOn)() || 
           !CM(IsSteeringAngleWithinDMS)() || 
           CM(IsCabinPrivacySwitchOn)();

}


CmResult OvrdStateDistractionOn::CondStandby2Active() {

    return CM(IsDistractActiveDMS)();
}

CmResult OvrdStateDistractionOn::CondActive2Passive() {
    const auto& cm_lock = CFG_GET(daa.distraction.lock.cm);

    return !CM_ENABLE(IsDrowseNotLocked, cm_lock)() || 
           !CM(IsGearDriveApplied)() || !CM(IsVehicleSpeedSatisfiedDMS)() || 
           !CM(IsDirectionLghtOffDMS)() || !CM(IsDMSSwitchOn)() || 
           !CM(IsSteeringAngleWithinDMS)() || 
           CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateRegionAbnAction::CondOff2On() { return CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionAbnAction::CondOn2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionAbnAction::CondFailure2Off() { return !CM(IsOnHighVoltage)(); }



void OvrdStateRegionAbnAction::RoutineTask() {
    MFF_MCORE::StateRegionAbnAction::RoutineTask();
    MFF_LOG_DEBUG("OvrdStateRegionAbnAction RoutineTask abnormalaction region.");

    if(MREG_VAL_GET(adas_status).daa.abnaction_state == MFF_MCORE:: AdasState::kActive) {
        if(MREG_VAL_GET(abnormal_action_type) == 0){
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 1;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员异常动作报警等级: 无动作.");
        } else if((MREG_VAL_GET(abnormal_action_type) & (1 << 4)) != 0 && (MREG_VAL_GET(abnormal_action_type) & (1 << 5)) != 0) {
            //打电话+抽烟，上报打电话
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 2;   
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员异常动作报警等级: 打电话(打电话&抽烟).");
        } else if ((MREG_VAL_GET(abnormal_action_type) & (1 << 5)) != 0) {
            //抽烟
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 3;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员异常动作报警等级: 抽烟.");
        } else if ((MREG_VAL_GET(abnormal_action_type) & (1 << 4)) != 0) {
            //打电话
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 2;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员异常动作报警等级: 打电话.");
        }
    }else if(MREG_VAL_GET(adas_status).daa.abnaction_state == MFF_MCORE:: AdasState::kPassive) {
        //distraction不可用
        MFF_LOG_DEBUG("DMS AbnormalAction can not use.");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = 0;
        MFF_LOG_DEBUG("[MFF_RTE_SOAOutput_Internal] MFF输出驾驶员异常动作报警等级: 信号不可用.");
    }

}

void OvrdStateAbnActionOn::Init() {
    MFF_MCORE::StateAbnActionOn::Init();
    auto state_standby{substate_get(MFF_MCORE::NAME_STATE_ABNACTIONSTANDBY)};
    auto state_active{substate_get(MFF_MCORE::NAME_STATE_ABNACTIONACTIVE)};

    trans_cond_add(state_active, state_standby, 1, "AbnActionActive2Standby",
                   BUILD_CONDITION(CondActive2Standby()), nullptr);
    trans_cond_add(state_standby, state_active, 2, "OvrdAbnActionStandby2Active",
                  BUILD_CONDITION(CondStandby2Active()), nullptr);
}

void OvrdStateAbnActionOn::on_enter(){
    MFF_MCORE::StateAbnActionOn::on_enter();
    
    // MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSAbnormalActionDetectionStatus = MREG_VAL_GET(abnormal_action_type);
    MFF_LOG_DEBUG("Enter OvrdStateAbnActionOn state. ");
}

CmResult OvrdStateAbnActionOn::CondActive2Standby() {
    return CM(IsAbnormalStandbyDMS)();
}

CmResult OvrdStateAbnActionOn::CondPassive2Standby() {
    const auto& cm_lock = CFG_GET(daa.abnaction.lock.cm);

    return CM_ENABLE(IsAbnActionNotLocked, cm_lock)()  &&
           CM_ENABLE(IsDistractionNotLocked, cm_lock)() &&
           CM_ENABLE(IsDrowseNotLocked, cm_lock)() && 
           CM(IsGearDriveApplied)() && 
           CM(IsVehicleSpeedSatisfiedDMS)() && 
           CM(IsDMSSwitchOn)() &&
           !CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateAbnActionOn::CondStandby2Passive() {
    const auto& cm_lock = CFG_GET(daa.abnaction.lock.cm);

    return !CM_ENABLE(IsDistractionNotLocked, cm_lock)() ||
           !CM_ENABLE(IsDrowseNotLocked, cm_lock)() ||
           !CM_ENABLE(IsAbnActionNotLocked, cm_lock)() ||
           !CM(IsGearDriveApplied)() || 
           !CM(IsVehicleSpeedSatisfiedDMS)() || 
           !CM(IsDMSSwitchOn)() || 
           CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateAbnActionOn::CondStandby2Active() {

    return CM(IsAbnormalActiveDMS)();
}

CmResult OvrdStateAbnActionOn::CondActive2Passive() {
    const auto& cm_lock = CFG_GET(daa.abnaction.lock.cm);

    return !CM_ENABLE(IsDrowseNotLocked, cm_lock)() ||
           !CM_ENABLE(IsDistractionNotLocked, cm_lock)() ||
           !CM(IsGearDriveApplied)() || 
           !CM(IsVehicleSpeedSatisfiedDMS)() || 
           !CM(IsDMSSwitchOn)() || 
           CM(IsCabinPrivacySwitchOn)();

}

CmResult OvrdStateRegionEyeLimit::CondOff2On() { return CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionEyeLimit::CondOn2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionEyeLimit::CondFailure2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionEyeLimit::CondFailure2On() { return !CM(IsFailureDMS)(); }
CmResult OvrdStateRegionEyeLimit::CondOn2Failure() { return CM(IsFailureDMS)(); }

void OvrdStateRegionEyeLimit::RoutineTask() {
    MFF_MCORE::StateRegionEyeLimit::RoutineTask();
    MFF_LOG_DEBUG("Enter OvrdStateRegionEyeLimit RoutineTask!");
    
    static bool once_eyelimit_flag = false;
    if(!CM(IsGearDriveApplied)()) {
        once_eyelimit_flag = false;
    }
    if(MREG_VAL_GET(adas_status).daa.eyelimit_state == MFF_MCORE:: AdasState::kActive) {
        //一个D档运行周期只报警一次
        if(!once_eyelimit_flag && MREG_VAL_GET(adas_status).daa.eyelimit_hmi_level_type_raw == 1){
            once_eyelimit_flag = true;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSFunctionRestrictedStatus = 0x2;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] 驾驶员眼部可见性差.");
        }

    }
}



CmResult OvrdStateEyeLimitOn::CondStandby2Active() {

    return MREG_VAL_GET(adas_status).daa.eyelimit_hmi_level_type_raw == 1;
    MFF_LOG_INFO("[test]双眼可见性eyelimit_level_type: %d.", MREG_VAL_GET(adas_status).daa.eyelimit_level_type);
}

CmResult OvrdStateEyeLimitOn::CondPassive2Standby() {
    const auto& cm_standby = CFG_GET(daa.eyelimit.standby.cm);
    const auto& cm_lock = CFG_GET(daa.eyelimit.lock.cm);

    return CM_ENABLE(IsEyeLimitSpeedValid, cm_standby)() &&
           CM_ENABLE(IsEyeLimitNotLocked, cm_lock)() && CM_ENABLE(IsCamOcluNotLocked, cm_lock)() &&
           CM(IsGearDriveApplied)() && 
           CM(IsDMSSwitchOn)() &&
           !CM(IsCabinPrivacySwitchOn)();
}

CmResult OvrdStateEyeLimitOn::CondStandby2Passive() {
    const auto& cm_passive = CFG_GET(daa.eyelimit.passive.cm);
    const auto& cm_lock = CFG_GET(daa.eyelimit.lock.cm);

    return CM_ENABLE(IsEyeLimitSpeedInValid, cm_passive)() ||
           !CM_ENABLE(IsEyeLimitNotLocked, cm_lock)() ||
           !CM_ENABLE(IsCamOcluNotLocked, cm_lock)() || 
           !CM(IsGearDriveApplied)() || 
           !CM(IsDMSSwitchOn)() ||
           CM(IsCabinPrivacySwitchOn)();
}



CmResult OvrdStateRegionCamOclu::CondOff2On() { return CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionCamOclu::CondOn2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionCamOclu::CondFailure2Off() { return !CM(IsOnHighVoltage)(); }
CmResult OvrdStateRegionCamOclu::CondFailure2On() { return !CM(IsFailureCamOclu)(); }
CmResult OvrdStateRegionCamOclu::CondOn2Failure() { return CM(IsFailureCamOclu)(); }


void OvrdStateRegionCamOclu::RoutineTask() {
    MFF_MCORE::StateRegionCamOclu::RoutineTask();
    MFF_LOG_DEBUG("Enter OvrdStateRegionCamOclu RoutineTask!");
    
    static bool once_camoclu_flag = false;
    if(!CM(IsGearDriveApplied)()) {
        once_camoclu_flag = false;
    }
    if(MREG_VAL_GET(adas_status).daa.camoclu_state == MFF_MCORE:: AdasState::kActive) {
        //一个D档运行周期只报警一次相机遮挡
        if(!once_camoclu_flag && MREG_VAL_GET(adas_status).daa.camoclu_hmi_level_type_raw == 1){
            once_camoclu_flag = true;
            MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).driver_intellisense_service.DMSCameraObstructionStatus = 0x1;
            MFF_LOG_INFO("[MFF_RTE_SOAOutput_Internal] 检测到DMS相机遮挡.");
        }

    }
}

CmResult OvrdStateCamOcluOn::CondStandby2Active() {

    return MREG_VAL_GET(adas_status).daa.camoclu_hmi_level_type_raw == 1;
    MFF_LOG_INFO("[test]DMS相机遮挡.");
}

CmResult OvrdStateCamOcluOn::CondPassive2Standby() {

    const auto& cm_standby = CFG_GET(daa.camoclu.standby.cm);
    const auto& cm_lock = CFG_GET(daa.camoclu.lock.cm);

    return CM_ENABLE(IsCamOcluSpeedValid, cm_standby)() &&
           CM_ENABLE(IsCamOcluNotLocked, cm_lock)() &&
           CM(IsGearDriveApplied)() && 
           CM(IsDMSSwitchOn)() &&
           !CM(IsCabinPrivacySwitchOn)();
}

CmResult OvrdStateCamOcluOn::CondStandby2Passive() {

    const auto& cm_passive = CFG_GET(daa.camoclu.passive.cm);
    const auto& cm_lock = CFG_GET(daa.camoclu.lock.cm);

    return CM_ENABLE(IsCamOcluSpeedInValid, cm_passive)() ||
           !CM_ENABLE(IsCamOcluNotLocked, cm_lock)() || 
           !CM(IsGearDriveApplied)() || 
           !CM(IsDMSSwitchOn)() ||
           CM(IsCabinPrivacySwitchOn)();
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff
