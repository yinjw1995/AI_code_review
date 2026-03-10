#include "core_mlog_macro.h"
#include "utils_common.h"
#include "ovrd_state/state_mapping_stopping.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateMappingStopping::StateMappingStopping(const std::string& name) : MFFState(name) {
    actor_cond_add(100, "RoutineTask", SMCOND_TRUE, BUILD_ACTION(ProcessRoutineTask()));
    actor_cond_add(100, "MappingFinish", BUILD_CONDITION(IsMappingFinishOvertime()), 
                        BUILD_ACTION(ActionExitMappingStopping();));
    actor_evt_add(2, "MappingQuit",SMCOND_TRUE, 
                        BUILD_ACTION(ActionExitMappingStopping();));
    actor_evt_add(2, "ExitParking", BUILD_CONDITION(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                                                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE)), 
                        BUILD_ACTION(ActionExitMappingStopping();));
}

StateMappingStopping& StateMappingStopping::instance() {
    static StateMappingStopping instance{"StateMappingStopping"};
    return instance;
}

void StateMappingStopping::on_enter() {
    MREG_VAL_SET(current_state, this);
    MREG_VALMEM_GET(lpnp_report, sent_mapping_finsh_cmd) = false;
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
}

void StateMappingStopping::on_exit() {
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_1 = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_status15.ReservedSubElement_u32_2 = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).mem_parking.reserved_sts2 = 0;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).valet_parking.reserved_status2.clear();
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
}

bool StateMappingStopping::IsMappingFinishOvertime(){
    bool check = false;
    if(CM(IsLpnpParkingModeMapping)()){
        if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE)){

            check = (NOW_MS - MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_timestamp_ms >
                                    static_cast<uint64_t>(10.0 * SEC_TO_MS));

        }else if(MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) ==
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE)){

            check = (NOW_MS - MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_timestamp_ms >
                                    static_cast<uint64_t>(3.0 * SEC_TO_MS));
                        
        }
    }

    bool mapping_exit_parking_lot = (MREG_VALMEM_GET(lpnp_report, exit_parkinglot_during_mapping_phase) > 0);

    return (check || mapping_exit_parking_lot);
}

void StateMappingStopping::ProcessRoutineTask() {
    MREG_VAL_GET(MFF_RTE_FunctionResult_Internal).parking_info.RembParkngInPrmt = 0;

    if(CM(IsLpnpParkingModeMapping)()){
        if(CM(IsLPNPMappingCompleteSuccessed)() && (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) !=
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE))){
            MREG_VALMEM_SET(
                        lpnp_report, lpnp_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE));
            MREG_VALMEM_SET(
                        apa_report, ai_parking_state,
                        static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE));
        }else{
            if(CM(IsOtherFunctionActiveInMapping)()){
                MFF_LOG_INFO("MAPPING_OtherFunction is still active.");
            }else{
                MREG_VALMEM_SET(
                            lpnp_report, lpnp_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE));
                MREG_VALMEM_SET(
                            apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE));
                    //隐含问题：MAF验图过程较长的情况下，在61状态下进stop,会提前发出建图失败文言。
                    MappingBuildFailureWarning(); 
            }                
        }
    }
    if((MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) !=
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_60_MAP_BUILDING_FAILURE)) &&
       (MREG_VALMEM_GET(lpnp_report, lpnp_parking_state) !=
                    static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_59_MAP_BUILDING_COMPLETE))){
        MREG_VALMEM_GET(lpnp_report, lpnp_time_counter).mapping_finish_timestamp_ms = NOW_MS;
    }
}

void StateMappingStopping::ActionExitMappingStopping() {
    MREG_VALMEM_GET(lpnp_report, is_mapping_can_exit) = true;
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_mode, LPNP_ParkingMode::NONE);
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(
                apa_report, ai_parking_state,
                static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_0_OFF));
    MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                    static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MREG_VALMEM_SET(
                lpnp_report, lpnp_parking_warning,
                    static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_0_NO_DISPLAY));
    MFF_LOG_INFO("Trigger exitmapping stopping.");
    TriggerEvent("ExitMappingStopping");
}


void StateMappingStopping::MappingBuildFailureWarning(){
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
    
    if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingCompleteFailed ||
        MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingCheckOvertime){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_69_INTELLIGENT_MAP_BUILDING_FAILED));
        MFF_LOG_INFO("Mappingstopping,warning:0x69, LPNPMappingCompleteFailed or MappingCheckOvertime.");
    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::NotUnderGround){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_5_INTELLIGENT_CALLING_CAR_COMPLETED)); 
        MFF_LOG_INFO("Mappingstopping,warning:0x5, NotUnderGround.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingLearningDistanceTooShort){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_6B_THE_LEARNING_PATH_HAS_REACHED_150_METERS)); 
        MFF_LOG_INFO("Mappingstopping,warning:0x6B, MappingLearningDistanceTooShort.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::FourDoorOpen){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_19_DOORS_OR_HOOD_OR_TRUNKLID_IS_OPEN_AUTO_PARKING_CANCEL));
        MFF_LOG_INFO("Mappingstopping,warning:0x19, doors or hood or trunklid is open auto parking cancel.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::TrunkOpen){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_2F_VEHICLE_SPEED_HIGH));  
        MFF_LOG_INFO("Mappingstopping,warning:0x2F, vehicle speed high,trunk is open.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::BonnetOpen){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_30_STEERING_WHEEL_INTERVENE_AUTO_PARKING_PAUSED));   
        MFF_LOG_INFO("Mappingstopping,warning:0x30, Steering Wheel Intervene Auto Parking Paused."); 
    
    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::DriverAbsentLongTime){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_31_PRESS_TO_START_PARKING_OR_GET_OFF_TO_SELECTAPPOR_KEY_TO_CONTINUE_PARKING_IN)); 
        MFF_LOG_INFO("Mappingstopping,warning:0x31,Press To Start Parking Or Get Off To Select APP Or Key To Continue Parking In.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::DriverAbsent){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_36_WAIT_APP_UPGRADE_COMPLETED)); 
        MFF_LOG_INFO("Mappingstopping,warning:0x36,Wait App Upgrade Completed.");
    
    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingTooLongBackUp){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
            static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_2B_AUTOMATIC_REVERSING_TO_SEARCH_FOR_PARKING_SPACE_TO_BE_UPGRADED));  
        MFF_LOG_INFO("Mappingstopping,warning:0x2B, MappingTooLongBackUp."); 
    
    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingRepeatedRouteTooLong){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_5F_POSITION_INITIALIZATION_FAILED)); 
        MFF_LOG_INFO("Mappingstopping,warning:0x5F, MappingRepeatedRouteTooLong.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingOverSpeed){
        MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_6A_SPEED_IS_TOO_HIGH_THE_INTELLIGENT_DRIVING_FUNCTION_EXITS));
        MFF_LOG_INFO("Mappingstopping,warning:0x6A, MappingOverSpeed.");

    }else if(MREG_VALMEM_GET(lpnp_report, mapfail) == MappingBuildingFailReason::MappingSlopeOverLimit){
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_56_PLEASE_PUT_INTO_GEARPAND_GET_DOWN));
        MFF_LOG_INFO("Mappingstopping,warning:0x56,MappingSlopeOverLimit.");

    }else{
        MREG_VALMEM_SET(
            lpnp_report, lpnp_parking_warning,
                static_cast<uint8_t>(AIParkngWarningMsg::AIPARKNG_DSP_64_THE_FUNCTION_QUIT));   
        MFF_LOG_INFO("Mappingstopping,warning:0x64,because of other reason.");                   
    }
}
    
}  // namespace main
}  // namespace ep33l
}  // namespace mff