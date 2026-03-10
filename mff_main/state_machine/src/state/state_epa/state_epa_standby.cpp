#include "core_mlog_macro.h"
#include "state/state_epa/state_epa_standby.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateEPAStandby::StateEPAStandby(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "epastandby_condition", SMCOND_TRUE,
                  BUILD_ACTION(StateEPAStandby::EPAStandbyAction();));
}

StateEPAStandby& StateEPAStandby::instance() {
    static StateEPAStandby instance{"StateEPAStandby"};
    return instance;
}

void StateEPAStandby::on_enter() {

    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("Enter EPAStandby");
    MREG_VALMEM_SET(epa_info, park_phase, static_cast<uint8_t>(LEPAPhase::EPA_STANDBY));
    MREG_VALMEM_SET(apa_report, ai_parking_state,
                            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE));
    MREG_VALMEM_SET(epa_info, epa_standby_start_timestamp_ns, MREG_VAL_GET(current_timestamp_ns));
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.VehicleLongitudinalRcmmndDis = 0x1;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.FrontWheelHorizontallyRcmmndDis = 15;
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.aip_adjust_rcmmnd_dis.RearWheelHorizontallyRcmmndDis = 15;
    gear_msg_timestamp_ns = NOW_NS;
    MREG_VALMEM_GET(epa_info, epa_confirming_speed_high) = false;
}
void StateEPAStandby::on_exit() {
    MREG_VALMEM_SET(epa_info, epa_standby_start_timestamp_ns, 0);
    MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts = 1;
}

void StateEPAStandby::EPAStandbyAction(){
    if(!CM(IsGearParkApplied)() && !CM(IsAutoHoldActive)()){
        MFF_LOG_INFO("MFF => EPA: vehicle is not in gear P or autohold!");
    }else{
        gear_msg_timestamp_ns = NOW_NS;
    }

    if (CM(IsDoorOpenNeedToReminder)()) {
        MFF_LOG_INFO("MFF => EPA: door is open!");
        MREG_VALMEM_SET(
            apa_report, ai_parking_warning,
            static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
    } else if (CM(IsBonnetOpen)()) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
    } else if (CM(IsTrunkOpen)()) {
            MREG_VALMEM_SET(
                apa_report, ai_parking_warning,
                static_cast<uint32_t>(
                    AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
    } else if (NOW_NS > gear_msg_timestamp_ns + 0.5 * SEC_TO_NS){
        MFF_LOG_INFO("MFF => EPA: vehicle is not in gear P or autohold overtime!");
        MREG_VALMEM_SET(apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::
                                AIPARKNG_DSP_10_AUTO_PARKING_IS_SUSPENDED_PRESS_BUTTON_TO_CONTIUNE_OR_SELECTAPPTO_CONTINUE_PARKING_IN));        
    } else if(!(CM(IsDriverPresent)() || CM(IsDriverBeltOk)())){
                MFF_LOG_INFO("MFF => EPA: driver is absent!");
                MREG_VALMEM_SET(apa_report, ai_parking_warning, 
                            static_cast<uint32_t>(
                                    AIParkngWarningMsg::AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED));
    } else {
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x99);
    }

    // when exit epastandby, send 1 to ICM
    if(CM(IsDoorClosed)() && (CM(IsGearParkApplied)() || CM(IsAutoHoldActive)()) &&
      (CM(IsDriverPresent)() || CM(IsDriverBeltOk)())){
        MFF_LOG_INFO("ready to start epa");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts = 2;
    }else{
        MFF_LOG_INFO("not ready to start epa");
        MREG_VAL_GET(MFF_RTE_SOAOutput_Internal).ai_parking.parking_adjust_sts = 1;
    }

    if(CM(IsEPAConfirmingSpeedHigh)()){
        MFF_LOG_INFO("EPAStandby speed is over limit.");
        MREG_VALMEM_GET(epa_info, epa_confirming_speed_high) = true;
    }

    // Update RADS trajectory
    mff::utils::TrajectoryRecorder::instance().UpdateLocation(MREG_VAL_GET(current_mla_location), static_cast<bool>(CM(IsGearDriveApplied)()|| CM(IsGearNeutralApplied)()), 0.0);
    MFF_LOG_INFO("%s, TRAJ LENGTH IS %f", __FUNCTION__, mff::utils::TrajectoryRecorder::instance().GetTrajectoryLength());
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff