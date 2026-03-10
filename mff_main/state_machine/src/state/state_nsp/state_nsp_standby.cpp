#include "core_mlog_macro.h"
#include "state/state_nsp/state_nsp_standby.hpp"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

StateNSPStandby::StateNSPStandby(const std::string& name) : MFFState(name) {
    actor_cond_add(1, "NSPStandby_condition", SMCOND_TRUE, 
        BUILD_ACTION(NSPStandbyRoutineTask();));
}

StateNSPStandby& StateNSPStandby::instance() {
    static StateNSPStandby instance{"StateNSPStandby"};
    return instance;
}

// void StateNSPStandby::Init() {
//     actor_cond_add(1, "NSPStandby_condition", SMCOND_TRUE, 
//         BUILD_ACTION(NSPStandbyRoutineTask();));
// }
void StateNSPStandby::on_enter() {
    MREG_VAL_SET(current_apa_state, this);
    MFF_LOG_INFO("[MFF] => NSP: Enter %s.\n", MREG_VAL_GET(current_apa_state)->name_get().data());
    MREG_VAL_SET(apa_status, "apa_wait_in");SendStatusToParkingFusion(ParkingFusionRequestStatus::SEARCH_SLOT_IN);
    mff::ep33l::main::SwitchPlanningMode(FunctionMode::PNP);
}
void StateNSPStandby::on_exit() {
}

void StateNSPStandby::NSPStandbyRoutineTask(){
        MREG_VALMEM_SET(
            apa_report, ai_parking_state,
            static_cast<uint8_t>(AiParkingSts::AIPARKNG_STS_92_NSP_CONFIRMING));

        if(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() < 0.1 && 
                MREG_VAL_GET(nsp_info_report).width_mode == 1){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9b);
        }
        if(MREG_VAL_GET(nsp_info_report).ready_for_detect){
            switch(MREG_VAL_GET(nsp_info_report).width_mode){
                case 0:
                case 2:
                case 3:
                case 6:
                    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xa3);
                    break;
                case 5:
                    MREG_VALMEM_SET(apa_report, ai_parking_warning, 0xb7);
                    break;
                default:
                    break;
            }
        }

        if(MREG_VAL_GET(chassis_report_widget)->GetAverageSpeedKPH() > 0.1){
            MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x29);
        }

        if(!CM(IsDoorClosed)()) {
                MREG_VALMEM_SET(apa_report, ai_parking_warning,
                                static_cast<uint32_t>(AIParkngWarningMsg::AIPARKNG_DSP_2C_DOOR_IS_OPEN));
                if (CM(IsBonnetOpen)()) {
                    MREG_VALMEM_SET(
                        apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL));
                }
                if (CM(IsTrunkOpen)()) {
                    MREG_VALMEM_SET(
                        apa_report, ai_parking_warning,
                        static_cast<uint32_t>(
                            AIParkngWarningMsg::AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL));
                }
        } else if(!CM(IsDriverBeltOk)()){
        MREG_VALMEM_SET(apa_report, ai_parking_warning, 0x9d);
     }
     
}

}  // namespace main
}  // namespace ep33l
}  // namespace mff