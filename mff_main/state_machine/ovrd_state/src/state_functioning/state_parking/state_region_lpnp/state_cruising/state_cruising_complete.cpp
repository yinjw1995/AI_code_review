#include "core_mlog_macro.h"
#include "ovrd_state/state_cruising_complete.h"
#include "utils/common_api.h"
#include "utils/core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateCruisingComplete::Init() {
    MFF_MCORE::StateCruisingComplete::Init();
    actor_cond_add(
    100, "Prevent_Bug",
    BUILD_CONDITION(ConditionPreventBug()),
    BUILD_ACTION(ActionPreventBug();));
}

void OvrdStateCruisingComplete::on_enter(){
    MREG_VAL_SET(current_state, this);
    MFF_MCORE::StateCruisingComplete::on_enter();
    if((MREG_VALMEM_GET(parking_report, parking_space_status) == MFF_MCORE::LPNPParkingSpaceStatus::SPACE_NOT_JUDGE) && 
       (MREG_VAL_GET(suggested_parking_slot_id) > 0)){
        need_wait_user_choose_slot_ = true;
        MFF_LOG_INFO("%s: space_not_judge,need_wait_user_choose_slot_ = true",
                         __FUNCTION__);
    }
    MREG_VALMEM_SET(lpnp_report, lpnp_parking_warning,0x0);
}

void OvrdStateCruisingComplete::on_exit(){
    MREG_VAL_SET(previous_state, this);
    MFF_MCORE::StateCruisingComplete::on_exit();
}

bool OvrdStateCruisingComplete::ConditionPreventBug(){
    const auto kMaxWaitUserChooseSlotTime =
        MREG_VALMEM_GET(mff_config, parking)
            .max_lpnp_cruising_end_wait_user_choose_slot_time_sec + 3.0;
    
    return (MREG_VAL_GET(current_timestamp_ns) >
                cruising_complete_start_time_ns_ +
                    static_cast<uint64_t>(kMaxWaitUserChooseSlotTime * SEC_TO_NS)) && 
            (!((bool)CM(IsCurrentInAPAPreactive)() || (bool)CM(IsCurrentInAPAParkingIn)() || 
               (bool)CM(IsCurrentInAPAParkingStopping)() || (bool)CM(IsCurrentInAPAParkingPaused)()));
}

void OvrdStateCruisingComplete::ActionPreventBug(){
    MFF_LOG_INFO("Find serious Problem.");
    MFF_MCORE::SendParkingRequestToPlanning(
                         (uint32_t)maf_system_manager::SystemCmdTypeEnum::PLANNING_STOP);
    TriggerEvent("CruisingCompleteBackToAPAStandby");
    TriggerEvent(MFF_MCORE::EVT_CruiseEndParkingInCannotActivate);
}



}  // namespace main
}  // namespace ep33l
}  // namespace mff