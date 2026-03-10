#pragma once

#include "const_define.h"
#include "state_core/state_cruising_parking_nearby.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingParkingNearby : public MFF_MCORE::StateCruisingParkingNearby {
public:
    OvrdStateCruisingParkingNearby(const std::string& id): MFF_MCORE::StateCruisingParkingNearby(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void RoutineTask();

    void ActContinueCruising(SMEventPtrT event, SMTransPtrT trans); 
    void ActJudgeSuggestSpaceIdStatus(SMEventPtrT event, SMTransPtrT trans); 
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff