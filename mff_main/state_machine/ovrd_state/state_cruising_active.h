#pragma once

#include "const_define.h"
#include "state_core/state_cruising_active.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingActive : public MFF_MCORE::StateCruisingActive {
public:
    OvrdStateCruisingActive(const std::string& id): MFF_MCORE::StateCruisingActive(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void RoutineTask();
    void on_exit();
    void on_enter();

    void CruisingWarning();

    bool CondCruisingInToCruisingParkingNearby(SMEventPtrT event, SMTransPtrT trans);
    void ActCruisingToCruisingParkingNearby(SMEventPtrT event, SMTransPtrT trans) override;

    uint8_t pre_cruisingtype = 0;
    uint32_t pre_lpnp_parking_warning_code = 0;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff