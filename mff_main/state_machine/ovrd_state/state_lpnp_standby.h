#pragma once

#include "const_define.h"
#include "state_core/state_lpnp_standby.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateLPNPStandby : public MFF_MCORE::StateLPNPStandby {
public:
    OvrdStateLPNPStandby(const std::string& id): MFF_MCORE::StateLPNPStandby(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void ActionShutdownSave() override;
    void RoutineTask();

    void SendMapproviderRequest();

    uint8_t queried_parkingout_direction_phase = 0;
    std::string pre_apa_status = "idle";

    bool ConditionResetQueryAvailableParkoutDirection();

    bool ConditionQueryAvailableParkoutDirection();
    void ActionQueryAvailableParkoutDirection();

    void ActionReloadMapFromLocalization();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff