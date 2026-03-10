#pragma once

#include "state_core/state_mpilot_active_warning.h"
#include "const_define.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMPilotActiveWarning: public MFF_MCORE::StateMPilotActiveWarning {
   public:
    OvrdStateMPilotActiveWarning(const std::string& name) : MFF_MCORE::StateMPilotActiveWarning(name) {}

    /// @brief 生成子节点，加跳转功能
    void Init() override;

    void on_exit() override;

    void RoutineTask();
    void SetWarningMsg(uint8_t warning_level, uint8_t warning_reason) override;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
