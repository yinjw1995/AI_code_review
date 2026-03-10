#pragma once

#include "state_core/state_mrm.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"
namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMRM : public MFF_MCORE::StateMRM {
   public:
    OvrdStateMRM(const std::string& name): MFF_MCORE::StateMRM(name) {}
    /// @brief 生成子节点，加跳转功能
    void Init();
    void on_enter();
    void on_exit();
    void RoutineTask();
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff
