#pragma once

#include "const_define.h"
#include "state_core/state_cruising_stopping.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingStopping : public MFF_MCORE::StateCruisingStopping {
public:
    OvrdStateCruisingStopping(const std::string& id): MFF_MCORE::StateCruisingStopping(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;    
    void on_enter();
    void on_exit();
    CmResult CondExitCruisingStopping(SMEventPtrT event, SMTransPtrT trans) override;
    void ActExitCruisingStopping(SMEventPtrT event, SMTransPtrT trans) override;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff