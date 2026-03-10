#pragma once

#include "const_define.h"
#include "state_core/state_cruising_complete.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingComplete : public MFF_MCORE::StateCruisingComplete {
public:
    OvrdStateCruisingComplete(const std::string& id): MFF_MCORE::StateCruisingComplete(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;

    void on_exit() override;
    void on_enter() override;

    bool ConditionPreventBug();
    void ActionPreventBug();

    

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff