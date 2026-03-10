#pragma once

#include "const_define.h"
#include "state_core/state_cruising_in.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateCruisingIn : public MFF_MCORE::StateCruisingIn {
public:
    OvrdStateCruisingIn(const std::string& id): MFF_MCORE::StateCruisingIn(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;

    void on_exit() override;
    void on_enter() override;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff