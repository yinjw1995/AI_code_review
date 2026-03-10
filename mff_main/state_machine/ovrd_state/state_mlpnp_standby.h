#pragma once

#include "const_define.h"
#include "state_core/state_mlpnp_standby.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMLpnpStandby : public MFF_MCORE::StateMLpnpStandby {
public:
    OvrdStateMLpnpStandby(const std::string& id): MFF_MCORE::StateMLpnpStandby(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    CmResult CondLPNPStandbyToLPNPPassive() override;
    void ActLPNPStandbyExit() override;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff