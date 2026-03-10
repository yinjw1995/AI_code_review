#pragma once


#include "state_core/state_ldwp.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateLDWP : public MFF_MCORE::StateLDWP {
   public:
    OvrdStateLDWP(const std::string& name): MFF_MCORE::StateLDWP(name) {}
    /// @brief 生成子节点，加跳转功能
    void on_enter() override;
    void on_exit() override;

   protected:
     virtual CmResult IsEnable() override;
     virtual void UpdateToHMIInfo() override;
};
}  // namespace main
}  // namespace ep33l
}  // namespace mff
