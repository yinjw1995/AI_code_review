#pragma once

#include "const_define.h"
#include "state_core/state_mapping.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMapping : public MFF_MCORE::StateMapping {
public:
    OvrdStateMapping(const std::string& id): MFF_MCORE::StateMapping(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void ActMappingPreActiveToMappingActive(SMEventPtrT event, SMTransPtrT trans) override;
    void ActMappingActiveToStopping(SMEventPtrT event, SMTransPtrT trans);
    
    //同 StateRegionLPNP 中的SetLpnpInExitMappingTriggeredReason
    void SetLpnpInExitMappingTriggeredReason(SMEventPtrT event);

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff