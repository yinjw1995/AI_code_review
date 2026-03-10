#pragma once

#include "const_define.h"
#include "state_core/state_mapping_active.h"
#include "utils/core_factory.h"


#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdStateMappingActive : public MFF_MCORE::StateMappingActive {
public:
    OvrdStateMappingActive(const std::string& id): MFF_MCORE::StateMappingActive(id){}

    /// @brief 生成子节点，加跳转功能
    void Init() override;
    void on_enter() override;
    void on_exit() override;
    void ProcessButton();
    void ResetButton();
    void MappingRoutineTask();

    void StateChangeFrom_5();
    void StateChangeFrom_6();
    void StateChangeFrom_61();

    bool enter_mapping_with_brake = true;
    float learning_distance_threshold;
    float learning_distance;


};

}  // namespace main
}  // namespace ep33l
}  // namespace mff