#pragma once

#include "const_define.h"
#include "state_core/core_mff_state.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateMappingStopping : public MFF_MCORE::MFFState {
public:
    static StateMappingStopping& instance();
    StateMappingStopping(const std::string& name);

    virtual ~StateMappingStopping() = default;

    void on_enter() override;
    void on_exit() override;

    bool IsMappingFinishOvertime();
    void ProcessRoutineTask();
    void ActionExitMappingStopping();

    void MappingBuildFailureWarning();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff