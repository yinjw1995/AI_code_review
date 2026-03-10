#pragma once

#include "state_core/state_rads_paused.h"
#include "const_define.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateRADSPaused : public MFF_MCORE::StateRADSPaused {
   public:
    OvrdStateRADSPaused(const std::string& name);

    void Init() override;
    void on_enter() override;
    void on_exit() override;

    bool IsReadyConditionTimeout() const;

    void RoutineTask();

    uint64_t rads_paused_timestamp_ms = 0;

    bool rads_need_to_set_gear_p = false;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff






