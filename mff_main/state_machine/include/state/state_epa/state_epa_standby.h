#pragma once

#include "core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAStandby : public MFF_MCORE::MFFState {
   public:
    static StateEPAStandby& instance();

    virtual ~StateEPAStandby() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPAStandby(const std::string& name);
    void EPAStandbyAction();
    uint64_t gear_msg_timestamp_ns = 0;

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff