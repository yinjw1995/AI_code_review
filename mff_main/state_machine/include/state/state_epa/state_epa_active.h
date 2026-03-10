#pragma once

#include "core_mff_state.h"
#include "core_common_api.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAActive : public MFF_MCORE::MFFState {
   public:
    static StateEPAActive& instance();

    virtual ~StateEPAActive() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPAActive(const std::string& name);
    void RoutingAction();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff