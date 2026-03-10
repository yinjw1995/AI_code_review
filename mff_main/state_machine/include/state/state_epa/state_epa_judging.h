#pragma once

#include "core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAJudging : public MFF_MCORE::MFFState {
   public:
    static StateEPAJudging& instance();

    virtual ~StateEPAJudging() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPAJudging(const std::string& name);
    void RoutingAction();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff