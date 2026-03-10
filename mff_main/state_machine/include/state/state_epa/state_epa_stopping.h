#pragma once

#include "core_mff_state.h"

namespace mff {
namespace ep33l {
namespace main {

using namespace mff::utils;

class StateEPAStopping : public MFF_MCORE::MFFState {
   public:
    static StateEPAStopping& instance();

    virtual ~StateEPAStopping() = default;

    void on_enter() override;
    void on_exit() override;

   private:
    // don't allow building new objects except itself
    StateEPAStopping(const std::string& name);
    CmResult CondExitEPAStopping();
    void ActExitEPAStopping();

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff