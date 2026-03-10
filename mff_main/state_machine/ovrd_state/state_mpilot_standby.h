#pragma once

#include "state_core/state_mpilot_standby.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdMPilotStandby : public MFF_MCORE::StateMPilotStandby {
   public:
   OvrdMPilotStandby(const std::string& name) : MFF_MCORE::StateMPilotStandby(name) {}
    void on_enter();
    void Init();

   private:
    void SetFollowCarState();
    void ActToSetUNPFunctionMode();
};

class OvrdStateMPilotNA : public MFF_MCORE::StateMPilotNA {
   public:
    OvrdStateMPilotNA(const std::string& name) : MFF_MCORE::StateMPilotNA(name) {}
    void Init();
    void on_enter();
    void on_exit();
   private:
    uint8_t planning_pending_counter_ = 0;
    bool IsNeedToSetSecondRunningMode();
    void SetAnotherRunnningMode();
};

class OvrdACCStandby : public MFF_MCORE::StateACCStandby {
   public:
    OvrdACCStandby(const std::string& name) : MFF_MCORE::StateACCStandby(name) {}
    void on_enter();
};

class OvrdCPStandby : public MFF_MCORE::StateCPStandby {
   public:
    OvrdCPStandby(const std::string& name) : MFF_MCORE::StateCPStandby(name) {}
    void on_enter();
};

class OvrdHNPStandby : public MFF_MCORE::StateHNPStandby {
   public:
    OvrdHNPStandby(const std::string& name) : MFF_MCORE::StateHNPStandby(name) {}
    void on_enter();
};

class OvrdUNPStandby : public MFF_MCORE::StateUNPStandby {
   public:
    OvrdUNPStandby(const std::string& name) : MFF_MCORE::StateUNPStandby(name) {}
    void on_enter();
};
}  // namespace main
}  // namespace ep33l
}  // namespace mff
