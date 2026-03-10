#pragma once

#include "const_define.h"
#include "state_core/state_daa.h"
#include "core_mff_state.h"
#include "core_common_macro.h"
#include "utils_common.h"


namespace mff {
namespace ep33l {
namespace main {

extern std::unordered_map<uint32_t, uint8_t> gaze_roi_mapping;

class OvrdStateRegionDAA : public MFF_MCORE::StateRegionDAA {
    public:
    OvrdStateRegionDAA(const std::string& name) : MFF_MCORE::StateRegionDAA(name) {}
    void Init() override;
    protected:
    void RoutineTask() override; 
    void SendGazeRoiZoneToSOA();


};
class OvrdStateRegionDrowse : public MFF_MCORE::StateRegionDrowse {
    public:
    OvrdStateRegionDrowse(const std::string& name) : MFF_MCORE::StateRegionDrowse(name) {}
    protected:
    void RoutineTask() override;
    CmResult CondOff2On() override;
    CmResult CondOn2Off() override;
    CmResult CondOn2Failure() override;
    CmResult CondFailure2On() override;
    CmResult CondFailure2Off() override;

};


class OvrdStateDrowseOn: public MFF_MCORE::StateDrowseOn {
    public:
    OvrdStateDrowseOn(const std::string& name) : MFF_MCORE::StateDrowseOn(name) {}
    void Init() override;
    void on_enter() override;

    protected:
    CmResult CondPassive2Standby() override;
    CmResult CondStandby2Passive() override;
    CmResult CondStandby2Active() override;
    CmResult CondActive2Passive() override;
    CmResult CondActive2Standby(); 

    
};

class OvrdStateRegionDistraction : public MFF_MCORE::StateRegionDistraction {
    public:
    OvrdStateRegionDistraction(const std::string& name) : MFF_MCORE::StateRegionDistraction(name) {}
    protected:
    void RoutineTask() override;
    CmResult CondOff2On() override;
    CmResult CondOn2Off() override;
    CmResult CondOn2Failure() override;
    CmResult CondFailure2On() override;
    CmResult CondFailure2Off() override;


};

class OvrdStateDistractionOn: public MFF_MCORE::StateDistractionOn {
    public:
    OvrdStateDistractionOn(const std::string& name) : MFF_MCORE::StateDistractionOn(name) {}
    void Init() override;
    void on_enter() override;
    // void SendGazeRoiZoneToSOA();

    protected:
    CmResult CondPassive2Standby() override;
    CmResult CondStandby2Passive() override;
    CmResult CondStandby2Active() override;
    CmResult CondActive2Passive() override; 
    CmResult CondActive2Standby(); 

    
};


class OvrdStateRegionAbnAction : public MFF_MCORE::StateRegionAbnAction {
    public:
    OvrdStateRegionAbnAction(const std::string& name) : MFF_MCORE::StateRegionAbnAction(name) {}
    protected:
    void RoutineTask() override;
    CmResult CondOff2On() override;
    CmResult CondOn2Off() override;
    CmResult CondFailure2Off() override;

};


class OvrdStateAbnActionOn: public MFF_MCORE::StateAbnActionOn {
    public:
    OvrdStateAbnActionOn(const std::string& name) : MFF_MCORE::StateAbnActionOn(name) {}
    void on_enter() override;

    void Init() override;

    protected:
    CmResult CondPassive2Standby() override;
    CmResult CondStandby2Passive() override;
    CmResult CondStandby2Active() override;
    CmResult CondActive2Passive() override; 
    CmResult CondActive2Standby(); 

    
};

class OvrdStateRegionEyeLimit : public MFF_MCORE::StateRegionEyeLimit {
    public:
    OvrdStateRegionEyeLimit(const std::string& name) : MFF_MCORE::StateRegionEyeLimit(name) {}
    protected:
    void RoutineTask() override;
    CmResult CondOff2On() override;
    CmResult CondOn2Off() override;
    CmResult CondOn2Failure() override;
    CmResult CondFailure2On() override;
    CmResult CondFailure2Off() override;
};

class OvrdStateEyeLimitOn: public MFF_MCORE::StateEyeLimitOn {
    public:
    OvrdStateEyeLimitOn(const std::string& name) : MFF_MCORE::StateEyeLimitOn(name) {}
    protected:
    CmResult CondStandby2Active() override;  
    CmResult CondPassive2Standby() override;
    CmResult CondStandby2Passive() override;
};


class OvrdStateRegionCamOclu : public MFF_MCORE::StateRegionCamOclu {
    public:
    OvrdStateRegionCamOclu(const std::string& name) : MFF_MCORE::StateRegionCamOclu(name) {}
    protected:
    void RoutineTask() override;
    CmResult CondOff2On() override;
    CmResult CondOn2Off() override;
    CmResult CondOn2Failure() override;
    CmResult CondFailure2On() override;
    CmResult CondFailure2Off() override;
};

class OvrdStateCamOcluOn: public MFF_MCORE::StateCamOcluOn {
    public:
    OvrdStateCamOcluOn(const std::string& name) : MFF_MCORE::StateCamOcluOn(name) {}
    protected:
    CmResult CondStandby2Active() override;
    CmResult CondPassive2Standby() override;
    CmResult CondStandby2Passive() override;  
};



}  // namespace main
}  // namespace ep33l
}  // namespace mff