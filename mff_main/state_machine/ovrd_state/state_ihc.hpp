#pragma once

#include "const_define.h"
#include "state_core/state_ihc.h"
#include "utils/common_api.h"

class OvrdStateIHC:public MFF_MCORE::StateIHC{
    public:
        OvrdStateIHC(const std::string& name) : MFF_MCORE::StateIHC(name) {}
        virtual ~OvrdStateIHC() = default;

        virtual CmResult CondOffToHighBeam()override{
            return !IsABSActive() && !IsESPActive() && MFF_MCORE::StateIHC::CondOffToHighBeam();
        };

        virtual CmResult CondHighBeamToOff()override{
            return !IsABSActive() && !IsESPActive() && MFF_MCORE::StateIHC::CondHighBeamToOff();
        };

        virtual CmResult CondHighBeamToError()override{
            return !IsABSActive() && !IsESPActive() && MFF_MCORE::StateIHC::CondHighBeamToError();
        };

        virtual CmResult CondErrorToHighBeam()override{
            return !IsABSActive() && !IsESPActive() && MFF_MCORE::StateIHC::CondErrorToHighBeam();
        };

        virtual CmResult IsEnabled()override{ return true;}

        virtual CmResult IsABSActive()override{return CM(IsABSActiveCM)();} 
        
        virtual CmResult IsESPActive()override{return CM(IsESPActiveCM)();}

        virtual CmResult IsEnableHighBeam()override{
            return CM(IsADASRequestHbeam)() && CM(IsCameraStatusOkForIHC)() && 
                  !CM(IsFrontWiperHighForIHC)() && CM(IsRLSSOkForIHC)() && 
                  !CM(IsNeedToForbidIHC)();
        }

};

class OvrdStateIHCOff:public MFF_MCORE::StateIHCOff{
    public:
        OvrdStateIHCOff(const std::string& name) : MFF_MCORE::StateIHCOff(name) {}
        virtual ~OvrdStateIHCOff() = default;

        void on_enter() override{
            MREG_VAL_SET(AutoMainBeamLghtReq, 0x2);
            MFF_LOG_INFO("[IHC] Turn off the main beam!!");
        }
};

class OvrdStateIHCLB:public MFF_MCORE::StateIHCLB{
    public:
        OvrdStateIHCLB(const std::string& name) : MFF_MCORE::StateIHCLB(name) {}
        virtual ~OvrdStateIHCLB() = default;

        void on_enter() override{
            MREG_VAL_SET(AutoMainBeamLghtReq, 0x2);
            MFF_LOG_INFO("[IHC] Turn off the main beam!!");
        }
};

class OvrdStateIHCHB:public MFF_MCORE::StateIHCHB{
    public:
        OvrdStateIHCHB(const std::string& name) : MFF_MCORE::StateIHCHB(name) {}
        virtual ~OvrdStateIHCHB() = default;

        void on_enter() override{
            MREG_VAL_SET(AutoMainBeamLghtReq, 0x1);
            MFF_LOG_INFO("[IHC] Turn on the main beam!!");
        }
};

class OvrdStateIHCError:public MFF_MCORE::StateIHCError{
    public:
        OvrdStateIHCError(const std::string& name) : MFF_MCORE::StateIHCError(name) {}
        virtual ~OvrdStateIHCError() = default;

        void on_enter() override{
            MREG_VAL_SET(AutoMainBeamLghtReq, 0x2);
            MFF_LOG_INFO("[IHC] Turn off the main beam!!");
        }
};