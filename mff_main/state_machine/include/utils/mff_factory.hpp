#pragma once
#include "utils/core_factory.h"

#include "ovrd_state/state_root.hpp"
#include "ovrd_state/state_functioning.h"
// #include "ovrd_state/state_plac.h"
// #include "ovrd_state/state_aftersales_ac.h"
#include "ovrd_state/state_mpilot_active_warning.h"
#include "ovrd_state/state_mpilot_active.h"
#include "ovrd_state/state_mpilot.h"
#include "ovrd_state/state_mpilot_preactive.hpp"
#include "ovrd_state/state_mrm.h"
#include "ovrd_state/state_forbidden.hpp"
#include "ovrd_state/state_mpilot_standby.h"
// #include "ovrd_state/state_ldwp.h"
#include "ovrd_state/state_rads_active.h"
#include "ovrd_state/state_rads_passive.h"
#include "ovrd_state/state_rads_stopping.h"
#include "ovrd_state/state_rads_paused.h"
#include "ovrd_state/state_rads_preactive.h"
#include "ovrd_state/state_rads_standby.h"
#include "ovrd_state/state_region_rads.h"


#include "ovrd_state/state_apa_preactive.hpp"
#include "ovrd_state/state_apa_parking_in.hpp"
#include "ovrd_state/state_apa_parking_out.hpp"
#include "ovrd_state/state_apa_parking_paused_in.hpp"
#include "ovrd_state/state_apa_parking_paused_out.hpp"
#include "ovrd_state/state_apa_parking_paused.hpp"
#include "ovrd_state/state_apa_searching_in.hpp"
#include "ovrd_state/state_apa_searching_out.hpp"
#include "ovrd_state/state_apa_standby.hpp"
#include "ovrd_state/state_apa_parking_stopping.hpp"
#include "ovrd_state/state_region_apa.h"

#include "ovrd_state/state_apa_parking_out.hpp"
#include "ovrd_state/state_apa_searching_out.hpp"

#include "ovrd_state/state_region_lpnp.h"
#include "ovrd_state/state_cruising_preactive.hpp"

#include "ovrd_state/state_mlpnp_standby.h"
#include "ovrd_state/state_lpnp_passive.h"
#include "ovrd_state/state_lpnp_standby.h"
#include "ovrd_state/state_mapping.h"
// #include "ovrd_state/state_mapping_preactive.h"
#include "ovrd_state/state_mapping_active.h"
#include "ovrd_state/state_cruising.h"
#include "ovrd_state/state_cruising_active.h"
#include "ovrd_state/state_cruising_in.h"
#include "ovrd_state/state_cruising_parking_nearby.h"
#include "ovrd_state/state_cruising_stopping.h"
#include "ovrd_state/state_cruising_complete.h"
#include "ovrd_state/state_cruising_out_waiting.h"

#include "ovrd_state/state_ihc.hpp"
#include "ovrd_state/state_daa.h"

namespace mff {
namespace ep33l {
namespace main {

class MffFactory : public MFF_MCORE::CoreFactory {
   public:

   MffFactory() { CoreFactory::set(this); }

   protected:
    virtual MFF_MCORE::MFFState* RootCreate(const std::string& id){
        return new OvrdStateRoot(id);
    }

    MFF_MCORE::MFFState* FunctioningCreate(const std::string& id) override {
        return new OvrdFunctioning(id);
    }

    MFF_MCORE::MFFState* ManualDriveCreate(const std::string& id) override {
        return new OvrdStateManualDrive(id);
    }

    MFF_MCORE::MFFState* APAPreactiveCreate(const std::string& id) override { 
        return new OvrdStateAPAPreActive(id); 
    }

    MFF_MCORE::MFFState* APAParkingInCreate(const std::string& id) override { 
        return new OvrdStateAPAParkingIn(id); 
    }

    MFF_MCORE::MFFState* APAParkingOutCreate(const std::string& id) override { 
        return new OvrdStateAPAParkingOut(id); 
    }

    MFF_MCORE::MFFState* APAParkingPausedCreate(const std::string& id) override { 
        return new OvrdStateAPAParkingPaused(id); 
    }

    MFF_MCORE::MFFState* APASearchingInCreate(const std::string& id) override { 
        return new OvrdStateAPASearchingIn(id); 
    }

    MFF_MCORE::MFFState* APASearchingOutCreate(const std::string& id) override { 
        return new OvrdStateAPASearchingOut(id); 
    }

    MFF_MCORE::MFFState* APAStandbyCreate(const std::string& id) override { 
        return new OvrdStateAPAStandby(id); 
    }

    MFF_MCORE::MFFState* APAParkingStoppingCreate(const std::string& id) override { 
        return new OvrdStateAPAParkingStopping(id); 
    }

    // MFF_MCORE::MFFState* APACreate(const std::string& id) override { 
    //     return new OvrdStateAPA(id); 
    // }

    // MFF_MCORE::MFFState* PlacCreate(const std::string& id) override {
    //     return new OvrdStatePLAC(id);
    // }

    // MFF_MCORE::MFFState* AfterSalesACCreate(const std::string& id) override {
    //     return new OvrdStateAftersalesAC(id);
    // }

    MFF_MCORE::MFFState* MPilotActiveCreate(const std::string& id) override {
        return new OvrdStateMPilotActive(id);
    }

    MFF_MCORE::MFFState* MPilotPreactiveCreate(const std::string& id) override {
        return new OvrdStateMPilotPreActive(id);
    }

    MFF_MCORE::MFFStateRegion* MPilotActiveWarningCreate(const std::string& id) override {
        return new OvrdStateMPilotActiveWarning(id);
    }

    MFF_MCORE::MFFStateRegion* MPilotFunctionActiveCreate(const std::string& id) override {
        return new OvrdStateMPilotFunctionActive(id);
    }

    MFF_MCORE::MFFStateRegion* MPilotCreate(const std::string& id) {
        return new OvrdStateMPilot(id);
    }

    MFF_MCORE::MFFState* MPilotRegionCreate(const std::string& id) {
        return new OvrdStateMPilotRegion(id);
    }

    MFF_MCORE::MFFState* ACCActiveCreate(const std::string& id) {
        return new OvrdStateACCActive(id);
    }

    MFF_MCORE::MFFState* CPActiveCreate(const std::string& id) { return new OvrdStateCPActive(id); }

    MFF_MCORE::MFFState* HNPActiveCreate(const std::string& id) override {
        return new OvrdStateHNPActive(id);
    }

    MFF_MCORE::MFFState* HDMAPHNPActiveCreate(const std::string& id) override {
        return new OvrdStateHDMAPHNPActive(id);
    }

    MFF_MCORE::MFFState* DDLDHNPActiveCreate(const std::string& id) override {
        return new OvrdStateDDLDHNPActive(id);
    }

     MFF_MCORE::MFFState* StateCPCreate(const std::string& id) override {
        return new OvrdStateCP(id);
    }

    MFF_MCORE::MFFState* UNPActiveCreate(const std::string& id) {
        return new OvrdStateUNPActive(id);
    }

    MFF_MCORE::MFFState* HDMAPUNPActiveCreate(const std::string& id) override {
        return new OvrdStateHDMAPUNPActive(id);
    }
    MFF_MCORE::MFFState* DDLDUNPActiveCreate(const std::string& id) override {
        return new OvrdStateDDLDUNPActive(id);
    }

    MFF_MCORE::MFFState* StateHNPFakeCreate(const std::string& id) override {
        return new OvrdStateHNPFake(id);
    }

    MFF_MCORE::MFFState* StateUNPFakeCreate(const std::string& id) {
        return new OvrdStateUNPFake(id);
    }

    MFF_MCORE::MFFState* MRMCreate(const std::string& id) { return new OvrdStateMRM(id); }

    MFF_MCORE::MFFState* ForbiddenCreate(const std::string& id) {
        return new OvrdStateForbidden(id);
    }

    MFF_MCORE::MFFState* MPilotStandbyCreate(const std::string& id) {
        return new OvrdMPilotStandby(id);
    }

    MFF_MCORE::MFFState* MPilotNACreate(const std::string& id) { return new OvrdStateMPilotNA(id); }

    MFF_MCORE::MFFState* ACCStandbyCreate(const std::string& id) { return new OvrdACCStandby(id); }

    MFF_MCORE::MFFState* CPStandbyCreate(const std::string& id) { return new OvrdCPStandby(id); }

    MFF_MCORE::MFFState* HNPStandbyCreate(const std::string& id) { return new OvrdHNPStandby(id); }

    MFF_MCORE::MFFState* UNPStandbyCreate(const std::string& id) { return new OvrdUNPStandby(id); }
    
    MFF_MCORE::MFFState* RADSActiveCreate(const std::string& id) { return new OvrdStateRADSActive(id); }

    MFF_MCORE::MFFState* RADSPassiveCreate(const std::string& id) { return new OvrdStateRADSPassive(id); }

    MFF_MCORE::MFFState* RADSStoppingCreate(const std::string& id) { return new OvrdStateRADSStopping(id); }

    MFF_MCORE::MFFState* RADSPausedCreate(const std::string& id) { return new OvrdStateRADSPaused(id); }

    MFF_MCORE::MFFState* RADSPreActiveCreate(const std::string& id) { return new OvrdStateRADSPreActive(id); }

    MFF_MCORE::MFFState* RADSStandbyCreate(const std::string& id) { return new OvrdStateRADSStandby(id); }
    
    MFF_MCORE::MFFStateRegion* RegionRADSCreate(const std::string& id) { return new OvrdStateRegionRADS(id); }

    MFF_MCORE::MFFStateRegion* RegionAPACreate(const std::string& id) { return new OvrdStateRegionAPA(id); }

    MFF_MCORE::MFFStateRegion* RegionLPNPCreate(const std::string& id) override { 
        return new OvrdStateRegionLPNP(id); 
    }
    MFF_MCORE::MFFState* MLPNPStandbyCreate(const std::string& id) override { 
        return new OvrdStateMLpnpStandby(id); 
    }
    MFF_MCORE::MFFState* LPNPPassiveCreate(const std::string& id) override { return new OvrdStateLPNPPassive(id); }
    MFF_MCORE::MFFState* LPNPStandbyCreate(const std::string& id) override { return new OvrdStateLPNPStandby(id); }

    MFF_MCORE::MFFState* MappingCreate(const std::string& id) override {
        return new OvrdStateMapping(id);
    }
    MFF_MCORE::MFFState* MappingActiveCreate(const std::string& id) override { return new OvrdStateMappingActive(id); }
    // MFF_MCORE::MFFState* MappingPreActiveCreate(const std::string& id) override { return new OvrdStateMappingPreActive(id); }
    

    MFF_MCORE::MFFState* CruisingCompleteCreate(const std::string& id) override {return new OvrdStateCruisingComplete(id); };
    MFF_MCORE::MFFState* CruisingOutWaitingCreate(const std::string& id) { return new OvrdStateCruisingOutWaiting(id); }
    
    MFF_MCORE::MFFState* CruisingCreate(const std::string& id) override {
        return new OvrdStateCruising(id);
    }    
    MFF_MCORE::MFFState* CruisingActiveCreate(const std::string& id) override { return new OvrdStateCruisingActive(id); }
    // MFF_MCORE::MFFState* CruisingMRMCreate(const std::string& id) override { return new OvrdStateCruisingMRM(id); }
    MFF_MCORE::MFFState* CruisingPreActiveCreate(const std::string& id) override { return new OvrdStateCruisingPreActive(id); }
    MFF_MCORE::MFFState* CruisingStoppingCreate(const std::string& id) override { return new OvrdStateCruisingStopping(id); }
    MFF_MCORE::MFFState* CruisingInCreate(const std::string& id) override { return new OvrdStateCruisingIn(id); }
    MFF_MCORE::MFFState* CruisingParkingNearbyCreate(const std::string& id) override { return new OvrdStateCruisingParkingNearby(id); }
    // MFF_MCORE::MFFState* CruisingOutCreate(const std::string& id) override { return new OvrdStateCruisingOut(id); }
    // MFF_MCORE::MFFState* CruisingPausedCreate(const std::string& id) override { return new OvrdStateCruisingPaused(id); }

    MFF_MCORE::MFFStateRegion* IHCCreate(const std::string& id) override { 
        return new OvrdStateIHC(id); 
    }

    MFF_MCORE::MFFState* IHCOffCreate(const std::string& id) override { 
        return new OvrdStateIHCOff(id); 
    }

    MFF_MCORE::MFFState* IHCLBCreate(const std::string& id) override { 
        return new OvrdStateIHCLB(id); 
    }

    MFF_MCORE::MFFState* IHCHBCreate(const std::string& id) override { 
        return new OvrdStateIHCHB(id); 
    }

    MFF_MCORE::MFFState* IHCErrorCreate(const std::string& id) override { 
        return new OvrdStateIHCError(id); 
    }
    // MFF_MCORE::MFFStateRegion* LDWPCreate(const std::string& id) { return new OvrdStateLDWP(id); }

    MFF_MCORE::MFFState* CreateState(const std::string& id) {
        auto* pState = CoreFactory::CreateState(id);
        if (nullptr != pState) {
            return pState;
        }
        /// adaptor 新增的状态机

        return pState;
    }


    MFF_MCORE::MFFStateRegion* RegionDAACreate(const std::string& id) override{
        return new OvrdStateRegionDAA(id);
    }

    MFF_MCORE::MFFStateRegion* RegionDrowseCreate(const std::string& id) override{
        return new OvrdStateRegionDrowse(id);
    }

    MFF_MCORE::MFFState* DrowseOnCreate(const std::string& id) override{ 
        return new OvrdStateDrowseOn(id); 
    }
    
    MFF_MCORE::MFFStateRegion* RegionDistractionCreate(const std::string& id) override{ 
        return new OvrdStateRegionDistraction(id); 
    }


    MFF_MCORE::MFFState* DistractionOnCreate(const std::string& id) override{ 
        return new OvrdStateDistractionOn(id); 
    }

    MFF_MCORE::MFFStateRegion* RegionAbnActionCreate(const std::string& id) override{ 
        return new OvrdStateRegionAbnAction(id); 
    }

    MFF_MCORE::MFFState* AbnActionOnCreate(const std::string& id) override{ 
        return new OvrdStateAbnActionOn(id); 
    }

    MFF_MCORE::MFFStateRegion* RegionEyeLimitCreate(const std::string& id) override{ 
        return new OvrdStateRegionEyeLimit(id); 
    }

    MFF_MCORE::MFFState* EyeLimitOnCreate(const std::string& id) override{ 
        return new OvrdStateEyeLimitOn(id); 
    }

    MFF_MCORE::MFFStateRegion* RegionCamOcluCreate(const std::string& id) override{ 
        return new OvrdStateRegionCamOclu(id); 
    }
    MFF_MCORE::MFFState* CamOcluOnCreate(const std::string& id) override{ 
        return new OvrdStateCamOcluOn(id); 
    }
    

};

}  // namespace main
}  // namespace ep33l
}  // namespace mff 