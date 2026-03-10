#include "core_mlog_macro.h"
#include "ovrd_state/state_mlpnp_standby.h"

namespace mff {
namespace ep33l {
namespace main {

void OvrdStateMLpnpStandby::Init() {
    MFF_MCORE::StateMLpnpStandby::Init();
}

void OvrdStateMLpnpStandby::on_enter() {
    MFF_MCORE::StateMLpnpStandby::on_enter();
}

void OvrdStateMLpnpStandby::on_exit() {
    MFF_MCORE::StateMLpnpStandby::on_exit();
}

CmResult OvrdStateMLpnpStandby::CondLPNPStandbyToLPNPPassive(){
    return !CM(IsUnderGround)();
}

void OvrdStateMLpnpStandby::ActLPNPStandbyExit(){
    if(CM(IsCurrentInAPASearchingin)()){
        uint32_t seq = mff::ep33l::main::SetRunningMode(RunningMode::PARKING_APA);
        MFF_LOG_IF(ERROR, 0 == seq, "set running mode to parking apa fail");  
    }  
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff