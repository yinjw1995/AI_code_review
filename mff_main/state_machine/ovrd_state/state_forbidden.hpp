#pragma once
#include "state_core/state_forbidden.h"
#include "const_define.h"

#include "utils/core_factory.h"
#include "utils_common.h"

namespace mff {
namespace ep33l {
namespace main {


class OvrdStateForbidden : public MFF_MCORE::StateForbidden {
   public:
    OvrdStateForbidden(const std::string& name): MFF_MCORE::StateForbidden(name) {}

    void on_enter() override{
        StateForbidden::on_enter();
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucStsRpt, 10);
        MREG_VALMEM_SET(MFF_RTE_SystemManagerResponse_Internal, PilotFucRpt, 3);
        MREG_VALMEM_SET(MFF_RTE_FunctionResult_Internal, system_state_info.AIPilotSysSts, 10);
    }
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff