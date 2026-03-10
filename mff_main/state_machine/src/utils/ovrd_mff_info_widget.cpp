#include "core_mlog_macro.h"
#include "utils_common.h"
#include "const_define.h"
#include "mff/utils.hpp"
#include "utils/core_common_process.h"
#include "utils/core_common_event.hpp"
#include "utils/core_common_api.h"
#include "core_mjson_helper.h"
#include "const_define.h"

#include "common_type.h"
#include "mtime_core/mtime.h"

#include "yaml-cpp/yaml.h"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <map>
#include <unordered_map>

#include "proto/esr.pb.h"

#include "const_define.h"

#include "state_core/state_root.h"
#include "common_macro.h"
#include <tuple>    //std::tie
#include <utility>  //std::pair
#include <fstream>  //std::ifstream
#include <cmath>    //std::tan std::atan2
#include <unistd.h>
#include <sys/stat.h>
#include "utils/Vec2f.hpp"

#include "utils/ovrd_mff_info_widget.h"

namespace mff {
namespace ep33l {
namespace main {


    static void InitMFFInfoV2AddSMTransPnp(const SMTransPtrT& trans) {
        static const auto state_cruising_in_waiting = MFF_MCORE::GetState("StateCruisingInWaiting");
        static const auto state_lpnp_standby = MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_LPNP_STANDBY);
        static const auto state_mapping_active = MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_MAPPING_ACTIVE);
        static const auto state_mapping_stopping = MFF_MCORE::GetState("StateMappingStopping");
        static const auto state_cruising_preactive = MFF_MCORE::GetState(MFF_MCORE::NAME_STATE_CRUISING_PREACTIVE);

            /** ########## PNP user_start_cruising_in_waiting ########## **/
        if ((trans->src_get() == state_lpnp_standby) && (trans->tgt_get() == state_cruising_in_waiting)) {
            INFO_FUNC_GET(pnp,lpnp_in, cruising, user_start_cruising)
                .AddSMTrans(trans,  mff::utils::InfoTransConfig{.trans_type=mff::utils::InfoTransType::NA_TO_EXECUTING,.executed_reason=false, .not_executed_reason=true});
        }
        /** ########## PNP exit_cruising_in_waiting ########## **/
        if ((trans->src_get() == state_cruising_in_waiting) && (trans->tgt_get() == state_lpnp_standby)) {
            INFO_FUNC_GET(pnp, lpnp_in, cruising, exit_cruising)
                .AddSMTrans(trans,  mff::utils::InfoTransConfig{.trans_type=mff::utils::InfoTransType::EXECUTING_TO_FAILED, .executed_reason=true});
        }

        /** ########## PNP user_start_cruising ########## **/
        if ((trans->tgt_get() == state_cruising_in_waiting) && (trans->tgt_get() == state_cruising_preactive)) {
            INFO_FUNC_GET(pnp, lpnp_in, cruising, user_start_cruising)
                .AddSMTrans(trans, mff::utils::InfoTransConfig{.trans_type=mff::utils::InfoTransType::NA_TO_EXECUTING, .executed_reason=false, .not_executed_reason=true, .check_readiness=true});
        }
        /** ########## PNP exit_mapping ########## **/
        if ((trans->src_get() == state_mapping_active) && (trans->tgt_get() == state_mapping_stopping)) {
            INFO_FUNC_GET(pnp, lpnp_in, mapping, exit_mapping)
                .AddSMTrans(trans, mff::utils::InfoTransConfig{.trans_type=mff::utils::InfoTransType::NA_TO_SUCCESS, .executed_reason=true});
        }

    }
    
    static void InitMFFInfoV2AddSMTransImpl(const SMTransPtrT& trans) {
        mff::ep33l::main::InitMFFInfoV2AddSMTransPnp(trans);
    }
    
    static void InitMFFInfoV2AddSMTrans() {
        for (mff::utils::DFSTreeIterator it(MREG_VAL_GET(mff_root)); !it.end(); ++it) {
            SMStatePtrT cur = static_cast<SMStatePtrT>(it());
    
            if (cur == nullptr) continue;
    
            for (const auto& trans_evt : cur->trans_evt_get()) {
                mff::ep33l::main::InitMFFInfoV2AddSMTransImpl(trans_evt);
            }
    
            for (const auto& trans_cond : cur->trans_cond_get()) {
                mff::ep33l::main::InitMFFInfoV2AddSMTransImpl(trans_cond);
            }
        }
    }
    
    
    static void InitMFFInfoV2() {
        MFF_LOG_INFO("start  InitMFFInfoV2 in adaptor");
        mff::ep33l::main::InitMFFInfoV2AddSMTrans();
    }
    
    void SendMFFInfoV2(){
        MFF_DO_ONCE(mff::ep33l::main::InitMFFInfoV2();)
        MFF_MCORE::SendMFFInfoV2();
    }
    

}  // namespace main
}  // namespace ep33l
}  // namespace mff