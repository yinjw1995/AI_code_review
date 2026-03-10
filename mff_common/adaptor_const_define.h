

/***********************
 * 用于定义全局的常量
 *
 * **********************/

#pragma once

#include <string>
#include "core_macro.h"
#include "mtime_core/mtime.h"



namespace mff {
namespace ep33l {
namespace main {

#define STATE_PRE ""  ///新状态节点的前缀


constexpr char CON_PreActiveToUNPFake[] = "PreActiveToUNPFake";
constexpr char CON_ACCActiveToDDLDUNPActive[] = "ACCActiveToDDLDUNPActive";
constexpr char CON_HNPInhibitOverTakingLaneChange[] = "HNPInhibitOverTakingLaneChange";
constexpr char CON_HNPRemoveInhibitOverTakingLaneChange[] = "HNPRemoveInhibitOverTakingLaneChange";
constexpr char EVT_MPilotDownToAccRequest[] = "MPilotDownToAccRequest";

const std::string NAME_STATE_REGIONMPARKING = STATE_PRE "StateRegionMParking";
#define STATETYPE_NAME_STATE_REGIONMPARKING MFF_MCORE::StateRegionMParking


}  // namespace main
}  // namespace ep33l
}  // namespace mff
