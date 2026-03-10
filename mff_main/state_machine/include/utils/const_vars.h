#pragma once

#include <map>

namespace mff {
namespace ep33l {
namespace main {

// Internal Camera ID => pair of (bitmask, external id)
extern const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kFirstCameraGroupMap;
extern const std::map<uint8_t, std::pair<uint8_t, uint8_t>> kSecondCameraGroupMap;
// Internal Camera ID => tuple of (index of DM array, bit offset, index of CM array)
extern const std::map<uint8_t, std::tuple<uint8_t, uint8_t, uint8_t>> kCameraDMBitMap;

extern const double kEarthRadiusByM;  // radius of the earth in Meter

extern const uint64_t kEgoPoseTimestampSearchStep;  // 10ms
}  // namespace main
}  // namespace ep33l
}  // namespace mff