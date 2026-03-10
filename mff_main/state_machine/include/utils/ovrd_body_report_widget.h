#pragma once

#include "generated_registry.h"

namespace mff {
namespace ep33l {
namespace main {

class OvrdBodyReportWidget : public MFF_MCORE::BodyReportWidget {
public:
    OvrdBodyReportWidget() = default;
    virtual ~OvrdBodyReportWidget() = default;
    virtual bool CheckIsDriverDoorOpen() const override;
    virtual bool CheckIsFrontPassengerDoorOpen() const override;
    virtual bool CheckIsRearLeftDoorOpen() const override;
    virtual bool CheckIsRearRightDoorOpen() const override;
    virtual bool CheckIsBonnetOpen() const override;
    virtual bool CheckIsTrunkOpen() const override;
    virtual bool CheckIsDriverBeltFasten() const override;
    virtual uint8_t GetFrontWiperState() const override;
};

}  // namespace main
}  // namespace ep33l
}  // namespace mff