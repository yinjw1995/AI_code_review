#pragma once

#include "utils/chassis_report_widget.hpp"


namespace mff {
namespace ep33l {
namespace main {

class OvrdChassisReportWidget: public MFF_MCORE::ChassisReportWidget {
public:
    OvrdChassisReportWidget();
    ~OvrdChassisReportWidget() override = default;

    bool IsSteeringReportAvailable() const override;
    float GetSteeringWheelTorque() const override;
    // bool IsGearPosAvailable() const override;
    // uint8_t GetCurrentGear() const override;
    float GetSteeringWheelAngleVelocity() const override;
    float GetSteeringWheelAngleByDegree() const override;
    bool IsBrakeReportAvailable() const override;
    bool GetAbsActive() const override;
    float GetThrottlePedalInput() const override;
    bool IsThrottleReportAvailable() const override;
    float GetBrakeOutput() const override;
    
};

}// namespace main
}// namespace ep33l
}// namespace mff