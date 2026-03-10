#include "core_mlog_macro.h"
#include "mff/utils.hpp"
#include "generated_registry.h"
#include "utils/ovrd_chassis_report_widget.h"


namespace mff {
namespace ep33l {
namespace main {

OvrdChassisReportWidget::OvrdChassisReportWidget(): MFF_MCORE::ChassisReportWidget() {
    // do nothing
}

bool OvrdChassisReportWidget::IsSteeringReportAvailable() const {
    return MREG_VAL_GET(HMI)->is_driver_hand_torque_valid();
}

float OvrdChassisReportWidget::GetSteeringWheelTorque() const {
    return MREG_VAL_GET(HMI)->driver_hand_torque();
}

// bool OvrdChassisReportWidget::IsGearPosAvailable() const {
//     return MREG_VAL_GET(HMI)->is_gear_pos_valid();
// }

// uint8_t OvrdChassisReportWidget::GetCurrentGear() const {
//     return MREG_VAL_GET(HMI)->gear_pos();
// }

float OvrdChassisReportWidget::GetSteeringWheelAngleVelocity() const {
    return MREG_VAL_GET(HMI)->steering_wheel_angle_gradient();
}

float OvrdChassisReportWidget::GetSteeringWheelAngleByDegree() const {
    return MREG_VAL_GET(HMI)->steering_wheel_angle();
}

bool OvrdChassisReportWidget::IsBrakeReportAvailable() const {
    return MREG_VAL_GET(HMI)->is_brake_pedal_driver_applied_pressure_valid();
}

bool OvrdChassisReportWidget::GetAbsActive() const {
    return MREG_VAL_GET(HMI)->is_abs_active();
}

float OvrdChassisReportWidget::GetThrottlePedalInput() const {
    return MREG_VAL_GET(HMI)->acceleration_actual_position();
}

bool OvrdChassisReportWidget::IsThrottleReportAvailable() const {
    return MREG_VAL_GET(HMI)->is_acceleration_actual_position_valid();
}

float OvrdChassisReportWidget::GetBrakeOutput() const {
    return MREG_VAL_GET(HMI)->brake_pedal_driver_applied_pressure();
}



}// namespace main
}// namespace ep33l
}// namespace mff