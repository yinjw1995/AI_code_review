#include "core_mlog_macro.h"
#include "utils/ovrd_body_report_widget.h"

namespace mff {
namespace ep33l {
namespace main {

bool OvrdBodyReportWidget::CheckIsDriverDoorOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->DrvrDoorOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsFrontPassengerDoorOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtPsngDoorOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsRearLeftDoorOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RLDoorOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsRearRightDoorOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->RRDoorOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsBonnetOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->BntOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsTrunkOpen() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->LdspcOpenSts != 0;
}

bool OvrdBodyReportWidget::CheckIsDriverBeltFasten() const {
    return MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrSbltAtcV == 0x0 && MREG_VAL_GET(MFF_RTE_HighFrequencyCanPdu_Internal)->DrvrSbltAtc == 0x1;
}

uint8_t OvrdBodyReportWidget::GetFrontWiperState() const {
    return MREG_VAL_GET(MFF_RTE_LowFrequencyCanPdu_Internal)->FrtWiperMdSts;
}


}  // namespace main
}  // namespace ep33l
}  // namespace mff