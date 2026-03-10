#pragma once

#include "monitor_define/node_status_define.h"
#include "core_mlog_macro.h"
#include "mff/utils.hpp"
#include "utils/core_common_type.h"

#include <cstdint>
#include <map>
#include <queue>
#include <Eigen/Core>

namespace mff {
namespace ep33l {
namespace main {

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


#define GRAVITY_UNIT 9.80665

// #define SEC_TO_NS int(1e9)

// #define SEC_TO_US int(1e6)

#define NOW_NS (MTIME()->timestamp().ns())

#define NOW_US (MTIME()->timestamp().us())

#define NOW_MS (MTIME()->timestamp().ms())

#define NOW_S (MTIME()->timestamp().sec())

#define NOW_MUNIT mff::utils::ns(MTIME()->timestamp().ns())

// Dutch: why cann't I use maf_interface definition? It is a question to maf_interface...
using RunningMode = ::mff::core::main::RunningMode;
// add extra 127
using FunctionMode = ::mff::core::main::FunctionMode;
using ParkingPlanningMode = MFF_MCORE::ParkingPlanningMode;
using NPRunningMode = MFF_MCORE::NPRunningMode;

enum class CalibrationStatus : uint8_t {
    PLAC = 0,
    CALIBRATED = 1,
    AFTERSALES_AC = 2,
};

enum class NSPReqCmdEnum : uint8_t {
    NONE = 0,
    START = 1,
    PUASE = 2,
    PUASE_WITH_GEAR_P = 3,
    CONTINUE = 4,
    STOP = 5,
    STOP_WITH_GEAR_P = 6,
    STOP_WITH_GEAR_P_STEERING = 7,
    CLOSE = 8,
    ONLY_TURN_OFF_LIGHT = 9,
};

enum class ParkFusionEnvResponseType : uint8_t {
    NONE = 0,
    SAVE = 1,
    RESET = 2,
};

enum class ParkFusionReqType : uint8_t {
    NONE = 0,
    CLEAR_LOCK_SLOT = 1,
    RECOVER_LOCK_SLOT = 2,
};


using MRCType = mff::core::main::MRCType;

using ModuleType = ::mff::core::main::ModuleType;


enum class TargetDirection : uint8_t {
    LEFT = 0,
    RIGHT = 1,
};

enum class ControlCmd : uint8_t {
    STOP = 0,//PAUSE
    START = 1,//RESUME
};

enum class ACERequest : uint8_t {
    /**
     * @brief product-line calibration
     *
     */
    PLAC_CAMERA_START = 1,
    PLAC_CAMERA_CANCEL,
    PLAC_CAMERA_STOP,

    /**
     * @brief online calibration
     *
     */
    ACE_CAMERA_DETECT_START = 20,
    ACE_CAMERA_DETECT_CANCEL,
    ACE_CAMERA_DETECT_STOP,
    ACE_CAMERA_CALIBRATION_START,
    ACE_CAMERA_CALIBRATION_CANCEL,
    ACE_CAMERA_CALIBRATION_STOP,
    ACE_LIDAR_DETECT_START,
    ACE_LIDAR_DETECT_CANCEL,
    ACE_LIDAR_DETECT_STOP,
    ACE_LIDAR_CALIBRATION_START,
    ACE_LIDAR_CALIBRATION_CANCEL,
    ACE_LIDAR_CALIBRATION_STOP,
    ACE_IMU_CALIBRATION_START,
    ACE_IMU_CALIBRATION_CANCEL,
    ACE_IMU_CALIBRATION_STOP,
    ACE_CAMERA_ONLINE_CALIBRATION_START,
    ACE_CAMERA_ONLINE_CALIBRATION_CANCEL,
    ACE_CAMERA_ONLINE_CALIBRATION_STOP ,
    ACE_UPDATE_CALIB_RESULT,

    /**
     * @brief camera service command
     *
     */
    CAMERA_PLAC_IMAGE_GENERATE_START = 50,
    CAMERA_PLAC_IMAGE_GENERATE_CANCEL,
    CAMERA_PLAC_IMAGE_GENERATE_STOP,
};

using DrivingStyle = ::mff::core::main::DrivingStyle;

using StartStop = ::mff::core::main::StartStop;
using LaneChangeDirection = ::mff::core::main::LaneChangeDirection;

using LaneChangeType = ::mff::core::main::LaneChangeType;

using ODDType = MFF_MCORE::ODDType;

using ParkingFusionRequestStatus = MFF_MCORE::ParkingFusionRequestStatus;

const std::map<uint8_t, uint8_t> MSG_PRIOR{
    {0, 0xFF},  {1, 0x72},  {2, 0x72},   {3, 0x71},   {4, 0x72},  {5, 0x8B},  {6, 0x72},
    {7, 0x72},  {8, 0x8B},  {9, 0x72},   {10, 0x8B},  {11, 0x73}, {12, 0x8B}, {13, 0x72},
    {14, 0x8B}, {15, 0x23}, {16, 0x8B},  {17, 0x64},  {18, 0x45}, {19, 0x65}, {20, 0x8B},
    {21, 0x72}, {22, 0x85}, {23, 0x72},  {24, 0x8B},  {25, 0x86}, {26, 0x88}, {27, 0x87},
    {28, 0x89}, {29, 0xFF}, {30, 0x8A},  {31, 0x8B},  {32, 0x8B}, {33, 0x8B}, {34, 0x71},
    {35, 0x8B}, {36, 0x21}, {37, 0x8B},  {38, 0x8B},  {39, 0x71}, {40, 0x32}, {41, 0x84},
    {42, 0x81}, {43, 0x52}, {44, 0x8B},  {45, 0x93},  {46, 0x61}, {47, 0x22}, {48, 0x24},
    {49, 0x92}, {50, 0x21}, {51, 0x67},  {52, 0x68},  {53, 0x72}, {54, 0x51}, {55, 0x61},
    {56, 0x51}, {57, 0x81}, {58, 0x91},  {59, 0x72},  {60, 0x14}, {61, 0x91}, {62, 0x62},
    {63, 0x8B}, {64, 0x86}, {65, 0x8B},  {66, 0x8B},  {67, 0x24}, {68, 0xFF}, {69, 0xFF},
    {70, 0xFF}, {71, 0xFF}, {72, 0x64},  {73, 0x8B},  {74, 0x72}, {75, 0xFF}, {76, 0xFF},
    {77, 0x23}, {78, 0xFF}, {79, 0x8B},  {80, 0xFF},  {81, 0x51}, {82, 0x65}, {83, 0xFF},
    {84, 0xFF}, {85, 0x41}, {86, 0x42},  {87, 0x24},  {88, 0x8C}, {89, 0x82}, {90, 0x43},
    {91, 0x31}, {92, 0x32}, {93, 0x13},  {94, 0x12},  {95, 0x22}, {96, 0xFF}, {97, 0xFF},
    {98, 0x43}, {99, 0x63}, {100, 0x11}, {101, 0x81}, {102, 0x23},{103, 0x65},{104, 0x47},
    {105, 0x8B},{106, 0x8A},{107, 0x48}, {108, 0x8A}, {109, 0x8A},{110, 0x46},{111, 0x45},
    {112, 0x44},{114, 0x8B},{161, 0x48}, {162, 0x5B}, {163, 0X91},{164, 0xA4},{165, 0x72},
    {170, 0x69},{174, 0x51},{176, 0x24},{178, 0x6A},{179, 0x6A}, {187, 0x6A}, {188, 0x6A}, 
    {189, 0x72},{190, 0x72},{191, 0x72},{195, 0x72},{199, 0x72}, {202, 0x72},{205, 0x8B}, 
    {206, 0x52},{245, 0xE2},{226, 0xE2},{248,0x34}};
    

enum class AiParkingSts : uint8_t {
    AIPARKNG_STS_0_OFF = 0X0,
    AIPARKNG_STS_1_PARKING_DISABLE = 0X1,
    AIPARKNG_STS_2_PARKING_JUDGING = 0X2,
    AIPARKNG_STS_3_SUMMON_DISABLE = 0X3,
    AIPARKNG_STS_4_SUMMON_JUDGING = 0X4,
    AIPARKNG_STS_5_MAP_BUILDING = 0X5,
    AIPARKNG_STS_6_REMEMBER_PARK_IN_MATCHING = 0X6,
    AIPARKNG_STS_7_LINE_MOVING = 0X7,
    AIPARKNG_STS_8_LINE_MOVE_PAUSING = 0X8,
    AIPARKNG_STS_9_REMEMBER_PARKING_IN = 0X9,
    AIPARKNG_STS_10_MANUAL_PARKING_IN_SCANNING_PARKING_FICM = 0XA,
    AIPARKNG_STS_11_MANUAL_PARKING_IN_SCANNING_PARKING_IPK = 0XB,
    AIPARKNG_STS_12_SUMMONING = 0XC,
    AIPARKNG_STS_13_SUMMON_PAUSING = 0XD,
    AIPARKNG_STS_14_REMEMBER_PARK_IN_PAUSING = 0XE,
    AIPARKNG_STS_15_REMEMBER_PARKING_OUT = 0XF,
    AIPARKNG_STS_17_REMEMBER_PARK_OUT_PAUSING = 0X11,
    AIPARKNG_STS_18_PARKING_IN_SCANNING_FICM = 0X12,
    AIPARKNG_STS_19_PARKING_IN_SCANNING_APP = 0X13,
    AIPARKNG_STS_20_PARKING_IN_SCAN_PAUSING = 0X14,
    AIPARKNG_STS_21_PARKING_IN_SPACE_CONFIRMING = 0X15,
    AIPARKNG_STS_22_PARKING_IN_PARKING_FICM = 0X16,
    AIPARKNG_STS_23_PARKING_IN_PARKING_APP = 0X17,
    AIPARKNG_STS_24_PARKING_IN_PARK_PAUSING = 0X18,
    AIPARKNG_STS_25_PARKING_OUT_PARKING_FICM = 0X19,
    AIPARKNG_STS_26_PARKING_OUT_PARKING_APP = 0X1A,
    AIPARKNG_STS_27_PARKING_OUT_PAUSING = 0X1B,
    AIPARKNG_STS_28_PARKING_OUT_PARKING_KEY = 0X1C,
    AIPARKNG_STS_29_PARKING_IN_PARKING_KEY = 0X1D,
    AIPARKNG_STS_30_REMEMBER_PARK_IN_SPACE_CONFIRMING = 0X1E,
    AIPARKNG_STS_31_OTHER_FUNCTION_CONFLICTG = 0X1F,
    AIPARKNG_STS_33_AVPMAP_LOADING = 0X21,
    AIPARKNG_STS_34_AVPCRUSING = 0X22,
    AIPARKNG_STS_35_AVPARK_NAVING = 0X23,
    AIPARKNG_STS_36_AVPARK_NAV_PAUSING = 0X24,
    AIPARKNG_STS_37_AVPARKING = 0X25,
    AIPARKNG_STS_38_AVPARK_PAUSING = 0X26,
    AIPARKNG_STS_39_AVPARKINGOUT = 0X27,
    AIPARKNG_STS_40_AVPARKOUT_PAUSING = 0X28,
    AIPARKNG_STS_41_APA_PARKOUT_PREACTIVE = 0X29,
    AIPARKNG_STS_42_SUSPEND = 0X2A,
    AIPARKNG_STS_43_MANUAL_DRIVING_CONFIRMING = 0X2B,
    AIPARKNG_STS_44_CONFIRMING_MOBILE = 0X2C,
    AIPARKNG_STS_45_PARKING_STANDBY = 0X2D,
    AIPARKNG_STS_46_SVP_STANDBY = 0X2E,
    AIPARKNG_STS_47_SVP_FAILURE = 0X2F,
    AIPARKNG_STS_49_LOCALIZED = 0X31,
    AIPARKNG_STS_50_MANUAL_DRIVING = 0X32,
    AIPARKNG_STS_51_SVP_SUSPEND = 0X33,
    AIPARKNG_STS_52_SVP_COMPLETE = 0X34,
    AIPARKNG_STS_53_LVP_STANDBY = 0X35,
    AIPARKNG_STS_54_LVP_PREACTIVE = 0X36,
    AIPARKNG_STS_55_LVP_PARKING_PREACTIVE = 0X37,
    AIPARKNG_STS_56_LVP_CRUISING = 0X38,
    AIPARKNG_STS_57_LVP_SUSPEND = 0X39,
    AIPARKNG_STS_58_LVP_COMPLETE = 0X3A,
    AIPARKNG_STS_59_MAP_BUILDING_COMPLETE = 0X3B,
    AIPARKNG_STS_60_MAP_BUILDING_FAILURE = 0X3C,
    AIPARKNG_STS_61_MAP_CHECK = 0X3D,
    AIPARKNG_STS_62_PARKING_MAP_BUILDING_COMPLETE = 0X3E,
    AIPARKNG_STS_63_PARKOUT_MAP_BUILDING_COMPLETE = 0X3F,
    AIPARKNG_STS_64_PARKOUT_MAP_BUILDING = 0X40,
    AIPARKNG_STS_65_SVP_FAILURE = 0X41,
    AIPARKNG_STS_66_LVP_FAILURE = 0X42,
    AIPARKNG_STS_67_AVP_PARKIN_PREACTIVE = 0X43,
    AIPARKNG_STS_68_AVP_PARKOUT_PREACTIVE = 0X44,
    AIPARKNG_STS_69_LVP_REMEMBER_PARKINGIN = 0X45,
    AIPARKNG_STS_70_ULTRAFAST_MAPPING_PHASE_1 = 0X46,
    AIPARKNG_STS_71_ULTRAFAST_MAPPING_PHASE_2 = 0X47,
    AIPARKNG_STS_72_ULTRAFAST_MAPPING_PHASE_3 = 0X48,
    AIPARKNG_STS_73_ULTRAFAST_MAPPING_PHASE_4 = 0X49,
    AIPARKNG_STS_74_ULTRAFAST_MAPPING_PHASE_5 = 0X4A,
    AIPARKNG_STS_75_PARKING_IN_PARK_PAUSING_APP = 0X4B,
    AIPARKNG_STS_76_SUSPEND_APP = 0X4C,
    AIPARKNG_STS_92_NSP_CONFIRMING = 0X5C,
    AIPARKNG_STS_93_NSP_ACTIVATED =0X5D,
    AIPARKNG_STS_94_NSP_PAUSED =0X5E,
    AIPARKNG_STS_95_NSP_JUDGING_PAUSE =0X5F,
    AIPARKNG_STS_96_DIY_Scaning =0X60,
    AIPARKNG_STS_97_DIY_Confirming =0X61,
};

enum class AIParkngWarningMsg : uint32_t {
    AIPARKNG_DSP_0_NO_DISPLAY = 0X0,
    AIPARKNG_DSP_1_BRAKE_PEDAL_STEP_DOWN_ARTIFICIALLY_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE =
        0X1,
    AIPARKNG_DSP_2_SELF_TEST_TIMEOUT_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X2,
    AIPARKNG_DSP_3_FLAMEOUT_TIMEOUT_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X3,
    AIPARKNG_DSP_4_BLUETOOTHDISCONNECTED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X4,
    AIPARKNG_DSP_5_INTELLIGENT_CALLING_CAR_COMPLETED = 0X5,
    AIPARKNG_DSP_6_ELECTRIC_LOCK_COMPLETED = 0X6,
    AIPARKNG_DSP_7_FAILED_LOCK_CAR_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X7,
    AIPARKNG_DSP_8_VEHICLE_SELF_TEST_FAILURE_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X8,
    AIPARKNG_DSP_9_FLAMEOUT_FAILED_AUTO_PARKING_HAS_EXITED_TAKE_OVER_PLEASE = 0X9,
    AIPARKNG_DSP_A_AUTO_PARKING_HAS_STOPPED = 0XA,
    AIPARKNG_DSP_B_FAILED_TO_CANCEL_AUTO_PARKING_TRY_AGAIN_OR_TAKE_OVER = 0XB,
    AIPARKNG_DSP_C_SYSTEM_FAILED_AUTO_PARKING_CANCEL = 0XC,
    AIPARKNG_DSP_D_NOT_USE_ON_PUBLIC_ROAD_TAKE_OVER_PLEASE = 0XD,
    AIPARKNG_DSP_E_WIRELESS_CHARGINGLOCATION_IS_SELECTED__PLEASE_SLOW_DOWN_AND_STOP = 0XE,
    AIPARKNG_DSP_F_SYSTEM_TIME_OUT_AUTO_PARKING_CANCEL = 0XF,

    AIPARKNG_DSP_10_AUTO_PARKING_IS_SUSPENDED_PRESS_BUTTON_TO_CONTIUNE_OR_SELECTAPPTO_CONTINUE_PARKING_IN =
        0X10,
    AIPARKNG_DSP_11_STEERING_WHEEL_INTERVENE_AUTO_PARKING_CANCEL = 0X11,
    AIPARKNG_DSP_12_GAS_PEDAL_IS_PRESSED_AUTO_PARKING_CANCEL = 0X12,
    AIPARKNG_DSP_13_SHEFT_LEVEL_INTERVENE_AUTO_PARKING_CANCEL = 0X13,
    AIPARKNG_DSP_14_FINDA_PARKING_SPACE_DECELERATE_TO_STOP_PLEASE = 0X14,
    AIPARKNG_DSP_15_PARKING_DISTANCE_IS_BEYOND_LIMITATION_AUTO_PARKING_CANCEL = 0X15,
    AIPARKNG_DSP_16_NUMBER_OF_ADJUSTMENTS_EXCEEDS_LIMITATION_AUTO_PARKING_CANCEL = 0X16,
    AIPARKNG_DSP_17_AUTO_PARKING_RESPONDS_TO_ACCELERATION_DECELERATE_TOBELOW15KPH = 0X17,
    AIPARKNG_DSP_18_VEHICLE_SPEED_HIGH_AUTO_PARKING_CANCEL = 0X18,
    AIPARKNG_DSP_19_DOORS_OR_HOOD_OR_TRUNKLID_IS_OPEN_AUTO_PARKING_CANCEL = 0X19,
    AIPARKNG_DSP_1A_TRUNK_IS_OPEN_AUTO_PARKING_CANCEL = 0X1A,
    AIPARKNG_DSP_1B_HOOD_IS_OPEN_AUTO_PARKING_CANCEL = 0X1B,
    AIPARKNG_DSP_1C_APARKING_SPACE_IS_FOUND_SELECT_ONE_OR_STOP_PLEASE = 0X1C,
    AIPARKNG_DSP_1D_PRESS_TO_START_PARKING_OR_GET_OFF_INPGEAR_TO_SELECTAPPOR_KEY_TO_CONTINUE_PARKING_IN =
        0X1D,
    AIPARKNG_DSP_1E_SEARCH_FOR_PARKING_SPACE_IN_STRAIGHT_LINE_SURROUNDING_ENVIRONMENT_CAREFULLY =
        0X1E,
    AIPARKNG_DSP_1F_SEARCH_FOR_PARKING_SPACE_SURROUNDING_ENVIRONMENT_CAREFULLY = 0X1F,

    AIPARKNG_DSP_21_AUTO_PARKING_FINISH = 0X21,
    AIPARKNG_DSP_22_AUTO_PARKING_CANCEL_TAKE_OVER_PLEASE = 0X22,
    AIPARKNG_DSP_23_VEHICLE_SPEED_EXCEED_DRIVING_RANGE_TAKE_OVER_PLEASE = 0X23,
    AIPARKNG_DSP_24_INTELLIGENT_PARKING_SURROUNDING_ENVIRONMENT_CAREFULLY = 0X24,
    AIPARKNG_DSP_25_RELEASE_BRAKE_PEDAL_AND_AUTO_PARKING_CONTINUE = 0X25,
    AIPARKNG_DSP_26_CHARGER_ISCHARGING_AUTO_PARKING_CANCEL = 0X26,
    AIPARKNG_DSP_27_EXTERIOR_MIRROR_IS_ABNORMAL_TAKE_OVER_PLEASE = 0X27,
    AIPARKNG_DSP_28_CAMERA_IS_BLOCKED_TAKE_OVER_PLEASE = 0X28,
    AIPARKNG_DSP_29_ENVIRONMENT_IS_ABNORMAL_TAKE_OVER_PLEASE = 0X29,
    AIPARKNG_DSP_2A_ENCOUNTERING_OBSTACLES_PARKING_IS_SUSPENDED = 0X2A,
    AIPARKNG_DSP_2B_AUTOMATIC_REVERSING_TO_SEARCH_FOR_PARKING_SPACE_TO_BE_UPGRADED = 0X2B,
    AIPARKNG_DSP_2C_DOOR_IS_OPEN = 0X2C,
    AIPARKNG_DSP_2D_POWER_BUTTON_IS_PRESSED_AUTO_PARKING_CANCEL = 0X2D,
    AIPARKNG_DSP_2E_OBSTACLES_IN_PARKING_SPACE_CHANGE_ONE_PLEASE = 0X2E,
    AIPARKNG_DSP_2F_VEHICLE_SPEED_HIGH = 0X2F,

    AIPARKNG_DSP_30_STEERING_WHEEL_INTERVENE_AUTO_PARKING_PAUSED = 0X30,
    AIPARKNG_DSP_31_PRESS_TO_START_PARKING_OR_GET_OFF_TO_SELECTAPPOR_KEY_TO_CONTINUE_PARKING_IN =
        0X31,
    AIPARKNG_DSP_32_OBSTACLES_IN_THE_TARGET_PARKING_SPACE__REMOVE = 0X32,
    AIPARKNG_DSP_33_METAL_REMOVED_PARKING_IN = 0X33,
    AIPARKNG_DSP_34_PLEASE_HANGPGEAR = 0X34,
    AIPARKNG_DSP_35_WAIT_MAP_FILE_UPGRADE_COMPLETED = 0X35,
    AIPARKNG_DSP_36_WAIT_APP_UPGRADE_COMPLETED = 0X36,
    AIPARKNG_DSP_37_VEHICLE_IS_START = 0X37,
    AIPARKNG_DSP_38_AIRBAG_IS_EXPANDED_AUTO_PARKING_UNAVAILABLE = 0X38,
    AIPARKNG_DSP_39_TIRE_PRESURE_INORMAL_AUTO_PARKING_UNAVAILABLE = 0X39,
    AIPARKNG_DSP_3A_FINDING_PARKING_SPACE_PLEASE_RELEASE_BUTTON = 0X3A,
    AIPARKNG_DSP_3B_WHETHER_PARKING_IN_SELECTED_PARKING_SPACE = 0X3B,
    AIPARKNG_DSP_3C_LONG_PRESS_AND_SEARCHING = 0X3C,
    AIPARKNG_DSP_3D_ABNORMAL_ENVIRONMENT__FUNCTION_EXIT = 0X3D,
    AIPARKNG_DSP_3E_STEERING_WHEEL_TURNED_ARTIFICIALLY_TAKE_OVER = 0X3E,
    AIPARKNG_DSP_3F_VEHICLE_SLOW_DOWN_AND_STOP__PLEASE_RELEASE_ACCELERATOR_PEDAL = 0X3F,

    AIPARKNG_DSP_40_LONG_PRESS_BUTTON_TO_CONTINUE_PARK_IN = 0X40,
    AIPARKNG_DSP_41_APFUNCTION_PAUSING_PRESS_THE_BUTTON_TO_CONTINUE = 0X41,
    AIPARKNG_DSP_42_APFUNCTION_PAUSING_PRESS_CONTINUE_BUTTON_TO_CONTINUE = 0X42,
    AIPARKNG_DSP_43_EXECUTING_REMOTE_CAR_MOVING_PLEASE_SET_WHEEL_ANGLE_AND_MOVING_DIRECITON_THEN_LONG_PRESS_THE_BUTTON =
        0X43,
    AIPARKNG_DSP_44_EXECUTINGAPFUNCTION_BE_AWARE_OF_SURROUNDINGS = 0X44,
    AIPARKNG_DSP_45_REMOTE_CAR_MOVING_PAUSING_LONG_PRESS_THE_BUTTON_TO_CONTINUE = 0X45,
    AIPARKNG_DSP_46_THE_WHEELS_HAS_CORRECTED_UP = 0X46,
    AIPARKNG_DSP_47_PARKING_IN_FAILED_DOUWANT_TO_CONTINUE_SEARCH_PARKING_SPACE = 0X47,
    AIPARKNG_DSP_48_THERE_AREXXXLEFT_PATH_LEARNING_DISTANCE = 0X48,
    AIPARKNG_DSP_49_NO_LEFT_PATH_LEARNING_DISTANCE_AND_OUT_OF_LIMIT_LEARNING_FAILED = 0X49,
    AIPARKNG_DSP_4A_SHOWING_OBJECT_DURING_SPACE_SEARCHING = 0X4A,
    AIPARKNG_DSP_4B_SHOWING_SPACE_INFORMATION_DURING_SPACE_SEARCHING = 0X4B,
    AIPARKNG_DSP_4C_INTELLIGENT_MAP_ESTABLISHING = 0X4C,
    AIPARKNG_DSP_4D_INTELLIGENT_MAP_ESTABLISHED = 0X4D,
    AIPARKNG_DSP_4E_LOCALIZATION_INITIALIZED = 0X4E,
    AIPARKNG_DSP_4F_INITIALIZATON_FAILURE_PLEASE_DRIVE_THE_CAR_TO_START_POINT_OF_ESTABLISHED_PATH =
        0X4F,

    AIPARKNG_DSP_50_PARKING_TO_THAT_DIRECTION_IS_DIFFICULT_PLEASE_CHANGE_ANOTHER_DIRECTION = 0X50,
    AIPARKNG_DSP_51_CAR_DEVIATING_THE_PLANNING_PATH_PLEASE_SET_CAR_STRAIGHT = 0X51,
    AIPARKNG_DSP_52_NO_ENOUGH_SPACE_AHEAD_ADJUSTING_CAR_AUTOMATICALLY = 0X52,
    AIPARKNG_DSP_53_FUNCTION_DEGRADED_TO_MANUL_DRIVING_BECAUSE_OF_SYSTEM_TIME_OUT = 0X53,
    AIPARKNG_DSP_54_AVPPARKING_LOT_EXISTING_AROUND_THE_DESTINATION = 0X54,
    AIPARKNG_DSP_55_PLEASE_DRIVE_THE_CAR_TO_SPECIFIED_LOCATION = 0X55,
    AIPARKNG_DSP_56_PLEASE_PUT_INTO_GEARPAND_GET_DOWN = 0X56,
    AIPARKNG_DSP_57_CAR_HAS_ARRIVED_AT_THE_MEETING_SPOT_PLEASE_TAKE_OVER = 0X57,
    AIPARKNG_DSP_58_UNABLE_TO_PASS_PLEASE_TAKE_OVER = 0X58,
    AIPARKNG_DSP_59_MAP_VERSION_MISMATCHING_PLEASE_UPDATE_MAP_VERSION = 0X59,
    AIPARKNG_DSP_5A_PATH_LOCATION_LOST_PLEASE_TAKE_OVER = 0X5A,
    AIPARKNG_DSP_5B_VIDEO_CHANNEL_OCCUPIED_CANNOT_OPEN360SORROUNDED_VIEW = 0X5B,
    AIPARKNG_DSP_5C_CONNECTION_DISCONNECT_PLEASE_TAKE_OVER = 0X5C,
    AIPARKNG_DSP_5D_IF_SETTING_CAR_SPOT_FIRST_STOP_THE_CAR_AND_THEN_SETTING_THE_SPOT = 0X5D,
    AIPARKNG_DSP_5E_MAP_DOWNLOADING = 0X5E,
    AIPARKNG_DSP_5F_POSITION_INITIALIZATION_FAILED = 0X5F,

    AIPARKNG_DSP_60_PLEASE_PUT_INTO_GEAR_P_AND_GET_DOWN_WITH_THE_MOBILE_PHONE_TO_CONNECT_THE_VEHICLE =
        0X60,
    AIPARKNG_DSP_61_PLEASE_PUT_INTO_GEAR_P_AND_GET_DOWN_WITH_THE_MOBILE_PHONE_TO_CONNECT_THE_VEHICLE =
        0X61,  // duplicated
    AIPARKNG_DSP_62_AVP_FUNCTION_FINISHED = 0X62,
    AIPARKNG_DSP_63_AVP_FUNCTION_FAILED = 0X63,
    AIPARKNG_DSP_64_THE_FUNCTION_QUIT = 0X64,
    AIPARKNG_DSP_65_THE_INTERNET_DISABLE = 0X65,
    AIPARKNG_DSP_66_TIMEOUT = 0X66,
    AIPARKNG_DSP_67_MAP_DOWNLOADING_FAILED = 0X67,
    AIPARKNG_DSP_68_PLEASE_MAKE_SURE_THAT_YOU_HAVE_PARKED_IN_THE_STORAGE_SPACE_AND_KEEP_THE_VEHICLE_STATIONARY_FOR_3_SECONDS =
        0X68,
    AIPARKNG_DSP_69_INTELLIGENT_MAP_BUILDING_FAILED = 0X69,
    AIPARKNG_DSP_6A_SPEED_IS_TOO_HIGH_THE_INTELLIGENT_DRIVING_FUNCTION_EXITS = 0X6A,
    AIPARKNG_DSP_6B_THE_LEARNING_PATH_HAS_REACHED_150_METERS = 0X6B,
    AIPARKNG_DSP_6C_THE_PARKING_IN_MAP_HAS_SUCCEED_AND_THE_PARKING_OUT_MAP_HAS_FAILED = 0X6C,
    AIPARKNG_DSP_6D_THE_PARKING_IN_MAP_HAS_FAILED_AND_THE_PARKING_OUT_MAP_HAS_SUCCEED = 0X6D,
    AIPARKNG_DSP_6E_THE_MAP_IS_BEING_GENERATED_THE_USER_CAN_LEAVE_NORMALLY_AND_THE_POWER_WILL_BE_AUTOMATICALLY_POWERED_OFF_AFTER_COMPLETION =
        0X6E,
    
    AIPARKNG_DSP_71_PLS_CHANGE_OTH_SPC = 0x71,
    AIPARKNG_DSP_72_PLS_CHANGE_OTH_SPC = 0x72,
    AIPARKNG_DSP_75_BRAKE_PLEASE_TAKE_OVER = 0x75,
    AIPARKNG_DSP_76_BELT_RLEASE_PLEASE_TAKE_OVER = 0x76,
    AIPARKNG_DSP_77_SPCNOTSTS_OTHER_SPC_RCONMD = 0x77,
    AIPARKNG_DSP_78_BE_AWARE_OF_SURROUNDING = 0x78,
    AIPARKNG_DSP_79_PAY_ATTENTION_TO_THE_COLLISIONRISK_PLEASE = 0X79,
    AIPARKNG_DSP_80_PARKOUT_BY_YOURSELF_PLEASE = 0X80,
    AIPARKNG_DSP_84_ODD_ENV_NOT_ENABLE = 0X84,
    AIPARKNG_DSP_85_SLIP_WARNING = 0X85,
    AIPARKNG_DSP_89_RESERVED = 0x89,
    AIPARKNG_DSP_8A_RESERVED = 0x8A,
    AIPARKNG_DSP_92_RADS_PARKING_IN = 0X92,
    AIPARKNG_DSP_93_RADS_START_CRUISING = 0X93,
    AIPARKNG_DSP_94_RADS_COMING_TO_END = 0X94,
    AIPARKNG_DSP_95_RADS_FINISHED = 0X95,
    AIPARKNG_DSP_96_RADS_FAILED = 0X96,
    AIPARKNG_DSP_A1_RESERVED = 0xA1,
    AIPARKNG_DSP_C0_RESERVED = 0xC0,
    AIPARKNG_DSP_C1_RESERVED = 0xC1,
    AIParkngDsp_213__0xD5_Reserved = 0xD5,
    
};

enum class PSL_FunctionStatus : uint8_t{
    PSL_FunctionStatus_0_None = 0x0,
    PSL_FunctionStatus_1_Standby = 0x1,
    PSL_FunctionStatus_2_Search = 0x2,
    PSL_FunctionStatus_3_Guidance = 0x3,
    PSL_FunctionStatus_4_Failure = 0x4,
};

enum class PSL_ParkingSlotID_Selected: uint8_t{
    PSL_ParkingSlotID_Selected_0_No_Space = 0x0,
    PSL_ParkingSlotID_Selected_1_ParkingSlotID01 = 0x1,
    PSL_ParkingSlotID_Selected_2_ParkingSlotID02 = 0x2,
    PSL_ParkingSlotID_Selected_3_ParkingSlotID03 = 0x3,
    PSL_ParkingSlotID_Selected_4_ParkingSlotID04 = 0x4,
    PSL_ParkingSlotID_Selected_5_ParkingSlotID05 = 0x5,
    PSL_ParkingSlotID_Selected_6_ParkingSlotID06 = 0x6,
    PSL_ParkingSlotID_Selected_7_ParkingSlotID07 = 0x7,
    PSL_ParkingSlotID_Selected_8_ParkingSlotID08 = 0x8,
    PSL_ParkingSlotID_Selected_F_Invalid = 0xF,
};

enum class PAS_FunctionRequest: uint8_t{
    PAS_FunctionRequest_0_Off = 0x0,
    PAS_FunctionRequest_1_On = 0x1,
};

enum class AIPilotSysStsCoding: uint8_t{
    AIPilotSysSts_0_Off = 0x0,
    AIPilotSysSts_1_ACCStandBy = 0x1,
    AIPilotSysSts_2_PilotReady = 0x2,
    AIPilotSysSts_3_ACCControl = 0x3,
    AIPilotSysSts_4_PilotActive = 0x4,
    AIPilotSysSts_5_PilotDegradation = 0x5,
    AIPilotSysSts_6_PilotOverride = 0x6,
    AIPilotSysSts_7_NOAActive = 0x7,
    AIPilotSysSts_8_NOAOverride = 0x8,
    AIPilotSysSts_9_MRC = 0x9,
    AIPilotSysSts_10_Forbidden = 0xA,
    AIPilotSysSts_11_SPReady = 0xB,
    AIPilotSysSts_12_SPActiveNOA = 0xC,
    AIPilotSysSts_13_SPActive = 0xD,
    AIPilotSysSts_14_SPOverrideNOA = 0xE,
    AIPilotSysSts_15_SPOverride = 0xF,
};

enum class ErrorType : uint8_t {
    HANDS_OFF = 0,
    LOW_LEVEL_EYES_OFF = 1,
    MIDDLE_LEVEL_EYES_OFF = 2,
    HIGH_LEVEL_EYES_OFF = 3,
    HOD_DMS_ERROR = 4,
};

enum class CameraStatusType : uint16_t {
    OK = 0,
    LOCK_LOST,
    DRIVER_ERROR,
    FRAME_LOSS,
    DELAY,
    HARDWARE_CHANGED,
    CALIB_LOST,
    INIT_FAIL,
    SEDERS_LOCK,
    FAULT,
    ISP_ERROR,
    EMB_DATA_PARSE_ERROR,
    CALIB_FILE_CRC_ERROR
};

enum class CameraCalibStatusType : uint8_t {
    OK = 0,
    NOT_CALIBRATED,
    CALIBRATION_FAILED,
};

using APAFunctionState = mff::core::main::hmi_node::APAFunctionState;
using LPNPFunctionState = mff::core::main::hmi_node::LPNPFunctionState;

using ParkingMode = ::mff::core::main::ParkingMode;
using ApaMode = ::mff::core::main::ApaMode;
using ParkingPlanningMode = ::mff::core::main::ParkingPlanningMode;

using LPNPParkingSpaceStatus = ::mff::core::main::LPNPParkingSpaceStatus;

enum class CameraFailsafeType : uint16_t {
    OK = 0,
    OVER_BRIGHTNESS,
    OVER_DARKNESS,
    FULL_BLOCKAGE,
    WATER_BLOCKAGE,
    DIRTY_BLOCKAGE,
    OUT_OF_CALIBRATION,
    HEAVY_BLUR,
    FAILSAFE_OTHERS,
    DAZZLE_LIGHT,
    CAMERA_OBSTRUCTION,
    FRAME_RATE_ABNORMAL,
    FRAME_FREEZE,
    FRAME_TEARING,
    FRAME_OVEREXPOSURE,
    FRAME_UNDEREXPOSURE,
};

enum class CarType : uint8_t{
    S11L = 0,       // B车M0 M1 X1
    P11L = 1,       // A-mce M1 M2 X1 M3
    S12L = 2,       // C车 M0 P1 M1 X1 X2
    P12L = 3,       // D车 M0
    X22L = 4,       // E车

};

enum class SDRouteSource : uint8_t {
    CAR_HMI = 0,          // 车机
    DEV_PAD               // pad
};

typedef struct {
    bool over_brightness = false;
    bool over_darkness = false;
    bool full_blockage = false;
    bool water_blockage = false;
    bool dirty_blockage = false;
    bool out_of_calibration = false;
    bool heavy_blur = false;
    bool others = false;
    bool dazzle_light = false;
    bool warning_switch = false;
} ImageFailsafeSwitch;

typedef struct {
    bool AccSetSpd = false;
    bool phylightfuc = false;
    bool startstop_reminder = false;
    bool start_reminder_ddld = false;
    bool ELK_SolidLine = false;
} FFFCloudConfig;

typedef struct {
    uint8_t Trfclghtfnswsts = 0;
    uint8_t pre_Trfclghtfnswsts = 0;
    uint8_t navi_direction = 0;
    int planning_direction = -1; //0:straight 1:left 2:right  4:turn_back, -1:no_direction
    float distance_to_stop_line = 1000.0;
    uint8_t straight_light_status = 255;
    uint8_t left_light_status = 255;
    uint8_t right_light_status = 255;
    uint8_t current_direction_light_status = 255;
    uint8_t pre_direction_light_status = 255;
    bool green_light_is_about_over = false;
    double green_light_turns_timestamp_ms = 0.0;
    bool is_stop_line_red = false;
    double traffic_light_blocked_timestamp_ms = 0.0;
    maf_landmark::TrackId stop_line_id;
    bool is_traffic_light_blocked = false;
    bool is_traffic_light_blocked_overtime = false;
    uint8_t start_stop_reminder_quitcp = 0;
    uint8_t start_stop_reminder_braking_msg_flag = 0;
    uint64_t yellow_light_start_timestamp_ns = 0;
    bool user_override_before_stopline = false;
    uint8_t is_vehicle_stationary_status = 255;
    uint8_t is_over_speed_status = 255;
    uint8_t is_traffic_light_occlusion = 0;
    uint8_t forcestopflag = 0;
    uint8_t pre_warning_type = 0;
} StartStopReminderReport;

typedef struct {
    uint64_t adas_timestamp_ns;
    bool ihc_available;
    uint8_t ihc_highbeam_on;
    uint8_t ihc_highbeam_score;
} AdasPerceptionReport;

typedef struct {
    bool hod_error_in_active = false;
    uint64_t hod_error_start_timestamp_ns = 0;
    bool hod_error_sent_msg = false;
    bool hod_error_need_quit = false;
    uint8_t hod_error_msg_count = 0;
}HODErrorReport;

typedef struct {
    uint64_t wiper_report_timestamp_ns;
    uint8_t front_wiper_state;
} BodyReport;

//CE_10 0:no lidar, 1: one lidar, 2: 2 lidar
//CE_11 0: Coil spring, 1: air suspension
//CE_14 1: acar, 2: bcar, 3: amce, 4: ccar, 5: dcar
typedef struct {
    uint16_t CE_09 = 0;
    uint16_t CE_10 = 0;
    uint16_t CE_11 = 0;
    uint16_t CE_12 = 0;
    uint16_t CE_13 = 0;
    uint16_t CE_14 = 0;
    uint16_t CE_15 = 0;
    uint16_t CE_16 = 0;
    uint16_t CE_17 = 0;
    uint16_t CE_18 = 0;
    uint32_t CE_19 = 0;
    uint32_t CE_1A = 0;
    uint32_t CE_1B = 0;
    uint16_t CE_20 = 0;
    bool load_sucess = false;
}VehicleVariantConfiguration;
typedef struct CameraStatus{
    CameraStatusType function_status;
    CameraCalibStatusType calib_status;
    CameraFailsafeType failsafe_status;
    static ImageFailsafeSwitch image_failsafe_switch;
    double framesync_error_timestamp_s;
    double failsafe_nok_timestamp_s;
    // bit0: 0x0001: lock lost
    // bit1: 0x0002: driver_error
    // bit2: 0x0004: frame_loss
    // bit3: 0x0008: delay
    // bit4: 0x0010: init_fail
    // bit5: 0x0020: seders_lock
    // bit6: 0x0040: other_fault_for_maf
    // bit7: 0x0080: h264_encode_error //h264 only for data-collection, not for maf
    // bit8: 0x0100: camera_sensor_failsafe
    uint16_t camera_bit_status;
    std::string failsafe_20_frameswarning;

    bool IsFunctionStatusOK() const { return function_status == CameraStatusType::OK; };

    bool IsCalibStatusOK() const { return calib_status == CameraCalibStatusType::OK; };

    bool IsFailsafeStatusOK()const{
        bool failsafe_status_check = true;
        if ((failsafe_status == CameraFailsafeType::OVER_BRIGHTNESS &&
             image_failsafe_switch.over_brightness) ||
            (failsafe_status == CameraFailsafeType::OVER_DARKNESS &&
             image_failsafe_switch.over_darkness) ||
            (failsafe_status == CameraFailsafeType::FULL_BLOCKAGE &&
             image_failsafe_switch.full_blockage) ||
            (failsafe_status == CameraFailsafeType::WATER_BLOCKAGE &&
             image_failsafe_switch.water_blockage) ||
            (failsafe_status == CameraFailsafeType::DIRTY_BLOCKAGE &&
             image_failsafe_switch.dirty_blockage) ||
            (failsafe_status == CameraFailsafeType::OUT_OF_CALIBRATION &&
             image_failsafe_switch.out_of_calibration) ||
            (failsafe_status == CameraFailsafeType::HEAVY_BLUR &&
             image_failsafe_switch.heavy_blur) ||
            (failsafe_status == CameraFailsafeType::FAILSAFE_OTHERS &&
             image_failsafe_switch.others) ||
            (failsafe_status == CameraFailsafeType::DAZZLE_LIGHT &&
             image_failsafe_switch.dazzle_light)) {
            failsafe_status_check = false;
        }
        return failsafe_status_check;
    };
    
    bool IsFailsafeReady()const{
        bool failsafe_status_check = true;
        if ((failsafe_status == CameraFailsafeType::FULL_BLOCKAGE &&
             image_failsafe_switch.full_blockage) ||
            (failsafe_status == CameraFailsafeType::WATER_BLOCKAGE &&
             image_failsafe_switch.water_blockage) ||
            (failsafe_status == CameraFailsafeType::DIRTY_BLOCKAGE &&
             image_failsafe_switch.dirty_blockage)) {
            failsafe_status_check = false;
        }
        return failsafe_status_check;
    };

    bool IsReady() const { return IsFunctionStatusOK(); };

    bool IsHardwareOK() const { return IsFunctionStatusOK() && IsCalibStatusOK(); };

    bool IsFullyOK() const {
        return IsFunctionStatusOK() && IsCalibStatusOK() && IsFailsafeStatusOK();
    };

    uint8_t ToExternalCode() const {
        // 1 : too bright; 2: too dark; 3. rain; 4. dirty
        if (calib_status == CameraCalibStatusType::CALIBRATION_FAILED) {
            // calibration failed
            return 7;
        } else if (calib_status != CameraCalibStatusType::OK) {
            // no calibration
            return 6;
        } else if (function_status != CameraStatusType::OK) {
            // fault
            return 5;
        } else if (failsafe_status == CameraFailsafeType::OVER_BRIGHTNESS &&
                   image_failsafe_switch.over_brightness) {
            return 1;
        } else if (failsafe_status == CameraFailsafeType::OVER_DARKNESS &&
                   image_failsafe_switch.over_darkness) {
            return 2;
        } else if (failsafe_status == CameraFailsafeType::WATER_BLOCKAGE &&
                   image_failsafe_switch.water_blockage) {
            return 3;
        } else if ((failsafe_status == CameraFailsafeType::FULL_BLOCKAGE &&
                    image_failsafe_switch.full_blockage) ||
                   (failsafe_status == CameraFailsafeType::DIRTY_BLOCKAGE &&
                    image_failsafe_switch.dirty_blockage) ||
                   (failsafe_status == CameraFailsafeType::HEAVY_BLUR &&
                    image_failsafe_switch.heavy_blur) ||
                   (failsafe_status == CameraFailsafeType::FAILSAFE_OTHERS &&
                    image_failsafe_switch.others) ||
                   (failsafe_status == CameraFailsafeType::DAZZLE_LIGHT &&
                    image_failsafe_switch.dazzle_light)) {
            return 4;
        } else {
            // normal
            return 0;
        }
    };
    uint64_t ToInt() const {
        uint64_t failsafe_code = 0;
        if ((failsafe_status == CameraFailsafeType::OVER_BRIGHTNESS &&
             image_failsafe_switch.over_brightness) ||
            (failsafe_status == CameraFailsafeType::OVER_DARKNESS &&
             image_failsafe_switch.over_darkness) ||
            (failsafe_status == CameraFailsafeType::FULL_BLOCKAGE &&
             image_failsafe_switch.full_blockage) ||
            (failsafe_status == CameraFailsafeType::WATER_BLOCKAGE &&
             image_failsafe_switch.water_blockage) ||
            (failsafe_status == CameraFailsafeType::DIRTY_BLOCKAGE &&
             image_failsafe_switch.dirty_blockage) ||
            (failsafe_status == CameraFailsafeType::OUT_OF_CALIBRATION &&
             image_failsafe_switch.out_of_calibration) ||
            (failsafe_status == CameraFailsafeType::HEAVY_BLUR &&
             image_failsafe_switch.heavy_blur) ||
            (failsafe_status == CameraFailsafeType::FAILSAFE_OTHERS &&
             image_failsafe_switch.others) ||
            (failsafe_status == CameraFailsafeType::DAZZLE_LIGHT &&
             image_failsafe_switch.dazzle_light)) {
            failsafe_code = static_cast<uint64_t>(failsafe_status) << 24;
        }
        return failsafe_code + (static_cast<uint64_t>(camera_bit_status) << 8) +
               static_cast<uint64_t>(calib_status);
    };
} CameraStatus;

using SpeedLimitSource = mff::core::main::SpeedLimitSource;

using StatusReport = mff::core::main::StatusReport;
// add extra message
using ModuleStatus = mff::core::main::ModuleStatus;

using PlanningInfoReport = mff::core::main::PlanningInfoReport;

using PlanningSwitchInfo = mff::core::main::PlanningSwitchInfo;

typedef Eigen::Vector3d Point3D;

using EgoposeReport = ::mff::core::main::EgoposeReport;
// add extra current_yaw
using PoseReport = ::mff::core::main::PoseReport;

using WheelReport = ::mff::core::main::WheelReport;

using WLCReport = ::mff::core::main::WLCReport;

using CAInfoReport = ::mff::core::main::CAInfoReport;

using VehicleServiceInfoReport = ::mff::core::main::VehicleServiceInfoReport;

using SensorServiceInfoReport = ::mff::core::main::SensorServiceInfoReport;

typedef struct {
    uint64_t report_timestamp_ns;
    float distance_to_destination;
    float distance_to_ramp;
} WorldModelInfoReport;

// using ControllerInfoReport = ::mff::core::main::ControllerInfoReport;

typedef struct {
    uint64_t report_timestamp_ns;
    uint8_t eps_parking_resp;
    uint8_t eps_pilot_resp;
    uint8_t rws_resp;
    uint8_t ibs_parking_resp;
    uint8_t ibs_pilot_resp;
    uint8_t imcu_parking_resp;
    uint8_t imcu_pilot_resp;
    uint8_t scu_resp;
    uint8_t bcm_resp;
    bool can_keep_lcc;
    uint8_t eps_inh;
    bool is_vms_resp_timeout = false;
    uint8_t RZCU_ZONE_10ms_Group64_Reserved1 = 0;
    uint8_t RZCU_ZONE_10ms_Group64_Reserved2 = 0;
} ControllerInfoReport;

typedef struct {
  double x;
  double y;
  double z;
  double yaw;
  double pitch;
  double roll;
  Eigen::Vector3d velocity;
  bool is_valid;
}RoadEdgePose;

using ObstacleInfoReport = ::mff::core::main::ObstacleInfoReport;

using LaneType = ::mff::core::main::LaneType;

using DetectedLaneReport = ::mff::core::main::LaneInfoReport;

using MRMReport = ::mff::core::main::MRMReport;

using ResponseMap = ::mff::core::main::ResponseMap;

typedef struct {
    uint8_t ai_parking_state = 0;
    uint32_t ai_parking_warning = 0;
    bool from_confirming_exit = false;
    bool searchingin_to_standby = false;
} APAReport;

//new for apa parking out
typedef struct{
    std::string command{};
    std::string reason{};
}ManualApaParkInInfo;

using MPilotReport = ::mff::core::main::MPilotReport;

// add camera and radar error
using WarningReport = ::mff::core::main::WarningReport;

enum class LEPAPhase : uint8_t {
    EPA_NOT_READY = 0,
    EPA_STANDBY = 1,
    PLANNING_OK = 2,
    EPA_ACTIVE = 3,
    EPA_PAUSE = 4,
    EPA_FINISH = 5,
};

typedef struct {
    uint8_t park_phase = 0;  //  0: park not ready 1: slot search 2: planning ok 3: park process
                             // 4: park pause 5: park complete
    uint64_t epa_pause_start_timestamp_ns = 0;
    uint64_t epa_plan_ok_start_timestamp_ns = 0;
    uint64_t epa_requested_start_timestamp_ns = 0;
    uint64_t epa_stopping_start_timestamp_ns = 0;
    uint64_t epa_standby_start_timestamp_ns = 0;
    uint64_t epa_judging_start_timestamp_ns = 0;
    double epa_obstacle_exist_start_timestamp_ms = 0.0;
    double epa_obstacle_disappear_start_timestamp_ms = 0.0;
    uint64_t epa_active_start_timestamp_ns = 0;
    double driver_absent_start_timestamp_ms = 0.0;
    uint64_t epa_active_and_driver_braking_timestamp_ns = 0;
    uint64_t epa_real_active_timestamp_ns = 0;
    bool epa_active_and_driver_braking_overtime = false;
    int front_wheel_horizontally_dis = 0;
    int rear_wheel_horizontally_dis = 0;
    int center_distance = 0;
    uint8_t left_edge_type = 255;
    uint8_t right_edge_type = 255;
    bool epa_to_right = true;
    uint64_t epa_gear_drive_applied_timestamp_ns = 0;
    bool is_driver_absent = false;
    bool epa_obstacle_ahead = false;
    bool epa_obstacle_appear_once = false;
    bool from_preactive_to_stopping = false;
    float epa_angle = 0.0;
    bool epa_confirming_speed_high = false;
    uint8_t pre_epa_pausing_state = 0;
} EPAInfo;

typedef struct {
    uint64_t apa_state_log_counter;
    uint64_t apa_state_log_counter2;
} LogController;

// have extra road_id, add it in core
using SpeedLimitInfo = ::mff::core::main::SpeedLimitInfo;

using VehicleParam = ::mff::core::main::VehicleParam;

using InhibitLaneChangeStatus = ::mff::core::main::InhibitLaneChangeStatus;

using AbnormalLaneConfig = ::mff::core::main::AbnormalLaneConfig;
using LaneBoundaryMissingConfig = ::mff::core::main::LaneBoundaryMissingConfig;
using RelativeAngleConfig = ::mff::core::main::RelativeAngleConfig;
using CrossingLaneConfig = ::mff::core::main::CrossingLaneConfig;
using AccToCpConfig = ::mff::core::main::AccToCpConfig;
// using OddConfig = ::mff::core::main::OddConfig;
// using LaneMissingConfig = ::mff::core::main::LaneMissingConfig;
// using LampOnConfig = ::mff::core::main::LampOnConfig;
// using AccelerationInterveneConfig = ::mff::core::main::AccelerationInterveneConfig;
using CalibConfig = ::mff::core::main::CalibConfig;
// using HandOffConfig = ::mff::core::main::HandOffConfig;
// using WarningConfig = ::mff::core::main::WarningConfig;
using PilotConfig = ::mff::core::main::PilotConfig;
using ParkingConfig = ::mff::core::main::ParkingConfig;
// using SlifConfig = ::mff::core::main::SlifConfig;

typedef struct{
    uint64_t npp_fault_downgrade_timestamp_ns = 0;
} UpgradeNOAInfo;

typedef struct{
    maf_landmark::TrackId id;
    std::vector<maf_perception_interface::Point3f> points;
} NoParkingReport;

typedef struct{
    maf_landmark::TrackId id;
    std::vector<maf_perception_interface::Point3f> center_point;
    float angle;
    float width;
} CrossWalkReport;

typedef struct{
    maf_landmark::TrackId id;
    std::vector<maf_perception_interface::Point3f> center_point;
    float angle;
} StopLineReport;

typedef struct{
    uint64_t  id;
    double length_value;
    std::vector<double> curvature_list;
    std::vector<double> curvature_list_value;
} SimplifiedData;

typedef struct{
    uint8_t type;
    maf_perception_interface::Point3f position;
    double angle;
    maf_landmark::TrackId lane_center_id;
} LaneCenterReport;

typedef struct{
    uint32_t object_id;
    uint8_t collision_risk;
} CollisionRiskInfo;

using MffConfig = ::mff::core::main::MffConfig;
//add extra route_to_mpp
using NaviRouteData = ::mff::core::main::NaviRouteData;

using ESROddEvent = MFF_MCORE::ESROddEvent;
using ESRLink = MFF_MCORE::ESRLink;
using ExtendedSdRoute = MFF_MCORE::ExtendedSdRoute;

typedef struct{
    bool is_vru_nearby = false;
    double vru_nearby_start_time_ms = 0;
    double warning_end_time_ms = 0;
} VRUWarningReport;

typedef struct {
    bool front_car_leaving = false;
    bool front_car_over_distance = false;
} StandStillMsgInfo;

typedef struct {
    double last_parkingslots_topic_stamp_ms = 0.0;
    bool get_traffic_light = false;
} SilentParking;

typedef struct {
    bool has_car_ahead = false;
    bool pre_straight_red_light = false;
    bool red_to_green = false;
    uint64_t red_to_green_start_timestamp_ns = 0;
    uint8_t pre_gear = 0;
    bool gear_switched = false;
    float front_car_speed = 0.0;
    uint64_t front_car_overspeed_start_timestamp_ns = 0;
    uint64_t front_car_start_timestamp_ns = 0;
    bool front_car_ahead_is_staic_previous_state = false;
    bool front_car_start = false;
    uint32_t start_msg = 0;
    int leading_object_id = 0;
    bool pre_stationary = true;
    bool get_track_object = false;
    bool has_car_ahead_8m = false;
    bool current_red_light = false;

    bool current_green_light_ddld = false;
    bool get_current_direction_from_roadmark = false;
    bool get_current_direction_from_navi = false;
    uint8_t navi_direction = 0;
    std::vector<uint8_t> current_direction_ddld;
    bool red_to_green_ddld = false;
    uint64_t red_to_green_start_timestamp_ns_ddld = 0;
    std::map<uint8_t, uint8_t> TrafficLightStatus;
    bool get_stationary_object = false;
} StartMsgInfo;

typedef struct{
    uint64_t co_sent_msg_start_timestamp_ns = 0;
    uint32_t co_sent_msg_frame = 0;
    bool is_in_cod_mode = false;
    bool pre_co_satisfied = false;
} CoDrivingInfo;

typedef struct{
    bool is_current_override = false;
    bool is_previous_override = false;
    uint64_t setspeed_aurix_timestamp_ns = 0;
} ThrottleOverrideSetSpeedInfo;

// 非预期降级报警
typedef struct{
    bool is_exit_from_active = false;
    double warning_msg_start_timestamp_ms = 0.0;
} AbnormalDownGradeWarning;

// for lpnp
using Point3f = MFF_MCORE::Point3f;
using Pillar = MFF_MCORE::Pillar;
using ParkingSpcInfo = MFF_MCORE::ParkingSpcInfo;
using TrajectoryMapPoint = MFF_MCORE::TrajectoryMapPoint;
using LPNPMap = MFF_MCORE::LPNPMap;

enum class LPNP_ParkingMode : uint8_t {
    NONE = 0,
    LPNP_MAPPING_Mode = 1,
    LPNP_CRUISE_IN = 2,
};

enum class LPNP_SilentMappingPhase : uint8_t {
    NONE = 0,
    Enter_LPNP = 1,
    QUERYING = 2,
    SILENT_MAPPING = 3,
};

typedef struct {
    uint64_t lpnp_standby_start_timestamp_ns = 0;
    uint64_t silent_map_start_timestamp_ns = 0;
    uint64_t mapping_finish_timestamp_ms = 0;
    uint64_t mapping_without_driver_start_timestamp_ns = 0;
    uint64_t mapping_pgear_without_driver_start_timestamp_ns = 0;
    uint64_t mapping_check_start_timestamp_ns = 0;
    uint64_t mapping_finish_parking_timestamp_ns = 0;
    uint64_t cruisingin_start_timestamp_ns = 0;
    uint64_t cruisingin_user_release_brake_timestamp_ns = 0;
    uint64_t cruising_active_warning_timestamp_ns = 0;
    uint64_t cruising_apa_parking_warning_timestamp_ns = 0;
    uint64_t cruising_parking_nearby_start_timestamp_ns = 0;
    uint64_t update_mapping_status_timestamp_ns = 0;//匹配地图状态更新时间

    //文言冷却计时器
    uint64_t wait_vehicle_warning_timestamp_ns = 0; //0x7A
    uint64_t yield_to_pedestrian_warning_timestamp_ns = 0;//0x7D
    uint64_t avoid_obstacle_warning_timestamp_ns = 0;//0xBB
    uint64_t yield_to_obstacle_warning_timestamp_ns = 0;//0x52
    uint64_t avoid_vehicle_warning_timestamp_ns = 0;//0xBC
    uint64_t cruising_slope_warning_timestamp_ns = 0;//0x6C
    
    uint64_t sendparkingout_timestamp_ns = 0;
    uint64_t localization_valid_timestamp_ns = 0;
    
}LPNPTimerCounter;


enum class MappingBuildingFailReason : uint8_t {
    NONE = 0,
    MappingCompleteFailed,
    MappingCheckOvertime,
    NotUnderGround,
    OtherReason,
    MappingLearningDistanceOverLimit,
    MappingLearningDistanceTooShort,
    // NotDoorClosed,
    MappingTooLongBackUp,
    MappingActiveOvertime,
    MappingOverSpeed,
    MappingSlopeOverLimit,
    MappingRepeatedRouteTooLong,
    DriverAbsent,
    FourDoorOpen,
    TrunkOpen,
    BonnetOpen,
    DriverAbsentLongTime
};

typedef struct{
    double w{};
    double x{};
    double y{};
    double z{};
}Rotation;

typedef struct{
    double x{};
    double y{};
    double z{};
}Translation;

typedef struct{
    Rotation rotation;
    Translation translation;
}Pose;

typedef struct 
{
    double x;
    double y;
    double z;
}point_rc;

typedef struct
{
    std::vector<point_rc> points;
}roadCenters;

typedef struct
{
    int8_t road_id;
    std::vector<roadCenters> road_centers;
}roads;

typedef struct 
{
    double floor_id;
    double z;
    std::vector<roads> road_ids;
}floors;

typedef struct 
{
    floors raw;
}floorCus;

typedef struct 
{
    std::unordered_map<double, floorCus> floorz_info;
}ParkingMap;

typedef struct{
    double left_y;
    double right_y;
}MinPointY;

typedef struct {
    uint8_t lpnp_parking_state = 0;
    uint32_t lpnp_parking_warning = 0;
    uint8_t mapping_ready_status = 0;
    uint8_t rebuild_mapping_ready_status = 0;
    bool is_mapping_can_exit = false;
    bool has_finished_actionenterlpnp = false;
    uint8_t cruising_ready_status = 0;
    bool is_cruising_autodrive = false;
    bool directly_quit_cuising = false;
    bool through_slope_enter_lpnp = false;
    double distance_to_target_slot = 1000.0;
    bool from_parking_nearby_to_parkingin = false;
    int pre_RembBldMapResp = 0;
    uint8_t exit_parkinglot_during_mapping_phase = 0;
    uint8_t max_floor_number = 0;
    size_t map_provider_parkingspc_count = 0;
    float mapping_floor_number = 0.0;
    float mapping_min_floor_number = 0.0;
    float mapping_max_floor_number = 0.0;
    bool sent_mapping_finsh_cmd = false;
    float cruising_total_distance = 0.0;
    std::map<uint32_t, uint32_t> during_cruising_parking_lot_map;
    uint32_t cruising_parkingslot_mapid = 0;
    bool near_target_slot = false;
    LPNP_ParkingMode lpnp_parking_mode = LPNP_ParkingMode::NONE;
    LPNPTimerCounter lpnp_time_counter;
    MappingBuildingFailReason mapfail = MappingBuildingFailReason::NONE;
    LPNP_SilentMappingPhase lpnp_silentmapping_phase = LPNP_SilentMappingPhase::NONE;
    Pose avp_map_to_map_start;
    std::map<int,float> roadid_to_floor;
    uint64_t build_time = 0;
    uint16_t default_spc_id = 0;
    bool recommend_mapping_card_enable = false;
    bool cruising_in_swtich_to_rpa = false;
    uint64_t mla_egopose_status = 0;
    float total_learning_distance = 0.0;
    maf_perception_interface::Point3d end_point{};
    uint8_t cruise_readiness_page_control = 0;
    bool user_collect_parking_spaces = false;
    int user_select_parkspc_id = -1;
    uint64_t user_select_parkspc_free_timestamp = 0;
    bool write_lpnpdefault_config = false;
    uint8_t query_map_phase_cold_start = 0; //0:not query, 1: querying, 2:finish querying
    double mff_main_start_timestamp_s = 0.0;
    bool is_localization_init = false;
    uint32_t map_routing_request_seq = 0;
    uint32_t map_routing_out_request_seq = 0;
    bool map_routing_response = false;
    bool is_lpnpparking_out = false;
    bool sent_parking_out_request = false;
    uint32_t lpnp_park_out_direction = 0;
    uint32_t available_park_out_direction = 0;
    float tour_total_length = 0;
    uint64_t rpa_warning_83_time_ns = 0;
    bool rpa_warning_83_flag = false;
    float distance_to_endpoint_of_map = 0;
    float distance_to_target_park = 0;
    ParkingMap parking_map;
    bool enter_cruisingnearby_with_roaming = false;
    bool is_target_parking_space = false;//进巡航时是否存在有效的目标库位
    int old_road_id = -1;
    bool ignore_user_selected_id_when_cold_start = false;
    bool allow_turn = false;
} LPNPReport;

typedef struct {
    uint8_t ParkingValidity = 0;
    uint16_t apa_prk_num = 0;
    float apa_prk_time = 0;
    uint64_t apa_prk_cur_time = 0;
    uint64_t apa_prk_total_time = 0;
    uint64_t apa_prk_start_time = 0;
    uint64_t apa_prk_end_time = 0;
    double start_odometry = 0.0;
    double end_odometry = 0.0;
    double apa_odometry = 0.0;
    double total_apa_odometry = 0.0;
    float apa_prk_speed = 0.0;
    float apa_prk_averspeed = 0.0;
    uint8_t gear_switch_time = 0;
    uint8_t gear_switch_totalTime = 0;
    float gear_switch_avertime = 0.0;
    bool IsAPAParkingFinish = true;
    bool IsAPAParkingTiming = false;
    bool IsAPAParking = true;
    uint8_t ParkingCurrentGear = 0;
    uint8_t dCurrentGear = 0;
    uint8_t rCurrentGear = 0;
    bool IsGearSwitch = false;
    bool IsManualDrivingMode = false;
    bool IsDrivingModeSwitch = false;
    bool IsDurTime = false;
    uint8_t sendDataCount = 0;
    uint8_t num_lpnp_used = 0;
    bool IsLpnpActived = true;
    bool IsUnderGround = false;
    bool IsLpnpCruisingTime = true;
    bool IsLpnpParkingOutTime = true;
    bool IsLpnpFinished = true;
    bool IsParkingOut = false;
    bool IsRpaParkingIn = false;
    bool IsRpaPausedToParkingIn = false;
    bool IsAppPausedToParkingIn = false;
    float lpnp_distance = 0.0;
    uint64_t lpnp_prk_time = 0;
    uint64_t lpnp_prk_cur_time = 0;
    uint64_t lpnp_prk_start_time = 0;
    uint64_t lpnp_prk_end_time = 0;
    uint64_t lpnp_prkout_time = 0;
    uint64_t lpnp_prkout_cur_time = 0;
    uint64_t lpnp_prkout_start_time = 0;
    uint64_t lpnp_prkout_end_time = 0;
    double lpnp_prkout_start_odometry = 0.0;
    double lpnp_prkout_end_odometry = 0.0;
    double cur_prkout_odometry = 0.0;
    uint32_t total_prkout_odometry = 0.0;
    double lpnp_start_odometry = 0.0;
    double lpnp_end_odometry = 0.0;
    double cur_odometry = 0.0;
    uint32_t total_odometry = 0.0;
} APATripReport;

typedef struct {
    uint64_t start_time = NOW_MS;
    uint8_t ParkingValidity = 0;
    double start_odometry = 0.0;
    double end_odometry = 0.0;
    uint8_t gear_switch_time = 0;
    uint8_t gear_switch_avertime = 0;
    uint8_t ParkingCurrentGear = 0;
    bool IsGearSwitch = false;
    bool IsManualDrivingMode = false;
    bool IsDrivingModeSwitch = false;
    uint8_t sendDataCount = 0;
    uint64_t id = 0;
    uint8_t frameCount = 3;
    double lastOdo = 0.0;

    float64_t mileage = 0.0;
    float64_t mileageCP = 0.0;
    float64_t mileageUNP = 0.0;
    float64_t mileageCPAndUNP = 0.0;

    bool lastLaneChangeInfoStatusIsOtherCP = true; //  other is not 4 
    bool lastLaneChangeInfoStatusIsOtherUNP = true; 
    bool lastNudgeAgentListIsZeroCP = true;
    bool lastLaneBorrowInfoObjectIdIsZeroUNP = true;
    uint8_t lastTrafficLightInfoWarningTypeCP = 0;
    bool lastDodgeInfoIsInIntersectionUNP = false;
    uint32_t  lastCollisionRiskObjectsObjectId = 0;
    uint8_t lastCollisionRiskObjects = 0; 
    int lastLaneBorrowWarningTypeCP = 0;
    int lastLaneBorrowDirectionUNP = 0;

    uint16_t numChangeLanes = 0;
    uint16_t numAvoids = 0;
    uint16_t numCrossings = 0;
    uint16_t numCutin = 0;
} ADTripReport;

typedef struct{
    int avp_odd_status_back_in = -1;
    bool cloud_switch = false;
} QuickAPAReport;

using mff::utils::DebounceTriggerManager;

using LssTypeId = ::mff::core::main::LssTypeId;
using LSSDebounceTrigger = ::mff::core::main::LSSDebounceTrigger;
using LssState = ::mff::core::main::LssState;
using LssCondId = ::mff::core::main::LssCondId;

// The macro will have problem with '<>'
using NodesStatusMap = mff::core::main::NodesStatusMap;
using ModuleStatusMap = mff::core::main::ModuleStatusMap;
using CommandResponseMap = mff::core::main::CommandResponseMap;
using ParkingSlotCodeMap = std::map<uint8_t, uint32_t>;
//key: slot trackID, value:slot type(0:UNKOWN, 1:垂直， 2：平行， 3：普通斜列， 4：矩形斜列)
using ParkingSlotTypeMap = std::map<uint32_t, uint8_t>;
using CameraStatusMap = std::map<uint8_t, CameraStatus>;
using SpeedLimitList = mff::core::main::SpeedLimitList;
using NaviRouteList = mff::core::main::NaviRouteList;
using RouteRequestMap = mff::core::main::RouteRequestMap;
using LaneLineCoefficient = std::vector<float>;
using ModuleReadyMap = std::map<node_status::NodeType, bool>;

struct FusionSpeedLimit {
    double start_position;
    uint8_t speed;
    bool using_last_speedlimit = false;
};

struct LaneChangeStateDdld{
    enum class RenderType {
        NONE,
        WAIT,
        PROCESSING,
    };

    enum class Phase {
        NONE,
        IN_EGO_LANE,
        APPROACHING,
        IN_TARGET_LANE,
    };

    uint8_t lane_change_state;  // 0:none, 1:in ego lane; 2:in neighbour lane
    uint8_t prev_lane_change_state;
    int32_t target_lc_index = std::numeric_limits<int32_t>::max();    // 变道目标车道 lc_index
    uint32_t current_lane_lc_track_id;
    float current_lane_lc_distance;
    float left_lane_lc_distance;
    float right_lane_lc_distance;

    // v2
    Phase phase = Phase::NONE;
    bool is_merge = false;

    // output
    RenderType type = RenderType::NONE;
    float lane_change_dy = 0.0F;                                      // 变道距离
    uint32_t target_lc_id = 0;                                        // 变道目标车道 track_id
    std::vector<maf_perception_interface::Point3f> target_lc_points;  // 变道目标车道点集

};

typedef struct SortedLcInfo {
    int32_t index;
    // float c0;
    float dy;
} SortedLcInfo;

typedef struct {
    int32_t index{};  //!< Index indicates the lane line relative position id, maf4.0 无该字段
    maf_landmark::TrackId track_id{};     //!< Track id
    std::vector<float> coefficient_bv{};  // vec_fix_size{4}
    std::vector<maf_landmark::LaneCenterNodeLaneTypeEnum> lane_types{};
    std::vector<maf_landmark::LaneCenterNodeDirectionTypeEnum> direction_types{};
    maf_landmark::LaneCenterFlowTypeEnum flow_type{};
    std::vector<maf_landmark::LaneCenterNodeLaneAttribute> lane_attribute{};
    std::vector<maf_perception_interface::Point3f>
        line_points{};       //!< lane 3d point, self-car coordinate system, \unit{m}
    std::vector<maf_perception_interface::Point3f>
        line_points_local{};
    bool in_intersection{};  //!< whether lc is in intersection area
    bool points_in_reverse_order = false;  //!< order is reverse if line_points output in the order from farthest to nearest
} LaneCenter;

typedef struct {
    // 0 为自车道中心线, 右侧车道中心线 index 从 1 递增, 左侧车道中心线 index 从 -1 递减
    std::map<int32_t, LaneCenter> centerline_map;
    std::vector<LaneCenter> centerlines;
    
} VisualizationOutput;

//new add for sentrymode related
typedef struct {
    uint64_t track_id = 0;
    bool is_in_region_a = false;
    bool is_in_region_b_not_in_a = false;
    bool is_static = true;
    bool is_static_overtime_in_a = false;
    bool is_overtime_in_b_not_in_a = false;
    uint64_t enter_region_a_start_timestamp_ns = 0;
    uint64_t static_start_timestamp_ns = 0;
    uint64_t moving_start_timestamp_ns = 0;
    uint64_t cross_into_b_from_a_start_timestamp_ns = 0;
} SentryModeObjectInfo;

typedef struct {
    uint16_t distance_in_cm = 50;
    uint16_t distance_out_cm = 150;
    uint16_t near_static_cancel_time_sec = 20;
    uint16_t far_cancel_time_sec = 30;
} SentryModeSettings;

typedef struct {
    bool sentry_alarm_flag = false;
    bool sentry_switch_flag = false;
    uint8_t sentry_status = 0;
    bool sentry_response = false;
    uint64_t send_sentry_request_start_timestamp_ns = 0;
} SentryInfoReport;

using SentryObjectInfoMap = std::unordered_map<uint64_t, SentryModeObjectInfo>;
//record object moving debounce, judge for object  static
using ObjectMovingInfoMap = std::unordered_map<uint64_t, uint64_t>;
//new for nsp
typedef struct{
    uint8_t width_mode;
    bool obstruction = false;
    maf_perception_interface::Point2f entrance_left_point;
    maf_perception_interface::Point2f entrance_right_point;
    float entrance_heading;
    float distance_traveled;
    bool prepare_to_complete = false;
    bool ready_for_detect = false;
}NspInfoReport;

enum class OverrideType : uint8_t {
    NONE = 0,
    STEERING_OVERRIDE = 1,
    GEAR_OVERRIDE = 2,
    BREAK_OVERRIDE = 3,
    ICM_QUIT = 4,
    OTHER_FUNC_TRIGGER = 5
};

enum class SuppressCameraDetectionType : uint8_t {
    NONE = 0,
    NEED_SUPPRESS = 1,
    DO_NOT_SUPPRESS = 2,
};
typedef struct {
    double distance_to_next_intersection = 10000000.0;
    uint8_t lane_count = 3;
    bool is_ego_in_intersection = 0;
} SpeedLimitDDLD;

typedef struct {
    double offset = 0.0;
    uint8_t direction = 0; // uint8
} OriginalGuideAction;


typedef struct {
    double dist = 0.0;
    double Latitude = 0.0;
    double Longitude = 0.0;
    double start_position = 0.0;
} TrafficCameraInfo;

typedef struct {
    double front_dist = 0.0;
    double rear_dist = 0.0;
    bool get_front_camera = false;
    bool get_rear_camera = false;
    std::vector<mff::ep33l::main::TrafficCameraInfo> traffic_camera_list;
} BusLaneCameraInfo;

typedef struct {
    bool is_gostraight = true;
    bool follow_car_active = false;
    bool is_followcar_exist = false;
    bool is_followcar_confirm = false;
    bool is_followcar_out_of_range = false;
    bool is_in_highway = false;
} FollowCPInfo;

typedef struct {
    bool confluencelanechangestate = false;
    bool takeadvantageavoidstate = false;
    bool lanechangeavoidstate = false;
    bool ETCpreferredstate = false;
} MFFSwitchInfo;

enum class LaneBoundaryDirection : uint8_t {
    LEFT = 0,
    RIGHT = 1,
};

typedef struct {
    int target_recommendation_show_backin = -1;
    uint32_t parking_style = 0;
} ParkingStyleParam;

typedef struct {
    double downgrade_to_acc_time_ms = 0.0;
    double downgrade_to_mrc_time_ms = 0.0;
    double downgrade_to_manual_time_ms = 0.0;
    bool downgrade_to_acc_flag = false;
    bool downgrade_to_mrc_flag = false;
    bool downgrade_to_manual_flag = false;
    bool send_mrc_cmd_flag = false;
} MFFDownGradeInfo;

typedef struct {
    uint8_t time_restrict_lane_type = 0;
    uint32_t time_restrict_lane_length = 0;
    bool time_restrict_lane_restrict_lanes_flag = false;
} TimeRestrictLaneINFO;

}  // namespace main
}  // namespace ep33l
}  // namespace mff