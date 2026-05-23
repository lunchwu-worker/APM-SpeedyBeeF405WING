/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   MSP BetaFlight-compatible configurator backend.
   Emulates BF MSP responses so SpeedyBee and similar apps can connect.
*/

#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor_config.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <SRV_Channel/SRV_Channel.h>
#include <RC_Channel/RC_Channel.h>
#include <AP_Param/AP_Param.h>

#include "AP_MSP.h"
#include "AP_MSP_Telem_Configurator.h"
#include "msp_protocol.h"
#include "msp_sbuf.h"

#if HAL_MSP_ENABLED

extern const AP_HAL::HAL& hal;

using namespace MSP;

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_command(msp_packet_t *cmd, msp_packet_t *reply)
{
    MSPCommandResult ret = MSP_RESULT_ACK;
    sbuf_t *dst = &reply->buf;
    sbuf_t *src = &cmd->buf;
    const uint16_t cmd_msp = cmd->cmd;
    reply->cmd = cmd->cmd;

    if (MSP2_IS_SENSOR_MESSAGE(cmd_msp)) {
        ret = msp_process_sensor_command(cmd_msp, src);
    } else {
        switch (cmd_msp) {
        case MSP_SET_PID:
            ret = msp_process_in_set_pid(src);
            break;
        case MSP_SET_RC_TUNING:
            ret = msp_process_in_set_rc_tuning(src);
            break;
        case MSP_SET_FILTER_CONFIG:
            ret = msp_process_in_set_filter_config(src);
            break;
        case MSP_SET_PID_ADVANCED:
            ret = msp_process_in_set_pid_advanced(src);
            break;
        case MSP_SET_MODE_RANGE:
            ret = msp_process_in_set_mode_range(src);
            break;
        case MSP_SET_ARMING_DISABLED:
            ret = msp_process_in_set_arming_disabled(src);
            break;
        case MSP_EEPROM_WRITE:
            ret = msp_process_in_eeprom_write();
            break;
        case MSP_REBOOT:
            ret = msp_process_in_reboot();
            break;
        default:
            ret = msp_process_out_command(cmd_msp, dst);
            break;
        }
    }

    if (cmd->flags & MSP_FLAG_DONT_REPLY) {
        ret = MSP_RESULT_NO_REPLY;
    }

    reply->result = ret;
    return ret;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_command(uint16_t cmd_msp, sbuf_t *dst)
{
    switch (cmd_msp) {
    case MSP_API_VERSION:
        return msp_process_out_api_version(dst);
    case MSP_FC_VARIANT:
        return msp_process_out_fc_variant_btfl(dst);
    case MSP_FC_VERSION:
        return msp_process_out_fc_version_btfl(dst);
    case MSP_BOARD_INFO:
        return msp_process_out_board_info_btfl(dst);
    case MSP_BUILD_INFO:
        return msp_process_out_build_info(dst);
    case MSP_NAME:
        return msp_process_out_name(dst);
    case MSP_UID:
        return msp_process_out_uid(dst);
    case MSP_STATUS:
    case MSP_STATUS_EX:
        return msp_process_out_status(dst);
    case MSP_RAW_GPS:
        return msp_process_out_raw_gps(dst);
    case MSP_COMP_GPS:
        return msp_process_out_comp_gps(dst);
    case MSP_ATTITUDE:
        return msp_process_out_attitude(dst);
    case MSP_ALTITUDE:
        return msp_process_out_altitude(dst);
    case MSP_ANALOG:
        return msp_process_out_analog(dst);
#if AP_BATTERY_ENABLED
    case MSP_BATTERY_STATE:
        return msp_process_out_battery_state(dst);
#endif
    case MSP_RTC:
        return msp_process_out_rtc(dst);

    case MSP_FEATURE_CONFIG:
        return msp_process_out_feature_config(dst);
    case MSP_BOARD_ALIGNMENT_CONFIG:
        return msp_process_out_board_alignment(dst);
    case MSP_MIXER_CONFIG:
        return msp_process_out_mixer_config(dst);
    case MSP_RX_CONFIG:
        return msp_process_out_rx_config(dst);
    case MSP_CF_SERIAL_CONFIG:
        return msp_process_out_cf_serial_config(dst);
    case MSP_ARMING_CONFIG:
        return msp_process_out_arming_config(dst);
    case MSP_RX_MAP:
        return msp_process_out_rx_map(dst);
    case MSP_ADVANCED_CONFIG:
        return msp_process_out_advanced_config(dst);
    case MSP_FILTER_CONFIG:
        return msp_process_out_filter_config(dst);
    case MSP_PID_ADVANCED:
        return msp_process_out_pid_advanced(dst);
    case MSP_MODE_RANGES:
        return msp_process_out_mode_ranges(dst);
    case MSP_BOXNAMES:
        return msp_process_out_boxnames(dst);
    case MSP_BOXIDS:
        return msp_process_out_boxids(dst);
    case MSP_MOTOR_CONFIG:
        return msp_process_out_motor_config(dst);
    case MSP_MOTOR:
        return msp_process_out_motor(dst);
    case MSP_RAW_IMU:
        return msp_process_out_raw_imu(dst);
    case MSP_PID:
        return msp_process_out_pid(dst);
    case MSP_RC_TUNING:
        return msp_process_out_rc_tuning(dst);
    case MSP_RC:
        return msp_process_out_rc_8ch(dst);
    case MSP_RC_DEADBAND:
        return msp_process_out_rc_deadband(dst);
    case MSP_SENSOR_ALIGNMENT:
        return msp_process_out_sensor_alignment(dst);
    case MSP_BATTERY_CONFIG:
        return msp_process_out_battery_config(dst);
    case MSP_DATAFLASH_SUMMARY:
        return msp_process_out_dataflash_summary(dst);
    case MSP_SENSOR_CONFIG:
        return msp_process_out_sensor_config(dst);
    case MSP_VOLTAGE_METERS:
        return msp_process_out_voltage_meters(dst);
    case MSP_CURRENT_METERS:
        return msp_process_out_current_meters(dst);
    case MSP_OSD_CONFIG:
        return msp_process_out_osd_config(dst);
    default:
        return MSP_RESULT_ACK;
    }
}

// ============================================================
// Handshake / Identity
// ============================================================

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_fc_variant_btfl(sbuf_t *dst)
{
    sbuf_write_data(dst, "BTFL", FLIGHT_CONTROLLER_IDENTIFIER_LENGTH);
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_fc_version_btfl(sbuf_t *dst)
{
    const struct {
        uint8_t major;
        uint8_t minor;
        uint8_t patch;
    } fc_version {
        major : 4,
        minor : 5,
        patch : 0
    };
    sbuf_write_data(dst, &fc_version, sizeof(fc_version));
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_board_info_btfl(sbuf_t *dst)
{
    sbuf_write_data(dst, "S405", BOARD_IDENTIFIER_LENGTH);
    sbuf_write_u16(dst, 0);  // hardware revision
    sbuf_write_u8(dst, 0);   // 0 = FC
    sbuf_write_u8(dst, 0);   // targetCapabilities
    sbuf_write_u8(dst, 8);   // target name length
    sbuf_write_data(dst, "ARDUPILOT", 8);
    sbuf_write_u8(dst, 0);   // board name length
    sbuf_write_u8(dst, 0);   // manufacturer id length
    sbuf_write_data(dst, "", 0);
    sbuf_write_u8(dst, 0);   // signature
    sbuf_write_u8(dst, 255); // mcu type id (unknown)
    sbuf_write_u8(dst, 0);   // configuration state (0 = configured)
    sbuf_write_u16(dst, 0);  // sample rate hz
    sbuf_write_u32(dst, 0);  // configuration problems
    return MSP_RESULT_ACK;
}

// ============================================================
// Configuration GET commands (Phase 1 - basic stubs)
// ============================================================

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_feature_config(sbuf_t *dst)
{
    uint32_t features = 0;
    features |= (1U << 2);   // INFLIGHT_ACC_CAL (not used but expected)
    features |= (1U << 4);   // MOTOR_STOP
    features |= (1U << 5);   // SERVO_TILT (unused)
    features |= (1U << 7);   // GPS
    features |= (1U << 10);  // TELEMETRY
    features |= (1U << 13);  // 3D (unused)
    features |= (1U << 18);  // OSD
    features |= (1U << 28);  // ESC_SENSOR
    sbuf_write_u32(dst, features);
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_board_alignment(sbuf_t *dst)
{
    sbuf_write_u16(dst, 0);  // roll deci-degrees
    sbuf_write_u16(dst, 0);  // pitch deci-degrees
    sbuf_write_u16(dst, 0);  // yaw deci-degrees
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_mixer_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 3);   // mixerMode: QuadX
    sbuf_write_u8(dst, 0);   // yaw_motors_reversed
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_rx_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 3);   // serialrx_provider: CRSF
    sbuf_write_u16(dst, 1500); // maxcheck
    sbuf_write_u16(dst, 1100); // midrc -> wrong name: actually this is 'midrc' not checked
    sbuf_write_u16(dst, 1500); // mincheck
    sbuf_write_u8(dst, 0);   // spektrum_sat_bind
    sbuf_write_u16(dst, 885);  // rx_min_usec
    sbuf_write_u16(dst, 2115); // rx_max_usec
    sbuf_write_u8(dst, 0);   // rcInterpolation
    sbuf_write_u8(dst, 0);   // rcInterpolationInterval
    sbuf_write_u16(dst, 1400); // airModeActivateThreshold
    sbuf_write_u8(dst, 0);   // rxSpiProtocol
    sbuf_write_u32(dst, 0);  // rxSpiId
    sbuf_write_u8(dst, 0);   // rxSpiRfChannelCount
    sbuf_write_u8(dst, 0);   // fpvCamAngleDegrees
    sbuf_write_u8(dst, 0);   // rcInterpolationChannels
    sbuf_write_u8(dst, 0);   // rcSmoothingType (deprecated)
    sbuf_write_u8(dst, 0);   // rcSmoothingInputCutoff (deprecated)
    sbuf_write_u8(dst, 0);   // rcSmoothingDerivativeCutoff (deprecated)
    sbuf_write_u8(dst, 0);   // rcSmoothingInputType (deprecated)
    sbuf_write_u8(dst, 0);   // rcSmoothingDerivativeType (deprecated)
    sbuf_write_u8(dst, 0);   // usbCdcHidType
    sbuf_write_u8(dst, 0);   // rcSmoothingAutoFactor (deprecated)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_cf_serial_config(sbuf_t *dst)
{
    for (uint8_t i = 0; i < 6; i++) {
        sbuf_write_u8(dst, i);      // identifier (UART index)
        uint16_t func = 0;
        if (i == 0) func = 1;       // UART1: MSP
        if (i == 1) func = 64;      // UART2: RX_SERIAL
        if (i == 2) func = 2;       // UART3: GPS
        if (i == 3) func = 0;       // UART4
        if (i == 4) func = 0;       // UART5
        if (i == 5) func = 0;       // UART6
        sbuf_write_u16(dst, func);  // functionMask
        sbuf_write_u8(dst, 5);      // msp_baudrateIndex (115200)
        sbuf_write_u8(dst, 0);      // gps_baudrateIndex (auto)
        sbuf_write_u8(dst, 0);      // telemetry_baudrateIndex
        sbuf_write_u8(dst, 5);      // blackbox_baudrateIndex
    }
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_arming_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 5);   // auto_disarm_delay (seconds)
    sbuf_write_u8(dst, 0);   // disarm_kill_switch
    sbuf_write_u8(dst, 1);   // small_angle (degree, BF default 25 but we just send a flag)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_rx_map(sbuf_t *dst)
{
    const uint8_t map[] = {0, 1, 2, 3, 4, 5, 6, 7};  // AETR1234
    sbuf_write_data(dst, map, sizeof(map));
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_advanced_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 1);    // gyroSyncDenominator
    sbuf_write_u8(dst, 1);    // pidProcessDenom
    sbuf_write_u8(dst, 0);    // useUnsyncedPwm
    sbuf_write_u8(dst, 5);    // motorPwmProtocol: DSHOT600
    sbuf_write_u16(dst, 480); // motorPwmRate
    sbuf_write_u16(dst, 400); // idleOffsetValue (4.0%)
    sbuf_write_u8(dst, 0);    // gyroUse32kHz (deprecated)
    sbuf_write_u8(dst, 0);    // motorPwmInversion
    sbuf_write_u8(dst, 0);    // gyroToUse
    sbuf_write_u8(dst, 0);    // gyroHighFsr
    sbuf_write_u8(dst, 0);    // gyroMovementCalibThreshold
    sbuf_write_u16(dst, 0);   // gyroCalibDuration
    sbuf_write_u16(dst, 0);   // gyroOffsetYaw
    sbuf_write_u8(dst, 0);    // gyroCheckOverflow
    sbuf_write_u8(dst, 0);    // debugMode
    sbuf_write_u8(dst, 0);    // debugModeCount (unused)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_filter_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 100);  // gyro_lowpass_hz
    sbuf_write_u16(dst, 240); // dterm_lowpass_hz
    sbuf_write_u16(dst, 100); // yaw_lowpass_hz
    sbuf_write_u16(dst, 0);   // gyro_soft_notch_hz_1
    sbuf_write_u16(dst, 0);   // gyro_soft_notch_cutoff_1
    sbuf_write_u16(dst, 0);   // dterm_notch_hz
    sbuf_write_u16(dst, 0);   // dterm_notch_cutoff
    sbuf_write_u16(dst, 0);   // gyro_soft_notch_hz_2
    sbuf_write_u16(dst, 0);   // gyro_soft_notch_cutoff_2
    sbuf_write_u8(dst, 0);    // dterm_lowpass_type
    sbuf_write_u8(dst, 1);    // gyro_hardware_lpf
    sbuf_write_u8(dst, 0);    // deprecated: gyro_32khz_hardware_lpf
    sbuf_write_u16(dst, 100); // gyro_lowpass_hz (again for v2)
    sbuf_write_u16(dst, 250); // gyro_lowpass2_hz
    sbuf_write_u8(dst, 0);    // gyro_lowpass_type
    sbuf_write_u8(dst, 0);    // gyro_lowpass2_type
    sbuf_write_u16(dst, 150); // dterm_lowpass2_hz
    sbuf_write_u8(dst, 0);    // dterm_lowpass2_type
    sbuf_write_u16(dst, 200); // gyro_dyn_lpf_min
    sbuf_write_u16(dst, 500); // gyro_dyn_lpf_max
    sbuf_write_u16(dst, 150); // dterm_dyn_lpf_min
    sbuf_write_u16(dst, 250); // dterm_dyn_lpf_max
    sbuf_write_u8(dst, 0);    // dyn_lpf_curve_expo
    sbuf_write_u8(dst, 0);    // dyn_notch_range (deprecated)
    sbuf_write_u8(dst, 1);    // dyn_notch_width_percent
    sbuf_write_u16(dst, 350); // dyn_notch_q
    sbuf_write_u16(dst, 100); // dyn_notch_min_hz
    sbuf_write_u8(dst, 0);    // gyroRpmFilterHarmonics
    sbuf_write_u8(dst, 50);   // gyroRpmFilterMinHz
    sbuf_write_u16(dst, 600); // dyn_notch_max_hz
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_pid_advanced(sbuf_t *dst)
{
    sbuf_write_u16(dst, 0);   // rollPitchItermIgnoreRate (deprecated)
    sbuf_write_u16(dst, 0);   // yawItermIgnoreRate (deprecated)
    sbuf_write_u16(dst, 0);   // yaw_p_limit (deprecated)
    sbuf_write_u8(dst, 0);    // deltaMethod (deprecated)
    sbuf_write_u8(dst, 0);    // vbatPidCompensation
    sbuf_write_u8(dst, 0);    // feedForwardTransition
    sbuf_write_u8(dst, 0);    // dtermSetpointWeight (deprecated)
    sbuf_write_u8(dst, 0);    // toleranceBand (deprecated)
    sbuf_write_u8(dst, 0);    // toleranceBandReduction (deprecated)
    sbuf_write_u8(dst, 0);    // itermThrottleGain (deprecated)
    sbuf_write_u16(dst, 0);   // pidMaxVelocity
    sbuf_write_u16(dst, 0);   // pidMaxVelocityYaw
    sbuf_write_u8(dst, 0);    // levelAngleLimit
    sbuf_write_u8(dst, 0);    // levelSensitivity (deprecated)
    sbuf_write_u16(dst, 400); // itermThrottleThreshold
    sbuf_write_u16(dst, 100); // itermAcceleratorGain
    sbuf_write_u16(dst, 0);   // dtermSetpointWeight (new)
    sbuf_write_u8(dst, 30);   // itermRotation
    sbuf_write_u8(dst, 0);    // smartFeedforward (deprecated)
    sbuf_write_u8(dst, 0);    // itermRelax
    sbuf_write_u8(dst, 0);    // itermRelaxType
    sbuf_write_u8(dst, 0);    // absoluteControlGain
    sbuf_write_u8(dst, 0);    // throttleBoost
    sbuf_write_u8(dst, 0);    // acroTrainerAngleLimit
    sbuf_write_u16(dst, 45);  // feedforward_roll
    sbuf_write_u16(dst, 45);  // feedforward_pitch
    sbuf_write_u16(dst, 45);  // feedforward_yaw
    sbuf_write_u8(dst, 0);    // antiGravityMode
    sbuf_write_u8(dst, 0);    // dMinRoll
    sbuf_write_u8(dst, 0);    // dMinPitch
    sbuf_write_u8(dst, 0);    // dMinYaw
    sbuf_write_u8(dst, 0);    // dMinGain
    sbuf_write_u8(dst, 0);    // dMinAdvance
    sbuf_write_u8(dst, 0);    // useIntegratedYaw
    sbuf_write_u8(dst, 0);    // integratedYawRelax
    sbuf_write_u8(dst, 0);    // motorOutputLimit
    sbuf_write_u8(dst, 0);    // autoProfileCellCount
    sbuf_write_u8(dst, 0);    // idleMinRpm
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_mode_ranges(sbuf_t *dst)
{
    for (uint8_t i = 0; i < 20; i++) {
        sbuf_write_u8(dst, 0);    // boxId
        sbuf_write_u8(dst, 0);    // auxChannelIndex
        sbuf_write_u8(dst, 48);   // range startStep (900+48*25 = 2100 -> never active)
        sbuf_write_u8(dst, 48);   // range endStep
    }
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_boxnames(sbuf_t *dst)
{
    static const char names[] = "ARM;ANGLE;HORIZON;BEEPER;FAILSAFE;AIRMODE;";
    sbuf_write_data(dst, names, sizeof(names) - 1);
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_boxids(sbuf_t *dst)
{
    static const uint8_t ids[] = {0, 1, 2, 13, 27, 28};
    sbuf_write_data(dst, ids, sizeof(ids));
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_motor_config(sbuf_t *dst)
{
    sbuf_write_u16(dst, 1070);  // minthrottle
    sbuf_write_u16(dst, 2000);  // maxthrottle
    sbuf_write_u16(dst, 1000);  // mincommand
    sbuf_write_u8(dst, 4);      // motorCount
    sbuf_write_u8(dst, 50);     // motorPoleCount
    sbuf_write_u8(dst, 1);      // useDshotTelemetry
    sbuf_write_u8(dst, 0);      // motorBidirectional
    return MSP_RESULT_ACK;
}

// ============================================================
// Phase 2: Real-time monitoring
// ============================================================

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_motor(sbuf_t *dst)
{
    for (uint8_t i = 0; i < 8; i++) {
        const SRV_Channel *ch = SRV_Channels::srv_channel(i);
        uint16_t pwm = 1000;
        if (ch != nullptr) {
            pwm = ch->get_output_pwm();
        }
        sbuf_write_u16(dst, pwm);
    }
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_raw_imu(sbuf_t *dst)
{
    const AP_InertialSensor &ins = AP::ins();
    const Vector3f &accel = ins.get_accel();
    const Vector3f &gyro = ins.get_gyro();

    sbuf_write_u16(dst, int16_t(accel.x * 512.0f));
    sbuf_write_u16(dst, int16_t(accel.y * 512.0f));
    sbuf_write_u16(dst, int16_t(accel.z * 512.0f));
    sbuf_write_u16(dst, int16_t(gyro.x * RAD_TO_DEG * 16.0f));
    sbuf_write_u16(dst, int16_t(gyro.y * RAD_TO_DEG * 16.0f));
    sbuf_write_u16(dst, int16_t(gyro.z * RAD_TO_DEG * 16.0f));
    sbuf_write_u16(dst, 0);  // mag x
    sbuf_write_u16(dst, 0);  // mag y
    sbuf_write_u16(dst, 0);  // mag z
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_rc_8ch(sbuf_t *dst)
{
    for (uint8_t i = 0; i < 8; i++) {
        uint16_t val = RC_Channels::get_radio_in(i);
        if (val == 0) val = 1500;
        sbuf_write_u16(dst, val);
    }
    return MSP_RESULT_ACK;
}

// ============================================================
// Phase 3: PID read/write
// ============================================================

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_pid(sbuf_t *dst)
{
    AP_Param *p_param;
    float pid_vals[3][3] = {};  // [roll/pitch/yaw][P/I/D]

    static const char *pid_names[] = {
        "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D",
        "ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D",
        "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D",
    };

    for (uint8_t i = 0; i < 9; i++) {
        enum ap_var_type ptype;
        p_param = AP_Param::find(pid_names[i], &ptype);
        if (p_param != nullptr) {
            pid_vals[i / 3][i % 3] = p_param->cast_to_float(ptype);
        }
    }

    for (uint8_t axis = 0; axis < 3; axis++) {
        uint8_t p = constrain_int16(int16_t(pid_vals[axis][0] * 1000.0f), 0, 255);
        uint8_t i = constrain_int16(int16_t(pid_vals[axis][1] * 1000.0f), 0, 255);
        uint8_t d = constrain_int16(int16_t(pid_vals[axis][2] * 10000.0f), 0, 255);
        sbuf_write_u8(dst, p);
        sbuf_write_u8(dst, i);
        sbuf_write_u8(dst, d);
    }

    // BF expects 3 more PID groups (level, mag, vel) - pad with zeros
    for (uint8_t i = 0; i < 18; i++) {
        sbuf_write_u8(dst, 0);
    }
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_rc_tuning(sbuf_t *dst)
{
    sbuf_write_u8(dst, 100);  // rcRate (1.0 * 100)
    sbuf_write_u8(dst, 70);   // rcExpo (0.70 * 100)
    sbuf_write_u8(dst, 40);   // rollRate (actual rate / 10)
    sbuf_write_u8(dst, 40);   // pitchRate
    sbuf_write_u8(dst, 40);   // yawRate
    sbuf_write_u8(dst, 0);    // dynThrPID (deprecated)
    sbuf_write_u8(dst, 0);    // thrMid (deprecated)
    sbuf_write_u8(dst, 0);    // thrExpo (deprecated)
    sbuf_write_u16(dst, 0);   // tpa_breakpoint
    sbuf_write_u8(dst, 70);   // rcYawExpo
    sbuf_write_u8(dst, 100);  // rcYawRate
    sbuf_write_u8(dst, 100);  // rcPitchRate
    sbuf_write_u8(dst, 0);    // throttle_limit_type
    sbuf_write_u8(dst, 100);  // throttle_limit_percent
    sbuf_write_u16(dst, 0);   // rate_limit_roll
    sbuf_write_u16(dst, 0);   // rate_limit_pitch
    sbuf_write_u16(dst, 0);   // rate_limit_yaw
    sbuf_write_u8(dst, 4);    // rates_type (BETAFLIGHT)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_rc_deadband(sbuf_t *dst)
{
    sbuf_write_u8(dst, 0);    // deadband
    sbuf_write_u8(dst, 0);    // yaw_deadband
    sbuf_write_u8(dst, 0);    // alt_hold_deadband
    sbuf_write_u16(dst, 1050); // deadband3d_throttle
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_sensor_alignment(sbuf_t *dst)
{
    sbuf_write_u8(dst, 1);    // gyro_align (CW0)
    sbuf_write_u8(dst, 1);    // acc_align (CW0)
    sbuf_write_u8(dst, 0);    // mag_align
    sbuf_write_u8(dst, 0);    // gyro_detection_flags
    sbuf_write_u16(dst, 0);   // gyroToUse
    sbuf_write_u16(dst, 0);   // gyro_1_align
    sbuf_write_u16(dst, 0);   // gyro_2_align
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_battery_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 33);   // vbatmincellvoltage (3.3V * 10)
    sbuf_write_u8(dst, 43);   // vbatmaxcellvoltage (4.3V * 10)
    sbuf_write_u8(dst, 30);   // vbatwarningcellvoltage (3.0V * 10)
    sbuf_write_u16(dst, 2200); // batteryCapacity
    sbuf_write_u8(dst, 1);    // voltageMeterSource (ADC)
    sbuf_write_u8(dst, 1);    // currentMeterSource (ADC)
    sbuf_write_u16(dst, 33);  // vbatmincellvoltage (3.3V * 100, newer protocol)
    sbuf_write_u16(dst, 430); // vbatmaxcellvoltage (4.3V * 100)
    sbuf_write_u16(dst, 350); // vbatwarningcellvoltage (3.5V * 100)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_dataflash_summary(sbuf_t *dst)
{
    sbuf_write_u8(dst, 0);    // flags (not supported/ready)
    sbuf_write_u32(dst, 0);   // sectors
    sbuf_write_u32(dst, 0);   // totalSize
    sbuf_write_u32(dst, 0);   // usedSize
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_sensor_config(sbuf_t *dst)
{
    sbuf_write_u8(dst, 1);    // acc_hardware (present)
    sbuf_write_u8(dst, 1);    // baro_hardware (present)
    sbuf_write_u8(dst, 1);    // mag_hardware (present)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_voltage_meters(sbuf_t *dst)
{
    sbuf_write_u8(dst, 0);    // id
    sbuf_write_u8(dst, 110);  // voltage (11.0V / 0.1)
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_out_current_meters(sbuf_t *dst)
{
    sbuf_write_u8(dst, 0);    // id
    sbuf_write_u16(dst, 0);   // mAhDrawn
    sbuf_write_u16(dst, 0);   // amperage (0.01A)
    return MSP_RESULT_ACK;
}

// ============================================================
// Phase 3: SET commands (write to ArduPilot)
// ============================================================

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_pid(sbuf_t *src)
{
    static const char *pid_names[] = {
        "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D",
        "ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D",
        "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D",
    };

    for (uint8_t i = 0; i < 9; i++) {
        uint8_t val = sbuf_read_u8(src);
        float fval;
        if ((i % 3) == 2) {
            fval = float(val) / 10000.0f;  // D term
        } else {
            fval = float(val) / 1000.0f;   // P and I terms
        }
        AP_Param::set_and_save_by_name(pid_names[i], fval);
    }
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_rc_tuning(sbuf_t *src)
{
    // Read but don't apply (ArduPilot rates work differently)
    (void)src;
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_filter_config(sbuf_t *src)
{
    (void)src;
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_pid_advanced(sbuf_t *src)
{
    (void)src;
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_mode_range(sbuf_t *src)
{
    (void)src;
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_set_arming_disabled(sbuf_t *src)
{
    (void)src;
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_eeprom_write()
{
    AP_Param::flush();
    return MSP_RESULT_ACK;
}

MSPCommandResult AP_MSP_Telem_Configurator::msp_process_in_reboot()
{
    AP_Param::flush();
    hal.scheduler->delay(100);
    hal.scheduler->reboot(false);
    return MSP_RESULT_ACK;
}

#endif //HAL_MSP_ENABLED
