#pragma once

#include "targets.h"

#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)

#include <stdint.h>
#include "DriftAssist.h"

constexpr uint8_t FC_PID_AXES = 3;
constexpr uint8_t FC_PID_COLUMNS = 4;
constexpr uint8_t FC_PID_TERM_COUNT = FC_PID_AXES * FC_PID_COLUMNS;
constexpr uint8_t FC_RATE_FF_TERM_COUNT = FC_PID_AXES;
constexpr uint8_t FC_FEEDBACK_REVERSE_MASK = (1U << FC_PID_AXES) - 1;
constexpr uint8_t FC_LEGACY_FEEDBACK_REVERSE = 0xFF;
constexpr uint8_t FC_ANGLE_RATE_LIMIT_AXIS_COUNT = 2;
constexpr uint16_t FC_ANGLE_RATE_LIMIT_MIN_DPS = 1;
constexpr uint16_t FC_ANGLE_RATE_LIMIT_MAX_DPS = 1000;
constexpr uint16_t FC_ANGLE_RATE_LIMIT_DEFAULT_DPS = 100;
constexpr uint8_t FC_MIXER_COLUMNS = 4;
constexpr uint8_t FC_MIXER_MAX_MOTORS = 8;
constexpr uint8_t FC_MIXER_VALUE_COUNT = FC_MIXER_COLUMNS * FC_MIXER_MAX_MOTORS;
constexpr uint8_t FC_ORIENTATION_VALUE_COUNT = 9;
constexpr uint8_t FC_IMU_AXIS_COUNT = 3;
constexpr uint8_t FC_PWM_OUTPUT_MAX_COUNT = 16;
constexpr uint8_t FC_MODE_CHANNEL_MIN = 4; // CH5, zero-based
constexpr uint8_t FC_MODE_CHANNEL_MAX = 15; // CH16, zero-based
constexpr uint8_t FC_MODE_CHANNEL_DEFAULT = 5; // CH6, zero-based
constexpr uint8_t FC_ARM_CHANNEL_DEFAULT = 4; // CH5, zero-based
constexpr uint8_t FC_WIFI_CHANNEL_DEFAULT = 6; // CH7, zero-based
constexpr uint16_t FC_CHANNEL_RANGE_MIN_US = 900;
constexpr uint16_t FC_CHANNEL_RANGE_MAX_US = 2100;
constexpr uint16_t FC_PWM_LIMIT_MIN_US = 500;
constexpr uint16_t FC_PWM_LIMIT_MAX_US = 2500;
constexpr uint16_t FC_PWM_LIMIT_DEFAULT_MIN_US = 1000;
constexpr uint16_t FC_PWM_LIMIT_DEFAULT_CENTER_US = 1500;
constexpr uint16_t FC_PWM_LIMIT_DEFAULT_MAX_US = 2000;
constexpr uint8_t FC_DTERM_LPF_MIN_HZ = 5;
constexpr uint8_t FC_DTERM_LPF_MAX_HZ = 100;
constexpr uint8_t FC_DTERM_LPF_DEFAULT_HZ = 0;
constexpr uint8_t FC_GYRO_LPF_MIN_HZ = 5;
constexpr uint8_t FC_GYRO_LPF_MAX_HZ = 100;
constexpr uint8_t FC_GYRO_LPF_DEFAULT_HZ = 0;
constexpr uint8_t FC_ANGLE_RATE_LPF_MIN_HZ = 1;
constexpr uint8_t FC_ANGLE_RATE_LPF_MAX_HZ = 100;
constexpr uint8_t FC_ANGLE_RATE_LPF_DEFAULT_HZ = 5;

enum FlightControlMode : uint8_t
{
    FLIGHT_CONTROL_MODE_MANUAL = 0,
    FLIGHT_CONTROL_MODE_RATE,
    FLIGHT_CONTROL_MODE_ANGLE,
    FLIGHT_CONTROL_MODE_COUNT,
};

enum FlightControlGyroBiasMode : uint8_t
{
    FLIGHT_CONTROL_GYRO_BIAS_CONFIGURED = 0,
    FLIGHT_CONTROL_GYRO_BIAS_ARM_SAMPLE,
    FLIGHT_CONTROL_GYRO_BIAS_MODE_COUNT,
};

struct FlightControlChannelRange
{
    uint16_t startUs;
    uint16_t endUs;
};

struct FlightControlPwmOutputLimits
{
    uint16_t minUs;
    uint16_t centerUs;
    uint16_t maxUs;
};

struct FlightControlRateTuning
{
    int16_t pid[FC_PID_TERM_COUNT] = {};
    int16_t feedforward[FC_RATE_FF_TERM_COUNT] = {};
    uint8_t feedbackReverseMask = 0;

    bool UsesLegacyFeedback() const { return feedbackReverseMask == FC_LEGACY_FEEDBACK_REVERSE; }
    bool FeedbackReversed(uint8_t axis) const
    {
        return UsesLegacyFeedback() ? pid[axis * FC_PID_COLUMNS] < 0 : (feedbackReverseMask & (1U << axis)) != 0;
    }
};

inline bool FlightControlRangeIsActive(const FlightControlChannelRange &range, uint16_t channelUs)
{
    return range.startUs < range.endUs && channelUs >= range.startUs && channelUs < range.endUs;
}

class FlightControlConfig
{
public:
    void Load();
    bool Commit(const FlightControlRateTuning *newRateTuning = nullptr);
    void SetDefaults();
    const DriftAssistSettings &GetDriftAssist() const { return m_drift; }
    void SetDriftAssist(const DriftAssistSettings &settings);
    uint32_t GetRevision() const { return m_revision; }
    bool DriftMixerCompatible() const;
    bool DriftChannelCompatible() const;

    FlightControlRateTuning GetRateTuning() const;
    const int16_t *GetAnglePid() const { return m_anglePid; }
    uint16_t GetAngleRateLimitDps(uint8_t axis) const
    {
        return axis < FC_ANGLE_RATE_LIMIT_AXIS_COUNT
            ? m_angleRateLimitDps[axis]
            : FC_ANGLE_RATE_LIMIT_DEFAULT_DPS;
    }
    uint8_t GetDtermLpfHz() const { return m_dtermLpfHz; }
    uint8_t GetGyroLpfHz() const { return m_gyroLpfHz; }
    uint8_t GetAngleRateLpfHz() const { return m_angleRateLpfHz; }
    FlightControlGyroBiasMode GetGyroBiasMode() const { return m_gyroBiasMode; }
    bool GetModeEnabled(FlightControlMode mode) const { return mode != FLIGHT_CONTROL_MODE_MANUAL && m_modeEnabled[mode]; }
    uint8_t GetModeChannel(FlightControlMode mode) const { return m_modeChannels[mode]; }
    const FlightControlChannelRange &GetModeRange(FlightControlMode mode) const { return m_modeRanges[mode]; }
    bool GetWifiCoexistEnabled() const { return m_wifiCoexistEnabled; }
    uint8_t GetWifiCoexistChannel() const { return m_wifiCoexistChannel; }
    const FlightControlChannelRange &GetWifiCoexistRange() const { return m_wifiCoexistRange; }
    bool GetArmMode() const { return m_armMode; }
    uint8_t GetArmChannel() const { return m_armChannel; }
    const FlightControlChannelRange &GetArmRange() const { return m_armRange; }
    const float *GetMixer() const { return m_mixer; }
    uint8_t GetMixerCount() const { return m_mixerCount; }
    bool GetMixerOutputServo(uint8_t output) const
    {
        return output < FC_MIXER_MAX_MOTORS && m_mixerOutputServo[output];
    }
    void GetOrientation(float (&orientation)[FC_ORIENTATION_VALUE_COUNT]) const;
    bool CopySavedOrientationIfChanged(float (&orientation)[FC_ORIENTATION_VALUE_COUNT]) const;
    const float *GetGyroBias() const { return m_gyroBias; }
    const float *GetAccelBias() const { return m_accelBias; }
    const float *GetAccelScale() const { return m_accelScale; }
    const FlightControlPwmOutputLimits &GetPwmOutputLimits(uint8_t output) const { return m_pwmOutputLimits[output]; }
    bool GetPwmOutputWifiEnabled() const { return m_pwmOutputWifiEnabled; }
    uint16_t GetPwmOutputWifiValue(uint8_t output) const { return m_pwmOutputWifiValues[output]; }
    bool IsModified() const { return m_modified; }

    void SetAnglePid(uint8_t index, int16_t value);
    void SetAngleRateLimitDps(uint8_t axis, int valueDps);
    void SetDtermLpfHz(int frequencyHz);
    void SetGyroLpfHz(int frequencyHz);
    void SetAngleRateLpfHz(int frequencyHz);
    void SetGyroBiasMode(FlightControlGyroBiasMode mode);
    void SetModeEnabled(FlightControlMode mode, bool enabled);
    void SetModeChannel(FlightControlMode mode, uint8_t channel);
    void SetModeRange(FlightControlMode mode, uint16_t startUs, uint16_t endUs);
    void SetWifiCoexistEnabled(bool enabled);
    void SetWifiCoexistChannel(uint8_t channel);
    void SetWifiCoexistRange(uint16_t startUs, uint16_t endUs);
    void SetArmMode(bool enabled);
    void SetArmChannel(uint8_t channel);
    void SetArmRange(uint16_t startUs, uint16_t endUs);
    void SetMixer(const float *values, uint8_t count);
    void SetMixerOutputServo(uint8_t output, bool isServo);
    void SetOrientation(const float *values, uint8_t count);
    void SetGyroBias(const float *values, uint8_t count);
    void SetAccelBias(const float *values, uint8_t count);
    void SetAccelScale(const float *values, uint8_t count);
    void SetPwmOutputLimits(uint8_t output, uint16_t minUs, uint16_t centerUs, uint16_t maxUs);
    void SetPwmOutputWifiEnabled(bool enabled);
    void SetPwmOutputWifiValue(uint8_t output, uint16_t valueUs);

private:
    void PublishSavedOrientation(const float (&orientation)[FC_ORIENTATION_VALUE_COUNT]);

    FlightControlRateTuning m_savedRateTuning;
    int16_t m_anglePid[FC_PID_TERM_COUNT] = {};
    uint16_t m_angleRateLimitDps[FC_ANGLE_RATE_LIMIT_AXIS_COUNT] = {
        FC_ANGLE_RATE_LIMIT_DEFAULT_DPS,
        FC_ANGLE_RATE_LIMIT_DEFAULT_DPS,
    };
    uint8_t m_dtermLpfHz = FC_DTERM_LPF_DEFAULT_HZ;
    uint8_t m_gyroLpfHz = FC_GYRO_LPF_DEFAULT_HZ;
    uint8_t m_angleRateLpfHz = FC_ANGLE_RATE_LPF_DEFAULT_HZ;
    FlightControlGyroBiasMode m_gyroBiasMode = FLIGHT_CONTROL_GYRO_BIAS_CONFIGURED;
    float m_mixer[FC_MIXER_VALUE_COUNT] = {};
    bool m_mixerOutputServo[FC_MIXER_MAX_MOTORS] = {};
    float m_orientation[FC_ORIENTATION_VALUE_COUNT] = {};
    float m_savedOrientation[FC_ORIENTATION_VALUE_COUNT] = {};
    float m_gyroBias[FC_IMU_AXIS_COUNT] = {};
    float m_accelBias[FC_IMU_AXIS_COUNT] = {};
    float m_accelScale[FC_IMU_AXIS_COUNT] = {1.0f, 1.0f, 1.0f};
    FlightControlPwmOutputLimits m_pwmOutputLimits[FC_PWM_OUTPUT_MAX_COUNT] = {};
    bool m_pwmOutputWifiEnabled = false;
    uint16_t m_pwmOutputWifiValues[FC_PWM_OUTPUT_MAX_COUNT] = {};
    uint8_t m_mixerCount = 0;
    bool m_modeEnabled[FLIGHT_CONTROL_MODE_COUNT] = {};
    uint8_t m_modeChannels[FLIGHT_CONTROL_MODE_COUNT] = {};
    FlightControlChannelRange m_modeRanges[FLIGHT_CONTROL_MODE_COUNT] = {};
    bool m_wifiCoexistEnabled = false;
    uint8_t m_wifiCoexistChannel = FC_WIFI_CHANNEL_DEFAULT;
    FlightControlChannelRange m_wifiCoexistRange = {1700, 2100};
    bool m_armMode = false;
    uint8_t m_armChannel = FC_ARM_CHANNEL_DEFAULT;
    FlightControlChannelRange m_armRange = {};
    DriftAssistSettings m_drift;
    uint32_t m_revision = 0;
    bool m_modified = false;
};

extern FlightControlConfig flightControlConfig;

#endif
