#if defined(TARGET_RX)

#include "devServoOutput.h"
#include "OTA.h"
#include "PWM.h"
#include "config.h"
#include "crsf_protocol.h"
#include "logging.h"
#include "rxtx_intf.h"

#if defined(PLATFORM_ESP32)
#include <driver/gpio.h>
#include <driver/periph_ctrl.h>
#endif
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
#include "devFlightControl.h"
#include "FlightControlConfig.h"
#if defined(PLATFORM_ESP32)
#include "devWIFI.h"
#endif
#endif

static int8_t servoPins[PWM_MAX_CHANNELS];
static pwm_channel_t pwmChannels[PWM_MAX_CHANNELS];
static uint16_t pwmChannelValues[PWM_MAX_CHANNELS];
static bool initialized = false;
uint16_t servoOutputModeToFrequency(eServoOutputMode mode);

#if defined(PLATFORM_ESP32)
static DShotRMT *dshotInstances[PWM_MAX_CHANNELS] = {nullptr};
const uint8_t RMT_MAX_CHANNELS = 8;
#endif

// true when the RX has a new channels packet
static volatile bool newChannelsAvailable;
static uint32_t lastUpdate;
// Absolute max failsafe time if no update is received, regardless of LQ
static constexpr uint32_t FAILSAFE_ABS_TIMEOUT_MS = 1000U;
static constexpr uint32_t DISCONNECTED_UPDATE_MS = 10;

#if defined(PLATFORM_ESP32) && defined(TARGET_RX)
static volatile int reservedPin = -1;
#if defined(PLATFORM_ESP32_C3)
static constexpr uint32_t AM32_RESUME_MARKER = 0xA63220C3;
RTC_NOINIT_ATTR static uint32_t am32ResumeMarker;
RTC_NOINIT_ATTR static uint32_t am32ResumePin;
static bool am32ResumeLocked = false;
#endif
bool servoReserveOutputPin(uint8_t pin)
{
    if (reservedPin != -1) return false;
    int ch = -1;
    for (int i = 0; i < GPIO_PIN_PWM_OUTPUTS_COUNT; ++i)
        if (GPIO_PIN_PWM_OUTPUTS[i] == pin) ch = i;
    if (ch < 0 || !initialized ||
        (eServoOutputMode)config.GetPwmChannel(ch)->val.mode >= somSerial) return false;
#if defined(PLATFORM_ESP32_C3)
    am32ResumeMarker = AM32_RESUME_MARKER;
    am32ResumePin = pin;
    am32ResumeLocked = true;
#endif
    reservedPin = pin;
    // Give an in-flight servo update time to finish before detaching its driver.
    delay(2);
    if (dshotInstances[ch]) {
        delete dshotInstances[ch];
        dshotInstances[ch] = nullptr;
    } else if (pwmChannels[ch] >= 0) {
        PWM.release(pwmChannels[ch]);
        pwmChannels[ch] = -1;
    }
    gpio_reset_pin((gpio_num_t)pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
    return true;
}

void servoRestoreOutputPin(uint8_t pin)
{
    if (reservedPin != pin) return;
    int ch = -1;
    for (int i = 0; i < GPIO_PIN_PWM_OUTPUTS_COUNT; ++i)
        if (GPIO_PIN_PWM_OUTPUTS[i] == pin) ch = i;
    if (ch < 0) return;
    gpio_reset_pin((gpio_num_t)pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    const auto mode = (eServoOutputMode)config.GetPwmChannel(ch)->val.mode;
    if (mode == somDShot || mode == somDShot3D) {
        uint8_t rmtChannel = 0;
        for (int i = 0; i < ch; ++i) {
            const auto prevMode = (eServoOutputMode)config.GetPwmChannel(i)->val.mode;
            if (prevMode == somDShot || prevMode == somDShot3D) ++rmtChannel;
        }
        dshotInstances[ch] = new DShotRMT((gpio_num_t)pin, (rmt_channel_t)rmtChannel);
        dshotInstances[ch]->begin(DSHOT300, false);
    } else {
        const auto frequency = servoOutputModeToFrequency(mode);
        if (frequency) pwmChannels[ch] = PWM.allocate(pin, frequency);
    }
    pwmChannelValues[ch] = UINT16_MAX;
    newChannelsAvailable = false;
    reservedPin = -1;
}
#endif

#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
static bool flightControlMotorOutputEnabled()
{
    if (!flightControlConfig.GetArmMode())
    {
        return true;
    }

    const uint8_t armChannel = flightControlConfig.GetArmChannel();
    const uint32_t rawArm = ChannelData[armChannel];
    if (rawArm == CRSF_CHANNEL_VALUE_UNSET || rawArm > CRSF_CHANNEL_VALUE_EXT_MAX)
    {
        return false;
    }
    return FlightControlRangeIsActive(
        flightControlConfig.GetArmRange(), CRSF_to_US(rawArm));
}
#endif

typedef void (*servoWrite_fn)(uint8_t ch, uint16_t us);

void ICACHE_RAM_ATTR servoNewChannelsAvailable()
{
    newChannelsAvailable = true;
}

uint16_t servoOutputModeToFrequency(eServoOutputMode mode)
{
    switch (mode)
    {
    case som50Hz:
        return 50U;
    case som60Hz:
        return 60U;
    case som100Hz:
        return 100U;
    case som160Hz:
        return 160U;
    case som333Hz:
        return 333U;
    case som400Hz:
        return 400U;
    case som10KHzDuty:
        return 10000U;
    default:
        return 0;
    }
}

static void servoWriteDshot(eServoOutputMode chMode, uint8_t ch, uint16_t us)
{
#if defined(PLATFORM_ESP32)
    // DBGLN("Writing DShot output: us: %u, ch: %d", us, ch);
    if (dshotInstances[ch] == nullptr)
        return;

    // check if we actually want a pulse (for no-pulse failsafe)
    if (us > 0)
    {
        uint16_t dshotVal;
        us = constrain(us, 1000, 2000);
        if (chMode == somDShot)
        {
            if (us == 1000) { // stopped
                dshotVal = DSHOT_CMD_MOTOR_STOP;
            }
            else {
                dshotVal = fmap(us, 1001, 2000, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX); // Convert PWM signal in us to DShot value
            }
        }
        else // somDShot3D
        {
            if (us == 1500) { // stopped
                dshotVal = DSHOT_CMD_MOTOR_STOP;
            }
            else if (us > 1500) { // forward
                dshotVal = fmap(us, 1501, 2000, 1048, 2047);
            }
            else { // reverse
                dshotVal = fmap(us, 1499, 1000, 48, 1047);
            }
        }
        dshotInstances[ch]->send_dshot_value(dshotVal);
    }
    else
    {
        // getting an actual zero microsecond command means the failsafe mode is no-pulse
        dshotInstances[ch]->set_looping(false);
    }
#endif /* PLATFORM_ESP32 */
}

static void servoWrite(uint8_t ch, uint16_t us)
{
#if defined(PLATFORM_ESP32) && defined(TARGET_RX)
    if (servoPins[ch] == reservedPin || GPIO_PIN_PWM_OUTPUTS[ch] == reservedPin) return;
#if defined(PLATFORM_ESP32_C3)
    if (am32ResumeLocked && GPIO_PIN_PWM_OUTPUTS[ch] == am32ResumePin) return;
#endif
#endif
    const rx_config_pwm_t *chConfig = config.GetPwmChannel(ch);
    const eServoOutputMode chMode = (eServoOutputMode)chConfig->val.mode;
    if (chMode == somDShot || chMode == somDShot3D)
    {
        servoWriteDshot(chMode, ch, us);
    }
    else if (servoPins[ch] != UNDEF_PIN && pwmChannelValues[ch] != us)
    {
        pwmChannelValues[ch] = us;
        if (chMode == somOnOff)
        {
            bool high = us > 1500;
            if (chConfig->val.signalPolarityInverted)
            {
                high = !high;
            }
            digitalWrite(servoPins[ch], high);
        }
        else if (chMode == som10KHzDuty)
        {
            uint16_t duty = constrain(us, 1000, 2000) - 1000;
            if (chConfig->val.signalPolarityInverted)
            {
                duty = 1000U - duty;
            }
            PWM.setDuty(pwmChannels[ch], duty);
        }
        else
        {
            const uint16_t pulseUs = us / (chConfig->val.narrow + 1);
            if (chConfig->val.signalPolarityInverted)
            {
                PWM.setMicrosecondsPolarityInverted(pwmChannels[ch], pulseUs);
            }
            else
            {
                PWM.setMicroseconds(pwmChannels[ch], pulseUs);
            }
        }
    }
}

static uint16_t failsafePositionUs(const rx_config_pwm_t *chConfig)
{
    uint16_t us = chConfig->val.failsafe + US_CHANNEL_VALUE_MIN;
    if (chConfig->val.inverted)
    {
        us = (2 * US_CHANNEL_VALUE_CENTER) - us;
    }
    return us;
}

static void servosFailsafe()
{
    for (int ch = 0 ; ch < GPIO_PIN_PWM_OUTPUTS_COUNT ; ++ch)
    {
        const rx_config_pwm_t *chConfig = config.GetPwmChannel(ch);
        if (chConfig->val.failsafeMode == PWMFAILSAFE_SET_POSITION) {
            // Always write the failsafe position even if the servo has never been started,
            // so all the servos go to their expected position
            servoWrite(ch, failsafePositionUs(chConfig));
        }
        else if (chConfig->val.failsafeMode == PWMFAILSAFE_NO_PULSES) {
            servoWrite(ch, 0);
        }
        else if (chConfig->val.failsafeMode == PWMFAILSAFE_LAST_POSITION) {
            // do nothing
        }
    }
}

static void servosEnterFailsafe()
{
    newChannelsAvailable = false;
    lastUpdate = 0;

    // Outputs are only allocated after the RX has reached connected once.
    if (initialized)
    {
        servosFailsafe();
    }
}

#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
static uint16_t mapServoOutput(uint8_t ch, uint16_t us)
{
    constexpr int32_t INPUT_MIN_US = 988;
    constexpr int32_t INPUT_CENTER_US = 1500;
    constexpr int32_t INPUT_MAX_US = 2012;
    const FlightControlPwmOutputLimits &limits = flightControlConfig.GetPwmOutputLimits(ch);
    const int32_t input = constrain(us, INPUT_MIN_US, INPUT_MAX_US);

    if (input <= INPUT_CENTER_US)
    {
        return limits.minUs +
            (input - INPUT_MIN_US) * (limits.centerUs - limits.minUs) /
            (INPUT_CENTER_US - INPUT_MIN_US);
    }
    return limits.centerUs +
        (input - INPUT_CENTER_US) * (limits.maxUs - limits.centerUs) /
        (INPUT_MAX_US - INPUT_CENTER_US);
}

static uint16_t invertMappedServoOutput(uint8_t ch, uint16_t us)
{
    const FlightControlPwmOutputLimits &limits = flightControlConfig.GetPwmOutputLimits(ch);
    const int32_t input = constrain(us, limits.minUs, limits.maxUs);

    if (input <= limits.centerUs)
    {
        return limits.maxUs -
            (input - limits.minUs) * (limits.maxUs - limits.centerUs) /
            (limits.centerUs - limits.minUs);
    }
    return limits.centerUs -
        (input - limits.centerUs) * (limits.centerUs - limits.minUs) /
        (limits.maxUs - limits.centerUs);
}

static bool usesConfigurablePwmLimits(const rx_config_pwm_t *chConfig)
{
    const uint16_t frequency = servoOutputModeToFrequency((eServoOutputMode)chConfig->val.mode);
    return frequency >= 50U && frequency <= 500U;
}
#endif

static void servoCalcAllChannels(servoWrite_fn write)
{
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
    const FlightControlMixerOutput &mixerOutput = flightControlGetMixerOutput();
    const bool motorOutputEnabled = flightControlMotorOutputEnabled();
#endif
    for (int ch = 0 ; ch < GPIO_PIN_PWM_OUTPUTS_COUNT ; ++ch)
    {
        const rx_config_pwm_t *chConfig = config.GetPwmChannel(ch);
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
        // Per-channel mixer mode: use flight control mixer output
        if (chConfig->val.mixerMode)
        {
            if (ch < mixerOutput.motorCount)
            {
                const bool isServo = flightControlConfig.GetMixerOutputServo(ch);
                if (motorOutputEnabled || isServo)
                {
                    uint16_t us = mixerOutput.motorUs[ch];
                    if (chConfig->val.inverted)
                    {
                        us = (2 * US_CHANNEL_VALUE_CENTER) - us;
                    }
                    if (usesConfigurablePwmLimits(chConfig))
                    {
                        us = mapServoOutput(ch, us);
                    }
                    write(ch, us);
                }
                else
                {
                    if (chConfig->val.failsafeMode == PWMFAILSAFE_SET_POSITION) {
                        write(ch, failsafePositionUs(chConfig));
                    }
                    else if (chConfig->val.failsafeMode == PWMFAILSAFE_NO_PULSES) {
                        write(ch, 0);
                    }
                }
            }
            continue;
        }
#endif
        const unsigned crsfVal = ChannelData[chConfig->val.inputChannel];
        // crsfVal might be unset if this is a switch channel, and it has not been
        // received yet. Delay initializing the servo until the channel is valid
        if (crsfVal == CRSF_CHANNEL_VALUE_UNSET)
        {
            continue;
        }

        uint16_t us;
        if (chConfig->val.stretched)
        {
            if (OtaIsFullRes)
                us = fmap(crsfVal, CRSF_CHANNEL_VALUE_EXT_MIN, CRSF_CHANNEL_VALUE_EXT_MAX, US_CHANNEL_VALUE_MIN, US_CHANNEL_VALUE_MAX);
            else
                us = fmap(crsfVal, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX, US_CHANNEL_VALUE_MIN, US_CHANNEL_VALUE_MAX);
        }
        else
        {
            us = CRSF_to_US(crsfVal);
        }
        // Flip the output around the mid-value if inverted
        // (1500 - usOutput) + 1500
        if (chConfig->val.inverted)
        {
            us = (2 * US_CHANNEL_VALUE_CENTER) - us;
        }
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
        if (usesConfigurablePwmLimits(chConfig))
        {
            us = mapServoOutput(ch, us);
        }
#endif
        write(ch, us);
    } /* for each servo */
}

static void servoUsToFailsafeConfig(uint8_t ch, uint16_t us)
{
    rx_config_pwm_t newPwmCh;
    newPwmCh.raw = config.GetPwmChannel(ch)->raw;
    newPwmCh.val.failsafe = constrain(us, US_CHANNEL_VALUE_MIN, US_CHANNEL_VALUE_MAX) - US_CHANNEL_VALUE_MIN;
    //DBGLN("FSCH(%u) us=%u", ch, us);
    config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

void servoCurrentToFailsafeConfig()
{
    servoCalcAllChannels(&servoUsToFailsafeConfig);
}

static void servosUpdate(unsigned long now)
{
    PWM.feedWatchdog();
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
    const bool outputEnabled = flightControlConfig.GetPwmOutputWifiEnabled();
    if (connectionState == wifiUpdate
#if defined(PLATFORM_ESP32)
        || (isFlightControlWifiCoexist() && outputEnabled)
#endif
    )
    {
        for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
        {
            const rx_config_pwm_t *chConfig = config.GetPwmChannel(ch);
            if (usesConfigurablePwmLimits(chConfig))
            {
                uint16_t us = outputEnabled
                    ? flightControlConfig.GetPwmOutputWifiValue(ch)
                    : 0U;
                if (outputEnabled && chConfig->val.inverted)
                {
                    us = invertMappedServoOutput(ch, us);
                }
                servoWrite(ch, us);
            }
        }
        return;
    }
#endif
    if (connectionState != connected || !connectionHasModelMatch || !teamraceHasModelMatch)
    {
        servosEnterFailsafe();
        return;
    }

    if (newChannelsAvailable)
    {
        newChannelsAvailable = false;
#if defined(PLATFORM_ESP32_C3) && defined(TARGET_RX)
        if (am32ResumeLocked && connectionState == connected)
        {
            for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
            {
                if (GPIO_PIN_PWM_OUTPUTS[ch] != am32ResumePin) continue;
                const unsigned throttle = ChannelData[config.GetPwmChannel(ch)->val.inputChannel];
                if (throttle != CRSF_CHANNEL_VALUE_UNSET && throttle <= CRSF_CHANNEL_VALUE_EXT_MAX && CRSF_to_US(throttle) <= 1000U)
                {
                    am32ResumeLocked = false;
                    am32ResumeMarker = 0;
                }
                break;
            }
        }
#endif
        lastUpdate = now;
        servoCalcAllChannels(&servoWrite);
    }     /* if newChannelsAvailable */

    // LQ goes to 0 (100 packets missed in a row)
    // OR last update older than FAILSAFE_ABS_TIMEOUT_MS
    // go to failsafe
    else if (lastUpdate && connectionState != wifiUpdate && ((getLq() == 0) || (now - lastUpdate > FAILSAFE_ABS_TIMEOUT_MS)))
    {
        servosFailsafe();
        lastUpdate = 0;
    }
}

static bool initialize()
{
    if (!OPT_HAS_SERVO_OUTPUT)
    {
        return false;
    }
#if defined(PLATFORM_ESP32_C3) && defined(TARGET_RX)
    am32ResumeLocked = am32ResumeMarker == AM32_RESUME_MARKER;
#endif

#if defined(PLATFORM_ESP32)
    uint8_t rmtCH = 0;
#endif
    for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    {
        pwmChannelValues[ch] = UINT16_MAX;
        pwmChannels[ch] = -1;
        int8_t pin = GPIO_PIN_PWM_OUTPUTS[ch];
#if defined(DEBUG_LOG) || defined(DEBUG_RCVR_LINKSTATS)
        // Disconnect the debug UART pins if DEBUG_LOG
        if (pin == U0RXD_GPIO_NUM || pin == U0TXD_GPIO_NUM)
        {
            pin = UNDEF_PIN;
        }
#endif
        // Mark servo pins that are being used for serial (or other purposes) as disconnected
        auto mode = (eServoOutputMode)config.GetPwmChannel(ch)->val.mode;
        if (mode >= somSerial)
        {
            pin = UNDEF_PIN;
        }
#if defined(PLATFORM_ESP32)
        else if (mode == somDShot || mode == somDShot3D)
        {
            if (rmtCH < RMT_MAX_CHANNELS)
            {
                auto gpio = (gpio_num_t)pin;
                auto rmtChannel = (rmt_channel_t)rmtCH;
                DBGLN("Initializing DShot: gpio: %u, ch: %d, rmtChannel: %u", gpio, ch, rmtChannel);
                pinMode(pin, OUTPUT);
                digitalWrite(pin, LOW);
                dshotInstances[ch] = new DShotRMT(gpio, rmtChannel); // Initialize the DShotRMT instance
                rmtCH++;
            }
            pin = UNDEF_PIN;
        }
#endif
        servoPins[ch] = pin;
        // Initialize all servos to low ASAP
        if (pin != UNDEF_PIN)
        {
            if (mode == somOnOff)
            {
                DBGLN("Initializing digital output: ch: %d, pin: %d", ch, pin);
            }
            else
            {
                DBGLN("Initializing PWM output: ch: %d, pin: %d", ch, pin);
            }

            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
    }
    return true;
}

static int event()
{
#if !defined(HAS_BASIC_FLIGHT_CONTROL)
    if (connectionState == wifiUpdate)
    {
        servosEnterFailsafe();
        for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
        {
            if (pwmChannels[ch] != -1)
            {
                PWM.release(pwmChannels[ch]);
                pwmChannels[ch] = -1;
            }
#if defined(PLATFORM_ESP32)
            if (dshotInstances[ch] != nullptr)
            {
                delete dshotInstances[ch];
                dshotInstances[ch] = nullptr;
            }
#endif
            servoPins[ch] = UNDEF_PIN;
        }
        return DURATION_NEVER;
    }
    if (connectionState != connected)
    {
        servosEnterFailsafe();
        // When disconnected, return a timeout to feed the ISR watchdog for the PWM signals
        return connectionState == disconnected ? DISCONNECTED_UPDATE_MS : DURATION_IMMEDIATELY;
    }
#endif
    if (!initialized && (connectionState == connected
#if defined(HAS_BASIC_FLIGHT_CONTROL)
        || connectionState == wifiUpdate
#endif
    ))
    {
        initialized = true;
        for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
        {
            const rx_config_pwm_t *chConfig = config.GetPwmChannel(ch);
            const auto frequency = servoOutputModeToFrequency((eServoOutputMode)chConfig->val.mode);
            if (frequency && servoPins[ch] != UNDEF_PIN)
            {
                pwmChannels[ch] = PWM.allocate(servoPins[ch], frequency);
            }
#if defined(PLATFORM_ESP32)
            else if ((eServoOutputMode)chConfig->val.mode == somDShot || (eServoOutputMode)chConfig->val.mode == somDShot3D)
            {
                dshotInstances[ch]->begin(DSHOT300, false); // Set DShot protocol and bidirectional DShot bool
            }
#endif
        }
    }
#if defined(HAS_BASIC_FLIGHT_CONTROL)
    if (connectionState != connected && connectionState != wifiUpdate)
    {
        servosEnterFailsafe();
        return connectionState == disconnected ? DISCONNECTED_UPDATE_MS : DURATION_IMMEDIATELY;
    }
#endif
    return DURATION_IMMEDIATELY;
}

static int timeout()
{
    servosUpdate(millis());
    // When disconnected, return a timeout to feed the ISR watchdog for the PWM signals
    return connectionState == disconnected ? DISCONNECTED_UPDATE_MS : DURATION_IMMEDIATELY;
}

#if defined(PLATFORM_ESP32)
// High priority constructor function to reset the hardware modules used for PWM/DShot output.
// Restarts can leave PWM/RMT peripherals running; so reset them early in the app start process.
__attribute__((constructor(101))) void resetEsp32PwmDevices()
{
    periph_module_reset(PERIPH_LEDC_MODULE);
    periph_module_reset(PERIPH_RMT_MODULE);
#if SOC_MCPWM_SUPPORTED
    periph_module_reset(PERIPH_PWM0_MODULE);
#if SOC_MCPWM_GROUPS > 1
    periph_module_reset(PERIPH_PWM1_MODULE);
#endif
#endif
}
#endif

device_t ServoOut_device = {
    .initialize = initialize,
    .start = nullptr,
    .event = event,
    .timeout = timeout,
    .subscribe = EVENT_CONNECTION_CHANGED
};

#endif
