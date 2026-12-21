#include "targets.h"
#if !defined(UNIT_TEST)
#include "RXEndpoint.h"
#include "FHSS.h"
#include "POWERMGNT.h"
#include "config.h"
#include "deferred.h"
#include "devServoOutput.h"
#include "helpers.h"
#include "rxtx_intf.h"
#include "logging.h"
#if defined(HAS_BASIC_FLIGHT_CONTROL)
#include "FlightControlConfig.h"
#include "devFlightControl.h"
#endif

#define RX_HAS_SERIAL1 (GPIO_PIN_SERIAL1_TX != UNDEF_PIN || OPT_HAS_SERVO_OUTPUT)

extern void reconfigureSerial();
#if defined(PLATFORM_ESP32)
extern void reconfigureSerial1();
#endif
extern bool BindingModeRequest;

extern RXEndpoint crsfReceiver;

#if defined(Regulatory_Domain_EU_CE_2400)
#if defined(RADIO_LR1121)
char strPowerLevels[] = "10/10;25/25;25/50;25/100;25/250;25/500;25/1000;25/2000;MatchTX ";
#else
char strPowerLevels[] = "10;25;50;100;250;500;1000;2000;MatchTX ";
#endif
#else
char strPowerLevels[] = "10;25;50;100;250;500;1000;2000;MatchTX ";
#endif
static char modelString[] = "000";
static char pwmModes[] = "50Hz;60Hz;100Hz;160Hz;333Hz;400Hz;10kHzDuty;On/Off;DShot;DShot 3D;Serial RX;Serial TX;I2C SCL;I2C SDA;Serial2 RX;Serial2 TX";

static selectionParameter luaSerialProtocol = {
    {"Protocol", CRSF_TEXT_SELECTION},
    0, // value
    "CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;MAVLink;DisplayPort;GPS",
    STR_EMPTYSPACE
};

#if defined(PLATFORM_ESP32)
static selectionParameter luaSerial1Protocol = {
    {"Protocol2", CRSF_TEXT_SELECTION},
    0, // value
    "Off;CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;Tramp;SmartAudio;DisplayPort;GPS",
    STR_EMPTYSPACE
};
#endif

static selectionParameter luaSBUSFailsafeMode = {
    {"SBUS failsafe", CRSF_TEXT_SELECTION},
    0, // value
    "No Pulses;Last Pos",
    STR_EMPTYSPACE
};

static int8Parameter luaTargetSysId = {
  {"Target SysID", CRSF_UINT8},
  {
    {
      (uint8_t)1,       // value - default to 1
      (uint8_t)1,       // min
      (uint8_t)255,     // max
    }
  },
  STR_EMPTYSPACE
};
static int8Parameter luaSourceSysId = {
  {"Source SysID", CRSF_UINT8},
  {
    {
      (uint8_t)255,       // value - default to 255
      (uint8_t)1,         // min
      (uint8_t)255,       // max
    }
  },
  STR_EMPTYSPACE
};

static selectionParameter luaTlmPower = {
    {"Tlm Power", CRSF_TEXT_SELECTION},
    0, // value
    strPowerLevels,
    "mW"
};

static selectionParameter luaAntennaMode = {
    {"Ant. Mode", CRSF_TEXT_SELECTION},
    0, // value
    "Antenna A;Antenna B;Diversity",
    STR_EMPTYSPACE
};

static selectionParameter luaAntennaGroup = {
    {"Ant. Group", CRSF_TEXT_SELECTION},
    0, // value
    "External;Builtin",
    STR_EMPTYSPACE
};

static folderParameter luaTeamraceFolder = {
    {"Team Race", CRSF_FOLDER},
};

static selectionParameter luaTeamraceChannel = {
    {"Channel", CRSF_TEXT_SELECTION},
    0, // value
    "AUX2;AUX3;AUX4;AUX5;AUX6;AUX7;AUX8;AUX9;AUX10;AUX11;AUX12",
    STR_EMPTYSPACE
};

static selectionParameter luaTeamracePosition = {
    {"Position", CRSF_TEXT_SELECTION},
    0, // value
    "Disabled;1/Low;2;3;Mid;4;5;6/High",
    STR_EMPTYSPACE
};

#if defined(HAS_BASIC_FLIGHT_CONTROL)
static folderParameter luaFlightControlFolder = {
    {"Flight Control", CRSF_FOLDER},
};

static folderParameter luaFlightControlSensitivityFolder = {
    {"Sensitivity", CRSF_FOLDER},
};

static constexpr uint8_t LUA_FC_SENSITIVITY_AXES = 3;
static constexpr uint8_t LUA_FC_SENSITIVITY_MIN = 1;
static constexpr uint8_t LUA_FC_SENSITIVITY_MAX = 10;
static constexpr int16_t LUA_FC_RATE_PID_BASE[] = {200, 60, 5}; // Kp, Ki, Kd at level 5
static constexpr uint16_t LUA_FC_SENSITIVITY_GAIN_PERMILLE[] = {
    500, 625, 750, 875, 1000, 1200, 1400, 1600, 1800, 2000,
};

static selectionParameter luaFlightControlRateAxis = {
    {"Axis", CRSF_TEXT_SELECTION},
    0,
    "Roll;Pitch;Yaw",
    STR_EMPTYSPACE
};

static int8Parameter luaFlightControlSensitivity = {
    {"Level", CRSF_INT8},
    {
        {
            5,
            LUA_FC_SENSITIVITY_MIN,
            LUA_FC_SENSITIVITY_MAX,
        }
    },
    STR_EMPTYSPACE
};

static selectionParameter luaFlightControlReverseFeedback = {
    {"Reverse Feedback", CRSF_TEXT_SELECTION},
    0,
    "Off;On",
    STR_EMPTYSPACE
};

static selectionParameter luaFlightControlServoDebounce = {
    {"Servo Debounce", CRSF_TEXT_SELECTION},
    0,
    "Off;On",
    STR_EMPTYSPACE
};

static stringParameter luaFlightControlMode = {
    {"Current Mode", CRSF_INFO},
    "Unknown"
};

static stringParameter luaFlightControlArmed = {
    {"Armed", CRSF_INFO},
    "Unknown"
};
#endif

//----------------------------Info-----------------------------------

static stringParameter luaModelNumber = {
    {"Model Id", CRSF_INFO},
    modelString
};

static stringParameter luaELRSversion = {
    {version_domain, CRSF_INFO},
    commit
};

//----------------------------Info-----------------------------------

//---------------------------- WiFi -----------------------------


//---------------------------- WiFi -----------------------------

//---------------------------- Output Mapping -----------------------------

static folderParameter luaMappingFolder = {
    {"Output Mapping", CRSF_FOLDER},
};

static int8Parameter luaMappingChannelOut = {
  {"Output Ch", CRSF_UINT8},
  {
    {
      (uint8_t)5,       // value - start on AUX1, value is 1-16, not zero-based
      1,                // min
      PWM_MAX_CHANNELS, // max
    }
  },
  STR_EMPTYSPACE
};

static int8Parameter luaMappingChannelIn = {
  {"Input Ch", CRSF_UINT8},
  {
    {
      0,                 // value
      1,                 // min
      CRSF_NUM_CHANNELS, // max
    }
  },
  STR_EMPTYSPACE
};

static selectionParameter luaMappingOutputMode = {
    {"Output Mode", CRSF_TEXT_SELECTION},
    0, // value
    pwmModes,
    STR_EMPTYSPACE
};

static selectionParameter luaMappingInverted = {
    {"Invert", CRSF_TEXT_SELECTION},
    0, // value
    "Off;On",
    STR_EMPTYSPACE
};

static commandParameter luaSetFailsafe = {
    {"Set Failsafe Pos", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

//---------------------------- Output Mapping -----------------------------

static selectionParameter luaBindStorage = {
    {"Bind Storage", CRSF_TEXT_SELECTION},
    0, // value
    "Persistent;Volatile;Returnable;Administered",
    STR_EMPTYSPACE
};

static commandParameter luaBindMode = {
    {STR_EMPTYSPACE, CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

#if defined(HAS_BASIC_FLIGHT_CONTROL)
static uint8_t flightControlSensitivityLevel(uint8_t axis)
{
  if (axis >= LUA_FC_SENSITIVITY_AXES) return 5;
  const int16_t kp = flightControlConfig.GetRateTuning().pid[axis * FC_PID_COLUMNS];
  if (kp == 0) return 5;
  const uint16_t magnitude = (uint16_t)abs(kp);
  uint8_t closest = 0;
  uint32_t closestDistance = UINT32_MAX;
  for (uint8_t index = 0; index < LUA_FC_SENSITIVITY_MAX; ++index)
  {
    const uint32_t expected = (uint32_t)LUA_FC_RATE_PID_BASE[0] * LUA_FC_SENSITIVITY_GAIN_PERMILLE[index] / 1000U;
    const uint32_t distance = magnitude > expected ? magnitude - expected : expected - magnitude;
    if (distance < closestDistance)
    {
      closest = index;
      closestDistance = distance;
    }
  }
  return closest + 1;
}

void RXEndpoint::updateFlightControlSensitivity()
{
  const uint8_t axis = luaFlightControlRateAxis.value;
  if (axis >= LUA_FC_SENSITIVITY_AXES) return;
  const auto rate = flightControlConfig.GetRateTuning();
  const uint8_t offset = axis * FC_PID_COLUMNS;
  setUint8Value(&luaFlightControlSensitivity, flightControlSensitivityLevel(axis));
  setTextSelectionValue(&luaFlightControlReverseFeedback, rate.FeedbackReversed(axis) ? 1 : 0);
  setTextSelectionValue(&luaFlightControlServoDebounce, rate.pid[offset + 2] == 0 ? 1 : 0);
}

void RXEndpoint::updateFlightControlStatus()
{
  FlightControlDebugSnapshot snapshot = {};
  if (!flightControlGetDebugSnapshot(snapshot))
  {
    setStringValue(&luaFlightControlMode, "Unknown");
    setStringValue(&luaFlightControlArmed, "Unknown");
    return;
  }

  const char *mode = snapshot.mode == FLIGHT_CONTROL_MODE_ANGLE ? "Angle"
    : snapshot.mode == FLIGHT_CONTROL_MODE_RATE ? "Rate" : "Manual";
  const char *armed = snapshot.armed ? "Yes" : "No";
  setStringValue(&luaFlightControlMode, mode);
  setStringValue(&luaFlightControlArmed, armed);
}

void RXEndpoint::saveFlightControlRateTuning(const FlightControlRateTuning &rate)
{
  if (flightControlConfig.Commit(&rate)) devicesTriggerEvent(EVENT_CONFIG_MAIN_CHANGED);
  updateFlightControlSensitivity();
}

void RXEndpoint::applyFlightControlSensitivity(uint8_t level)
{
  const uint8_t axis = luaFlightControlRateAxis.value;
  if (axis >= LUA_FC_SENSITIVITY_AXES) return;

  level = constrain(level, LUA_FC_SENSITIVITY_MIN, LUA_FC_SENSITIVITY_MAX);
  const uint8_t offset = axis * FC_PID_COLUMNS;
  const uint16_t gain = LUA_FC_SENSITIVITY_GAIN_PERMILLE[level - 1];
  auto rate = flightControlConfig.GetRateTuning();
  const bool reverseGain = rate.UsesLegacyFeedback() ? luaFlightControlReverseFeedback.value != 0 : rate.pid[offset] < 0;
  const int16_t sign = reverseGain ? -1 : 1;
  rate.pid[offset] = sign * (LUA_FC_RATE_PID_BASE[0] * gain / 1000U);
  rate.pid[offset + 1] = sign * (LUA_FC_RATE_PID_BASE[1] * gain / 1000U);
  rate.pid[offset + 2] = luaFlightControlServoDebounce.value ? 0 : sign * (LUA_FC_RATE_PID_BASE[2] * gain / 1000U);
  if (rate.UsesLegacyFeedback()) {
    const int32_t configuredFf = rate.feedforward[axis];
    rate.feedforward[axis] = sign * (int16_t)std::min<int32_t>(abs(configuredFf), 32767);
  }
  saveFlightControlRateTuning(rate);
}
#endif

static uint8_t sanitizePwmMode(uint8_t mode)
{
    return OPT_PWM_OUT_ONLY && mode >= somSerial ? som50Hz : mode;
}

void RXEndpoint::luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg)
{
    bool sclAssigned = false;
    bool sdaAssigned = false;
#if defined(PLATFORM_ESP32)
    bool serial1rxAssigned = false;
    bool serial1txAssigned = false;
#endif

    const char *no1Option    = ";";
    const char *no2Options   = ";;";
    const char *serial_RX    = ";Serial RX";
    const char *serial_TX    = ";Serial TX";
    const char *i2c_SCL      = ";I2C SCL;";
    const char *i2c_SDA      = ";;I2C SDA";
    const char *i2c_BOTH     = ";I2C SCL;I2C SDA";
#if defined(PLATFORM_ESP32)
    const char *serial1_RX   = ";Serial2 RX;";
    const char *serial1_TX   = ";;Serial2 TX";
    const char *serial1_BOTH = ";Serial2 RX;Serial2 TX";
    const char *dshot        = ";DShot;DShot 3D";
#endif

    const char *pModeString;


    // find out if use once only modes have already been assigned
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
      if (ch == (arg -1))
        continue;

      eServoOutputMode mode = (eServoOutputMode)config.GetPwmChannel(ch)->val.mode;

      if (mode == somSCL)
        sclAssigned = true;

      if (mode == somSDA)
        sdaAssigned = true;

#if defined(PLATFORM_ESP32)
      if (mode == somSerial1RX)
        serial1rxAssigned = true;

      if (mode == somSerial1TX)
        serial1txAssigned = true;
#endif
    }

    setUint8Value(&luaMappingChannelOut, arg);

    // When the selected output channel changes, update the available PWM modes for that pin
    // Truncate the select options before the ; following On/Off
    pwmModes[50] = '\0';

#if defined(PLATFORM_ESP32)
    // DShot output (2 options)
    // ;DShot;DShot3D
    if (GPIO_PIN_PWM_OUTPUTS[arg-1] != 0)   // DShot doesn't work with GPIO0, exclude it
    {
        pModeString = dshot;
    }
    else
#endif
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);

    // SerialIO outputs (1 option)
    // ;[Serial RX] | [Serial TX]
    if (!OPT_PWM_OUT_ONLY && GPIO_PIN_PWM_OUTPUTS[arg-1] == U0RXD_GPIO_NUM)
    {
        pModeString = serial_RX;
    }
    else if (!OPT_PWM_OUT_ONLY && GPIO_PIN_PWM_OUTPUTS[arg-1] == U0TXD_GPIO_NUM)
    {
        pModeString = serial_TX;
    }
    else
    {
        pModeString = no1Option;
    }
    strcat(pwmModes, pModeString);

    // I2C pins (2 options)
    // ;[I2C SCL] ;[I2C SDA]
    if (!OPT_PWM_OUT_ONLY && (GPIO_PIN_SCL != UNDEF_PIN || GPIO_PIN_SDA != UNDEF_PIN))
    {
        // If the target defines SCL/SDA then those pins MUST be used
        if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SCL)
        {
            pModeString = i2c_SCL;
        }
        else if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SDA)
        {
            pModeString = i2c_SDA;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else if (!OPT_PWM_OUT_ONLY)
    {
        // otherwise allow any pin to be either SCL or SDA but only once
        if (sclAssigned && !sdaAssigned)
        {
            pModeString = i2c_SDA;
        }
        else if (sdaAssigned && !sclAssigned)
        {
            pModeString = i2c_SCL;
        }
        else if (!sclAssigned && !sdaAssigned)
        {
            pModeString = i2c_BOTH;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);

    // nothing to do for unsupported somPwm mode
    strcat(pwmModes, no1Option);

#if defined(PLATFORM_ESP32)
    // secondary Serial pins (2 options)
    // ;[SERIAL2 RX] ;[SERIAL2_TX]
    if (!OPT_PWM_OUT_ONLY && (GPIO_PIN_SERIAL1_RX != UNDEF_PIN || GPIO_PIN_SERIAL1_TX != UNDEF_PIN))
    {
        // If the target defines Serial2 RX/TX then those pins MUST be used
        if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SERIAL1_RX)
        {
            pModeString = serial1_RX;
        }
        else if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SERIAL1_TX)
        {
            pModeString = serial1_TX;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else if (!OPT_PWM_OUT_ONLY)
    {   // otherwise allow any pin to be either RX or TX but only once
        if (serial1txAssigned && !serial1rxAssigned)
        {
            pModeString = serial1_RX;
        }
        else if (serial1rxAssigned && !serial1txAssigned)
        {
            pModeString = serial1_TX;
        }

        else if (!serial1rxAssigned && !serial1txAssigned)
        {
            pModeString = serial1_BOTH;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);
#endif

    // trim off trailing semicolons (assumes pwmModes has at least 1 non-semicolon)
    for (auto lastPos = strlen(pwmModes)-1; pwmModes[lastPos] == ';'; lastPos--)
    {
        pwmModes[lastPos] = '\0';
    }

    // update the related fields to represent the selected channel
    const rx_config_pwm_t *pwmCh = config.GetPwmChannel(luaMappingChannelOut.properties.u.value - 1);
    setUint8Value(&luaMappingChannelIn, pwmCh->val.inputChannel + 1);
    setTextSelectionValue(&luaMappingOutputMode, sanitizePwmMode(pwmCh->val.mode));
    setTextSelectionValue(&luaMappingInverted, pwmCh->val.inverted);
}

static void luaparamMappingChannelIn(propertiesCommon *item, uint8_t arg)
{
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.inputChannel = arg - 1; // convert 1-16 -> 0-15

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void configureSerialPin(uint8_t sibling, uint8_t oldMode, uint8_t newMode)
{
  for (int ch=0 ; ch<GPIO_PIN_PWM_OUTPUTS_COUNT ; ch++)
  {
    if (GPIO_PIN_PWM_OUTPUTS[ch] == sibling)
    {
      // Retain as much of the sibling's current config as possible
      rx_config_pwm_t siblingPinConfig;
      siblingPinConfig.raw = config.GetPwmChannel(ch)->raw;

      // If the new mode is serial, the sibling is also forced to serial
      if (newMode == somSerial)
      {
        siblingPinConfig.val.mode = somSerial;
      }
      // If the new mode is not serial, and the sibling is serial, set the sibling to PWM (50Hz)
      else if (siblingPinConfig.val.mode == somSerial)
      {
        siblingPinConfig.val.mode = som50Hz;
      }

      config.SetPwmChannelRaw(ch, siblingPinConfig.raw);
      break;
    }
  }

  if (oldMode != newMode)
  {
    deferExecutionMillis(100, [](){
      reconfigureSerial();
    });
  }
}

static void luaparamMappingOutputMode(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  uint8_t oldMode = newPwmCh.val.mode;
  newPwmCh.val.mode = sanitizePwmMode(arg);

  // Check if pin == 1/3 and do other pin adjustment accordingly
  if (GPIO_PIN_PWM_OUTPUTS[ch] == 1)
  {
    configureSerialPin(3, oldMode, newPwmCh.val.mode);
  }
  else if (GPIO_PIN_PWM_OUTPUTS[ch] == 3)
  {
    configureSerialPin(1, oldMode, newPwmCh.val.mode);
  }
  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingInverted(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.inverted = arg;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

void RXEndpoint::luaparamSetFailsafe(propertiesCommon *item, uint8_t arg)
{
  commandStep_e newStep;
  const char *msg;
  if (arg == lcsClick)
  {
    newStep = lcsAskConfirm;
    msg = "Set failsafe to curr?";
  }
  else if (arg == lcsConfirmed)
  {
    // This is generally not seen by the user, since we'll disconnect to commit config
    // and the handset will send another lcdQuery that will overwrite it with idle
    newStep = lcsExecuting;
    msg = "Setting failsafe";
    servoCurrentToFailsafeConfig();
  }
  else
  {
    newStep = lcsIdle;
    msg = STR_EMPTYSPACE;
  }

  sendCommandResponse((commandParameter *)item, newStep, msg);
}

static void luaparamSetPower(propertiesCommon* item, uint8_t arg)
{
  UNUSED(item);
  uint8_t newPower = arg + POWERMGNT::getMinPower();
  if (newPower > POWERMGNT::getMaxPower())
  {
    newPower = PWR_MATCH_TX;
  }

  config.SetPower(newPower);
  // POWERMGNT::setPower() will be called in updatePower() in the main loop
}

void RXEndpoint::registerParameters()
{
  registerParameter(&luaSerialProtocol, [](propertiesCommon* item, uint8_t arg){
    config.SetSerialProtocol((eSerialProtocol)arg);
    if (config.IsModified()) {
      deferExecutionMillis(100, [](){
        reconfigureSerial();
      });
    }
  });

#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    registerParameter(&luaSerial1Protocol, [](propertiesCommon* item, uint8_t arg){
      config.SetSerial1Protocol((eSerial1Protocol)arg);
      if (config.IsModified()) {
        deferExecutionMillis(100, [](){
          reconfigureSerial1();
        });
      }
    });
  }
#endif

  registerParameter(&luaSBUSFailsafeMode, [](propertiesCommon* item, uint8_t arg){
    config.SetFailsafeMode((eFailsafeMode)arg);
  });

  registerParameter(&luaTargetSysId, [](propertiesCommon* item, uint8_t arg){
    config.SetTargetSysId((uint8_t)arg);
  });
  registerParameter(&luaSourceSysId, [](propertiesCommon* item, uint8_t arg){
    config.SetSourceSysId((uint8_t)arg);
  });

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    registerParameter(&luaAntennaMode, [](propertiesCommon* item, uint8_t arg){
      config.SetAntennaMode(arg);
    });
  }

  if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
  {
    registerParameter(&luaAntennaGroup, [](propertiesCommon* item, uint8_t arg){
      config.SetAntennaGroup(arg);
    });
  }

  if (POWERMGNT::getMinPower() != POWERMGNT::getMaxPower())
  {
    filterOptions(&luaTlmPower, POWERMGNT::getMinPower(), POWERMGNT::getMaxPower(), strPowerLevels);
    strcat(strPowerLevels, ";MatchTX ");
    registerParameter(&luaTlmPower, &luaparamSetPower);
  }

  // Teamrace
  registerParameter(&luaTeamraceFolder);
  registerParameter(&luaTeamraceChannel, [](propertiesCommon* item, uint8_t arg) {
    config.SetTeamraceChannel(arg + AUX2);
  }, luaTeamraceFolder.common.id);
  registerParameter(&luaTeamracePosition, [](propertiesCommon* item, uint8_t arg) {
    config.SetTeamracePosition(arg);
  }, luaTeamraceFolder.common.id);

#if defined(HAS_BASIC_FLIGHT_CONTROL)
  registerParameter(&luaFlightControlFolder);
  registerParameter(&luaFlightControlMode, nullptr, luaFlightControlFolder.common.id);
  registerParameter(&luaFlightControlArmed, nullptr, luaFlightControlFolder.common.id);
  registerParameter(&luaFlightControlSensitivityFolder, nullptr, luaFlightControlFolder.common.id);
  registerParameter(&luaFlightControlRateAxis, [this](propertiesCommon* item, uint8_t arg) {
    UNUSED(item);
    if (arg >= LUA_FC_SENSITIVITY_AXES)
    {
      return;
    }
    setTextSelectionValue(&luaFlightControlRateAxis, arg);
    updateFlightControlSensitivity();
  }, luaFlightControlSensitivityFolder.common.id);
  registerParameter(&luaFlightControlSensitivity, [this](propertiesCommon* item, uint8_t arg) {
    UNUSED(item);
    applyFlightControlSensitivity(arg);
  }, luaFlightControlSensitivityFolder.common.id);
  registerParameter(&luaFlightControlReverseFeedback, [this](propertiesCommon* item, uint8_t arg) {
    UNUSED(item);
    const uint8_t axis = luaFlightControlRateAxis.value;
    if (axis >= LUA_FC_SENSITIVITY_AXES) return;
    auto rate = flightControlConfig.GetRateTuning();
    if (rate.UsesLegacyFeedback()) {
      setTextSelectionValue(&luaFlightControlReverseFeedback, arg != 0 ? 1 : 0);
      applyFlightControlSensitivity(luaFlightControlSensitivity.properties.u.value);
      return;
    }
    const uint8_t bit = 1U << axis;
    rate.feedbackReverseMask = arg != 0 ? rate.feedbackReverseMask | bit : rate.feedbackReverseMask & ~bit;
    saveFlightControlRateTuning(rate);
  }, luaFlightControlSensitivityFolder.common.id);
  registerParameter(&luaFlightControlServoDebounce, [this](propertiesCommon* item, uint8_t arg) {
    UNUSED(item);
    setTextSelectionValue(&luaFlightControlServoDebounce, arg != 0 ? 1 : 0);
    applyFlightControlSensitivity(luaFlightControlSensitivity.properties.u.value);
  }, luaFlightControlSensitivityFolder.common.id);
  updateFlightControlSensitivity();
#endif

  if (OPT_HAS_SERVO_OUTPUT)
  {
    luaparamMappingChannelOut(&luaMappingOutputMode.common, luaMappingChannelOut.properties.u.value);
    registerParameter(&luaMappingFolder);
    registerParameter(&luaMappingChannelOut, [&](propertiesCommon* item, uint8_t arg) {
        luaparamMappingChannelOut(item, arg);
    }, luaMappingFolder.common.id);
    registerParameter(&luaMappingChannelIn, &luaparamMappingChannelIn, luaMappingFolder.common.id);
    registerParameter(&luaMappingOutputMode, &luaparamMappingOutputMode, luaMappingFolder.common.id);
    registerParameter(&luaMappingInverted, &luaparamMappingInverted, luaMappingFolder.common.id);
    registerParameter(&luaSetFailsafe, [&](propertiesCommon* item, uint8_t arg) {
        luaparamSetFailsafe(item, arg);
    });
  }

  registerParameter(&luaBindStorage, [](propertiesCommon* item, uint8_t arg) {
    config.SetBindStorage((rx_config_bindstorage_t)arg);
  });
  registerParameter(&luaBindMode, [this](propertiesCommon* item, uint8_t arg){
    // Complete when TX polls for status i.e. going back to idle, because we're going to lose connection
    if (arg == lcsQuery) {
      deferExecutionMillis(200, EnterBindingModeSafely);
    }
    sendCommandResponse(&luaBindMode, arg < 5 ? lcsExecuting : lcsIdle, arg < 5 ? "Entering..." : "");
  });

  registerParameter(&luaModelNumber);
  registerParameter(&luaELRSversion);
}

static void updateBindModeLabel()
{
  if (config.IsOnLoan())
    luaBindMode.common.name = "Return Model";
  else
    luaBindMode.common.name = "Enter Bind Mode";
}

void RXEndpoint::updateParameters()
{
  setTextSelectionValue(&luaSerialProtocol, config.GetSerialProtocol());
#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    setTextSelectionValue(&luaSerial1Protocol, config.GetSerial1Protocol());
  }
#endif

  setTextSelectionValue(&luaSBUSFailsafeMode, config.GetFailsafeMode());

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    setTextSelectionValue(&luaAntennaMode, config.GetAntennaMode());
  }

  if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
  {
    setTextSelectionValue(&luaAntennaGroup, config.GetAntennaGroup());
  }

  if (MinPower != MaxPower)
  {
    // The last item (for MatchTX) will be MaxPower - MinPower + 1
    uint8_t luaPwrVal = (config.GetPower() == PWR_MATCH_TX) ? POWERMGNT::getMaxPower() + 1 : config.GetPower();
    setTextSelectionValue(&luaTlmPower, luaPwrVal - POWERMGNT::getMinPower());
  }

  // Teamrace
  setTextSelectionValue(&luaTeamraceChannel, config.GetTeamraceChannel() - AUX2);
  setTextSelectionValue(&luaTeamracePosition, config.GetTeamracePosition());

#if defined(HAS_BASIC_FLIGHT_CONTROL)
  updateFlightControlStatus();
  updateFlightControlSensitivity();
#endif

  if (OPT_HAS_SERVO_OUTPUT)
  {
    const rx_config_pwm_t *pwmCh = config.GetPwmChannel(luaMappingChannelOut.properties.u.value - 1);
    setUint8Value(&luaMappingChannelIn, pwmCh->val.inputChannel + 1);
    setTextSelectionValue(&luaMappingOutputMode, sanitizePwmMode(pwmCh->val.mode));
    setTextSelectionValue(&luaMappingInverted, pwmCh->val.inverted);
  }

  if (config.GetModelId() == 255)
  {
    setStringValue(&luaModelNumber, "Off");
  }
  else
  {
    itoa(config.GetModelId(), modelString, 10);
    setStringValue(&luaModelNumber, modelString);
  }
  setTextSelectionValue(&luaBindStorage, config.GetBindStorage());
  updateBindModeLabel();

  if (config.GetSerialProtocol() == PROTOCOL_MAVLINK)
  {
    setUint8Value(&luaSourceSysId, config.GetSourceSysId() == 0 ? 255 : config.GetSourceSysId());  //display Source sysID if 0 display 255 to mimic logic in SerialMavlink.cpp
    setUint8Value(&luaTargetSysId, config.GetTargetSysId() == 0 ? 1 : config.GetTargetSysId());  //display Target sysID if 0 display 1 to mimic logic in SerialMavlink.cpp
    LUA_FIELD_SHOW(luaSourceSysId)
    LUA_FIELD_SHOW(luaTargetSysId)
  }
  else
  {
    LUA_FIELD_HIDE(luaSourceSysId)
    LUA_FIELD_HIDE(luaTargetSysId)
  }
}
#endif
