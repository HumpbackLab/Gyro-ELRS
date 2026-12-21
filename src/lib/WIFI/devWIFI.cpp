#include "device.h"
#include "devWIFI.h"

#if !defined(EXTERNAL_CONFIGURATOR_ONLY)
#define WIFI_ENABLE_MDNS
#endif

#include "deferred.h"

#include <AsyncJson.h>
#include <ArduinoJson.h>
#include <LittleFS.h>

#if defined(PLATFORM_ESP32)
#include <esp_wifi.h>
#include <WiFi.h>
#if defined(WIFI_ENABLE_MDNS)
#include <ESPmDNS.h>
#endif
#include <Update.h>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <soc/uart_pins.h>
#else
#include <ESP8266WiFi.h>
#if defined(WIFI_ENABLE_MDNS)
#include <ESP8266mDNS.h>
#endif
#define wifi_mode_t WiFiMode_t
#endif
#include <DNSServer.h>

#include <set>
#include <atomic>
#include <StreamString.h>

#include <ESPAsyncWebServer.h>

#include "common.h"
#include "rxtx_intf.h"
#include "POWERMGNT.h"
#include "FHSS.h"
#include "hwTimer.h"
#include "logging.h"
#include "options.h"
#include "helpers.h"
#include "devButton.h"
#include "devAnalogVbat.h"
#if defined(TARGET_RX)
#include "VbatCalibration.h"
#include "devGyro.h"
#include "devServoOutput.h"
#endif
#if defined(PLATFORM_ESP32_C3) && defined(TARGET_RX)
#include "am32_bootloader.h"
#include <driver/gpio.h>
#include <driver/uart.h>
#endif
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
#include "FlightControlConfig.h"
#include "DriftAssistJson.h"
#include "devFlightControl.h"
#endif
#if defined(TARGET_RX) && defined(PLATFORM_ESP32)
#include "devVTXSPI.h"
#endif

#if !defined(EXTERNAL_CONFIGURATOR_ONLY)
#include "WebContent.h"
#endif

#include "config.h"

#if defined(RADIO_LR1121)
#include "lr1121.h"
#endif

#if defined(TARGET_TX)
#include "wifiJoystick.h"

extern void setButtonColors(uint8_t b1, uint8_t b2);
#endif

static char station_ssid[33];
static char station_password[65];

static bool wifiStarted = false;
#if defined(PLATFORM_ESP32_C3) && defined(TARGET_RX)
static SingleWireSerial am32Wire;
static Am32Bootloader am32(am32Wire);
static bool am32Reserved = false;
static int am32ActivePin = -1;
static bool am32Writable = false;
static std::atomic<bool> am32Busy{false};

static bool am32Available()
{
  const int pin = hardware_pin(HARDWARE_ESC);
  if (pin < 0 || pin > 21) return false;
  for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    if (GPIO_PIN_PWM_OUTPUTS[ch] == pin) return true;
  return false;
}

static String am32Hex(const uint8_t *bytes, size_t count)
{
  static const char digits[] = "0123456789ABCDEF";
  String result;
  result.reserve(count * 2);
  for (size_t i = 0; i < count; ++i) {
    result += digits[bytes[i] >> 4];
    result += digits[bytes[i] & 15];
  }
  return result;
}

static void am32Reply(AsyncWebServerRequest *request, bool ok, const String &message,
                      const uint8_t *data = nullptr, const uint8_t *name = nullptr)
{
  AsyncJsonResponse *response = new AsyncJsonResponse();
  JsonObject json = response->getRoot();
  json["ok"] = ok;
  json["message"] = message;
  json["connected"] = am32.connected;
  json["writable"] = am32Writable;
  json["pin"] = am32Reserved ? am32ActivePin : hardware_pin(HARDWARE_ESC);
  if (data) json["data"] = am32Hex(data, 192);
  if (name) json["name"] = am32Hex(name, 32);
  if (am32.connected) {
    json["device"] = am32Hex(am32.deviceInfo, 9);
    json["protocol"] = am32.protocolVersion;
  }
  response->setCode(ok ? 200 : 409);
  response->setLength();
  request->send(response);
}

static void am32Action(AsyncWebServerRequest *request, JsonVariant &json)
{
  if (!am32Available()) { request->send(404); return; }
  if (am32Busy.exchange(true)) { request->send(423, "text/plain", "AM32 is busy"); return; }
  const String action = json["action"] | "";
  if (action == "connect") {
    am32Writable = false;
    if (!am32Reserved) {
      const int pin = hardware_pin(HARDWARE_ESC);
      if (config.GetSerial1Protocol() != PROTOCOL_SERIAL1_OFF || !servoReserveOutputPin(pin)) {
        am32Reply(request, false, "ESC output pin or UART1 is unavailable");
        am32Busy = false;
        return;
      }
      am32ActivePin = pin;
      am32Reserved = true;
      am32Wire.begin(pin, 19200);
      delay(3000);
    }
    if (!am32.connect()) {
      am32Reply(request, false, am32.lastError);
    } else {
      am32Reply(request, true, "AM32 connected");
    }
  } else if (action == "read" && am32.connected) {
    uint8_t name[32], data[192];
    bool ok = am32.readSettings(name, data);
    am32Writable = ok;
    am32Reply(request, ok, ok ? "192 bytes read" : am32.lastError, ok ? data : nullptr, ok ? name : nullptr);
  } else if (action == "save" && am32.connected && am32Writable) {
    const String input = json["data"] | "";
    uint8_t data[192], check[192], name[32];
    bool valid = input.length() == 384;
    for (int i = 0; valid && i < 192; ++i) {
      char pair[3] = {input[2*i], input[2*i+1], 0};
      if (!isxdigit(pair[0]) || !isxdigit(pair[1])) valid = false;
      else data[i] = (uint8_t)strtoul(pair, nullptr, 16);
    }
    if (!valid) am32Reply(request, false, "Expected exactly 192 bytes of hexadecimal settings");
    else {
      bool ok = am32.writeEeprom(data, sizeof(data)) && am32.readSettings(name, check);
      if (ok) ok = memcmp(data, check, sizeof(data)) == 0;
      if (!ok) am32Writable = false;
      am32Reply(request, ok, ok ? "Saved and verified 192 bytes" : "Write or read-back verification failed: " + am32.lastError,
                ok ? check : nullptr, ok ? name : nullptr);
    }
  } else if (action == "exit" && am32Reserved) {
    am32Writable = false;
    am32.runApplication();
    uart_driver_delete(UART_NUM_1);
    servoRestoreOutputPin(am32ActivePin);
    am32Reserved = false;
    am32ActivePin = -1;
    am32Reply(request, true, "Configuration ended; ESC output waits for a new link and zero throttle");
  } else am32Reply(request, false, "Operation unavailable in current state");
  am32Busy = false;
}

static void am32Status(AsyncWebServerRequest *request)
{
  if (!am32Available()) { request->send(404); return; }
  am32Reply(request, true, am32Reserved ? "ESC output reserved for AM32" : "Ready");
}
#endif
static bool flightControlWifiCoexist = false;
bool webserverPreventAutoStart = false;

static wl_status_t laststatus = WL_IDLE_STATUS;
volatile WiFiMode_t wifiMode = WIFI_OFF;
static volatile WiFiMode_t changeMode = WIFI_OFF;
static volatile unsigned long changeTime = 0;

static const byte DNS_PORT = 53;
static IPAddress netMsk(255, 255, 255, 0);
static DNSServer dnsServer;
static IPAddress ipAddress;

#if defined(TARGET_RX)
#include "TcpMspConnector.h"
TcpMspConnector wifi2tcp;
#endif

#if defined(PLATFORM_ESP8266)
static bool scanComplete = false;
#endif

static AsyncWebServer server(80);
static bool servicesStarted = false;
static constexpr uint32_t STALE_WIFI_SCAN = 20000;
static uint32_t lastScanTimeMS = 0;

static bool target_seen = false;
static uint8_t target_pos = 0;
static String target_found;
static bool target_complete = false;
static bool force_update = false;
static uint32_t totalSize;
static size_t uploadExpectedSize = 0;
static bool uploadFinalChunkSeen = false;
static bool uploadAwaitingForce = false;
static String uploadRejectReason;
static String uploadedProductName;
static AsyncWebServerRequest *activeUploadRequest = nullptr;
static std::set<AsyncWebServerRequest *> rejectedConcurrentUploads;
static uint8_t uploadedImageHeader[24] = {};
static size_t uploadedImageHeaderBytes = 0;

static const char VERSION[] = {LATEST_VERSION, 0};

static bool IsLowerHexDigest(const String &digest, size_t expectedLength)
{
  if (digest.length() != expectedLength)
  {
    return false;
  }
  for (size_t i = 0; i < digest.length(); ++i)
  {
    const char value = digest[i];
    if (!((value >= '0' && value <= '9') || (value >= 'a' && value <= 'f') || (value >= 'A' && value <= 'F')))
    {
      return false;
    }
  }
  return true;
}

static bool ParseUploadSize(const String &value, size_t &parsed)
{
  if (value.length() == 0)
  {
    return false;
  }
  uint64_t result = 0;
  for (size_t i = 0; i < value.length(); ++i)
  {
    if (value[i] < '0' || value[i] > '9')
    {
      return false;
    }
    result = result * 10U + (uint8_t)(value[i] - '0');
    if (result > SIZE_MAX)
    {
      return false;
    }
  }
  parsed = (size_t)result;
  return parsed > 0;
}

static void SetUploadRejectReason(const String &reason)
{
  if (uploadRejectReason.length() == 0)
  {
    uploadRejectReason = reason;
  }
}

static void SendUploadJson(AsyncWebServerRequest *request, const char *status, const String &message)
{
  JsonDocument doc;
  doc["status"] = status;
  doc["msg"] = message;
  String body;
  serializeJson(doc, body);
  AsyncWebServerResponse *response = request->beginResponse(200, "application/json", body);
  response->addHeader("Connection", "close");
  response->addHeader("Cache-Control", "no-store");
  request->send(response);
}

#if defined(PLATFORM_ESP32)
static bool ValidateUploadedUnifiedConfiguration(String &reason)
{
  if (uploadedImageHeaderBytes < sizeof(uploadedImageHeader) || uploadedImageHeader[0] != 0xE9)
  {
    reason = "Firmware image header is missing or invalid.";
    return false;
  }

  const uint8_t segmentCount = uploadedImageHeader[1];
  if (segmentCount == 0 || segmentCount > 16)
  {
    reason = "Firmware image has an invalid ESP segment count.";
    return false;
  }

  const esp_partition_t *partition = esp_ota_get_next_update_partition(nullptr);
  if (!partition)
  {
    reason = "No inactive OTA partition is available for validation.";
    return false;
  }

  uint32_t position = sizeof(uploadedImageHeader);
  for (uint8_t segment = 0; segment < segmentCount; ++segment)
  {
    uint8_t segmentHeader[8];
    if ((uint64_t)position + sizeof(segmentHeader) > uploadExpectedSize ||
        esp_partition_read(partition, position, segmentHeader, sizeof(segmentHeader)) != ESP_OK)
    {
      reason = "Firmware segment table is truncated or unreadable.";
      return false;
    }
    const uint32_t segmentSize =
      (uint32_t)segmentHeader[4] |
      ((uint32_t)segmentHeader[5] << 8) |
      ((uint32_t)segmentHeader[6] << 16) |
      ((uint32_t)segmentHeader[7] << 24);
    const uint64_t nextPosition = (uint64_t)position + sizeof(segmentHeader) + segmentSize;
    if (nextPosition > uploadExpectedSize || nextPosition > UINT32_MAX)
    {
      reason = "Firmware segment data is truncated or has an invalid size.";
      return false;
    }
    position = (uint32_t)nextPosition;
  }

  // Match python/UnifiedConfiguration.py: align past the checksum byte, then
  // skip the 32-byte ESP image validation hash.
  const uint32_t firmwareEnd = ((position + 16U) & ~15U) + 32U;
  static constexpr size_t PRODUCT_SIZE = 128;
  static constexpr size_t DEVICE_SIZE = 16;
  static constexpr size_t OPTIONS_SIZE = 512;
  static constexpr size_t HARDWARE_SIZE = 2048;
  static constexpr size_t HARDWARE_OFFSET = PRODUCT_SIZE + DEVICE_SIZE + OPTIONS_SIZE;
  static constexpr size_t UNIFIED_CONFIG_SIZE = HARDWARE_OFFSET + HARDWARE_SIZE;
  if ((uint64_t)firmwareEnd + UNIFIED_CONFIG_SIZE > uploadExpectedSize)
  {
    reason = "Unified firmware hardware configuration is missing or truncated.";
    return false;
  }

  char product[PRODUCT_SIZE + 1] = {};
  if (esp_partition_read(partition, firmwareEnd, product, PRODUCT_SIZE) != ESP_OK)
  {
    reason = "Unable to read the uploaded firmware product name.";
    return false;
  }
  product[PRODUCT_SIZE] = '\0';
  uploadedProductName = product;
  uploadedProductName.trim();
  if (uploadedProductName.length() == 0)
  {
    reason = "Uploaded firmware product name is missing.";
    return false;
  }
  if (uploadedProductName == "Unified" || uploadedProductName == "Unified RX" ||
      uploadedProductName == "Unified TX")
  {
    return true;
  }

  char hardware[HARDWARE_SIZE + 1];
  if (esp_partition_read(partition, firmwareEnd + HARDWARE_OFFSET, hardware, HARDWARE_SIZE) != ESP_OK)
  {
    reason = "Unable to read the uploaded firmware hardware configuration.";
    return false;
  }
  hardware[HARDWARE_SIZE] = '\0';
  JsonDocument doc;
  const DeserializationError error = deserializeJson(doc, hardware);
  if (error || !doc.is<JsonObject>() || doc.as<JsonObject>().size() == 0)
  {
    reason = String("Uploaded hardware configuration is invalid: ") +
      (error ? error.c_str() : "empty JSON object");
    return false;
  }
  return true;
}
#endif

void setWifiUpdateMode()
{
  // No need to ExitBindingMode(), the radio will be stopped stopped when start the Wifi service.
  // Need to change this before the mode change event so the LED is updated
  InBindingMode = false;
  setConnectionState(wifiUpdate);
}

/** Is this an IP? */
static boolean isIp(const String& str)
{
  for (size_t i = 0; i < str.length(); i++)
  {
    int c = str.charAt(i);
    if (c != '.' && (c < '0' || c > '9'))
    {
      return false;
    }
  }
  return true;
}

/** IP to String? */
static String toStringIp(const IPAddress& ip)
{
  String res = "";
  for (int i = 0; i < 3; i++)
  {
    res += String((ip >> (8 * i)) & 0xFF) + ".";
  }
  res += String(((ip >> 8 * 3)) & 0xFF);
  return res;
}

static bool captivePortal(AsyncWebServerRequest *request)
{
  if (!isIp(request->host()) && request->host() != (String(wifi_hostname) + ".local"))
  {
    DBGLN("Request redirected to captive portal");
    request->redirect(String("http://") + toStringIp(request->client()->localIP()));
    return true;
  }
  return false;
}

#if !defined(EXTERNAL_CONFIGURATOR_ONLY)
static void WebUpdateSendContent(AsyncWebServerRequest *request)
{
  for (size_t i=0 ; i<WEB_ASSETS_COUNT ; i++) {
    if (request->url().equals(WEB_ASSETS[i].path)) {
      AsyncWebServerResponse *response = request->beginResponse(200, WEB_ASSETS[i].content_type, WEB_ASSETS[i].data, WEB_ASSETS[i].size);
      response->addHeader("Content-Encoding", "gzip");
      request->send(response);
      return;
    }
  }
  request->send(404, "text/plain", "File not found");
}
#endif

static void WebUpdateHandleRoot(AsyncWebServerRequest *request)
{
  if (captivePortal(request))
  { // If captive portal redirect instead of displaying the page.
    return;
  }
#if defined(EXTERNAL_CONFIGURATOR_ONLY)
  request->send(200, "text/plain", "Configure this device with Gyro ELRS Configurator at http://10.0.0.1");
#else
  force_update = request->hasArg("force");
  if (connectionState == hardwareUndefined)
  {
    request->redirect("/index.html#hardware");
  }
  else
  {
    request->redirect("/index.html");
  }
#endif
}

static void putFile(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total)
{
  static File file;
  static size_t bytes;
  if (!file ||
    // Request URI starts with a / and LittleFS File::name() does not include it, ESP32 doesn't have File::fullName()
    strcmp(&request->url().c_str()[1], file.name()) != 0)
  {
    file = LittleFS.open(request->url(), "w");
    bytes = 0;
  }
  file.write(data, len);
  bytes += len;
  if (bytes == total)
  {
    file.close();
  }
}

static void getFile(AsyncWebServerRequest *request)
{
  if (request->url() == "/options.json") {
    request->send(200, "application/json", getOptions());
  } else if (request->url() == "/hardware.json") {
    request->send(200, "application/json", getHardware());
  } else {
    request->send(LittleFS, request->url().c_str(), "text/plain", true);
  }
}

static void HandleReboot(AsyncWebServerRequest *request)
{
  #if defined(TARGET_RX)
  // A configurator-requested restart is not a power cycle. Do not let repeated
  // maintenance restarts contribute to the three-power-cycle binding gesture.
  config.SetPowerOnCounter(0);
  config.Commit();
  #endif

  AsyncWebServerResponse *response = request->beginResponse(200, "application/json", "{\"status\":\"ok\",\"rebooting\":true}");
  response->addHeader("Connection", "close");
  request->send(response);
  // Give the asynchronous server enough time to flush the response.
  scheduleRebootTime(500);
}

static void HandleReset(AsyncWebServerRequest *request)
{
  if (request->hasArg("hardware")) {
    LittleFS.remove("/hardware.json");
  }
  if (request->hasArg("options")) {
    LittleFS.remove("/options.json");
#if defined(TARGET_RX)
    config.SetModelId(255);
    config.SetForceTlmOff(false);
    config.Commit();
#endif
  }
  if (request->hasArg("lr1121")) {
    LittleFS.remove("/lr1121.txt");
  }
  if (request->hasArg("model") || request->hasArg("config")) {
    config.SetDefaults(true);
  }
  #if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
  if (request->hasArg("config")) {
    LittleFS.remove("/fc.json");
  }
  #endif
  AsyncWebServerResponse *response = request->beginResponse(200, "application/json", "Reset complete, rebooting...");
  response->addHeader("Connection", "close");
  request->send(response);
  scheduleRebootTime(100);
}

static void UpdateSettings(AsyncWebServerRequest *request, JsonVariant &json)
{
  if (firmwareOptions.flash_discriminator != json["flash-discriminator"].as<uint32_t>()) {
    request->send(409, "text/plain", "Mismatched device identifier, refresh the page and try again.");
    return;
  }

  File file = LittleFS.open("/options.json", "w");
  serializeJson(json, file);
  file.close();
  String options;
  serializeJson(json, options);
  setOptions(options);
  request->send(200);
}

static const char *GetConfigUidType(const JsonObject json)
{
#if defined(TARGET_RX)
  if (config.GetBindStorage() == BINDSTORAGE_VOLATILE)
    return "Volatile";
  if (config.GetBindStorage() == BINDSTORAGE_RETURNABLE && config.IsOnLoan())
    return "Loaned";
  if (config.GetIsBound())
    return "Bound";
  return "Not Bound";
#else
  if (firmwareOptions.hasUID)
  {
    if (json["options"]["customised"] | false)
      return "Overridden";
    else
      return "Flashed";
  }
  return "Not set (using MAC address)";
#endif
}

static int8_t wifi_GetClientRssi()
{
  if (wifiMode == WIFI_STA)
    return WiFi.RSSI();

#if defined(PLATFORM_ESP32)
  // If AP mode, only return an RSSI if there is just one client connected
  // This could take the request's IP address, find it in tcpip_adapter_get_sta_list(), match it by MAC to ap_sta_list,
  // but there should just be one client
  wifi_sta_list_t staList;
  if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK)
  {
    if (staList.num == 1)
      return staList.sta[0].rssi;
  }
#endif
  // ESP8266 doesn't seem to store connected station RSSI :/

  return 0;
}

#if defined(TARGET_RX)
static uint8_t getDefinedVoltageSourceCount()
{
    uint8_t count = 0;
    if (hardware_pin(HARDWARE_vbat) != UNDEF_PIN)
        ++count;
#if defined(PLATFORM_ESP32)
    if (hardware_pin(HARDWARE_vsrc1) != UNDEF_PIN)
        ++count;
    if (hardware_pin(HARDWARE_vsrc2) != UNDEF_PIN)
        ++count;
    if (hardware_pin(HARDWARE_vsrc3) != UNDEF_PIN)
        ++count;
#endif
    return count;
}

static void populateVoltageSampleJson(JsonObject root, const voltage_source_sample_t &sample)
{
  root["rawMax"] = sample.rawMax;
  root["adcMedian"] = sample.adcMedian;
  root["saturated"] = sample.saturated;
  root["hasReading"] = sample.hasReading;
}

static void SampleVoltageSources(AsyncWebServerRequest *request, JsonVariant &json)
{
  JsonArray requests = json["requests"].as<JsonArray>();
  if (requests.isNull())
  {
    request->send(400, "text/plain", "Voltage sample batch requests are required");
    return;
  }

  auto *response = new AsyncJsonResponse();
  JsonObject root = response->getRoot().to<JsonObject>();
  JsonObject samplesRoot = root["samples"].to<JsonObject>();

  bool sampledAny = false;
  Vbat_setCalibrationActive(true);
  for (JsonVariant requestItem : requests)
  {
    uint8_t sourceIdx = 0;
    const char *sourceId = requestItem["source"] | "";
    if (!VbatCalibration_findSource(sourceId, &sourceIdx) || !VbatCalibration_isSourceDefined(sourceIdx))
      continue;

    voltage_source_config_t source {};
    VbatCalibration_getSourceConfig(sourceIdx, &source);
    int atten = requestItem["atten"] | source.atten;
    uint8_t samples = requestItem["samples"] | 24;

    voltage_source_sample_t sample {};
    if (!VbatCalibration_sampleSource(sourceIdx, atten, samples, &sample))
      continue;

    JsonObject sampleRoot = samplesRoot[source.id].to<JsonObject>();
    populateVoltageSampleJson(sampleRoot, sample);
    sampledAny = true;
  }
  Vbat_setCalibrationActive(false);

  if (!sampledAny)
  {
    delete response;
    request->send(400, "text/plain", "No valid voltage sample batch requests");
    return;
  }

  response->setLength();
  request->send(response);
}
#endif

#if defined(TARGET_RX) && defined(HAS_BASIC_FLIGHT_CONTROL)
static void FlightControlGainArrayToJson(JsonObject &json, const char *key, const int16_t *values, uint8_t count)
{
  JsonArray array = json[key].to<JsonArray>();
  for (uint8_t i = 0; i < count; ++i)
  {
    array.add(values[i] * 0.01f);
  }
}

static int16_t FlightControlGainFromJson(JsonVariant value)
{
  const float scaled = value.as<float>() * 100.0f;
  const long rounded = (long)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
  return (int16_t)constrain(rounded, -32768L, 32767L);
}

template <typename Setter>
static void JsonGainArrayToConfig(JsonVariant &json, const char *key, uint8_t maximumCount, Setter setter)
{
  if (!json[key].is<JsonVariant>())
  {
    return;
  }

  JsonArray array = json[key].as<JsonArray>();
  const size_t count = min(array.size(), (size_t)maximumCount);
  for (uint8_t i = 0; i < count; ++i)
  {
    setter(i, FlightControlGainFromJson(array[i]));
  }
}

static void FlightControlFloatArrayToJson(JsonObject &json, const char *key, const float *values, uint8_t count)
{
  JsonArray array = json[key].to<JsonArray>();
  for (uint8_t i = 0; i < count; ++i)
  {
    array.add(values[i]);
  }
}

static void FlightControlRangeToJson(JsonArray array, const FlightControlChannelRange &range)
{
  array.add(range.startUs);
  array.add(range.endUs);
}

static bool JsonFlightControlRange(JsonVariant value, uint16_t &startUs, uint16_t &endUs)
{
  JsonArray range = value.as<JsonArray>();
  if (range.size() < 2)
  {
    return false;
  }
  startUs = range[0].as<uint16_t>();
  endUs = range[1].as<uint16_t>();
  return true;
}

static void JsonFlightControlMixerToConfig(JsonVariant &json)
{
  if (!json["fc_mixer"].is<JsonVariant>())
  {
    return;
  }

  JsonArray array = json["fc_mixer"].as<JsonArray>();
  uint8_t count = min(array.size(), (size_t)FC_MIXER_VALUE_COUNT);
  count -= count % FC_MIXER_COLUMNS;

  float mixer[FC_MIXER_VALUE_COUNT] = {};
  for (uint8_t i = 0; i < count; ++i)
  {
    mixer[i] = array[i].as<float>();
  }
  flightControlConfig.SetMixer(mixer, count);
}

static void JsonFlightControlMixerServosToConfig(JsonVariant &json)
{
  if (!json["fc_mixer_servos"].is<JsonVariant>())
  {
    return;
  }

  JsonArray array = json["fc_mixer_servos"].as<JsonArray>();
  const uint8_t outputCount = flightControlConfig.GetMixerCount() / FC_MIXER_COLUMNS;
  for (uint8_t output = 0; output < outputCount; ++output)
  {
    flightControlConfig.SetMixerOutputServo(output,
      output < array.size() ? array[output].as<bool>() : false);
  }
}

static void JsonFlightControlOrientationToConfig(JsonVariant &json)
{
  if (!json["fc_orientation"].is<JsonVariant>())
  {
    return;
  }

  JsonArray array = json["fc_orientation"].as<JsonArray>();
  if (array.size() < FC_ORIENTATION_VALUE_COUNT)
  {
    return;
  }

  float orientation[FC_ORIENTATION_VALUE_COUNT] = {};
  for (uint8_t i = 0; i < FC_ORIENTATION_VALUE_COUNT; ++i)
  {
    orientation[i] = array[i].as<float>();
  }
  flightControlConfig.SetOrientation(orientation, FC_ORIENTATION_VALUE_COUNT);
}

static void JsonFlightControlImuVectorToConfig(JsonVariant &json, const char *key,
  void (FlightControlConfig::*setter)(const float *, uint8_t))
{
  if (!json[key].is<JsonVariant>()) return;
  JsonArray array = json[key].as<JsonArray>();
  if (array.size() < FC_IMU_AXIS_COUNT) return;
  float values[FC_IMU_AXIS_COUNT];
  for (uint8_t axis = 0; axis < FC_IMU_AXIS_COUNT; ++axis) values[axis] = array[axis].as<float>();
  (flightControlConfig.*setter)(values, FC_IMU_AXIS_COUNT);
}
#endif

static void GetConfiguration(AsyncWebServerRequest *request)
{
  const bool exportMode = request->hasArg("export");
  auto *response = new AsyncJsonResponse();
  const auto json = response->getRoot();

  if (!exportMode)
  {
    JsonDocument options;
    deserializeJson(options, getOptions());
    json["options"] = options;
  }

  const auto cfg = json["config"].to<JsonObject>();
  const auto uid = cfg["uid"].to<JsonArray>();
  copyArray(UID, UID_LEN, uid);

#if defined(TARGET_TX)
  int button_count = 0;
  if (GPIO_PIN_BUTTON != UNDEF_PIN)
    button_count = 1;
  if (GPIO_PIN_BUTTON2 != UNDEF_PIN)
    button_count = 2;
  for (int button=0 ; button<button_count ; button++)
  {
    const tx_button_color_t *buttonColor = config.GetButtonActions(button);
    const auto btn = cfg["button-actions"][button].to<JsonObject>();
    if (hardware_int(button == 0 ? HARDWARE_button_led_index : HARDWARE_button2_led_index) != -1) {
      btn["color"] = buttonColor->val.color;
    }
    for (int pos=0 ; pos<button_GetActionCnt() ; pos++)
    {
      const auto action = btn["action"][pos].to<JsonObject>();
      action["is-long-press"] = buttonColor->val.actions[pos].pressType ? true : false;
      action["count"] = buttonColor->val.actions[pos].count;
      action["action"] = buttonColor->val.actions[pos].action;
    }
  }
  if (exportMode)
  {
    cfg["fan-mode"] = config.GetFanMode();
    cfg["power-fan-threshold"] = config.GetPowerFanThreshold();
    cfg["motion-mode"] = config.GetMotionMode();

    const auto vtxAdmin = cfg["vtx-admin"].to<JsonObject>();
    vtxAdmin["band"] = config.GetVtxBand();
    vtxAdmin["channel"] = config.GetVtxChannel();
    vtxAdmin["pitmode"] = config.GetVtxPitmode();
    vtxAdmin["power"] = config.GetVtxPower();

    const auto backpack = cfg["backpack"].to<JsonObject>();
    backpack["disabled"] = config.GetBackpackDisable();
    backpack["dvr-start-delay"] = config.GetDvrStartDelay();
    backpack["dvr-stop-delay"] = config.GetDvrStopDelay();
    backpack["dvr-aux-channel"] = config.GetDvrAux();
    backpack["telemetry-mode"] = config.GetBackpackTlmMode();

    for (int model = 0 ; model < CONFIG_TX_MODEL_CNT ; model++)
    {
      const model_config_t &modelConfig = config.GetModelConfig(model);
      String strModel(model);
      const auto modelJson = cfg["model"][strModel].to<JsonObject>();
      modelJson["packet-rate"] = modelConfig.rate;
      modelJson["telemetry-ratio"] = modelConfig.tlm;
      modelJson["switch-mode"] = modelConfig.switchMode;
      modelJson["link-mode"] = modelConfig.linkMode;
      modelJson["model-match"] = modelConfig.modelMatch;
      modelJson["tx-antenna"] = modelConfig.txAntenna;
      modelJson["ptr-start-chan"] = modelConfig.ptrStartChannel;
      modelJson["ptr-enable-chan"] = modelConfig.ptrEnableChannel;
      const auto power = cfg["power"].to<JsonObject>();
      power["max-power"] = modelConfig.power;
      power["dynamic-power"] = modelConfig.dynamicPower;
      power["boost-channel"] = modelConfig.boostChannel;
    }
  }
#endif /* TARGET_TX */

  if (!exportMode)
  {
    const auto settings = json["settings"].to<JsonObject>();
    #if defined(TARGET_RX)
    cfg["serial-protocol"] = config.GetSerialProtocol();
    #if defined(PLATFORM_ESP32)
    if ((GPIO_PIN_SERIAL1_RX != UNDEF_PIN && GPIO_PIN_SERIAL1_TX != UNDEF_PIN) || GPIO_PIN_PWM_OUTPUTS_COUNT > 0)
    {
      cfg["serial1-protocol"] = config.GetSerial1Protocol();
    }
    #endif
    cfg["sbus-failsafe"] = config.GetFailsafeMode();
    cfg["modelid"] = config.GetModelId();
    cfg["force-tlm"] = config.GetForceTlmOff();
    cfg["vbind"] = config.GetBindStorage();
    #if defined(HAS_BASIC_FLIGHT_CONTROL)
    cfg["fc_arm_enabled"] = flightControlConfig.GetArmMode();
    cfg["fc_arm_channel"] = flightControlConfig.GetArmChannel() + 1;
    JsonObject configJson = cfg;
    driftSettingsToJson(configJson["fc_drift"].to<JsonObject>(), flightControlConfig.GetDriftAssist());
    JsonObject modeConditions = configJson["fc_mode_conditions"].to<JsonObject>();
    const char *modeKeys[] = {nullptr, "rate", "angle"};
    for (uint8_t mode = FLIGHT_CONTROL_MODE_RATE; mode < FLIGHT_CONTROL_MODE_COUNT; ++mode)
    {
      if (!flightControlConfig.GetModeEnabled((FlightControlMode)mode))
      {
        continue;
      }
      JsonArray condition = modeConditions[modeKeys[mode]].to<JsonArray>();
      condition.add(flightControlConfig.GetModeChannel((FlightControlMode)mode) + 1);
      const FlightControlChannelRange &range = flightControlConfig.GetModeRange((FlightControlMode)mode);
      condition.add(range.startUs);
      condition.add(range.endUs);
    }
    JsonObject wifiConditions = configJson["fc_wifi_conditions"].to<JsonObject>();
    if (flightControlConfig.GetWifiCoexistEnabled())
    {
      JsonArray condition = wifiConditions["coexist"].to<JsonArray>();
      condition.add(flightControlConfig.GetWifiCoexistChannel() + 1);
      const FlightControlChannelRange &range = flightControlConfig.GetWifiCoexistRange();
      condition.add(range.startUs);
      condition.add(range.endUs);
    }
    FlightControlRangeToJson(configJson["fc_arm_range"].to<JsonArray>(), flightControlConfig.GetArmRange());
    const auto rateTuning = flightControlConfig.GetRateTuning();
    FlightControlGainArrayToJson(configJson, "fc_rate_pid", rateTuning.pid, FC_PID_TERM_COUNT);
    FlightControlGainArrayToJson(configJson, "fc_rate_ff", rateTuning.feedforward, FC_RATE_FF_TERM_COUNT);
    if (rateTuning.UsesLegacyFeedback()) {
      configJson["fc_feedback_reversed"] = nullptr;
    } else {
      JsonArray reversed = configJson["fc_feedback_reversed"].to<JsonArray>();
      for (uint8_t axis = 0; axis < FC_PID_AXES; ++axis) reversed.add(rateTuning.FeedbackReversed(axis));
    }
    FlightControlGainArrayToJson(configJson, "fc_angle_pid", flightControlConfig.GetAnglePid(), FC_PID_TERM_COUNT);
    JsonArray angleRateLimits = configJson["fc_angle_rate_limits_dps"].to<JsonArray>();
    for (uint8_t axis = 0; axis < FC_ANGLE_RATE_LIMIT_AXIS_COUNT; ++axis)
    {
      angleRateLimits.add(flightControlConfig.GetAngleRateLimitDps(axis));
    }
    configJson["fc_dterm_lpf_hz"] = flightControlConfig.GetDtermLpfHz();
    configJson["fc_gyro_lpf_hz"] = flightControlConfig.GetGyroLpfHz();
    configJson["fc_angle_rate_lpf_hz"] = flightControlConfig.GetAngleRateLpfHz();
    configJson["fc_gyro_bias_mode"] = flightControlConfig.GetGyroBiasMode();
    FlightControlFloatArrayToJson(configJson, "fc_mixer", flightControlConfig.GetMixer(), flightControlConfig.GetMixerCount());
    configJson["fc_mixer_count"] = flightControlConfig.GetMixerCount();
    JsonArray mixerServos = configJson["fc_mixer_servos"].to<JsonArray>();
    for (uint8_t output = 0; output < flightControlConfig.GetMixerCount() / FC_MIXER_COLUMNS; ++output)
    {
      mixerServos.add(flightControlConfig.GetMixerOutputServo(output));
    }
    float orientation[FC_ORIENTATION_VALUE_COUNT];
    flightControlConfig.GetOrientation(orientation);
    FlightControlFloatArrayToJson(configJson, "fc_orientation", orientation, FC_ORIENTATION_VALUE_COUNT);
    FlightControlFloatArrayToJson(configJson, "fc_gyro_bias", flightControlConfig.GetGyroBias(), FC_IMU_AXIS_COUNT);
    FlightControlFloatArrayToJson(configJson, "fc_accel_bias", flightControlConfig.GetAccelBias(), FC_IMU_AXIS_COUNT);
    FlightControlFloatArrayToJson(configJson, "fc_accel_scale", flightControlConfig.GetAccelScale(), FC_IMU_AXIS_COUNT);
    configJson["fc_pwm_output_wifi_enabled"] = flightControlConfig.GetPwmOutputWifiEnabled();
    for (int ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    {
      const FlightControlPwmOutputLimits &limits = flightControlConfig.GetPwmOutputLimits(ch);
      JsonArray outputLimits = configJson["fc_pwm_output_limits"][ch].to<JsonArray>();
      outputLimits.add(limits.minUs);
      outputLimits.add(limits.centerUs);
      outputLimits.add(limits.maxUs);
      configJson["fc_pwm_output_wifi_values"][ch] = flightControlConfig.GetPwmOutputWifiValue(ch);
    }
    #endif
    for (int ch=0; ch<GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    {
      const auto channel = cfg["pwm"][ch].to<JsonObject>();
      channel["config"] = config.GetPwmChannel(ch)->raw;
      channel["pin"] = GPIO_PIN_PWM_OUTPUTS[ch];
      uint8_t features = 0;
      auto pin = GPIO_PIN_PWM_OUTPUTS[ch];
      if (!OPT_PWM_OUT_ONLY)
      {
        if (pin == U0TXD_GPIO_NUM) features |= 1;  // SerialTX supported
        else if (pin == U0RXD_GPIO_NUM) features |= 2;  // SerialRX supported
        else if (pin == GPIO_PIN_SCL) features |= 4;  // I2C SCL supported (only on this pin)
        else if (pin == GPIO_PIN_SDA) features |= 8;  // I2C SDA supported (only on this pin)
        else if (GPIO_PIN_SCL == UNDEF_PIN || GPIO_PIN_SDA == UNDEF_PIN) features |= 12; // Both I2C SCL/SDA supported (on any pin)
      }
      #if defined(PLATFORM_ESP32)
      if (pin != 0) features |= 16; // DShot supported on all pins but GPIO0
      if (!OPT_PWM_OUT_ONLY)
      {
        if (pin == GPIO_PIN_SERIAL1_RX) features |= 32;  // SERIAL1 RX supported (only on this pin)
        else if (pin == GPIO_PIN_SERIAL1_TX) features |= 64;  // SERIAL1 TX supported (only on this pin)
        else if ((GPIO_PIN_SERIAL1_RX == UNDEF_PIN || GPIO_PIN_SERIAL1_TX == UNDEF_PIN) &&
                 (!(features & 1) && !(features & 2))) features |= 96; // Both Serial1 RX/TX supported (on any pin if not already featured for Serial 1)
      }
      #endif
      channel["features"] = features;
    }
    if (GPIO_PIN_RCSIGNAL_RX != UNDEF_PIN && GPIO_PIN_RCSIGNAL_TX != UNDEF_PIN)
    {
        settings["has_serial_pins"] = true;
    }
    #endif
    settings["product_name"] = product_name;
    settings["lua_name"] = device_name;
    settings["uidtype"] = GetConfigUidType(json);
    settings["ssid"] = station_ssid;
    settings["mode"] = wifiMode == WIFI_STA ? "STA" : "AP";
    settings["wifi_dbm"] = wifi_GetClientRssi();
    settings["custom_hardware"] = hardware_flag(HARDWARE_customised);
    settings["target"] = &target_name[4];
    settings["version"] = VERSION;
    settings["git-commit"] = commit;
#if defined(TARGET_TX)
    settings["module-type"] = "TX";
#endif
#if defined(TARGET_RX)
    settings["module-type"] = "RX";
    settings["voltage_source_count"] = getDefinedVoltageSourceCount();
#if defined(HAS_GYRO)
    settings["has-gyro"] = GyroIsInitialized();
    settings["gyro-msg"] = GyroGetDiagMsg();
#endif
    if (hardware_pin(HARDWARE_vbat) != UNDEF_PIN)
    {
      settings["has-vbat"] = true;
      settings["vbat-voltage"] = GetVbatVoltage();
    }
#endif
#if defined(RADIO_SX128X)
    settings["radio-type"] = "SX128X";
    settings["has_low_band"] = false;
    settings["has_high_band"] = true;
    settings["reg_domain_high"] = FHSSconfig->domain;
#elif defined(RADIO_SX127X)
    settings["radio-type"] = "SX127X";
    settings["has_low_band"] = true;
    settings["has_high_band"] = false;
    settings["reg_domain_low"] = FHSSconfig->domain;
#elif defined(RADIO_LR1121)
    settings["radio-type"] = "LR1121";
    settings["has_low_band"] = POWER_OUTPUT_VALUES_COUNT != 0;
    settings["has_high_band"] = POWER_OUTPUT_VALUES_DUAL_COUNT != 0;
    settings["reg_domain_low"] = FHSSconfig->domain;
    settings["reg_domain_high"] = FHSSconfigDualBand->domain;
#endif
  }

  response->setLength();
  request->send(response);
}

static void GetRuntimeStatus(AsyncWebServerRequest *request)
{
  AsyncJsonResponse *response = new AsyncJsonResponse();
  JsonObject json = response->getRoot();
#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX)
  FlightControlDebugSnapshot driftSnapshot = {};
  flightControlGetDebugSnapshot(driftSnapshot);
  JsonObject drift = json["drift"].to<JsonObject>();
  drift["enabled"] = flightControlConfig.GetDriftAssist().enabled;
  drift["armed"] = driftSnapshot.armed;
  drift["requested"] = driftSnapshot.driftRequested;
  drift["reason"] = driftSnapshot.driftReason;
  drift["target_dps"] = driftSnapshot.yawRateTarget;
  drift["measured_dps"] = driftSnapshot.filteredGyroDps.z;
  drift["input_percent"] = driftSnapshot.driftThrottleInput * 0.1f;
  drift["output_percent"] = driftSnapshot.driftThrottleOutput * 0.1f;
  drift["reduction_percent"] = driftSnapshot.driftReduction * 100.0f;
#endif
#if defined(HAS_GYRO)
  JsonObject imu = json["imu"].to<JsonObject>();
  imu["gyro-ready"] = GyroIsInitialized();
  imu["frame"] = "sensor-raw";
  imu["calibrated"] = false;
  GyroSample gyroSample;
  if (GyroGetSample(gyroSample))
  {
    imu["sample-ms"] = gyroSample.timestampMs;
    imu["accel-valid"] = gyroSample.accelValid;

    JsonObject accel = imu["accel-mps2"].to<JsonObject>();
    accel["x"] = gyroSample.accelMps2.x;
    accel["y"] = gyroSample.accelMps2.y;
    accel["z"] = gyroSample.accelMps2.z;

    JsonObject gyro = imu["gyro-dps"].to<JsonObject>();
    gyro["x"] = gyroSample.gyroDps.x;
    gyro["y"] = gyroSample.gyroDps.y;
    gyro["z"] = gyroSample.gyroDps.z;

    #if defined(HAS_BASIC_FLIGHT_CONTROL)
    const float rawAccel[FC_IMU_AXIS_COUNT] = {
      gyroSample.accelMps2.x, gyroSample.accelMps2.y, gyroSample.accelMps2.z};
    const float rawGyro[FC_IMU_AXIS_COUNT] = {
      gyroSample.gyroDps.x, gyroSample.gyroDps.y, gyroSample.gyroDps.z};
    float transformedAccel[FC_IMU_AXIS_COUNT] = {};
    float transformedGyro[FC_IMU_AXIS_COUNT] = {};
    float orientation[FC_ORIENTATION_VALUE_COUNT];
    flightControlConfig.GetOrientation(orientation);
    for (uint8_t row = 0; row < FC_IMU_AXIS_COUNT; ++row)
    {
      for (uint8_t column = 0; column < FC_IMU_AXIS_COUNT; ++column)
      {
        const float coefficient = orientation[row * FC_IMU_AXIS_COUNT + column];
        transformedAccel[row] += coefficient * rawAccel[column];
        transformedGyro[row] += coefficient * rawGyro[column];
      }
    }
    JsonObject tfAccel = imu["tf-accel-mps2"].to<JsonObject>();
    tfAccel["x"] = transformedAccel[0];
    tfAccel["y"] = transformedAccel[1];
    tfAccel["z"] = transformedAccel[2];
    JsonObject tfGyro = imu["tf-gyro-dps"].to<JsonObject>();
    tfGyro["x"] = transformedGyro[0];
    tfGyro["y"] = transformedGyro[1];
    tfGyro["z"] = transformedGyro[2];
    imu["tf-frame"] = "aircraft";
    imu["tf-calibrated"] = false;
    #endif
  }
  else
  {
    imu["accel-valid"] = false;
  }
#endif
  response->setLength();
  request->send(response);
}

static void WebUpdateGetTarget(AsyncWebServerRequest *request)
{
  JsonDocument json;
  json["target"] = &target_name[4];
  json["version"] = String(VERSION) + " (" + commit + ")";
  json["product_name"] = product_name;
  json["lua_name"] = device_name;
  json["reg_domain"] = FHSSgetRegulatoryDomain();
#if defined(TARGET_TX)
  json["module-type"] = "TX";
#endif
#if defined(TARGET_RX)
  json["module-type"] = "RX";
#endif
#if defined(RADIO_SX128X)
  json["radio-type"] = "SX1280";
  json["has-sub-ghz"] = false;
#elif defined(RADIO_SX127X)
  json["radio-type"] = "SX127X";
  json["has-sub-ghz"] = true;
#elif defined(RADIO_LR1121)
  json["radio-type"] = "LR1121";
  json["has-sub-ghz"] = true;
#endif
#if defined(HAS_GYRO)
  json["has-gyro"] = GyroIsInitialized();
  json["gyro-msg"] = GyroGetDiagMsg();
#endif
#if defined(TARGET_RX)
  if (hardware_pin(HARDWARE_vbat) != UNDEF_PIN)
  {
    json["has-vbat"] = true;
    json["vbat-voltage"] = GetVbatVoltage();
  }
#endif

  AsyncResponseStream *response = request->beginResponseStream("application/json");
  serializeJson(json, *response);
  request->send(response);
}

#if defined(TARGET_TX)
static void UpdateConfiguration(AsyncWebServerRequest *request, JsonVariant &json)
{
  if (json["button-actions"].is<JsonVariant>()) {
    const JsonArray &array = json["button-actions"].as<JsonArray>();
    for (size_t button=0 ; button<array.size() ; button++)
    {
      tx_button_color_t action;
      for (int pos=0 ; pos<button_GetActionCnt() ; pos++)
      {
        action.val.actions[pos].pressType = array[button]["action"][pos]["is-long-press"];
        action.val.actions[pos].count = array[button]["action"][pos]["count"];
        action.val.actions[pos].action = array[button]["action"][pos]["action"];
      }
      action.val.color = array[button]["color"];
      config.SetButtonActions(button, &action);
    }
  }
  config.Commit();
  request->send(200, "text/plain", "Import/update complete");
}

static void ImportConfiguration(AsyncWebServerRequest *request, JsonVariant &json)
{
  if (json["config"].is<JsonVariant>())
  {
    json = json["config"];
  }

  if (json["fan-mode"].is<JsonVariant>()) config.SetFanMode(json["fan-mode"]);
  if (json["power-fan-threshold"].is<JsonVariant>()) config.SetPowerFanThreshold(json["power-fan-threshold"]);
  if (json["motion-mode"].is<JsonVariant>()) config.SetMotionMode(json["motion-mode"]);

  if (json["vtx-admin"].is<JsonObject>())
  {
    const auto vtxAdmin = json["vtx-admin"].as<JsonObject>();
    if (vtxAdmin["band"].is<JsonVariant>()) config.SetVtxBand(vtxAdmin["band"]);
    if (vtxAdmin["channel"].is<JsonVariant>()) config.SetVtxChannel(vtxAdmin["channel"]);
    if (vtxAdmin["pitmode"].is<JsonVariant>()) config.SetVtxPitmode(vtxAdmin["pitmode"]);
    if (vtxAdmin["power"].is<JsonVariant>()) config.SetVtxPower(vtxAdmin["power"]);
  }

  if (json["backpack"].is<JsonVariant>())
  {
    const auto backpack = json["backpack"].as<JsonObject>();
    if (backpack["disabled"].is<JsonVariant>()) config.SetBackpackDisable(backpack["disabled"]);
    if (backpack["dvr-start-delay"].is<JsonVariant>()) config.SetDvrStartDelay(backpack["dvr-start-delay"]);
    if (backpack["dvr-stop-delay"].is<JsonVariant>()) config.SetDvrStopDelay(backpack["dvr-stop-delay"]);
    if (backpack["dvr-aux-channel"].is<JsonVariant>()) config.SetDvrAux(backpack["dvr-aux-channel"]);
    if (backpack["telemetry-mode"].is<JsonVariant>()) config.SetBackpackTlmMode(backpack["telemetry-mode"]);
  }

  if (json["model"].is<JsonVariant>())
  {
    for(JsonPair kv : json["model"].as<JsonObject>())
    {
      const uint8_t model = atoi(kv.key().c_str());
      const auto modelJson = kv.value().as<JsonObject>();

      config.SetModelId(model);
      if (modelJson["packet-rate"].is<JsonVariant>()) config.SetRate(modelJson["packet-rate"]);
      if (modelJson["telemetry-ratio"].is<JsonVariant>()) config.SetTlm(modelJson["telemetry-ratio"]);
      if (modelJson["switch-mode"].is<JsonVariant>()) config.SetSwitchMode(modelJson["switch-mode"]);
      if (modelJson["link-mode"].is<JsonVariant>()) config.SetLinkMode(modelJson["link-mode"]);
      if (modelJson["model-match"].is<JsonVariant>()) config.SetModelMatch(modelJson["model-match"]);
      if (modelJson["tx-antenna"].is<JsonVariant>()) config.SetAntennaMode(modelJson["tx-antenna"]);
      if (modelJson["ptr-start-chan"].is<JsonVariant>()) config.SetPTRStartChannel(modelJson["ptr-start-chan"]);
      if (modelJson["ptr-enable-chan"].is<JsonVariant>()) config.SetPTREnableChannel(modelJson["ptr-enable-chan"]);
      if (modelJson["power"].is<JsonVariant>())
      {
        if (modelJson["power"]["max-power"].is<JsonVariant>()) config.SetPower(modelJson["power"]["max-power"]);
        if (modelJson["power"]["dynamic-power"].is<JsonVariant>()) config.SetDynamicPower(modelJson["power"]["dynamic-power"]);
        if (modelJson["power"]["boost-channel"].is<JsonVariant>()) config.SetBoostChannel(modelJson["power"]["boost-channel"]);
      }
      // have to commit after each model is updated
      config.Commit();
    }
  }

  UpdateConfiguration(request, json);
}

static void WebUpdateButtonColors(AsyncWebServerRequest *request, JsonVariant &json)
{
  int button1Color = json[0].as<int>();
  int button2Color = json[1].as<int>();
  DBGLN("%d %d", button1Color, button2Color);
  setButtonColors(button1Color, button2Color);
  request->send(200);
}
#else
/**
 * @brief: Copy uid to config if changed
*/
static void JsonUidToConfig(JsonVariant &json)
{
  const auto juid = json["uid"].as<JsonArray>();
  size_t juidLen = constrain(juid.size(), 0, UID_LEN);
  uint8_t newUid[UID_LEN] = { 0 };

  // Copy only as many bytes as were included, right-justified
  // This supports 6-digit UID as well as 4-digit (OTA bound) UID
  copyArray(juid, &newUid[UID_LEN-juidLen], juidLen);

  if (memcmp(newUid, config.GetUID(), UID_LEN) != 0)
  {
    config.SetUID(newUid);
    config.Commit();
    // Also copy it to the global UID in case the page is reloaded
    memcpy(UID, newUid, UID_LEN);
  }
}
static void UpdateConfiguration(AsyncWebServerRequest *request, JsonVariant &json)
{
  // Reject invalid drift changes before any configuration setters run.
  #if defined(HAS_BASIC_FLIGHT_CONTROL)
  auto rateTuning = flightControlConfig.GetRateTuning();
  if (!json["fc_feedback_reversed"].isNull()) {
    const JsonArray reversed = json["fc_feedback_reversed"].as<JsonArray>();
    if (reversed.size() != FC_PID_AXES) {
      request->send(400, "text/plain", "Invalid feedback reversal settings"); return;
    }
    rateTuning.feedbackReverseMask = 0;
    for (uint8_t axis = 0; axis < FC_PID_AXES; ++axis) {
      if (!reversed[axis].is<bool>()) {
        request->send(400, "text/plain", "Invalid feedback reversal settings"); return;
      }
      if (reversed[axis].as<bool>()) rateTuning.feedbackReverseMask |= 1U << axis;
    }
  }
  DriftAssistSettings nextDrift = flightControlConfig.GetDriftAssist();
  if (json["fc_drift"].is<JsonVariant>() && !driftSettingsFromJson(json["fc_drift"], nextDrift)) {
    request->send(400, "text/plain", "Invalid drift assistance parameters"); return;
  }
  if (json["fc_drift"].is<JsonVariant>()) {
    FlightControlDebugSnapshot snapshot = {};
    const bool snapshotValid = flightControlGetDebugSnapshot(snapshot);
    // Compare values rather than JSON key order.
    const auto &old = flightControlConfig.GetDriftAssist();
    const bool changed = old.enabled != nextDrift.enabled || old.channel != nextDrift.channel ||
      old.startUs != nextDrift.startUs || old.endUs != nextDrift.endUs ||
      old.thresholdDps != nextDrift.thresholdDps || old.rampDps != nextDrift.rampDps ||
      old.maxReductionPercent != nextDrift.maxReductionPercent || old.attackMs != nextDrift.attackMs || old.recoveryMs != nextDrift.recoveryMs;
    const uint32_t throttleRaw = ChannelData[2];
    const bool stateValid = snapshotValid && (uint32_t)(millis() - snapshot.updateTimestampMs) <= 100U &&
      connectionHasModelMatch && teamraceHasModelMatch &&
      throttleRaw != CRSF_CHANNEL_VALUE_UNSET && throttleRaw <= CRSF_CHANNEL_VALUE_EXT_MAX;
    const char *changeError = driftSettingsChangeError(changed, connectionState == connected,
      stateValid, snapshot.armed, stateValid ? CRSF_to_US(throttleRaw) : 0U);
    if (changeError) {
      request->send(409, "text/plain", changeError); return;
    }
  }
  if (nextDrift.enabled) {
    float mixer[FC_MIXER_VALUE_COUNT] = {};
    bool servos[FC_MIXER_MAX_MOTORS] = {};
    unsigned count = flightControlConfig.GetMixerCount();
    for (unsigned i = 0; i < count; ++i) mixer[i] = flightControlConfig.GetMixer()[i];
    for (unsigned i = 0; i < FC_MIXER_MAX_MOTORS; ++i) servos[i] = flightControlConfig.GetMixerOutputServo(i);
    if (json["fc_mixer"].is<JsonVariant>()) {
      JsonArray arr = json["fc_mixer"].as<JsonArray>(); count = arr.size();
      if (count > FC_MIXER_VALUE_COUNT || count % 4) { request->send(400, "text/plain", "Invalid car mixer"); return; }
      for (unsigned i = 0; i < count; ++i) {
        if (!arr[i].is<float>()) { request->send(400, "text/plain", "Invalid car mixer"); return; }
        mixer[i] = arr[i];
      }
    }
    if (json["fc_mixer_servos"].is<JsonVariant>()) {
      JsonArray arr = json["fc_mixer_servos"].as<JsonArray>();
      for (unsigned i = 0; i < FC_MIXER_MAX_MOTORS; ++i) servos[i] = i < arr.size() && arr[i].as<bool>();
    }
    const bool armEnabled = json["fc_arm_enabled"] | flightControlConfig.GetArmMode();
    const int armChannel = json["fc_arm_channel"] | (flightControlConfig.GetArmChannel() + 1);
    bool wifiEnabled = flightControlConfig.GetWifiCoexistEnabled();
    int wifiChannel = flightControlConfig.GetWifiCoexistChannel() + 1;
    if (json["fc_wifi_conditions"].is<JsonVariant>()) {
      JsonArray range = json["fc_wifi_conditions"]["coexist"].as<JsonArray>();
      wifiEnabled = range.size() >= 3; if (wifiEnabled) wifiChannel = range[0];
    }
    if (!driftMixerCompatible(mixer, servos, count) ||
      (armEnabled && armChannel == nextDrift.channel) || (wifiEnabled && wifiChannel == nextDrift.channel)) {
      request->send(400, "text/plain", "Drift assistance requires a car mixer and an independent switch channel"); return;
    }
  }
  #endif
  uint8_t protocol = json["serial-protocol"] | 0;
  config.SetSerialProtocol((eSerialProtocol)protocol);

#if defined(PLATFORM_ESP32)
  uint8_t protocol1 = json["serial1-protocol"] | 0;
  config.SetSerial1Protocol((eSerial1Protocol)protocol1);
#endif

  uint8_t failsafe = json["sbus-failsafe"] | 0;
  config.SetFailsafeMode((eFailsafeMode)failsafe);

  long modelid = json["modelid"] | 255;
  if (modelid < 0 || modelid > 63) modelid = 255;
  config.SetModelId((uint8_t)modelid);

  long forceTlm = json["force-tlm"] | false;
  config.SetForceTlmOff(forceTlm != 0);

  config.SetBindStorage((rx_config_bindstorage_t)(json["vbind"] | 0));
  JsonUidToConfig(json);

  JsonArray pwm = json["pwm"].as<JsonArray>();
  for(uint32_t channel = 0 ; channel < pwm.size() ; channel++)
  {
    rx_config_pwm_t pwmChannel;
    pwmChannel.raw = pwm[channel];
    if (OPT_PWM_OUT_ONLY &&
        (pwmChannel.val.mode == somSerial || pwmChannel.val.mode == somSCL || pwmChannel.val.mode == somSDA ||
         pwmChannel.val.mode == somSerial1RX || pwmChannel.val.mode == somSerial1TX))
    {
      pwmChannel.val.mode = som50Hz;
    }
    //DBGLN("PWMch(%u)=%u", channel, val);
    config.SetPwmChannelRaw(channel, pwmChannel.raw);
  }

  #if defined(HAS_BASIC_FLIGHT_CONTROL)
  JsonGainArrayToConfig(json, "fc_rate_pid", FC_PID_TERM_COUNT, [&](uint8_t index, int16_t value) {
    rateTuning.pid[index] = value;
  });
  JsonGainArrayToConfig(json, "fc_rate_ff", FC_RATE_FF_TERM_COUNT, [&](uint8_t axis, int16_t value) {
    rateTuning.feedforward[axis] = value;
  });
  JsonGainArrayToConfig(json, "fc_angle_pid", FC_PID_TERM_COUNT, [](uint8_t index, int16_t value) {
    flightControlConfig.SetAnglePid(index, value);
  });
  if (json["fc_angle_rate_limits_dps"].is<JsonVariant>())
  {
    JsonArray limits = json["fc_angle_rate_limits_dps"].as<JsonArray>();
    for (uint8_t axis = 0; axis < min(limits.size(), (size_t)FC_ANGLE_RATE_LIMIT_AXIS_COUNT); ++axis)
    {
      flightControlConfig.SetAngleRateLimitDps(axis, limits[axis].as<int>());
    }
  }
  if (json["fc_dterm_lpf_hz"].is<JsonVariant>())
  {
    flightControlConfig.SetDtermLpfHz(json["fc_dterm_lpf_hz"].as<int>());
  }
  if (json["fc_gyro_lpf_hz"].is<JsonVariant>())
  {
    flightControlConfig.SetGyroLpfHz(json["fc_gyro_lpf_hz"].as<int>());
  }
  if (json["fc_angle_rate_lpf_hz"].is<JsonVariant>())
  {
    flightControlConfig.SetAngleRateLpfHz(json["fc_angle_rate_lpf_hz"].as<int>());
  }
  if (json["fc_gyro_bias_mode"].is<JsonVariant>())
  {
    flightControlConfig.SetGyroBiasMode((FlightControlGyroBiasMode)json["fc_gyro_bias_mode"].as<int>());
  }
  if (json["fc_mode_conditions"].is<JsonVariant>())
  {
    JsonObject conditions = json["fc_mode_conditions"].as<JsonObject>();
    const char *modeKeys[] = {nullptr, "rate", "angle"};
    for (uint8_t mode = FLIGHT_CONTROL_MODE_RATE; mode < FLIGHT_CONTROL_MODE_COUNT; ++mode)
    {
      JsonArray condition = conditions[modeKeys[mode]].as<JsonArray>();
      flightControlConfig.SetModeEnabled((FlightControlMode)mode, condition.size() >= 3);
      if (condition.size() >= 3)
      {
        const int channel = condition[0] | (FC_MODE_CHANNEL_DEFAULT + 1);
        flightControlConfig.SetModeChannel((FlightControlMode)mode,
          (uint8_t)constrain(channel - 1, FC_MODE_CHANNEL_MIN, FC_MODE_CHANNEL_MAX));
        flightControlConfig.SetModeRange((FlightControlMode)mode,
          condition[1].as<uint16_t>(), condition[2].as<uint16_t>());
      }
    }
  }
  if (json["fc_arm_enabled"].is<JsonVariant>())
  {
    flightControlConfig.SetArmMode(json["fc_arm_enabled"] | false);
  }
  if (json["fc_wifi_conditions"].is<JsonVariant>())
  {
    JsonObject conditions = json["fc_wifi_conditions"].as<JsonObject>();
    JsonArray condition = conditions["coexist"].as<JsonArray>();
    flightControlConfig.SetWifiCoexistEnabled(condition.size() >= 3);
    if (condition.size() >= 3)
    {
      const int channel = condition[0] | (FC_WIFI_CHANNEL_DEFAULT + 1);
      flightControlConfig.SetWifiCoexistChannel(
        (uint8_t)constrain(channel - 1, FC_MODE_CHANNEL_MIN, FC_MODE_CHANNEL_MAX));
      flightControlConfig.SetWifiCoexistRange(
        condition[1].as<uint16_t>(), condition[2].as<uint16_t>());
    }
  }
  if (json["fc_arm_channel"].is<JsonVariant>())
  {
    const int channel = json["fc_arm_channel"] | (FC_ARM_CHANNEL_DEFAULT + 1);
    flightControlConfig.SetArmChannel((uint8_t)constrain(channel - 1, FC_MODE_CHANNEL_MIN, FC_MODE_CHANNEL_MAX));
  }
  if (json["fc_arm_range"].is<JsonVariant>())
  {
    uint16_t startUs;
    uint16_t endUs;
    if (JsonFlightControlRange(json["fc_arm_range"], startUs, endUs))
    {
      flightControlConfig.SetArmRange(startUs, endUs);
    }
  }
  JsonFlightControlMixerToConfig(json);
  JsonFlightControlMixerServosToConfig(json);
  JsonFlightControlOrientationToConfig(json);
  JsonFlightControlImuVectorToConfig(json, "fc_gyro_bias", &FlightControlConfig::SetGyroBias);
  JsonFlightControlImuVectorToConfig(json, "fc_accel_bias", &FlightControlConfig::SetAccelBias);
  JsonFlightControlImuVectorToConfig(json, "fc_accel_scale", &FlightControlConfig::SetAccelScale);
  if (json["fc_pwm_output_wifi_enabled"].is<JsonVariant>())
  {
    flightControlConfig.SetPwmOutputWifiEnabled(json["fc_pwm_output_wifi_enabled"] | false);
  }
  JsonArray pwmOutputLimits = json["fc_pwm_output_limits"].as<JsonArray>();
  for (uint8_t output = 0; output < min(pwmOutputLimits.size(), (size_t)FC_PWM_OUTPUT_MAX_COUNT); ++output)
  {
    JsonArray limits = pwmOutputLimits[output].as<JsonArray>();
    if (limits.size() >= 3)
    {
      flightControlConfig.SetPwmOutputLimits(output,
        limits[0].as<uint16_t>(), limits[1].as<uint16_t>(), limits[2].as<uint16_t>());
    }
  }
  if (json["fc_drift"].is<JsonVariant>()) flightControlConfig.SetDriftAssist(nextDrift);
  const bool hasRateTuning = json["fc_rate_pid"].is<JsonVariant>() || json["fc_rate_ff"].is<JsonVariant>() || !json["fc_feedback_reversed"].isNull();
  if (!flightControlConfig.Commit(hasRateTuning ? &rateTuning : nullptr) &&
      (hasRateTuning || json["fc_drift"].is<JsonVariant>() || json["fc_orientation"].is<JsonVariant>())) {
    request->send(500, "text/plain", "Failed to persist flight control configuration"); return;
  }
  #endif

  config.Commit();
  request->send(200, "text/plain", "Configuration updated");
}

#if defined(HAS_BASIC_FLIGHT_CONTROL)
static void UpdatePwmOutputRuntime(AsyncWebServerRequest *request, JsonVariant &json)
{
  if (json["enabled"].is<JsonVariant>())
  {
    flightControlConfig.SetPwmOutputWifiEnabled(json["enabled"] | false);
  }
  JsonArray values = json["values"].as<JsonArray>();
  for (uint8_t output = 0; output < min(values.size(), (size_t)FC_PWM_OUTPUT_MAX_COUNT); ++output)
  {
    flightControlConfig.SetPwmOutputWifiValue(output, values[output].as<uint16_t>());
  }
  request->send(200, "text/plain", "PWM runtime output updated");
}
#endif
#endif

static void WebUpdateSendNetworks(AsyncWebServerRequest *request)
{
  int numNetworks = WiFi.scanComplete();
  if (numNetworks >= 0 && millis() - lastScanTimeMS < STALE_WIFI_SCAN) {
    DBGLN("Found %d networks", numNetworks);
    std::set<String> vs;
    String s="[";
    for(int i=0 ; i<numNetworks ; i++) {
      String w = WiFi.SSID(i);
      DBGLN("found %s", w.c_str());
      if (vs.find(w)==vs.end() && w.length()>0) {
        if (!vs.empty()) s += ",";
        s += "\"" + w + "\"";
        vs.insert(w);
      }
    }
    s+="]";
    request->send(200, "application/json", s);
  } else {
    if (WiFi.scanComplete() != WIFI_SCAN_RUNNING)
    {
      #if defined(PLATFORM_ESP8266)
      scanComplete = false;
      WiFi.scanNetworksAsync([](int){
        scanComplete = true;
      });
      #else
      WiFi.scanNetworks(true);
      #endif
      lastScanTimeMS = millis();
    }
    request->send(204, "application/json", "[]");
  }
}

static void sendResponse(AsyncWebServerRequest *request, const String &msg, WiFiMode_t mode) {
  AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", msg);
  response->addHeader("Connection", "close");
  request->send(response);
  changeTime = millis();
  changeMode = mode;
}

static void WebUpdateAccessPoint(AsyncWebServerRequest *request)
{
  DBGLN("Starting Access Point");
  String msg = String("Access Point starting, please connect to access point '") + wifi_ap_ssid + "' with password '" + wifi_ap_password + "'";
  sendResponse(request, msg, WIFI_AP);
}

static void WebUpdateConnect(AsyncWebServerRequest *request)
{
  DBGLN("Connecting to network");
  String msg = String("Connecting to network '") + station_ssid + "', connect to http://" +
    wifi_hostname + ".local from a browser on that network";
  sendResponse(request, msg, WIFI_STA);
}

static void WebUpdateSetHome(AsyncWebServerRequest *request)
{
  String ssid = request->arg("network");
  String password = request->arg("password");
  String onInterval = request->arg("wifi-on-interval");

  DBGLN("Setting network %s", ssid.c_str());
  strcpy(station_ssid, ssid.c_str());
  strcpy(station_password, password.c_str());
  if (request->hasArg("save")) {
    strlcpy(firmwareOptions.home_wifi_ssid, ssid.c_str(), sizeof(firmwareOptions.home_wifi_ssid));
    strlcpy(firmwareOptions.home_wifi_password, password.c_str(), sizeof(firmwareOptions.home_wifi_password));
    firmwareOptions.wifi_auto_on_interval = (onInterval.isEmpty() ? -1 : onInterval.toInt()) * 1000;
    saveOptions();
  }
  WebUpdateConnect(request);
}

static void WebUpdateForget(AsyncWebServerRequest *request)
{
  DBGLN("Forget network");
  String onInterval = request->arg("wifi-on-interval");
  firmwareOptions.home_wifi_ssid[0] = 0;
  firmwareOptions.home_wifi_password[0] = 0;
  firmwareOptions.wifi_auto_on_interval = (onInterval.isEmpty() ? -1 : onInterval.toInt()) * 1000;
  saveOptions();
  station_ssid[0] = 0;
  station_password[0] = 0;
  String msg = String("Home network forgotten, please connect to access point '") + wifi_ap_ssid + "' with password '" + wifi_ap_password + "'";
  sendResponse(request, msg, WIFI_AP);
}

static void WebUpdateHandleNotFound(AsyncWebServerRequest *request)
{
  if (captivePortal(request))
  { // If captive portal redirect instead of displaying the error page.
    return;
  }
  String message = F("File Not Found\n\n");
  message += F("URI: ");
  message += request->url();
  message += F("\nMethod: ");
  message += (request->method() == HTTP_GET) ? "GET" : "POST";
  message += F("\nArguments: ");
  message += request->args();
  message += F("\n");

  for (uint8_t i = 0; i < request->args(); i++)
  {
    message += String(F(" ")) + request->argName(i) + F(": ") + request->arg(i) + F("\n");
  }
  AsyncWebServerResponse *response = request->beginResponse(404, "text/plain", message);
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  response->addHeader("Pragma", "no-cache");
  response->addHeader("Expires", "-1");
  request->send(response);
}

static void corsPreflightResponse(AsyncWebServerRequest *request) {
  AsyncWebServerResponse *response = request->beginResponse(204, "text/plain");
  request->send(response);
}

static void abortActiveUpdate()
{
#if defined(PLATFORM_ESP32)
  if (Update.isRunning())
  {
    Update.abort();
  }
#endif
}

static void WebUploadResponseHandler(AsyncWebServerRequest *request) {
  if (rejectedConcurrentUploads.erase(request) != 0)
  {
    SendUploadJson(request, "error", "Upload is not allowed because another firmware upload is already in progress.");
    return;
  }
  const bool forceConfirmation = request->url() == "/forceupdate";
  if (!forceConfirmation && activeUploadRequest != request)
  {
    SendUploadJson(request, "error", "Upload is not allowed because the request did not contain a firmware file.");
    return;
  }
  if (!forceConfirmation)
  {
    activeUploadRequest = nullptr;
  }

  if (uploadRejectReason.length() == 0 && (!uploadFinalChunkSeen || totalSize != uploadExpectedSize))
  {
    SetUploadRejectReason(String("Firmware upload is incomplete: received ") + totalSize +
      " of " + uploadExpectedSize + " bytes.");
  }

  if (uploadRejectReason.length() == 0 && Update.hasError())
  {
    StreamString updateError;
    Update.printError(updateError);
    updateError.trim();
    SetUploadRejectReason(String("Flash writer rejected the image: ") + updateError);
  }

#if defined(PLATFORM_ESP32)
  if (uploadRejectReason.length() == 0)
  {
    String validationError;
    if (!ValidateUploadedUnifiedConfiguration(validationError))
    {
      SetUploadRejectReason(validationError);
    }
  }
#endif

  if (uploadRejectReason.length() != 0)
  {
    abortActiveUpdate();
    uploadAwaitingForce = false;
    DBGLN("Firmware upload rejected: %s", uploadRejectReason.c_str());
    SendUploadJson(request, "error", uploadRejectReason);
    return;
  }

  const bool productMismatch = uploadedProductName.length() != 0 &&
    uploadedProductName != String(product_name);
  if (!force_update && (!target_seen || productMismatch))
  {
    uploadAwaitingForce = true;
    String message = String("Current target: ") + (const char *)&target_name[4] + ".";
    if (target_found.length() != 0)
    {
      message += String(" Uploaded image target: ") + target_found + ".";
    }
    if (productMismatch)
    {
      message += String(" Current product: ") + product_name +
        ". Uploaded product: " + uploadedProductName + ".";
    }
    message += " Verify that the firmware is for this exact board before choosing Flash Anyway.";
    SendUploadJson(request, "mismatch", message);
    return;
  }

  uploadAwaitingForce = false;
  if (!Update.end())
  {
    StreamString updateError;
    Update.printError(updateError);
    updateError.trim();
    const String reason = String("Final firmware verification failed: ") + updateError;
    DBGLN("%s", reason.c_str());
    SendUploadJson(request, "error", reason);
    return;
  }

  DBGLN("Update complete, rebooting");
  String message = "Update complete and verified. ";
#if defined(TARGET_RX)
  message += "Keep power connected and wait for the LED to resume blinking.";
#else
  message += "Keep power connected while the device reboots.";
#endif
  SendUploadJson(request, "ok", message);
  scheduleRebootTime(1500);
}

static void WebUploadDataHandler(AsyncWebServerRequest *request, const String& filename, size_t index, uint8_t *data, size_t len, bool final) {
  if (index == 0) {
    #if defined(TARGET_TX) && defined(PLATFORM_ESP32)
      WifiJoystick::StopJoystickService();
    #endif

    if (activeUploadRequest && activeUploadRequest != request)
    {
      rejectedConcurrentUploads.insert(request);
      request->onDisconnect([request]() {
        rejectedConcurrentUploads.erase(request);
      });
      return;
    }
    activeUploadRequest = request;
    request->onDisconnect([request]() {
      if (activeUploadRequest == request)
      {
        activeUploadRequest = nullptr;
        if (!uploadAwaitingForce && Update.isRunning() && totalSize < uploadExpectedSize)
        {
          abortActiveUpdate();
          SetUploadRejectReason("Firmware upload connection was interrupted before completion.");
        }
      }
    });

    uploadRejectReason.clear();
    uploadedProductName.clear();
    uploadExpectedSize = 0;
    uploadFinalChunkSeen = false;
    uploadAwaitingForce = false;
    uploadedImageHeaderBytes = 0;
    memset(uploadedImageHeader, 0, sizeof(uploadedImageHeader));
    target_seen = false;
    target_found.clear();
    target_complete = false;
    target_pos = 0;
    totalSize = 0;
    force_update = request->hasArg("force");

    abortActiveUpdate();

    if (!request->hasHeader("X-FileSize") ||
        !ParseUploadSize(request->header("X-FileSize"), uploadExpectedSize))
    {
      SetUploadRejectReason("Upload is not allowed because X-FileSize is missing or invalid.");
      return;
    }
    if (request->hasHeader("X-File-MD5") &&
        !IsLowerHexDigest(request->header("X-File-MD5"), 32))
    {
      SetUploadRejectReason("Upload is not allowed because X-File-MD5 is invalid.");
      return;
    }

    DBGLN("Update: '%s' size %u", filename.c_str(), uploadExpectedSize);
    #if defined(PLATFORM_ESP8266)
    Update.runAsync(true);
    uint32_t maxSketchSpace = (ESP.getFreeSketchSpace() - 0x1000) & 0xFFFFF000;
    DBGLN("Free space = %u", maxSketchSpace);
    UNUSED(maxSketchSpace); // for warning
    #endif
    if (!Update.begin(uploadExpectedSize, U_FLASH)) {
      StreamString updateError;
      Update.printError(updateError);
      updateError.trim();
      SetUploadRejectReason(String("Upload is not allowed: ") + updateError);
      return;
    }
    if (request->hasHeader("X-File-MD5"))
    {
      String expectedMd5 = request->header("X-File-MD5");
      expectedMd5.toLowerCase();
      if (!Update.setMD5(expectedMd5.c_str()))
      {
        SetUploadRejectReason("Upload is not allowed because the MD5 checksum could not be initialized.");
        abortActiveUpdate();
        return;
      }
    }
  }

  if (uploadRejectReason.length() != 0)
  {
    return;
  }

  if ((uint64_t)index + len > uploadExpectedSize)
  {
    SetUploadRejectReason("Upload contains more data than declared by X-FileSize.");
    abortActiveUpdate();
    return;
  }

  if (uploadedImageHeaderBytes < sizeof(uploadedImageHeader) && index < sizeof(uploadedImageHeader))
  {
    const size_t copyOffset = index;
    const size_t copyLength = min(len, sizeof(uploadedImageHeader) - copyOffset);
    memcpy(uploadedImageHeader + copyOffset, data, copyLength);
    uploadedImageHeaderBytes = max(uploadedImageHeaderBytes, copyOffset + copyLength);
  }

  if (len) {
    DBGVLN("writing %d", len);
    if (Update.write(data, len) == len) {
      if (force_update || (totalSize == 0 && *data == 0x1F))
        target_seen = true;
      if (!target_seen) {
        for (size_t i=0 ; i<len ;i++) {
          if (!target_complete && (target_pos >= 4 || target_found.length() > 0)) {
            if (target_pos == 4) {
              target_found.clear();
            }
            if (data[i] == 0 || target_found.length() > 50) {
              target_complete = true;
            }
            else {
              target_found += (char)data[i];
            }
          }
          if (data[i] == target_name[target_pos]) {
            ++target_pos;
            if (target_pos >= target_name_size) {
              target_seen = true;
            }
          }
          else {
            target_pos = 0; // Startover
          }
        }
      }
      totalSize += len;
    } else {
      StreamString updateError;
      Update.printError(updateError);
      updateError.trim();
      SetUploadRejectReason(String("Flash write failed after ") + totalSize +
        " bytes: " + updateError);
      DBGLN("%s", uploadRejectReason.c_str());
    }
  }
  if (final)
  {
    uploadFinalChunkSeen = true;
  }
}

static void WebUploadForceUpdateHandler(AsyncWebServerRequest *request) {
  if (request->arg("action").equals("confirm")) {
    if (!uploadAwaitingForce || !Update.isRunning())
    {
      SendUploadJson(request, "error", "There is no complete, structurally valid firmware upload waiting for confirmation.");
      return;
    }
    force_update = true;
    target_seen = true;
    WebUploadResponseHandler(request);
  } else {
    #if defined(PLATFORM_ESP32)
      Update.abort();
    #endif
    uploadAwaitingForce = false;
    SendUploadJson(request, "ok", "Update cancelled; the current firmware was not replaced.");
  }
}

#if defined(TARGET_TX) && defined(PLATFORM_ESP32)
static void WebUdpControl(AsyncWebServerRequest *request)
{
  const String &action = request->arg("action");
  if (action.equals("joystick_begin"))
  {
    WifiJoystick::StartSending(request->client()->remoteIP(),
      request->arg("interval").toInt(), request->arg("channels").toInt());
    request->send(200, "text/plain", "ok");
  }
  else if (action.equals("joystick_end"))
  {
    WifiJoystick::StopSending();
    request->send(200, "text/plain", "ok");
  }
}
#endif

static size_t firmwareOffset = 0;
static size_t getFirmwareChunk(uint8_t *data, size_t len, size_t pos)
{
  uint8_t *dst;
  uint8_t alignedBuffer[7];
  if ((uintptr_t)data % 4 != 0)
  {
    // If data is not aligned, read aligned byes using the local buffer and hope the next call will be aligned
    dst = (uint8_t *)((uint32_t)alignedBuffer / 4 * 4);
    len = 4;
  }
  else
  {
    // Otherwise just make sure len is a multiple of 4 and smaller than a sector
    dst = data;
    len = constrain((len / 4) * 4, 4, SPI_FLASH_SEC_SIZE);
  }

  ESP.flashRead(firmwareOffset + pos, (uint32_t *)dst, len);

  // If using local stack buffer, move the 4 bytes into the passed buffer
  // data is known to not be aligned so it is moved byte-by-byte instead of as uint32_t*
  if ((void *)dst != (void *)data)
  {
    for (unsigned b=len; b>0; --b)
      *data++ = *dst++;
  }
  return len;
}

static void WebUpdateGetFirmware(AsyncWebServerRequest *request) {
  #if defined(PLATFORM_ESP32)
  const esp_partition_t *running = esp_ota_get_running_partition();
  if (running) {
      firmwareOffset = running->address;
  }
  #endif
  const size_t firmwareTrailerSize = 4096;  // max number of bytes for the options/hardware layout json
  AsyncWebServerResponse *response = request->beginResponse("application/octet-stream", (size_t)ESP.getSketchSize() + firmwareTrailerSize, &getFirmwareChunk);
  String filename = String("attachment; filename=\"") + (const char *)&target_name[4] + "_" + VERSION + ".bin\"";
  response->addHeader("Content-Disposition", filename);
  request->send(response);
}

static void HandleContinuousWave(AsyncWebServerRequest *request) {
  if (request->hasArg("radio")) {
    SX12XX_Radio_Number_t radio = request->arg("radio").toInt() == 1 ? SX12XX_Radio_1 : SX12XX_Radio_2;

#if defined(RADIO_LR1121)
    bool setSubGHz = false;
    setSubGHz = request->arg("subGHz").toInt() == 1;
#endif

    AsyncWebServerResponse *response = request->beginResponse(204);
    response->addHeader("Connection", "close");
    request->send(response);

    Radio.TXdoneCallback = [](){};
    Radio.Begin(FHSSgetMinimumFreq(), FHSSgetMaximumFreq());

    POWERMGNT::init();
    POWERMGNT::setPower(POWERMGNT::getMinPower());

#if defined(RADIO_LR1121)
    Radio.startCWTest(setSubGHz ? FHSSconfig->freq_center : FHSSconfigDualBand->freq_center, radio);
#else
    Radio.startCWTest(FHSSconfig->freq_center, radio);
#if defined(RADIO_SX127X)
    deferExecutionMillis(50, [radio](){ Radio.cwRepeat(radio); });
#endif
#endif
  } else {
    int radios = (GPIO_PIN_NSS_2 == UNDEF_PIN) ? 1 : 2;
    request->send(200, "application/json", String("{\"radios\": ") + radios + ", \"center\": "+ FHSSconfig->freq_center +
#if defined(RADIO_LR1121)
            ", \"center2\": "+ FHSSconfigDualBand->freq_center +
#endif
            "}");
  }
}

static bool initialize()
{
  wifiStarted = false;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  #if defined(PLATFORM_ESP8266)
  WiFi.forceSleepBegin();
  #endif
  registerButtonFunction(ACTION_START_WIFI, [](){
    setWifiUpdateMode();
  });
  return true;
}

static void startWiFi(unsigned long now)
{
  if (wifiStarted) {
    return;
  }

  if (connectionState < FAILURE_STATES && !flightControlWifiCoexist) {
    hwTimer::stop();
#if defined(TARGET_RX) && defined(PLATFORM_ESP32)
    disableVTxSpi();
#endif

    // Set transmit power to minimum
    POWERMGNT::setPower(MinPower);

    setWifiUpdateMode();

    DBGLN("Stopping Radio");
    Radio.End();
  }

  DBGLN("Begin Webupdater");

  WiFi.persistent(false);
  WiFi.disconnect();
  WiFi.mode(WIFI_OFF);
  strcpy(station_ssid, firmwareOptions.home_wifi_ssid);
  strcpy(station_password, firmwareOptions.home_wifi_password);
  // Coexistence keeps ELRS running. Expose the RX access point immediately
  // so the device remains directly discoverable.
  if (flightControlWifiCoexist || station_ssid[0] == 0) {
    changeTime = now;
    changeMode = WIFI_AP;
  }
  else {
    changeTime = now;
    changeMode = WIFI_STA;
  }
  laststatus = WL_DISCONNECTED;
  wifiStarted = true;
}

#if defined(WIFI_ENABLE_MDNS)
static void startMDNS()
{
  if (!MDNS.begin(wifi_hostname))
  {
    DBGLN("Error starting mDNS");
    return;
  }

  String options = "-DAUTO_WIFI_ON_INTERVAL=" + (firmwareOptions.wifi_auto_on_interval == -1 ? "-1" : String(firmwareOptions.wifi_auto_on_interval / 1000));

  #if defined(TARGET_TX)
  if (firmwareOptions.unlock_higher_power)
  {
    options += " -DUNLOCK_HIGHER_POWER";
  }
  options += " -DTLM_REPORT_INTERVAL_MS=" + String(firmwareOptions.tlm_report_interval);
  options += " -DFAN_MIN_RUNTIME=" + String(firmwareOptions.fan_min_runtime);
  #endif

  #if defined(TARGET_RX)
  if (firmwareOptions.lock_on_first_connection)
  {
    options += " -DLOCK_ON_FIRST_CONNECTION";
  }
  options += " -DRCVR_UART_BAUD=" + String(firmwareOptions.uart_baud);
  #endif

  String instance = String(wifi_hostname) + "_" + WiFi.macAddress();
  instance.replace(":", "");
  #if defined(PLATFORM_ESP8266)
    // We have to do it differently on ESP8266 as setInstanceName has the side-effect of chainging the hostname!
    MDNS.setInstanceName(wifi_hostname);
    MDNSResponder::hMDNSService service = MDNS.addService(instance.c_str(), "http", "tcp", 80);
    MDNS.addServiceTxt(service, "vendor", "elrs");
    MDNS.addServiceTxt(service, "target", (const char *)&target_name[4]);
    MDNS.addServiceTxt(service, "device", (const char *)device_name);
    MDNS.addServiceTxt(service, "product", (const char *)product_name);
    MDNS.addServiceTxt(service, "version", VERSION);
    MDNS.addServiceTxt(service, "options", options.c_str());
    MDNS.addServiceTxt(service, "type", "rx");
    // If the probe result fails because there is another device on the network with the same name
    // use our unique instance name as the hostname. A better way to do this would be to use
    // MDNSResponder::indexDomain and change wifi_hostname as well.
    MDNS.setHostProbeResultCallback([instance](const char* p_pcDomainName, bool p_bProbeResult) {
      if (!p_bProbeResult) {
        WiFi.hostname(instance);
        MDNS.setInstanceName(instance);
      }
    });
  #else
    MDNS.setInstanceName(instance);
    MDNS.addService("http", "tcp", 80);
    MDNS.addServiceTxt("http", "tcp", "vendor", "elrs");
    MDNS.addServiceTxt("http", "tcp", "target", (const char *)&target_name[4]);
    MDNS.addServiceTxt("http", "tcp", "device", (const char *)device_name);
    MDNS.addServiceTxt("http", "tcp", "product", (const char *)product_name);
    MDNS.addServiceTxt("http", "tcp", "version", VERSION);
    MDNS.addServiceTxt("http", "tcp", "options", options.c_str());
  #if defined(TARGET_TX)
    MDNS.addServiceTxt("http", "tcp", "type", "tx");
  #else
    MDNS.addServiceTxt("http", "tcp", "type", "rx");
  #endif
  #endif

  #if defined(TARGET_TX) && defined(PLATFORM_ESP32)
    MDNS.addService("elrs", "udp", JOYSTICK_PORT);
    MDNS.addServiceTxt("elrs", "udp", "device", (const char *)device_name);
    MDNS.addServiceTxt("elrs", "udp", "version", String(JOYSTICK_VERSION).c_str());
  #endif
}
#endif

static void addCaptivePortalHandlers()
{
    // Windows 11 captive portal workaround
    server.on("/connecttest.txt", [](AsyncWebServerRequest *request) {
        request->redirect("http://logout.net");
    });

    // A 404 stops win 10 keep calling this repeatedly and panicking the esp32
    server.on("/wpad.dat", [](AsyncWebServerRequest *request) {
        request->send(404);
    });

    // Firefox captive portal call home
    server.on("/success.txt", [](AsyncWebServerRequest *request) {
        request->send(200);
    });

    // Android AP connectivity check
    server.on("/generate_204", [](AsyncWebServerRequest *request) {
        request->send(204);
    });
    server.on("/gen_204", [](AsyncWebServerRequest *request) {
        request->send(204);
    });

    // URIs that should redirect to WebUpdateHandleRoot
    const char* rootUris[] = {
        "/",                             // Actual root
        "/library/test/success.html",    // Apple call home
        "/hotspot-detect.html",          // Apple call home
        "/connectivity-check.html",      // Ubuntu
        "/check_network_status.txt",     // Ubuntu
        "/ncsi.txt",                     // Windows call home
        "/canonical.html",               // Firefox captive portal call home
        "/fwlink",                       // Microsoft
        "/redirect"                      // Microsoft redirect
    };

    for (const char* uri : rootUris)
        server.on(uri, WebUpdateHandleRoot);
}

static void startServices()
{
  if (servicesStarted) {
    #if defined(PLATFORM_ESP32) && defined(WIFI_ENABLE_MDNS)
      MDNS.end();
      startMDNS();
    #endif
    return;
  }

#if !defined(EXTERNAL_CONFIGURATOR_ONLY)
  for (auto asset : WEB_ASSETS)
  {
      server.on(asset.path, WebUpdateSendContent);
  }
#endif
  server.on("/networks.json", WebUpdateSendNetworks);
  server.on("/sethome", WebUpdateSetHome);
  server.on("/forget", WebUpdateForget);
  server.on("/connect", WebUpdateConnect);
  server.on("/config", HTTP_GET, GetConfiguration);
  server.on("/config", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/status.json", HTTP_GET, GetRuntimeStatus);
  server.on("/status.json", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/target", HTTP_GET, WebUpdateGetTarget);
  server.on("/target", HTTP_OPTIONS, corsPreflightResponse);
#if defined(PLATFORM_ESP32_C3) && defined(TARGET_RX)
  server.on("/am32/status", HTTP_GET, am32Status);
  server.on("/am32/status", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/am32", HTTP_OPTIONS, corsPreflightResponse);
  {
    auto *am32Handler = new AsyncCallbackJsonWebHandler("/am32", am32Action);
    am32Handler->setMaxContentLength(1024);
    server.addHandler(am32Handler);
  }
#endif
  #if defined(TARGET_RX) && defined(HAS_BASIC_FLIGHT_CONTROL)
  server.on("/pwm-output", HTTP_OPTIONS, corsPreflightResponse);
  #endif
  server.on("/access", WebUpdateAccessPoint);
  server.on("/firmware.bin", WebUpdateGetFirmware);

  server.on("/update", HTTP_POST, WebUploadResponseHandler, WebUploadDataHandler);
  server.on("/update", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/forceupdate", WebUploadForceUpdateHandler);
  server.on("/forceupdate", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/cw", HandleContinuousWave);

  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
  DefaultHeaders::Instance().addHeader("Access-Control-Max-Age", "600");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "POST,GET,OPTIONS");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "*");

  server.on("/hardware.json", HTTP_GET | HTTP_POST, getFile, nullptr, putFile);
  server.on("/hardware.json", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/options.json", HTTP_GET, getFile);
  server.on("/options.json", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/reboot", HandleReboot);
  server.on("/reboot", HTTP_OPTIONS, corsPreflightResponse);
  server.on("/reset", HandleReset);
  server.on("/reset", HTTP_OPTIONS, corsPreflightResponse);
  #if defined(TARGET_TX) && defined(PLATFORM_ESP32)
    server.on("/udpcontrol", HTTP_POST, WebUdpControl);
  #endif

  server.addHandler(new AsyncCallbackJsonWebHandler("/config", UpdateConfiguration));
  server.addHandler(new AsyncCallbackJsonWebHandler("/options.json", UpdateSettings));
  #if defined(TARGET_RX)
    server.addHandler(new AsyncCallbackJsonWebHandler("/voltage-sample", SampleVoltageSources));
    #if defined(HAS_BASIC_FLIGHT_CONTROL)
    server.addHandler(new AsyncCallbackJsonWebHandler("/pwm-output", UpdatePwmOutputRuntime));
    #endif
  #endif
  #if defined(TARGET_TX)
    server.addHandler(new AsyncCallbackJsonWebHandler("/buttons", WebUpdateButtonColors));
    auto *handler = new AsyncCallbackJsonWebHandler("/import", ImportConfiguration);
    handler->setMaxContentLength(32768);
    server.addHandler(handler);
    server.on("/buttons", HTTP_OPTIONS, corsPreflightResponse);
    server.on("/import", HTTP_OPTIONS, corsPreflightResponse);
  #endif

  #if defined(RADIO_LR1121)
    server.on("/lr1121", HTTP_OPTIONS, corsPreflightResponse);
    server.on("/lr1121.json", HTTP_OPTIONS, corsPreflightResponse);
    addLR1121Handlers(server);
  #endif

  addCaptivePortalHandlers();

  server.onNotFound(WebUpdateHandleNotFound);

  server.begin();

  dnsServer.start(DNS_PORT, "*", ipAddress);
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);

  #if defined(WIFI_ENABLE_MDNS)
    startMDNS();
  #endif

  #if defined(TARGET_TX) && defined(PLATFORM_ESP32)
    WifiJoystick::StartJoystickService();
  #endif

  servicesStarted = true;
#if defined(WIFI_ENABLE_MDNS)
  DBGLN("HTTPUpdateServer ready! Open http://%s.local in your browser", wifi_hostname);
#else
  DBGLN("HTTPUpdateServer ready!");
#endif
  #if defined(TARGET_RX)
  wifi2tcp.begin();
  #endif
}

static void HandleWebUpdate()
{
  unsigned long now = millis();
  wl_status_t status = WiFi.status();

  if (status != laststatus && wifiMode == WIFI_STA) {
    DBGLN("WiFi status %d", status);
    switch(status) {
      case WL_NO_SSID_AVAIL:
      case WL_CONNECT_FAILED:
      case WL_CONNECTION_LOST:
        changeTime = now;
        changeMode = WIFI_AP;
        break;
      case WL_DISCONNECTED: // try reconnection
        changeTime = now;
        break;
      default:
        break;
    }
    laststatus = status;
  }
  if (status != WL_CONNECTED && wifiMode == WIFI_STA && (now - changeTime) > 30000) {
    changeTime = now;
    changeMode = WIFI_AP;
    DBGLN("Connection failed %d", status);
  }
  if (changeMode != wifiMode && changeMode != WIFI_OFF && (now - changeTime) > 500) {
    switch(changeMode) {
      case WIFI_AP:
        DBGLN("Changing to AP mode");
        WiFi.disconnect();
        wifiMode = WIFI_AP;
        #if defined(PLATFORM_ESP32)
        WiFi.setHostname(wifi_hostname); // hostname must be set before the mode is set to STA
        #endif
        WiFi.mode(wifiMode);
        #if defined(PLATFORM_ESP8266)
        WiFi.setHostname(wifi_hostname); // hostname must be set before the mode is set to STA
        #endif
        changeTime = now;
        #if defined(PLATFORM_ESP8266)
        WiFi.setOutputPower(13.5);
        WiFi.setPhyMode(WIFI_PHY_MODE_11N);
        #elif defined(PLATFORM_ESP32)
        WiFi.setTxPower(WIFI_POWER_19_5dBm);
        #endif
        WiFi.softAPConfig(ipAddress, ipAddress, netMsk);
        WiFi.softAP(wifi_ap_ssid, wifi_ap_password);
        startServices();
        break;
      case WIFI_STA:
        DBGLN("Connecting to network '%s'", station_ssid);
        wifiMode = WIFI_STA;
        #if defined(PLATFORM_ESP32)
        WiFi.setHostname(wifi_hostname); // hostname must be set before the mode is set to STA
        #endif
        WiFi.mode(wifiMode);
        #if defined(PLATFORM_ESP8266)
        WiFi.setHostname(wifi_hostname); // hostname must be set after the mode is set to STA
        #endif
        changeTime = now;
        #if defined(PLATFORM_ESP8266)
        WiFi.setOutputPower(13.5);
        WiFi.setPhyMode(WIFI_PHY_MODE_11N);
        #elif defined(PLATFORM_ESP32)
        WiFi.setTxPower(WIFI_POWER_19_5dBm);
        WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
        WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
        #endif
        WiFi.begin(station_ssid, station_password);
        startServices();
      default:
        break;
    }
    #if defined(PLATFORM_ESP8266) && defined(WIFI_ENABLE_MDNS)
      MDNS.notifyAPChange();
    #endif
    changeMode = WIFI_OFF;
  }

  #if defined(PLATFORM_ESP8266)
  if (scanComplete)
  {
    WiFi.mode(wifiMode);
    scanComplete = false;
  }
  #endif

  if (servicesStarted)
  {
    dnsServer.processNextRequest();
    #if defined(PLATFORM_ESP8266) && defined(WIFI_ENABLE_MDNS)
      MDNS.update();
    #endif

    #if defined(TARGET_TX) && defined(PLATFORM_ESP32)
      WifiJoystick::Loop(now);
    #endif
  }
}

static int start()
{
  ipAddress.fromString(wifi_ap_address);
  return firmwareOptions.wifi_auto_on_interval;
}

static int event()
{
  if (connectionState == wifiUpdate || connectionState > FAILURE_STATES || flightControlWifiCoexist)
  {
    if (!wifiStarted) {
      startWiFi(millis());
      return DURATION_IMMEDIATELY;
    }
  }
  else if (wifiStarted)
  {
    wifiStarted = false;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    wifiMode = WIFI_OFF;
    changeMode = WIFI_OFF;
    #if defined(PLATFORM_ESP8266)
    WiFi.forceSleepBegin();
    #endif
  }
  return DURATION_IGNORE;
}

static int timeout()
{
  if (wifiStarted)
  {
    HandleWebUpdate();
#if defined(PLATFORM_ESP8266)
    // When in STA mode, a small delay reduces power use from 90mA to 30mA when idle
    // In AP mode, it doesn't seem to make a measurable difference, but does not hurt
    // Only done on 8266 as the ESP32 runs a throttled task
    if (!Update.isRunning())
      delay(1);
    return DURATION_IMMEDIATELY;
#else
    // All the web traffic is async apart from changing modes and MSP2WIFI
    // No need to run balls-to-the-wall; the wifi runs on this core too (0)
    return 2;
#endif
  }

  #if defined(TARGET_TX)
  // if webupdate was requested before or .wifi_auto_on_interval has elapsed but uart is not detected
  // start webupdate, there might be wrong configuration flashed.
  if(firmwareOptions.wifi_auto_on_interval != -1 && webserverPreventAutoStart == false && connectionState < wifiUpdate && !wifiStarted){
    DBGLN("No CRSF ever detected, starting WiFi");
    setWifiUpdateMode();
    return DURATION_IMMEDIATELY;
  }
  #elif defined(TARGET_RX)
  if (firmwareOptions.wifi_auto_on_interval != -1 && !webserverPreventAutoStart && (connectionState == disconnected || connectionState == radioFailed))
  {
    static bool pastAutoInterval = false;
    // If InBindingMode then wait at least 60 seconds before going into wifi,
    // regardless of if .wifi_auto_on_interval is set to less
    if (!InBindingMode || firmwareOptions.wifi_auto_on_interval >= 60000 || pastAutoInterval)
    {
      setWifiUpdateMode();
      return DURATION_IMMEDIATELY;
    }
    pastAutoInterval = true;
    return (60000 - firmwareOptions.wifi_auto_on_interval);
  }
  #endif
  return DURATION_NEVER;
}

device_t WIFI_device = {
  .initialize = initialize,
  .start = start,
  .event = event,
  .timeout = timeout,
  .subscribe = EVENT_CONNECTION_CHANGED
};

#if defined(HAS_BASIC_FLIGHT_CONTROL) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
static void setFlightControlWifiState(bool coexist)
{
  if (flightControlWifiCoexist == coexist) return;
  flightControlWifiCoexist = coexist;
  if (!coexist) {
    // Tear the coexistence interface down immediately when returning to RF.
    if (wifiStarted) {
      wifiStarted = false;
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      wifiMode = WIFI_OFF;
      changeMode = WIFI_OFF;
    }
  }
  devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
}

void setFlightControlWifiCoexist(bool enabled)
{
  setFlightControlWifiState(enabled);
}

bool isFlightControlWifiCoexist()
{
  return flightControlWifiCoexist;
}
#endif
