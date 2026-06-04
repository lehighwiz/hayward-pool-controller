// AquaLogic Bridge — ESP32-S3-POE-ETH-8DI-8DO (Waveshare)
// Hayward AquaLogic/ProLogic RS-485 bridge with:
//   - W5500 Ethernet (PoE)
//   - TCP network serial monitor (port 23)
//   - HTTP OTA firmware updates (port 8080)
//   - RS-485 AquaLogic protocol parser
//   - MQTT with Home Assistant auto-discovery (configurable)
//   - Web panel emulating the physical AquaLogic display + buttons
//   - Admin settings page with NVS persistence
//
// Hardware: Waveshare ESP32-S3-POE-ETH-8DI-8DO
// Partition: app3M_fat9M_16MB (dual OTA)

#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <Update.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <driver/uart.h>

#define FW_VERSION "0.6.0"

// ─── Pin Definitions (Waveshare ESP32-S3-POE-ETH-8DI-8DO) ───
#define ETH_CS    16
#define ETH_RST   39
#define ETH_INT   12
#define ETH_MOSI  13
#define ETH_MISO  14
#define ETH_SCLK  15

#define RS485_TX  17
#define RS485_RX  18
#define RS485_RTS 21

#define RGB_LED   38
#define BUZZER    46

// ─── AquaLogic Protocol Constants ───
#define AQ_DLE  0x10
#define AQ_STX  0x02
#define AQ_ETX  0x03

#define AQ_MAX_FRAME 128

#define AQ_FRAME_KEEP_ALIVE         0x0101
#define AQ_FRAME_LEDS               0x0102
#define AQ_FRAME_DISPLAY_UPDATE     0x0103
#define AQ_FRAME_LONG_DISPLAY       0x040A
#define AQ_FRAME_PUMP_SPEED_REQ     0x0C01
#define AQ_FRAME_PUMP_STATUS        0x000C
#define AQ_FRAME_LOCAL_KEY_EVENT    0x0002
#define AQ_FRAME_REMOTE_KEY_EVENT   0x0003
#define AQ_FRAME_WIRELESS_KEY_EVENT 0x0083

// ─── AquaLogic State Bits (match LED positions) ───
#define AQ_STATE_HEATER_1        (1UL << 0)
#define AQ_STATE_VALVE_3         (1UL << 1)
#define AQ_STATE_CHECK_SYSTEM    (1UL << 2)
#define AQ_STATE_POOL            (1UL << 3)
#define AQ_STATE_SPA             (1UL << 4)
#define AQ_STATE_FILTER          (1UL << 5)
#define AQ_STATE_LIGHTS          (1UL << 6)
#define AQ_STATE_AUX_1           (1UL << 7)
#define AQ_STATE_AUX_2           (1UL << 8)
#define AQ_STATE_SERVICE         (1UL << 9)
#define AQ_STATE_AUX_3           (1UL << 10)
#define AQ_STATE_AUX_4           (1UL << 11)
#define AQ_STATE_AUX_5           (1UL << 12)
#define AQ_STATE_AUX_6           (1UL << 13)
#define AQ_STATE_VALVE_4         (1UL << 14)
#define AQ_STATE_SPILLOVER       (1UL << 15)
#define AQ_STATE_SYSTEM_OFF      (1UL << 16)
#define AQ_STATE_AUX_7           (1UL << 17)
#define AQ_STATE_AUX_8           (1UL << 18)
#define AQ_STATE_AUX_9           (1UL << 19)
#define AQ_STATE_AUX_10          (1UL << 20)
#define AQ_STATE_AUX_11          (1UL << 21)
#define AQ_STATE_AUX_12          (1UL << 22)
#define AQ_STATE_AUX_13          (1UL << 23)
#define AQ_STATE_AUX_14          (1UL << 24)
#define AQ_STATE_SUPER_CHLOR     (1UL << 25)

// Key codes for sending commands
#define AQ_KEY_RIGHT     0x0001
#define AQ_KEY_MENU      0x0002
#define AQ_KEY_LEFT      0x0004
#define AQ_KEY_SERVICE   0x0008
#define AQ_KEY_MINUS     0x0010
#define AQ_KEY_PLUS      0x0020
#define AQ_KEY_POOL_SPA  0x0040
#define AQ_KEY_FILTER    0x0080
#define AQ_KEY_LIGHTS    0x0100
#define AQ_KEY_AUX_1     0x0200
#define AQ_KEY_AUX_2     0x0400
#define AQ_KEY_AUX_3     0x0800
#define AQ_KEY_AUX_4     0x1000
#define AQ_KEY_AUX_5     0x2000
#define AQ_KEY_AUX_6     0x4000
#define AQ_KEY_AUX_7     0x8000
// Wireless-only keys (>16 bit)
#define AQ_KEY_VALVE_3   0x00010000UL
#define AQ_KEY_VALVE_4   0x00020000UL
#define AQ_KEY_HEATER_1  0x00040000UL
#define AQ_KEY_AUX_8     0x00080000UL
#define AQ_KEY_AUX_9     0x00100000UL
#define AQ_KEY_AUX_10    0x00200000UL
#define AQ_KEY_AUX_11    0x00400000UL
#define AQ_KEY_AUX_12    0x00800000UL
#define AQ_KEY_AUX_13    0x01000000UL
#define AQ_KEY_AUX_14    0x02000000UL

// ─── Configurable Settings (persisted in NVS flash) ───
Preferences prefs;

struct Settings {
  bool     dhcpEnabled;
  char     staticIp[16];
  char     gateway[16];
  char     subnet[16];

  bool     mqttEnabled;
  char     mqttBroker[40];
  uint16_t mqttPort;
  char     mqttUser[32];
  char     mqttPass[64];
  char     mqttBase[32];

  char     auxNames[7][20];
} cfg;

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x01 };

// ─── AquaLogic Runtime State ───
uint32_t aqStates = 0;
uint32_t aqFlashingStates = 0;
uint32_t aqPrevStates = 0xFFFFFFFF;
char     aqDisplayText[64] = {0};
int      aqPoolTemp = -1;
int      aqSpaTemp = -1;
int      aqAirTemp = -1;
int      aqPoolChlor = -1;
int      aqSpaChlor = -1;
float    aqSaltLevel = -1;
int      aqPumpSpeed = -1;
int      aqPumpPower = -1;
char     aqCheckMsg[64] = {0};

int      prevPoolTemp = -999;
int      prevSpaTemp = -999;
int      prevAirTemp = -999;
int      prevPoolChlor = -999;
int      prevSpaChlor = -999;
float    prevSaltLevel = -999;
int      prevPumpSpeed = -999;
int      prevPumpPower = -999;
char     prevDisplayText[64] = {0};

// Frame assembly
enum RxState { RX_WAIT_DLE, RX_WAIT_STX, RX_DATA };
RxState  rxState = RX_WAIT_DLE;
uint8_t  rxBuf[AQ_MAX_FRAME];
int      rxLen = 0;
bool     rxEscaped = false;

volatile uint32_t pendingKey = 0;
volatile bool     keyPending = false;

unsigned long aqFrameCount = 0;
unsigned long aqKeepAliveCount = 0;
unsigned long aqCrcErrors = 0;
unsigned long aqLastFrameTime = 0;

// ─── Servers ───
EthernetServer otaServer(8080);
EthernetServer telnetServer(23);
EthernetClient mqttEthClient;
PubSubClient mqtt(mqttEthClient);

// ─── Network Logger ───
#define MAX_LOG_CLIENTS 2
EthernetClient logClients[MAX_LOG_CLIENTS];

#define LOG_RING_SIZE 50
#define LOG_LINE_MAX  200
char logRing[LOG_RING_SIZE][LOG_LINE_MAX];
int logRingHead = 0;
int logRingCount = 0;

void netlog(const char* fmt, ...) {
  char buf[LOG_LINE_MAX];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  Serial.print(buf);

  strncpy(logRing[logRingHead], buf, LOG_LINE_MAX - 1);
  logRing[logRingHead][LOG_LINE_MAX - 1] = '\0';
  logRingHead = (logRingHead + 1) % LOG_RING_SIZE;
  if (logRingCount < LOG_RING_SIZE) logRingCount++;

  for (int i = 0; i < MAX_LOG_CLIENTS; i++) {
    if (logClients[i] && logClients[i].connected()) {
      logClients[i].print(buf);
    }
  }
}

void netlogln(const char* fmt, ...) {
  char buf[LOG_LINE_MAX];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  int len = strlen(buf);
  if (len < LOG_LINE_MAX - 2) {
    buf[len] = '\n';
    buf[len + 1] = '\0';
  }

  netlog("%s", buf);
}

// ══════════════════════════════════════════════════
// Settings — NVS Load / Save
// ══════════════════════════════════════════════════

void loadSettings() {
  prefs.begin("aqbridge", true);

  cfg.dhcpEnabled = prefs.getBool("dhcp", true);
  strlcpy(cfg.staticIp, prefs.getString("static_ip", "192.168.1.193").c_str(), sizeof(cfg.staticIp));
  strlcpy(cfg.gateway,  prefs.getString("gateway",   "192.168.1.1").c_str(),   sizeof(cfg.gateway));
  strlcpy(cfg.subnet,   prefs.getString("subnet",    "255.255.255.0").c_str(), sizeof(cfg.subnet));

  cfg.mqttEnabled = prefs.getBool("mqtt_en", false);
  strlcpy(cfg.mqttBroker, prefs.getString("mqtt_ip",   "").c_str(),          sizeof(cfg.mqttBroker));
  cfg.mqttPort =          prefs.getUShort("mqtt_port", 1883);
  strlcpy(cfg.mqttUser,   prefs.getString("mqtt_user", "").c_str(),          sizeof(cfg.mqttUser));
  strlcpy(cfg.mqttPass,   prefs.getString("mqtt_pass", "").c_str(),          sizeof(cfg.mqttPass));
  strlcpy(cfg.mqttBase,   prefs.getString("mqtt_base", "aqualogic").c_str(), sizeof(cfg.mqttBase));

  for (int i = 0; i < 7; i++) {
    char key[12], def[8];
    snprintf(key, sizeof(key), "aux%d_name", i + 1);
    snprintf(def, sizeof(def), "Aux %d", i + 1);
    strlcpy(cfg.auxNames[i], prefs.getString(key, def).c_str(), sizeof(cfg.auxNames[i]));
  }

  prefs.end();
}

void saveSettings() {
  prefs.begin("aqbridge", false);

  prefs.putBool("dhcp",      cfg.dhcpEnabled);
  prefs.putString("static_ip", cfg.staticIp);
  prefs.putString("gateway",   cfg.gateway);
  prefs.putString("subnet",    cfg.subnet);

  prefs.putBool("mqtt_en",    cfg.mqttEnabled);
  prefs.putString("mqtt_ip",   cfg.mqttBroker);
  prefs.putUShort("mqtt_port", cfg.mqttPort);
  prefs.putString("mqtt_user", cfg.mqttUser);
  prefs.putString("mqtt_pass", cfg.mqttPass);
  prefs.putString("mqtt_base", cfg.mqttBase);

  for (int i = 0; i < 7; i++) {
    char key[12];
    snprintf(key, sizeof(key), "aux%d_name", i + 1);
    prefs.putString(key, cfg.auxNames[i]);
  }

  prefs.end();
}

// ─── Simple JSON helpers for flat settings objects ───

bool jsonStr(const String& j, const char* key, char* out, int maxLen) {
  String needle = String("\"") + key + "\":\"";
  int s = j.indexOf(needle);
  if (s < 0) return false;
  s += needle.length();
  int e = j.indexOf('"', s);
  if (e < 0) return false;
  strlcpy(out, j.substring(s, e).c_str(), maxLen);
  return true;
}

bool jsonBool(const String& j, const char* key, bool& out) {
  String needle = String("\"") + key + String("\":");
  int s = j.indexOf(needle);
  if (s < 0) return false;
  s += needle.length();
  while (s < (int)j.length() && j[s] == ' ') s++;
  out = j.substring(s).startsWith("true");
  return true;
}

bool jsonInt(const String& j, const char* key, int& out) {
  String needle = String("\"") + key + String("\":");
  int s = j.indexOf(needle);
  if (s < 0) return false;
  s += needle.length();
  while (s < (int)j.length() && j[s] == ' ') s++;
  out = j.substring(s).toInt();
  return true;
}

void jsonEscape(const char* src, char* dst, int maxLen) {
  int j = 0;
  for (int i = 0; src[i] && j < maxLen - 2; i++) {
    if (src[i] == '"' || src[i] == '\\') dst[j++] = '\\';
    dst[j++] = src[i];
  }
  dst[j] = '\0';
}

// ══════════════════════════════════════════════════
// MQTT — Entity Definitions & Home Assistant Discovery
// ══════════════════════════════════════════════════

const char* getEntityName(const char* id, const char* defaultName) {
  if (strncmp(id, "aux_", 4) == 0) {
    int n = atoi(id + 4);
    if (n >= 1 && n <= 7) return cfg.auxNames[n - 1];
  }
  return defaultName;
}

struct MqttSwitch {
  const char* id;
  const char* name;
  uint32_t    stateBit;
  uint32_t    keyCode;
  const char* icon;
};

const MqttSwitch mqttSwitches[] = {
  {"filter",    "Filter",     AQ_STATE_FILTER,   AQ_KEY_FILTER,   "mdi:pump"},
  {"lights",    "Lights",     AQ_STATE_LIGHTS,   AQ_KEY_LIGHTS,   "mdi:lightbulb"},
  {"spa_mode",  "Spa Mode",   AQ_STATE_SPA,      AQ_KEY_POOL_SPA, "mdi:hot-tub"},
  {"aux_1",     "Aux 1",      AQ_STATE_AUX_1,    AQ_KEY_AUX_1,    "mdi:toggle-switch"},
  {"aux_2",     "Aux 2",      AQ_STATE_AUX_2,    AQ_KEY_AUX_2,    "mdi:toggle-switch"},
  {"aux_3",     "Aux 3",      AQ_STATE_AUX_3,    AQ_KEY_AUX_3,    "mdi:toggle-switch"},
  {"aux_4",     "Aux 4",      AQ_STATE_AUX_4,    AQ_KEY_AUX_4,    "mdi:toggle-switch"},
  {"aux_5",     "Aux 5",      AQ_STATE_AUX_5,    AQ_KEY_AUX_5,    "mdi:toggle-switch"},
  {"aux_6",     "Aux 6",      AQ_STATE_AUX_6,    AQ_KEY_AUX_6,    "mdi:toggle-switch"},
  {"aux_7",     "Aux 7",      AQ_STATE_AUX_7,    AQ_KEY_AUX_7,    "mdi:toggle-switch"},
  {"super_chlorinate", "Super Chlorinate", AQ_STATE_SUPER_CHLOR, 0, "mdi:flask"},
};
#define NUM_SWITCHES (sizeof(mqttSwitches) / sizeof(mqttSwitches[0]))

struct MqttBinarySensor {
  const char* id;
  const char* name;
  uint32_t    stateBit;
  const char* deviceClass;
  const char* icon;
};

const MqttBinarySensor mqttBinarySensors[] = {
  {"heater",       "Heater",       AQ_STATE_HEATER_1,     "heat",    "mdi:fire"},
  {"check_system", "Check System", AQ_STATE_CHECK_SYSTEM, "problem", "mdi:alert-circle"},
  {"system_off",   "System Off",   AQ_STATE_SYSTEM_OFF,   NULL,      "mdi:power-off"},
  {"valve_3",      "Valve 3",      AQ_STATE_VALVE_3,      NULL,      "mdi:valve"},
  {"valve_4",      "Valve 4",      AQ_STATE_VALVE_4,      NULL,      "mdi:valve"},
  {"spillover",    "Spillover",    AQ_STATE_SPILLOVER,    NULL,      "mdi:waves"},
};
#define NUM_BINARY_SENSORS (sizeof(mqttBinarySensors) / sizeof(mqttBinarySensors[0]))

struct MqttSensor {
  const char* id;
  const char* name;
  const char* unit;
  const char* deviceClass;
  const char* icon;
};

const MqttSensor mqttSensors[] = {
  {"pool_temp",      "Pool Temperature",    "\xC2\xB0""F", "temperature",  "mdi:thermometer"},
  {"spa_temp",       "Spa Temperature",     "\xC2\xB0""F", "temperature",  "mdi:thermometer"},
  {"air_temp",       "Air Temperature",     "\xC2\xB0""F", "temperature",  "mdi:thermometer"},
  {"salt_level",     "Salt Level",          "PPM",          NULL,           "mdi:shaker-outline"},
  {"pool_chlorinator","Pool Chlorinator",   "%",            NULL,           "mdi:flask-outline"},
  {"spa_chlorinator", "Spa Chlorinator",    "%",            NULL,           "mdi:flask-outline"},
  {"pump_speed",     "Pump Speed",          "%",            NULL,           "mdi:speedometer"},
  {"pump_power",     "Pump Power",          "W",            "power",        "mdi:flash"},
  {"display",        "Display",             NULL,           NULL,           "mdi:monitor"},
  {"check_system_msg","Check System Message",NULL,          NULL,           "mdi:alert"},
};
#define NUM_SENSORS (sizeof(mqttSensors) / sizeof(mqttSensors[0]))

void mqttWriteDeviceBlock(char* buf, int bufSize, int offset) {
  snprintf(buf + offset, bufSize - offset,
    ",\"dev\":{\"ids\":[\"aqualogic_bridge\"],"
    "\"name\":\"AquaLogic Pool\","
    "\"mf\":\"Hayward\","
    "\"mdl\":\"AquaLogic/ProLogic\","
    "\"sw\":\"%s\","
    "\"via_device\":\"aqualogic_bridge\"}"
    "}", FW_VERSION);
}

void mqttPublishDiscovery() {
  char topic[128];
  char payload[512];

  netlogln("[mqtt] Publishing HA discovery configs...");

  for (int i = 0; i < (int)NUM_SWITCHES; i++) {
    const MqttSwitch &s = mqttSwitches[i];
    const char* displayName = getEntityName(s.id, s.name);
    snprintf(topic, sizeof(topic),
             "homeassistant/switch/%s/%s/config", cfg.mqttBase, s.id);
    int n = snprintf(payload, sizeof(payload),
      "{\"name\":\"%s\","
      "\"uniq_id\":\"aqualogic_%s\","
      "\"obj_id\":\"aqualogic_%s\","
      "\"stat_t\":\"%s/%s/state\","
      "\"cmd_t\":\"%s/%s/set\","
      "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
      "\"icon\":\"%s\","
      "\"avty_t\":\"%s/status\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\"",
      displayName, s.id, s.id,
      cfg.mqttBase, s.id,
      cfg.mqttBase, s.id,
      s.icon,
      cfg.mqttBase);
    mqttWriteDeviceBlock(payload, sizeof(payload), n);
    mqtt.publish(topic, payload, true);
  }

  for (int i = 0; i < (int)NUM_BINARY_SENSORS; i++) {
    const MqttBinarySensor &b = mqttBinarySensors[i];
    snprintf(topic, sizeof(topic),
             "homeassistant/binary_sensor/%s/%s/config", cfg.mqttBase, b.id);
    int n = snprintf(payload, sizeof(payload),
      "{\"name\":\"%s\","
      "\"uniq_id\":\"aqualogic_%s\","
      "\"obj_id\":\"aqualogic_%s\","
      "\"stat_t\":\"%s/%s/state\","
      "\"pl_on\":\"ON\",\"pl_off\":\"OFF\","
      "%s%s%s"
      "\"icon\":\"%s\","
      "\"avty_t\":\"%s/status\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\"",
      b.name, b.id, b.id,
      cfg.mqttBase, b.id,
      b.deviceClass ? "\"dev_cla\":\"" : "",
      b.deviceClass ? b.deviceClass : "",
      b.deviceClass ? "\"," : "",
      b.icon,
      cfg.mqttBase);
    mqttWriteDeviceBlock(payload, sizeof(payload), n);
    mqtt.publish(topic, payload, true);
  }

  for (int i = 0; i < (int)NUM_SENSORS; i++) {
    const MqttSensor &s = mqttSensors[i];
    snprintf(topic, sizeof(topic),
             "homeassistant/sensor/%s/%s/config", cfg.mqttBase, s.id);
    int n = snprintf(payload, sizeof(payload),
      "{\"name\":\"%s\","
      "\"uniq_id\":\"aqualogic_%s\","
      "\"obj_id\":\"aqualogic_%s\","
      "\"stat_t\":\"%s/%s/state\","
      "%s%s%s"
      "%s%s%s"
      "\"icon\":\"%s\","
      "\"avty_t\":\"%s/status\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\"",
      s.name, s.id, s.id,
      cfg.mqttBase, s.id,
      s.unit ? "\"unit_of_meas\":\"" : "",
      s.unit ? s.unit : "",
      s.unit ? "\"," : "",
      s.deviceClass ? "\"dev_cla\":\"" : "",
      s.deviceClass ? s.deviceClass : "",
      s.deviceClass ? "\",\"stat_cla\":\"measurement\"," : "",
      s.icon,
      cfg.mqttBase);
    mqttWriteDeviceBlock(payload, sizeof(payload), n);
    mqtt.publish(topic, payload, true);
  }

  netlogln("[mqtt] Discovery published: %d switches, %d binary_sensors, %d sensors",
           NUM_SWITCHES, NUM_BINARY_SENSORS, NUM_SENSORS);
}

void mqttSubscribeCommands() {
  char topic[64];
  for (int i = 0; i < (int)NUM_SWITCHES; i++) {
    snprintf(topic, sizeof(topic), "%s/%s/set", cfg.mqttBase, mqttSwitches[i].id);
    mqtt.subscribe(topic);
  }
  netlogln("[mqtt] Subscribed to %d command topics", NUM_SWITCHES);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[16];
  int copyLen = min((unsigned int)15, length);
  memcpy(msg, payload, copyLen);
  msg[copyLen] = '\0';

  char prefix[40];
  snprintf(prefix, sizeof(prefix), "%s/", cfg.mqttBase);
  if (strncmp(topic, prefix, strlen(prefix)) != 0) return;
  const char* idStart = topic + strlen(prefix);
  char entityId[32];
  const char* slash = strchr(idStart, '/');
  if (!slash) return;
  int idLen = min((int)(slash - idStart), 31);
  memcpy(entityId, idStart, idLen);
  entityId[idLen] = '\0';

  netlogln("[mqtt] Command: %s -> %s", entityId, msg);

  for (int i = 0; i < (int)NUM_SWITCHES; i++) {
    if (strcmp(entityId, mqttSwitches[i].id) == 0) {
      uint32_t key = mqttSwitches[i].keyCode;
      if (key == 0) {
        netlogln("[mqtt] No key mapped for %s (menu-only)", entityId);
        return;
      }

      bool wantOn = (strcmp(msg, "ON") == 0);
      bool isOn = (aqStates & mqttSwitches[i].stateBit) != 0;

      if (wantOn != isOn) {
        pendingKey = key;
        keyPending = true;
        netlogln("[mqtt] Queued key 0x%04X for %s", key, entityId);
      } else {
        netlogln("[mqtt] %s already %s, ignoring", entityId, wantOn ? "ON" : "OFF");
      }
      return;
    }
  }
  netlogln("[mqtt] Unknown entity: %s", entityId);
}

void mqttPublishStates(bool force) {
  if (!mqtt.connected()) return;
  if (!force && aqStates == aqPrevStates) return;

  char topic[64];
  for (int i = 0; i < (int)NUM_SWITCHES; i++) {
    const char* val = (aqStates & mqttSwitches[i].stateBit) ? "ON" : "OFF";
    snprintf(topic, sizeof(topic), "%s/%s/state", cfg.mqttBase, mqttSwitches[i].id);
    mqtt.publish(topic, val, true);
  }

  for (int i = 0; i < (int)NUM_BINARY_SENSORS; i++) {
    const char* val = (aqStates & mqttBinarySensors[i].stateBit) ? "ON" : "OFF";
    snprintf(topic, sizeof(topic), "%s/%s/state", cfg.mqttBase, mqttBinarySensors[i].id);
    mqtt.publish(topic, val, true);
  }

  aqPrevStates = aqStates;
}

void mqttPublishSensor(const char* id, const char* value) {
  if (!mqtt.connected()) return;
  char topic[64];
  snprintf(topic, sizeof(topic), "%s/%s/state", cfg.mqttBase, id);
  mqtt.publish(topic, value, true);
}

void mqttPublishSensorInt(const char* id, int value) {
  char val[16];
  snprintf(val, sizeof(val), "%d", value);
  mqttPublishSensor(id, val);
}

void mqttPublishSensorFloat(const char* id, float value) {
  char val[16];
  snprintf(val, sizeof(val), "%.1f", value);
  mqttPublishSensor(id, val);
}

void mqttPublishSensors() {
  if (!mqtt.connected()) return;

  if (aqPoolTemp != prevPoolTemp && aqPoolTemp > 0) {
    mqttPublishSensorInt("pool_temp", aqPoolTemp);
    prevPoolTemp = aqPoolTemp;
  }
  if (aqSpaTemp != prevSpaTemp && aqSpaTemp > 0) {
    mqttPublishSensorInt("spa_temp", aqSpaTemp);
    prevSpaTemp = aqSpaTemp;
  }
  if (aqAirTemp != prevAirTemp && aqAirTemp > 0) {
    mqttPublishSensorInt("air_temp", aqAirTemp);
    prevAirTemp = aqAirTemp;
  }
  if (aqSaltLevel != prevSaltLevel && aqSaltLevel >= 0) {
    mqttPublishSensorFloat("salt_level", aqSaltLevel);
    prevSaltLevel = aqSaltLevel;
  }
  if (aqPoolChlor != prevPoolChlor && aqPoolChlor >= 0) {
    mqttPublishSensorInt("pool_chlorinator", aqPoolChlor);
    prevPoolChlor = aqPoolChlor;
  }
  if (aqSpaChlor != prevSpaChlor && aqSpaChlor >= 0) {
    mqttPublishSensorInt("spa_chlorinator", aqSpaChlor);
    prevSpaChlor = aqSpaChlor;
  }
  if (aqPumpSpeed != prevPumpSpeed && aqPumpSpeed >= 0) {
    mqttPublishSensorInt("pump_speed", aqPumpSpeed);
    prevPumpSpeed = aqPumpSpeed;
  }
  if (aqPumpPower != prevPumpPower && aqPumpPower >= 0) {
    mqttPublishSensorInt("pump_power", aqPumpPower);
    prevPumpPower = aqPumpPower;
  }
  if (strcmp(aqDisplayText, prevDisplayText) != 0 && aqDisplayText[0]) {
    char trimmed[64];
    strncpy(trimmed, aqDisplayText, sizeof(trimmed) - 1);
    trimmed[sizeof(trimmed) - 1] = '\0';
    char* start = trimmed;
    while (*start == ' ') start++;
    char* end = start + strlen(start) - 1;
    while (end > start && *end == ' ') *end-- = '\0';
    mqttPublishSensor("display", start);
    strncpy(prevDisplayText, aqDisplayText, sizeof(prevDisplayText) - 1);
  }
}

bool mqttConnect() {
  if (!cfg.mqttEnabled) return false;
  if (cfg.mqttBroker[0] == '\0') return false;

  IPAddress brokerIp;
  if (!brokerIp.fromString(cfg.mqttBroker)) {
    netlogln("[mqtt] Invalid broker IP: %s", cfg.mqttBroker);
    return false;
  }

  netlogln("[mqtt] Connecting to %s:%d...", cfg.mqttBroker, cfg.mqttPort);

  mqtt.setServer(brokerIp, cfg.mqttPort);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(512);

  char statusTopic[48];
  snprintf(statusTopic, sizeof(statusTopic), "%s/status", cfg.mqttBase);

  if (mqtt.connect(cfg.mqttBase,
                   cfg.mqttUser[0] ? cfg.mqttUser : NULL,
                   cfg.mqttPass[0] ? cfg.mqttPass : NULL,
                   statusTopic, 1, true, "offline")) {
    netlogln("[mqtt] Connected!");
    mqtt.publish(statusTopic, "online", true);
    mqttPublishDiscovery();
    mqttSubscribeCommands();
    mqttPublishStates(true);
    mqttPublishSensors();
    return true;
  } else {
    netlogln("[mqtt] Connection failed, rc=%d", mqtt.state());
    return false;
  }
}

// ══════════════════════════════════════════════════
// RS-485 Key Sending
// ══════════════════════════════════════════════════

void aqAppendWithStuffing(uint8_t* buf, int &pos, uint8_t byte) {
  buf[pos++] = byte;
  if (byte == AQ_DLE) buf[pos++] = 0x00;
}

void aqSendKey(uint32_t key) {
  uint8_t frame[32];
  int pos = 0;

  frame[pos++] = AQ_DLE;
  frame[pos++] = AQ_STX;

  uint16_t crc = AQ_DLE + AQ_STX;

  uint8_t typeBytes[] = {0x00, 0x83};
  for (int i = 0; i < 2; i++) { crc += typeBytes[i]; aqAppendWithStuffing(frame, pos, typeBytes[i]); }

  uint8_t pad = 0x01;
  crc += pad;
  aqAppendWithStuffing(frame, pos, pad);

  for (int i = 0; i < 4; i++) { uint8_t b = (key >> (i * 8)) & 0xFF; crc += b; aqAppendWithStuffing(frame, pos, b); }
  for (int i = 0; i < 4; i++) { uint8_t b = (key >> (i * 8)) & 0xFF; crc += b; aqAppendWithStuffing(frame, pos, b); }

  uint8_t zero = 0x00;
  crc += zero;
  aqAppendWithStuffing(frame, pos, zero);

  uint8_t crcHi = (crc >> 8) & 0xFF;
  uint8_t crcLo = crc & 0xFF;
  aqAppendWithStuffing(frame, pos, crcHi);
  aqAppendWithStuffing(frame, pos, crcLo);

  frame[pos++] = AQ_DLE;
  frame[pos++] = AQ_ETX;

  unsigned long t0 = micros();

  digitalWrite(RS485_RTS, HIGH);
  Serial1.write(frame, pos);
  Serial1.flush();
  digitalWrite(RS485_RTS, LOW);

  unsigned long elapsed = micros() - t0;

  char hexbuf[96];
  int hpos = 0;
  for (int i = 0; i < pos && hpos < 90; i++) {
    hpos += snprintf(hexbuf + hpos, sizeof(hexbuf) - hpos, "%02X ", frame[i]);
  }
  netlogln("[rs485] TX (%d bytes, %luus): %s", pos, elapsed, hexbuf);
}

// ══════════════════════════════════════════════════
// AquaLogic Frame Processing
// ══════════════════════════════════════════════════

const char* aqFrameTypeName(uint16_t type) {
  switch (type) {
    case AQ_FRAME_KEEP_ALIVE:         return "KEEP_ALIVE";
    case AQ_FRAME_LEDS:               return "LEDS";
    case AQ_FRAME_DISPLAY_UPDATE:     return "DISPLAY";
    case AQ_FRAME_LONG_DISPLAY:       return "LONG_DISPLAY";
    case AQ_FRAME_PUMP_SPEED_REQ:     return "PUMP_SPEED_REQ";
    case AQ_FRAME_PUMP_STATUS:        return "PUMP_STATUS";
    case AQ_FRAME_LOCAL_KEY_EVENT:    return "LOCAL_KEY";
    case AQ_FRAME_REMOTE_KEY_EVENT:   return "REMOTE_KEY";
    case AQ_FRAME_WIRELESS_KEY_EVENT: return "WIRELESS_KEY";
    default:                          return "UNKNOWN";
  }
}

void aqProcessFrame(uint8_t *frame, int len) {
  if (len < 4) return;

  uint16_t frameCrc = ((uint16_t)frame[len - 2] << 8) | frame[len - 1];
  uint16_t calcCrc = AQ_DLE + AQ_STX;
  for (int i = 0; i < len - 2; i++) {
    calcCrc += frame[i];
  }

  if (frameCrc != calcCrc) {
    aqCrcErrors++;
    return;
  }

  aqFrameCount++;
  aqLastFrameTime = millis();

  uint16_t frameType = ((uint16_t)frame[0] << 8) | frame[1];
  uint8_t *data = frame + 2;
  int dataLen = len - 4;

  switch (frameType) {

    case AQ_FRAME_KEEP_ALIVE:
      aqKeepAliveCount++;
      if (keyPending) {
        unsigned long kaTime = micros();
        aqSendKey(pendingKey);
        netlogln("[rs485] Key sent %luus after KA frame end", micros() - kaTime);
        keyPending = false;
      }
      break;

    case AQ_FRAME_LEDS: {
      if (dataLen >= 8) {
        uint32_t on = data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24);
        uint32_t flash = data[4] | (data[5] << 8) | (data[6] << 16) | (data[7] << 24);
        uint32_t combined = on | flash;
        if (combined != aqStates || flash != aqFlashingStates) {
          aqStates = combined;
          aqFlashingStates = flash;
          netlogln("[aq] LEDS on=%08X flash=%08X", on, flash);
          mqttPublishStates(false);
        }
      }
      break;
    }

    case AQ_FRAME_DISPLAY_UPDATE: {
      if (dataLen > 0) {
        char text[64];
        int j = 0;
        for (int i = 0; i < dataLen && j < 62; i++) {
          uint8_t ch = data[i];
          if (ch == 0xDF) {
            text[j++] = '\xC2';
            text[j++] = '\xB0';
          } else if (ch & 0x80) {
            text[j++] = ch & 0x7F;
          } else {
            text[j++] = ch;
          }
        }
        text[j] = '\0';

        if (strcmp(text, aqDisplayText) != 0) {
          strncpy(aqDisplayText, text, sizeof(aqDisplayText) - 1);
          netlogln("[aq] DISPLAY: \"%s\"", aqDisplayText);

          const char* t = text;
          while (*t == ' ') t++;

          if (strncmp(t, "Pool Temp", 9) == 0) {
            aqPoolTemp = atoi(t + 10);
          } else if (strncmp(t, "Spa Temp", 8) == 0) {
            aqSpaTemp = atoi(t + 9);
          } else if (strncmp(t, "Air Temp", 8) == 0) {
            aqAirTemp = atoi(t + 9);
          } else if (strncmp(t, "Pool Chlorinator", 16) == 0) {
            aqPoolChlor = atoi(t + 17);
          } else if (strncmp(t, "Spa Chlorinator", 15) == 0) {
            aqSpaChlor = atoi(t + 16);
          } else if (strncmp(t, "Salt Level", 10) == 0) {
            aqSaltLevel = atof(t + 11);
          } else if (strncmp(t, "Check System", 12) == 0) {
            strncpy(aqCheckMsg, t + 13, sizeof(aqCheckMsg) - 1);
            mqttPublishSensor("check_system_msg", aqCheckMsg);
          }

          mqttPublishSensors();
        }
      }
      break;
    }

    case AQ_FRAME_PUMP_SPEED_REQ: {
      if (dataLen >= 2) {
        int speed = ((uint16_t)data[0] << 8) | data[1];
        if (speed != aqPumpSpeed) {
          aqPumpSpeed = speed;
          netlogln("[aq] PUMP SPEED REQ: %d%%", speed);
          mqttPublishSensors();
        }
      }
      break;
    }

    case AQ_FRAME_PUMP_STATUS: {
      if (dataLen >= 5) {
        int speed = data[2];
        int power = ((data[3] >> 4) * 1000) + ((data[3] & 0x0F) * 100) +
                    ((data[4] >> 4) * 10)   + (data[4] & 0x0F);
        if (power != aqPumpPower) {
          aqPumpPower = power;
          aqPumpSpeed = speed;
          netlogln("[aq] PUMP STATUS: %d%% %dW", speed, power);
          mqttPublishSensors();
        }
      }
      break;
    }

    case AQ_FRAME_LOCAL_KEY_EVENT:
    case AQ_FRAME_REMOTE_KEY_EVENT:
    case AQ_FRAME_WIRELESS_KEY_EVENT: {
      char hexbuf[64];
      int pos = 0;
      for (int i = 0; i < dataLen && pos < 60; i++) {
        pos += snprintf(hexbuf + pos, sizeof(hexbuf) - pos, "%02X ", data[i]);
      }
      netlogln("[aq] %s: %s", aqFrameTypeName(frameType), hexbuf);
      break;
    }

    default:
      break;
  }
}

void aqReadBus() {
  while (Serial1.available()) {
    uint8_t byte = Serial1.read();

    switch (rxState) {
      case RX_WAIT_DLE:
        if (byte == AQ_DLE) rxState = RX_WAIT_STX;
        break;

      case RX_WAIT_STX:
        if (byte == AQ_STX) {
          rxState = RX_DATA;
          rxLen = 0;
          rxEscaped = false;
        } else {
          rxState = RX_WAIT_DLE;
        }
        break;

      case RX_DATA:
        if (rxEscaped) {
          if (byte == AQ_ETX) {
            aqProcessFrame(rxBuf, rxLen);
            rxState = RX_WAIT_DLE;
          } else if (byte == 0x00) {
            if (rxLen < AQ_MAX_FRAME) rxBuf[rxLen++] = AQ_DLE;
            rxEscaped = false;
          } else {
            rxState = RX_WAIT_DLE;
          }
        } else if (byte == AQ_DLE) {
          rxEscaped = true;
        } else {
          if (rxLen < AQ_MAX_FRAME) {
            rxBuf[rxLen++] = byte;
          } else {
            rxState = RX_WAIT_DLE;
          }
        }
        break;
    }
  }
}

// ══════════════════════════════════════════════════
// Network Log Handling
// ══════════════════════════════════════════════════

void handleTelnetClients() {
  EthernetClient newClient = telnetServer.available();
  if (newClient) {
    int slot = -1;
    for (int i = 0; i < MAX_LOG_CLIENTS; i++) {
      if (!logClients[i] || !logClients[i].connected()) {
        logClients[i] = newClient;
        slot = i;
        break;
      }
    }
    if (slot >= 0) {
      newClient.println("=== AquaLogic Bridge — Network Log ===");
      newClient.println("(Showing recent log history, then live)\n");

      int start = (logRingCount < LOG_RING_SIZE) ? 0 : logRingHead;
      for (int i = 0; i < logRingCount; i++) {
        int idx = (start + i) % LOG_RING_SIZE;
        newClient.print(logRing[idx]);
      }
      newClient.println("\n--- live ---");
      netlogln("[log] Client %d connected from %s",
               slot, newClient.remoteIP().toString().c_str());
    } else {
      newClient.println("Too many log clients. Try again later.");
      newClient.stop();
    }
  }

  for (int i = 0; i < MAX_LOG_CLIENTS; i++) {
    if (logClients[i] && !logClients[i].connected()) {
      logClients[i].stop();
    }
  }
}

// ══════════════════════════════════════════════════
// Web Panel — Key Lookup
// ══════════════════════════════════════════════════

struct KeyMap { const char* name; uint32_t code; };

const KeyMap webKeyMap[] = {
  {"menu",     AQ_KEY_MENU},
  {"left",     AQ_KEY_LEFT},
  {"right",    AQ_KEY_RIGHT},
  {"minus",    AQ_KEY_MINUS},
  {"plus",     AQ_KEY_PLUS},
  {"pool_spa", AQ_KEY_POOL_SPA},
  {"filter",   AQ_KEY_FILTER},
  {"lights",   AQ_KEY_LIGHTS},
  {"aux_1",    AQ_KEY_AUX_1},
  {"aux_2",    AQ_KEY_AUX_2},
  {"aux_3",    AQ_KEY_AUX_3},
  {"aux_4",    AQ_KEY_AUX_4},
  {"aux_5",    AQ_KEY_AUX_5},
  {"aux_6",    AQ_KEY_AUX_6},
  {"aux_7",    AQ_KEY_AUX_7},
  {"service",  AQ_KEY_SERVICE},
  {"heater_1", AQ_KEY_HEATER_1},
};
#define NUM_WEB_KEYS (sizeof(webKeyMap) / sizeof(webKeyMap[0]))

uint32_t lookupKeyCode(const char* name) {
  for (int i = 0; i < (int)NUM_WEB_KEYS; i++) {
    if (strcmp(name, webKeyMap[i].name) == 0) return webKeyMap[i].code;
  }
  return 0;
}

// ══════════════════════════════════════════════════
// Web Admin Page (stored in flash)
// ══════════════════════════════════════════════════

const char ADMIN_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AquaLogic Settings</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,system-ui,sans-serif;background:#1a1a2e;color:#e0e0e0;
  display:flex;justify-content:center;padding:16px;min-height:100vh}
.admin{max-width:500px;width:100%}
h1{text-align:center;font-size:1.1em;color:#7ec8e3;margin-bottom:4px;letter-spacing:1px}
.back{display:block;text-align:center;color:#7ec8e3;font-size:.75em;margin-bottom:12px;
  text-decoration:none}
h2{font-size:.85em;color:#7ec8e3;margin:16px 0 8px;border-bottom:1px solid #333;padding-bottom:4px}
.f{display:flex;align-items:center;margin-bottom:8px;gap:8px}
.f label{min-width:90px;font-size:.8em;color:#aaa}
.f input[type=text],.f input[type=number],.f input[type=password]{
  flex:1;padding:6px 8px;background:#2a2a3e;border:1px solid #444;border-radius:4px;
  color:#e0e0e0;font-size:.85em}
.f input[type=checkbox]{width:18px;height:18px;accent-color:#7ec8e3}
.btns{display:flex;gap:8px;margin-top:16px}
.b{flex:1;padding:10px;border:none;border-radius:6px;font-size:.85em;font-weight:600;
  cursor:pointer;transition:background .15s}
.bs{background:#2d6a4f;color:#fff} .bs:hover{background:#40916c}
.br{background:#7f1d1d;color:#fff} .br:hover{background:#991b1b}
.msg{text-align:center;padding:8px;border-radius:4px;margin-top:8px;font-size:.8em;display:none}
.msg.ok{background:#2d6a4f44;color:#33ff33;display:block}
.msg.err{background:#7f1d1d44;color:#ff4444;display:block}
.ver{text-align:center;font-size:.6em;color:#444;margin-top:12px}
</style></head><body>
<div class="admin">
<h1>AQUALOGIC SETTINGS</h1>
<a class="back" href="/panel">&larr; Back to Panel</a>

<h2>Network</h2>
<div class="f"><label>DHCP</label><input type="checkbox" id="dhcp"></div>
<div class="f"><label>Static IP</label><input type="text" id="static_ip" placeholder="192.168.1.193"></div>
<div class="f"><label>Gateway</label><input type="text" id="gateway" placeholder="192.168.1.1"></div>
<div class="f"><label>Subnet</label><input type="text" id="subnet" placeholder="255.255.255.0"></div>

<h2>MQTT (Home Assistant)</h2>
<div class="f"><label>Enabled</label><input type="checkbox" id="mqtt_enabled"></div>
<div class="f"><label>Broker IP</label><input type="text" id="mqtt_broker" placeholder="192.168.1.x"></div>
<div class="f"><label>Port</label><input type="number" id="mqtt_port" placeholder="1883"></div>
<div class="f"><label>Username</label><input type="text" id="mqtt_user"></div>
<div class="f"><label>Password</label><input type="password" id="mqtt_pass"></div>
<div class="f"><label>Base Topic</label><input type="text" id="mqtt_base" placeholder="aqualogic"></div>

<h2>Device Labels</h2>
<div class="f"><label>Aux 1</label><input type="text" id="aux1_name"></div>
<div class="f"><label>Aux 2</label><input type="text" id="aux2_name"></div>
<div class="f"><label>Aux 3</label><input type="text" id="aux3_name"></div>
<div class="f"><label>Aux 4</label><input type="text" id="aux4_name"></div>
<div class="f"><label>Aux 5</label><input type="text" id="aux5_name"></div>
<div class="f"><label>Aux 6</label><input type="text" id="aux6_name"></div>
<div class="f"><label>Aux 7</label><input type="text" id="aux7_name"></div>

<div class="btns">
  <button class="b bs" onclick="save()">Save Settings</button>
  <button class="b br" onclick="reboot()">Reboot Device</button>
</div>
<div class="msg" id="msg"></div>
<div class="ver" id="ver"></div>
</div>
<script>
const F=['dhcp','static_ip','gateway','subnet','mqtt_enabled','mqtt_broker','mqtt_port',
  'mqtt_user','mqtt_pass','mqtt_base','aux1_name','aux2_name','aux3_name','aux4_name',
  'aux5_name','aux6_name','aux7_name'];
const CK=['dhcp','mqtt_enabled'];

function load(){
  fetch('/api/settings').then(r=>r.json()).then(d=>{
    F.forEach(f=>{const el=document.getElementById(f);if(!el)return;
      if(CK.includes(f))el.checked=d[f];else el.value=d[f]!=null?d[f]:'';});
    document.getElementById('ver').textContent='v'+d.version+' | Uptime: '+d.uptime+'s | Heap: '+d.freeHeap;
  }).catch(()=>{});
}

function showMsg(t,ok){
  const m=document.getElementById('msg');m.textContent=t;
  m.className='msg '+(ok?'ok':'err');setTimeout(()=>m.className='msg',4000);
}

function save(){
  const data={};
  F.forEach(f=>{const el=document.getElementById(f);if(!el)return;
    if(CK.includes(f))data[f]=el.checked;
    else if(el.type==='number')data[f]=parseInt(el.value)||0;
    else data[f]=el.value;});
  fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(data)}).then(r=>r.json()).then(d=>{
    showMsg(d.ok?'Settings saved! Reboot to apply network/MQTT changes.':'Save failed',d.ok);
  }).catch(()=>showMsg('Save failed',false));
}

function reboot(){
  if(!confirm('Reboot the device?'))return;
  fetch('/api/reboot',{method:'POST'}).then(()=>showMsg('Rebooting...',true))
    .catch(()=>showMsg('Rebooting...',true));
}
load();
</script></body></html>)rawhtml";

// ══════════════════════════════════════════════════
// Web Panel Page (stored in flash)
// ══════════════════════════════════════════════════

const char PANEL_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AquaLogic Panel</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,system-ui,sans-serif;background:#1a1a2e;color:#e0e0e0;
  display:flex;justify-content:center;padding:16px;min-height:100vh}
.panel{max-width:480px;width:100%}
h1{text-align:center;font-size:1.1em;color:#7ec8e3;margin-bottom:12px;letter-spacing:1px}
.lcd{background:#0a2a0a;border:3px solid #333;border-radius:8px;padding:14px 12px;
  margin-bottom:16px;font-family:'Courier New',monospace;min-height:60px;position:relative}
.lcd-line{color:#33ff33;font-size:15px;line-height:1.6;white-space:pre;overflow:hidden;
  text-shadow:0 0 8px #33ff3366;text-align:center}
.lcd::before{content:'';position:absolute;inset:0;border-radius:5px;
  background:repeating-linear-gradient(0deg,rgba(0,0,0,.15) 0px,rgba(0,0,0,.15) 1px,transparent 1px,transparent 3px);
  pointer-events:none}
.status-conn{text-align:center;font-size:.7em;margin-bottom:10px;color:#666}
.status-conn .on{color:#33ff33} .status-conn .off{color:#ff4444}
.nav{display:flex;gap:6px;margin-bottom:12px;justify-content:center}
.nav button{flex:1;max-width:72px;padding:10px 0;border:1px solid #444;border-radius:6px;
  background:#2a2a3e;color:#ccc;font-size:13px;font-weight:600;cursor:pointer;
  transition:background .15s}
.nav button:active{background:#7ec8e3;color:#000}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:16px}
.btn{display:flex;align-items:center;gap:8px;padding:10px 12px;border:1px solid #333;
  border-radius:6px;background:#2a2a3e;cursor:pointer;transition:all .15s;user-select:none}
.btn:active{background:#3a3a5e}
.btn .led{width:10px;height:10px;border-radius:50%;border:1px solid #555;flex-shrink:0;
  background:#222;transition:all .3s}
.btn .led.on{background:#33ff33;border-color:#33ff33;box-shadow:0 0 6px #33ff3388}
.btn .led.flash{background:#33ff33;animation:blink 1s infinite}
.btn .lbl{color:#ccc;font-size:13px;font-weight:500}
@keyframes blink{0%,100%{opacity:1}50%{opacity:.2}}
.sensors{background:#1e1e36;border:1px solid #333;border-radius:8px;padding:12px;
  display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px}
.sens{text-align:center}
.sens .val{font-size:1.3em;font-weight:700;color:#7ec8e3}
.sens .lbl{font-size:.65em;color:#888;margin-top:2px}
.ver{text-align:center;font-size:.6em;color:#444;margin-top:10px}
.ver a{color:#666;text-decoration:none}
</style></head><body>
<div class="panel">
<h1>AQUALOGIC POOL CONTROLLER</h1>
<div class="status-conn">RS-485: <span id="connSt" class="off">---</span></div>
<div class="lcd"><div class="lcd-line" id="lcd1">&nbsp;</div><div class="lcd-line" id="lcd2">&nbsp;</div></div>
<div class="nav">
  <button onclick="sk('menu')">Menu</button>
  <button onclick="sk('left')">&#9664;</button>
  <button onclick="sk('right')">&#9654;</button>
  <button onclick="sk('minus')">&#8722;</button>
  <button onclick="sk('plus')">+</button>
</div>
<div class="grid">
  <div class="btn" onclick="sk('filter')"><div class="led" id="l_filter"></div><span class="lbl">Filter</span></div>
  <div class="btn" onclick="sk('lights')"><div class="led" id="l_lights"></div><span class="lbl">Lights</span></div>
  <div class="btn" onclick="sk('pool_spa')"><div class="led" id="l_spa"></div><span class="lbl">Pool / Spa</span></div>
  <div class="btn" onclick="sk('heater_1')"><div class="led" id="l_heater"></div><span class="lbl">Heater</span></div>
  <div class="btn" onclick="sk('aux_1')"><div class="led" id="l_aux1"></div><span class="lbl" id="n_aux1">Aux 1</span></div>
  <div class="btn" onclick="sk('aux_2')"><div class="led" id="l_aux2"></div><span class="lbl" id="n_aux2">Aux 2</span></div>
  <div class="btn" onclick="sk('aux_3')"><div class="led" id="l_aux3"></div><span class="lbl" id="n_aux3">Aux 3</span></div>
  <div class="btn" onclick="sk('aux_4')"><div class="led" id="l_aux4"></div><span class="lbl" id="n_aux4">Aux 4</span></div>
  <div class="btn" onclick="sk('aux_5')"><div class="led" id="l_aux5"></div><span class="lbl" id="n_aux5">Aux 5</span></div>
  <div class="btn" onclick="sk('aux_6')"><div class="led" id="l_aux6"></div><span class="lbl" id="n_aux6">Aux 6</span></div>
  <div class="btn" onclick="sk('aux_7')"><div class="led" id="l_aux7"></div><span class="lbl" id="n_aux7">Aux 7</span></div>
  <div class="btn" onclick="sk('service')"><div class="led" id="l_svc"></div><span class="lbl">Service</span></div>
</div>
<div class="sensors">
  <div class="sens"><div class="val" id="v_pool">--</div><div class="lbl">Pool &deg;F</div></div>
  <div class="sens"><div class="val" id="v_air">--</div><div class="lbl">Air &deg;F</div></div>
  <div class="sens"><div class="val" id="v_spa">--</div><div class="lbl">Spa &deg;F</div></div>
  <div class="sens"><div class="val" id="v_salt">--</div><div class="lbl">Salt PPM</div></div>
  <div class="sens"><div class="val" id="v_pump">--</div><div class="lbl">Pump</div></div>
  <div class="sens"><div class="val" id="v_power">--</div><div class="lbl">Watts</div></div>
</div>
<div class="ver"><a href="/admin">Settings</a> &middot; <span id="verline">AquaLogic Bridge</span></div>
</div>
<script>
const B={filter:5,lights:6,spa:4,heater:0,aux1:7,aux2:8,aux3:10,aux4:11,aux5:12,
  aux6:13,aux7:17,svc:9};
let lastOk=0;
fetch('/api/settings').then(r=>r.json()).then(d=>{
  for(let i=1;i<=7;i++){const el=document.getElementById('n_aux'+i);
    if(el&&d['aux'+i+'_name'])el.textContent=d['aux'+i+'_name'];}
}).catch(()=>{});
function upd(){
  fetch('/api/state').then(r=>r.json()).then(d=>{
    lastOk=Date.now();
    const ds=d.display||'';
    document.getElementById('lcd1').textContent=ds.substring(0,20)||'\u00a0';
    document.getElementById('lcd2').textContent=ds.substring(20)||'\u00a0';
    const s=d.leds>>>0;
    for(const[k,b] of Object.entries(B)){
      const el=document.getElementById('l_'+k);
      if(el){el.className='led'+((s&(1<<b))?(' on'):'');}
    }
    const sv=(v,id)=>{const e=document.getElementById(id);if(e&&v>0)e.textContent=v;};
    sv(d.poolTemp,'v_pool');sv(d.airTemp,'v_air');sv(d.spaTemp,'v_spa');
    if(d.saltLevel>=0)document.getElementById('v_salt').textContent=Math.round(d.saltLevel);
    sv(d.pumpSpeed,'v_pump');sv(d.pumpPower,'v_power');
    document.getElementById('verline').textContent='v'+d.version+' | Up: '+d.uptime+'s | MQTT: '+d.mqtt;
    const cs=document.getElementById('connSt');
    if(d.frames>0){cs.textContent='Connected ('+d.frames+' frames)';cs.className='on';}
    else{cs.textContent='No data';cs.className='off';}
  }).catch(()=>{
    if(Date.now()-lastOk>5000){
      document.getElementById('connSt').textContent='Offline';
      document.getElementById('connSt').className='off';
    }
  });
}
function sk(key){
  fetch('/api/key',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'key='+key}).then(r=>r.json()).then(d=>{
    if(d.ok)setTimeout(upd,300);
  }).catch(()=>{});
}
setInterval(upd,600);
upd();
</script></body></html>)rawhtml";

// ══════════════════════════════════════════════════
// HTTP Server (OTA + API + Panel + Admin)
// ══════════════════════════════════════════════════

void servePROGMEM(EthernetClient &client, const char* progmemData) {
  client.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n"
               "Connection: close\r\nCache-Control: no-cache\r\n\r\n");
  size_t total = strlen_P(progmemData);
  size_t sent = 0;
  char chunk[512];
  while (sent < total) {
    size_t toSend = min((size_t)512, total - sent);
    memcpy_P(chunk, progmemData + sent, toSend);
    client.write(chunk, toSend);
    sent += toSend;
  }
}

void handleHTTP(EthernetClient &client) {
  String req = client.readStringUntil('\r');
  client.readStringUntil('\n');

  size_t contentLength = 0;
  while (client.available()) {
    String header = client.readStringUntil('\r');
    client.readStringUntil('\n');
    if (header.startsWith("Content-Length:")) {
      contentLength = header.substring(15).toInt();
    }
    if (header.length() <= 1) break;
  }

  // ── POST /api/key ──
  if (req.startsWith("POST /api/key")) {
    String body = "";
    unsigned long deadline = millis() + 500;
    while (body.length() < contentLength && millis() < deadline) {
      if (client.available()) body += (char)client.read();
    }
    int eqPos = body.indexOf('=');
    String keyName = (eqPos >= 0) ? body.substring(eqPos + 1) : body;
    keyName.trim();

    uint32_t code = lookupKeyCode(keyName.c_str());
    if (code != 0) {
      pendingKey = code;
      keyPending = true;
      netlogln("[web] Key press: %s (0x%04X)", keyName.c_str(), code);
      client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                   "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n"
                   "{\"ok\":true}");
    } else {
      client.print("HTTP/1.1 400 Bad Request\r\nContent-Type: application/json\r\n"
                   "Connection: close\r\n\r\n{\"ok\":false,\"error\":\"unknown key\"}");
    }
    return;
  }

  // ── POST /api/settings ──
  if (req.startsWith("POST /api/settings")) {
    String body = "";
    unsigned long deadline = millis() + 1000;
    while (body.length() < contentLength && millis() < deadline) {
      if (client.available()) body += (char)client.read();
    }

    jsonBool(body, "dhcp",         cfg.dhcpEnabled);
    jsonStr(body,  "static_ip",    cfg.staticIp,    sizeof(cfg.staticIp));
    jsonStr(body,  "gateway",      cfg.gateway,     sizeof(cfg.gateway));
    jsonStr(body,  "subnet",       cfg.subnet,      sizeof(cfg.subnet));
    jsonBool(body, "mqtt_enabled", cfg.mqttEnabled);
    jsonStr(body,  "mqtt_broker",  cfg.mqttBroker,  sizeof(cfg.mqttBroker));
    int port = 0;
    if (jsonInt(body, "mqtt_port", port) && port > 0) cfg.mqttPort = port;
    jsonStr(body,  "mqtt_user",    cfg.mqttUser,    sizeof(cfg.mqttUser));
    jsonStr(body,  "mqtt_pass",    cfg.mqttPass,    sizeof(cfg.mqttPass));
    jsonStr(body,  "mqtt_base",    cfg.mqttBase,    sizeof(cfg.mqttBase));

    for (int i = 0; i < 7; i++) {
      char key[12];
      snprintf(key, sizeof(key), "aux%d_name", i + 1);
      jsonStr(body, key, cfg.auxNames[i], sizeof(cfg.auxNames[i]));
    }

    saveSettings();
    netlogln("[admin] Settings saved");

    client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                 "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n"
                 "{\"ok\":true}");
    return;
  }

  // ── POST /api/reboot ──
  if (req.startsWith("POST /api/reboot")) {
    netlogln("[admin] Reboot requested");
    if (cfg.mqttEnabled && mqtt.connected()) {
      char statusTopic[48];
      snprintf(statusTopic, sizeof(statusTopic), "%s/status", cfg.mqttBase);
      mqtt.publish(statusTopic, "offline", true);
    }
    client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                 "Connection: close\r\n\r\n{\"ok\":true}");
    client.flush();
    delay(500);
    ESP.restart();
    return;
  }

  // ── GET /api/state ──
  if (req.startsWith("GET /api/state")) {
    char safeDisp[128];
    jsonEscape(aqDisplayText, safeDisp, sizeof(safeDisp));

    client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                 "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n");
    client.printf("{\"version\":\"%s\",\"uptime\":%lu,\"freeHeap\":%u,"
                  "\"mqtt\":\"%s\",\"frames\":%lu,\"leds\":%lu,"
                  "\"display\":\"%s\","
                  "\"poolTemp\":%d,\"spaTemp\":%d,\"airTemp\":%d,"
                  "\"saltLevel\":%.0f,\"pumpSpeed\":%d,\"pumpPower\":%d}",
                  FW_VERSION, millis() / 1000, ESP.getFreeHeap(),
                  (cfg.mqttEnabled && mqtt.connected()) ? "connected" :
                  (cfg.mqttEnabled ? "disconnected" : "disabled"),
                  aqFrameCount, (unsigned long)aqStates,
                  safeDisp,
                  aqPoolTemp, aqSpaTemp, aqAirTemp,
                  aqSaltLevel, aqPumpSpeed, aqPumpPower);
    return;
  }

  // ── GET /api/settings ──
  if (req.startsWith("GET /api/settings")) {
    char eBroker[80], eUser[64], ePass[128], eBase[64];
    char eAux[7][40];
    jsonEscape(cfg.mqttBroker, eBroker, sizeof(eBroker));
    jsonEscape(cfg.mqttUser,   eUser,   sizeof(eUser));
    jsonEscape(cfg.mqttPass,   ePass,   sizeof(ePass));
    jsonEscape(cfg.mqttBase,   eBase,   sizeof(eBase));
    for (int i = 0; i < 7; i++) jsonEscape(cfg.auxNames[i], eAux[i], sizeof(eAux[i]));

    client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
                 "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n");
    client.printf("{\"version\":\"%s\",\"uptime\":%lu,\"freeHeap\":%u,"
                  "\"dhcp\":%s,\"static_ip\":\"%s\",\"gateway\":\"%s\",\"subnet\":\"%s\","
                  "\"mqtt_enabled\":%s,\"mqtt_broker\":\"%s\",\"mqtt_port\":%d,"
                  "\"mqtt_user\":\"%s\",\"mqtt_pass\":\"%s\",\"mqtt_base\":\"%s\","
                  "\"aux1_name\":\"%s\",\"aux2_name\":\"%s\",\"aux3_name\":\"%s\","
                  "\"aux4_name\":\"%s\",\"aux5_name\":\"%s\",\"aux6_name\":\"%s\","
                  "\"aux7_name\":\"%s\"}",
                  FW_VERSION, millis() / 1000, ESP.getFreeHeap(),
                  cfg.dhcpEnabled ? "true" : "false",
                  cfg.staticIp, cfg.gateway, cfg.subnet,
                  cfg.mqttEnabled ? "true" : "false",
                  eBroker, cfg.mqttPort, eUser, ePass, eBase,
                  eAux[0], eAux[1], eAux[2], eAux[3], eAux[4], eAux[5], eAux[6]);
    return;
  }

  // ── GET /panel or GET / ──
  if (req.startsWith("GET /panel") || req.startsWith("GET / HTTP")) {
    servePROGMEM(client, PANEL_HTML);
    return;
  }

  // ── GET /admin ──
  if (req.startsWith("GET /admin")) {
    servePROGMEM(client, ADMIN_HTML);
    return;
  }

  // ── POST /update (OTA) ──
  if (req.startsWith("POST /update")) {
    if (contentLength == 0) {
      client.println("HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\nNo Content-Length");
      return;
    }

    netlogln("[ota] Receiving %u bytes...", contentLength);

    if (!Update.begin(contentLength)) {
      client.println("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nUpdate.begin() failed");
      Update.printError(Serial);
      return;
    }

    uint8_t buf[1024];
    size_t written = 0;
    unsigned long lastProgress = 0;
    while (written < contentLength) {
      int avail = client.available();
      if (avail > 0) {
        int toRead = min((size_t)avail, sizeof(buf));
        int bytesRead = client.read(buf, toRead);
        if (bytesRead > 0) {
          Update.write(buf, bytesRead);
          written += bytesRead;
          if (millis() - lastProgress > 1000) {
            netlogln("[ota] %u / %u (%u%%)", written, contentLength,
                     (unsigned int)(written * 100UL / contentLength));
            lastProgress = millis();
          }
        }
      }
    }

    if (Update.end(true)) {
      netlogln("[ota] Success! Rebooting...");
      if (cfg.mqttEnabled && mqtt.connected()) {
        char statusTopic[48];
        snprintf(statusTopic, sizeof(statusTopic), "%s/status", cfg.mqttBase);
        mqtt.publish(statusTopic, "offline", true);
      }
      client.println("HTTP/1.1 200 OK\r\nConnection: close\r\n\r\nOK — rebooting...");
      client.flush();
      delay(500);
      ESP.restart();
    } else {
      client.println("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nUpdate failed");
      Update.printError(Serial);
    }

  } else if (req.startsWith("GET /status")) {
    client.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n");
    client.printf("{\"version\":\"%s\",\"ip\":\"%s\",\"uptime\":%lu,\"freeHeap\":%u,"
                  "\"link\":\"%s\",\"mqtt\":\"%s\","
                  "\"frames\":%lu,\"keepAlives\":%lu,\"crcErrors\":%lu,"
                  "\"poolTemp\":%d,\"spaTemp\":%d,\"airTemp\":%d,"
                  "\"saltLevel\":%.0f,\"pumpSpeed\":%d,\"pumpPower\":%d}",
                  FW_VERSION,
                  Ethernet.localIP().toString().c_str(),
                  millis() / 1000,
                  ESP.getFreeHeap(),
                  Ethernet.linkStatus() == LinkON ? "UP" : "DOWN",
                  (cfg.mqttEnabled && mqtt.connected()) ? "connected" :
                  (cfg.mqttEnabled ? "disconnected" : "disabled"),
                  aqFrameCount, aqKeepAliveCount, aqCrcErrors,
                  aqPoolTemp, aqSpaTemp, aqAirTemp,
                  aqSaltLevel, aqPumpSpeed, aqPumpPower);

  } else {
    client.print("HTTP/1.1 302 Found\r\nLocation: /panel\r\nConnection: close\r\n\r\n");
  }
}

// ══════════════════════════════════════════════════
// Ethernet Init
// ══════════════════════════════════════════════════

bool initEthernet() {
  pinMode(ETH_RST, OUTPUT);
  digitalWrite(ETH_RST, LOW);
  delay(250);
  digitalWrite(ETH_RST, HIGH);
  delay(500);

  SPI.begin(ETH_SCLK, ETH_MISO, ETH_MOSI, ETH_CS);
  Ethernet.init(ETH_CS);

  Serial.println("Starting Ethernet...");

  if (cfg.dhcpEnabled) {
    if (Ethernet.begin(mac, 10000)) {
      Serial.print("DHCP OK -> ");
      Serial.println(Ethernet.localIP());
      return true;
    }
    Serial.println("DHCP failed, falling back to static IP...");
  }

  IPAddress ip, gw, sn;
  ip.fromString(cfg.staticIp);
  gw.fromString(cfg.gateway);
  sn.fromString(cfg.subnet);
  Ethernet.begin(mac, ip, gw, gw, sn);

  if (Ethernet.localIP() != IPAddress(0, 0, 0, 0)) {
    Serial.print("Static IP -> ");
    Serial.println(Ethernet.localIP());
    return true;
  }

  Serial.println("Ethernet initialization failed!");
  return false;
}

// ══════════════════════════════════════════════════
// Setup
// ══════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.printf("\n=== AquaLogic Bridge v%s ===\n", FW_VERSION);

  pinMode(RGB_LED, OUTPUT);

  loadSettings();
  netlogln("[cfg] DHCP:%s IP:%s MQTT:%s Broker:%s",
           cfg.dhcpEnabled ? "on" : "off", cfg.staticIp,
           cfg.mqttEnabled ? "on" : "off", cfg.mqttBroker);

  if (!initEthernet()) {
    while (true) {
      digitalWrite(RGB_LED, HIGH); delay(100);
      digitalWrite(RGB_LED, LOW);  delay(100);
    }
  }

  Serial.print("Link: ");
  Serial.println(Ethernet.linkStatus() == LinkON ? "UP" : "DOWN");

  otaServer.begin();
  telnetServer.begin();

  netlogln("=== AquaLogic Bridge v%s ===", FW_VERSION);
  netlogln("[net] IP: %s", Ethernet.localIP().toString().c_str());
  netlogln("[net] Link: %s", Ethernet.linkStatus() == LinkON ? "UP" : "DOWN");
  netlogln("[net] HTTP: port 8080 | Log: port 23");
  netlogln("[net] Free heap: %u bytes", ESP.getFreeHeap());

  Serial1.begin(19200, SERIAL_8N2, RS485_RX, RS485_TX);
  pinMode(RS485_RTS, OUTPUT);
  digitalWrite(RS485_RTS, LOW);
  netlogln("[rs485] UART1: 19200 8N2 manual-RTS (RX=%d TX=%d RTS=%d)", RS485_RX, RS485_TX, RS485_RTS);

  if (cfg.mqttEnabled) {
    mqttConnect();
  } else {
    netlogln("[mqtt] Disabled (configure in /admin)");
  }
}

// ══════════════════════════════════════════════════
// Main Loop
// ══════════════════════════════════════════════════

void loop() {
  aqReadBus();

  handleTelnetClients();

  EthernetClient httpClient = otaServer.available();
  if (httpClient) {
    handleHTTP(httpClient);
    httpClient.stop();
  }

  if (cfg.mqttEnabled) {
    if (!mqtt.connected()) {
      static unsigned long lastMqttAttempt = 0;
      if (millis() - lastMqttAttempt > 10000) {
        mqttConnect();
        lastMqttAttempt = millis();
      }
    } else {
      mqtt.loop();
    }
  }

  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 30000) {
    netlogln("[status] Heap:%u Up:%lus Frames:%lu KA:%lu CRC_err:%lu MQTT:%s",
             ESP.getFreeHeap(), millis() / 1000,
             aqFrameCount, aqKeepAliveCount, aqCrcErrors,
             cfg.mqttEnabled ? (mqtt.connected() ? "ok" : "DISCONNECTED") : "disabled");
    if (aqDisplayText[0])
      netlogln("[status] Display: \"%s\"", aqDisplayText);
    if (aqPoolTemp > 0 || aqAirTemp > 0)
      netlogln("[status] Pool:%d Spa:%d Air:%d Salt:%.0f",
               aqPoolTemp, aqSpaTemp, aqAirTemp, aqSaltLevel);

    if (cfg.mqttEnabled && mqtt.connected()) {
      mqttPublishStates(true);
      mqttPublishSensors();
    }

    lastStatus = millis();
  }

  static unsigned long lastBlink = 0;
  if (millis() - lastBlink > 2000) {
    digitalWrite(RGB_LED, HIGH);
    delay(50);
    digitalWrite(RGB_LED, LOW);
    lastBlink = millis();
  }
}
