/*
  Rotary Media Knob v2 — ESP32-C3 Super Mini + HW-040 (KY-040) encoder
  Bluetooth LE media controller with 3 device slots + USB config link for the web panel.

  Wiring:
    Encoder CLK -> GPIO3   DT -> GPIO4   SW -> GPIO5   + -> 3V3   GND -> GND
    TP4056 OUT+ -> 5V      OUT- -> GND   (battery on B+/B-)

  Default controls (all remappable from the web panel):
    Turn                    volume up / down
    Click                   play / pause
    Double click            next track
    Triple click            previous track
    Hold + turn             next / previous track
    Hold 1 s, release       switch to next device slot (LED blinks 1/2/3)
    Hold 6 s, release       forget all pairings

  Web panel: open knob-panel.html in Chrome or Edge, plug the knob in by USB, click Connect.
  Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled (ESP32 Arduino core 4.x).
*/

#include <BLE.h>          // ESP32 Arduino core 4.x BLE API
#include <Preferences.h>
#include <esp_mac.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#define FW_VERSION "2.0"
#define PIN_CLK 3
#define PIN_DT 4
#define PIN_SW 5
#define PIN_LED 8  // Super Mini blue LED, active LOW
#define NUM_SLOTS 3

// ---------------- actions ----------------
enum Action : uint8_t { A_NONE, A_VOL_UP, A_VOL_DOWN, A_MUTE, A_PLAY, A_NEXT, A_PREV, A_STOP, A_FFWD, A_REW, A_COUNT };
static const uint16_t ACTION_USAGE[A_COUNT] = { 0, 0x00E9, 0x00EA, 0x00E2, 0x00CD, 0x00B5, 0x00B6, 0x00B7, 0x00B3, 0x00B4 };
static const char *ACTION_NAME[A_COUNT] = { "none", "vol_up", "vol_down", "mute", "play_pause", "next", "prev", "stop", "fast_fwd", "rewind" };

enum Gesture : uint8_t { G_TURN_CW, G_TURN_CCW, G_CLICK1, G_CLICK2, G_CLICK3, G_HOLD_CW, G_HOLD_CCW, G_COUNT };
static const char *GESTURE_KEY[G_COUNT] = { "turn_cw", "turn_ccw", "click1", "click2", "click3", "hold_cw", "hold_ccw" };

struct Config {
  bool reverse = false;
  uint8_t stepsPerDetent = 4;
  uint8_t volRepeat = 1;           // reports per detent
  uint16_t clickGapMs = 350;
  uint16_t longPressMs = 1000;
  uint16_t sleepConnMin = 10;      // 0 = never
  uint16_t sleepIdleMin = 3;       // 0 = never
  uint8_t ledBlink = 1;
  uint8_t map[G_COUNT] = { A_VOL_UP, A_VOL_DOWN, A_PLAY, A_NEXT, A_PREV, A_NEXT, A_PREV };
  char name[21] = "Media Knob";
} cfg;

static const uint8_t reportMap[] = {
  0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x01,
  0x15, 0x00, 0x26, 0xFF, 0x03, 0x19, 0x00, 0x2A, 0xFF, 0x03,
  0x75, 0x10, 0x95, 0x01, 0x81, 0x00, 0xC0
};

Preferences prefs;
uint8_t slot = 0;
BLECharacteristic inputMedia;
bool bleReady = false;
volatile bool connected = false;
volatile bool needAdvertise = false;
uint32_t lastActivity = 0;
uint32_t sentCount = 0;

// ---------------- config storage ----------------
void loadConfig() {
  if (prefs.getBytesLength("cfg") == sizeof(Config)) prefs.getBytes("cfg", &cfg, sizeof(Config));
  if (cfg.stepsPerDetent < 1 || cfg.stepsPerDetent > 4) cfg.stepsPerDetent = 4;
  if (cfg.volRepeat < 1 || cfg.volRepeat > 5) cfg.volRepeat = 1;
  for (int i = 0; i < G_COUNT; i++) if (cfg.map[i] >= A_COUNT) cfg.map[i] = A_NONE;
  cfg.name[20] = 0;
  if (!cfg.name[0]) strcpy(cfg.name, "Media Knob");
}
void saveConfig() { prefs.putBytes("cfg", &cfg, sizeof(Config)); }

// ---------------- LED ----------------
void led(bool on) { digitalWrite(PIN_LED, on ? LOW : HIGH); }
void blink(int times, int onMs = 150, int offMs = 200) {
  for (int i = 0; i < times; i++) { led(true); delay(onMs); led(false); delay(offMs); }
}

// ---------------- messages to the web panel (one JSON object per line) ----------------
bool usbLink() { return (bool)Serial; }
void ev(const char *type, int v = 0) {
  if (!usbLink()) return;
  Serial.printf("{\"ev\":\"%s\",\"v\":%d}\n", type, v);
}

void sendStatus() {
  Serial.printf("{\"st\":1,\"fw\":\"%s\",\"slot\":%d,\"conn\":%s,\"up\":%lu,\"idle\":%lu,\"sent\":%lu,\"heap\":%u}\n",
                FW_VERSION, slot, connected ? "true" : "false", (unsigned long)(millis() / 1000),
                (unsigned long)((millis() - lastActivity) / 1000), (unsigned long)sentCount, (unsigned)ESP.getFreeHeap());
}

void sendConfig() {
  Serial.printf("{\"cfg\":1,\"name\":\"%s\",\"reverse\":%d,\"steps\":%d,\"repeat\":%d,\"gap\":%d,\"long\":%d,"
                "\"sleep_conn\":%d,\"sleep_idle\":%d,\"led\":%d,\"map\":{",
                cfg.name, cfg.reverse, cfg.stepsPerDetent, cfg.volRepeat, cfg.clickGapMs, cfg.longPressMs,
                cfg.sleepConnMin, cfg.sleepIdleMin, cfg.ledBlink);
  for (int i = 0; i < G_COUNT; i++) Serial.printf("%s\"%s\":\"%s\"", i ? "," : "", GESTURE_KEY[i], ACTION_NAME[cfg.map[i]]);
  Serial.print("},\"actions\":[");
  for (int i = 0; i < A_COUNT; i++) Serial.printf("%s\"%s\"", i ? "," : "", ACTION_NAME[i]);
  Serial.println("]}");
}

// ---------------- BLE ----------------
void sendUsage(uint16_t usage) {
  if (!usage || !connected || !bleReady) return;
  uint8_t r[2] = { (uint8_t)(usage & 0xFF), (uint8_t)(usage >> 8) };
  inputMedia.setValue(r, 2);
  inputMedia.notify();
  delay(8);
  uint8_t z[2] = { 0, 0 };
  inputMedia.setValue(z, 2);
  inputMedia.notify();
  sentCount++;
}

void doGesture(Gesture g, int repeat = 1) {
  uint8_t a = cfg.map[g];
  if (usbLink()) Serial.printf("{\"ev\":\"gesture\",\"g\":\"%s\",\"a\":\"%s\",\"n\":%d}\n", GESTURE_KEY[g], ACTION_NAME[a], repeat);
  for (int i = 0; i < repeat; i++) sendUsage(ACTION_USAGE[a]);
}

void setupBLE() {
  String name = String(cfg.name) + " " + String(slot + 1);
  if (!BLE.begin(name)) { Serial.println("{\"ok\":\"ble init failed\"}"); return; }

  // each slot gets its own static random address, so every host sees a separate device
  uint8_t mac[6], addr[6];
  esp_read_mac(mac, ESP_MAC_BT);
  for (int i = 0; i < 6; i++) addr[i] = mac[5 - i];
  addr[0] = (uint8_t)(addr[0] + slot * 17);
  addr[0] |= 0xC0;
  addr[5] |= 0xC0;
  if (BLE.setOwnAddress(BTAddress(addr, BTAddress::Random))) BLE.setOwnAddressType(BTAddress::Random);

  BLESecurity sec = BLE.getSecurity();
  sec.setAuthenticationMode(true, false, true);
  sec.setIOCapability(BLEIOCapability::NoInputNoOutput);

  BLEServer server = BLE.createServer();
  server.onConnect([](BLEServer s, const BLEConnInfo &c) { connected = true; lastActivity = millis(); });
  server.onDisconnect([](BLEServer s, const BLEConnInfo &c, uint8_t reason) { connected = false; needAdvertise = true; });

  BLEHIDDevice hid(server);
  hid.manufacturer("DIY");
  hid.pnp(0x02, 0xE502, 0xA111, 0x0210);
  hid.hidInfo(0x00, 0x01);
  hid.reportMap(reportMap, sizeof(reportMap));
  inputMedia = hid.inputReport(1);
  hid.setBatteryLevel(100);
  server.start();

  BLEAdvertising adv = BLE.getAdvertising();
  adv.setAppearance(BLE_APPEARANCE_HID_KEYBOARD);
  adv.addServiceUUID(BLEUUID((uint16_t)0x1812));
  adv.setScanResponse(true);
  adv.start();
  bleReady = true;
}

void forgetAllPairings() {
  BLE.getSecurity().deleteAllBonds();
}

void switchToSlot(uint8_t s) {
  slot = s % NUM_SLOTS;
  prefs.putUChar("slot", slot);
  ev("slot", slot);
  if (cfg.ledBlink) blink(slot + 1, 250, 250);
  Serial.flush();
  delay(200);
  ESP.restart();
}

// ---------------- encoder ----------------
volatile int8_t encSteps = 0;
volatile uint8_t encState = 0;
static const int8_t QDEC[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
void IRAM_ATTR encISR() {
  encState = ((encState << 2) | (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT)) & 0x0F;
  encSteps += QDEC[encState];
}
int readDetents() {
  static int accum = 0;
  noInterrupts(); int s = encSteps; encSteps = 0; interrupts();
  accum += s;
  int d = accum / cfg.stepsPerDetent;
  accum -= d * cfg.stepsPerDetent;
  return cfg.reverse ? -d : d;
}

// ---------------- button ----------------
bool btnDown = false, turnedWhileHeld = false, holdLedShown = false;
uint32_t btnChangeAt = 0, pressStart = 0, lastRelease = 0;
int clickCount = 0;

void handleButton() {
  bool raw = digitalRead(PIN_SW) == LOW;
  uint32_t now = millis();
  if (raw != btnDown && now - btnChangeAt > 25) {
    btnChangeAt = now;
    btnDown = raw;
    lastActivity = now;
    if (btnDown) {
      pressStart = now; turnedWhileHeld = false; holdLedShown = false;
      ev("press", 1);
    } else {
      uint32_t held = now - pressStart;
      ev("press", 0);
      led(false);
      if (turnedWhileHeld) clickCount = 0;
      else if (held >= 6000) { ev("forget"); forgetAllPairings(); blink(10, 60, 60); ESP.restart(); }
      else if (held >= cfg.longPressMs) { clickCount = 0; switchToSlot(slot + 1); }
      else { clickCount++; lastRelease = now; }
    }
  }
  if (btnDown && !turnedWhileHeld) {
    uint32_t held = now - pressStart;
    if (held >= 6000) led((now / 80) % 2);
    else if (held >= cfg.longPressMs && !holdLedShown) { led(true); holdLedShown = true; ev("hold", 1); }
  }
  if (!btnDown && clickCount > 0 && now - lastRelease > cfg.clickGapMs) {
    doGesture(clickCount == 1 ? G_CLICK1 : clickCount == 2 ? G_CLICK2 : G_CLICK3);
    clickCount = 0;
  }
}

void handleEncoder() {
  int d = readDetents();
  if (d == 0) return;
  lastActivity = millis();
  ev("turn", d);
  if (btnDown) {
    turnedWhileHeld = true;
    led(false);
    doGesture(d > 0 ? G_HOLD_CW : G_HOLD_CCW);
    return;
  }
  doGesture(d > 0 ? G_TURN_CW : G_TURN_CCW, abs(d) * cfg.volRepeat);
}

// ---------------- USB command line ----------------
int actionIndex(const String &n) {
  for (int i = 0; i < A_COUNT; i++) if (n == ACTION_NAME[i]) return i;
  return -1;
}

void applySet(const String &key, const String &val) {
  long v = val.toInt();
  for (int i = 0; i < G_COUNT; i++) {
    if (key == GESTURE_KEY[i]) {
      int a = actionIndex(val);
      if (a >= 0) cfg.map[i] = a;
      return;
    }
  }
  if (key == "reverse") cfg.reverse = v != 0;
  else if (key == "steps") cfg.stepsPerDetent = constrain(v, 1, 4);
  else if (key == "repeat") cfg.volRepeat = constrain(v, 1, 5);
  else if (key == "gap") cfg.clickGapMs = constrain(v, 150, 1000);
  else if (key == "long") cfg.longPressMs = constrain(v, 500, 3000);
  else if (key == "sleep_conn") cfg.sleepConnMin = constrain(v, 0, 240);
  else if (key == "sleep_idle") cfg.sleepIdleMin = constrain(v, 0, 240);
  else if (key == "led") cfg.ledBlink = v != 0;
  else if (key == "name") {
    String n = val; n.replace("\"", ""); n.replace("\\", "");
    strncpy(cfg.name, n.c_str(), 20); cfg.name[20] = 0;
  }
}

void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;
  lastActivity = millis();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String rest = sp < 0 ? "" : line.substring(sp + 1);
  cmd.toUpperCase();
  if (cmd == "GET") { sendConfig(); sendStatus(); }
  else if (cmd == "SET") {
    int sp2 = rest.indexOf(' ');
    if (sp2 > 0) applySet(rest.substring(0, sp2), rest.substring(sp2 + 1));
    sendConfig();
  }
  else if (cmd == "SAVE") { saveConfig(); Serial.println("{\"ok\":\"saved\"}"); }
  else if (cmd == "SLOT") switchToSlot(rest.toInt());
  else if (cmd == "TEST") { int a = actionIndex(rest); if (a > 0) sendUsage(ACTION_USAGE[a]); Serial.printf("{\"ok\":\"test %s\"}\n", rest.c_str()); }
  else if (cmd == "BLINK") blink(slot + 1);
  else if (cmd == "FORGET") { forgetAllPairings(); Serial.println("{\"ok\":\"forgot\"}"); Serial.flush(); delay(200); ESP.restart(); }
  else if (cmd == "REBOOT") { Serial.println("{\"ok\":\"reboot\"}"); Serial.flush(); delay(200); ESP.restart(); }
  else if (cmd == "DEFAULTS") { cfg = Config(); saveConfig(); sendConfig(); }
}

void pollSerial() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleCommand(buf); buf = ""; }
    else if (buf.length() < 120) buf += c;
  }
}

// ---------------- sleep ----------------
void goToSleep() {
  if (cfg.ledBlink) blink(2, 40, 120);
  led(false);
  while (digitalRead(PIN_SW) == LOW) delay(10);
  delay(50);
  gpio_pullup_en((gpio_num_t)PIN_SW);
  gpio_pulldown_dis((gpio_num_t)PIN_SW);
  esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << PIN_SW, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  led(false);
  pinMode(PIN_CLK, INPUT_PULLUP);
  pinMode(PIN_DT, INPUT_PULLUP);
  pinMode(PIN_SW, INPUT_PULLUP);

  prefs.begin("knob", false);
  loadConfig();
  slot = prefs.getUChar("slot", 0) % NUM_SLOTS;

  encState = (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT);
  attachInterrupt(digitalPinToInterrupt(PIN_CLK), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_DT), encISR, CHANGE);

  if (esp_sleep_get_wakeup_causes() & (1UL << ESP_SLEEP_WAKEUP_GPIO)) {
    while (digitalRead(PIN_SW) == LOW) delay(10);
  }

  setupBLE();
  if (cfg.ledBlink) blink(slot + 1);
  lastActivity = millis();
}

void loop() {
  static bool wasConnected = false, wasUsb = false;
  static uint32_t lastStatus = 0;

  if (connected != wasConnected) {
    wasConnected = connected;
    ev("conn", connected);
    if (connected && cfg.ledBlink) { delay(300); blink(slot + 1, 80, 120); }
  }
  if (needAdvertise) { needAdvertise = false; delay(200); BLE.startAdvertising(); }

  bool usb = usbLink();
  if (usb && !wasUsb) { delay(100); sendConfig(); sendStatus(); }
  wasUsb = usb;
  if (usb) {
    pollSerial();
    if (millis() - lastStatus > 1000) { lastStatus = millis(); sendStatus(); }
  }

  handleButton();
  handleEncoder();

  // never sleep while the web panel / USB is attached
  if (!usb && !btnDown) {
    uint32_t idle = millis() - lastActivity;
    uint16_t mins = connected ? cfg.sleepConnMin : cfg.sleepIdleMin;
    if (mins > 0 && idle > (uint32_t)mins * 60000UL) goToSleep();
  }
  delay(2);
}
