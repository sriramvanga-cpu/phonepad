// Phone (Chrome, Web Bluetooth) -> BLE -> ESP32-S3 -> USB ("USB" port) -> laptop sees a keyboard + mouse.
// Packets written by the phone page (index.html at the root of this repo):
//   [0]                         no-op, sent with response on connect to trigger pairing
//   [1, dx, dy, wheel, button, pan, mods]  int8 mouse move; wheel/pan in 2 px units; button 1 = left, 2 = right
//   [2, backspaces, enter, text...]
//   [3, mods, key]              shortcut, e.g. mods 8 + 'c' = Command-C; key is ASCII or a KEY_* code
//   [4, usage lo, usage hi, mods]  media key (HID consumer usage), e.g. 0xE9 volume up, 0x6F brightness up
//   [5, key, down]              game key: held from down = 1 until down = 0. Key 1/2 = left/right mouse
//                               button; key 0 lets go of everything (also sent by the board on disconnect)
// mods bits match the HID modifier byte: 1 Control, 2 Shift, 4 Option, 8 Command.
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLESecurity.h>
#include "USB.h"
#include "USBHIDMouse.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"
#include "secrets.h"
#include <atomic>

#define SVC_UUID "7a1e0001-3c2b-4f6a-9d1e-5b0c8e2f7a10"
#define CHR_UUID "7a1e0002-3c2b-4f6a-9d1e-5b0c8e2f7a10"

// The core's mouse with one change: the wheel declares a physical size. macOS works out a wheel's
// counts per inch from that (IOHIDEventService::determineResolution): 254 counts over 0.30 inch = 846,
// instead of the default 9, and then sends its scrolling as pixel-precise events, like a Magic Mouse.
// Measured with the "t" test below: 1.0 px per count for 1-2 counts per report, rising to ~1.9 px at 16
// (macOS's own acceleration). With 9, each tick was 1-170 px. Physical/unit items are global, so reset.
static const uint8_t mouseDescriptor[] = {
  HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP), HID_USAGE(HID_USAGE_DESKTOP_MOUSE), HID_COLLECTION(HID_COLLECTION_APPLICATION),
    HID_REPORT_ID(HID_REPORT_ID_MOUSE)
    HID_USAGE(HID_USAGE_DESKTOP_POINTER), HID_COLLECTION(HID_COLLECTION_PHYSICAL),
      HID_USAGE_PAGE(HID_USAGE_PAGE_BUTTON), HID_USAGE_MIN(1), HID_USAGE_MAX(5), HID_LOGICAL_MIN(0), HID_LOGICAL_MAX(1),
      HID_REPORT_COUNT(5), HID_REPORT_SIZE(1), HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),
      HID_REPORT_COUNT(1), HID_REPORT_SIZE(3), HID_INPUT(HID_CONSTANT),
      HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP), HID_USAGE(HID_USAGE_DESKTOP_X), HID_USAGE(HID_USAGE_DESKTOP_Y),
      HID_LOGICAL_MIN(0x81), HID_LOGICAL_MAX(0x7f), HID_REPORT_COUNT(2), HID_REPORT_SIZE(8),
      HID_INPUT(HID_DATA | HID_VARIABLE | HID_RELATIVE),
      HID_PHYSICAL_MIN(0xF1), HID_PHYSICAL_MAX(0x0F), HID_UNIT_EXPONENT(0x0E), HID_UNIT(0x13),  // -15..15 x 0.01 inch
      HID_USAGE(HID_USAGE_DESKTOP_WHEEL), HID_REPORT_COUNT(1), HID_REPORT_SIZE(8),
      HID_INPUT(HID_DATA | HID_VARIABLE | HID_RELATIVE),
      HID_USAGE_PAGE(HID_USAGE_PAGE_CONSUMER), HID_USAGE_N(HID_USAGE_CONSUMER_AC_PAN, 2), HID_REPORT_COUNT(1),
      HID_REPORT_SIZE(8), HID_INPUT(HID_DATA | HID_VARIABLE | HID_RELATIVE),
      HID_PHYSICAL_MIN(0), HID_PHYSICAL_MAX(0), HID_UNIT_EXPONENT(0), HID_UNIT(0),
    HID_COLLECTION_END,
  HID_COLLECTION_END,
};
HIDMouseType_t hiResMouseType = {HID_MOUSE_RELATIVE, mouseDescriptor, sizeof(mouseDescriptor), sizeof(hid_mouse_report_t)};

class HiResMouse : public USBHIDMouseBase {  // same report and methods as the core's USBHIDRelativeMouse
public:
  HiResMouse() : USBHIDMouseBase(&hiResMouseType) {}
  void move(int8_t x, int8_t y, int8_t wheel = 0, int8_t pan = 0) {
    hid_mouse_report_t r = {_buttons, x, y, wheel, pan};
    sendReport(r);
  }
  void click(uint8_t b = MOUSE_LEFT) override {
    uint8_t held = _buttons;  // a game key may be holding a button: a tap mustn't let go of it
    _buttons = held | b;
    move(0, 0);
    _buttons = held;
    move(0, 0);
  }
  void buttons(uint8_t b) override {
    if (b != _buttons) {
      _buttons = b;
      move(0, 0);
    }
  }
};

HiResMouse Mouse;
USBHIDKeyboard Keyboard;
USBHIDConsumerControl ConsumerControl;  // volume, brightness, play/pause: macOS treats them as its own media keys

// Pointer moves (px), scroll (px) and clicks waiting to be sent by loop().
// Atomic because the BLE task adds to them while loop() takes from them.
std::atomic<int> pendX{0}, pendY{0}, pendW{0}, pendP{0};
std::atomic<uint32_t> moveDue{0};    // when the pending move and scroll should be fully sent
std::atomic<uint16_t> pendClick{0};  // button | mods << 8
uint32_t lastPacketUs = 0, packetUs = 20000;  // only used in onWrite; packetUs = usual time between packets

// Keyboard and media packets wait here for loop(). Sending them to USB inside onWrite held up the reply
// to the phone (each report waits for the Mac to collect it), and the phone waits for that reply.
struct KeyPacket { uint8_t n, d[20]; };
QueueHandle_t keyPackets;

// Onboard RGB LED shows the state:
//   blue slow blink    waiting for the phone
//   yellow fast blink  phone connected, pairing (type the PIN on the phone if it asks)
//   green              paired and ready
//   red fast blink     pairing failed, e.g. wrong PIN (3 s)
//   red slow blink     the computer doesn't see the board: use the port labelled "USB"
const int LED_PIN = 48;  // DevKitC-1 v1.0 uses 48; v1.1 boards use 38
enum : uint8_t { WAITING, PAIRING, READY };
std::atomic<uint8_t> linkState{WAITING};
std::atomic<uint32_t> failedMs{0};

void showStatus() {
  static uint32_t shown = ~0u;
  uint32_t ms = millis(), c;  // 0xRRGGBB, kept dim
  bool slow = ms / 500 % 2, fast = ms / 125 % 2;
  if (!USB) c = slow ? 0x200000 : 0;
  else if (failedMs && ms - failedMs < 3000) c = fast ? 0x200000 : 0;
  else if (linkState == READY) c = 0x001800;
  else if (linkState == PAIRING) c = fast ? 0x181000 : 0;
  else c = slow ? 0x000020 : 0;
  if (c != shown) {  // only on change: each write takes ~30 us
    shown = c;
    rgbLedWrite(LED_PIN, c >> 16, c >> 8 & 0xFF, c & 0xFF);
  }
}

void pressMods(uint8_t m) {
  for (int i = 0; i < 4; i++)
    if (m & (1 << i)) Keyboard.press(KEY_LEFT_CTRL + i);  // CTRL, SHIFT, ALT, GUI are consecutive codes
}
// Shortcuts and clicks let go of only their own keys, so a held game key (W to walk, Shift to sneak)
// stays down through them. gameMods = modifiers a game key is holding.
uint8_t gameMods = 0;
void releaseMods(uint8_t m) {
  for (int i = 0; i < 4; i++)
    if (m & ~gameMods & (1 << i)) Keyboard.release(KEY_LEFT_CTRL + i);
}

class Rx : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    const uint8_t *d = c->getData();
    size_t n = c->getLength();
    if (n >= 5 && d[0] == 1) {
      uint32_t now = micros(), raw = now - lastPacketUs, gap = constrain(raw, 5000UL, 50000UL);
      lastPacketUs = now;
      if (raw < 60000) packetUs = (packetUs * 3 + gap) / 4;  // only while moving: a pause isn't a packet gap
      // Spread everything over about one packet gap, so it's done when the next packet arrives.
      moveDue = now + packetUs;
      pendX += (int8_t)d[1];
      pendY += (int8_t)d[2];
      pendW += (int8_t)d[3] * 2;
      if (n >= 6) pendP += (int8_t)d[5] * 2;
      if (d[4] == 1 || d[4] == 2) pendClick = d[4] | (n >= 7 ? d[6] : 0) << 8;  // MOUSE_LEFT = 1, MOUSE_RIGHT = 2
    } else if (n >= 3 && d[0] >= 2 && d[0] <= 5) {
      KeyPacket p{(uint8_t)min(n, sizeof p.d)};
      memcpy(p.d, d, p.n);
      xQueueSend(keyPackets, &p, pdMS_TO_TICKS(50));  // waits only if 32 packets are already queued
    }
  }
};

void sendKeys(const uint8_t *d, size_t n) {  // runs in loop()
  if (d[0] == 5) {
    uint8_t k = d[1];
    bool down = d[2];
    if (!k) {
      Keyboard.releaseAll();
      Mouse.release(MOUSE_ALL);
      gameMods = 0;
    } else if (k == MOUSE_LEFT || k == MOUSE_RIGHT) {
      if (down) Mouse.press(k); else Mouse.release(k);
    } else {
      if (k >= KEY_LEFT_CTRL && k <= KEY_LEFT_GUI) {
        uint8_t bit = 1 << (k - KEY_LEFT_CTRL);
        gameMods = down ? gameMods | bit : gameMods & ~bit;
      }
      if (down) Keyboard.press(k); else Keyboard.release(k);
    }
  } else if (d[0] == 4) {
    if (n >= 4) pressMods(d[3]);  // e.g. Option-Shift-volume = quarter steps
    ConsumerControl.press(d[1] | d[2] << 8);
    ConsumerControl.release();
    releaseMods(d[3]);
  } else if (d[0] == 3) {
    pressMods(d[1]);
    Keyboard.press(d[2]);
    Keyboard.release(d[2]);
    releaseMods(d[1]);
  } else {
    for (int i = 0; i < d[1]; i++) Keyboard.write(KEY_BACKSPACE);
    Keyboard.write(d + 3, n - 3);  // shortcut: ASCII + US layout only; other bytes are skipped
    if (d[2]) Keyboard.write(KEY_RETURN);
  }
}

// Ask the phone for the fastest link it allows: a radio exchange every 7.5-10 ms, none skipped. Android
// often goes back to its slower battery-saving pace (30-50 ms) a few seconds after connecting or pairing,
// so this is asked again whenever the pace slows down, at most every 2 s so it can't become a tug-of-war.
BLEServer *server;
uint32_t askedMs = 0;
void askFast(uint16_t handle) {
  askedMs = millis();
  server->updateConnParams(handle, 6, 8, 0, 200);  // 1.25 ms units; 2 s supervision timeout
}

class Conn : public BLEServerCallbacks {
  void onConnect(BLEServer *s, ble_gap_conn_desc *desc) override {
    Serial.printf("phone connected, link every %.2f ms\n", desc->conn_itvl * 1.25f);
    linkState = PAIRING;  // until encryption is up; a paired phone gets there in a moment
    askFast(desc->conn_handle);
    // 2M radio mode: each packet is on air half as long, so fewer collide with Wi-Fi. Fine at desk range.
    ble_gap_set_prefered_le_phy(desc->conn_handle, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
  }
  void onConnParamsUpdate(uint16_t handle, uint16_t interval, uint16_t latency, uint16_t, uint8_t status) override {
    Serial.printf("link every %.2f ms, skips %u%s\n", interval * 1.25f, latency, status ? " (phone refused)" : "");
    if ((interval > 8 || latency) && millis() - askedMs > 2000) askFast(handle);
  }
  void onDisconnect(BLEServer *) override {
    Serial.println("phone disconnected");
    linkState = WAITING;
    KeyPacket letGo{3, {5, 0, 0}};  // a game key held when the link dropped would stay down on the Mac
    xQueueSend(keyPackets, &letGo, 0);
  }
};

// Only here for the LED. The library's defaults would print the PIN to the log and accept number-compare
// and authorization requests, so those are overridden to keep rejecting them, as with no callbacks set.
class Sec : public BLESecurityCallbacks {
  void onPassKeyNotify(uint32_t) override { linkState = PAIRING; }
  bool onConfirmPIN(uint32_t) override { return false; }
  bool onAuthorizationRequest(uint16_t, uint16_t, bool) override { return false; }
  void onAuthenticationComplete(ble_gap_conn_desc *desc, int status) override {
    if (status == 0) {
      linkState = READY;
      askFast(desc->conn_handle);  // pairing is when Android most often resets the pace
    } else failedMs = millis();
  }
};

void setup() {
  Serial.begin(115200);  // debug log on the COM port
  Mouse.begin();
  Keyboard.begin();
  ConsumerControl.begin();
  USB.begin();

  keyPackets = xQueueCreate(32, sizeof(KeyPacket));
  BLEDevice::init("PhonePad");
  BLEDevice::setPower(ESP_PWR_LVL_P20);  // +20 dBm, the most it can: fewer lost packets to resend
  BLEDevice::setSecurityCallbacks(new Sec());
  BLESecurity *sec = new BLESecurity();
  sec->setPassKey(true, PAIR_PIN);
  sec->setCapability(ESP_IO_CAP_OUT);          // "has a display" -> phone must type the PIN
  sec->setAuthenticationMode(true, true, true);  // bond, MITM protection, secure connections

  server = BLEDevice::createServer();
  server->setCallbacks(new Conn());
  server->advertiseOnDisconnect(true);
  BLEService *svc = server->createService(SVC_UUID);
  BLECharacteristic *chr = svc->createCharacteristic(CHR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR |
    BLECharacteristic::PROPERTY_WRITE_AUTHEN);          // NimBLE: writes need a paired phone
  chr->setAccessPermissions(ESP_GATT_PERM_WRITE_ENC_MITM);  // same rule for Bluedroid builds
  chr->setCallbacks(new Rx());
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("PhonePad advertising (%s, power level %d of 15)\n", BLEDevice::getBLEStackString().c_str(),
                esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_DEFAULT));  // getPower() only knows levels up to +9 dBm
}

// Serial "t" sends fixed wheel reports to measure macOS's response: `counts` every `ms` for 0.3 s,
// each step once down and once back up (0.5 s apart), so the page ends where it started.
int scrollTest() {
  static bool running = false;
  static uint32_t start = 0, next = 0;
  if (Serial.available() && Serial.read() == 't') {
    running = true;
    start = next = millis();
  }
  if (!running) return 0;
  static const int8_t counts[] = {1, 1, 2, 4, 8, 16};
  static const uint8_t ms[] = {8, 2, 2, 2, 2, 2};
  uint32_t now = millis(), t = now - start, i = t / 800;
  if (i >= 2 * sizeof(counts)) {
    running = false;
    return 0;
  }
  if (t % 800 >= 300 || (int32_t)(now - next) < 0) return 0;
  next = now + ms[i / 2];
  return i % 2 ? -counts[i / 2] : counts[i / 2];
}

void loop() {
  // Phone packets arrive every ~20-40 ms. Sending each one as a single jump looks choppy, so loop() sends
  // a report every ~2 ms with a share of what's pending, the way a real mouse reports small steps often.
  static uint32_t lastUs = micros();
  uint32_t now = micros(), dt = now - lastUs;
  lastUs = now;

  // Send the share of what's pending (all in px) that matches the time passed, so it's all out by moveDue.
  // A pending click sends the pointer move at once, so the click lands where the finger left the pointer.
  int32_t left = moveDue - now;
  float f = left > 0 ? (float)dt / (dt + left) : 1;
  int x = pendX, y = pendY, w = pendW, p = pendP;
  int sx = pendClick ? x : lroundf(x * f), sy = pendClick ? y : lroundf(y * f);
  int sw = lroundf(w * f), sp = lroundf(p * f);
  sx = constrain(sx, -127, 127);
  sy = constrain(sy, -127, 127);
  sw = constrain(sw, -127, 127);
  sp = constrain(sp, -127, 127);
  pendX -= sx;
  pendY -= sy;
  pendW -= sw;
  pendP -= sp;
  if (int test = scrollTest()) sw = test;
  if (sx || sy || sw || sp) Mouse.move(sx, sy, sw, sp);

  KeyPacket k;
  if (xQueueReceive(keyPackets, &k, 0)) sendKeys(k.d, k.n);  // one per loop, so the pointer keeps moving

  if (pendClick && !pendX && !pendY) {
    uint16_t c = pendClick.exchange(0);
    pressMods(c >> 8);  // e.g. Command-click
    Mouse.click(c & 0xFF);
    releaseMods(c >> 8);
  }
  showStatus();
  delay(1);
}
