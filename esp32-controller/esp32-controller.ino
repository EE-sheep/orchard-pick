/*
  Orchard Pick — ESP32 arcade controller
  --------------------------------------
  The ESP32 shows up as a Bluetooth keyboard and types the keys Orchard Pick already uses
  for player 2 (blue):
    joystick      -> W A S D  (diagonals press two at once)
    arcade button -> E        (pick)
  Works on iPad, Mac and anything else that accepts a Bluetooth keyboard.

  Library (Arduino IDE -> Tools -> Manage Libraries):
    "NimBLE-Arduino" by h2zero
  Board: Tools -> Board -> esp32 -> "ESP32 Dev Module" (or your exact board)

  Pairing: in Bluetooth settings, connect to "Orchard Pick Keys".
  If the device was paired before as "Orchard Pick Pad" (the old gamepad version), "Forget" that one first.

  Wiring
    Joystick module (KY-023 style, 5 pins)
      GND -> GND
      +5V -> 3V3      (use 3.3V, NOT 5V — the ESP32's analog pins only read up to 3.3V)
      VRx -> GPIO 34
      VRy -> GPIO 35
      SW  -> not used (or wire it to GPIO 27 for a second pick button)
    Arcade button (the two microswitch terminals, usually marked COM and NO)
      one terminal   -> GPIO 25
      other terminal -> GND
    Button LED (lit normally, goes dark while the button is held). Pick ONE way:
      A) Simple, a bit dim:  LED + -> GPIO 26,  LED - -> GND
      B) Full brightness, 5V LED, with an NPN transistor (2N2222 / PN2222 / BC547):
           LED +              -> VIN
           LED -              -> transistor collector
           transistor emitter -> GND
           transistor base    -> 1kΩ resistor -> GPIO 26
      If the LED never lights, swap its two wires (LEDs only work one way round).

  Pins 34/35 are on ADC1. Avoid ADC2 pins (GPIO 0, 2, 4, 12–15, 25–27) for the joystick —
  they stop working while the radio is on. Buttons are digital, so they can use any of them.
*/

#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>

// ---------- pins ----------
const int PIN_JOY_X   = 34;
const int PIN_JOY_Y   = 35;
const int PIN_BUTTON  = 25;
const int PIN_JOY_SW  = 27;   // optional: pressing the stick down also picks
const int PIN_LED     = 26;   // button LED: HIGH = lit

// ---------- tuning ----------
const bool  INVERT_X  = true;    // true: left/right swapped to match the mirrored Pepper's ghost reflection
const bool  INVERT_Y  = false;   // flip if up/down is backwards
const float PRESS     = 0.5;     // push the stick this far (0–1) to press a direction key...
const float RELEASE   = 0.35;    // ...and let it back under this to release it (stops flicker at the edge)
const bool  DEBUG     = false;   // true = print stick/key readings to Serial Monitor (115200 baud)

// Keep the name 20 characters or less: longer names don't fit in the Bluetooth advert, and devices won't list it
const char* DEVICE_NAME = "Orchard Pick Keys";

const int ADC_MAX = 4095;        // ESP32 analog reads are 12-bit

// USB HID key codes for the blue player's keys (W A S D move, E picks)
const uint8_t KEY_UP = 0x1A, KEY_LEFT = 0x04, KEY_DOWN = 0x16, KEY_RIGHT = 0x07, KEY_PICK = 0x08;

// Standard keyboard: 1 modifier byte, 1 reserved byte, up to 6 keys held at once, plus the caps-lock style LED output
const uint8_t REPORT_MAP[] = {
  0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,              // Generic Desktop, Keyboard, collection, report ID 1
  0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
  0x75, 0x01, 0x95, 0x08, 0x81, 0x02,                          //   modifier keys (8 bits)
  0x95, 0x01, 0x75, 0x08, 0x81, 0x01,                          //   reserved byte
  0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05,
  0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,              //   keyboard LEDs (output, ignored)
  0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07,
  0x19, 0x00, 0x29, 0x65, 0x81, 0x00,                          //   6 key codes
  0xC0
};

NimBLEServer* server;
NimBLECharacteristic* input;

int centerX, centerY;            // resting stick position, measured at startup
bool left, right, up, down;      // which directions are held right now
uint8_t lastReport[8];

// Average a few reads to smooth out ADC noise
int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return sum / 8;
}

// Raw ADC reading -> -1..1, scaled separately on each side of the measured centre
float stick(int raw, int center, bool invert) {
  float v = raw < center ? (float)(raw - center) / center
                         : (float)(raw - center) / (ADC_MAX - center);
  return constrain(invert ? -v : v, -1.0f, 1.0f);
}

// A direction presses past PRESS and stays held until the stick drops back under RELEASE
bool directionHeld(bool held, float amount) {
  return held ? amount > RELEASE : amount > PRESS;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_JOY_SW, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  analogReadResolution(12);   // default attenuation already covers the full 0–3.3V range

  // Don't touch the stick while it boots: this reading becomes "centre"
  delay(200);
  centerX = readAvg(PIN_JOY_X);
  centerY = readAvg(PIN_JOY_Y);
  Serial.printf("Joystick centre: x=%d y=%d\n", centerX, centerY);

  NimBLEDevice::init(DEVICE_NAME);
  NimBLEDevice::setSecurityAuth(true, false, false);   // remember the pairing, no PIN needed
  server = NimBLEDevice::createServer();
  server->advertiseOnDisconnect(true);                 // so the iPad/Mac can reconnect after a drop

  NimBLEHIDDevice* hid = new NimBLEHIDDevice(server);
  input = hid->getInputReport(1);
  hid->getOutputReport(1);
  hid->setManufacturer("DIY");
  hid->setPnp(0x02, 0xE502, 0xA111, 0x0210);
  hid->setHidInfo(0x00, 0x01);
  hid->setReportMap((uint8_t*)REPORT_MAP, sizeof(REPORT_MAP));
  server->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(HID_KEYBOARD);
  adv->addServiceUUID(hid->getHidService()->getUUID());
  adv->setName(DEVICE_NAME);
  adv->start();
  Serial.printf("Waiting for Bluetooth pairing as \"%s\"...\n", DEVICE_NAME);
}

void loop() {
  // Buttons pull to GND when pressed
  bool pick = digitalRead(PIN_BUTTON) == LOW || digitalRead(PIN_JOY_SW) == LOW;
  digitalWrite(PIN_LED, pick ? LOW : HIGH);   // light goes out while held, even before pairing

  if (server->getConnectedCount() == 0) {
    memset(lastReport, 0, sizeof(lastReport));   // start fresh on the next connection
    delay(10);
    return;
  }

  float x = stick(readAvg(PIN_JOY_X), centerX, INVERT_X);
  float y = stick(readAvg(PIN_JOY_Y), centerY, INVERT_Y);
  left  = directionHeld(left,  -x);
  right = directionHeld(right,  x);
  up    = directionHeld(up,    -y);
  down  = directionHeld(down,   y);

  uint8_t report[8] = {0};
  int n = 2;   // key codes start after the modifier and reserved bytes
  if (left)  report[n++] = KEY_LEFT;
  if (right) report[n++] = KEY_RIGHT;
  if (up)    report[n++] = KEY_UP;
  if (down)  report[n++] = KEY_DOWN;
  if (pick)  report[n++] = KEY_PICK;

  // Only send when a key goes down or up
  if (memcmp(report, lastReport, sizeof(report)) != 0) {
    input->setValue(report, sizeof(report));
    input->notify();
    memcpy(lastReport, report, sizeof(report));
    if (DEBUG) Serial.printf("x=%5.2f y=%5.2f  L%d R%d U%d D%d  pick=%d\n", x, y, left, right, up, down, pick);
  }

  delay(10);   // ~100 checks per second; also debounces the button
}
