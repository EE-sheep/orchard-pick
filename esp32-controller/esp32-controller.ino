/*
  Orchard Pick — ESP32 arcade controller
  --------------------------------------
  The ESP32 shows up as a Bluetooth gamepad. Orchard Pick already reads gamepads:
    joystick      -> move   (same as the arrow keys)
    arcade button -> pick   (same as Space)
  The first gamepad connected controls player 1 (yellow), the second controls player 2, and so on.

  Library (Arduino IDE -> Tools -> Manage Libraries):
    "ESP32-BLE-Gamepad" by lemmingDev   (also install "NimBLE-Arduino" if the IDE asks)
  Board: Tools -> Board -> esp32 -> "ESP32 Dev Module" (or your exact board)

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

#include <BleGamepad.h>

// ---------- pins ----------
const int PIN_JOY_X   = 34;
const int PIN_JOY_Y   = 35;
const int PIN_BUTTON  = 25;
const int PIN_JOY_SW  = 27;   // optional: pressing the stick down also picks
const int PIN_LED     = 26;   // button LED: HIGH = lit

// ---------- tuning ----------
const bool  INVERT_X  = false;   // flip if left/right is backwards
const bool  INVERT_Y  = false;   // flip if up/down is backwards
const float DEADZONE  = 0.08;    // fraction of stick travel ignored around the centre (the game adds its own too)
const bool  DEBUG     = false;   // true = print stick/button readings to Serial Monitor (115200 baud)

const int ADC_MAX  = 4095;       // ESP32 analog reads are 12-bit
const int AXIS_MAX = 32767;      // gamepad axis range 0..32767, centre 16384
const int AXIS_MID = AXIS_MAX / 2 + 1;

// Keep the name 18 characters or less: longer names don't fit in the Bluetooth advert, and the Mac won't list it
BleGamepad bleGamepad("Orchard Pick Pad", "DIY", 100);

int centerX, centerY;            // resting stick position, measured at startup
int16_t lastX = -1, lastY = -1;
bool lastPick = false;

// Small jitter is ignored, but always send the snap back to centre so the player stops cleanly
bool axisChanged(int16_t a, int16_t b) {
  return abs(a - b) > 200 || (a != b && (a == AXIS_MID || b == AXIS_MID));
}

// Average a few reads to smooth out ADC noise
int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return sum / 8;
}

// Raw ADC reading -> gamepad axis value, scaled separately on each side of the measured centre
int16_t toAxis(int raw, int center, bool invert) {
  float v = raw < center ? (float)(raw - center) / center
                         : (float)(raw - center) / (ADC_MAX - center);   // -1..1
  if (fabs(v) < DEADZONE) v = 0;
  else v = (v - copysign(DEADZONE, v)) / (1 - DEADZONE);                // rescale so motion starts smoothly past the deadzone
  if (invert) v = -v;
  v = constrain(v, -1.0f, 1.0f);
  return AXIS_MID + (int)(v * (v < 0 ? AXIS_MID : AXIS_MAX - AXIS_MID));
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

  BleGamepadConfiguration cfg;
  cfg.setAutoReport(false);   // we send one report per change instead of one per call
  cfg.setButtonCount(1);
  cfg.setHatSwitchCount(0);
  cfg.setWhichAxes(true, true, false, false, false, false, false, false);   // X and Y only
  cfg.setAxesMin(0);
  cfg.setAxesMax(AXIS_MAX);
  bleGamepad.begin(&cfg);
  Serial.println("Waiting for Bluetooth pairing as \"Orchard Pick Pad\"...");
}

void loop() {
  // Buttons pull to GND when pressed
  bool pick = digitalRead(PIN_BUTTON) == LOW || digitalRead(PIN_JOY_SW) == LOW;
  digitalWrite(PIN_LED, pick ? LOW : HIGH);   // light goes out while held, even before pairing

  if (!bleGamepad.isConnected()) { delay(10); return; }

  int16_t x = toAxis(readAvg(PIN_JOY_X), centerX, INVERT_X);
  int16_t y = toAxis(readAvg(PIN_JOY_Y), centerY, INVERT_Y);

  // Only send when something changed
  if (axisChanged(x, lastX) || axisChanged(y, lastY) || pick != lastPick) {
    bleGamepad.setX(x);
    bleGamepad.setY(y);
    if (pick) bleGamepad.press(BUTTON_1); else bleGamepad.release(BUTTON_1);
    bleGamepad.sendReport();
    lastX = x; lastY = y; lastPick = pick;
    if (DEBUG) Serial.printf("x=%6d y=%6d pick=%d\n", x, y, pick);
  }

  delay(10);   // ~100 updates per second; also debounces the button
}
