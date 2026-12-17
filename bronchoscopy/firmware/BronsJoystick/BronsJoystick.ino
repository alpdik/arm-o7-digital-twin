// HW-504: VRx -> GPIO4, VRy -> GPIO3, +5V label -> 3.3V, GND -> G.
// ESP32C3 Dev Module | USB CDC On Boot: Enabled | 115200 baud
#include <Arduino.h>
#include <Preferences.h>

Preferences storage;
bool canSave = false;
int zeroX, zeroY;
int upAxis = 0;  // +1/-1: X, +2/-2: Y. 0: waiting for the first upward movement.
int state = 0;
int candidate = 0;
int repeats = 0;
bool ready = false;
bool waitForRelease = false;
unsigned long lastMessage = 0;

int sampleAxis(int pin) {
  int sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogRead(pin);
  return sum / 8;
}

void centerStick() {
  Serial.println("Release the joystick. Measuring center...");
  delay(1200);
  long x = 0, y = 0;
  for (int i = 0; i < 50; ++i) {
    x += sampleAxis(4);
    y += sampleAxis(3);
    delay(10);
  }
  zeroX = x / 50;
  zeroY = y / 50;
  ready = zeroX > 800 && zeroX < 3400 && zeroY > 800 && zeroY < 3400;
  repeats = candidate = state = 0;
  waitForRelease = false;
  lastMessage = millis() - 3000;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  canSave = storage.begin("joystick", false);
  if (canSave) upAxis = storage.getInt("upAxis", 0);
  centerStick();
}

void loop() {
  delay(10);
  if (Serial.available()) {
    int c = Serial.read();
    if (c == 'k' || c == 'K') {
      upAxis = 0;
      centerStick();
    }
    if (c == '?') Serial.printf("X=%d Y=%d center=%d,%d axis=%d\n",
                                sampleAxis(4),sampleAxis(3),zeroX,zeroY,upAxis);
  }
  if (!ready || upAxis == 0 || waitForRelease) {
    if (millis() - lastMessage >= 2500) {
      if (!ready) Serial.println("Center error. Check wiring, release the stick and send K.");
      else if (waitForRelease) Serial.println("Release the joystick.");
      else Serial.println("Push UP and hold for half a second.");
      lastMessage = millis();
    }
    if (!ready) return;
  }
  int dx = sampleAxis(4) - zeroX;
  int dy = sampleAxis(3) - zeroY;
  if (upAxis == 0) {
    int axis = 0;
    if (abs(dx) > 500 && abs(dx) > 2 * abs(dy)) axis = dx > 0 ? 1 : -1;
    if (abs(dy) > 500 && abs(dy) > 2 * abs(dx)) axis = dy > 0 ? 2 : -2;
    if (candidate != axis) {
      repeats = 0;
      candidate = axis;
    }
    if (axis && ++repeats >= 25) {
      upAxis = axis;
      if (!canSave || storage.putInt("upAxis", axis) == 0)
        Serial.println("Could not save calibration. Send K after restart.");
      Serial.println("UP direction learned. Release the joystick.");
      waitForRelease = true;
      candidate = repeats = 0;
    }
    return;
  }
  int delta = abs(upAxis) == 1 ? dx : dy;
  if (upAxis < 0) delta = -delta;
  if (waitForRelease) {
    if (abs(delta) < 220) {
      waitForRelease = false;
      Serial.println("CENTER");
    }
    return;
  }
  // Separate entry and release thresholds suppress jitter near center.
  int next = state;
  if (delta >= 450) next = 1;
  else if (delta <= -450) next = -1;
  else if (abs(delta) <= 220 || delta * state < 0) next = 0;
  if (candidate != next) {
    candidate = next;
    repeats = 0;
  }
  if (next != state && ++repeats >= 3) {
    state = next;
    if (state == 1) Serial.println("UP");
    else if (state == -1) Serial.println("DOWN");
    else Serial.println("CENTER");
  }
}
