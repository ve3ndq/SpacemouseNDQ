#include "Mouse.h"
#include "Keyboard.h"
#include <stdarg.h>

// ───────────────────────────────────────────────────────────
// macOS / Fusion 360 Compatibility Notes:
//  • Arduino Leonardo/Pro Micro appears to macOS as a USB HID device
//    (mouse/keyboard), so this code emulates Fusion 360 input via that HID.
//  • Fusion 360 default mouse mappings on macOS:
//      - Pan: Middle-button drag + Shift
//      - Orbit: Middle-button drag
//      - Zoom: Mouse wheel
//  • This code implements:
//      - Orbit = middle-button drag (rotation)
//      - Pan = Shift + middle-button drag (translation XY)
//      - Zoom = wheel movement (translation Z)
//    To match Fusion exactly you can either swap SHIFT usage here or
//    reconfigure Fusion’s preferences.
// ───────────────────────────────────────────────────────────

// ---------------------- CONFIGURATION ----------------------
#define DELAY            15    // ms between input processing loops
#define DEAD_THRES       5
#define SPEED_PARAM     400

#define DOF 6
#define TX 0
#define TY 1
#define TZ 2
#define RX 3
#define RY 4
#define RZ 5

int port[DOF] = { A0, A2, A6, A1, A3, A7 };

/**
 * coeff matrix maps raw sensor deltas into motion on each axis:
 *  - Rows correspond to output motion axes: TX, TY, TZ, RX, RY, RZ.
 *  - Columns correspond to sensor inputs for each DOF in order: TX_input, TY_input, TZ_input, RX_input, RY_input, RZ_input.
 *  - A positive coeff[i][j] means the j-th sensor movement increases the i-th motion;
 *    a negative value means it moves in the opposite direction.
 *
 * Example:
 *   coeff[TX][RX] = -10: rotating the controller around X produces motion along -X (pan left).
 *   coeff[TX][RZ] = 20: rotating around Z produces motion along +X (pan right).
 */
int coeff[DOF][DOF] = {
  // TX_output: pan X receives contributions from rotations X, Y, Z
  {   0,   0,   0, -10, -10,  20 }, // TX
  // TY_output: pan Y receives from rotations X, Y
  {   0,   0,   0, -17,  17,   0 }, // TY
  // TZ_output: zoom uses direct Z input
  {  -3,  -3,  -3,   0,   0,   0 }, // TZ
  // RX_output: orbit pitch uses TX and TY inputs
  {  -6,   6,   0,   0,   0,   0 }, // RX
  // RY_output: orbit yaw uses TX and TZ inputs
  {   3,   3,  -6,   0,   0,   0 }, // RY
  // RZ_output: (optional) roll uses rotational inputs
  {   0,   0,   0,   3,   3,   3 }, // RZ
};


int origin[DOF];
int accX = 0, accY = 0, accWheel = 0;
bool sensorsConnected = false;

const int MIN_CENTER = 400;
const int MAX_CENTER = 600;

bool simulationMode = false;
bool plotterMode = false;

// Drag state tracking
bool orbitActive = false;
bool panActive = false;
int orbitQuietCount = 0;
int panQuietCount = 0;
const int releaseLag = 2;            // loops below threshold before releasing drag
int noMotionQuietCount = 0;
const int recenterQuietLag = 3;      // loops of no motion before issuing resetAll()

// ----------------- DEBUG OUTPUT -----------------
void debugPrint(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
}

void debugPrintln(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.println(buf);
}

// ----------------- HELPER WRAPPERS -----------------
void safeMouseMove(int dx, int dy, int wheel) {
  if (simulationMode) {
    debugPrintln("SIMULATION: Mouse.move(%d, %d, %d)", dx, dy, wheel);
  } else {
    Mouse.move(dx, dy, wheel);
  }
}

void safeMousePress(uint8_t btn) {
  if (simulationMode) {
    debugPrint("SIMULATION: Mouse.press(");
    if (btn == MOUSE_MIDDLE) debugPrint("MIDDLE");
    else if (btn == MOUSE_LEFT) debugPrint("LEFT");
    else if (btn == MOUSE_RIGHT) debugPrint("RIGHT");
    else debugPrint("%u", btn);
    debugPrintln(")");
  } else {
    Mouse.press(btn);
  }
}

void safeMouseRelease(uint8_t btn) {
  if (simulationMode) {
    debugPrint("SIMULATION: Mouse.release(");
    if (btn == MOUSE_MIDDLE) debugPrint("MIDDLE");
    else if (btn == MOUSE_LEFT) debugPrint("LEFT");
    else if (btn == MOUSE_RIGHT) debugPrint("RIGHT");
    else debugPrint("%u", btn);
    debugPrintln(")");
  } else {
    Mouse.release(btn);
  }
}

void safeKeyboardPress(uint8_t key) {
  if (simulationMode) {
    debugPrintln("SIMULATION: Keyboard.press(%u)", key);
  } else {
    Keyboard.press(key);
  }
}

void safeKeyboardReleaseAll() {
  if (simulationMode) {
    debugPrintln("SIMULATION: Keyboard.releaseAll()");
  } else {
    Keyboard.releaseAll();
  }
}

void sendMove(int dx, int dy, int wheel) {
  auto applyDZ = [&](int &v) {
    if      (v >  DEAD_THRES) v -= DEAD_THRES;
    else if (v < -DEAD_THRES) v += DEAD_THRES;
    else                      v = 0;
  };
  applyDZ(dx);
  applyDZ(dy);
  applyDZ(wheel);

  safeMouseMove(dx, dy, wheel);
  accX     += dx;
  accY     += dy;
  accWheel += wheel;
}

void resetAll() {
  // Only undo accumulated movement when quiet to reduce conflicting input during active drags.
  safeMouseMove(-accX, -accY, -accWheel);
  accX = accY = accWheel = 0;
}

// ----------------- SERIAL COMMANDS -----------------
void processSerialCommands() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line.trim();
      if (line.equalsIgnoreCase("sim on")) {
        simulationMode = true;
        debugPrintln("Simulation mode ENABLED");
      } else if (line.equalsIgnoreCase("sim off")) {
        simulationMode = false;
        debugPrintln("Simulation mode DISABLED");
      } else if (line.equalsIgnoreCase("plot on")) {
        if (!plotterMode) {
          plotterMode = true;
          Serial.println("t\tabs0\tabs1\tabs2\tabs3\tabs4\tabs5\traw0\traw1\traw2\traw3\traw4\traw5\tmotion_TX\tmotion_TY\tmotion_TZ\tmotion_RX\tmotion_RY\tmotion_RZ\taccX\taccY\taccWheel\tsim");
        }
        debugPrintln("Plotter mode ENABLED");
      } else if (line.equalsIgnoreCase("plot off")) {
        plotterMode = false;
        debugPrintln("Plotter mode DISABLED");
      } else if (line.equalsIgnoreCase("status")) {
        debugPrintln("Simulation mode: %s", simulationMode ? "ON" : "OFF");
        debugPrintln("Plotter mode: %s", plotterMode ? "ON" : "OFF");
        debugPrintln("Sensors connected: %s", sensorsConnected ? "YES" : "NO");
        debugPrint("Origin: ");
        for (int i = 0; i < DOF; i++) {
          debugPrint("%d%s", origin[i], (i < DOF - 1) ? ", " : "");
        }
        debugPrintln("");
        debugPrintln("Orbit active: %s, Pan active: %s", orbitActive ? "YES" : "NO", panActive ? "YES" : "NO");
      } else {
        debugPrintln("Unknown command: %s", line.c_str());
        debugPrintln("Supported: sim on / sim off / plot on / plot off / status");
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(50);

  debugPrintln("Starting controller");
  debugPrintln("Initial simulation mode: %s", simulationMode ? "ON" : "OFF");

  for (int i = 0; i < DOF; i++) {
    origin[i] = analogRead(port[i]);
  }

  debugPrint("Calibrated origin: ");
  for (int i = 0; i < DOF; i++) {
    debugPrint("%d%s", origin[i], (i < DOF - 1) ? ", " : "");
  }
  debugPrintln("");

  sensorsConnected = true;
  for (int i = 0; i < DOF; i++) {
    if (origin[i] < MIN_CENTER || origin[i] > MAX_CENTER) {
      sensorsConnected = false;
      break;
    }
  }

  if (sensorsConnected) {
    if (simulationMode) {
      debugPrintln("SIMULATION: Skipping HID initialization despite valid sensors.");
    } else {
      Mouse.begin();
      Keyboard.begin();
      delay(300);
      debugPrintln("HID initialized.");
    }
  } else {
    debugPrintln("Warning: sensors not centered; HID will not be started.");
  }
}

void loop() {
  processSerialCommands();

  if (!sensorsConnected) {
    delay(DELAY);
    return;
  }

  int absolute[DOF];
  int raw[DOF], motion[DOF];

  for (int i = 0; i < DOF; i++) {
    absolute[i] = analogRead(port[i]);
    raw[i] = absolute[i] - origin[i];
  }

  for (int i = 0; i < DOF; i++) {
    long sum = 0;
    for (int j = 0; j < DOF; j++) {
      sum += (long)coeff[i][j] * raw[j];
    }
    motion[i] = constrain(sum / SPEED_PARAM, -128, 127);
  }

  bool hasOrbit = abs(motion[RX]) > DEAD_THRES || abs(motion[RY]) > DEAD_THRES;
  bool hasPan = abs(motion[TX]) > DEAD_THRES || abs(motion[TY]) > DEAD_THRES;
  bool hasZoom = abs(motion[TZ]) > DEAD_THRES;

  // Plotter output (raw + motion + accumulators + sim flag)
  if (plotterMode) {
    Serial.print(millis());
    for (int i = 0; i < DOF; i++) {
      Serial.print('\t');
      Serial.print(absolute[i]);
    }
    for (int i = 0; i < DOF; i++) {
      Serial.print('\t');
      Serial.print(raw[i]);
    }
    for (int i = 0; i < DOF; i++) {
      Serial.print('\t');
      Serial.print(motion[i]);
    }
    Serial.print('\t');
    Serial.print(accX);
    Serial.print('\t');
    Serial.print(accY);
    Serial.print('\t');
    Serial.print(accWheel);
    Serial.print('\t');
    Serial.println(simulationMode ? 1 : 0);
  }

  // --- ORBIT (priority over pan) ---
  if (hasOrbit) {
    orbitQuietCount = 0;
    // begin orbit if not already
    if (!orbitActive) {
      safeMousePress(MOUSE_MIDDLE);
      orbitActive = true;
    }
    // perform orbit movement (rotation)
    sendMove(motion[RX], motion[RY], 0);
  } else if (orbitActive) {
    orbitQuietCount++;
    if (orbitQuietCount >= releaseLag) {
      safeMouseRelease(MOUSE_MIDDLE);
      orbitActive = false;
      orbitQuietCount = 0;
    }
  }

  // --- PAN (only if orbit not active) ---
  if (!orbitActive && hasPan) {
    panQuietCount = 0;
    if (!panActive) {
      safeKeyboardPress(KEY_LEFT_SHIFT);
      safeMousePress(MOUSE_MIDDLE);
      panActive = true;
    }
    sendMove(motion[TX], motion[TY], 0);
  } else if (panActive && !hasPan) {
    panQuietCount++;
    if (panQuietCount >= releaseLag) {
      safeKeyboardReleaseAll();
      safeMouseRelease(MOUSE_MIDDLE);
      panActive = false;
      panQuietCount = 0;
    }
  }

  // --- ZOOM ---
  if (hasZoom) {
    // zoom is independent; no button hold semantics
    sendMove(0, 0, motion[TZ]);
  }

  // Determine if there was any active motion this loop
  bool anyMotion = hasOrbit || hasPan || hasZoom;

  if (anyMotion) {
    noMotionQuietCount = 0;
  } else {
    noMotionQuietCount++;
    if (noMotionQuietCount >= recenterQuietLag) {
      if (accX != 0 || accY != 0 || accWheel != 0) {
        resetAll();
      }
      noMotionQuietCount = 0;
    }
  }

  // Optional: verbose simulation logs when not in plotter mode
  if (simulationMode && !plotterMode) {
    if (hasOrbit) {
      debugPrintln("SIMULATION: Orbit motion RX=%d RY=%d", motion[RX], motion[RY]);
    } else if (hasPan) {
      debugPrintln("SIMULATION: Pan motion TX=%d TY=%d", motion[TX], motion[TY]);
    }
    if (hasZoom) {
      debugPrintln("SIMULATION: Zoom wheel=%d", motion[TZ]);
    }
    // raw inputs
    debugPrint("RAW inputs: ");
    for (int i = 0; i < DOF; i++) {
      debugPrint("ch%d abs=%d delta=%+d", i, absolute[i], raw[i]);
      if (i < DOF - 1) debugPrint(" | ");
    }
    debugPrintln("");
  }

  delay(DELAY);
}
