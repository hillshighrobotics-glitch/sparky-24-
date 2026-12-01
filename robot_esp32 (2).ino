/*
  Robot Face – ESP32 controller (USB serial + Bluetooth LE + touch sensor)
  Works with robot-face.html (no Wi-Fi in this version)

  Commands (one per line over USB or Bluetooth):
    MOVE:<dir>:<speed>:<time_ms>[:<led>]
        dir   F forward | B backward | L turn left | R turn right | S stop
        speed 0-255
        time  ms to run, 0 = keep running until the next command (safety cut-off applies)
        led   1 = blink direction code on D2, 0 = a single blink per new move
    DRV:<left>:<right>:<time_ms>[:<led>]  each wheel -255..255 (used when several keys are held)
    PING      -> PONG
    LED:TEST  -> blinks D2 three times
    TEST      -> spins each wheel forward then back (wiring check)
    FLIP:L / FLIP:R / FLIP:T / FLIP:RESET -> reverse the left wheel, right wheel, left/right turning, or restore defaults (saved)

    TSTREAM:1 / TSTREAM:0 -> send the live touch value (TV:<value>:<idle>) twice a second

  Events sent TO the website:
    EVT:TOUCH:<value>     the touch wire on GPIO32 (T9) changed from its normal value
    (USB: printed line, Bluetooth: notification)

  LED on D2 (GPIO2):
    LED codes ON : forward = 1 blink, backward = 2, left = 3, right = 4, stop = 1 long blink
    LED codes OFF: one blink every time a new move starts (stop is silent)
    Touch detected: 5 fast blinks

  Works with Arduino-ESP32 core 2.x and 3.x.
*/

#include <Preferences.h>

#define USE_BLE  1

#if USE_BLE
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLEUtils.h>
  #include <BLE2902.h>
#endif

// ---------------- Bluetooth ----------------
const char* BLE_NAME = "RobotFace";
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // phone writes commands here
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP32 notifies events here

// ---------------- Pins ----------------
#define IN1 27
#define IN2 26
#define IN3 25
#define IN4 33
#define ENA 14
#define ENB 13          // MOVED from 32: GPIO32 is now the touch wire. Re-wire ENB to GPIO13.
const int PIN_LED = 2;  // D2

// ---------------- Touch sensor ----------------
const int  TOUCH_PIN      = 32;     // T9
const int  TOUCH_NORMAL   = 29;     // typical idle value (used if auto-calibration is off)
const int  TOUCH_DELTA    = 5;      // how far the value must move from normal to count as a touch
const bool TOUCH_AUTO_CAL = true;   // measure the idle value at boot (don't touch the wire while booting)
const unsigned long TOUCH_COOLDOWN_MS = 1500;
#define TOUCH_DEBUG 0               // 1 = print the raw value every 0.1 s on Serial (like your Scratch program)

// ---------------- Motor driver ----------------
// DRIVER_MODE 0 : L298N with ENA + ENB wired to the ESP32 (REMOVE the ENA/ENB jumpers)
// DRIVER_MODE 1 : ENA/ENB jumpers left ON, or driver without enable pins -> PWM on the IN pins
#define DRIVER_MODE 0
const int MIN_PWM  = 90;
const int PWM_FREQ = 1000;
const bool SWAP_LEFT  = true;
const bool SWAP_RIGHT = true;
const bool SWAP_TURN  = false;   // set true if pressing LEFT turns the robot right (e.g. your left wheel is on IN3/IN4)
// These are the START values. The website buttons "Flip left/right wheel" change them live and the ESP32 remembers.
bool swapL = SWAP_LEFT, swapR = SWAP_RIGHT, swapT = SWAP_TURN;
Preferences prefs;
void loadFlips() { prefs.begin("robot", false); swapL = prefs.getBool("swapL", SWAP_LEFT); swapR = prefs.getBool("swapR", SWAP_RIGHT); swapT = prefs.getBool("swapT", SWAP_TURN); }
void saveFlips() { prefs.putBool("swapL", swapL); prefs.putBool("swapR", swapR); prefs.putBool("swapT", swapT); }

// ---------------- Safety ----------------
const unsigned long HOLD_TIMEOUT_MS = 20000;
const unsigned long MAX_MOVE_MS     = 30000;

// ---------------- LED blink timing ----------------
const unsigned BLINK_ON_MS   = 130;
const unsigned BLINK_OFF_MS  = 170;
const unsigned BLINK_LONG_MS = 600;

// =====================================================================
//  PWM + motors
// =====================================================================
const int DRV_PINS[6] = { IN1, IN2, IN3, IN4, ENA, ENB };   // 0..3 = IN1..IN4, 4 = ENA, 5 = ENB

void pwmAttach(int i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(DRV_PINS[i], PWM_FREQ, 8);
#else
  ledcSetup(i, PWM_FREQ, 8);
  ledcAttachPin(DRV_PINS[i], i);
#endif
}
void pwmSet(int i, int v) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(DRV_PINS[i], v);
#else
  ledcWrite(i, v);
#endif
}

void motorsBegin() {
#if DRIVER_MODE == 0
  for (int i = 0; i < 4; i++) { pinMode(DRV_PINS[i], OUTPUT); digitalWrite(DRV_PINS[i], LOW); }
  pwmAttach(4); pwmAttach(5);
  pwmSet(4, 0); pwmSet(5, 0);
#else
  for (int i = 0; i < 4; i++) { pwmAttach(i); pwmSet(i, 0); }
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  digitalWrite(ENA, HIGH); digitalWrite(ENB, HIGH);
#endif
}

int duty(int speed) {
  if (speed <= 0) return 0;
  return map(constrain(speed, 1, 255), 1, 255, MIN_PWM, 255);
}

void setMotor(int side, int dir, int speed) {   // side 0 = left (IN1/IN2/ENA), 1 = right (IN3/IN4/ENB)
  bool swap = side == 0 ? swapL : swapR;
  if (swap) dir = -dir;
  int a = side * 2, b = side * 2 + 1;
  int d = dir == 0 ? 0 : duty(speed);
#if DRIVER_MODE == 0
  digitalWrite(DRV_PINS[a], dir > 0 ? HIGH : LOW);
  digitalWrite(DRV_PINS[b], dir < 0 ? HIGH : LOW);
  pwmSet(4 + side, d);
#else
  pwmSet(a, dir > 0 ? d : 0);
  pwmSet(b, dir < 0 ? d : 0);
#endif
}

void drive(char d, int speed) {
  if (swapT) { if (d == 'L') d = 'R'; else if (d == 'R') d = 'L'; }
  switch (d) {
    case 'F': setMotor(0,  1, speed); setMotor(1,  1, speed); break;
    case 'B': setMotor(0, -1, speed); setMotor(1, -1, speed); break;
    case 'L': setMotor(0, -1, speed); setMotor(1,  1, speed); break;
    case 'R': setMotor(0,  1, speed); setMotor(1, -1, speed); break;
    default:  setMotor(0,  0, 0);     setMotor(1,  0, 0);     break;
  }
}

void testMotors() {
  for (int side = 0; side < 2; side++) {
    for (int dir = 1; dir >= -1; dir -= 2) {
      Serial.print(side == 0 ? "LEFT (IN1/IN2/ENA) " : "RIGHT (IN3/IN4/ENB) ");
      Serial.println(dir > 0 ? "forward" : "backward");
      setMotor(side, dir, 255); delay(800);
      setMotor(side, 0, 0);     delay(300);
    }
  }
}

// =====================================================================
//  Non-blocking LED blinker
// =====================================================================
int pendingBlinks = 0;
unsigned blinkOnMs = BLINK_ON_MS, blinkOffMs = BLINK_OFF_MS;
bool ledOn = false;
unsigned long ledNext = 0;

void queueBlinks(int n, unsigned onMs = BLINK_ON_MS, unsigned offMs = BLINK_OFF_MS) {
  pendingBlinks = n;
  blinkOnMs = onMs;
  blinkOffMs = offMs;
  ledNext = 0;
}

void updateLed() {
  if (pendingBlinks <= 0 && !ledOn) return;
  unsigned long now = millis();
  if (now < ledNext) return;
  if (!ledOn && pendingBlinks > 0) {
    ledOn = true;
    digitalWrite(PIN_LED, HIGH);
    ledNext = now + blinkOnMs;
  } else if (ledOn) {
    ledOn = false;
    digitalWrite(PIN_LED, LOW);
    pendingBlinks--;
    ledNext = now + blinkOffMs;
  }
}

void signalDetection(char dir, bool codes) {
  if (codes) {
    switch (dir) {
      case 'F': queueBlinks(1); break;
      case 'B': queueBlinks(2); break;
      case 'L': queueBlinks(3); break;
      case 'R': queueBlinks(4); break;
      case 'S': queueBlinks(1, BLINK_LONG_MS); break;
    }
  } else if (dir != 'S') {
    queueBlinks(1);
  }
}

// =====================================================================
//  Events to the website (USB line, Bluetooth notify, Wi-Fi poll)
// =====================================================================
unsigned long eventSeq = 0;
String lastEvent = "";

#if USE_BLE
BLECharacteristic* bleTx = nullptr;
volatile bool bleConnected = false;
volatile bool bleDropped = false;
void bleSend(const String& s) {
  if (!bleConnected || !bleTx) return;
  bleTx->setValue((uint8_t*)s.c_str(), s.length());
  bleTx->notify();
}
#endif

void sendLine(const String& l) {                    // to USB, and to the phone if connected
  Serial.println(l);
#if USE_BLE
  bleSend(l + "\n");
#endif
}

void emitEvent(const String& e) {
  eventSeq++;
  lastEvent = e;
  sendLine("EVT:" + e);
}

// =====================================================================
//  Touch sensor on GPIO32 (T9)
// =====================================================================
float touchBase = TOUCH_NORMAL;
int touchHits = 0, touchRelease = 0;
bool touchActive = false;
bool touchStream = false;            // TSTREAM:1 -> send the live value twice a second (for testing)
unsigned long lastStream = 0;
unsigned long lastTouchSample = 0, lastTouchEvent = 0, lastTouchPrint = 0;

int readTouch() {
  long sum = 0;
  for (int i = 0; i < 3; i++) sum += touchRead(TOUCH_PIN);
  return (int)(sum / 3);
}

void touchBegin() {
  if (TOUCH_AUTO_CAL) {
    long sum = 0;
    for (int i = 0; i < 20; i++) { sum += touchRead(TOUCH_PIN); delay(20); }
    touchBase = sum / 20.0f;
  }
  Serial.print("Touch idle value: "); Serial.println((int)touchBase);
}

void updateTouch() {
  unsigned long now = millis();
  if (now - lastTouchSample < 30) return;
  lastTouchSample = now;
  int v = readTouch();
#if TOUCH_DEBUG
  if (now - lastTouchPrint >= 100) { lastTouchPrint = now; Serial.println(v); }
#endif
  if (touchStream && now - lastStream >= 400) { lastStream = now; sendLine("TV:" + String(v) + ":" + String((int)touchBase)); }
  float diff = fabsf((float)v - touchBase);       // works whether touching lowers or raises the value
  if (!touchActive) {
    if (diff > TOUCH_DELTA) {
      if (++touchHits >= 2) {                      // 2 readings in a row = a real touch
        touchActive = true; touchHits = 0;
        if (now - lastTouchEvent >= TOUCH_COOLDOWN_MS) {
          lastTouchEvent = now;
          emitEvent("TOUCH:" + String(v));
          queueBlinks(5, 60, 70);
        }
      }
    } else {
      touchHits = 0;
      touchBase += ((float)v - touchBase) / 64.0f; // follow slow drift
    }
  } else {
    if (diff < TOUCH_DELTA / 2.0f) { if (++touchRelease >= 5) { touchActive = false; touchRelease = 0; } }
    else touchRelease = 0;
  }
}

// =====================================================================
//  Command handling
// =====================================================================
char lastDir = 'S';
unsigned long moveEndsAt = 0;
unsigned long holdSince = 0;

String field(const String& s, int n) {
  int start = 0;
  for (int i = 0; i < n; i++) { start = s.indexOf(':', start); if (start < 0) return ""; start++; }
  int end = s.indexOf(':', start);
  return end < 0 ? s.substring(start) : s.substring(start, end);
}

String handleCommand(String c) {
  c.trim();
  if (c.length() == 0) return "EMPTY";
  if (c == "PING") return "PONG";
  if (c == "LED:TEST") { queueBlinks(3); return "OK"; }
  if (c == "TEST") { testMotors(); return "OK"; }
  if (c.startsWith("FLIP:")) {                       // FLIP:L  FLIP:R  FLIP:T  FLIP:RESET  (saved on the ESP32)
    drive('S', 0);
    char w = c.length() > 5 ? toupper(c[5]) : ' ';
    if (c.endsWith("RESET")) { swapL = SWAP_LEFT; swapR = SWAP_RIGHT; swapT = SWAP_TURN; }
    else if (w == 'L') swapL = !swapL;
    else if (w == 'R') swapR = !swapR;
    else if (w == 'T') swapT = !swapT;
    else return "UNKNOWN";
    saveFlips();
    queueBlinks(2);
    return "OK";
  }
  if (c.startsWith("TSTREAM:")) { touchStream = c.endsWith("1"); return "OK"; }

  if (c.startsWith("DRV:")) {                        // DRV:<left>:<right>:<time_ms>[:<led>]  each wheel -255..255 (several keys held at once)
    int l = constrain((int)field(c, 1).toInt(), -255, 255);
    int r = constrain((int)field(c, 2).toInt(), -255, 255);
    unsigned long time = (unsigned long)max(0L, (long)field(c, 3).toInt());
    String ledf = field(c, 4);
    bool codes = ledf == "1";
    bool silent = ledf == "2";                       // 2 = no LED blinking (used by freeroam, which switches wheels many times a second)
    if (swapT) { int t = l; l = r; r = t; }
    char dir = (l == 0 && r == 0) ? 'S' : (l > 0 && r > 0) ? 'F' : (l < 0 && r < 0) ? 'B' : (l < r) ? 'L' : 'R';
    if (dir != lastDir && !silent) signalDetection(dir, codes);
    lastDir = dir;
    setMotor(0, l > 0 ? 1 : (l < 0 ? -1 : 0), abs(l));
    setMotor(1, r > 0 ? 1 : (r < 0 ? -1 : 0), abs(r));
    if (dir == 'S') { moveEndsAt = 0; holdSince = 0; }
    else if (time > 0) { moveEndsAt = millis() + min(time, MAX_MOVE_MS); holdSince = 0; }
    else { moveEndsAt = 0; holdSince = millis(); }
    return "OK";
  }

  if (c.startsWith("MOVE:")) {
    String ds = field(c, 1);
    char dir = ds.length() ? toupper(ds[0]) : 'S';
    if (dir != 'F' && dir != 'B' && dir != 'L' && dir != 'R') dir = 'S';
    int speed = constrain(field(c, 2).toInt(), 0, 255);
    unsigned long time = (unsigned long)max(0L, (long)field(c, 3).toInt());
    bool codes = field(c, 4) == "1";

    if (dir != lastDir) signalDetection(dir, codes);
    lastDir = dir;

    drive(dir, speed);
    if (dir == 'S') { moveEndsAt = 0; holdSince = 0; }
    else if (time > 0) { moveEndsAt = millis() + min(time, MAX_MOVE_MS); holdSince = 0; }
    else { moveEndsAt = 0; holdSince = millis(); }
    return "OK";
  }
  return "UNKNOWN";
}

void stopNow() { drive('S', 0); lastDir = 'S'; moveEndsAt = 0; holdSince = 0; }

// =====================================================================
//  Wi-Fi / HTTP
// =====================================================================

// =====================================================================
//  Bluetooth LE (Nordic UART style: phone writes commands, ESP32 notifies events)
// =====================================================================
#if USE_BLE
#define BLE_Q 6
String bleQueue[BLE_Q];
volatile int bqHead = 0, bqTail = 0;
void blePush(const String& s) {
  int n = (bqHead + 1) % BLE_Q;
  if (n == bqTail) return;                          // queue full, drop
  bleQueue[bqHead] = s;
  bqHead = n;
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) { bleConnected = true; Serial.println("BLE: phone/PC connected"); }
  void onDisconnect(BLEServer*) { bleConnected = false; bleDropped = true; }
};

class RxCb : public BLECharacteristicCallbacks {
  String buf;
  void onWrite(BLECharacteristic* c) {
    auto v = c->getValue();
    buf += String(v.c_str());
    int i;
    while ((i = buf.indexOf('\n')) >= 0) {
      String line = buf.substring(0, i);
      buf.remove(0, i + 1);
      line.trim();
      if (line.length()) blePush(line);
    }
    if (buf.length() > 60) buf = "";
  }
};

void bleBegin() {
  BLEDevice::init(BLE_NAME);
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new ServerCb());
  BLEService* svc = srv->createService(NUS_SERVICE);
  bleTx = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Serial.print("Bluetooth: "); Serial.println(BLE_NAME);
}

void bleLoop() {
  while (bqTail != bqHead) {
    String c = bleQueue[bqTail];
    bqTail = (bqTail + 1) % BLE_Q;
    String r = handleCommand(c);
    if (!c.startsWith("MOVE:")) bleSend("RES:" + r + "\n");
  }
  if (bleDropped) {                                 // phone disconnected: stop the robot, advertise again
    bleDropped = false;
    Serial.println("BLE: disconnected, advertising again");
    stopNow();
    BLEDevice::startAdvertising();
  }
}
#endif

// =====================================================================
//  USB serial
// =====================================================================
String serialBuf;
void readSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialBuf.length()) { Serial.println(handleCommand(serialBuf)); serialBuf = ""; }
    } else if (serialBuf.length() < 80) {
      serialBuf += ch;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  loadFlips();
  motorsBegin();
  stopNow();
  touchBegin();
#if USE_BLE
  bleBegin();
#endif
  queueBlinks(2);   // "I'm alive"
}

void loop() {
#if USE_BLE
  bleLoop();
#endif
  readSerial();
  updateTouch();
  updateLed();

  unsigned long now = millis();
  if (moveEndsAt && (long)(now - moveEndsAt) >= 0) stopNow();
  if (holdSince && now - holdSince > HOLD_TIMEOUT_MS) stopNow();
}
