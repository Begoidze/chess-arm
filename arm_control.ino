/*
  Robotic Arm - Main Control
  Board : Arduino Nano  (commands come from Serial Monitor or the Raspberry Pi)
  Serial: 115200 baud, line ending "Newline"

  Joints / pins
    base         pin 2
    shoulder     pin 4  +  pin 3 (mirrored: pin 3 = 180 - angle + offset)
    upper elbow  pin 5
    elbow        pin 6
    wrist        pin 7
    grip         pin 8

  Commands  (full name or short letter, several per line move together)
    base 90           or  b 90
    shoulder 120      or  s 120
    upper 80          or  u 80
    elbow 60          or  e 60
    wrist 90          or  w 90
    grip 60           or  g 60
    b 90 s 120 e 60   -> move several joints at the same time
    2 90              -> raw pin numbers also work (3 or 4 = shoulder)
    open / close      -> gripper open / closed
    home              -> all joints to home pose
    yes               -> nod: shoulder 100, upper 90, wrist 95, then
                         upper 120<->60 x2 (faster), grip open/close nonstop
    no                -> shake: shoulder 100, upper 90, base 50 -> 130 once (slow), base back to 90
    stop              -> stop where it is, cancel a running yes / no
    over 3            -> the base runs 3 numbers past its target and comes back (0 = straight there)
    speed 40          -> joint speed in degrees per second (5-300)
                         (the grip ignores it: it always goes at the servo's full speed)
                         (max 2 servos move at once: power safety)
    load 3            -> allow 3 servos at once (1-7, shoulder counts 2)
                         (base is always capped at BASE_MAX_SPEED = 30)
                         (base runs "over" numbers past its target and comes back: gear play)
    status            -> print all angles
    off               -> release all servos (limp)
    on                -> power servos again at home pose

  Shoulder pair tuning (pins 3 + 4)
    pin3 off          -> release pin 3, only pin 4 drives (for testing)
    pin3 on           -> re-attach pin 3
    mirror inv        -> pin3 = 180 - angle  (default)
    mirror same       -> pin3 = angle        (if both turn the same way)
    offset -5         -> shift pin 3 by -5 deg to align the two servos

  Shoulder DEBUG (drive each servo by hand)
    r4 90             -> pin 4 only, to exactly 90
    r3 92             -> pin 3 only, to exactly 92
    pin4 off / on     -> release / re-attach pin 4
    calc              -> computes the offset from last r3 / r4 values

  Shoulder MATCH (sets + saves the offset, survives reset)
    3-90=4-100        -> pin 3 at 90 is the same position as pin 4 at 100
    4-100=3-90        -> same thing, other order
    match 90 100      -> same thing (pin3 angle, pin4 angle)

  Replies (easy for the Raspberry Pi to read)
    OK ...      command accepted, motion started
    DONE        all joints reached their targets
    ERR ...     something was wrong with the command
    POS ...     current angles (after status / DONE)

  >>> FILL IN THE CALIBRATION TABLE BELOW (min / max / home) <<<
  Angles outside min/max are clamped, so the arm can't hit itself.
*/

#include <Servo.h>
#include <EEPROM.h>

// ================= CALIBRATION =================
struct Joint {
  const char *name;
  const char *shortName;
  uint8_t pin;
  int minA;
  int maxA;
  int homeA;
};

// "home" is the chess REST pose (arm folded back, jaws closed): the arm goes there when the Arduino starts or
// resets and on the command "home". (It used to be base 90, shoulder 125, upper 150, elbow 83.)
//                name        short  pin  min  max  home
Joint joints[] = {
  { "base",     "b",   2,   0,  180,  92 },
  { "shoulder", "s",   4,  40,  160, 127 },
  { "upper",    "u",   5,  15,  150, 112 },
  { "elbow",    "e",   6,   0,  180, 160 },
  { "wrist",    "w",   7,   0,  180,  95 },   // 95 = wrist middle
  { "grip",     "g",   8,  45,  180,  85 },   // grip servo. Never below 45 (= open): wider, the jaws hit the pieces next door. Starts at 85: closed, not pressing
};
const int NJ = sizeof(joints) / sizeof(joints[0]);

// Shoulder mirror servo (pin 3). Its angle = 180 - shoulder + offset.
// If the two shoulder servos fight / buzz at the same pose, adjust the
// offset by a few degrees (+ or -) until both sit relaxed.
const uint8_t SHOULDER_INDEX      = 1;
const uint8_t SHOULDER_MIRROR_PIN = 3;
// Measured meeting point of the two shoulder servos: pin 4 at 90 = pin 3 at 100
const int     SH_MATCH_PIN4 = 90;
const int     SH_MATCH_PIN3 = 100;
int           SHOULDER_MIRROR_OFFSET = SH_MATCH_PIN3 - (180 - SH_MATCH_PIN4);  // = +10
bool          MIRROR_INVERT = true;   // true: pin3 = 180 - a, false: pin3 = a
bool          mirrorEnabled = true;   // false: pin 3 released, only pin 4 drives
int           last3 = -1;             // last raw angle sent to pin 3 (debug)
int           last4 = -1;             // last raw angle sent to pin 4 (debug)

// Wrist middle (straight) position
const int WRIST_MID = 95;

// Gripper presets
const int GRIP_OPEN   = 45;    // the widest the jaws ever go
// Closed with nothing in the jaws: no further than the jaws close on the thickest piece (the rook, 85), so that they
// never press against each other. A servo told to go further than its jaws can pushes with full force for as long
// as it stands there, and burns out. (The PC program sends its own number for each kind of piece.)
const int GRIP_CLOSED = 85;

// The grip does not follow the speed setting: it jumps straight to its target,
// so the servo closes at its own full speed and with its full force. The arm
// then counts as "moving" for the time the jaws need to get there.
const int GRIP_MS_PER_DEG = 3;       // jaw travel time, per degree
const int GRIP_MS_EXTRA   = 80;      // ... plus this
unsigned long gripBusyUntil = 0;

// Default speed (degrees per second)
float speedDps = 60.0;

// Base is heavy: it never moves faster than this, whatever the speed setting
const float BASE_MAX_SPEED = 30.0;   // deg/s
const int   BASE_INDEX     = 0;

// Power safety: the servo supply can't drive many servos at once (the Arduino
// resets / drops off USB). At most MAX_SERVO_LOAD servos move at the same
// time; the shoulder joint counts as 2 (pins 3 + 4). Others wait their turn.
// The shoulder alone (2) is always allowed, even if the limit is lower.
int         MAX_SERVO_LOAD = 2;        // change live with "load N" (1-7)

// Base gear gap (backlash): every base move overshoots by this many degrees
// in the direction of travel, then comes back to the requested angle.
// e.g. 90 -> 170 goes 90 -> 175 -> 170,  170 -> 90 goes 170 -> 85 -> 90
int         BASE_BACKLASH  = 3;      // "over 3" / "over 0" in a command line changes it: the PC program sends "over 0" with
                                     // the small steps of the arrow buttons (they go straight), and "over 3" with every other move
bool        baseOvershoot  = false;   // true while in the overshoot phase
int         baseFinal      = 90;      // real requested base angle
// ===============================================

Servo servo[NJ];
Servo shoulderMirror;

float cur[NJ];        // current angle (float for smooth motion)
int   tgt[NJ];        // target angle
bool  powered   = false;
bool  wasMoving = false;
unsigned long lastUpdate = 0;
const unsigned long UPDATE_MS = 20;

// ---------------- low level ----------------
int mirrorAngle(int a) {
  int base = MIRROR_INVERT ? 180 - a : a;
  return constrain(base + SHOULDER_MIRROR_OFFSET, 0, 180);
}

void writeJoint(int i, int a) {
  servo[i].write(a);
  if (i == SHOULDER_INDEX && mirrorEnabled) shoulderMirror.write(mirrorAngle(a));
}

// ---- shoulder settings saved in EEPROM (survive reset) ----
const int     EE_SH_ADDR  = 100;
const uint8_t EE_SH_MAGIC = 0xA8;   // changed: ignores old test offsets, uses SH_MATCH values

void saveShoulder() {
  EEPROM.update(EE_SH_ADDR, EE_SH_MAGIC);
  EEPROM.put(EE_SH_ADDR + 1, SHOULDER_MIRROR_OFFSET);
  EEPROM.update(EE_SH_ADDR + 3, MIRROR_INVERT ? 1 : 0);
}

void loadShoulder() {
  if (EEPROM.read(EE_SH_ADDR) != EE_SH_MAGIC) return;   // nothing saved yet
  int off;
  EEPROM.get(EE_SH_ADDR + 1, off);
  if (off >= -90 && off <= 90) SHOULDER_MIRROR_OFFSET = off;
  MIRROR_INVERT = EEPROM.read(EE_SH_ADDR + 3) != 0;
}

void refreshMirror() {
  if (powered && mirrorEnabled) {
    shoulderMirror.write(mirrorAngle((int)round(cur[SHOULDER_INDEX])));
  }
}

void powerOn() {
  if (powered) return;
  for (int i = 0; i < NJ; i++) {
    cur[i] = joints[i].homeA;
    tgt[i] = joints[i].homeA;
    servo[i].write(joints[i].homeA);          // set pulse before attach
    if (i == SHOULDER_INDEX) {
      servo[i].attach(joints[i].pin);         // attach both shoulder servos
      if (mirrorEnabled) {                    // back-to-back
        shoulderMirror.write(mirrorAngle(joints[i].homeA));
        shoulderMirror.attach(SHOULDER_MIRROR_PIN);
      }
    } else {
      servo[i].attach(joints[i].pin);
    }
    delay(150);                               // spread current spikes
  }
  powered = true;
}

void powerOff() {
  for (int i = 0; i < NJ; i++) servo[i].detach();
  shoulderMirror.detach();
  powered = false;
}

// ---------------- helpers ----------------
int findJoint(const String &tok) {
  for (int i = 0; i < NJ; i++) {
    if (tok == joints[i].name || tok == joints[i].shortName) return i;
  }
  if (tok.length() > 0 && isDigit(tok[0])) {
    int pin = tok.toInt();
    if (pin == SHOULDER_MIRROR_PIN) return SHOULDER_INDEX;
    for (int i = 0; i < NJ; i++) if (joints[i].pin == pin) return i;
  }
  return -1;
}

bool isNumber(const String &s) {
  if (s.length() == 0) return false;
  for (unsigned int k = 0; k < s.length(); k++) if (!isDigit(s[k])) return false;
  return true;
}

void setTarget(int i, int a) {
  int c = constrain(a, joints[i].minA, joints[i].maxA);
  if (c != a) {
    Serial.print(F("WARN ")); Serial.print(joints[i].name);
    Serial.print(F(" clamped to ")); Serial.println(c);
  }
  if (i == BASE_INDEX) {
    int now = (int)round(cur[i]);
    baseFinal = c;
    // The turntable has play. So the base runs BASE_BACKLASH numbers PAST its target and comes back, both ways:
    //  - going up   (10 -> 90): to 93, then back to 90;
    //  - going down (90 -> 10): to 7, then back to 10.
    if (c == now || BASE_BACKLASH <= 0) {
      tgt[i] = c;
      baseOvershoot = false;
    } else {
      int dir = (c > now) ? 1 : -1;
      int over = constrain(c + dir * BASE_BACKLASH, 0, 180);
      tgt[i] = over;
      baseOvershoot = (over != c);
    }
    return;
  }
  tgt[i] = c;
}

void printPos() {
  Serial.print(F("POS"));
  for (int i = 0; i < NJ; i++) {
    Serial.print(' '); Serial.print(joints[i].name);
    Serial.print(' '); Serial.print((int)round(cur[i]));
  }
  Serial.print(F(" | pin3 ")); Serial.print(mirrorAngle((int)round(cur[SHOULDER_INDEX])));
  Serial.println(powered ? F(" | ON") : F(" | OFF"));
}

void goHome() {
  for (int i = 0; i < NJ; i++) setTarget(i, joints[i].homeA);
}

// pin 3 at a3  ==  pin 4 at a4   ->  compute + save offset
void applyMatch(int a3, int a4) {
  a3 = constrain(a3, 0, 180);
  a4 = constrain(a4, 0, 180);
  int off = MIRROR_INVERT ? a3 - (180 - a4) : a3 - a4;
  SHOULDER_MIRROR_OFFSET = constrain(off, -90, 90);
  saveShoulder();
  refreshMirror();
  Serial.print(F("OK match pin3 ")); Serial.print(a3);
  Serial.print(F(" = pin4 "));       Serial.print(a4);
  Serial.print(F("  -> offset "));   Serial.print(SHOULDER_MIRROR_OFFSET);
  Serial.println(F(" (saved)"));
  printPos();
}

// parses lines like  "3-90=4-100"  or  "3 90 = 4 100"  or  "4 100 = 3 90"
void handleMatchLine(const String &line) {
  int nums[4];
  int count = 0;
  int pos = 0;
  while (pos < (int)line.length() && count < 4) {
    while (pos < (int)line.length() && !isDigit(line[pos])) pos++;
    if (pos >= (int)line.length()) break;
    int start = pos;
    while (pos < (int)line.length() && isDigit(line[pos])) pos++;
    nums[count++] = line.substring(start, pos).toInt();
  }
  if (count != 4) {
    Serial.println(F("ERR use: 3-90=4-100"));
    return;
  }
  if (nums[0] == 3 && nums[2] == 4)      applyMatch(nums[1], nums[3]);
  else if (nums[0] == 4 && nums[2] == 3) applyMatch(nums[3], nums[1]);
  else Serial.println(F("ERR match must be between pin 3 and pin 4, e.g. 3-90=4-100"));
}

// ---------------- sequences (gestures) ----------------
// Each step sets some joints (-1 = leave unchanged) and optionally a speed
// (0 = keep current). The next step starts only after every joint has
// reached the previous step's target. Speed is restored when it ends.
const int MAXQ = 24;
int   qStep[MAXQ][6];
float qSpeed[MAXQ];
int   qHead = 0, qTail = 0;
float savedSpeed = -1;   // speed before the gesture started
bool  gripOsc = false;    // true: gripper opens/closes nonstop during a gesture

bool queueEmpty() { return qHead == qTail; }

void restoreSpeed() {
  if (savedSpeed > 0) { speedDps = savedSpeed; savedSpeed = -1; }
}

void clearQueue() { qHead = qTail = 0; gripOsc = false; restoreSpeed(); }

void beginSequence() { clearQueue(); savedSpeed = speedDps; }

void queueStep(int b, int s, int u, int e, int w, int g, float spd) {
  int next = (qTail + 1) % MAXQ;
  if (next == qHead) { Serial.println(F("ERR sequence too long")); return; }
  qStep[qTail][0] = b; qStep[qTail][1] = s; qStep[qTail][2] = u;
  qStep[qTail][3] = e; qStep[qTail][4] = w; qStep[qTail][5] = g;
  qSpeed[qTail] = spd;
  qTail = next;
}

void startNextStep() {
  if (qSpeed[qHead] > 0) speedDps = qSpeed[qHead];
  for (int i = 0; i < NJ; i++) {
    if (qStep[qHead][i] >= 0) setTarget(i, qStep[qHead][i]);
  }
  qHead = (qHead + 1) % MAXQ;
}

// "yes": shoulder 100, upper 90, wrist 95 (middle), then upper nods 120 <-> 60
// twice (faster), then upper back to 90. The gripper opens/closes
// nonstop the whole time and ends closed.
const float GESTURE_SPEED      = 60;    // deg/s for the setup move
const float GESTURE_FAST_SPEED = 120;   // deg/s for the repeated swings

void gestureYes() {
  beginSequence();
  gripOsc = true;
  //         base shoulder upper elbow wrist grip  speed
  queueStep(  -1,  100,     90,   -1, WRIST_MID, -1,  GESTURE_SPEED);
  for (int r = 0; r < 2; r++) {
    queueStep(-1,   -1,    120,   -1,   -1,  -1,  GESTURE_FAST_SPEED);
    queueStep(-1,   -1,     60,   -1,   -1,  -1,  GESTURE_FAST_SPEED);
  }
  queueStep(  -1,   -1,     90,   -1,   -1,  -1,  GESTURE_FAST_SPEED);   // end: upper back to 90
}

// "no": shoulder 100 + upper 90, then base shakes 50 -> 130 once, slowly
// (base is capped at BASE_MAX_SPEED), ending back at base 90.
void gestureNo() {
  beginSequence();
  //         base shoulder upper elbow wrist grip  speed
  queueStep(  -1,  100,     90,   -1,   -1,  -1,  GESTURE_SPEED);
  queueStep(  50,   -1,     -1,   -1,   -1,  -1,  GESTURE_FAST_SPEED);
  queueStep( 130,   -1,     -1,   -1,   -1,  -1,  GESTURE_FAST_SPEED);
  queueStep(  90,   -1,     -1,   -1,   -1,  -1,  GESTURE_FAST_SPEED);
}

// ---------------- command parsing ----------------
void handleLine(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // "3-90=4-100" style match line
  if (line.indexOf('=') >= 0) { handleMatchLine(line); return; }

  // split into tokens
  String tok[24];
  int n = 0;
  int pos = 0;
  while (pos < (int)line.length() && n < 24) {
    while (pos < (int)line.length() && (line[pos] == ' ' || line[pos] == ',' || line[pos] == '\t')) pos++;
    if (pos >= (int)line.length()) break;
    int start = pos;
    while (pos < (int)line.length() && line[pos] != ' ' && line[pos] != ',' && line[pos] != '\t') pos++;
    tok[n++] = line.substring(start, pos);
  }

  bool moved = false;

  for (int k = 0; k < n; k++) {
    String t = tok[k];

    if (t == "yes")    { if (!powered) powerOn(); gestureYes(); moved = true; continue; }
    if (t == "no")     { if (!powered) powerOn(); gestureNo();  moved = true; continue; }
    if (t == "stop")   { clearQueue(); baseOvershoot = false; for (int i = 0; i < NJ; i++) tgt[i] = (int)round(cur[i]);
                         Serial.println(F("OK stop")); continue; }
    if (t == "home")   { if (!powered) powerOn(); clearQueue(); goHome(); moved = true; continue; }
    if (t == "open")   { if (!powered) powerOn(); clearQueue(); setTarget(NJ - 1, GRIP_OPEN);   moved = true; continue; }
    if (t == "close")  { if (!powered) powerOn(); clearQueue(); setTarget(NJ - 1, GRIP_CLOSED); moved = true; continue; }
    if (t == "status") { printPos(); continue; }
    if (t == "off")    { powerOff(); Serial.println(F("OK off")); continue; }
    if (t == "on")     { powerOn();  Serial.println(F("OK on"));  continue; }

    // ----- shoulder pair DEBUG: drive pin 3 / pin 4 separately -----
    if (t == "r4" || t == "r3") {
      if (!(k + 1 < n && isNumber(tok[k + 1]))) {
        Serial.println(F("ERR use: r4 90  or  r3 90"));
        continue;
      }
      if (!powered) powerOn();
      int a = constrain(tok[k + 1].toInt(), 0, 180);
      k++;
      if (t == "r4") {
        if (!servo[SHOULDER_INDEX].attached()) servo[SHOULDER_INDEX].attach(joints[SHOULDER_INDEX].pin);
        servo[SHOULDER_INDEX].write(a);
        cur[SHOULDER_INDEX] = a;       // keep motion engine in sync
        tgt[SHOULDER_INDEX] = a;
        last4 = a;
      } else {
        shoulderMirror.write(a);       // set pulse first, then attach
        if (!shoulderMirror.attached()) shoulderMirror.attach(SHOULDER_MIRROR_PIN);
        mirrorEnabled = true;
        last3 = a;
      }
      Serial.print(F("DEBUG pin4 "));
      if (servo[SHOULDER_INDEX].attached()) Serial.print(last4 < 0 ? (int)round(cur[SHOULDER_INDEX]) : last4);
      else Serial.print(F("OFF"));
      Serial.print(F("  pin3 "));
      if (shoulderMirror.attached()) Serial.println(last3 < 0 ? mirrorAngle((int)round(cur[SHOULDER_INDEX])) : last3);
      else Serial.println(F("OFF"));
      continue;
    }

    if (t == "pin4") {
      if (k + 1 < n && tok[k + 1] == "off") {
        servo[SHOULDER_INDEX].detach();
        k++;
        Serial.println(F("OK pin4 off (released)"));
      } else if (k + 1 < n && tok[k + 1] == "on") {
        servo[SHOULDER_INDEX].write((int)round(cur[SHOULDER_INDEX]));
        servo[SHOULDER_INDEX].attach(joints[SHOULDER_INDEX].pin);
        k++;
        Serial.println(F("OK pin4 on"));
      } else {
        Serial.println(F("ERR use: pin4 off | pin4 on"));
      }
      continue;
    }

    if (t == "match") {          // match <pin3 angle> <pin4 angle>
      if (k + 2 < n && isNumber(tok[k + 1]) && isNumber(tok[k + 2])) {
        applyMatch(tok[k + 1].toInt(), tok[k + 2].toInt());
        k += 2;
      } else {
        Serial.println(F("ERR use: match <pin3> <pin4>   e.g. match 90 100"));
      }
      continue;
    }

    if (t == "calc") {
      if (last3 < 0 || last4 < 0) {
        Serial.println(F("ERR send r4 <angle> and r3 <angle> first"));
        continue;
      }
      int offInv  = last3 - (180 - last4);
      int offSame = last3 - last4;
      Serial.print(F("CALC pin4 ")); Serial.print(last4);
      Serial.print(F(" pin3 "));     Serial.println(last3);
      Serial.print(F("  if mirror inv : offset ")); Serial.println(offInv);
      Serial.print(F("  if mirror same: offset ")); Serial.println(offSame);
      Serial.println(F("  apply with: mirror inv  then  offset <value>"));
      continue;
    }

    // ----- shoulder pair tuning -----
    if (t == "offset") {
      if (k + 1 < n) {
        SHOULDER_MIRROR_OFFSET = constrain(tok[k + 1].toInt(), -90, 90);
        k++;
        saveShoulder();
        refreshMirror();
        Serial.print(F("OK offset ")); Serial.println(SHOULDER_MIRROR_OFFSET);
        printPos();
      } else {
        Serial.println(F("ERR offset needs a number, e.g. offset -5"));
      }
      continue;
    }

    if (t == "mirror") {
      if (k + 1 < n && (tok[k + 1] == "inv" || tok[k + 1] == "same")) {
        MIRROR_INVERT = (tok[k + 1] == "inv");
        k++;
        saveShoulder();
        refreshMirror();
        Serial.println(MIRROR_INVERT ? F("OK mirror inv (pin3 = 180 - a)")
                                     : F("OK mirror same (pin3 = a)"));
        printPos();
      } else {
        Serial.println(F("ERR use: mirror inv | mirror same"));
      }
      continue;
    }

    if (t == "pin3") {
      if (k + 1 < n && tok[k + 1] == "off") {
        shoulderMirror.detach();
        mirrorEnabled = false;
        k++;
        Serial.println(F("OK pin3 off (only pin 4 drives shoulder)"));
      } else if (k + 1 < n && tok[k + 1] == "on") {
        mirrorEnabled = true;
        if (powered) {
          shoulderMirror.write(mirrorAngle((int)round(cur[SHOULDER_INDEX])));
          shoulderMirror.attach(SHOULDER_MIRROR_PIN);
        }
        k++;
        Serial.println(F("OK pin3 on"));
        printPos();
      } else {
        Serial.println(F("ERR use: pin3 off | pin3 on"));
      }
      continue;
    }

    if (t == "load") {               // max servos moving at once (power safety)
      if (k + 1 < n && isNumber(tok[k + 1])) {
        MAX_SERVO_LOAD = constrain(tok[k + 1].toInt(), 1, 7);
        k++;
        Serial.print(F("OK load ")); Serial.println(MAX_SERVO_LOAD);
      } else {
        Serial.println(F("ERR load needs a number, e.g. load 2"));
      }
      continue;
    }

    if (t == "over") {               // how far the base runs past its target before it comes back (0 = straight there)
      if (k + 1 < n && isNumber(tok[k + 1])) {
        BASE_BACKLASH = constrain(tok[k + 1].toInt(), 0, 10);
        k++;
        Serial.print(F("OK over ")); Serial.println(BASE_BACKLASH);
      } else {
        Serial.println(F("ERR over needs a number, e.g. over 3"));
      }
      continue;
    }

    if (t == "speed") {
      if (k + 1 < n && isNumber(tok[k + 1])) {
        speedDps = constrain(tok[k + 1].toInt(), 5, 300);
        k++;
        Serial.print(F("OK speed ")); Serial.println((int)speedDps);
      } else {
        Serial.println(F("ERR speed needs a number"));
      }
      continue;
    }

    int j = findJoint(t);
    if (j >= 0) {
      if (k + 1 < n && isNumber(tok[k + 1])) {
        if (!powered) powerOn();
        clearQueue(); setTarget(j, tok[k + 1].toInt());
        moved = true;
        k++;
      } else {
        Serial.print(F("ERR missing angle after ")); Serial.println(t);
      }
      continue;
    }

    Serial.print(F("ERR unknown ")); Serial.println(t);
  }

  if (moved) {
    Serial.print(F("OK"));
    for (int i = 0; i < NJ; i++) {
      Serial.print(' '); Serial.print(joints[i].shortName);
      Serial.print(' '); Serial.print(i == BASE_INDEX ? baseFinal : tgt[i]);
    }
    Serial.println();
    wasMoving = true;
  }
}

// ---------------- motion ----------------
void updateMotion() {
  unsigned long now = millis();
  if (now - lastUpdate < UPDATE_MS) return;
  float dt = (now - lastUpdate) / 1000.0;
  lastUpdate = now;
  if (!powered) return;

  float step = speedDps * dt;
  bool moving = false;
  const int GRIP = NJ - 1;
  int load = 0;                                     // servos moving this tick

  for (int i = 0; i < NJ; i++) {
    float diff = tgt[i] - cur[i];
    if (fabs(diff) > 0.01) {
      if (!(gripOsc && i == GRIP)) moving = true;   // oscillating grip doesn't count
      int w = (i == SHOULDER_INDEX) ? 2 : 1;        // shoulder = 2 servos
      if (load > 0 && load + w > MAX_SERVO_LOAD) continue;   // wait: power budget used up
      load += w;
      float st = step;
      if (i == BASE_INDEX) st = min(speedDps, BASE_MAX_SPEED) * dt;   // base always slow
      if (i == GRIP && !gripOsc) {                                    // grip: straight there, full speed
        st = fabs(diff);
        gripBusyUntil = now + (unsigned long)(st * GRIP_MS_PER_DEG) + GRIP_MS_EXTRA;
      }
      if (fabs(diff) <= st) cur[i] = tgt[i];
      else cur[i] += (diff > 0 ? st : -st);
      writeJoint(i, (int)round(cur[i]));
    }
  }

  if ((long)(gripBusyUntil - now) > 0) moving = true;   // the jaws are still on their way

  // base backlash: overshoot reached -> come back to the real target
  if (baseOvershoot && fabs(tgt[BASE_INDEX] - cur[BASE_INDEX]) <= 0.01) {
    tgt[BASE_INDEX] = baseFinal;
    baseOvershoot = false;
    moving = true;
  }

  // nonstop gripper: flip between open and closed every time it arrives
  if (gripOsc && fabs(tgt[GRIP] - cur[GRIP]) <= 0.01) {
    tgt[GRIP] = (tgt[GRIP] == GRIP_OPEN) ? GRIP_CLOSED : GRIP_OPEN;
  }

  if (!moving && !queueEmpty()) {   // previous step reached -> next step
    startNextStep();
    return;
  }

  if (!moving && gripOsc) {         // gesture finished -> stop gripper, end closed
    gripOsc = false;
    tgt[GRIP] = GRIP_CLOSED;
    return;
  }

  if (wasMoving && !moving) {
    wasMoving = false;
    restoreSpeed();
    Serial.println(F("DONE"));
    printPos();
  }
}

// ---------------- Arduino ----------------
String inBuf = "";

void setup() {
  Serial.begin(115200);
  loadShoulder();                  // saved match/offset from EEPROM, if any
  for (int i = 0; i < NJ; i++) {
    cur[i] = joints[i].homeA;
    tgt[i] = joints[i].homeA;
  }
  powerOn();                       // arm goes to home pose at startup
  lastUpdate = millis();
  Serial.println(F("READY"));
  printPos();
}

void loop() {
  // non-blocking serial read, so motion keeps running while typing
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inBuf.length() > 0) handleLine(inBuf);
      inBuf = "";
    } else if (inBuf.length() < 120) {
      inBuf += c;
    }
  }
  updateMotion();
}
