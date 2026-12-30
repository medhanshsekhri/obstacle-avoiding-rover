// rover v9.7: v9.6 with one problem fixed: driving into the side wall after the turn.
//
// what the 29 Dec video showed: the turn stopped about 45 deg short. the rover saw the side wall
// across its front corner and tried its small turn, but that was a fixed 160 ms, which was too
// short to even move the wheels at 11.5 V. the next check just missed the wall, so it drove off at it.
//
// what changed from v9.6:
//   1. the small turn isn't timed any more. it keeps the sensor on that wall and turns until
//      the wall slides out of view, so a weaker battery only makes it slower, not shorter
//   2. it notices a wall across a front corner from further away (CORNER_NEAR 60 -> 75)
//   3. while driving it peeks further round (40 -> 60 deg) and more often, so it also notices
//      when it's running along the skirting. it steers off until the wall isn't close any more
//
// what it does:
//   1. drive dead straight until a wall is STOP_DIST away
//   2. stop, look right, look left, pick the side with more room (equal = either one)
//   3. spin that way until the walls slide out of view
//   4. check front-left and front-right. wall across its path? turn until it's out of the way
//   5. drive straight. if the front is quiet it peeks to the sides as it goes, and only
//      steers if a wall is actually close
//
// TUNE THESE, one at a time:
//   STOP_DIST      too close to the door -> 55, 60
//   RIGHT_TRIM     curves right -> 5      curves left -> 1, 0
//   ALIGN_MS       still points at the side wall after the turn -> 60, 100    turns past it -> 0
//
// SAFETY: motors shut off for good after MAX_RUN_MS, or if it stays stuck, and never go over
//         MAX_PWM. press reset on the Arduino to run again.
#include <Servo.h>

// ---------- pins ----------
const int BL_A = 8;   // back-left
const int BL_B = 9;
const int FL_A = 2;   // front-left
const int FL_B = 3;
const int FR_A = 4;   // front-right
const int FR_B = 7;
const int BR_A = 10;  // back-right
const int BR_B = 11;

const int LEFT_EN = 5;
const int RIGHT_EN = 6;

const int TRIG = 12;
const int ECHO = 13;
const int SERVO_PIN = A0;
// A1 stays unconnected: it's the random seed

// ---------- switches ----------
const bool USE_PEEK          = true;   // peek at the front corners while the front is quiet
const bool SENSOR_TEST_MODE  = false;  // true = motors off, prints distances (video test T1)

// ---------- speeds (0-255, stay at or under 150 on the lipo) ----------
const int CRUISE_SPEED = 85;    // open space            (v9.2: 110)
const int CREEP_SPEED = 80;     // near a wall. if it stalls or buzzes, 85
const int TURN_SPEED = 120;     // slower turns = less overshoot
const int MAX_PWM = 150;        // hard ceiling: nothing below can push the motors past this

// drift trim: curves RIGHT -> the right wheels are slower -> raise RIGHT_TRIM.
//             curves LEFT  -> lower RIGHT_TRIM (to 0), then raise LEFT_TRIM.
const int LEFT_TRIM = 0;
const int RIGHT_TRIM = 3;       // 0 ended up right, 5 ended up a bit left (28 Dec videos)

// ---------- distances (cm) ----------
const int SLOW_DIST = 90;        // wall this close -> creep
const int STOP_DIST = 50;        // wall this close -> stop and look    (v9.5: 45)
const int BACKUP_DIST = 20;      // only reverse if closer than this (too close to spin)
const int OPEN_DIST = 150;       // road ahead counts as open past this. MUST be more than the corridor
                                 // is wide, or it drives across it. box course: try 70
const int CORNER_NEAR = 75;      // after a turn: wall this close at a front corner = pointing at it
const int SIDE_WATCH = 70;       // while driving: wall this close -> keep watching that side
const int PEEK_NEAR = 40;        // while driving: wall this close to one side -> steer away

// ---------- timing (ms) ----------
const int PING_GAP = 30;              // gap between pings so old echoes die out
const int BRAKE_TIME = 100;           // active braking
const int BACKUP_TIME = 300;          // normal reverse
const int LOOK_MS_PER_10DEG = 25;     // SG90 ~60 deg per 0.1-0.15 s. side readings random? raise to 35
const int LOOK_MIN_MS = 120;

// ---------- turning ----------
const unsigned long MAX_SPIN_MS = 2000;  // give up spinning after this
const int DEAD_END_SPIN_MS = 300;     // walls both sides: ignore gaps in the echoes before this
const int PAST_WALL_MS = 0;           // keep spinning this long after the wall slides out of view
const int ALIGN_MS = 0;               // small turn: keep going this long after the wall is out of view
const unsigned long MAX_ALIGN_MS = 700;  // give up a small turn after this
const int MAX_TRIES = 5;              // turn, check, turn again... then just go

// ---------- peeking while driving ----------
const int CHECK_ANGLE = 35;           // front corners, checked standing still after a turn
const int PEEK_ANGLE = 60;            // where it peeks while driving
const unsigned long PEEK_EVERY = 50;  // ms of straight driving between peeks
const int PEEK_SWING_MS = 140;        // neck time for one peek swing
const int STEER_BOOST = 45;           // while steering off a wall: extra speed on the wall side
const int STEER_CUT = 20;             // ...and this much less on the other side
const unsigned long MAX_STEER_MS = 800;   // still close after this -> stop and turn away
const unsigned long MAX_QUIET_MS = 6000;  // front quiet for this long -> stop and look

// ---------- stuck escape ----------
const unsigned long MIN_PROGRESS_MS = 700; // driving forward less than this between stops = no progress
const int STUCK_COUNT = 3;                 // this many no-progress stops in a row = stuck
const int ESCAPE_BACKUP_TIME = 600;        // reverse further than normal

// ---------- safety shut-off ----------
const unsigned long MAX_RUN_MS = 60000;    // motors off for good after this. longer run? raise it
const int MAX_ESCAPES = 3;                 // stuck this many times in a row -> motors off for good

Servo neck;   // 0 = right, 90 = ahead, 180 = left
int neckAngle = 90;

// sensor filter
int pingBuf[3] = {0, 0, 0};
int pingPos = 0;

// progress / stuck tracking
bool driving = false;
unsigned long driveStart = 0;
int noProgressCount = 0;
bool lastTurnLeft = false;

// front gone quiet / peeking
unsigned long quietStart = 0;      // when the front went quiet (0 = it's seeing something)
unsigned long lastPeek = 0;
bool peekLeft = false;             // which side it peeks at next

int stopCount = 0;
int escapeCount = 0;
int escapesInRow = 0;

// ---------- logging ----------
// timestamp on every log line, so you can line the serial log up with the video
void logTime() {
  Serial.print("[");
  Serial.print(millis() / 1000.0, 1);
  Serial.print("s] ");
}

// ---------- speed ----------
// every speed goes through here, so MAX_PWM always holds
void setSides(int left, int right) {
  left = constrain(left, 0, MAX_PWM);
  right = constrain(right, 0, MAX_PWM);
  analogWrite(LEFT_EN, left);
  analogWrite(RIGHT_EN, right);
}

void setSpeed(int s) {
  setSides(s + LEFT_TRIM, s + RIGHT_TRIM);
}

// ---------- single motor ----------
void setMotor(int pinA, int pinB, bool fwd) {
  if (fwd) {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  } else {
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  }
}

void stopMotor(int pinA, int pinB) {
  digitalWrite(pinA, LOW);
  digitalWrite(pinB, LOW);
}

// both pins HIGH = the L298N shorts the motor = it brakes
void brakeMotor(int pinA, int pinB) {
  digitalWrite(pinA, HIGH);
  digitalWrite(pinB, HIGH);
}

// ---------- whole rover ----------
void forward() {
  setMotor(BL_A, BL_B, true);
  setMotor(FL_A, FL_B, true);
  setMotor(FR_A, FR_B, true);
  setMotor(BR_A, BR_B, true);
}

void backward() {
  setMotor(BL_A, BL_B, false);
  setMotor(FL_A, FL_B, false);
  setMotor(FR_A, FR_B, false);
  setMotor(BR_A, BR_B, false);
}

void turnRight() {
  setMotor(BL_A, BL_B, true);
  setMotor(FL_A, FL_B, true);
  setMotor(FR_A, FR_B, false);
  setMotor(BR_A, BR_B, false);
}

void turnLeft() {
  setMotor(BL_A, BL_B, false);
  setMotor(FL_A, FL_B, false);
  setMotor(FR_A, FR_B, true);
  setMotor(BR_A, BR_B, true);
}

void stopAll() {
  stopMotor(BL_A, BL_B);
  stopMotor(FL_A, FL_B);
  stopMotor(FR_A, FR_B);
  stopMotor(BR_A, BR_B);
}

// brake, then release. braking happens at whatever speed is set (gentle at creep).
// v9.1 forced the enable pins to 255 here: that dumped full shorting current
// through the L298N on every stop. removed.
void brakeAll() {
  brakeMotor(BL_A, BL_B);
  brakeMotor(FL_A, FL_B);
  brakeMotor(FR_A, FR_B);
  brakeMotor(BR_A, BR_B);
  delay(BRAKE_TIME);
  stopAll();
}

// motors off until someone presses reset
void shutDown(const char* why) {
  stopAll();
  analogWrite(LEFT_EN, 0);
  analogWrite(RIGHT_EN, 0);
  logTime();
  Serial.print("MOTORS OFF: ");
  Serial.println(why);
  while (true) {
    delay(1000);
  }
}

// ---------- sensor ----------
// one ping. no echo / bad reading = 0
int pingOnce() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  long duration = pulseIn(ECHO, HIGH, 30000);
  int distance = duration * 0.0343 / 2;

  if (distance == 0 || distance > 400) {
    return 0;
  }
  return distance;
}

int medianOf3(int a, int b, int c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// straight ahead: 0 = no echo.
// rolling median: one ping per call, answer = middle of the last 3.
// a single dropped or ghost echo gets outvoted, and it costs no extra time per loop.
int readAhead() {
  int d = pingOnce();
  pingBuf[pingPos] = d;
  pingPos = (pingPos + 1) % 3;
  return medianOf3(pingBuf[0], pingBuf[1], pingBuf[2]);
}

// refill the filter with fresh readings. call this while stopped, after any turn,
// or the old pre-turn readings would outvote the new view and it would stop again
void primeAhead() {
  for (int i = 0; i < 3; i++) {
    readAhead();
    delay(PING_GAP);
  }
}

void moveNeck(int angle) {
  int swing = abs(angle - neckAngle);
  if (swing == 0) return;
  neck.write(angle);
  neckAngle = angle;
  delay(max(LOOK_MIN_MS, swing * LOOK_MS_PER_10DEG / 10));
}

// turn the neck and measure. no echo = 400 = nothing in the way
int lookAt(int angle) {
  moveNeck(angle);
  int r[3];
  for (int i = 0; i < 3; i++) {
    r[i] = pingOnce();
    if (r[i] == 0) r[i] = 400;
    if (i < 2) delay(PING_GAP);
  }
  return medianOf3(r[0], r[1], r[2]);
}

void centreNeck() {
  moveNeck(90);
}

// ---------- turning ----------
void startSpin(bool goLeft) {
  setSpeed(TURN_SPEED);
  if (goLeft) {
    turnLeft();
  } else {
    turnRight();
  }
  lastTurnLeft = goLeft;
}

// spin until the walls slide out of view: 2 pings in a row with nothing inside OPEN_DIST.
// a timed turn can't do this job: the same 470 ms gave anything from 75 to 130 degrees.
void spinToOpen(bool goLeft, unsigned long minMs) {
  startSpin(goLeft);
  unsigned long start = millis();
  int openCount = 0;
  while (millis() - start < MAX_SPIN_MS) {
    delay(PING_GAP);
    int d = pingOnce();
    if (d == 0 || d > OPEN_DIST) {
      openCount++;
    } else {
      openCount = 0;
    }
    if (openCount >= 2 && millis() - start >= minMs) break;
  }
  delay(PAST_WALL_MS);
  brakeAll();
  logTime();
  Serial.print(goLeft ? "spun left " : "spun right ");
  Serial.println(millis() - start);
}

// there's a wall across one front corner: point the sensor at it and turn away until it's
// out of view. then the rover is roughly lined up with that wall.
// a set time can't do this: 160 ms moved it 20 deg one day and not at all the next.
void turnAwayFrom(bool wallOnLeft) {
  moveNeck(wallOnLeft ? 90 + CHECK_ANGLE : 90 - CHECK_ANGLE);
  startSpin(!wallOnLeft);
  unsigned long start = millis();
  while (millis() - start < MAX_ALIGN_MS) {
    delay(PING_GAP);
    int d = pingOnce();
    if (d == 0 || d > CORNER_NEAR) break;
  }
  delay(ALIGN_MS);
  brakeAll();
  logTime();
  Serial.print(wallOnLeft ? "eased right " : "eased left ");
  Serial.println(millis() - start);
  centreNeck();
}

// turn until the road is really open. "no echo ahead" isn't enough, because a wall at an
// angle gives no echo either, so it checks both front corners before it trusts it.
void turnToOpenRoad(bool goLeft, unsigned long minMs) {
  spinToOpen(goLeft, minMs);
  peekLeft = !goLeft;                     // the wall it turned away from

  for (int i = 0; i < MAX_TRIES; i++) {
    delay(120);
    int ahead = lookAt(90);
    int rightCorner = 400;
    int leftCorner = 400;
    if (ahead > OPEN_DIST) {
      rightCorner = lookAt(90 - CHECK_ANGLE);
      leftCorner  = lookAt(90 + CHECK_ANGLE);
      centreNeck();
    }

    logTime();
    Serial.print("check: ahead ");
    Serial.print(ahead);
    Serial.print("  right corner ");
    Serial.print(rightCorner);
    Serial.print("  left corner ");
    Serial.println(leftCorner);

    if (ahead <= OPEN_DIST) {
      spinToOpen(goLeft, 0);              // still facing a wall: carry on the same way
    } else if (rightCorner < CORNER_NEAR && leftCorner < CORNER_NEAR) {
      spinToOpen(goLeft, DEAD_END_SPIN_MS);   // walls on both corners = facing into a corner
    } else if (rightCorner < CORNER_NEAR) {
      turnAwayFrom(false);                // wall across the right corner
    } else if (leftCorner < CORNER_NEAR) {
      turnAwayFrom(true);                 // wall across the left corner
    } else {
      break;                              // open road
    }
  }

  // the old readings point the wrong way now. peek at the nearer wall first
  primeAhead();
  quietStart = 0;
  lastPeek = millis();
}

// ---------- peeking while driving ----------
// front is quiet: open road, or a wall at an angle? flick the neck to one side to find out,
// without stopping. if a wall is close, curve away from it, watching it the whole time,
// until it isn't close any more. returns true if that didn't work.
bool wallAtSide() {
  neck.write(peekLeft ? 90 + PEEK_ANGLE : 90 - PEEK_ANGLE);
  delay(PEEK_SWING_MS);
  int d = pingOnce();
  bool stillClose = false;

  if (d > 0 && d < PEEK_NEAR) {
    logTime();
    Serial.print(peekLeft ? "wall on left " : "wall on right ");
    Serial.println(d);

    // wall side faster, other side slower = curve away
    setSides(CRUISE_SPEED + LEFT_TRIM  + (peekLeft ? STEER_BOOST : -STEER_CUT),
             CRUISE_SPEED + RIGHT_TRIM + (peekLeft ? -STEER_CUT : STEER_BOOST));
    unsigned long start = millis();
    while (d > 0 && d < PEEK_NEAR) {
      if (millis() - start > MAX_STEER_MS) {
        stillClose = true;
        break;
      }
      delay(PING_GAP);
      d = pingOnce();
    }
    setSpeed(CRUISE_SPEED);
  }

  neck.write(90);
  if (!stillClose) {
    if (d == 0 || d > SIDE_WATCH) {
      peekLeft = !peekLeft;         // no wall there: the other side next time
    }
    delay(PEEK_SWING_MS);
  }
  lastPeek = millis();
  return stillClose;
}

// ---------- stuck escape ----------
void escape() {
  escapeCount++;
  escapesInRow++;
  if (escapesInRow > MAX_ESCAPES) {
    shutDown("still stuck");
  }
  logTime();
  Serial.print("STUCK -> escape #");
  Serial.println(escapeCount);

  setSpeed(CREEP_SPEED);
  backward();
  delay(ESCAPE_BACKUP_TIME);
  brakeAll();
  turnToOpenRoad(!lastTurnLeft, 0);   // the opposite way to last time
  noProgressCount = 0;
}

// ---------- setup ----------
void setup() {
  Serial.begin(9600);
  randomSeed(analogRead(A1));

  pinMode(BL_A, OUTPUT);
  pinMode(BL_B, OUTPUT);
  pinMode(FL_A, OUTPUT);
  pinMode(FL_B, OUTPUT);
  pinMode(FR_A, OUTPUT);
  pinMode(FR_B, OUTPUT);
  pinMode(BR_A, OUTPUT);
  pinMode(BR_B, OUTPUT);

  pinMode(LEFT_EN, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT);
  stopAll();
  setSpeed(CRUISE_SPEED);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  neck.attach(SERVO_PIN);
  neck.write(90);
  neckAngle = 90;
  delay(2000);
  primeAhead();

  Serial.println(SENSOR_TEST_MODE ? "SENSOR TEST MODE (motors off)" : "ready");
}

// ---------- main loop ----------
void loop() {
  // video test T1: hold a box at known distances, film the tape and the serial monitor
  if (SENSOR_TEST_MODE) {
    int raw = pingOnce();
    delay(PING_GAP);
    int filtered = readAhead();
    Serial.print("raw: ");
    Serial.print(raw);
    Serial.print("  filtered: ");
    Serial.println(filtered);
    delay(200);
    return;
  }

  if (millis() > MAX_RUN_MS) {
    shutDown("run time is up");
  }

  int ahead = readAhead();
  bool blocked = false;
  bool cornerHit = false;

  if (ahead > 0) {
    quietStart = 0;
    blocked = (ahead <= STOP_DIST);
  } else {
    if (quietStart == 0) quietStart = millis();
    if (USE_PEEK && driving && millis() - lastPeek > PEEK_EVERY) {
      cornerHit = wallAtSide();
    }
    blocked = cornerHit || (millis() - quietStart > MAX_QUIET_MS);
  }

  if (!blocked) {
    if (!driving) {
      driving = true;
      driveStart = millis();
    }
    setSpeed(ahead == 0 || ahead > SLOW_DIST ? CRUISE_SPEED : CREEP_SPEED);
    forward();
    delay(PING_GAP);
    return;
  }

  // ---- wall: stop ----
  brakeAll();
  unsigned long drove = driving ? millis() - driveStart : 0;
  driving = false;
  stopCount++;

  logTime();
  Serial.print("stop #");
  Serial.print(stopCount);
  Serial.print("  ahead ");
  Serial.print(ahead);
  Serial.print("cm  drove ");
  Serial.print(drove);
  Serial.println("ms");

  if (drove < MIN_PROGRESS_MS) {
    noProgressCount++;
  } else {
    noProgressCount = 0;
    escapesInRow = 0;
  }
  if (noProgressCount >= STUCK_COUNT) {
    escape();
    return;
  }

  // too close to spin? back up a bit first. (it rolls on after the brake, so measure again)
  primeAhead();
  ahead = readAhead();
  if (cornerHit || ahead < BACKUP_DIST) {
    setSpeed(CREEP_SPEED);
    backward();
    delay(BACKUP_TIME);
    brakeAll();
  }

  // wall on one front corner: it already knows which way is out
  if (cornerHit) {
    turnToOpenRoad(!peekLeft, 0);
    return;
  }

  // ---- look right, look left, pick the side with more room ----
  int right = lookAt(20);
  int left  = lookAt(160);
  centreNeck();

  bool goLeft = (left > right);
  if (abs(left - right) < 10) {
    goLeft = (random(2) == 0);      // about the same: either one
  }

  logTime();
  Serial.print("right: ");
  Serial.print(right);
  Serial.print("  left: ");
  Serial.print(left);
  Serial.println(goLeft ? "  -> going left" : "  -> going right");

  bool wallsBothSides = (right <= OPEN_DIST && left <= OPEN_DIST);
  turnToOpenRoad(goLeft, wallsBothSides ? DEAD_END_SPIN_MS : 0);
}
