// Uno safety & motor slave for 4WD Green Line Follower Robot
// Wiring: ENA=D5, ENB=D6, IN1=D7, IN2=D8, IN3=D9, IN4=D10, ECHO=D11, TRIG=D12
//
// Serial Protocol (115200 baud, '\n'-terminated):
//   P                      -> PONG
//   M,<left>,<right>,<ms>  -> OK,M,<l>,<r>,<ms> | ERR,LATCHED | ERR,BAD_ARGS | ERR,BAD_PWM | ERR,BAD_DUR
//   S                      -> OK,S       (immediate stop)
//   E                      -> OK,ESTOP   (latched emergency stop until R)
//   R                      -> OK,RESET | ERR,RESET_BLOCKED (clears latch only if HC-SR04 is healthy & >= 20 cm)
//   D                      -> D,<cm>,<STATE>  (STATE: OK | FAULT_OBSTACLE | FAULT_SENSOR | FAULT_ESTOP)

#ifndef UNIT_TEST
#include <Arduino.h>
#endif

constexpr int ENA = 5;
constexpr int ENB = 6;
constexpr int IN1 = 7;
constexpr int IN2 = 8;
constexpr int IN3 = 9;
constexpr int IN4 = 10;
constexpr int ECHO = 11;
constexpr int TRIG = 12;

constexpr int LEFT_POLARITY = 1;    // Set -1 if left wheels spin backwards
constexpr int RIGHT_POLARITY = 1;   // Set -1 if right wheels spin backwards
constexpr int STOP_CM = 20;
constexpr int MAX_VALID_CM = 400;
constexpr int MAX_PWM_ABS = 175;    // Caps RMS voltage on 6V BO motors powered by 3S 18650 via L298N
constexpr unsigned long MAX_PULSE_MS = 500;
constexpr unsigned long PING_INTERVAL_MS = 60;
constexpr unsigned long ECHO_TIMEOUT_US = 25000;
constexpr byte OBSTACLE_HITS_REQ = 2;
constexpr byte SENSOR_FAULT_HITS_REQ = 3;
constexpr byte RX_BUF_SIZE = 48;

enum FaultState {
  FAULT_NONE = 0,
  FAULT_OBSTACLE = 1,
  FAULT_SENSOR = 2,
  FAULT_ESTOP = 3
};

unsigned long moveStart = 0;
unsigned long moveDur = 0;
unsigned long lastPing = 0;
bool moving = false;
bool discardingOverflow = false;
FaultState fault = FAULT_NONE;
int dist = -1;
byte obstacleHits = 0;
byte sensorFaultHits = 0;
char buf[RX_BUF_SIZE];
byte n = 0;

const char* faultName(FaultState f) {
  switch (f) {
    case FAULT_OBSTACLE: return "FAULT_OBSTACLE";
    case FAULT_SENSOR:   return "FAULT_SENSOR";
    case FAULT_ESTOP:    return "FAULT_ESTOP";
    default:             return "OK";
  }
}

void setMotor(int a, int b, int en, int spd) {
  spd = constrain(spd, -MAX_PWM_ABS, MAX_PWM_ABS);
  digitalWrite(a, spd > 0 ? HIGH : LOW);
  digitalWrite(b, spd < 0 ? HIGH : LOW);
  analogWrite(en, abs(spd));
}

void drive(int l, int r) {
  setMotor(IN1, IN2, ENA, l * LEFT_POLARITY);
  setMotor(IN3, IN4, ENB, r * RIGHT_POLARITY);
}

void stopMotors() {
  drive(0, 0);
  moving = false;
}

// Returns distance in cm, or -1 on missing echo / out-of-range fault (never fails open).
int readCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long d = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (d == 0) return -1;
  long cm = static_cast<long>((d * 343UL) / 20000UL);
  if (cm <= 0 || cm > MAX_VALID_CM) return -1;
  return static_cast<int>(cm);
}

bool parseStrictLong(const char* s, long* out) {
  if (!s || *s == '\0') return false;
  char* endp = nullptr;
  long val = strtol(s, &endp, 10);
  if (endp == s || *endp != '\0') return false;
  *out = val;
  return true;
}

void updateSafetyFromPing(int cm) {
  if (cm < 0) {
    if (sensorFaultHits < 10) sensorFaultHits++;
    obstacleHits = 0;
    dist = -1;
    if (sensorFaultHits >= SENSOR_FAULT_HITS_REQ) {
      fault = FAULT_SENSOR;
      stopMotors();
    }
    return;
  }

  sensorFaultHits = 0;
  dist = cm;
  if (cm < STOP_CM) {
    if (obstacleHits < 10) obstacleHits++;
    if (obstacleHits >= OBSTACLE_HITS_REQ) {
      fault = FAULT_OBSTACLE;
      stopMotors();
    }
  } else {
    obstacleHits = 0;
  }
}

void handleMoveCommand() {
  if (fault != FAULT_NONE) {
    stopMotors();
    Serial.print("ERR,LATCHED,");
    Serial.println(faultName(fault));
    return;
  }
  char* a = strtok(buf + 2, ",");
  char* b = strtok(nullptr, ",");
  char* c = strtok(nullptr, ",");
  char* extra = strtok(nullptr, ",");
  long l = 0;
  long r = 0;
  long dur = 0;
  if (!a || !b || !c || extra != nullptr ||
      !parseStrictLong(a, &l) || !parseStrictLong(b, &r) || !parseStrictLong(c, &dur)) {
    stopMotors();
    Serial.println("ERR,BAD_ARGS");
    return;
  }
  if (l < -255 || l > 255 || r < -255 || r > 255) {
    stopMotors();
    Serial.println("ERR,BAD_PWM");
    return;
  }
  if (dur <= 0 || static_cast<unsigned long>(dur) > MAX_PULSE_MS) {
    stopMotors();
    Serial.println("ERR,BAD_DUR");
    return;
  }
  moveStart = millis();
  moveDur = static_cast<unsigned long>(dur);
  moving = true;
  drive(static_cast<int>(l), static_cast<int>(r));
  Serial.print("OK,M,");
  Serial.print(constrain(static_cast<int>(l), -MAX_PWM_ABS, MAX_PWM_ABS));
  Serial.print(",");
  Serial.print(constrain(static_cast<int>(r), -MAX_PWM_ABS, MAX_PWM_ABS));
  Serial.print(",");
  Serial.println(dur);
}

void handleLine() {
  buf[n] = '\0';
  if (n == 0) return;

  if (buf[0] == 'P' && buf[1] == '\0') {
    Serial.println("PONG");
  } else if (buf[0] == 'S' && buf[1] == '\0') {
    stopMotors();
    Serial.println("OK,S");
  } else if (buf[0] == 'E' && buf[1] == '\0') {
    fault = FAULT_ESTOP;
    stopMotors();
    Serial.println("OK,ESTOP");
  } else if (buf[0] == 'R' && buf[1] == '\0') {
    int cm = readCm();
    dist = cm;
    if (cm >= STOP_CM) {
      fault = FAULT_NONE;
      obstacleHits = 0;
      sensorFaultHits = 0;
      Serial.println("OK,RESET");
    } else {
      stopMotors();
      Serial.println("ERR,RESET_BLOCKED");
    }
  } else if (buf[0] == 'D' && buf[1] == '\0') {
    Serial.print("D,");
    Serial.print(fault == FAULT_SENSOR ? -1 : dist);
    Serial.print(",");
    Serial.println(faultName(fault));
  } else if (buf[0] == 'M' && buf[1] == ',') {
    handleMoveCommand();
  } else {
    stopMotors();
    Serial.println("ERR,UNKNOWN");
  }
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  Serial.begin(115200);
  stopMotors();
}

void loop() {
  while (Serial.available()) {
    char ch = static_cast<char>(Serial.read());
    if (discardingOverflow) {
      if (ch == '\n') {
        discardingOverflow = false;
        n = 0;
      }
      continue;
    }
    if (ch == '\n') {
      handleLine();
      n = 0;
    } else if (ch != '\r') {
      if (n < sizeof(buf) - 1) {
        buf[n++] = ch;
      } else {
        stopMotors();
        n = 0;
        discardingOverflow = true;
        Serial.println("ERR,OVERFLOW");
      }
    }
  }
  unsigned long now = millis();
  if (now - lastPing >= PING_INTERVAL_MS) {
    lastPing = now;
    updateSafetyFromPing(readCm());
  }
  if (moving && (now - moveStart >= moveDur)) {
    stopMotors();
  }
}
