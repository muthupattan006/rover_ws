#include <Arduino.h>
#include <Wire.h>
// =====================================================================================
// mega_rover_bridge  -  Arduino Mega 2560 (v0.3.0)
// SINGLE-BOARD MOTOR BRIDGE + 4 ACTIVE ENCODERS + OPTIONAL MPU6050 IMU -> ROS 2 (USB)
//
// Hardware wiring (matches team Mega 2560 diagnostic sketch):
//   BTS7960 Motor Drivers (4 channels driven by 500 Hz software PWM in Timer1 ISR,
//   so pins without hardware PWM still get smooth proportional speed control!):
//     RF    : LPWM = D50 (PB3), RPWM = D52 (PB1)
//     RM_RR : LPWM = D46 (PL3), RPWM = D48 (PL1)
//     LF    : LPWM = D38 (PD7), RPWM = D40 (PG1)
//     LM_LR : LPWM = D42 (PL7), RPWM = D44 (PL5)
//
//   Active Encoders (Timer1 20 kHz quadrature polling; LM & RM disabled):
//     idx 0 LF (FL): A = D8  (PH5), B = D9  (PH6)   DIR_SIGN = +1
//     idx 1 LM (ML): DISABLED
//     idx 2 LR (RL): A = D12 (PB6), B = D13 (PB7)   DIR_SIGN = +1
//     idx 3 RF (FR): A = D2  (PE4), B = D3  (PE5)   DIR_SIGN = -1
//     idx 4 RM (MR): DISABLED
//     idx 5 RR (RR): A = D5  (PE3), B = D4  (PG5)   DIR_SIGN = -1
//
//   IMU (optional, NO magnetometer): I2C SDA = D20, SCL = D21
//
// ROS 2 SERIAL PROTOCOL (115200 baud, '\n'-terminated ASCII; matches esp32_protocol.py):
//   Pi -> Mega:
//     ?                 identify + start streaming -> "I mega_rover_bridge 0.3.0 encoders=4 imu=<who|none>"
//     P <left> <right>  proportional drive PWM permille (-1000..1000); arms 500 ms watchdog
//     S                 stop all motors immediately
//     C <s0> .. <s5>    extra encoder signs (+1/-1, order LF LM LR RF RM RR)
//     R                 reset encoder counters & diagnostics
//     D <duty> / A <d>  accepted for protocol compatibility (excavation not wired on Mega yet)
//   Mega -> Pi:
//     E <ms> <c0> .. <c5>                  cumulative counts, 50 Hz (while streaming)
//     U <ms> <ax> <ay> <az> <gx> <gy> <gz> raw MPU6050 accel(+-4g)/gyro(+-500dps), 50 Hz (if IMU ok)
//     I <text>   info / diagnostics        ! <text>   error
//
// Human diagnostic commands (Arduino IDE Serial Monitor, "Newline"):
//   FWD / F / FORWARD | BWD / B / BACKWARD | RT | LT | STOP
//   C (counts table) | R (reset) | T / CAL (10-turn CPR) | D / DIAG (detailed)
//   P (bare = raw A/B pin states) | L / LIVE (toggle stream) | HELP
// =====================================================================================

#define FW_NAME    "mega_rover_bridge"
#define FW_VERSION "0.3.0"

// ------------------------------------------------------------------ timing & safety
const unsigned long REPORT_MS      = 20;     // 50 Hz encoder telemetry
const unsigned long IMU_MS         = 20;     // 50 Hz IMU telemetry
const unsigned long CMD_TIMEOUT_MS = 500;    // stop ROS motors if P stops arriving
const uint8_t       IMU_ADDR       = 0x68;   // 0x69 if AD0 is high
const uint8_t       PWM_STEPS      = 40;     // 20 kHz / 40 = 500 Hz BTS7960 PWM

// ------------------------------------------------------------------ motor driver pins
const int RF_LPWM    = 50;  // PB3
const int RF_RPWM    = 52;  // PB1
const int RM_RR_LPWM = 46;  // PL3
const int RM_RR_RPWM = 48;  // PL1
const int LF_LPWM    = 38;  // PD7
const int LF_RPWM    = 40;  // PG1
const int LM_LR_LPWM = 42;  // PL7
const int LM_LR_RPWM = 44;  // PL5

const bool INV_RF    = false;
const bool INV_RM_RR = false;
const bool INV_LF    = false;
const bool INV_LM_LR = false;

const int16_t MANUAL_TEST_DUTY = 1000;       // duty for typed FWD/BWD/RT/LT (permille)

// Software PWM compare levels (0..PWM_STEPS), updated atomically by setMotorDuty()
volatile uint8_t pwmLevel[8] = {0};          // [0..1]=LF, [2..3]=LM_LR, [4..5]=RF, [6..7]=RM_RR
volatile uint8_t pwmTick = 0;

// ------------------------------------------------------------------ encoder config
const double CPR_MOTOR = 28.0;
const double GEAR_RATIO = 99.5;
const double CPR_WHEEL = CPR_MOTOR * GEAR_RATIO;   // 2786.0
const double WHEEL_DIAMETER_MM = 170.0;
const double WHEEL_CIRCUMFERENCE_MM = 3.14159265 * WHEEL_DIAMETER_MM;
const int    TEST_TURNS = 10;

const char*  WHEEL_NAMES[6] = { "LF", "LM", "LR", "RF", "RM", "RR" };
const int8_t DIR_SIGN[6]    = { +1, +1, +1, -1, -1, -1 };

volatile int32_t  encCount[6]       = {0};
volatile uint32_t encInvalid[6]     = {0};
volatile uint32_t encAEdges[6]      = {0};
volatile uint32_t encBEdges[6]      = {0};
volatile uint32_t encTransitions[6] = {0};
volatile uint8_t  lastState[6]      = {0};
int8_t extraSign[6] = { 1, 1, 1, 1, 1, 1 };

const int8_t QUAD_TABLE[16] = {
   0, -1, +1,  2,
  +1,  0,  2, -1,
  -1,  2,  0, +1,
   2, +1, -1,  0
};

unsigned long measurementStartMs = 0;
bool streaming = false;
bool liveStream = false;
bool manualDrive = false;
bool rosWatchdogArmed = false;
unsigned long lastCmdMs = 0;
unsigned long lastReportMs = 0;
unsigned long lastImuMs = 0;
unsigned long lastLivePrintMs = 0;

// ------------------------------------------------------------------ motor helpers
static inline uint8_t dutyToLevel(int16_t absDuty) {
  if (absDuty <= 0) return 0;
  if (absDuty >= 1000) return PWM_STEPS;
  uint32_t lvl = ((uint32_t)absDuty * PWM_STEPS + 500UL) / 1000UL;
  return (lvl > PWM_STEPS) ? PWM_STEPS : (uint8_t)lvl;
}

static inline void computeChannelLevels(int16_t duty, bool invert,
                                        uint8_t &lpwmOut, uint8_t &rpwmOut) {
  if (duty > 1000) duty = 1000;
  if (duty < -1000) duty = -1000;
  if (duty == 0) {
    lpwmOut = 0;
    rpwmOut = 0;
    return;
  }
  bool forward = (duty > 0);
  if (invert) forward = !forward;
  uint8_t lvl = dutyToLevel(duty > 0 ? duty : -duty);
  if (forward) {
    lpwmOut = lvl;
    rpwmOut = 0;
  } else {
    lpwmOut = 0;
    rpwmOut = lvl;
  }
}

void applyMotorDuties(int16_t leftDuty, int16_t rightDuty) {
  uint8_t l0, r0, l1, r1, l2, r2, l3, r3;
  computeChannelLevels(leftDuty,  INV_LF,    l0, r0);
  computeChannelLevels(leftDuty,  INV_LM_LR, l1, r1);
  computeChannelLevels(rightDuty, INV_RF,    l2, r2);
  computeChannelLevels(rightDuty, INV_RM_RR, l3, r3);

  noInterrupts();
  pwmLevel[0] = l0; pwmLevel[1] = r0;   // LF    (D38/D40)
  pwmLevel[2] = l1; pwmLevel[3] = r1;   // LM_LR (D42/D44)
  pwmLevel[4] = l2; pwmLevel[5] = r2;   // RF    (D50/D52)
  pwmLevel[6] = l3; pwmLevel[7] = r3;   // RM_RR (D46/D48)
  interrupts();
}

void stopMotorsSilent() {
  noInterrupts();
  for (uint8_t i = 0; i < 8; i++) pwmLevel[i] = 0;
  // Clear all 8 motor output bits immediately (leave input bits untouched)
  PORTD &= ~_BV(7);                        // D38 LF_LPWM
  PORTG &= ~_BV(1);                        // D40 LF_RPWM
  PORTL &= ~(_BV(7) | _BV(5) | _BV(3) | _BV(1));  // D42, D44, D46, D48
  PORTB &= ~(_BV(3) | _BV(1));             // D50, D52
  interrupts();
  manualDrive = false;
  rosWatchdogArmed = false;
}

void setupMotorPins() {
  pinMode(RF_LPWM, OUTPUT);    pinMode(RF_RPWM, OUTPUT);
  pinMode(RM_RR_LPWM, OUTPUT); pinMode(RM_RR_RPWM, OUTPUT);
  pinMode(LF_LPWM, OUTPUT);    pinMode(LF_RPWM, OUTPUT);
  pinMode(LM_LR_LPWM, OUTPUT); pinMode(LM_LR_RPWM, OUTPUT);
  stopMotorsSilent();
}

static inline void updateSoftwarePwm() {
  uint8_t t = pwmTick;
  // LF: D38 (PD7), D40 (PG1)
  if (t < pwmLevel[0]) PORTD |=  _BV(7); else PORTD &= ~_BV(7);
  if (t < pwmLevel[1]) PORTG |=  _BV(1); else PORTG &= ~_BV(1);
  // LM_LR: D42 (PL7), D44 (PL5)
  if (t < pwmLevel[2]) PORTL |=  _BV(7); else PORTL &= ~_BV(7);
  if (t < pwmLevel[3]) PORTL |=  _BV(5); else PORTL &= ~_BV(5);
  // RF: D50 (PB3), D52 (PB1)
  if (t < pwmLevel[4]) PORTB |=  _BV(3); else PORTB &= ~_BV(3);
  if (t < pwmLevel[5]) PORTB |=  _BV(1); else PORTB &= ~_BV(1);
  // RM_RR: D46 (PL3), D48 (PL1)
  if (t < pwmLevel[6]) PORTL |=  _BV(3); else PORTL &= ~_BV(3);
  if (t < pwmLevel[7]) PORTL |=  _BV(1); else PORTL &= ~_BV(1);

  t++;
  if (t >= PWM_STEPS) t = 0;
  pwmTick = t;
}

// ------------------------------------------------------------------ encoder polling
static inline void updateEncoder(uint8_t idx, uint8_t state) {
  uint8_t prev = lastState[idx];
  if (state == prev) return;

  uint8_t changedBits = prev ^ state;
  if (changedBits & 0x01) encAEdges[idx]++;
  if (changedBits & 0x02) encBEdges[idx]++;
  encTransitions[idx]++;

  int8_t step = QUAD_TABLE[(prev << 2) | state];
  if (step == 2) encInvalid[idx]++;
  else           encCount[idx] += step * DIR_SIGN[idx];

  lastState[idx] = state;
}

ISR(TIMER1_COMPA_vect) {
  // 1. Update 500 Hz software PWM across all 4 BTS7960 channels
  updateSoftwarePwm();

  // 2. Poll the 4 active quadrature encoders at 20 kHz
  uint8_t ph = PINH;
  uint8_t pb = PINB;
  uint8_t pe = PINE;
  uint8_t pg = PING;

  // LF: A = D8 (PH5), B = D9 (PH6)
  updateEncoder(0, ((ph >> 5) & 0x01) | (((ph >> 6) & 0x01) << 1));
  // LM: DISABLED
  // LR: A = D12 (PB6), B = D13 (PB7)
  updateEncoder(2, ((pb >> 6) & 0x01) | (((pb >> 7) & 0x01) << 1));
  // RF: A = D2 (PE4), B = D3 (PE5)
  updateEncoder(3, ((pe >> 4) & 0x01) | (((pe >> 5) & 0x01) << 1));
  // RM: DISABLED
  // RR: A = D5 (PE3), B = D4 (PG5)
  updateEncoder(5, ((pe >> 3) & 0x01) | (((pg >> 5) & 0x01) << 1));
}

void setupEncoders() {
  // Active encoders: LF(D8,D9), LR(D12,D13), RF(D2,D3), RR(A=D5,B=D4)
  pinMode(2, INPUT);  pinMode(3, INPUT);
  pinMode(4, INPUT);  pinMode(5, INPUT);
  pinMode(8, INPUT);  pinMode(9, INPUT);
  pinMode(12, INPUT); pinMode(13, INPUT);

  uint8_t ph = PINH, pb = PINB, pe = PINE, pg = PING;
  lastState[0] = ((ph >> 5) & 0x01) | (((ph >> 6) & 0x01) << 1);
  lastState[2] = ((pb >> 6) & 0x01) | (((pb >> 7) & 0x01) << 1);
  lastState[3] = ((pe >> 4) & 0x01) | (((pe >> 5) & 0x01) << 1);
  lastState[5] = ((pe >> 3) & 0x01) | (((pg >> 5) & 0x01) << 1);

  // Timer1 CTC mode = 20 kHz (16 MHz / (8 * (99 + 1)) = 20,000 Hz)
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A  = 99;
  TIFR1  = _BV(OCF1A);
  TIMSK1 = 0;
  TCCR1B |= (1 << WGM12) | (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);
  interrupts();

  measurementStartMs = millis();
}

void getSnapshot(int32_t countsOut[6], uint32_t invalidOut[6],
                 uint32_t aOut[6], uint32_t bOut[6], uint32_t transitionsOut[6]) {
  noInterrupts();
  for (uint8_t i = 0; i < 6; i++) {
    countsOut[i]      = encCount[i];
    invalidOut[i]     = encInvalid[i];
    aOut[i]           = encAEdges[i];
    bOut[i]           = encBEdges[i];
    transitionsOut[i] = encTransitions[i];
  }
  interrupts();
}

void resetEncoders(bool verbose) {
  noInterrupts();
  for (uint8_t i = 0; i < 6; i++) {
    encCount[i]       = 0;
    encInvalid[i]     = 0;
    encAEdges[i]      = 0;
    encBEdges[i]      = 0;
    encTransitions[i] = 0;
  }
  interrupts();
  measurementStartMs = millis();
  if (verbose) Serial.println(F("I All encoder counters reset."));
}

// ------------------------------------------------------------------ IMU (MPU6050 family, NO magnetometer)
uint8_t imuWho = 0;
bool imuOk = false;

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void setupImu() {
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);   // loose IMU wire must never stall motor/encoder loop
#endif
  uint8_t who = 0;
  imuOk = imuRead(0x75, &who, 1);
  imuWho = who;
  if (!imuOk) return;
  imuOk = imuWrite(0x6B, 0x01)       // wake up, PLL clock
       && imuWrite(0x1A, 0x03)       // DLPF ~44 Hz
       && imuWrite(0x19, 0x04)       // sample rate 1 kHz / 5 = 200 Hz
       && imuWrite(0x1B, 0x08)       // gyro +-500 dps (65.5 LSB/dps)
       && imuWrite(0x1C, 0x08);      // accel +-4 g (8192 LSB/g)
}

void reportImu(unsigned long now) {
  uint8_t b[14];
  if (!imuOk || !imuRead(0x3B, b, 14)) return;
  int16_t ax = (b[0] << 8) | b[1], ay = (b[2] << 8) | b[3], az = (b[4] << 8) | b[5];
  int16_t gx = (b[8] << 8) | b[9], gy = (b[10] << 8) | b[11], gz = (b[12] << 8) | b[13];
  Serial.print(F("U ")); Serial.print(now);
  Serial.print(' '); Serial.print(ax); Serial.print(' '); Serial.print(ay); Serial.print(' '); Serial.print(az);
  Serial.print(' '); Serial.print(gx); Serial.print(' '); Serial.print(gy); Serial.print(' '); Serial.println(gz);
}

// ------------------------------------------------------------------ human diagnostic helpers
void displayCounts() {
  int32_t counts[6]; uint32_t invalid[6], a[6], b[6], tr[6];
  getSnapshot(counts, invalid, a, b, tr);
  Serial.println(F("I Wheel | Counts | Revs | Dist(mm) | Invalid"));
  for (uint8_t i = 0; i < 6; i++) {
    if (i == 1 || i == 4) continue;
    int32_t signedCount = counts[i] * extraSign[i];
    double revs = (double)signedCount / CPR_WHEEL;
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | "));
    Serial.print(signedCount); Serial.print(F(" | "));
    Serial.print(revs, 4); Serial.print(F(" | "));
    Serial.print(revs * WHEEL_CIRCUMFERENCE_MM, 1); Serial.print(F(" | "));
    Serial.println(invalid[i]);
  }
}

void displayDiagnosis() {
  int32_t counts[6]; uint32_t invalid[6], a[6], b[6], tr[6];
  getSnapshot(counts, invalid, a, b, tr);
  double elapsedSeconds = (millis() - measurementStartMs) / 1000.0;
  if (elapsedSeconds <= 0.0) elapsedSeconds = 0.001;
  Serial.println(F("I ========== ENCODER DIAGNOSIS =========="));
  Serial.print(F("I Measurement time: ")); Serial.print(elapsedSeconds, 2); Serial.println(F(" s"));
  Serial.println(F("I Wheel | Counts | Counts/s | A Edges | B Edges | Invalid | Trans"));
  for (uint8_t i = 0; i < 6; i++) {
    if (i == 1 || i == 4) continue;
    int32_t signedCount = counts[i] * extraSign[i];
    double cps = fabs((double)signedCount) / elapsedSeconds;
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | "));
    Serial.print(signedCount); Serial.print(F(" | "));
    Serial.print(cps, 1); Serial.print(F(" | "));
    Serial.print(a[i]); Serial.print(F(" | "));
    Serial.print(b[i]); Serial.print(F(" | "));
    Serial.print(invalid[i]); Serial.print(F(" | "));
    Serial.println(tr[i]);
  }
}

void displayRawStates() {
  uint8_t ph = PINH, pb = PINB, pe = PINE, pg = PING;
  uint8_t state[6] = {0};
  state[0] = ((ph >> 5) & 1) | (((ph >> 6) & 1) << 1);
  state[2] = ((pb >> 6) & 1) | (((pb >> 7) & 1) << 1);
  state[3] = ((pe >> 4) & 1) | (((pe >> 5) & 1) << 1);
  state[5] = ((pe >> 3) & 1) | (((pg >> 5) & 1) << 1);
  Serial.println(F("I RAW ENCODER STATES (Wheel | A | B)"));
  for (uint8_t i = 0; i < 6; i++) {
    if (i == 1 || i == 4) continue;
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | "));
    Serial.print(state[i] & 1); Serial.print(F(" | "));
    Serial.println((state[i] >> 1) & 1);
  }
}

void calibrationResult() {
  int32_t counts[6]; uint32_t invalid[6], a[6], b[6], tr[6];
  getSnapshot(counts, invalid, a, b, tr);
  Serial.println(F("I === CALIBRATION RESULT ==="));
  for (uint8_t i = 0; i < 6; i++) {
    if (i == 1 || i == 4) continue;
    double measuredCpr = (double)labs(counts[i]) / TEST_TURNS;
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | CPR: "));
    Serial.print(measuredCpr, 2); Serial.print(F(" | Invalid: "));
    Serial.println(invalid[i]);
  }
}

void printLiveCounts() {
  int32_t counts[6]; uint32_t invalid[6], a[6], b[6], tr[6];
  getSnapshot(counts, invalid, a, b, tr);
  Serial.print(F("I LF:")); Serial.print(counts[0] * extraSign[0]);
  Serial.print(F(" LR:")); Serial.print(counts[2] * extraSign[2]);
  Serial.print(F(" | RF:")); Serial.print(counts[3] * extraSign[3]);
  Serial.print(F(" RR:")); Serial.println(counts[5] * extraSign[5]);
}

void identify() {
  Serial.print(F("I " FW_NAME " " FW_VERSION " encoders=4 imu="));
  if (imuOk) { Serial.print(F("0x")); Serial.println(imuWho, HEX); }
  else       { Serial.println(F("none")); }
}

void printHelp() {
  Serial.println(F("I ROS: ? | P <l> <r> | S | C <s0..s5> | R"));
  Serial.println(F("I Diag: FWD BWD RT LT STOP | C R T D P L HELP"));
}

// ------------------------------------------------------------------ command parser
char lineBuf[72];
uint8_t lineLen = 0;

void handleLine(char *raw) {
  // Trim leading spaces
  while (*raw == ' ' || *raw == '\t') raw++;
  size_t len = strlen(raw);
  while (len > 0 && (raw[len - 1] == ' ' || raw[len - 1] == '\t')) raw[--len] = 0;
  if (len == 0) return;

  // Tokenize uppercase command word + up to 6 integer args (non-destructive copy for word)
  char upper[72];
  for (size_t i = 0; i <= len && i < sizeof(upper); i++) {
    char c = raw[i];
    upper[i] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
  }

  char *tok = strtok(upper, " \t");
  if (!tok) return;
  long v[6] = {0};
  int n = 0;
  char *arg = strtok(NULL, " \t");
  while (arg && n < 6) {
    v[n++] = atol(arg);
    arg = strtok(NULL, " \t");
  }

  // ROS 2 handshake & motor bridge commands
  if (strcmp(tok, "?") == 0) {
    streaming = true;
    identify();
    return;
  }
  if (strcmp(tok, "P") == 0 && n == 2) {
    manualDrive = false;
    rosWatchdogArmed = true;
    lastCmdMs = millis();
    applyMotorDuties((int16_t)v[0], (int16_t)v[1]);
    return;
  }
  if (strcmp(tok, "S") == 0 || strcmp(tok, "STOP") == 0) {
    stopMotorsSilent();
    if (strcmp(tok, "STOP") == 0) Serial.println(F("I MOTORS: STOPPED"));
    return;
  }
  if (strcmp(tok, "D") == 0 && n == 1) {
    // Drum command accepted for protocol compatibility (excavation board separate)
    return;
  }
  if (strcmp(tok, "A") == 0 && n == 1) {
    // Actuator command accepted for protocol compatibility
    return;
  }
  if (strcmp(tok, "C") == 0 && n == 6) {
    for (uint8_t i = 0; i < 6; i++) extraSign[i] = (v[i] >= 0) ? 1 : -1;
    Serial.println(F("I signs set"));
    return;
  }
  if (strcmp(tok, "R") == 0 || strcmp(tok, "RESET") == 0) {
    resetEncoders(true);
    return;
  }

  // Human diagnostic commands (Arduino IDE Serial Monitor)
  if (strcmp(tok, "F") == 0 || strcmp(tok, "FWD") == 0 || strcmp(tok, "FORWARD") == 0) {
    rosWatchdogArmed = false;
    manualDrive = true;
    applyMotorDuties(MANUAL_TEST_DUTY, MANUAL_TEST_DUTY);
    Serial.println(F("I MOTORS: FORWARD"));
  } else if (strcmp(tok, "B") == 0 || strcmp(tok, "BWD") == 0 || strcmp(tok, "BACKWARD") == 0) {
    rosWatchdogArmed = false;
    manualDrive = true;
    applyMotorDuties(-MANUAL_TEST_DUTY, -MANUAL_TEST_DUTY);
    Serial.println(F("I MOTORS: BACKWARD"));
  } else if (strcmp(tok, "RT") == 0) {
    rosWatchdogArmed = false;
    manualDrive = true;
    applyMotorDuties(MANUAL_TEST_DUTY, -MANUAL_TEST_DUTY);
    Serial.println(F("I MOTORS: TURN RIGHT"));
  } else if (strcmp(tok, "LT") == 0) {
    rosWatchdogArmed = false;
    manualDrive = true;
    applyMotorDuties(-MANUAL_TEST_DUTY, MANUAL_TEST_DUTY);
    Serial.println(F("I MOTORS: TURN LEFT"));
  } else if (strcmp(tok, "C") == 0 || strcmp(tok, "COUNTS") == 0) {
    displayCounts();
  } else if (strcmp(tok, "T") == 0 || strcmp(tok, "CAL") == 0) {
    calibrationResult();
  } else if (strcmp(tok, "D") == 0 || strcmp(tok, "DIAG") == 0 || strcmp(tok, "DIAGNOSIS") == 0) {
    displayDiagnosis();
  } else if (strcmp(tok, "P") == 0 || strcmp(tok, "PINS") == 0) {
    displayRawStates();
  } else if (strcmp(tok, "L") == 0 || strcmp(tok, "LIVE") == 0) {
    liveStream = !liveStream;
    Serial.println(liveStream ? F("I LIVE COUNTS: ON") : F("I LIVE COUNTS: OFF"));
  } else if (strcmp(tok, "HELP") == 0 || strcmp(tok, "H") == 0) {
    printHelp();
  } else {
    Serial.println(F("! unknown command"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      lineBuf[lineLen] = 0;
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    } else {
      lineLen = 0;
      Serial.println(F("! line too long"));
    }
  }
}

// ------------------------------------------------------------------ main
void setup() {
  Serial.begin(115200);
  setupMotorPins();
  setupEncoders();
  setupImu();
  identify();
  printHelp();
}

void loop() {
  readSerial();
  unsigned long now = millis();

  // Safety watchdog for ROS P <left> <right> motor commands
  if (rosWatchdogArmed && !manualDrive && (now - lastCmdMs >= CMD_TIMEOUT_MS)) {
    stopMotorsSilent();
  }

  // ROS 2 50 Hz encoder telemetry (order: LF LM LR RF RM RR; LM/RM = 0)
  if (streaming && (now - lastReportMs >= REPORT_MS)) {
    lastReportMs = now;
    int32_t counts[6]; uint32_t invalid[6], a[6], b[6], tr[6];
    getSnapshot(counts, invalid, a, b, tr);
    Serial.print(F("E ")); Serial.print(now);
    for (uint8_t i = 0; i < 6; i++) {
      Serial.print(' ');
      Serial.print(counts[i] * extraSign[i]);
    }
    Serial.println();
  }

  // ROS 2 50 Hz raw MPU6050 accel+gyro (no magnetometer)
  if (streaming && imuOk && (now - lastImuMs >= IMU_MS)) {
    lastImuMs = now;
    reportImu(now);
  }

  // Optional human live counts print
  if (liveStream && (now - lastLivePrintMs >= 200)) {
    lastLivePrintMs = now;
    printLiveCounts();
  }
}
