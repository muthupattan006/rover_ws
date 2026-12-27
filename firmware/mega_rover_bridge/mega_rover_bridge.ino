#include <Arduino.h>
// =====================================================================================
// mega_rover_bridge  -  Arduino Mega 2560: wheel ENCODERS + IMU -> Raspberry Pi (USB serial)
//
// Motors are NOT on this board (they are on the ESP32, firmware/esp32_drive_bridge).
// Encoder part = the team's encoder code (Port K A8..A15: FL ML RL FR, Port B D10..D13: MR RR).
// IMU (when connected): I2C SDA = pin 20, SCL = pin 21 (A4/A5 are NOT I2C on a Mega).
// Wheel names are the CAD/URDF names (FL = wheel_front_left = DRUM end, left in the CAD).
//
// SERIAL PROTOCOL (ASCII lines ending '\n'; in the Arduino IDE monitor choose "Newline")
//  Pi -> Mega
//    ?                 identify + start streaming  -> "I mega_rover_bridge 0.2.0 encoders=6 imu=<who>"
//    S                 stop streaming nothing / accepted for compatibility (no motors here)
//    C <s0> .. <s5>    extra encoder signs +1/-1 (order FL ML RL FR MR RR), default all +1
//    R                 reset encoder counts
//    C / c             (human) counts table   t (human) calibration result (TEST_TURNS turns by hand)
//    L                 (human) toggle streaming  h  help
//  Mega -> Pi
//    E <ms> <c0> .. <c5>                  cumulative counts, every REPORT_MS (while streaming)
//    U <ms> <ax> <ay> <az> <gx> <gy> <gz> IMU raw int16 (accel +-4 g, gyro +-500 dps), every IMU_MS
//    I <text>   info          ! <text>   error
// =====================================================================================
#include <Wire.h>

#define FW_NAME    "mega_rover_bridge"
#define FW_VERSION "0.2.0"

// ------------------------------------------------------------------ settings
const unsigned long REPORT_MS      = 20;     // 50 Hz encoder report
const unsigned long IMU_MS         = 20;     // 50 Hz IMU
const uint8_t       IMU_ADDR       = 0x68;   // 0x69 if AD0 is high

// ------------------------------------------------------------------ encoders (team code)
const double CPR_MOTOR  = 28.0;
const double GEAR_RATIO = 99.5;
const double CPR_WHEEL  = CPR_MOTOR * GEAR_RATIO;   // 2786.0
const double WHEEL_DIAMETER_MM      = 170.0;
const double WHEEL_CIRCUMFERENCE_MM = 3.14159265 * WHEEL_DIAMETER_MM;
const int    TEST_TURNS = 10;

const char*  WHEEL_NAMES[6] = { "FL", "ML", "RL", "FR", "MR", "RR" };
const int8_t DIR_SIGN[6]    = { +1, +1, +1, -1, -1, -1 };   // flip +1/-1 if a wheel counts backwards

volatile int32_t  encCount[6]   = { 0, 0, 0, 0, 0, 0 };
volatile uint32_t encInvalid[6] = { 0, 0, 0, 0, 0, 0 };
volatile uint8_t  lastState[6]  = { 0, 0, 0, 0, 0, 0 };
int8_t extraSign[6] = { 1, 1, 1, 1, 1, 1 };

const int8_t QUAD_TABLE[16] = {
   0, -1, +1,  2,
  +1,  0,  2, -1,
  -1,  2,  0, +1,
   2, +1, -1,  0
};

static inline void updateEncoder(uint8_t idx, uint8_t state) {
  uint8_t prev = lastState[idx];
  if (state == prev) return;
  int8_t step = QUAD_TABLE[(prev << 2) | state];
  if (step == 2) encInvalid[idx]++;
  else           encCount[idx] += (step * DIR_SIGN[idx]);
  lastState[idx] = state;
}

ISR(PCINT2_vect) {               // Port K: A8..A15 (FL, ML, RL, FR)
  uint8_t pk = PINK;
  updateEncoder(0, (pk >> 0) & 0x03);
  updateEncoder(1, (pk >> 2) & 0x03);
  updateEncoder(2, (pk >> 4) & 0x03);
  updateEncoder(3, (pk >> 6) & 0x03);
}

ISR(PCINT0_vect) {               // Port B: D10..D13 (MR, RR)
  uint8_t pb = PINB;
  updateEncoder(4, (pb >> 4) & 0x03);
  updateEncoder(5, (pb >> 6) & 0x03);
}

void setupEncoders() {
  DDRK  &= ~0xFF;
  PORTK &= ~0xFF;   // use |= 0xFF if the encoders need internal pull-ups (open-collector)
  DDRB  &= ~0xF0;
  PORTB &= ~0xF0;   // use |= 0xF0 if the encoders need internal pull-ups
  uint8_t pk = PINK;
  lastState[0] = (pk >> 0) & 0x03;
  lastState[1] = (pk >> 2) & 0x03;
  lastState[2] = (pk >> 4) & 0x03;
  lastState[3] = (pk >> 6) & 0x03;
  uint8_t pb = PINB;
  lastState[4] = (pb >> 4) & 0x03;
  lastState[5] = (pb >> 6) & 0x03;
  PCMSK2 = 0xFF;
  PCMSK0 |= 0xF0;
  PCICR  |= (1 << PCIE2) | (1 << PCIE0);
}

void getSnapshot(int32_t countsOut[6], uint32_t invalidOut[6]) {
  noInterrupts();
  for (uint8_t i = 0; i < 6; i++) { countsOut[i] = encCount[i]; invalidOut[i] = encInvalid[i]; }
  interrupts();
}

void resetEncoders() {
  noInterrupts();
  for (uint8_t i = 0; i < 6; i++) { encCount[i] = 0; encInvalid[i] = 0; }
  interrupts();
}

// ------------------------------------------------------------------ IMU (MPU6050 family, no library)
uint8_t imuWho = 0;     // WHO_AM_I: 0x68 MPU6050, 0x70 MPU6500, 0x71 MPU9250, 0x73 MPU9255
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
  Wire.setWireTimeout(3000, true);   // a loose IMU wire must not freeze the motor loop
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

// ------------------------------------------------------------------ human helpers (Arduino IDE)
void displayCounts() {
  int32_t counts[6]; uint32_t invalid[6];
  getSnapshot(counts, invalid);
  Serial.println(F("I Wheel | Counts | Revs | Dist (mm) | Invalid"));
  for (uint8_t i = 0; i < 6; i++) {
    int32_t signedCount = counts[i] * extraSign[i];
    double revs = (double)signedCount / CPR_WHEEL;
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | "));
    Serial.print(signedCount); Serial.print(F(" | ")); Serial.print(revs, 4); Serial.print(F(" | "));
    Serial.print(revs * WHEEL_CIRCUMFERENCE_MM, 1); Serial.print(F(" | ")); Serial.println(invalid[i]);
  }
}

void calibrationResult() {
  int32_t counts[6]; uint32_t invalid[6];
  getSnapshot(counts, invalid);
  Serial.println(F("I === CALIBRATION RESULT (wheels turned TEST_TURNS times by hand) ==="));
  for (uint8_t i = 0; i < 6; i++) {
    Serial.print(F("I ")); Serial.print(WHEEL_NAMES[i]); Serial.print(F(" | CPR: "));
    Serial.print((double)labs(counts[i]) / TEST_TURNS, 2); Serial.print(F(" | Invalid: "));
    Serial.println(invalid[i]);
  }
}

void help() {
  Serial.println(F("I commands: ? R C<6 signs> | human: c t L h"));
}

// ------------------------------------------------------------------ command parsing
bool streaming = false;
unsigned long lastReportMs = 0, lastImuMs = 0;
char line[64];
uint8_t lineLen = 0;

void identify() {
  Serial.print(F("I " FW_NAME " " FW_VERSION " encoders=6 imu="));
  if (imuOk) { Serial.print(F("0x")); Serial.println(imuWho, HEX); } else Serial.println(F("none"));
}

void handleLine(char *s) {
  char cmd = s[0];
  char *args = s + 1;
  long v[6];
  int n = 0;
  char *tok = strtok(args, " \t");
  while (tok && n < 6) { v[n++] = atol(tok); tok = strtok(NULL, " \t"); }

  switch (cmd) {
    case '?': streaming = true; identify(); break;
    case 'S': case 'P': case 'D': case 'A': case 'G': case 'V': break;   // motor commands: not on this board
    case 'C':
      if (n == 0) { displayCounts(); break; }           // bare C = counts table (team habit)
      if (n != 6) { Serial.println(F("! C needs 6 signs")); break; }
      for (uint8_t i = 0; i < 6; i++) extraSign[i] = v[i] >= 0 ? 1 : -1;
      Serial.println(F("I signs set")); break;
    case 'R': case 'r': resetEncoders(); Serial.println(F("I counts reset")); break;
    case 'c': displayCounts(); break;
    case 't': case 'T': calibrationResult(); break;
    case 'L': case 'l': streaming = !streaming; break;
    case 'h': case 'H': help(); break;
    default: Serial.println(F("! unknown command")); break;
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[lineLen] = 0;
      if (lineLen) handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    } else {
      lineLen = 0;                                        // overlong line: drop it
      Serial.println(F("! line too long"));
    }
  }
}

// ------------------------------------------------------------------ main
void setup() {
  Serial.begin(115200);
  setupEncoders();
  setupImu();
  identify();
  help();
}

void loop() {
  readSerial();
  unsigned long now = millis();

  if (streaming && now - lastReportMs >= REPORT_MS) {
    lastReportMs = now;
    int32_t counts[6]; uint32_t invalid[6];
    getSnapshot(counts, invalid);
    Serial.print(F("E ")); Serial.print(now);
    for (uint8_t i = 0; i < 6; i++) { Serial.print(' '); Serial.print(counts[i] * extraSign[i]); }
    Serial.println();
  }

  if (streaming && now - lastImuMs >= IMU_MS) {
    lastImuMs = now;
    reportImu(now);
  }
}
