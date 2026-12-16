/*
  maze_car_esp32.ino  -  ESP32-WROOM-32 maze car

  - ESP32 is its own Wi-Fi access point (laptop connects to it)
  - UDP commands from the laptop:
        CMD,<seq>,DRIVE,<left>,<right>     (PWM -255..255)
        CMD,<seq>,STOP
        CMD,<seq>,SCAN                     (car should be stopped: servo looks left/right)
  - UDP telemetry back to the sender at ~10 Hz:
        TEL,<front_cm>,<left_cm>,<right_cm>,<finish>,<turn_done>,<ack_seq>
        (-1 = no reading)
  - Safety on the ESP32:
        * no packet for 300 ms            -> motors stop
        * front < FRONT_STOP_CM (4 cm)    -> FORWARD motion blocked (a crash backstop only; see note at FRONT_STOP_CM)
                                             (turning in place and reversing still allowed)
        * 5 bad ultrasonic reads in a row -> FORWARD motion blocked

  Library: ESP32Servo  (Library Manager -> "ESP32Servo")
  Works with ESP32 Arduino core 2.x and 3.x.
*/
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

// ---------- PINS ----------
const int ENA = 14, IN1 = 27, IN2 = 26;     // left motor
const int ENB = 32, IN3 = 25, IN4 = 33;     // right motor
const int TRIG = 5,  ECHO = 18;             // ultrasonic (ECHO needs a voltage divider, see notes)
const int SERVO_PIN = 13;
const int FINISH_PIN = -1;                  // set to an ADC/GPIO pin (e.g. 34) when you add the TCRT5000

// ---------- PWM ----------
const int PWM_FREQ = 1000;
const int PWM_RES  = 8;                     // 0-255
const int PWM_CH_A = 8;                     // channels only used on core 2.x (high 8-15 avoids the servo)
const int PWM_CH_B = 9;

// ---------- MOTOR TUNING ----------
const bool INVERT_LEFT  = false;            // flip if a wheel spins the wrong way
const bool INVERT_RIGHT = false;
const int  MIN_PWM = 0;                     // raise (e.g. 80) if motors hum but do not move at low values

// ---------- WI-FI / UDP ----------
const char* AP_SSID = "MazeCar";
const char* AP_PASS = "12345678";           // at least 8 characters
const uint16_t UDP_PORT = 4210;             // laptop sends to 192.168.4.1:4210

// ---------- SAFETY / TIMING ----------
const unsigned long FAILSAFE_MS   = 300;
const unsigned long SENSE_EVERY   = 60;     // ultrasonic period
const unsigned long TELEM_EVERY   = 100;    // 10 Hz
// Crash backstop only. The camera stops the car at each corner centre, where the front wall is only about
// half a cell away: the sensor reads (cell/2 - wall/2 - sensor_offset + CORNER_STOP_CM) there, e.g.
// 9 - 1 - 5 + 4 = 7 cm for an 18 cm cell. FRONT_STOP_CM must stay clearly BELOW that reading (HC-SR04 cannot
// measure under about 2 cm anyway). 15 cm would freeze the car about 13 cm before every corner.
const int  FRONT_STOP_CM = 4;
// Consecutive failed ultrasonic reads before forward motion is blocked (a dead sensor). Leaving the maze through
// the finish gap gives "no echo" for a moment, so this must allow about 1.5-2 s of it.
const int  MAX_BAD_READS = 30;

// ---------- SERVO ----------
const int SERVO_CENTER = 90;
const int SERVO_LEFT   = 170;               // swap with SERVO_RIGHT if left/right are mirrored
const int SERVO_RIGHT  = 10;
const int SERVO_SETTLE_MS = 350;

WiFiUDP udp;
Servo scanServo;

IPAddress clientIP;
uint16_t  clientPort = 0;
bool      haveClient = false;

int  targetL = 0, targetR = 0;
unsigned long lastCmdMs = 0;
long ackSeq = -1;

int frontCm = -1, leftCm = -1, rightCm = -1;
int badReads = 0;
bool turnDone = true;                       // the whole-maze laptop program ignores it; protocol says send 1

unsigned long lastSense = 0, lastTelem = 0;

// ================= motors =================
void pwmWrite(int pin, int channel, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void setMotor(int in_a, int in_b, int enPin, int ch, int value, bool invert) {
  if (invert) value = -value;
  value = constrain(value, -255, 255);
  int mag = abs(value);
  if (mag > 0 && mag < MIN_PWM) mag = MIN_PWM;
  if (value > 0)      { digitalWrite(in_a, HIGH); digitalWrite(in_b, LOW);  }
  else if (value < 0) { digitalWrite(in_a, LOW);  digitalWrite(in_b, HIGH); }
  else                { digitalWrite(in_a, LOW);  digitalWrite(in_b, LOW);  }
  pwmWrite(enPin, ch, mag);
}

void driveMotors(int l, int r) {
  setMotor(IN1, IN2, ENA, PWM_CH_A, l, INVERT_LEFT);
  setMotor(IN3, IN4, ENB, PWM_CH_B, r, INVERT_RIGHT);
}

void stopMotors() { driveMotors(0, 0); }

// Forward motion = both wheels forward (arcs and straight). In-place turns
// (one wheel negative) and reversing are never blocked.
bool isForward(int l, int r) { return l >= 0 && r >= 0 && (l + r) > 0; }

bool forwardBlocked() {
  if (badReads >= MAX_BAD_READS) return true;
  return frontCm > 0 && frontCm < FRONT_STOP_CM;
}

// ================= ultrasonic =================
int readDistanceCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 20000);   // 20 ms timeout ~ 3.4 m
  if (us == 0) return -1;
  int cm = (int)(us * 0.0343f / 2.0f + 0.5f);
  if (cm < 2 || cm > 400) return -1;
  return cm;
}

void senseFront() {
  int d = readDistanceCm();
  if (d < 0) {
    if (badReads < 100) badReads++;
    frontCm = -1;
  } else {
    badReads = 0;
    frontCm = d;
  }
}

// Median of 3 readings with the servo at the current angle
int readMedian3() {
  int v[3];
  for (int i = 0; i < 3; i++) { v[i] = readDistanceCm(); delay(30); }
  for (int i = 0; i < 2; i++)
    for (int j = i + 1; j < 3; j++)
      if (v[j] < v[i]) { int t = v[i]; v[i] = v[j]; v[j] = t; }
  return v[1];
}

void scanSides() {
  stopMotors();
  scanServo.write(SERVO_LEFT);
  delay(SERVO_SETTLE_MS);
  leftCm = readMedian3();
  scanServo.write(SERVO_RIGHT);
  delay(SERVO_SETTLE_MS * 2);
  rightCm = readMedian3();
  scanServo.write(SERVO_CENTER);
  delay(SERVO_SETTLE_MS);
}

// ================= finish sensor =================
int readFinish() {
  if (FINISH_PIN < 0) return 0;
  return digitalRead(FINISH_PIN) == LOW ? 1 : 0;   // adapt to your TCRT5000 board logic
}

// ================= UDP =================
void handlePacket(char* buf) {
  // CMD,<seq>,<TYPE>[,<left>,<right>]
  char* tok = strtok(buf, ",");
  if (!tok || strcmp(tok, "CMD") != 0) return;

  char* seqS = strtok(NULL, ",");
  char* type = strtok(NULL, ",");
  if (!seqS || !type) return;

  ackSeq = atol(seqS);
  lastCmdMs = millis();

  if (strcmp(type, "DRIVE") == 0) {
    char* a = strtok(NULL, ",");
    char* b = strtok(NULL, ",");
    if (!a || !b) return;
    targetL = constrain(atoi(a), -255, 255);
    targetR = constrain(atoi(b), -255, 255);
  } else if (strcmp(type, "STOP") == 0) {
    targetL = targetR = 0;
  } else if (strcmp(type, "SCAN") == 0) {
    targetL = targetR = 0;
    scanSides();
    lastCmdMs = millis();
  }
}

void sendTelemetry() {
  if (!haveClient) return;
  char msg[96];
  snprintf(msg, sizeof(msg), "TEL,%d,%d,%d,%d,%d,%ld",
           frontCm, leftCm, rightCm, readFinish(), turnDone ? 1 : 0, ackSeq);
  udp.beginPacket(clientIP, clientPort);
  udp.write((const uint8_t*)msg, strlen(msg));
  udp.endPacket();
}

// ================= setup / loop =================
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  if (FINISH_PIN >= 0) pinMode(FINISH_PIN, INPUT);
  digitalWrite(TRIG, LOW);

  // Servo first so it grabs its own LEDC channel
  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2400);
  scanServo.write(SERVO_CENTER);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES); ledcAttachPin(ENA, PWM_CH_A);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES); ledcAttachPin(ENB, PWM_CH_B);
#endif
  stopMotors();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(UDP_PORT);

  Serial.print("AP '"); Serial.print(AP_SSID); Serial.print("' IP: ");
  Serial.println(WiFi.softAPIP());          // normally 192.168.4.1
  Serial.print("UDP port "); Serial.println(UDP_PORT);

  lastCmdMs = millis();
}

void loop() {
  unsigned long now = millis();

  // 1) read every waiting packet (act on all of them)
  int size;
  while ((size = udp.parsePacket()) > 0) {
    char buf[96];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = 0;
    clientIP = udp.remoteIP();
    clientPort = udp.remotePort();
    haveClient = true;
    handlePacket(buf);
  }
  now = millis();

  // 2) sensors
  if (now - lastSense >= SENSE_EVERY) {
    lastSense = now;
    senseFront();
  }

  // 3) drive with safety checks
  int l = targetL, r = targetR;
  if (now - lastCmdMs > FAILSAFE_MS) {      // laptop silent -> stop
    l = r = 0;
    targetL = targetR = 0;
  }
  if (isForward(l, r) && forwardBlocked()) { // block forward only
    l = r = 0;
  }
  driveMotors(l, r);

  // 4) telemetry
  if (now - lastTelem >= TELEM_EVERY) {
    lastTelem = now;
    sendTelemetry();
  }
}
