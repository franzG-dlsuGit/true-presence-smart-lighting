/*
- Project: True Presence Smart Lighting System (Group 6)
- Board 1: Arduino Uno Edge FSM Controller (Meets R1-R4, R6-R8, R11-R12)
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Keypad.h>
#include <SoftwareSerial.h>

// --- Relay Polarity (Active-LOW for physical 5V relay modules) ---
#define RELAY_ON  LOW
#define RELAY_OFF HIGH

// --- Pin Definitions ---
#define PIN_LDR        A0
#define PIN_TEMP       A1
#define PIN_UART_RX    A2
#define PIN_UART_TX    A3
#define PIN_DOOR_SW    10
#define PIN_FAULT_SW   11
#define PIN_RELAY      12
#define PIN_STATUS_LED 13

// --- Calibration & Signal Conditioning Constants (R3) ---
#define FILTER_WIN     8
#define TARGET_US      50000UL   // 50 ms = 20 Hz Timer1 sampling period (R4)
const float TEMP_GAIN   = 1.00;
const float TEMP_OFFSET = 0.00;
const float LUX_MAX     = 1000.0;

// --- FSM States (R8) ---
enum SystemState {
  STATE_IDLE,
  STATE_OCCUPIED,
  STATE_OVERRIDE,
  STATE_FAULT
};

SystemState currentState = STATE_IDLE;
SystemState lastReportedState = STATE_IDLE;
String faultReason = "NONE";

// --- I2C LCD (0x27) & 4x4 Keypad (R7) ---
LiquidCrystal_I2C lcd(0x27, 16, 2);

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
byte rowPins[ROWS] = {9, 8, 7, 6};
byte colPins[COLS] = {5, 4, 3, 2};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// --- UART Bridge to ESP32-S3 (R1) ---
SoftwareSerial espSerial(PIN_UART_RX, PIN_UART_TX);

// --- Control Parameters with Hysteresis (R6) ---
float tempThreshold = 28.0;
const int LIGHT_ON_PCT  = 45;    // Turn ON when Light < 45%
const int LIGHT_OFF_PCT = 50;    // Turn OFF when Light > 50% (5% hysteresis)
const float TEMP_HYST   = 1.0;   // Turn OFF when Temp < (Threshold - 1.0C)
const unsigned long EXIT_GRACE_MS = 3000;

bool manualOverride = false;
bool simActuatorFault = false;
bool editMode = false;
String editBuffer = "";
String editBanner = "";
unsigned long editBannerUntil = 0;

unsigned long exitTimerStart = 0;
bool exitTimerRunning = false;
unsigned long lastLcdUpdate = 0;
unsigned long lastTelemetryUpdate = 0;
unsigned long lastFaultBlink = 0;
bool faultLedState = false;

String usbCmdBuffer = "";
String espCmdBuffer = "";

// --- Moving Average Buffers (R3) ---
int ldrBuf[FILTER_WIN];
int tempBuf[FILTER_WIN];
byte bufIdx = 0;
bool bufFilled = false;

// --- Timer1 ISR Flag & Jitter Tracking (R4) ---
volatile bool sampleDue = false;
unsigned long lastSampleMicros = 0;
unsigned long actualPeriodUs = TARGET_US;
long jitterUs = 0;

ISR(TIMER1_COMPA_vect) {
  sampleDue = true;
}

void setupTimer1_50ms() {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  // 16 MHz / 64 prescaler = 250,000 Hz -> 12,500 ticks = 50 ms
  OCR1A = 12499;
  TCCR1B |= (1 << WGM12);               // CTC mode
  TCCR1B |= (1 << CS11) | (1 << CS10);  // Prescaler 64
  TIMSK1 |= (1 << OCIE1A);              // Enable compare interrupt
  interrupts();
}

const char* stateToString(SystemState s) {
  switch (s) {
    case STATE_IDLE:     return "IDLE";
    case STATE_OCCUPIED: return "OCCUPIED";
    case STATE_OVERRIDE: return "OVERRIDE";
    case STATE_FAULT:    return "FAULT";
    default:             return "UNKNOWN";
  }
}

void printLcdLine(byte row, String text) {
  while (text.length() < 16) text += ' ';
  if (text.length() > 16) text = text.substring(0, 16);
  lcd.setCursor(0, row);
  lcd.print(text);
}

// --- Documented UART Telemetry Frame (R1, R3, R4) ---
void sendTelemetry(float rawTemp, float filtTemp, int rawLux, int filtLux, int lightPct, bool doorOpen, byte i2cByte) {
  bool relayActive = (currentState == STATE_OCCUPIED || currentState == STATE_OVERRIDE);

  String usbFrame = "STATE:" + String(stateToString(currentState)) +
                    ",TEMP:" + String(filtTemp, 1) +
                    ",RAW_T:" + String(rawTemp, 1) +
                    ",LUX:" + String(filtLux) +
                    ",RAW_L:" + String(rawLux) +
                    ",LPCT:" + String(lightPct) +
                    ",TH:" + String(tempThreshold, 1) +
                    ",DOOR:" + String(doorOpen ? 1 : 0) +
                    ",I2C:" + String(i2cByte) +
                    ",RLY:" + String(relayActive ? 1 : 0) +
                    ",DT_US:" + String(actualPeriodUs) +
                    ",JIT_US:" + String(jitterUs) +
                    ",FLT:" + faultReason;

  String espFrame = "STATE:" + String(stateToString(currentState)) +
                    ",TEMP:" + String(filtTemp, 1) +
                    ",LUX:" + String(filtLux) +
                    ",LPCT:" + String(lightPct) +
                    ",TH:" + String(tempThreshold, 1) +
                    ",DOOR:" + String(doorOpen ? 1 : 0) +
                    ",RLY:" + String(relayActive ? 1 : 0) +
                    ",DT_US:" + String(actualPeriodUs) +
                    ",JIT_US:" + String(jitterUs) +
                    ",FLT:" + faultReason;

  Serial.println(usbFrame);
  espSerial.println(espFrame);
}

// --- Remote Command Handler with Range Checks (R11, R12) ---
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  Serial.println("[UNO RX] " + cmd);

  if (cmd == "OVR_ON") {
    if (currentState != STATE_FAULT) manualOverride = true;
  } else if (cmd == "OVR_OFF") {
    manualOverride = false;
  } else if (cmd == "ACT_FAULT") {
    simActuatorFault = true;
  } else if (cmd == "CLR_FAULT") {
    simActuatorFault = false;
  } else if (cmd.startsWith("SET_T:")) {
    float newT = cmd.substring(6).toFloat();
    if (newT >= 24.0 && newT <= 36.0) {
      tempThreshold = newT;
      Serial.println("ACK:SET_T:" + String(tempThreshold, 1));
    } else {
      Serial.println("ERR:RANGE_24_36");
    }
  }
}

void handleKeypad() {
  char key = keypad.getKey();
  if (!key) return;

  if (editMode) {
    if (key >= '0' && key <= '9' && editBuffer.length() < 2) {
      editBuffer += key;
    } else if (key == 'C') {
      editMode = false;
      editBuffer = "";
    } else if (key == 'A') {
      if (editBuffer.length() == 2) {
        int val = editBuffer.toInt();
        if (val >= 24 && val <= 36) {
          tempThreshold = (float)val;
          editBanner = "THRESHOLD SAVED!";
        } else {
          editBanner = "INVALID RANGE!";
        }
      } else {
        editBanner = "ENTER 2 DIGITS!";
      }
      editBannerUntil = millis() + 1200;
      editMode = false;
      editBuffer = "";
    }
    return;
  }

  if (key == '#') {
    if (currentState != STATE_FAULT) manualOverride = !manualOverride;
  } else if (key == '*') {
    editMode = true;
    editBuffer = "";
  } else if (key == 'B') {
    // Toggle simulated actuator fault for demo/testing (R11)
    simActuatorFault = !simActuatorFault;
  } else if (key == 'C' && currentState == STATE_FAULT) {
    simActuatorFault = false;
  }
}

void setup() {
  Serial.begin(115200);
  espSerial.begin(9600);
  espSerial.listen();
  Wire.begin();

  pinMode(PIN_DOOR_SW, INPUT);
  pinMode(PIN_FAULT_SW, INPUT);
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);

  digitalWrite(PIN_RELAY, RELAY_OFF);
  digitalWrite(PIN_STATUS_LED, LOW);

  // Pre-fill moving average buffers
  int initL = analogRead(PIN_LDR);
  int initT = analogRead(PIN_TEMP);
  for (byte i = 0; i < FILTER_WIN; i++) {
    ldrBuf[i] = initL;
    tempBuf[i] = initT;
  }

  lcd.init();
  lcd.backlight();
  printLcdLine(0, "TRUE PRESENCE");
  printLcdLine(1, "GROUP 6 READY");
  delay(800);

  lastSampleMicros = micros();
  setupTimer1_50ms();
}

void loop() {
  unsigned long now = millis();

  handleKeypad();

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { processCommand(usbCmdBuffer); usbCmdBuffer = ""; }
    else if (usbCmdBuffer.length() < 32) usbCmdBuffer += c;
  }
  while (espSerial.available() > 0) {
    char c = (char)espSerial.read();
    if (c == '\n' || c == '\r') { processCommand(espCmdBuffer); espCmdBuffer = ""; }
    else if (espCmdBuffer.length() < 32) espCmdBuffer += c;
  }

  // --- Deterministic 50ms Timer-Driven Sampling (R4) ---
  if (!sampleDue) return;
  sampleDue = false;

  unsigned long nowMicros = micros();
  actualPeriodUs = nowMicros - lastSampleMicros;
  jitterUs = (long)actualPeriodUs - (long)TARGET_US;
  lastSampleMicros = nowMicros;

  // 1. Raw Sensor Acquisition + I2C Bus Read (R2)
  int rawLdrAdc  = analogRead(PIN_LDR);
  int rawTempAdc = analogRead(PIN_TEMP);
  bool doorOpen  = (digitalRead(PIN_DOOR_SW) == HIGH);
  bool hwFaultSw = (digitalRead(PIN_FAULT_SW) == HIGH);

  // Active I2C bus status read from LCD PCF8574 expander (0x27)
  Wire.beginTransmission(0x27);
  byte i2cErr = Wire.endTransmission();
  byte i2cReg = 0;
  if (i2cErr == 0 && Wire.requestFrom((uint8_t)0x27, (uint8_t)1) == 1) {
    i2cReg = Wire.read();
  }

  // 2. Moving Average Filtering & Calibration (R3)
  ldrBuf[bufIdx]  = rawLdrAdc;
  tempBuf[bufIdx] = rawTempAdc;
  bufIdx = (bufIdx + 1) % FILTER_WIN;

  long sumL = 0, sumT = 0;
  for (byte i = 0; i < FILTER_WIN; i++) {
    sumL += ldrBuf[i];
    sumT += tempBuf[i];
  }
  int filtLdrAdc  = sumL / FILTER_WIN;
  int filtTempAdc = sumT / FILTER_WIN;

  float rawTempC  = ((15.0 + (rawTempAdc / 1023.0) * 30.0) * TEMP_GAIN) + TEMP_OFFSET;
  float filtTempC = ((15.0 + (filtTempAdc / 1023.0) * 30.0) * TEMP_GAIN) + TEMP_OFFSET;

  int rawLux   = constrain(map(rawLdrAdc, 0, 1023, (int)LUX_MAX, 0), 0, (int)LUX_MAX);
  int filtLux  = constrain(map(filtLdrAdc, 0, 1023, (int)LUX_MAX, 0), 0, (int)LUX_MAX);
  int lightPct = constrain(map(filtLdrAdc, 0, 1023, 100, 0), 0, 100);

  // 3. Range Checks & Fault Detection (R3, R11)
  bool adcRangeFault = (rawLdrAdc <= 2 || rawLdrAdc >= 1021 || rawTempAdc <= 2 || rawTempAdc >= 1021);
  bool i2cBusFault   = (i2cErr != 0);

  if (hwFaultSw || adcRangeFault || i2cBusFault) {
    currentState = STATE_FAULT;
    faultReason = hwFaultSw ? "SNS_SW" : (i2cBusFault ? "I2C_BUS" : "ADC_RNG");
    manualOverride = false;
  } else if (simActuatorFault) {
    currentState = STATE_FAULT;
    faultReason = "ACT_RLY";
    manualOverride = false;
  } else {
    faultReason = "NONE";
    if (manualOverride) {
      currentState = STATE_OVERRIDE;
      exitTimerRunning = false;
    } else {
      // Closed-loop control with hysteresis deadband (R6)
      bool triggerOn  = (filtTempC >= tempThreshold) && (lightPct < LIGHT_ON_PCT);
      bool stayOn     = (filtTempC >= (tempThreshold - TEMP_HYST)) && (lightPct <= LIGHT_OFF_PCT);

      if (triggerOn || (currentState == STATE_OCCUPIED && stayOn)) {
        currentState = STATE_OCCUPIED;
        exitTimerRunning = false;
      } else if (currentState == STATE_OCCUPIED) {
        if (doorOpen) {
          currentState = STATE_IDLE;
          exitTimerRunning = false;
        } else {
          if (!exitTimerRunning) { exitTimerRunning = true; exitTimerStart = now; }
          else if (now - exitTimerStart >= EXIT_GRACE_MS) {
            currentState = STATE_IDLE;
            exitTimerRunning = false;
          }
        }
      } else {
        currentState = STATE_IDLE;
        exitTimerRunning = false;
      }
    }
  }

  // 4. Actuate Relay & Verify Pin Readback (R6, R11)
  bool wantRelay = (currentState == STATE_OCCUPIED || currentState == STATE_OVERRIDE);
  byte targetPinLevel = wantRelay ? RELAY_ON : RELAY_OFF;
  digitalWrite(PIN_RELAY, targetPinLevel);

  if (digitalRead(PIN_RELAY) != targetPinLevel) {
    currentState = STATE_FAULT;
    faultReason = "ACT_PIN";
    digitalWrite(PIN_RELAY, RELAY_OFF);
  }

  if (currentState == STATE_FAULT) {
    if (now - lastFaultBlink >= 150) {
      lastFaultBlink = now;
      faultLedState = !faultLedState;
      digitalWrite(PIN_STATUS_LED, faultLedState ? HIGH : LOW);
    }
  } else {
    digitalWrite(PIN_STATUS_LED, LOW);
  }

  // 5. Update LCD Every 250 ms (R7)
  if (now - lastLcdUpdate >= 250) {
    lastLcdUpdate = now;
    if (now < editBannerUntil) {
      printLcdLine(0, "THRESHOLD SETUP");
      printLcdLine(1, editBanner);
    } else if (editMode) {
      String d = editBuffer;
      while (d.length() < 2) d += '_';
      printLcdLine(0, "SET THRESH 24-36");
      printLcdLine(1, "NEW:" + d + "C A:OK C:X");
    } else if (currentState == STATE_FAULT) {
      printLcdLine(0, "STATE: FAULT!");
      printLcdLine(1, "CODE: " + faultReason);
    } else {
      String l0 = String(stateToString(currentState));
      while (l0.length() < 9) l0 += ' ';
      l0 += "T:" + String(filtTempC, 1) + "C";

      String l1 = "L:" + String(lightPct) + "%";
      while (l1.length() < 7) l1 += ' ';
      l1 += "TH:" + String((int)tempThreshold) + "C ";
      l1 += (doorOpen ? "OP" : "CL");

      printLcdLine(0, l0);
      printLcdLine(1, l1);
    }
  }

  // 6. Send Telemetry on State Change or Every 1 Second (R1, R3, R4)
  if (currentState != lastReportedState || (now - lastTelemetryUpdate >= 1000)) {
    lastReportedState = currentState;
    lastTelemetryUpdate = now;
    sendTelemetry(rawTempC, filtTempC, rawLux, filtLux, lightPct, doorOpen, i2cReg);
  }
}