/*
  ECE 469 FLYBACK - Arduino Uno R3, 100 kHz PWM and 48 V voltage PI
  Revision: Vhigh sensing connection restored; simplified start/commands.

  SIGNAL CONNECTIONS:
    Arduino D9   -> Blue board Ext. PWM
    Arduino GND  -> Blue board GND
    Arduino A0   <- PROTECTED, scaled output-voltage sense signal
                     (e.g. correctly modified red-board Vhigh_sns path)
    Blue JP1 pos2 -> qH=GND; JP2 pos3 -> qL=q1; JP3 pos1 -> external PWM
    Red J7 pos1 -> internal 12 V gate-driver supply

  For Vhigh sensing to work, the sensed Vhigh node must actually be wired
  to the flyback's +48V output. DO NOT connect unscaled 48V to Arduino A0.
  The original red-board voltage-divider ratio was intended for <=25V;
  verify its modified 500k pot divider is safe at the MAXIMUM output.
  The red board Vhigh terminal has other circuit connections: confirm with
  your TA that using it for this sense point does not affect the power path.

  A0 reads RELATIVE TO Arduino GND. An intentional connection to an
  isolated secondary return defeats galvanic isolation. Confirm the
  measurement-ground, USB, and oscilloscope arrangement with your TA.
  Require hardware current limit and overvoltage protection; Arduino
  software faults alone cannot prevent MOSFET or transformer damage.
  NEVER use the original 100V red-board MOSFET in the 30-60V flyback.

  USAGE (Serial Monitor at 115200 baud):
    m  measure/print input voltage (does not turn PWM on)
    c  enable 48V closed-loop PI, with controlled soft-start
    x  switch PWM OFF
    r  reset latched fault; PWM stays OFF
    t  fixed 50% PWM for OSCILLOSCOPE BENCH TEST ONLY with flyback
       HIGH-POWER INPUT PHYSICALLY DISCONNECTED
    +  increase fixed test duty by 1%; - decrease by 1%
    ?  print help

  On every Uno reset PWM is OFF. No TimerOne library is needed.
  16MHz/(1*(159+1)) = 100kHz PWM, 160 discrete duty steps.
*/
#include <Arduino.h>

const uint8_t PWM_PIN = 9;       // OC1A on Uno
const uint8_t ADC_PIN = A0;      // protected voltage sense
const uint8_t DEBUG_PIN = 7;    // optional scope control-loop pulse
const uint16_t PWM_TOP = 159;
const uint32_t CONTROL_PERIOD_US = 2000UL; // 500 Hz
const float DT = 0.002f;

// IMPORTANT: Measure the *actual* modified red-board divider ratio.
// Nominal 500k potentiometer: 478.2k upper section, 21.8k lower section.
const float R_UPPER_OHMS = 478200.0f;
const float R_LOWER_OHMS = 21800.0f;
const float ADC_REF_VOLTS = 5.00f; // measure Uno 5V to improve accuracy
const float VOUT_CAL = 1.0180f;
const float SENSE_GAIN = (R_UPPER_OHMS + R_LOWER_OHMS) / R_LOWER_OHMS * VOUT_CAL;
const float V_SET = 48.0f;

// Conservative UNVALIDATED starter gains: CCM flyback has a RHP zero.
const float KP = 0.0015f;     // duty fraction per V (proportional change)
const float KI = 0.0050f;     // duty fraction per (V * second)
const float FILTER_ALPHA = 0.12f;

const float DUTY_MIN = 0.10f;
const float DUTY_MAX = 0.68f;  // validate transformer/switch limits first
const float DUTY_START = 0.10f;
const float TEST_DUTY = 0.50f; // BENCH ONLY, high-power input disconnected
const float SLEW_UP_PER_S = 0.25f;
const float SLEW_DOWN_PER_S = 1.00f;

// Secondary SOFTWARE faults -- NOT replacements for hardware protection.
const float RAW_OVP = 53.0f;
const float FILT_OVP = 51.5f;
const float MISSING_SENSE_DUTY = 0.45f;
const float MISSING_SENSE_VOUT = 1.0f;
const uint32_t MISSING_SENSE_DELAY_MS = 650UL;

enum RunMode { OFF_MODE, TEST_MODE, PI_MODE, FAULT_MODE };
RunMode mode = OFF_MODE;

float adcCounts = 0.0f;
float adcVolts = 0.0f;
float vRaw = 0.0f;
float vFilt = 0.0f;
float dutyCmd = 0.0f;   // floating point -- DO NOT round each update
float dutyActual = 0.0f;
float testDuty = TEST_DUTY;
float lastError = 0.0f;
uint32_t missingSenseStartMs = 0;
uint32_t nextControlUs = 0;
uint32_t lastPrintMs = 0;

float clampF(float x, float low, float high) {
  if (x < low) return low;
  if (x > high) return high;
  return x;
}

void pwmOff() {
  TCCR1A &= (uint8_t)~(_BV(COM1A1) | _BV(COM1A0));
  digitalWrite(PWM_PIN, LOW);
  dutyActual = 0.0f;
}

void pwmSet(float requested) {
  requested = clampF(requested, DUTY_MIN, DUTY_MAX);
  uint16_t ticks = (uint16_t)(requested * (PWM_TOP + 1.0f) + 0.5f);
  ticks = (uint16_t)clampF((float)ticks, 1.0f, (float)PWM_TOP);
  OCR1A = ticks - 1U;
  TCCR1A = (uint8_t)((TCCR1A & (uint8_t)~_BV(COM1A0)) | _BV(COM1A1));
  dutyActual = (float)ticks / (PWM_TOP + 1.0f);
}

void stopOutput(RunMode newMode) {
  pwmOff();
  dutyCmd = 0.0f;
  lastError = 0.0f;
  missingSenseStartMs = 0;
  mode = newMode;
}

void enterFault(const __FlashStringHelper* msg) {
  stopOutput(FAULT_MODE);
  Serial.print(F("FAULT: "));
  Serial.println(msg);
}

void readVoltage() {
  // Pot divider source impedance may be ~21k. A properly rated 10nF
  // ADC-side filter helps; do NOT use a capacitor instead of HV protection.
  (void)analogRead(ADC_PIN);       // discard sample
  uint16_t total = 0;
  for (uint8_t i = 0; i < 8; ++i) total += (uint16_t)analogRead(ADC_PIN);
  adcCounts = (float)total / 8.0f;
  adcVolts = adcCounts * ADC_REF_VOLTS / 1023.0f;
  vRaw = adcVolts * SENSE_GAIN;
}

void printStatus() {
  Serial.print(F("ADC=")); Serial.print(adcCounts, 1);
  Serial.print(F(" A0=")); Serial.print(adcVolts, 3);
  Serial.print(F(" Vraw=")); Serial.print(vRaw, 2);
  Serial.print(F(" Vfilt=")); Serial.print(vFilt, 2);
  Serial.print(F(" Dcmd=")); Serial.print(dutyCmd * 100.0f, 2);
  Serial.print(F("% Dactual=")); Serial.print(dutyActual * 100.0f, 2);
  Serial.print(F("% mode="));
  if (mode == OFF_MODE) Serial.println(F("OFF"));
  else if (mode == TEST_MODE) Serial.println(F("TEST"));
  else if (mode == PI_MODE) Serial.println(F("PI"));
  else Serial.println(F("FAULT"));
}

void startPI() {
  if (mode != OFF_MODE) {
    Serial.println(F("Send x to stop TEST; or r to reset FAULT first."));
    return;
  }
  readVoltage();
  if (vRaw >= FILT_OVP || adcCounts >= 1000.0f) {
    Serial.println(F("PI BLOCKED: overvoltage/saturated ADC."));
    return;
  }
  vFilt = vRaw;
  lastError = V_SET - vFilt; // avoid initial proportional kick
  missingSenseStartMs = 0;
  dutyCmd = DUTY_START;
  pwmSet(dutyCmd);
  mode = PI_MODE;
  Serial.println(F("PI ENABLED: 100kHz on D9, soft-start from 10%."));
}

void commands() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r' || ch == ' ') continue;
    if (ch == '?') {
      Serial.println(F("m=measure c=PI soft-start x=OFF r=reset fault"));
      Serial.println(F("t=50% TEST ONLY with flyback input disconnected; +/- = test duty"));
    } else if (ch == 'x' || ch == 'X') {
      stopOutput(OFF_MODE);
      Serial.println(F("PWM OFF"));
    } else if (ch == 'r' || ch == 'R') {
      stopOutput(OFF_MODE);
      Serial.println(F("RESET; PWM OFF"));
    } else if (ch == 'm' || ch == 'M') {
      readVoltage();
      vFilt = vRaw;
      printStatus();
    } else if (mode == FAULT_MODE) {
      Serial.println(F("FAULT LATCHED: send r to reset"));
    } else if (ch == 'c' || ch == 'C') {
      startPI();
    } else if (ch == 't' || ch == 'T') {
      if (mode != OFF_MODE) {
        Serial.println(F("Send x before TEST"));
      } else {
        testDuty = TEST_DUTY;
        dutyCmd = testDuty;
        pwmSet(testDuty);
        mode = TEST_MODE;
        Serial.println(F("TEST: D9 100kHz 50%; FLYBACK POWER INPUT MUST BE OFF"));
      }
    } else if (mode == TEST_MODE && (ch == '+' || ch == '-')) {
      testDuty = clampF(testDuty + (ch == '+' ? 0.01f : -0.01f),
                        DUTY_MIN, DUTY_MAX);
      dutyCmd = testDuty;
      pwmSet(testDuty);
    }
  }
}

void controlStep() {
  digitalWrite(DEBUG_PIN, HIGH);
  readVoltage();
  vFilt += FILTER_ALPHA * (vRaw - vFilt);
  if (mode == PI_MODE) {
    if (vRaw >= RAW_OVP || vFilt >= FILT_OVP || adcCounts >= 1000.0f) {
      enterFault(F("OUTPUT OVERVOLTAGE OR ADC SATURATION"));
    } else {
      const float error = V_SET - vFilt;
      // Incremental PI with an UNROUNDED duty accumulator. Limits prevent
      // integral windup against both PWM quantization and duty bounds.
      float change = KP * (error - lastError) + KI * DT * error;
      lastError = error;
      change = clampF(change, -SLEW_DOWN_PER_S * DT,
                      SLEW_UP_PER_S * DT);
      dutyCmd = clampF(dutyCmd + change, DUTY_MIN, DUTY_MAX);
      pwmSet(dutyCmd);
      // Detect disconnected Vhigh/sense path (previous lab wiring issue).
      if (dutyCmd >= MISSING_SENSE_DUTY && vFilt < MISSING_SENSE_VOUT) {
        if (missingSenseStartMs == 0) missingSenseStartMs = millis();
        else if (millis() - missingSenseStartMs > MISSING_SENSE_DELAY_MS)
          enterFault(F("NO VHIGH FEEDBACK BY 45% DUTY - CHECK WIRING"));
      } else {
        missingSenseStartMs = 0;
      }
    }
  }
  digitalWrite(DEBUG_PIN, LOW);
}

void setup() {
  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(PWM_PIN, LOW);
  pinMode(ADC_PIN, INPUT);
  pinMode(DEBUG_PIN, OUTPUT);
  digitalWrite(DEBUG_PIN, LOW);
  analogReference(DEFAULT);
  Serial.begin(115200);

  TCCR1A = 0;
  TCCR1B = 0;
  TIMSK1 = 0;                 // no Timer1 ISR needed
  TCNT1 = 0;
  ICR1 = PWM_TOP;
  OCR1A = 0;
  TCCR1A = _BV(WGM11);         // Timer1 Fast PWM, mode 14
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10); // prescaler 1
  pwmOff();                   // default OFF until serial command

  readVoltage();
  vFilt = vRaw;
  nextControlUs = micros() + CONTROL_PERIOD_US;
  Serial.println(F("ECE469 48V FLYBACK CONTROLLER. PWM OFF."));
  Serial.println(F("Connect Vhigh to the output SENSE node and verify A0 first."));
  Serial.println(F("m=measure c=PI soft-start x=OFF t=BENCH PWM only ?=help"));
}

void loop() {
  commands();
  uint32_t now = micros();
  if ((int32_t)(now - nextControlUs) >= 0) {
    nextControlUs = now + CONTROL_PERIOD_US;
    controlStep();
  }
  if (millis() - lastPrintMs >= 250UL) {
    lastPrintMs = millis();
    printStatus();
  }
}
