#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <math.h> // Required for sin() and fmod()

Adafruit_INA219 ina219;

// =======================
// Pins (IN/IN Mode)
// =======================
const int IN1 = 16; // Was EN
const int IN2 = 4;  // Was PH
const int CS_PIN = 13; 

// =======================
// PWM settings
// =======================
const int pwmFreq = 20000;
const int pwmResolution = 8;

// =======================
// System constants
// =======================
const float supplyVoltage = 12.0;
const float R1 = 43.0;
const float R2 = 43.0;
const float Rload = 78.0;
const float totalR = R1 + R2 + Rload;

const float CS_SENSITIVITY = 2.5;     // V/A
const float ADC_VREF = 3.3;           
const float ADC_RESOLUTION = 4095.0; 

// =======================
// State
// =======================
enum WaveformType { WAVE_OFF, WAVE_STEP, WAVE_SQUARE, WAVE_SINE, WAVE_TRIANGLE };
WaveformType waveformMode = WAVE_OFF;

float waveAmp = 0.0;      
float waveFreq = 1.0;     
unsigned long waveStartMs = 0;

// Store the last PWM values applied to determine current direction
int lastPwm1 = 0;
int lastPwm2 = 0;

unsigned long lastPrint = 0;

// =======================
// Apply bipolar PWM to IN1 and IN2
// =======================
void applyBipolarPWM(float duty_bipolar) 
{
  // Clamp between -255 and 255
  if (duty_bipolar > 255.0) duty_bipolar = 255.0;
  if (duty_bipolar < -255.0) duty_bipolar = -255.0;

  int newPwm1 = 0, newPwm2 = 0;
  if (duty_bipolar >= 0) {
    newPwm1 = (int)duty_bipolar;
  } else {
    newPwm2 = (int)(-duty_bipolar);
  }

  // Only write to pins if the value changed (optimization)
  if (newPwm1 != lastPwm1 || newPwm2 != lastPwm2) {
    lastPwm1 = newPwm1;
    lastPwm2 = newPwm2;
    ledcWrite(IN1, lastPwm1);
    ledcWrite(IN2, lastPwm2);
  }
}

// =======================
// Update waveform output
// =======================
void updateWaveformOutput()
{
  if (waveformMode == WAVE_OFF) {
    applyBipolarPWM(0);
    return;
  }

  float maxV = supplyVoltage * (Rload / totalR);
  float Vout = 0.0; // Bipolar voltage: -maxV to +maxV

  unsigned long t_ms = millis();
  float t_s = (t_ms - waveStartMs) / 1000.0;

  switch (waveformMode) {
    case WAVE_STEP:
      Vout = waveAmp; // Unipolar step (or bipolar if waveAmp is negative)
      break;

    case WAVE_SQUARE:
      {
        float period = 1.0 / waveFreq;
        bool half = (fmod(t_s, period) < period / 2.0);
        Vout = half ? waveAmp : -waveAmp; // True bipolar square
      }
      break;

    case WAVE_SINE:
      // True bipolar sine wave: -waveAmp to +waveAmp
      Vout = waveAmp * sin(2 * PI * waveFreq * t_s);
      break;

    case WAVE_TRIANGLE:
      {
        float period = 1.0 / waveFreq;
        float phase = fmod(t_s, period) / period; // 0 to 1
        if (phase < 0.25) {
          Vout = waveAmp * (4 * phase);           // 0 to waveAmp
        } else if (phase < 0.75) {
          Vout = waveAmp * (2 - 4 * phase);       // waveAmp to -waveAmp
        } else {
          Vout = waveAmp * (4 * phase - 4);       // -waveAmp to 0
        }
      }
      break;
  }

  // Convert voltage to bipolar duty cycle (-255 to 255)
  float duty_bipolar = (Vout / maxV) * 255.0;
  applyBipolarPWM(duty_bipolar);
}

// =======================
// Read DRV8876 current sense (Now Signed!)
// =======================
float readDRV8876Current()
{
  // Average 8 samples for stability (ESP32 ADC is noisy)
  long raw_sum = 0;
  for(int i=0; i<8; i++) raw_sum += analogRead(CS_PIN);
  int raw = raw_sum / 8;

  float voltage = (raw / ADC_RESOLUTION) * ADC_VREF;
  float current_A_abs = voltage / CS_SENSITIVITY; // Absolute current in Amps
  
  // Determine sign based on which IN pin is active
  float signed_current_A = current_A_abs;
  if (lastPwm2 > lastPwm1) {
    signed_current_A = -current_A_abs; // IN2 is active, so current is negative
  } else if (lastPwm1 == 0 && lastPwm2 == 0) {
    signed_current_A = 0; // Both off
  }
  
  return signed_current_A * 1000.0; // return mA
}

// =======================
// Setup
// =======================
void setup()
{
  Serial.begin(115200);
  delay(2000); // Give serial time to start

  // Set ADC attenuation for 0–3.3V range on CS pin
  analogSetPinAttenuation(CS_PIN, ADC_11db);

  // Attach BOTH pins to PWM for IN/IN mode
  ledcAttach(IN1, pwmFreq, pwmResolution);
  ledcAttach(IN2, pwmFreq, pwmResolution);
  
  // Initialize to 0 (Coast)
  ledcWrite(IN1, 0);
  ledcWrite(IN2, 0);

  if (!ina219.begin())
  {
    Serial.println("INA219 not found");
    while (1);
  }

  Serial.println("\n--- IN/IN MODE READY ---");
  Serial.println("Commands:");
  Serial.println("  off");
  Serial.println("  step V      (e.g., step 3 or step -3)");
  Serial.println("  square V F  (e.g., square 4 50)");
  Serial.println("  sine V F    (e.g., sine 2.5 60)");
  Serial.println("  triangle V F");
}

// =======================
// Handle Serial Commands
// =======================
void handleSerialCommand()
{
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  int firstSpace = cmd.indexOf(' ');
  String type = (firstSpace == -1) ? cmd : cmd.substring(0, firstSpace);

  if (type == "off") {
    waveformMode = WAVE_OFF;
    Serial.println("Waveform: OFF");
  }
  else if (type == "step") {
    float v = cmd.substring(firstSpace + 1).toFloat();
    waveAmp = v;
    waveformMode = WAVE_STEP;
    waveStartMs = millis();
    Serial.print("Step: "); Serial.print(v); Serial.println(" V");
  }
  else if (type == "square" || type == "sine" || type == "triangle") {
    int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    if (secondSpace == -1) {
      Serial.println("Usage: <wave> <V> <freq>");
      return;
    }
    float v = cmd.substring(firstSpace + 1, secondSpace).toFloat();
    float f = cmd.substring(secondSpace + 1).toFloat();

    if (f <= 0 || v < 0) {
      Serial.println("Invalid V or freq (V must be >= 0, F > 0)");
      return;
    }

    waveAmp = v;
    waveFreq = f;
    waveStartMs = millis();

    if (type == "square") waveformMode = WAVE_SQUARE;
    else if (type == "sine") waveformMode = WAVE_SINE;
    else if (type == "triangle") waveformMode = WAVE_TRIANGLE;

    Serial.print("Waveform: "); Serial.print(type);
    Serial.print(" @ "); Serial.print(v); Serial.print(" V, ");
    Serial.print(f); Serial.println(" Hz");
  }
  else {
    Serial.println("Unknown command.");
  }
}

// =======================
// Loop
// =======================
void loop()
{
  if (Serial.available()) {
    handleSerialCommand();
  }

  updateWaveformOutput();

  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();

    float busvoltage  = ina219.getBusVoltage_V();
    float shunt       = ina219.getShuntVoltage_mV();
    float ina_current_mA  = ina219.getCurrent_mA(); // Signed
    float power_mW    = ina219.getPower_mW();
    float loadvoltage = busvoltage + shunt / 1000.0;

    float drv_current_mA = readDRV8876Current(); // Now Signed!

    Serial.println("\n---------- MEASUREMENTS ----------");
    const char* names[] = {"OFF", "STEP", "SQUARE", "SINE", "TRIANGLE"};
    Serial.print("Mode: "); Serial.println(names[waveformMode]);
    Serial.print("Target Amp: "); Serial.print(waveAmp); Serial.print(" V  | Freq: "); Serial.print(waveFreq); Serial.println(" Hz");
    
    Serial.print("Bus V: "); Serial.print(busvoltage, 2); 
    Serial.print("  | Load V: "); Serial.println(loadvoltage, 2);
    
    Serial.print("INA219 (mA): "); Serial.print(ina_current_mA, 2);
    Serial.print("  | DRV8876 (mA): "); Serial.println(drv_current_mA, 2);
    
    float diff = ina_current_mA - drv_current_mA;
    Serial.print("Difference (mA): "); Serial.println(diff, 2);
    Serial.println("----------------------------------\n");
  }
}