#include <Arduino.h>
#include <Bluepad32.h>
#include <Wire.h>
#include "VL53L1X.h"
#include "TOF.h"

ControllerPtr myGamepad;

//----------------------------------------------------------------
// Pin assignments (Arduino Nano ESP32 labels)
//----------------------------------------------------------------
// const int PWM_OUTPUT_PIN = D8;   // GPIO11
// const int RELAY_PIN      = D9;   // GPIO12
// const int LED_PIN        = D10;  // GPIO13

//----------------------------------------------------------------
// Pin assignments (new nano)
//----------------------------------------------------------------
const int PWM_OUTPUT_PIN = A7;   // GPIO11
const int RELAY_PIN      = A4;   // GPIO12
const int LED_PIN        = D5;  // GPIO13

//----------------------------------------------------------------
// Pin assignments (Thing Plus)
//----------------------------------------------------------------
// const int PWM_OUTPUT_PIN = 21;  
// const int RELAY_PIN      = 5;  
// const int LED_PIN        = 12;  

//----------------------------------------------------------------
// PWM configuration  (frequency fixed, duty adjustable via L / R)
//----------------------------------------------------------------
const int pwmChannel    = 0;
const int pwmResolution = 8;            // 8‑bit duty
const int pwmFrequency  = 10000;        // 10 kHz constant
const uint8_t dutyTable[] = {208, 224, 240, 255};   // 4 steps ( %)
int dutyIndex = 3;                      // start 100 %

//----------------------------------------------------------------
// LED‑flash indicator variables (on duty change)
//----------------------------------------------------------------
uint8_t       flashRemaining = 0;  // number of LED edges left
unsigned long flashTimer     = 0;  // last toggle time
bool          flashState     = false;

//----------------------------------------------------------------
// Connection‑blink variables
//----------------------------------------------------------------
unsigned long connectBlinkStart = 0;
bool          connectBlinking   = false;
bool          blinkBit          = false;
unsigned long lastBlink         = 0;

//----------------------------------------------------------------
// Direction / LED state trackers
//----------------------------------------------------------------
enum Direction { DIR_NONE, DIR_FORWARD, DIR_REVERSE };
Direction lastDirection = DIR_NONE;

bool ledState     = false;
bool lastLedState = false;

//----------------------------------------------------------------
// Auto‑mode configuration & state
//----------------------------------------------------------------
const uint16_t pauseDurationMs = 3000;   // adjustable in milliseconds
const int      MAX_CYCLES      = 30;     // upper bound for bounded mode

struct AutoMode {
  uint8_t  mode;        // 0 = off, 1 = endless, 2 = bounded
  uint8_t  phase;       // 0‑3 (rev, stop, fwd, stop)
  unsigned long ts;      // millis() when phase started
  int16_t cyclesLeft;   // -1 for endless mode
} autoState {0, 0, 0, 0};

//----------------------------------------------------------------
// Edge‑tracking flags
//----------------------------------------------------------------
bool lastA=false, lastB=false, lastX=false, lastY=false;
bool lastL=false, lastR=false;

//----------------------------------------------------------------
// TOF Sensors
//----------------------------------------------------------------
unsigned long lastPrint = 0;  
TwoWire I2CBus1 = TwoWire(0);
TwoWire I2CBus2 = TwoWire(1); 
int d1 = 0;
int d2 = 0;

TOF tof1(I2CBus1);
TOF tof2(I2CBus2);

//nano
// #define SDA1 A4
// #define SCL1 A5
// #define SDA2 D6
// #define SCL2 D4

//nano 2
#define SDA1 D2
#define SCL1 D3
#define SDA2 A0
#define SCL2 D13

//thing plus
// #define SDA1 25
// #define SCL1 26
// #define SDA2 23
// #define SCL2 22

#define DIST_THRESHOLD 150

void setupTOF() {
  Serial.println("setupTOF entered");

  I2CBus1.begin(SDA1, SCL1);
  I2CBus2.begin(SDA2, SCL2);
  delay(100);

  tof1.begin(VL53L1X::Medium, false);
  tof2.begin(VL53L1X::Medium, false);
}

//----------------------------------------------------------------
// Voltage
//----------------------------------------------------------------

//nano
// const int voltagePin = A1;

//nano 2
const int voltagePin = D4;

//thing plus
// const int voltagePin = 14;

bool voltageBlinking = false;
unsigned long voltageBlinkStart = 0;
const float MID_CHARGE = 11.4;
const float LOW_CHARGE = 10.8;
bool lowFlash = true;
int voltageBlinksRemaining = 0;
unsigned long voltageBlinkTimer = 0;
float v = 14;

float readVoltage(){
  int raw = analogRead(voltagePin);
  float voltage = (raw / 4095.0) * 3.3 * (13.3 / 3.3);
  return voltage;
}

//----------------------------------------------------------------
// Helper: apply duty step & flash LED indicator
//----------------------------------------------------------------
void applyDuty(){
  uint8_t duty = dutyTable[dutyIndex];
  ledcWrite(pwmChannel, (lastDirection==DIR_NONE)?0:duty);
  Serial.printf("Duty set to %u /255 (%.1f %% )\n", duty, duty*100.0/255.0);

  flashRemaining = (dutyIndex+1)*2;     // 1‑4 flashes → edges*2
  flashTimer     = millis();
  flashState     = false;
}

//----------------------------------------------------------------
// Helper: initialise PWM once
//----------------------------------------------------------------
void setupPWM(){
  ledcSetup(pwmChannel, pwmFrequency, pwmResolution);
  ledcAttachPin(PWM_OUTPUT_PIN, pwmChannel);
  ledcWrite(pwmChannel, 0);
}

//----------------------------------------------------------------
// Helper: set motor direction (relay + PWM)
//----------------------------------------------------------------
void setDirection(Direction dir){
  uint8_t duty = dutyTable[dutyIndex];
  if(dir==DIR_REVERSE){
    digitalWrite(RELAY_PIN, HIGH);
    ledcWrite(pwmChannel, duty);
  } else if(dir==DIR_FORWARD){
    digitalWrite(RELAY_PIN, LOW);
    ledcWrite(pwmChannel, duty);
  } else {
    ledcWrite(pwmChannel, 0);
  }
  lastDirection = dir;
}

//----------------------------------------------------------------
// Helper: start or restart an auto‑mode run
//----------------------------------------------------------------
void startAuto(uint8_t mode, int16_t cycles){
  autoState.mode       = mode;      // 1 = endless, 2 = bounded
  autoState.phase      = 0;
  autoState.ts         = millis();
  autoState.cyclesLeft = cycles;    
}

//----------------------------------------------------------------
// Helper: cancel auto‑mode and stop motor
//----------------------------------------------------------------
void stopAutoMode(){
  autoState.mode       = 0;
  autoState.phase      = 0;
  autoState.ts         = 0;
  autoState.cyclesLeft = 0;
  setDirection(DIR_NONE);
  Serial.println("Auto‑mode CANCELLED");
}

//----------------------------------------------------------------
// Helper: blink LED
//----------------------------------------------------------------

void blink(int interval = 250){
  if(millis() - lastBlink >= interval){
    Serial.println("blink");
    blinkBit = !blinkBit;
    digitalWrite(LED_PIN, blinkBit);
    lastBlink = millis();
  }
}

//----------------------------------------------------------------
// Auto‑mode engine  (Reverse → Stop → Forward → Stop → loop)
//----------------------------------------------------------------
unsigned long lastStateChange = 0;

void processAuto(int d1, int d2) {
  if (autoState.mode == 0) return; // idle
  if (autoState.mode == 2 && autoState.cyclesLeft == 0) { // bounded finished
    stopAutoMode();
    return;
  }

  unsigned long stateTimer = millis();
  Direction dir;

  switch (autoState.phase) {
    case 0: // Reverse
      dir = DIR_REVERSE;
      if (d2 < DIST_THRESHOLD) {
        autoState.phase = 1;
        lastStateChange = stateTimer;
      }
      break;

    case 1: // Pause
      dir = DIR_NONE;
      if (stateTimer - lastStateChange >= pauseDurationMs) {
        autoState.phase = 2;
        lastStateChange = stateTimer;
      }
      break;

    case 2: // Forward
      dir = DIR_FORWARD;
      if (d1 < DIST_THRESHOLD) {
        autoState.phase = 3;
        lastStateChange = stateTimer;
      }
      break;

    case 3: // Pause
    default:
      dir = DIR_NONE;
      if (stateTimer - lastStateChange >= pauseDurationMs) {
        autoState.phase = 0;
        lastStateChange = stateTimer;

        // Decrement cycle counter if bounded mode
        if (autoState.mode == 2) {
          autoState.cyclesLeft--;
          if (autoState.cyclesLeft == 0) {
            Serial.println("Auto-mode 2 COMPLETE");
            stopAutoMode();
            return;
          }
        }
      }
      break;
  }

  ledState = (autoState.mode == 1) ? true : (dir != DIR_FORWARD);
  setDirection(dir);
}

//----------------------------------------------------------------
// LED flash handler for duty change
//----------------------------------------------------------------
void handleFlashIndicator(){
  if(flashRemaining==0) return;
  if(millis()-flashTimer >= 200){
    flashTimer = millis();
    flashState = !flashState;
    digitalWrite(LED_PIN, flashState);
    if(--flashRemaining==0){
      digitalWrite(LED_PIN, ledState);
    }
  }
}

//----------------------------------------------------------------
// Bluepad32 callbacks
//----------------------------------------------------------------
void onConnectedController(ControllerPtr ctl){
  Serial.println("Controller connected");
  myGamepad = ctl;
  connectBlinkStart = millis();
  connectBlinking   = true;
}

void onDisconnectedController(ControllerPtr ctl){
  Serial.println("Controller disconnected");
  myGamepad = nullptr;
  stopAutoMode();
}

//----------------------------------------------------------------
void setup(){
  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableNewBluetoothConnections(true);
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  setupPWM();
  applyDuty();
  Serial.print("Setup complete – waiting for controller …");
  setupTOF();
}

//----------------------------------------------------------------
void loop(){
  BP32.update();

  // --------------------------------------------------------
  // Sensor readings
  // --------------------------------------------------------
  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint >= 300) {
    d1 = tof1.readDistance();
    d2 = tof2.readDistance();
    v = readVoltage();
    Serial.print("TOF1: ");
    Serial.print(d1);
    Serial.print(" mm, TOF2: ");
    Serial.print(d2);
    Serial.print(" mm, Voltage: ");
    Serial.println(v);

    lastPrint = now;
  }
  
  // --------------------------------------------------------
  // Override LED functionality with permanent flashing if charge is too low
  // --------------------------------------------------------
  if (v>LOW_CHARGE || !lowFlash){
    // --------------------------------------------------------
    // Connection blink (first 5 s after connect)
    // --------------------------------------------------------
    if(connectBlinking){
      if(millis() - connectBlinkStart < 5000){
        blink();
        return;                        // during blink we skip rest of loop
      }
      connectBlinking = false;
      digitalWrite(LED_PIN, ledState);
    }else if(voltageBlinking){
      if (millis() - voltageBlinkTimer >= 400) {
        voltageBlinkTimer = millis();
        blinkBit = !blinkBit;
        digitalWrite(LED_PIN, blinkBit);

        if (blinkBit) { // count only "on" edges
          voltageBlinksRemaining--;
          Serial.println("blink");
        }

        if (voltageBlinksRemaining <= 0) {
          voltageBlinking = false;
          blinkBit = ledState;
          digitalWrite(LED_PIN, blinkBit);
          lastLedState = ledState;
        }
      }
      return; // block other LED logic while blinking
    }

    if (!connectBlinking && !flashRemaining && ledState != lastLedState) {
      digitalWrite(LED_PIN, ledState);
      lastLedState = ledState;
    }

    handleFlashIndicator();
  }else{
    blink();
  }

  processAuto(d1, d2);

  // --------------------------------------------------------
  // Manual controls when auto‑mode idle
  // --------------------------------------------------------
  if(myGamepad && myGamepad->isConnected()){
    bool a = myGamepad->a();
    bool b = myGamepad->b();
    bool x = myGamepad->x();
    bool y = myGamepad->y();

    bool l = myGamepad->l1();
    bool r = myGamepad->r1();

    // Turn off low power blinking
    if(v<LOW_CHARGE && lowFlash && b && !lastB){
      Serial.println("pressed");
      lowFlash = false;
      return;
    }

    // Check voltage
    if((v>LOW_CHARGE || !lowFlash) && b && !lastB){
      voltageBlinking = true;
      voltageBlinksRemaining = v > MID_CHARGE ? 4 : v > LOW_CHARGE ? 3 : 2;
      voltageBlinkTimer = millis();
    }

    // L / R adjust duty
    if(l && !lastL && dutyIndex>0){
      dutyIndex--; applyDuty();
    }
    if(r && !lastR && dutyIndex < (int)(sizeof(dutyTable)/sizeof(dutyTable[0]))-1){
      dutyIndex++; applyDuty();
    }
    lastL = l; lastR = r;

    // Auto‑mode start / cancel
    if(autoState.mode == 0){
      if(x && !lastX){
        startAuto(1, -1);                       // endless
        Serial.println("Auto‑mode 1 START (endless)");
      }
      if(y && !lastY){
        startAuto(2, MAX_CYCLES);               // bounded
        Serial.print("Auto‑mode 2 START (");
        Serial.print(MAX_CYCLES);
        Serial.println(" cycles)");
      }
    }

    if( (a && !lastA)){
      if(autoState.mode != 0){
        stopAutoMode();
      }
    }

    lastA = a; lastB = b; lastX = x; lastY = y;

    // Manual drive when not auto
    if(autoState.mode == 0){
      uint8_t d = myGamepad->dpad();
      bool left  = d & DPAD_LEFT;
      bool right = d & DPAD_RIGHT;
      bool up    = d & DPAD_UP;
      bool down  = d & DPAD_DOWN;

      if(up && !ledState)   ledState = true;
      if(down && ledState)  ledState = false;

      setDirection( left ? DIR_REVERSE : right ? DIR_FORWARD : DIR_NONE );
    }
  }

}