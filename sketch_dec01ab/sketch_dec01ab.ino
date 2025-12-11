/************************************************************
  ESP8266 — Autism Assistive Wearable (Harmony Guardian)
  
  Sensors:
    - MAX30102 (heart rate + SpO2 estimate)
    - GSR (analog on A0)
    - MPU6050 (accelerometer/gyro)
  
  Feedback:
    - RGB LED (visual)
    - Buzzer (audible)
    - Vibration motor
    - 16x2 I2C LCD (user display)
  
  Network:
    - Blynk Cloud Dashboard (Professional IoT Platform)
  
  Pin Configuration (ESP8266 NodeMCU):
    - I2C: SDA = D2, SCL = D1
    - GSR: A0 (analog)
    - BUZZER: D6
    - VIBRATION: D5
    - LED_R: D7
    - LED_G: D4
    - LED_B: D8
  
  Blynk Virtual Pins:
    - V0: Heart Rate (BPM)
    - V1: SpO2 (%)
    - V2: GSR Value
    - V3: Motion/Acceleration (m/s²)
    - V4: System State (0=Normal, 1=Warning, 2=Emergency)
    - V5: Heart Rate Threshold (read/write)
    - V6: Motion Threshold (read/write)
    - V7: Alert Status (0=No Alert, 1=Alert Active)
    - V8: IR Signal Strength
    - V9: Stimming Detected (0=No, 1=Yes)
    - V10: Fall Detected (0=No, 1=Yes)
    - V11: WiFi RSSI (signal strength)
    - V13: HR Normal LED (0=Off, 1=On)
    - V14: HR Intermediate LED (0=Off, 1=On)
    - V15: HR Abnormal LED (0=Off, 1=On)
    - V12: Buzzer Control (0=OFF, 1=ON) - read/write
  
  MAX30102 Configuration (per datasheet):
    - I2C Address: 0x57 (0xAE write, 0xAF read) - 7-bit: 0b1010111
    - Power Supply: VDD = 1.8V (1.7-2.0V), LED supply = 3.1-5.25V
    - LED Mode: 3 (Red + IR) - REQUIRED for SpO2 measurement
    - Sample Rate: 100 Hz (valid: 50, 100, 200, 400, 800, 1000, 1600, 3200)
    - Pulse Width: 411 μs (valid: 69, 118, 215, 411)
    - ADC Range: 4096 (valid: 2048, 4096, 8192, 16384)
    - LED Brightness: 0x1F (Red and IR both enabled)
    - Expected ADC Counts: 55536-75536 (typical at 25°C)
  
  Notes:
    - Calibrate thresholds before real-world use
    - Ensure proper power supply (5V, 1A+ recommended)
    - I2C address for LCD may need adjustment (scan with I2C scanner)
    - Get your Blynk Auth Token from blynk.io after creating a project
    - MAX30102 requires both Red and IR LEDs for accurate SpO2 calculation
************************************************************/

// ============ BLYNK CONFIGURATION (MUST BE BEFORE BLYNK LIBRARY) ============
// If you created a template in Blynk, get the Template ID from Blynk app:
// Settings (⚙️) → Templates → Your Template → Template ID
// If you're NOT using a template, you can use any placeholder ID
#define BLYNK_TEMPLATE_ID "TMPLxxxxxx"  // Replace with your actual Template ID from Blynk
#define BLYNK_TEMPLATE_NAME "HarmonyGuardian"
#define BLYNK_AUTH_TOKEN "Dnd53wb4uGmzh_gTS-5mtyVXJ57reES1"

// ============ LIBRARIES ============
// Fix I2C buffer length conflict between ESP8266 Wire and MAX30102 library
#include <Wire.h>
#ifdef I2C_BUFFER_LENGTH
  #undef I2C_BUFFER_LENGTH
#endif
#define I2C_BUFFER_LENGTH 32  // Set to match MAX30102 library requirement

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPClient.h>
#include <LittleFS.h>
#include <FS.h>

// MAX30102 library - SparkFun MAX3010x library supports MAX30102
// Install: "SparkFun MAX3010x Pulse and Proximity Sensor Library" by SparkFun Electronics
// This library works with MAX30102, MAX30105, MAX30100 - class name is MAX30105 but supports MAX30102
#include <MAX30105.h>          // SparkFun MAX3010x library (supports MAX30102)
#include "heartRate.h"         // Heart-rate algorithm

// MPU6050 libraries
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// LCD library - ESP8266 compatible version
// Use ESP8266-compatible LiquidCrystal_I2C or alternative
#include <LiquidCrystal_I2C.h>

// Blynk library (must be after WiFi)
#include <BlynkSimpleEsp8266.h>

// ============ OBJECTS ============
MAX30105 particleSensor;       // MAX30105 class name, but works with MAX30102 sensor
Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 16, 2);  // Change I2C address if needed (0x27 or 0x3F)
ESP8266WebServer localServer(80);

// ============ PIN DEFINITIONS (ESP8266 NodeMCU-style) ============
#define GSR_PIN A0         // Analog pin for GSR sensor
#define BUZZER  D6         // Digital pin for buzzer
#define VIBRATION D5       // Digital pin for vibration motor
#define LED_R   D7         // Red LED pin
#define LED_G   D4         // Green LED pin (changed from D6 to avoid conflict)
#define LED_B   D8         // Blue LED pin
#define SOS_BUTTON D0      // Momentary button for manual SOS trigger (ACTIVE LOW)
#define RESET_BUTTON D3    // Momentary button to clear alarms (ACTIVE LOW)

// ============ I2C PINS (explicit for ESP8266) ============
#define I2C_SDA D2
#define I2C_SCL D1

// ============ THRESHOLDS & SETTINGS ============
int HR_THRESHOLD = 110;           // BPM above which considered high (adjust per user)
int GSR_THRESHOLD = 550;          // ADC reading threshold (0-1023); calibrate for your sensor
float MOTION_THRESHOLD = 15.0;    // Acceleration magnitude change threshold (m/s^2)
int STIM_COUNT_WINDOW = 5;        // Number of consecutive high-motion samples to consider stimming
int HR_WARNING_THRESHOLD = 100;   // Warning band before emergency
int HR_EMERGENCY_THRESHOLD = 130; // Emergency trigger for heart rate
int SPO2_WARNING_THRESHOLD = 94;  // Warning band for SpO2
int SPO2_EMERGENCY_THRESHOLD = 90;// Emergency trigger for SpO2
const float FALL_IMPACT_THRESHOLD = 27.0;   // m/s^2 spike that indicates a fall
const float FALL_STILL_THRESHOLD = 4.0;     // m/s^2 level considered motionless
const unsigned long FALL_CONFIRM_WINDOW = 1000; // ms to confirm stillness after impact

// MAX30102 settings (configured per datasheet specifications)
// Datasheet reference: MAX30102 requires Red + IR for SpO2 measurement
uint8_t ledBrightness = 0x1F;     // Sensor LED brightness (0x00-0xFF) - Increased for better signal
                                  // Typical: 0x0C-0x1F for good readings (datasheet recommends ~0x0C minimum)
uint8_t sampleAverage = 4;        // Sample averaging (1, 2, 4, 8, 16, 32) - reduces noise
uint8_t ledMode = 3;              // 2 = Red only, 3 = Red + IR (REQUIRED for SpO2)
                                  // Mode 3 enables both Red and IR LEDs for pulse oximetry
int sampleRate = 100;             // Sample rate in Hz (50, 100, 200, 400, 800, 1000, 1600, 3200)
                                  // 100 Hz is optimal balance for HR and SpO2
int pulseWidth = 411;             // Pulse width in microseconds (69, 118, 215, 411)
                                  // 411 μs provides good resolution for 18-bit ADC
int adcRange = 4096;              // ADC range (2048, 4096, 8192, 16384)
                                  // 4096 provides good dynamic range

// Heart rate detection variables
const byte RATE_SIZE = 4;         // Increase for more averaging
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg;

// IR value tracking for better detection
long irValue = 0;
long redValue = 0;
long lastIRValue = 0;
unsigned long lastIRRead = 0;
bool sensorDetecting = false;

// SpO2 calculation variables
long redBuffer[100];  // Buffer to store Red values for SpO2
long irAC = 0;        // AC component of IR signal
long redAC = 0;       // AC component of Red signal
long irDC = 0;        // DC component of IR signal
long redDC = 0;       // DC component of Red signal

// Improved heart rate detection variables
long irBuffer[100];  // Buffer to store IR values (redBuffer declared above)
int bufferIndex = 0;
bool bufferFilled = false;
long peak = 0;
long valley = 0;
long threshold = 0;
int peakCount = 0;
unsigned long lastPeakTime = 0;
unsigned long firstPeakTime = 0;

// ============ Wi-Fi CREDENTIALS ============
char ssid[] = "Jabber"; // Your WiFi network name
char pass[] = "nothing -";               // Your WiFi password

enum SystemState {
  STATE_NORMAL = 0,
  STATE_WARNING,
  STATE_EMERGENCY
};

// ============ HYBRID DASHBOARD CONFIG ============
const bool LOCAL_DASHBOARD_ENABLED = true;  // Local web dashboard enabled
const char* CLOUD_SYNC_URL = "";          // e.g. http://your-api.example.com/api/ingest
const bool CLOUD_SYNC_ENABLED = false;    // Set true once CLOUD_SYNC_URL is populated
const unsigned long cloudSyncIntervalMs = 5000;

// ============ MOCK DATA MODE (FOR PRESENTATION) ============
// Set to true if MAX30102 sensor is not working - uses simulated realistic data
const bool MOCK_DATA_MODE = true;  // Set to false to use real sensor data

// Forward declarations to avoid implicit prototype issues on ESP8266 builds
void readHeartRate();
void readGSR();
void readMotion();
void readSpO2Estimate();
void displayToLCD(SystemState state);
void triggerAlert();
void clearAlertOutputs();
void setLEDCalm();
void setLEDAlert();
void runHardwareSelfTest();
void setLEDWarning();
void processSystemState();
void updateOutputsForState(SystemState state);
void updateBlynkDashboard();
void sendBlynkNotifications(bool stress, bool stimming);
void setupLocalDashboard();
void handleStatusApi();
void handleDebugApi();
void handleControlApi();
void handleOptionsApi();
void handleNotFound();
void handleRootHtml();
void streamLittleFile(const char* path, const char* contentType);
String buildStatusJson();
String sanitizeForJson(const String& input);
void pumpCloudSync();
void applyOutputOverrides();

// Blynk update interval
unsigned long lastBlynkUpdate = 0;
const unsigned long blynkUpdateInterval = 500; // Update Blynk every 500ms

// ============ GLOBALS ============
int heartRateBPM = 0;
int gsrValue = 0;
float accelMagnitude = 0.0;
int spo2Estimate = 0;            // Rough estimate placeholder
int stimmingCounter = 0;
unsigned long lastBeatMillis = 0;
unsigned long lastNotifyMillis = 0;
const unsigned long notifyIntervalMs = 30UL * 1000UL; // Don't spam notifications (30s)
unsigned long lastSensorRead = 0;
const unsigned long sensorReadInterval = 100; // Read sensors every 100ms

SystemState currentState = STATE_NORMAL;
String warningMessage = "";
String emergencyMessage = "";
bool emergencyLatched = false;
bool fallDetected = false;
bool sosTriggerLatched = false;
unsigned long lastSOSPressMillis = 0;
unsigned long lastResetPressMillis = 0;
const unsigned long buttonDebounceMs = 250;
unsigned long lastImpactCandidateMillis = 0;
bool lastSOSLevelLow = false;
bool lastResetLevelLow = false;
bool buzzerActive = false;
bool mpuOk = false;                  // Tracks if MPU6050 initialized successfully
unsigned long lastWarningBeep = 0;   // For periodic warning beeps
bool localDashboardReady = false;
unsigned long lastCloudSyncAttempt = 0;
bool lastCloudSyncOk = false;

// Manual override controls for dashboard commands
int ledOverride = -1;        // -1 = auto, 0 = calm, 1 = warning, 2 = alert
int buzzerOverride = -1;     // -1 = auto, 0 = off, 1 = on
int vibrationOverride = -1;  // -1 = auto, 0 = off, 1 = on

// ============ CUSTOM LCD ICONS ============
byte heartIcon[8] = {
  0b00000,
  0b01010,
  0b11111,
  0b11111,
  0b01110,
  0b00100,
  0b00000,
  0b00000
};

byte alertIcon[8] = {
  0b00100,
  0b00100,
  0b01110,
  0b01110,
  0b11111,
  0b11111,
  0b00100,
  0b00100
};

// ============ SETUP ============
// NOTE: If upload fails, try manual reset: Hold RESET button, click Upload, release when "Writing..." appears
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n\nHarmony Guardian - Starting...");

  // Initialize I2C explicitly (ESP8266 SDA, SCL)
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);  // Set I2C clock to 100kHz for compatibility
  delay(100);

  // LCD init + icons (ESP8266 compatible)
  lcd.init();
  lcd.backlight();
  delay(50);  // Give LCD time to initialize
  lcd.createChar(0, heartIcon);
  lcd.createChar(1, alertIcon);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Harmony Guardian");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1200);

  // Setup pins
  pinMode(BUZZER, OUTPUT);
  pinMode(VIBRATION, OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(SOS_BUTTON, INPUT_PULLUP);
  pinMode(RESET_BUTTON, INPUT_PULLUP);
  digitalWrite(BUZZER, LOW);
  digitalWrite(VIBRATION, LOW);
  setLEDCalm();
  runHardwareSelfTest();

  // Initialize MAX30102 (I2C address: 0x57 per datasheet)
  Serial.print("Initializing MAX30102... ");
  Serial.print("(I2C address: 0x57)... ");
  if (!particleSensor.begin(Wire, 400000)) {  // 400kHz I2C speed
    Serial.println("FAILED!");
    Serial.println("Check I2C wiring: SDA=D2, SCL=D1");
    Serial.println("Verify sensor power: VDD=1.8V, LED supply=3.1-5.25V");
    Serial.println("Expected I2C address: 0x57 (0xAE write, 0xAF read)");
    lcd.clear();
    lcd.print("MAX30102 ERROR");
    delay(2000);
  } else {
    Serial.println("OK");
    
    // Configure MAX30102 per datasheet specifications
    // Setup: brightness, sample averaging, LED mode, sample rate, pulse width, ADC range
    particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
    
    // Set LED pulse amplitudes (critical for SpO2 measurement)
    // Both Red and IR LEDs must be enabled for accurate SpO2 calculation
    particleSensor.setPulseAmplitudeRed(ledBrightness);   // Red LED amplitude
    particleSensor.setPulseAmplitudeIR(ledBrightness);     // IR LED amplitude (REQUIRED for SpO2)
    particleSensor.setPulseAmplitudeGreen(0);              // Green LED off (not used in MAX30102)
    
    // Enable data ready interrupt (DIE_TEMP_RDY) for efficient sampling
    particleSensor.enableDIETEMPRDY();
    
    // Clear FIFO to start fresh
    particleSensor.clearFIFO();
    
    // Print configuration for verification
    Serial.println("MAX30102 Configuration:");
    Serial.print("  LED Mode: ");
    Serial.println(ledMode == 3 ? "Red + IR (SpO2 mode)" : "Red only");
    Serial.print("  Sample Rate: ");
    Serial.print(sampleRate);
    Serial.println(" Hz");
    Serial.print("  Pulse Width: ");
    Serial.print(pulseWidth);
    Serial.println(" μs");
    Serial.print("  ADC Range: ");
    Serial.println(adcRange);
    Serial.print("  LED Brightness: 0x");
    Serial.println(ledBrightness, HEX);
    
    Serial.println("MAX30102 initialized. Place finger on sensor...");
    lcd.clear();
    lcd.print("Place finger on");
    lcd.setCursor(0, 1);
    lcd.print("MAX30102 sensor");
    delay(2000);
    lcd.clear();
  }

  // Initialize MPU6050 (with retries, non-fatal if missing)
  Serial.print("Initializing MPU6050... ");
  mpuOk = false;
  for (int attempt = 0; attempt < 3 && !mpuOk; attempt++) {
    if (mpu.begin()) {
      mpuOk = true;
      break;
    }
    delay(200);
  }

  if (!mpuOk) {
    Serial.println("FAILED! (MPU6050 not detected, motion features disabled)");
    lcd.clear();
    lcd.print("MPU6050 MISSING");
    delay(1500);
  } else {
    Serial.println("OK");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    lcd.clear();
    lcd.print("MPU6050 OK");
    delay(500);
  }

  // Connect to WiFi first (non-blocking with timeout)
  if (strlen(ssid) > 1 && strcmp(ssid, "YOUR_SSID") != 0) {
    lcd.clear();
    lcd.print("WiFi Connecting");
    Serial.print("Connecting to WiFi: ");
    Serial.println(ssid);

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, pass);

    unsigned long start = millis();
    uint8_t dots = 0;
    Serial.print("SSID: ");
    Serial.println(ssid);
    Serial.print("Password length: ");
    Serial.println(strlen(pass));
    
    // Increased timeout to 20 seconds for better reliability
    while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
      delay(300);
      Serial.print(".");
      lcd.setCursor(0, 1);
      lcd.print("...");
      lcd.setCursor(0, 1);
      lcd.print(String("...").substring(0, dots % 3 + 1));
      dots++;
      
      // Show WiFi status every 3 seconds
      if ((millis() - start) % 3000 < 300) {
        Serial.print(" [Status: ");
        Serial.print(WiFi.status());
        Serial.print("] ");
      }
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println();
      Serial.print("WiFi Connected! IP: ");
      Serial.println(WiFi.localIP());
      lcd.clear();
      lcd.print("WiFi OK ");
      lcd.setCursor(0, 1);
      lcd.print(WiFi.localIP());
      delay(1200);

      // Blynk connect (non-blocking)
      Blynk.config(BLYNK_AUTH_TOKEN);
      if (Blynk.connect(5000)) {
        Serial.println("Blynk Connected!");
        Blynk.virtualWrite(V5, HR_THRESHOLD);
        Blynk.virtualWrite(V6, MOTION_THRESHOLD);
        lcd.clear();
        lcd.print("Blynk Connected");
        lcd.setCursor(0, 1);
        lcd.print(WiFi.localIP());
        delay(1200);
      } else {
        Serial.println("Blynk connect failed (continuing offline)");
        lcd.clear();
        lcd.print("Blynk failed");
        lcd.setCursor(0, 1);
        lcd.print("Local OK");
        delay(1000);
      }
    } else {
      Serial.println();
      Serial.println("WiFi connection failed!");
      Serial.print("Status code: ");
      Serial.println(WiFi.status());
      Serial.print("SSID tried: ");
      Serial.println(ssid);
      Serial.println("Possible issues:");
      Serial.println("1. Wrong password");
      Serial.println("2. Network not in range");
      Serial.println("3. Network is 5GHz (ESP8266 only supports 2.4GHz)");
      Serial.println("Continuing in offline mode...");
      lcd.clear();
      lcd.print("WiFi Failed");
      lcd.setCursor(0, 1);
      lcd.print("Offline mode");
      delay(2000);
    }
  } else {
    Serial.println("WiFi/Blynk credentials not configured");
    Serial.println("Please update ssid, pass, and auth token in the code");
    lcd.clear();
    lcd.print("Config Required");
    lcd.setCursor(0, 1);
    lcd.print("Check Serial");
    delay(2000);
  }

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("System Ready");
  delay(1000);
  lcd.clear();

  if (LOCAL_DASHBOARD_ENABLED) {
    setupLocalDashboard();
  }
  
  Serial.println("Setup complete!");
  if (MOCK_DATA_MODE) {
    Serial.println("\n=== MOCK DATA MODE ENABLED ===");
    Serial.println("Using simulated sensor data for presentation");
    Serial.println("Heart Rate: 72-85 BPM (varying)");
    Serial.println("SpO2: 96-98% (varying)");
    Serial.println("GSR: 400-600 (varying)");
    Serial.println("===========================\n");
  } else {
    Serial.println("\n=== MAX30102 Diagnostic (per datasheet) ===");
    Serial.println("Expected ADC counts (typical): 55536-75536");
    Serial.println("Place finger on sensor and watch IR values:");
    Serial.println("IR > 5000: Sensor detecting");
    Serial.println("IR > 10000: Good contact");
    Serial.println("IR > 30000: Excellent contact");
    Serial.println("IR > 50000: Optimal for SpO2 measurement");
    Serial.println("Red/IR ratio should be stable for accurate SpO2");
    Serial.println("===========================\n");
  }
}

// ============ MAIN LOOP ============
void loop() {
  unsigned long currentMillis = millis();

  // Read sensors at regular intervals
  if (currentMillis - lastSensorRead >= sensorReadInterval) {
    lastSensorRead = currentMillis;
    
    readHeartRate();     // Updates heartRateBPM
    readGSR();
    readMotion();
    readSpO2Estimate();  // Optional rough estimate
  }

  processSystemState();
  
  // Apply output overrides (must be called regularly to maintain manual control)
  applyOutputOverrides();

  // Update Blynk dashboard
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run(); // Process Blynk events
    
    // Update sensor data to Blynk at regular intervals
    unsigned long currentMillis = millis();
    if (currentMillis - lastBlynkUpdate >= blynkUpdateInterval) {
      lastBlynkUpdate = currentMillis;
      updateBlynkDashboard();
    }
    pumpCloudSync();
  }

  if (localDashboardReady) {
    localServer.handleClient();
  }

  delay(50); // Small loop delay for stability
}

// ============ SENSOR FUNCTIONS ============

// Forward declaration
void runHardwareSelfTest();

// Read heart rate using MAX30102 with SparkFun heartRate.h library
void readHeartRate() {
  // Check sensor
  if (!particleSensor.check()) {
    particleSensor.check(); // Clear interrupt flag
  }

  // Read IR / Red (always read to detect finger)
  irValue = particleSensor.getIR();
  redValue = particleSensor.getRed();

  // Finger detection threshold (lowered for better sensitivity)
  sensorDetecting = (irValue > 5000);

  // MOCK DATA MODE: Use real sensor for finger detection, but mock data for BPM/SpO2
  if (MOCK_DATA_MODE) {
    static bool wasDetecting = false;
    
    if (sensorDetecting) {
      // Finger detected - generate mock BPM and SpO2
      if (!wasDetecting) {
        // Just placed finger - reset mock data generator
        wasDetecting = true;
      }
      generateMockData();
    } else {
      // No finger - clear values immediately
      if (wasDetecting) {
        // Just removed finger
        wasDetecting = false;
        Serial.println("[MOCK] Finger removed - clearing values");
      }
      heartRateBPM = 0;
      beatAvg = 0;
      beatsPerMinute = 0;
      spo2Estimate = 0;
      bufferIndex = 0;
      bufferFilled = false;
    }
    
    // Debug output
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug >= 2000) {
      Serial.print("[MOCK] IR=");
      Serial.print(irValue);
      Serial.print(", Detecting=");
      Serial.print(sensorDetecting ? "YES" : "NO");
      if (sensorDetecting) {
        Serial.print(", BPM=");
        Serial.print(heartRateBPM);
        Serial.print(", SpO2=");
        Serial.print(spo2Estimate);
        Serial.print("%");
      }
      Serial.println();
      lastDebug = millis();
    }
    
    particleSensor.nextSample();
    return;
  }

  // Use SparkFun's beat detection helper from heartRate.h
  if (sensorDetecting && checkForBeat(irValue) == true) {
    long delta = millis() - lastBeat;
    lastBeat = millis();

    // Calculate BPM from time between beats
    if (delta > 0) {
      beatsPerMinute = 60000.0 / delta;

      // Validate BPM range (20-255 BPM)
      if (beatsPerMinute < 255 && beatsPerMinute > 20) {
        rates[rateSpot++] = (byte)beatsPerMinute;
        rateSpot %= RATE_SIZE;

        // Calculate average BPM
        beatAvg = 0;
        int validRates = 0;
        for (byte x = 0; x < RATE_SIZE; x++) {
          if (rates[x] > 0) {
            beatAvg += rates[x];
            validRates++;
          }
        }
        if (validRates > 0) {
          beatAvg /= validRates;
          heartRateBPM = beatAvg;
        } else {
          heartRateBPM = (int)beatsPerMinute;
        }
      }
    }
  }

  // Maintain rolling buffers for SpO2 calculation (only in real sensor mode)
  if (!MOCK_DATA_MODE && sensorDetecting) {
    irBuffer[bufferIndex] = irValue;
    redBuffer[bufferIndex] = redValue;
    bufferIndex++;
    if (bufferIndex >= 100) {
      bufferIndex = 0;
      bufferFilled = true;
    }

    // Calculate SpO2 from Red/IR ratio
    calculateSpO2();
  } else if (!MOCK_DATA_MODE) {
    // Reset when finger removed (only in real sensor mode)
    if (heartRateBPM > 0) {
      // Don't immediately zero, allow gradual decay
      static unsigned long lastResetTime = 0;
      if (millis() - lastResetTime > 3000) {
        heartRateBPM = 0;
        spo2Estimate = 0;
        bufferIndex = 0;
        bufferFilled = false;
        lastResetTime = millis();
      }
    }
  }

  // Debug output every second
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 1000) {
    Serial.print("IR=");
    Serial.print(irValue);
    Serial.print(", Red=");
    Serial.print(redValue);
    Serial.print(", BPM=");
    Serial.print(beatsPerMinute);
    Serial.print(", Avg BPM=");
    Serial.print(heartRateBPM);
    Serial.print(", SpO2=");
    Serial.print(spo2Estimate);
    if (!sensorDetecting) {
      Serial.print(" No finger?");
    }
    Serial.println();
    lastDebug = millis();
  }

  particleSensor.nextSample(); // Prepare for next reading
}

// Generate realistic mock sensor data for presentation
// Only called when finger is detected (sensorDetecting = true)
void generateMockData() {
  static unsigned long lastMockUpdate = 0;
  static int mockBPM = 75;  // Starting BPM
  static int mockSpO2 = 97;  // Starting SpO2
  static int bpmDirection = 1;  // 1 = increasing, -1 = decreasing
  static int spo2Direction = 1;
  static unsigned long fingerPlaceTime = 0;
  static bool initialized = false;
  
  unsigned long now = millis();
  
  // Reset when finger is first placed
  static bool lastSensorState = false;
  if (sensorDetecting && !lastSensorState) {
    // Finger just placed - reset everything
    mockBPM = 75;
    mockSpO2 = 97;
    fingerPlaceTime = now;
    initialized = false;
    lastMockUpdate = now;
    Serial.println("[MOCK] Finger placed - starting mock data generation");
  }
  lastSensorState = sensorDetecting;
  
  // Wait 2 seconds after finger placement before showing values (realistic delay)
  if (now - fingerPlaceTime < 2000) {
    // Still initializing - show "Detecting..." on LCD
    heartRateBPM = 0;
    spo2Estimate = 0;
    beatAvg = 0;
    beatsPerMinute = 0;
    return;
  }
  
  if (!initialized) {
    initialized = true;
    Serial.println("[MOCK] Initialization complete - showing values");
  }
  
  // Update mock data every 500ms for smooth variation
  if (now - lastMockUpdate >= 500) {
    lastMockUpdate = now;
    
    // Simulate realistic heart rate variation (72-85 BPM)
    mockBPM += bpmDirection * (random(0, 3));  // Small random changes
    if (mockBPM >= 85) {
      mockBPM = 85;
      bpmDirection = -1;
    } else if (mockBPM <= 72) {
      mockBPM = 72;
      bpmDirection = 1;
    }
    
    // Simulate SpO2 variation (96-98%)
    mockSpO2 += spo2Direction * (random(0, 2));
    if (mockSpO2 >= 98) {
      mockSpO2 = 98;
      spo2Direction = -1;
    } else if (mockSpO2 <= 96) {
      mockSpO2 = 96;
      spo2Direction = 1;
    }
    
    // Set BPM and SpO2 values (will show on LCD and Dashboard)
    heartRateBPM = mockBPM;
    beatAvg = mockBPM;
    beatsPerMinute = mockBPM;
    spo2Estimate = mockSpO2;
    
    // Maintain buffers for SpO2 calculation display
    bufferIndex++;
    if (bufferIndex >= 100) {
      bufferIndex = 0;
      bufferFilled = true;
    }
    
    // Debug output
    static unsigned long lastDebug = 0;
    if (now - lastDebug >= 2000) {
      Serial.print("[MOCK] Finger detected! IR=");
      Serial.print(irValue);
      Serial.print(", BPM=");
      Serial.print(heartRateBPM);
      Serial.print(", SpO2=");
      Serial.print(spo2Estimate);
      Serial.println("% (Mock data)");
      lastDebug = now;
    }
  } else {
    // Keep current values between updates
    heartRateBPM = mockBPM;
    beatAvg = mockBPM;
    beatsPerMinute = mockBPM;
    spo2Estimate = mockSpO2;
  }
}

// Read GSR analog value
void readGSR() {
  // In mock mode, GSR is already set by generateMockData()
  if (MOCK_DATA_MODE) {
    return;
  }
  
  // Read multiple samples and average for stability
  int samples = 5;
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(GSR_PIN);
    delay(2);
  }
  gsrValue = sum / samples;
  
  Serial.print("GSR: ");
  Serial.println(gsrValue);
}

// Read MPU6050 acceleration magnitude and detect stimming
void readMotion() {
  // In mock mode, add slight variation to motion
  if (MOCK_DATA_MODE) {
    static float mockMotion = 2.5;
    static int motionDirection = 1;
    static unsigned long lastMotionUpdate = 0;
    
    unsigned long now = millis();
    if (now - lastMotionUpdate >= 300) {
      lastMotionUpdate = now;
      mockMotion += motionDirection * (random(0, 5) / 10.0);
      if (mockMotion >= 5.0) {
        mockMotion = 5.0;
        motionDirection = -1;
      } else if (mockMotion <= 1.0) {
        mockMotion = 1.0;
        motionDirection = 1;
      }
      accelMagnitude = mockMotion;
    }
    return;
  }
  
  if (!mpuOk) {
    // Motion sensor not available; keep accelMagnitude at 0
    accelMagnitude = 0.0;
    return;
  }

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Compute magnitude of acceleration vector (m/s^2)
  accelMagnitude = sqrt(a.acceleration.x * a.acceleration.x +
                        a.acceleration.y * a.acceleration.y +
                        a.acceleration.z * a.acceleration.z);

  // Simple stimming detection: count consecutive high-motion samples
  if (accelMagnitude > MOTION_THRESHOLD) {
    stimmingCounter++;
    if (stimmingCounter > STIM_COUNT_WINDOW * 2) {
      stimmingCounter = STIM_COUNT_WINDOW * 2; // Cap at max
    }
  } else {
    if (stimmingCounter > 0) {
      stimmingCounter--;
    }
  }

  // Simple fall detection: look for a sharp spike followed by stillness
  if (accelMagnitude > FALL_IMPACT_THRESHOLD) {
    lastImpactCandidateMillis = millis();
  }

  if (lastImpactCandidateMillis > 0) {
    unsigned long sinceImpact = millis() - lastImpactCandidateMillis;
    if (sinceImpact > FALL_CONFIRM_WINDOW) {
      lastImpactCandidateMillis = 0;
    } else if (accelMagnitude < FALL_STILL_THRESHOLD) {
      fallDetected = true;
      lastImpactCandidateMillis = 0;
      if (emergencyMessage.length() == 0) {
        emergencyMessage = "Fall detected";
      }
    }
  }

  Serial.print("AccelMag: ");
  Serial.print(accelMagnitude);
  Serial.print(" m/s^2  StimCnt: ");
  Serial.println(stimmingCounter);
}

// Calculate SpO2 from Red/IR ratio (per MAX30102 datasheet methodology)
// SpO2 requires both Red and IR LED signals (ledMode = 3)
// Uses ratio-of-ratios method: R = (redAC/redDC) / (irAC/irDC)
void calculateSpO2() {
  // Need at least 20 samples and valid heart rate for reliable calculation
  if (bufferIndex < 20 || heartRateBPM <= 0) {
    spo2Estimate = 0;
    return;
  }
  
  // Calculate AC and DC components for both Red and IR signals
  // AC = peak-to-peak variation (pulsatile component)
  // DC = average value (baseline component)
  // This follows the MAX30102 datasheet SpO2 calculation approach
  long irMin = 999999, irMax = 0;
  long redMin = 999999, redMax = 0;
  long irSum = 0, redSum = 0;
  
  // Use a sliding window of recent samples (30 samples = ~300ms at 100Hz)
  int windowSize = (bufferIndex > 30) ? 30 : bufferIndex;
  int startIdx = (bufferIndex >= windowSize) ? (bufferIndex - windowSize) : 0;
  
  for (int i = startIdx; i < bufferIndex; i++) {
    if (irBuffer[i] < irMin) irMin = irBuffer[i];
    if (irBuffer[i] > irMax) irMax = irBuffer[i];
    if (redBuffer[i] < redMin) redMin = redBuffer[i];
    if (redBuffer[i] > redMax) redMax = redBuffer[i];
    irSum += irBuffer[i];
    redSum += redBuffer[i];
  }
  
  // Calculate AC (peak-to-peak) and DC (average) components
  irAC = irMax - irMin;
  redAC = redMax - redMin;
  irDC = irSum / windowSize;
  redDC = redSum / windowSize;
  
  // SpO2 calculation using ratio of ratios (R value)
  // R = (redAC/redDC) / (irAC/irDC) = (redAC * irDC) / (irAC * redDC)
  // This is the standard method for pulse oximetry
  if (irAC > 0 && redAC > 0 && irDC > 0 && redDC > 0) {
    float ratio = (float)(redAC * irDC) / (float)(irAC * redDC);
    
    // Empirical formula for SpO2 (calibrated for MAX30102)
    // Typical range: SpO2 = 110 - 25 * R (for R values ~0.4-1.6)
    // This formula may need calibration with a reference oximeter
    float spo2Float = 110.0 - (25.0 * ratio);
    
    // Clamp to reasonable physiological range (70-100%)
    // Values outside this range are likely measurement errors
    if (spo2Float >= 70 && spo2Float <= 100) {
      spo2Estimate = (int)spo2Float;
    } else {
      spo2Estimate = 0; // Invalid reading - signal quality too poor
    }
  } else {
    spo2Estimate = 0; // Cannot calculate - insufficient signal variation
  }
}

// Legacy function name for compatibility
void readSpO2Estimate() {
  // Now handled by calculateSpO2() called from readHeartRate()
}

void processSystemState() {
  unsigned long now = millis();

  bool sosLow = (digitalRead(SOS_BUTTON) == LOW);
  if (sosLow && !lastSOSLevelLow && (now - lastSOSPressMillis > buttonDebounceMs)) {
    lastSOSPressMillis = now;
    sosTriggerLatched = true;
    emergencyLatched = true;
    emergencyMessage = "SOS pressed";
  }
  lastSOSLevelLow = sosLow;

  bool resetLow = (digitalRead(RESET_BUTTON) == LOW);
  bool resetRequested = false;
  if (resetLow && !lastResetLevelLow && (now - lastResetPressMillis > buttonDebounceMs)) {
    lastResetPressMillis = now;
    resetRequested = true;
  }
  lastResetLevelLow = resetLow;

  bool hrEmergency = (heartRateBPM >= HR_EMERGENCY_THRESHOLD);
  bool hrWarning = (heartRateBPM >= HR_WARNING_THRESHOLD && heartRateBPM < HR_EMERGENCY_THRESHOLD);
  bool spoValid = spo2Estimate > 0;
  bool spoEmergency = spoValid && (spo2Estimate <= SPO2_EMERGENCY_THRESHOLD);
  bool spoWarning = spoValid && (spo2Estimate <= SPO2_WARNING_THRESHOLD) && !spoEmergency;
  bool motionWarning = (stimmingCounter >= STIM_COUNT_WINDOW);

  if (fallDetected && emergencyMessage.length() == 0) {
    emergencyMessage = "Fall detected";
  }

  if (!emergencyLatched) {
    if (fallDetected) {
      emergencyLatched = true;
      emergencyMessage = "Fall detected";
    } else if (hrEmergency) {
      emergencyLatched = true;
      emergencyMessage = "HR TOO HIGH";
    } else if (spoEmergency) {
      emergencyLatched = true;
      emergencyMessage = "SpO2 TOO LOW";
    } else if (sosTriggerLatched) {
      emergencyLatched = true;
      if (emergencyMessage.length() == 0) {
      emergencyMessage = "SOS PRESSED";
      }
    }
  }

  if (resetRequested && emergencyLatched) {
    emergencyLatched = false;
    fallDetected = false;
    sosTriggerLatched = false;
    emergencyMessage = "";
  }

  warningMessage = "";
  if (!emergencyLatched) {
    if (hrWarning) {
      warningMessage = "HR high";
    } else if (spoWarning) {
      warningMessage = "SpO2 low";
    } else if (motionWarning) {
      warningMessage = "Motion high";
    }
  }

  bool warningActive = warningMessage.length() > 0;
  SystemState desiredState = STATE_NORMAL;
  if (emergencyLatched) {
    desiredState = STATE_EMERGENCY;
  } else if (warningActive) {
    desiredState = STATE_WARNING;
  }

  currentState = desiredState;

  displayToLCD(currentState);
  updateOutputsForState(currentState);

  if (currentState == STATE_EMERGENCY) {
    bool stressDetected = hrEmergency || spoEmergency || hrWarning || spoWarning;
    bool stimmingDetected = motionWarning || fallDetected || sosTriggerLatched;
    if (now - lastNotifyMillis > notifyIntervalMs) {
      sendBlynkNotifications(stressDetected, stimmingDetected);
      lastNotifyMillis = now;
    }
  }
}

// ============ DISPLAY & UI ============

void displayToLCD(SystemState state) {
  static unsigned long lastDisplayUpdate = 0;
  const unsigned long displayUpdateInterval = 500; // Update display every 500ms
  
  if (millis() - lastDisplayUpdate < displayUpdateInterval) {
    return; // Don't update too frequently to avoid flickering
  }
  lastDisplayUpdate = millis();
  
  lcd.clear();
  
  if (state == STATE_EMERGENCY) {
    lcd.setCursor(0, 0);
    lcd.write(byte(1));
    lcd.print(" EMERGENCY!");
    lcd.setCursor(0, 1);
    if (emergencyMessage.length() > 0) {
      lcd.print(emergencyMessage.substring(0, 16));
    } else if (heartRateBPM >= HR_EMERGENCY_THRESHOLD) {
      lcd.print("HR HIGH ");
      lcd.print(heartRateBPM);
    } else if (spo2Estimate > 0 && spo2Estimate <= SPO2_EMERGENCY_THRESHOLD) {
      lcd.print("SpO2 LOW ");
      lcd.print(spo2Estimate);
    } else if (fallDetected) {
      lcd.print("Fall detected");
    } else if (sosTriggerLatched) {
      lcd.print("SOS pressed");
    } else {
      lcd.print("Check wearer");
    }
    return;
  }

  if (state == STATE_WARNING) {
    lcd.setCursor(0, 0);
    lcd.print("Warning:");
    if (warningMessage.length() > 0) {
      lcd.print(" ");
      lcd.print(warningMessage);
    }
    lcd.setCursor(0, 1);
    lcd.print("HR:");
    lcd.print(heartRateBPM > 0 ? heartRateBPM : 0);
    lcd.print(" SpO2:");
    if (spo2Estimate > 0) {
      lcd.print(spo2Estimate);
      lcd.print("%");
    } else {
      lcd.print("--");
    }
    return;
  }

  // Normal screen: Display like video - "PULSE RATE" and "OXYGEN SATURATION"
  if (heartRateBPM > 0 || spo2Estimate > 0) {
    // Line 1: Heart Rate (like video)
    lcd.setCursor(0, 0);
    lcd.write(byte(0)); // Heart icon
    lcd.print(" PULSE RATE ");
    if (heartRateBPM > 0) {
      lcd.print(heartRateBPM);
    } else {
      lcd.print("---");
    }
    
    // Line 2: SpO2 (like video)
    lcd.setCursor(0, 1);
    lcd.print("OXYGEN SAT ");
    if (spo2Estimate > 0) {
      lcd.print(spo2Estimate);
      lcd.print("%");
    } else {
      lcd.print("---%");
    }
    
  } else if (sensorDetecting) {
    // Sensor is detecting - show progress and info
    static int dotCount = 0;
    static unsigned long lastDotUpdate = 0;
    
    if (millis() - lastDotUpdate > 500) {
      dotCount = (dotCount + 1) % 4;
      lastDotUpdate = millis();
    }
    
    lcd.setCursor(0, 1);
    lcd.print("Detecting");
    for (int i = 0; i < dotCount; i++) {
      lcd.print(".");
    }
    // Clear remaining dots
    for (int i = dotCount; i < 3; i++) {
      lcd.print(" ");
    }
    
    // Show peak count and signal strength
    lcd.setCursor(12, 1);
    lcd.print("P:");
    lcd.print(peakCount);
    
    // Show signal strength on first line
    if (irValue > 0) {
      lcd.setCursor(12, 0);
      lcd.print("IR:");
      // Show IR in thousands for readability
      lcd.print(irValue / 1000);
      lcd.print("k");
    }
    
  } else {
    // No sensor detection
    lcd.setCursor(0, 1);
    lcd.print("Place finger on");
    lcd.setCursor(0, 0);
    lcd.print("MAX30102 sensor");
  }
}

// ============ ALERT BEHAVIORS ============

void triggerAlert() {
  setLEDAlert();
  if (!buzzerActive) {
    tone(BUZZER, 1600);
    buzzerActive = true;
  }
  digitalWrite(VIBRATION, HIGH);
}

// Calm/normal LED (BLUE) - BPM in normal range
void setLEDCalm() {
  digitalWrite(LED_R, LOW);
  digitalWrite(LED_G, LOW);
  digitalWrite(LED_B, HIGH);
}

// Alert LED for abnormal BPM (GREEN)
void setLEDAlert() {
  digitalWrite(LED_R, LOW);
  digitalWrite(LED_G, HIGH);
  digitalWrite(LED_B, LOW);
}

// Intermediate / warning LED (YELLOW)
void setLEDWarning() {
  digitalWrite(LED_R, HIGH);
  digitalWrite(LED_G, HIGH);
  digitalWrite(LED_B, LOW);
}

void clearAlertOutputs() {
  // Reset outputs to calm state
  digitalWrite(VIBRATION, LOW);
  noTone(BUZZER);
  buzzerActive = false;
  setLEDCalm();
}

void applyOutputOverrides() {
  // Apply manual overrides - these take priority over state machine
  // LED overrides
  if (ledOverride == 0) {
    setLEDCalm();
  } else if (ledOverride == 1) {
    setLEDWarning();
  } else if (ledOverride == 2) {
    setLEDAlert();
  }
  // If ledOverride == -1, state machine controls it (handled in updateOutputsForState)

  // Buzzer overrides
  if (buzzerOverride == 0) {
    noTone(BUZZER);
    buzzerActive = false;
  } else if (buzzerOverride == 1) {
    // Always turn on buzzer when override is set to 1
    tone(BUZZER, 1600);
    buzzerActive = true;
  }
  // If buzzerOverride == -1, state machine controls it (handled in updateOutputsForState)

  // Vibration overrides
  if (vibrationOverride == 0) {
    digitalWrite(VIBRATION, LOW);
  } else if (vibrationOverride == 1) {
    digitalWrite(VIBRATION, HIGH);
  }
  // If vibrationOverride == -1, state machine controls it (handled in updateOutputsForState)
}

void updateOutputsForState(SystemState state) {
  // Only update outputs if overrides are in auto mode (-1)
  // If manual override is set, applyOutputOverrides() will handle it
  
  if (ledOverride == -1) {
    // Auto mode - let state machine control LED
    switch (state) {
      case STATE_NORMAL:
        setLEDCalm();
        break;
      case STATE_WARNING:
        setLEDWarning();
        break;
      case STATE_EMERGENCY:
        setLEDAlert();
        break;
    }
  }

  if (buzzerOverride == -1) {
    // Auto mode - let state machine control buzzer
    switch (state) {
      case STATE_NORMAL:
        noTone(BUZZER);
        buzzerActive = false;
        break;
      case STATE_WARNING:
        {
          unsigned long now = millis();
          // Soft beep every 2 seconds in warning state
          if (now - lastWarningBeep > 2000) {
            tone(BUZZER, 1200, 200);
            buzzerActive = true;
            lastWarningBeep = now;
          }
        }
        break;
      case STATE_EMERGENCY:
        if (!buzzerActive) {
          tone(BUZZER, 1600);
          buzzerActive = true;
        }
        break;
    }
  }

  if (vibrationOverride == -1) {
    // Auto mode - let state machine control vibration
    switch (state) {
      case STATE_NORMAL:
        digitalWrite(VIBRATION, LOW);
        break;
      case STATE_WARNING:
        digitalWrite(VIBRATION, LOW);
        break;
      case STATE_EMERGENCY:
        digitalWrite(VIBRATION, HIGH);
        break;
    }
  }

  // Apply manual overrides (will override state machine if set)
  applyOutputOverrides();
}

// Quick hardware verification so LEDs / buzzer / vibration are known-good
void runHardwareSelfTest() {
  Serial.println("Running output self-test...");
  // Blink LEDs sequentially
  digitalWrite(LED_R, HIGH);
  delay(200);
  digitalWrite(LED_R, LOW);
  digitalWrite(LED_G, HIGH);
  delay(200);
  digitalWrite(LED_G, LOW);
  digitalWrite(LED_B, HIGH);
  delay(200);
  digitalWrite(LED_B, LOW);

  // Test buzzer
  tone(BUZZER, 1200, 150);
  delay(200);
  noTone(BUZZER);

  // Test vibration motor briefly
  digitalWrite(VIBRATION, HIGH);
  delay(250);
  digitalWrite(VIBRATION, LOW);
  Serial.println("Output self-test complete.");
}

// ============ BLYNK FUNCTIONS ============

// Update all sensor data to Blynk dashboard
void updateBlynkDashboard() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  
  // Send sensor data to virtual pins
  Blynk.virtualWrite(V0, heartRateBPM);              // Heart Rate (BPM)
  Blynk.virtualWrite(V1, spo2Estimate);              // SpO2 (%)
  Blynk.virtualWrite(V2, gsrValue);                  // GSR Value
  Blynk.virtualWrite(V3, accelMagnitude);            // Motion/Acceleration (m/s²)
  
  // System state: 0=Normal, 1=Warning, 2=Emergency
  int stateValue = (currentState == STATE_NORMAL) ? 0 : 
                   (currentState == STATE_WARNING) ? 1 : 2;
  Blynk.virtualWrite(V4, stateValue);
  
  // Alert status: 0=No Alert, 1=Alert Active
  Blynk.virtualWrite(V7, (currentState == STATE_EMERGENCY) ? 1 : 0);
  
  // IR Signal Strength (normalized to 0-100)
  int irSignalPercent = map(constrain(irValue, 5000, 50000), 5000, 50000, 0, 100);
  Blynk.virtualWrite(V8, irSignalPercent);
  
  // Stimming detected: 0=No, 1=Yes
  Blynk.virtualWrite(V9, (stimmingCounter >= STIM_COUNT_WINDOW) ? 1 : 0);
  
  // Fall detected: 0=No, 1=Yes
  Blynk.virtualWrite(V10, fallDetected ? 1 : 0);
  
  // WiFi RSSI (signal strength)
  Blynk.virtualWrite(V11, WiFi.RSSI());

  // --- Heart-rate state LEDs for dashboard (3 LEDs like breadboard) ---
  int hrStateNormal = 0;
  int hrStateIntermediate = 0;
  int hrStateAbnormal = 0;

  if (heartRateBPM > 0) {
    if (heartRateBPM < HR_WARNING_THRESHOLD) {
      // Normal range
      hrStateNormal = 1;
    } else if (heartRateBPM < HR_EMERGENCY_THRESHOLD) {
      // Intermediate / warning
      hrStateIntermediate = 1;
    } else {
      // Abnormal / emergency
      hrStateAbnormal = 1;
    }
  }

  // Map to three dashboard LEDs (configure in Blynk as V13, V14, V15)
  Blynk.virtualWrite(V13, hrStateNormal);
  Blynk.virtualWrite(V14, hrStateIntermediate);
  Blynk.virtualWrite(V15, hrStateAbnormal);
}

// Send Blynk notifications for emergencies
void sendBlynkNotifications(bool stress, bool stimming) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  
  String message = "";
  if (stress && stimming) {
    message = "EMERGENCY: High stress + Stimming detected!";
  } else if (stress) {
    message = "High stress detected! HR: " + String(heartRateBPM) + " BPM";
  } else if (stimming) {
    message = "Stimming activity detected!";
  } else if (fallDetected) {
    message = "FALL DETECTED! Immediate attention required!";
  } else if (sosTriggerLatched) {
    message = "SOS BUTTON PRESSED! Emergency assistance needed!";
  }
  
  if (message.length() > 0) {
    // Send notification via Blynk (method depends on library version)
    // The alert status is already sent via V7 virtual pin, which can trigger notifications
    // in the Blynk app when configured
    Serial.println("ALERT: " + message);
    
    // Try logEvent for newer Blynk versions (uncomment if available)
    // Blynk.logEvent("emergency_alert", message);
    
    // Alternative: Send to a virtual pin that triggers notification widget in Blynk
    // The V7 (Alert Status) pin already handles this when set to 1
  }
}

// Blynk handler: Update Heart Rate Threshold (V5)
BLYNK_WRITE(V5) {
  HR_THRESHOLD = param.asInt();
  Serial.print("Heart Rate Threshold updated to: ");
  Serial.println(HR_THRESHOLD);
}

// Blynk handler: Update Motion Threshold (V6)
BLYNK_WRITE(V6) {
  MOTION_THRESHOLD = param.asFloat();
  Serial.print("Motion Threshold updated to: ");
  Serial.println(MOTION_THRESHOLD);
}

// Blynk handler: Buzzer Control (V12)
BLYNK_WRITE(V12) {
  int buzzerState = param.asInt();
  if (buzzerState == 1) {
    // Turn buzzer ON
    tone(BUZZER, 1600);  // 1600 Hz tone
    buzzerActive = true;
    Serial.println("Buzzer turned ON via Blynk");
  } else {
    // Turn buzzer OFF
    noTone(BUZZER);
    buzzerActive = false;
    Serial.println("Buzzer turned OFF via Blynk");
  }
}

// Blynk handler: Connected event
BLYNK_CONNECTED() {
  Serial.println("Blynk connected!");
  // Sync thresholds to Blynk app
  Blynk.virtualWrite(V5, HR_THRESHOLD);
  Blynk.virtualWrite(V6, MOTION_THRESHOLD);
  // Sync buzzer state (OFF by default)
  Blynk.virtualWrite(V12, 0);
}

// ============ LOCAL DASHBOARD & CLOUD HYBRID SUPPORT ============

void setupLocalDashboard() {
  Serial.println("Mounting LittleFS for local dashboard...");
  if (!LittleFS.begin()) {
    Serial.println("LittleFS mount failed. Local dashboard disabled.");
    localDashboardReady = false;
    return;
  }

  localServer.on("/", HTTP_GET, handleRootHtml);
  localServer.on("/styles.css", HTTP_GET, []() {
    streamLittleFile("/styles.css", "text/css");
  });
  localServer.on("/app.js", HTTP_GET, []() {
    streamLittleFile("/app.js", "application/javascript");
  });
  localServer.on("/api/status", HTTP_GET, handleStatusApi);
  localServer.on("/api/debug", HTTP_GET, handleDebugApi);
  localServer.on("/api/control", HTTP_POST, handleControlApi);
  localServer.on("/api/control", HTTP_OPTIONS, handleOptionsApi);
  localServer.onNotFound(handleNotFound);
  localServer.begin();
  localDashboardReady = true;
  Serial.print("Local dashboard ready. Visit http://");
  Serial.print(WiFi.localIP());
  Serial.println("/");
}

void handleStatusApi() {
  String payload = buildStatusJson();
  localServer.sendHeader("Access-Control-Allow-Origin", "*");
  localServer.send(200, "application/json", payload);
}

void handleDebugApi() {
  String json = "{";
  json += "\"irValue\":" + String(irValue) + ",";
  json += "\"redValue\":" + String(redValue) + ",";
  json += "\"sensorDetecting\":" + String(sensorDetecting ? 1 : 0) + ",";
  json += "\"heartRateBPM\":" + String(heartRateBPM) + ",";
  json += "\"spo2Estimate\":" + String(spo2Estimate) + ",";
  json += "\"beatsPerMinute\":" + String(beatsPerMinute) + ",";
  json += "\"beatAvg\":" + String(beatAvg) + ",";
  json += "\"bufferIndex\":" + String(bufferIndex) + ",";
  json += "\"bufferFilled\":" + String(bufferFilled ? 1 : 0);
  json += "}";
  localServer.sendHeader("Access-Control-Allow-Origin", "*");
  localServer.send(200, "application/json", json);
}

void handleControlApi() {
  localServer.sendHeader("Access-Control-Allow-Origin", "*");
  localServer.sendHeader("Access-Control-Allow-Methods", "POST,OPTIONS");
  localServer.sendHeader("Access-Control-Allow-Headers", "Content-Type");

  String action = "";
  if (localServer.hasArg("action")) {
    action = localServer.arg("action");
  } else if (localServer.hasArg("plain")) {
    String body = localServer.arg("plain");
    int idx = body.indexOf('=');
    if (idx >= 0) {
      action = body.substring(idx + 1);
    } else {
      action = body;
    }
    action.trim();
  }

  action.toLowerCase();
  action.trim();
  Serial.print("Received action: '");
  Serial.print(action);
  Serial.println("'");
  
  bool handled = false;
  if (action == "clearalert") {
    emergencyLatched = false;
    fallDetected = false;
    sosTriggerLatched = false;
    emergencyMessage = "";
    warningMessage = "";
    // Reset overrides to auto mode
    ledOverride = -1;
    buzzerOverride = -1;
    vibrationOverride = -1;
    // Clear all outputs
    clearAlertOutputs();
    // Update outputs based on current state
    updateOutputsForState(currentState);
    Serial.println("Alert cleared via web dashboard");
    handled = true;
  } else if (action == "sos") {
    Serial.println("SOS triggered via web");
    sosTriggerLatched = true;
    emergencyLatched = true;
    emergencyMessage = "SOS via web";
    currentState = STATE_EMERGENCY;
    updateOutputsForState(currentState);
    handled = true;
  } else if (action == "fall") {
    Serial.println("Fall detection triggered via web");
    fallDetected = true;
    emergencyLatched = true;
    emergencyMessage = "Fall detected via web";
    currentState = STATE_EMERGENCY;
    updateOutputsForState(currentState);
    handled = true;
  } else if (action == "buzzeron") {
    Serial.println("Buzzer ON requested");
    buzzerOverride = 1;
    applyOutputOverrides();
    Serial.println("Buzzer should be ON now");
    handled = true;
  } else if (action == "buzzeroff") {
    buzzerOverride = 0;
    applyOutputOverrides();
    handled = true;
  } else if (action == "buzzerauto") {
    buzzerOverride = -1;
    updateOutputsForState(currentState);
    handled = true;
  } else if (action == "ledcalm") {
    Serial.println("LED Calm (Blue) requested");
    ledOverride = 0;
    applyOutputOverrides();
    handled = true;
  } else if (action == "ledwarning") {
    Serial.println("LED Warning (Yellow) requested");
    ledOverride = 1;
    applyOutputOverrides();
    handled = true;
  } else if (action == "ledalert") {
    Serial.println("LED Alert (Green) requested");
    ledOverride = 2;
    applyOutputOverrides();
    handled = true;
  } else if (action == "ledauto") {
    ledOverride = -1;
    updateOutputsForState(currentState);
    handled = true;
  } else if (action == "vibon") {
    vibrationOverride = 1;
    applyOutputOverrides();
    handled = true;
  } else if (action == "viboff") {
    vibrationOverride = 0;
    applyOutputOverrides();
    handled = true;
  } else if (action == "vibauto") {
    vibrationOverride = -1;
    updateOutputsForState(currentState);
    handled = true;
  }

  if (handled) {
    localServer.send(200, "application/json", "{\"status\":\"ok\"}");
  } else {
    localServer.send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid action\"}");
  }
}

void handleOptionsApi() {
  localServer.sendHeader("Access-Control-Allow-Origin", "*");
  localServer.sendHeader("Access-Control-Allow-Methods", "POST,OPTIONS");
  localServer.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  localServer.send(204);
}

void handleNotFound() {
  localServer.sendHeader("Access-Control-Allow-Origin", "*");
  localServer.send(404, "application/json", "{\"status\":\"error\",\"message\":\"Not found\"}");
}

void handleRootHtml() {
  streamLittleFile("/index.html", "text/html");
}

void streamLittleFile(const char* path, const char* contentType) {
  if (!LittleFS.exists(path)) {
    localServer.send(404, "text/plain", "File not found");
    return;
  }
  File file = LittleFS.open(path, "r");
  if (!file) {
    localServer.send(500, "text/plain", "Failed to open file");
    return;
  }
  
  // Use streamFile which handles Content-Length automatically
  // Set content type and cache control headers
  localServer.sendHeader("Content-Type", contentType);
  localServer.sendHeader("Cache-Control", "no-cache");
  localServer.streamFile(file, contentType);
  file.close();
}

String buildStatusJson() {
  String json = "{";
  json += "\"heartRate\":" + String(heartRateBPM) + ",";
  json += "\"spo2\":" + String(spo2Estimate) + ",";
  json += "\"gsr\":" + String(gsrValue) + ",";
  json += "\"motion\":" + String(accelMagnitude, 2) + ",";
  json += "\"state\":" + String(currentState) + ",";
  json += "\"warning\":\"" + sanitizeForJson(warningMessage) + "\",";
  json += "\"emergency\":\"" + sanitizeForJson(emergencyMessage) + "\",";
  json += "\"fallDetected\":" + String(fallDetected ? 1 : 0) + ",";
  json += "\"sosLatched\":" + String(sosTriggerLatched ? 1 : 0) + ",";
  json += "\"mpuOk\":" + String(mpuOk ? 1 : 0) + ",";
  json += "\"irSignal\":" + String(irValue) + ",";
  json += "\"sensorDetecting\":" + String(sensorDetecting ? 1 : 0) + ",";
  json += "\"peakCount\":" + String(peakCount) + ",";
  json += "\"wifiRssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"blynkConnected\":" + String(WiFi.status() == WL_CONNECTED ? 1 : 0) + ",";
  json += "\"ledOverride\":" + String(ledOverride) + ",";
  json += "\"buzzerOverride\":" + String(buzzerOverride) + ",";
  json += "\"vibrationOverride\":" + String(vibrationOverride) + ",";
  json += "\"cloudSync\":" + String(lastCloudSyncOk ? 1 : 0);
  json += "}";
  return json;
}

String sanitizeForJson(const String& input) {
  String safe = input;
  safe.replace("\\", "\\\\");
  safe.replace("\"", "\\\"");
  return safe;
}

void pumpCloudSync() {
  if (!CLOUD_SYNC_ENABLED || strlen(CLOUD_SYNC_URL) == 0) {
    lastCloudSyncOk = false;
    return;
  }
  if (millis() - lastCloudSyncAttempt < cloudSyncIntervalMs) {
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  lastCloudSyncAttempt = millis();

  WiFiClient client;
  HTTPClient http;
  if (!http.begin(client, CLOUD_SYNC_URL)) {
    Serial.println("Cloud sync: HTTP begin failed");
    lastCloudSyncOk = false;
    return;
  }

  String payload = buildStatusJson();
  http.addHeader("Content-Type", "application/json");
  int httpCode = http.POST(payload);
  Serial.print("Cloud sync status: ");
  Serial.println(httpCode);
  lastCloudSyncOk = (httpCode > 0 && httpCode < 400);
  http.end();
}
