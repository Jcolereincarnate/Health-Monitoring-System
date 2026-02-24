#define BLYNK_TEMPLATE_ID "BLYNK_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "BLYNK_TEMPLATE_NAME"
#define BLYNK_AUTH_TOKEN "BLYNK_AUTH_TOKEN"

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MAX30105.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SDA_PIN 4
#define SCL_PIN 18
#define TEMP_PIN 15



char ssid[] = "SSID";
char pass[] = "password";


Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
MAX30105 maxSensor;
OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);

/* ---------- VARIABLES ---------- */
const byte RATE_SIZE = 8;
byte rates[RATE_SIZE];
byte rateSpot = 0;
int beatAvg = 0;

float temperatureC = 0;
int spo2Value = 0;

// Advanced beat detection variables
const int SAMPLE_SIZE = 4;
long irSamples[SAMPLE_SIZE];
int sampleIndex = 0;
long irAvgFiltered = 0;

long irMin = 999999;
long irMax = 0;
long threshold = 0;

bool isPeak = false;
unsigned long lastBeatTime = 0;
int beatCounter = 0;

/* ---------- MOVING AVERAGE FILTER ---------- */
long getFilteredIR(long newSample) {
  irSamples[sampleIndex] = newSample;
  sampleIndex = (sampleIndex + 1) % SAMPLE_SIZE;
  
  long sum = 0;
  for (int i = 0; i < SAMPLE_SIZE; i++) {
    sum += irSamples[i];
  }
  return sum / SAMPLE_SIZE;
}

/* ---------- CUSTOM BEAT DETECTION ---------- */
bool detectHeartbeat(long irValue) {
  static long previousIR = 0;
  static long previousSlope = 0;
  static unsigned long risingStartTime = 0;
  static bool wasRising = false;
  
  // Get filtered value
  long filteredIR = getFilteredIR(irValue);
  
  // Update min/max with decay
  if (filteredIR < irMin) irMin = filteredIR;
  if (filteredIR > irMax) irMax = filteredIR;
  
  irMin = irMin * 0.998 + filteredIR * 0.002;
  irMax = irMax * 0.998 + filteredIR * 0.002;
  
  // Dynamic threshold at 30% between min and max
  threshold = irMin + (irMax - irMin) * 0.30;
  
  // Calculate slope (derivative)
  long slope = filteredIR - previousIR;
  
  // Detect rising edge
  bool isRising = (slope > 0 && previousSlope >= 0);
  
  // Detect peak: was rising, now not rising, and above threshold
  bool beatDetected = false;
  
  if (wasRising && !isRising && filteredIR > threshold) {
    unsigned long now = millis();
    unsigned long timeSinceLastBeat = now - lastBeatTime;
    
    // Valid beat if between 300ms (200 BPM) and 2000ms (30 BPM)
    if (timeSinceLastBeat > 300 && timeSinceLastBeat < 2000) {
      beatDetected = true;
      lastBeatTime = now;
      isPeak = true;
      
      // Calculate instantaneous BPM
      float bpm = 60000.0 / timeSinceLastBeat;
      
      Serial.print("♥♥♥ BEAT! Time since last: ");
      Serial.print(timeSinceLastBeat);
      Serial.print("ms | BPM: ");
      Serial.print(bpm, 1);
      Serial.print(" | IR: ");
      Serial.print(filteredIR);
      Serial.print(" | Threshold: ");
      Serial.println(threshold);
      
      // Store BPM if reasonable
      if (bpm >= 40 && bpm <= 180) {
        rates[rateSpot++] = (byte)bpm;
        rateSpot %= RATE_SIZE;
        
        // Calculate average
        int sum = 0;
        int count = 0;
        for (byte x = 0; x < RATE_SIZE; x++) {
          if (rates[x] != 0) {
            sum += rates[x];
            count++;
          }
        }
        if (count > 0) {
          beatAvg = sum / count;
        }
      }
      
      beatCounter++;
    } else if (timeSinceLastBeat <= 300) {
      Serial.println("  [Rejected: Too fast]");
    } else {
      Serial.println("  [Rejected: Too slow]");
    }
  }
  
  previousIR = filteredIR;
  previousSlope = slope;
  wasRising = isRising;
  
  return beatDetected;
}

/* ---------- SETUP ---------- */
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n\n Health Monitor - Enhanced Beat Detection");
  for (byte i = 0; i < RATE_SIZE; i++) rates[i] = 0;
  for (int i = 0; i < SAMPLE_SIZE; i++) irSamples[i] = 0;
  
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(500);
  
  Serial.println("Initializing OLED...");
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED failed!");
    while (1) delay(1000);
  }
  Serial.println("✓ OLED OK");
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Initializing...");
  display.display();
  
  Serial.println("Initializing MAX30102...");
  if (!maxSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 failed!");
    display.clearDisplay();
    display.println("MAX30102 ERROR!");
    display.display();
    while (1) delay(1000);
  }
  Serial.println("✓ MAX30102 OK");
  
  // Optimized settings
  byte ledBrightness = 0x3F;  // Higher brightness
  byte sampleAverage = 1;      // NO averaging for faster response
  byte ledMode = 2;
  int sampleRate = 400;        // VERY HIGH sample rate for precision
  int pulseWidth = 411;
  int adcRange = 4096;
  
  maxSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  
  Serial.println("Initializing DS18B20...");
  tempSensor.begin();
  
  if (tempSensor.getDeviceCount() == 0) {
    Serial.println("⚠ DS18B20 not found");
  } else {
    Serial.println("✓ DS18B20 OK");
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Ready!");
  display.println("");
  display.println("Place finger");
  display.println("VERY GENTLY");
  display.println("");
  display.println("Don't press hard!");
  display.println("Stay still 15sec");
  display.display();
  delay(3000);
  
  Serial.println("\n=== Ready ===");
  Serial.println("Place finger GENTLY");
  Serial.println("Watching for beats...\n");
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
}

/* ---------- LOOP ---------- */
void loop() {
  Blynk.run();
  long irValue = maxSensor.getIR();
  long redValue = maxSensor.getRed();
  
  /* ----- TEMPERATURE ----- */
  static unsigned long lastTempRead = 0;
  if (millis() - lastTempRead > 2000) {
    tempSensor.requestTemperatures();
    delay(100);
    temperatureC = tempSensor.getTempCByIndex(0);
    
    if (temperatureC == -127.0 || temperatureC == 85.0 || temperatureC < -10 || temperatureC > 50) {
      temperatureC = 0;
    }
    lastTempRead = millis();
  }
  
  /* ----- FINGER DETECTION ----- */
  if (irValue < 50000) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 5);
    display.println("Place Finger");
    display.println("");
    display.print("IR: ");
    display.println(irValue);
    display.println("");
    
    if (irValue < 10000) {
      display.println("No finger");
    } else {
      display.println("Press GENTLY");
      display.println("Cover sensor");
    }
    display.display();
    
    // Reset
    beatAvg = 0;
    spo2Value = 0;
    for (byte x = 0; x < RATE_SIZE; x++) rates[x] = 0;
    rateSpot = 0;
    beatCounter = 0;
    irMin = 999999;
    irMax = 0;
    lastBeatTime = millis();
    
    Serial.print("Waiting... IR=");
    Serial.println(irValue);
    
    delay(100);
    return;
  }
  
  /* ----- HEART RATE DETECTION ----- */
  detectHeartbeat(irValue);
  
  /* ----- SPO2 CALCULATION ----- */
  static long irSum = 0, redSum = 0;
  static int sampleCount = 0;
  
  irSum += irValue;
  redSum += redValue;
  sampleCount++;
  
  if (sampleCount >= 100) {
    long irMean = irSum / sampleCount;
    long redMean = redSum / sampleCount;
    
    if (irMean > 0 && redMean > 0) {
      float R = (float)redMean / (float)irMean;
      spo2Value = 110 - 25 * R;
      
      if (spo2Value > 100) spo2Value = 99;
      if (spo2Value < 70) spo2Value = 90;
    }
    
    irSum = 0;
    redSum = 0;
    sampleCount = 0;
  }
  
  /* ----- DISPLAY ----- */
  display.clearDisplay();
  display.setTextSize(1);
  
  // Title with beat indicator
  display.setCursor(0, 0);
  display.print("Health Monitor");
  if (isPeak) {
    display.print(" *");
    isPeak = false;
  }
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  
  // Heart Rate
  display.setCursor(0, 14);
  display.print("Heart Rate:");
  display.setTextSize(2);
  display.setCursor(0, 24);
  
  if (beatAvg > 0) {
    display.print(beatAvg);
    display.setTextSize(1);
    display.print(" BPM");
  } else {
    display.print("--");
  }
  
  // Beats counted
  display.setTextSize(1);
  display.setCursor(0, 42);
  display.print("Beats: ");
  display.print(beatCounter);
  
  // SpO2 and Temperature
  display.setCursor(0, 50);
  display.print("SpO2:");
  if (spo2Value > 0) {
    display.print(spo2Value);
    display.print("%");
  } else {
    display.print("--");
  }
  
  display.setCursor(70, 50);
  display.print("T:");
  if (temperatureC > 0) {
    display.print(temperatureC, 1);
    display.print("C");
  } else {
    display.print("--");
  }
  
  // Signal info
  display.setCursor(0, 58);
  display.print("IR:");
  display.print(irValue / 1000);
  display.print("k");
  
  // Show signal quality
  long range = irMax - irMin;
  if (range > 5000) {
    display.print(" Good");
  } else if (range > 2000) {
    display.print(" OK");
  } else {
    display.print(" Weak");
  }
  
  display.display();
  
 
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 2000) {
    Serial.print("Status - IR:");
    Serial.print(irValue);
    Serial.print(" | Range:");
    Serial.print(irMax - irMin);
    Serial.print(" | Avg BPM:");
    Serial.print(beatAvg);
    Serial.print(" | Beats:");
    Serial.println(beatCounter);
    lastStatus = millis();
  }
  static unsigned long lastBlynkSend = 0;
  if (millis() - lastBlynkSend > 500) {

    Blynk.virtualWrite(V0, beatAvg);       // Heart Rate
    Blynk.virtualWrite(V1, spo2Value);     // SpO2
    Blynk.virtualWrite(V2, temperatureC);  // Temperature

    long range = irMax - irMin;
    int signalPercent = 0;

    if (range > 5000) signalPercent = 100;
    else if (range > 2000) signalPercent = 60;
    else signalPercent = 20;

    Blynk.virtualWrite(V3, signalPercent); // Signal Quality

    lastBlynkSend = millis();
  }
  delay(5);  // Very fast sampling
}
