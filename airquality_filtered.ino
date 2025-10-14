#include <Adafruit_NeoPixel.h>
#include <SimpleKalmanFilter.h>

#define LED_PIN    6
#define LED_COUNT 13

Adafruit_NeoPixel ring(LED_COUNT, LED_PIN, NEO_RGBW + NEO_KHZ800);

const int sensorPin = A0;
const int ledPin = 13;

SimpleKalmanFilter kf(1, 1, 0.05);  // measurement error, estimation error, process noise

int currentLedsLit = 0;

const int bufferSize = 10;
float baselineBuffer[bufferSize];
float baseline = 0;
float threshold = 0;

int baselineUpdateCounter = 0;
const int baselineUpdateInterval = 1; // update every 1 loops

int thresholdUpdateCounter = 0;
const int thresholdUpdateInterval = 1; // update every 3 loop

unsigned long lastBaselineUpdate = 0;
const unsigned long baselineUpdateDelay = 500;

unsigned long lastBreathTime = 0;
const unsigned long breathCooldown = 1000;
bool breathLocked = false;

void setup() {
  Serial.begin(9600);
  ring.begin();
  ring.setBrightness(100);
  ring.show();
  pinMode(ledPin, OUTPUT);

  for (int i = 0; i < bufferSize; i++) {
    int raw = analogRead(sensorPin);
    float filtered = kf.updateEstimate(raw);  
    baselineBuffer[i] = filtered;
    delay(10);
  }

  for (int i = 0; i < bufferSize; i++) {
    baseline += baselineBuffer[i];
  }
  baseline /= bufferSize;

  baseline = kf.updateEstimate(analogRead(sensorPin));
  threshold = baseline * 0.995;
}

void loop() {
  int raw = 0;
  for (int i = 0; i < 10; i++) {
    raw += analogRead(sensorPin);
    delay(5);
  }
  raw /= 10;
  float filtered = kf.updateEstimate(raw);

// Serial.print("Raw: ");
// Serial.print(raw);
  Serial.print(" | Filtered: ");
  Serial.print(filtered);
  Serial.print(" | Baseline: ");
  Serial.print(baseline);
  Serial.print(" | Threshold: ");
  Serial.println(threshold);

  // Breath detection
  if ((filtered < threshold) && !breathLocked) {
    breathLocked = true;
    lastBreathTime = millis();
    digitalWrite(ledPin, HIGH);
    Serial.println("1");

    float drop = threshold - filtered;
    float intensity = 0;

    if (drop >= 0.1) {
      intensity = (drop - 0.1) * (LED_COUNT - 2) / (1 - 0.2) + 2;
      intensity = constrain(intensity, 2, LED_COUNT);
    } else {
      intensity = 0;
    }

    int targetLeds = round(intensity);

    for (int b = 0; b <= 255; b += (255 / 30)) {
      for (int i = 0; i < LED_COUNT; i++) {
        if (i < targetLeds) {
          int baseRed = map(i, 0, LED_COUNT - 1, 0, 255);
          int baseGreen = 255 - baseRed;
          int red = (baseRed * b) / 255;
          int green = (baseGreen * b) / 255;
          ring.setPixelColor(i, red, green, b, 0);
        } else {
          ring.setPixelColor(i, 0, 0, 0, 0);
        }
      }
      ring.show();
      delay(500);
    }

    baseline = 0.98 * baseline + 0.02 * filtered;

  } else {
    digitalWrite(ledPin, LOW);
    Serial.println("0");

    int fadeSteps = 30;
    int delayPerStep = 3000 / fadeSteps;

    for (int b = 100; b >= 0; b -= (100 / fadeSteps)) {
      ring.setBrightness(b);
      ring.show();
      delay(delayPerStep);
    }

    ring.clear();
    ring.setBrightness(100);
    ring.show();

if (!breathLocked && millis() - lastBreathTime >= breathCooldown) {
  baselineUpdateCounter++;
  if (baselineUpdateCounter >= baselineUpdateInterval) {
    baseline = filtered; 
    baselineUpdateCounter = 0;
    // Serial.println("Baseline updated.");
  }
}


    if (breathLocked && millis() - lastBreathTime >= breathCooldown) {
      breathLocked = false;
    }
  }

  // Threshold update every 3 loops
  thresholdUpdateCounter++;
  if (thresholdUpdateCounter >= thresholdUpdateInterval) {
    threshold = baseline * 0.995;
    thresholdUpdateCounter = 0;
  }
}
