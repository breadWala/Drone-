#include <ESP32Servo.h>

const int ESC_PIN = 18;
Servo esc4;

const int MIN_US = 1000;
const int MAX_US = 2000;

void waitForEnter() {
  while (Serial.available() > 0) Serial.read();
  while (Serial.available() == 0) delay(10);
  while (Serial.available() > 0) Serial.read();
}

void setup() {
  Serial.begin(9600);
  delay(300);

  // 1. Force GPIO 18 strictly LOW (0 V) with no PWM signal for 6 seconds
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);
  Serial.println("\n=== ESC #4 Delayed-Start Debug (Props OFF!) ===");
  Serial.println("Holding GPIO 18 at 0 V for 6 seconds...");
  delay(6000);

  // 2. Now attach 50 Hz PWM and send 1000 us
  esc4.setPeriodHertz(50);
  esc4.attach(ESC_PIN, MIN_US, MAX_US);
  esc4.writeMicroseconds(MIN_US);
  Serial.println("Now outputting 1000 us (idle/arm). Listen for beeps.");
  Serial.println("Press ENTER to test 1150 us.");
  waitForEnter();

  // 3. Low spin test
  esc4.writeMicroseconds(1150);
  Serial.println("Outputting 1150 us. Press ENTER for 1300 us.");
  waitForEnter();

  // 4. Mid spin test
  esc4.writeMicroseconds(1300);
  Serial.println("Outputting 1300 us. Press ENTER for 1450 us.");
  waitForEnter();

  esc4.writeMicroseconds(1450);
  Serial.println("Outputting 1450 us. Press ENTER to return to 1000 us.");
  waitForEnter();

  esc4.writeMicroseconds(MIN_US);
  Serial.println("Returned to 1000 us.");
}

void loop() {
  delay(100);
}