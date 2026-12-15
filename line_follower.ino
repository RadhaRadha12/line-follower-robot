// Define IR sensor pins (assuming analog)
const int irPins[8] = {A0, A1, A2, A3, A4, A5, A6, A7};

// Define motor driver pins
const int ENA = 5;  // PWM for left motor
const int IN1 = 6;
const int IN2 = 7;

const int ENB = 9;  // PWM for right motor
const int IN3 = 10;
const int IN4 = 11;

// Threshold to detect black line
const int threshold = 500;

void setup() {
  Serial.begin(9600);

  // Set IR sensor pins
  for (int i = 0; i < 8; i++) {
    pinMode(irPins[i], INPUT);
  }

  // Set motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
}

// Read IR sensors and return 8-bit pattern
byte readSensors() {
  byte pattern = 0;
  for (int i = 0; i < 8; i++) {
    int val = analogRead(irPins[i]);
    if (val < threshold) {
      bitSet(pattern, i);  // line detected (black)
    }
  }
  return pattern;
}

void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 150);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 150);
}

void turnLeft() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, 120);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 120);
}

void turnRight() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 120);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, 120);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void loop() {
  byte pattern = readSensors();
  Serial.println(pattern, BIN);

  if (pattern == B00011000) {
    forward();  // center sensors detect line
  } else if (pattern & B11100000) {
    turnLeft();  // line is more on the left
  } else if (pattern & B00000111) {
    turnRight();  // line is more on the right
  } else {
    stopMotors();  // line lost
  }

  delay(50);
}

