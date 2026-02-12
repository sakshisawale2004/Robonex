// ===== Smart Robo - Line Following + Obstacle Avoidance =====
// Hardware: Arduino UNO + L298N + Ultrasonic HC-SR04 + IR Sensor TCRT5000
// Motors: 4-wheel chassis (IN1,IN2,IN3,IN4) + ENA, ENB PWM
// Author: Sakshi & Team 

// --- Motor Driver Pins ---
const int ENA = 3;     
const int ENB = 5;     
const int IN1 = 2;
const int IN2 = 4;
const int IN3 = 7;
const int IN4 = 8;

// --- Ultrasonic Sensor Pins ---
const int trigPin = 12;
const int echoPin = 11;

// --- IR Sensor Pins ---
const int IR_LEFT   = 9;
const int IR_CENTER = 10;
const int IR_RIGHT  = 6;

// --- Configurations ---
int ENA_forward = 75;   
int ENB_forward = 130;   
int ENA_turn    = 75;   
int ENB_turn    = 130;   
int safeDist    = 20;    

// --- Helper: measure distance from ultrasonic ---
long getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH);
  long distance = duration * 0.034 / 2; 
  return distance;
}

// --- Movement Functions ---
void moveForward() {
  analogWrite(ENA, ENA_forward);
  analogWrite(ENB, ENB_forward);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  Serial.println("Action: Forward | Path Clear");
}

void moveBackward() {
  analogWrite(ENA, ENA_forward);
  analogWrite(ENB, ENB_forward);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  Serial.println("Action: Backward");
}

void turnRight() {
  analogWrite(ENA, ENA_turn);
  analogWrite(ENB, ENB_turn);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  Serial.println("Action: Right Turn");
}

void turnLeft() {
  analogWrite(ENA, ENA_turn);
  analogWrite(ENB, ENB_turn);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  Serial.println("Action: Left Turn");
}

void stopRobot() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  Serial.println("Action: Stop");
}

// --- Setup ---
void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(IR_LEFT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(IR_RIGHT, INPUT);

  Serial.begin(9600);
  Serial.println("Smart Robo: Line Following + Obstacle Avoidance Started");
}

// --- Main Loop ---
void loop() {
  
  int dist = getDistance(); // Obstacle distance

  // Read IR sensor states (0 for white/off-line, 1 for black/on-line)
  int leftIR   = digitalRead(IR_LEFT);
  int centerIR = digitalRead(IR_CENTER);
  int rightIR  = digitalRead(IR_RIGHT);

  Serial.print("IR [L,C,R] = ");
  Serial.print(leftIR); Serial.print(",");
  Serial.print(centerIR); Serial.print(",");
  Serial.print(rightIR);
  Serial.print(" | Distance = ");
  Serial.println(dist);

  // Check for immediate obstacle threat first
  if (dist <= safeDist) {
    stopRobot();
    Serial.println("⛔ Obstacle Ahead - STOP! ⛔");
    return;
  }

  // --- LINE FOLLOWING & TURNING LOGIC (when path is clear) ---

  if (centerIR == 1 && leftIR == 0 && rightIR == 0) {
    moveForward(); 
  } 
else if (centerIR == 1 && leftIR == 1 && rightIR == 0) {
  // Slight left correction
  turnRight();
  delay(300);   // short reaction boost
} 
else if (centerIR == 1 && leftIR == 0 && rightIR == 1) {
  // Slight right correction
  turnLeft();
  delay(300);   // short reaction boost
}
else if (centerIR == 0 && leftIR == 1 && rightIR == 0) {
  // Hard left turn until center finds line
  unsigned long t = millis();
  while (digitalRead(IR_CENTER) == 0 && millis() - t < 400) {
    turnRight();
  }
}
else if (centerIR == 0 && leftIR == 0 && rightIR == 1) {
  // Hard right turn until center finds line
  unsigned long t = millis();
  while (digitalRead(IR_CENTER) == 0 && millis() - t < 400) {
    turnLeft();
  }
}
 
  else if (leftIR == 1 && centerIR == 1 && rightIR == 1) {
    moveForward(); 
  }
  else {
    Serial.println("❓ Lost Line - Searching...");
    turnLeft();
    delay(500);
    turnRight();
    delay(500);  // increased from 200 → makes wider left turn
    if (digitalRead(IR_CENTER) == 0) {
      turnRight();
      delay(800);  // increased from 400 → makes wider right turn
    }
  }
}



