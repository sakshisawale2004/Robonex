#include <Servo.h>

// ================= MOTOR =================
const int ENA=3,ENB=5,IN1=2,IN2=4,IN3=7,IN4=8;

// ================= IR =================
const int IR_LEFT=9,IR_CENTER=10,IR_RIGHT=6;

// ================= ULTRASONIC =================
const int TRIG=12,ECHO=11;

// ================= SERVOS =================
Servo shoulder,elbow,wrist,gripper;

int posS=135,posE=135,posW=120,posG=90;

// ================= FLAGS =================
bool stopFromPi=false;
bool targetLocked=false;

unsigned long resumeTime = 0;

// ================= DIST =================
long getDist(){
  digitalWrite(TRIG,LOW); delayMicroseconds(2);
  digitalWrite(TRIG,HIGH); delayMicroseconds(10);
  digitalWrite(TRIG,LOW);
  long d=pulseIn(ECHO,HIGH,25000);
  if(d==0) return 999;
  return d*0.034/2;
}

// ================= HARD STOP =================
void stopR(){
  analogWrite(ENA,0); analogWrite(ENB,0);

  // 🔥 HARD BRAKE
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
}

// ================= FORWARD =================
void forward(){
  analogWrite(ENA,110); analogWrite(ENB,110);
  digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
}

// ================= SERVO =================
void moveServo(Servo &s,int &cur,int t){
  while(cur!=t){
    cur += (t>cur)?1:-1;
    s.write(cur);
    delay(20);   // smoother
  }
}

// ================= PICK =================
void pick(float s,float e){

  // Use constrain to keep angles within 10 to 180 degrees
  int safeS = constrain((int)s, 10, 180);
  int safeE = constrain((int)e, 10, 180);

  stopR();              // 🔥 lock robot
  delay(300);

  Serial.println("[ACTION] PICK");

  moveServo(gripper,posG,140);
  moveServo(shoulder, posS, safeS); // Use safeS instead of s
  moveServo(elbow, posE, safeE);    // Use safeE instead of e
  moveServo(wrist,posW,120);

  moveServo(gripper,posG,30);

  moveServo(elbow,posE,135);
  moveServo(shoulder,posS,135);

  delay(300);           // stabilization

  Serial.println("DONE");
}

// ================= RELEASE =================
void releaseCube(){

  stopR();              // 🔥 lock robot
  delay(300);

  Serial.println("[ACTION] RELEASE");

  moveServo(shoulder,posS,45);
  moveServo(elbow,posE,130);

  moveServo(gripper,posG,90);

  moveServo(elbow,posE,135);
  moveServo(shoulder,posS,135);

  delay(300);

  Serial.println("DONE");
}

// ================= LINE FOLLOW (NON-BLOCKING) =================
void lineFollow(){

  int L = digitalRead(IR_LEFT);
  int C = digitalRead(IR_CENTER);
  int R = digitalRead(IR_RIGHT);

  // Straight
  if (C==1 && L==0 && R==0) {
    forward();
  }

  // Slight right
  else if (C==1 && L==1 && R==0) {
    analogWrite(ENA,110); analogWrite(ENB,110);
    digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
    digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  }

  // Slight left
  else if (C==1 && L==0 && R==1) {
    analogWrite(ENA,110); analogWrite(ENB,110);
    digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
    digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
  }

  // Hard right (NO BLOCKING)
  else if (C==0 && L==1 && R==0) {
    analogWrite(ENA,120); analogWrite(ENB,120);
    digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
    digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
  }

  // Hard left (NO BLOCKING)
  else if (C==0 && L==0 && R==1) {
    analogWrite(ENA,120); analogWrite(ENB,120);
    digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
    digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
  }

  // All sensors
  else if (L==1 && C==1 && R==1) {
    forward();
  }

  // Lost line
  else {
    stopR();
  }
}

// ================= SERIAL =================
void checkSerial(){

  if(!Serial.available()) return;

  String d=Serial.readStringUntil('\n');
  d.trim();

  Serial.print("RX: "); Serial.println(d);

  if(d=="RESUME"){
    stopFromPi=false;
    targetLocked=false;
    resumeTime = millis();   // 🔥 start soft-start timer
    return;
  }

  if(d=="STOP"){
    stopFromPi=true;
    stopR();
    return;
  }

  if(d=="RELEASE"){
    stopFromPi=true;
    releaseCube();
    return;
  }

  if(d.startsWith("A")){
      int c=d.indexOf(',');
      float s=d.substring(1,c).toFloat();
      float e=d.substring(c+1).toFloat();

      // --- ADD SAFETY CHECK HERE ---
      if(s < 0) s = 10; 
      if(e < 0) e = 10;
      // -----------------------------

      stopFromPi=true;
      targetLocked=true;

      pick(s,e);
      return;
  }
}

// ================= SETUP =================
void setup(){
  Serial.begin(9600);

  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);

  pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);

  pinMode(IR_LEFT,INPUT);
  pinMode(IR_CENTER,INPUT);
  pinMode(IR_RIGHT,INPUT);

  shoulder.attach(A0);
  elbow.attach(A1);
  wrist.attach(A3);
  gripper.attach(A4);

  shoulder.write(posS);
  elbow.write(posE);
  wrist.write(posW);
  gripper.write(posG);

  delay(500);

  Serial.println("ARDUINO READY");
}

// ================= LOOP =================
void loop(){

  checkSerial();

  if(getDist()<20){
    stopR();
    return;
  }

  if(stopFromPi){
    stopR();
    return;
  }

  // 🔥 SOFT START AFTER PICK/RELEASE
  if(millis() - resumeTime < 700){
    forward();
    return;
  }

  lineFollow();
}