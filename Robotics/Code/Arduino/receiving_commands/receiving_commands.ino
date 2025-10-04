#include <AFMotor.h>                     // DC motor shield
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>     // PCA9685 servo driver


#define TRIG_PIN A2
#define ECHO_PIN A3
bool ultrasonicEnabled = false;

long readUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH);
  long distance = duration * 0.034 / 2; // in cm
  return distance;
}


// —————— 4-Wheel Car Setup ——————
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);
AF_DCMotor motor3(3);
AF_DCMotor motor4(4);

// Function to set all four motor speeds
void setMotorSpeeds(int s1, int s2, int s3, int s4) {
  motor1.setSpeed(s1);
  motor2.setSpeed(s2);
  motor3.setSpeed(s3);
  motor4.setSpeed(s4);
}

// Drive helpers (single‐speed version)
void forward(int speed) {
  setMotorSpeeds(speed, speed, speed, speed);
  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
}
void backward(int speed) {
  setMotorSpeeds(speed, speed, speed, speed);
  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}
void right(int speed) {
  setMotorSpeeds(0, 0, speed, speed);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}
void left(int speed) {
  setMotorSpeeds(speed, speed, 0, 0);
  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
}
void stopCar() {
  setMotorSpeeds(0, 0, 0, 0);
}

// —————— 4-Servo Arm Setup ——————
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// channel indices
const uint8_t servoChans[4] = { 0, 1, 2, 3 };

// calibrated pulse ranges per servo
const uint16_t servoMin[4] = { 100, 300, 150, 100 };
const uint16_t servoMax[4] = { 530, 450, 420, 530 };
// Base Servo 350
// Hand Servo Close 300 , Open 450
// left Servo Start 170 , sec 400
// Right Servo Start 500   , sec 300

//
//// move 1
//void move_1()
//{ 
//  pwm.setPWM(servoChans[0], 0, 350);
//  pwm.setPWM(servoChans[1], 0, 300);
//  pwm.setPWM(servoChans[2], 0, 170);
//  pwm.setPWM(servoChans[3], 0, 500);
//  delay(500);
//}
//// move 2
//void move_2()
//{ 
//  pwm.setPWM(servoChans[0], 0, 350);
//  pwm.setPWM(servoChans[1], 0, 450);
//  pwm.setPWM(servoChans[2], 0, 400);
//  pwm.setPWM(servoChans[3], 0, 300);
//  delay(500);
//}
//// move 3
//void move_3()
//{ 
//  pwm.setPWM(servoChans[0], 0, 350);
//  pwm.setPWM(servoChans[1], 0, 300);
//  pwm.setPWM(servoChans[2], 0, 400);
//  pwm.setPWM(servoChans[3], 0, 300);
//  delay(500);
//}
//// move 4
//void move_4()
//{ 
//  pwm.setPWM(servoChans[0], 0, 300);
//  pwm.setPWM(servoChans[1], 0, 450);
//  pwm.setPWM(servoChans[2], 0, 170);
//  pwm.setPWM(servoChans[3], 0, 500);
//  delay(500);
//}


// track each servo’s current pulse width
uint16_t currentPulse[4] = {
  350,  // base
  300,  // hand
  170,  // left
  500   // right
};


void smoothMove(uint16_t currentPulse[], const uint16_t targets[], uint8_t stepDelay = 10, uint8_t stepSize = 1) {
  bool moving;
  do {
    moving = false;
    for (uint8_t i = 0; i < 4; i++) {
      // move up toward target
      if (currentPulse[i] < targets[i]) {
        // pick the lesser of (current + stepSize) or target
        uint16_t next = currentPulse[i] + stepSize;
        currentPulse[i] = (next < targets[i]) ? next : targets[i];
        moving = true;
      }
      // move down toward target
      else if (currentPulse[i] > targets[i]) {
        // pick the greater of (current - stepSize) or target
        uint16_t next = currentPulse[i] - stepSize;
        currentPulse[i] = (next > targets[i]) ? next : targets[i];
        moving = true;
      }
      pwm.setPWM(servoChans[i], 0, currentPulse[i]);
    }
    delay(stepDelay);
  } while (moving);
}


// define your 4 target-pulse arrays up front:
const uint16_t move1Targets[4] = { 350, 300, 170, 500 };
const uint16_t move2Targets[4] = { 350, 450, 400, 300 };
const uint16_t move3Targets[4] = { 350, 300, 400, 300 };
const uint16_t move4Targets[4] = { 250, 300, 170, 500 };
const uint16_t move5Targets[4] = { 250, 450, 170, 500 };
const uint16_t move6Targets[4] = { 350, 300, 170, 500 };

void move_1() {
  smoothMove(currentPulse, move1Targets, 8, 1);  // 8 ms per step, 1 tick per step
  /////// use currentPulse 
  delay(500);
}

void move_2() {
  smoothMove(currentPulse, move2Targets, 8, 1);
  delay(500);
}

void move_3() {
  smoothMove(currentPulse, move3Targets, 8, 1);
  delay(500);
}

void move_4() {
  smoothMove(currentPulse, move4Targets, 8, 1);
  delay(500);
}
void move_5() {
  smoothMove(currentPulse, move5Targets, 8, 1);
  delay(500);
}
void move_6() {
  smoothMove(currentPulse, move6Targets, 8, 1);
  delay(500);
}



// map 0–180° → servo’s pulse length
uint16_t angleToPulse(uint8_t angle, uint8_t idx) {
  return map(angle, 0, 180, servoMin[idx], servoMax[idx]);
}

void setup() {
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);



  // Car init
  stopCar();

  // Servo init
  pwm.begin();
  pwm.setPWMFreq(50);  
  delay(10);

  pwm.setPWM(servoChans[0], 0, 350); // center -> Base Servo
  pwm.setPWM(servoChans[1], 0, 300); // Close -> Hand Servo
  pwm.setPWM(servoChans[2], 0, 170); // Start_Pos -> left Servo 
  pwm.setPWM(servoChans[3], 0, 500); // Start_Pos -> Right Servo
  delay(500);
}




void loop() {
  // 1) Measure distance if sonar is enabled
  long distance = -1;
  if (ultrasonicEnabled) {
    distance = readUltrasonicDistance();
    // If something�s closer than 50cm, halt the car
    if (distance > 0 && distance < 15) {
      stopCar();
    }
  }

  // 2) Handle any incoming command
  if (Serial.available()) {
    char cmd = Serial.read();

    // 2a) Always allow toggling the ultrasonic sensor
    if (cmd == 'U') {
      ultrasonicEnabled = !ultrasonicEnabled;
      return;
    }

    // 2b) If obstacle is too close and sonar ON: only allow moves 1�6 or stop
    if (ultrasonicEnabled && distance > 0 && distance < 15) {
      switch (cmd) {
        case '1': move_1();  break;
        case '2': move_2();  break;
        case '3': move_3();  break;
        case '4': move_4();  break;
        case '5': move_5();  break;
        case '6': move_6();  break;
        case 'S': stopCar(); break;  // you can still issue an explicit �stop�
        default:             break;
      }
      return;  // done for this loop
    }

    // 2c) Otherwise (no close obstacle), handle every command normally
    switch (cmd) {
      case 'F': forward(200);   break;
      case 'B': backward(200);  break;
      case 'R': right(200);     break;
      case 'L': left(200);      break;
      case 'S': stopCar();      break;
      case '1': move_1();       break;
      case '2': move_2();       break;
      case '3': move_3();       break;
      case '4': move_4();       break;
      case '5': move_5();       break;
      case '6': move_6();       break;
      // 'U' was already caught above
      default:  /* ignore */   break;
    }
  }
}
