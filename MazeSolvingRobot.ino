// Maze Solver using Left Wall Following Algorithm with Ultrasonic Sensors
// Uses PWM for motor control

// Pin definitions
// Ultrasonic sensors
#define TRIGGER_PINL  A3  // Left sensor trigger pin
#define ECHO_PINL     A0  // Left sensor echo pin
#define TRIGGER_PINF  A4  // Front sensor trigger pin
#define ECHO_PINF     A1  // Front sensor echo pin
#define MAX_DISTANCE  200 // Maximum distance we want to ping for (in centimeters)

// Motor control pins
const int RIGHT_MOTOR_FORWARD = 2;  // PWM pins
const int RIGHT_MOTOR_BACKWARD = 3;
const int LEFT_MOTOR_FORWARD = 4;   // PWM pins
const int LEFT_MOTOR_BACKWARD = 5;

 // PID constants
float Kp =3.3;    // Proportional gain
float Ki = 0;    // Integral gain
float Kd = 5;    // Derivative gain

float previousError = 0;
float integral = 0;

// Constants
const int WALL_THRESHOLD = 15;    // Distance to wall in cm
const int FORWARD_THRESHOLD = 20; // Distance to forward wall to trigger turn
const int IDEAL_LEFT_DISTANCE = 8; // Ideal distance to left wall in cm
const int BASE_SPEED = 80;       // Base PWM value (0-255)
const int TURN_SPEED = 100;       // PWM value for turning
const int CORRECTION_FACTOR = 3;  //s Correction factor for wall following
// Function to move forward briefly before turning
void moveForwardBriefly() {
  analogWrite(LEFT_MOTOR_BACKWARD, BASE_SPEED);  // Left motor forward (IN3 = LOW, IN4 = HIGH)
  digitalWrite(LEFT_MOTOR_FORWARD, LOW);
  analogWrite(RIGHT_MOTOR_BACKWARD, BASE_SPEED); // Right motor forward (IN1 = LOW, IN2 = HIGH)
  digitalWrite(RIGHT_MOTOR_FORWARD, LOW);

  delay(150); // Move forward for a short time (adjust as needed)
  stopMotors();
  delay(50); // Small pause after moving forward
}

void setup() {
  Serial.begin(9600);
  
  // Initialize ultrasonic sensor pins
  pinMode(TRIGGER_PINL, OUTPUT);
  pinMode(ECHO_PINL, INPUT);
  pinMode(TRIGGER_PINF, OUTPUT);
  pinMode(ECHO_PINF, INPUT);
  
  // Initialize motor control pins
  pinMode(RIGHT_MOTOR_FORWARD, OUTPUT);
  pinMode(RIGHT_MOTOR_BACKWARD, OUTPUT);
  pinMode(LEFT_MOTOR_FORWARD, OUTPUT);
  pinMode(LEFT_MOTOR_BACKWARD, OUTPUT);
  
  // Wait a moment before starting
  delay(2000);
}

void loop() {
  // Measure distances using ultrasonic sensors
  int frontDistance = getDistance(TRIGGER_PINF, ECHO_PINF);
  int leftDistance = getDistance(TRIGGER_PINL, ECHO_PINL);
  
  // Debug output
  Serial.print("Front: ");
  Serial.print(frontDistance);
  Serial.print(" cm, Left: ");
  Serial.print(leftDistance);
  Serial.println(" cm");

if (leftDistance > WALL_THRESHOLD) {
    // No left wall, turn left
    Serial.println("No left wall, turning left");

    turnLeft();
  }
  // Left wall following algorithm
  else if (frontDistance < FORWARD_THRESHOLD) {
    // Wall ahead, turn right
    Serial.println("Wall ahead, turning right");
    turnRight();
  } 
  
  else {
    // Follow left wall
    followLeftWall(leftDistance);    
  }
  
  delay(100); // Small delay to stabilize readings
}

// Function to measure distance using ultrasonic sensor
int getDistance(int trigPin, int echoPin) {
  // Clear the trigger pin
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  
  // Set the trigger pin HIGH for 10 microseconds
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  // Read the echo pin, returns the sound wave travel time in microseconds
  long duration = pulseIn(echoPin, HIGH);
  
  // Calculate distance in centimeters
  // Speed of sound = 343 m/s = 0.0343 cm/μs
  // Distance = (time × speed) / 2 (division by 2 because sound travels to object and back)
  int distance = duration * 0.0343 / 2;
  
  // Limit distance to MAX_DISTANCE
  if (distance > MAX_DISTANCE || distance <= 0) {
    distance = 0;
  }
  
  return distance;
}

// Function to move forward with possible adjustment to follow left wall
void followLeftWall(int leftDistance) {
  int error = leftDistance - IDEAL_LEFT_DISTANCE;
  // int leftSpeed, rightSpeed;
  
  // Adjust motor speeds based on error
  // Positive error means we're too far from the wall
  // Negative error means we're too close to the wall
  // leftSpeed = BASE_SPEED - error * CORRECTION_FACTOR;
  // rightSpeed = BASE_SPEED + error * CORRECTION_FACTOR;
    // PID calculations
  integral += error;
  float derivative = error - previousError;
  float correction = Kp * error + Ki * integral + Kd * derivative;

  previousError = error;

  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;
  // Constrain PWM values
  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);
    
  // Drive motors with calculated PWM values
  analogWrite(LEFT_MOTOR_BACKWARD, leftSpeed);  // Left: IN3 = LOW, IN4 = HIGH
  digitalWrite(LEFT_MOTOR_FORWARD, LOW);
  analogWrite(RIGHT_MOTOR_BACKWARD, rightSpeed); // Right: IN1 = LOW, IN2 = HIGH
  digitalWrite(RIGHT_MOTOR_FORWARD, LOW);

  Serial.print("Following wall - Left PWM: ");
  Serial.print(leftSpeed);
  Serial.print(", Right PWM: ");
  Serial.println(rightSpeed);
}


// Function to turn left
void turnLeft() {
  //integral = 0;

  // Stop first
  stopMotors();
  delay(50);
  moveForwardBriefly();
// Turn left
  analogWrite(LEFT_MOTOR_FORWARD, TURN_SPEED);  // Left motor reverse: IN3 = HIGH, IN4 = LOW
  digitalWrite(LEFT_MOTOR_BACKWARD, LOW);
  analogWrite(RIGHT_MOTOR_BACKWARD, TURN_SPEED); // Right motor forward: IN1 = LOW, IN2 = HIGH
  digitalWrite(RIGHT_MOTOR_FORWARD, LOW);

  delay(100); // Time needed for approximately 90-degree turn (will need calibration)
  
  // Stop after turning
  stopMotors();
  //moveForwardBriefly();
  delay(50);
}

// Function to turn right
void turnRight() {
  integral = 0;

  // Stop first
  stopMotors();
  delay(50);
  // Turn right
  // Turn right
  analogWrite(LEFT_MOTOR_BACKWARD, TURN_SPEED); // Left motor forward: IN3 = LOW, IN4 = HIGH
  digitalWrite(LEFT_MOTOR_FORWARD, LOW);
  analogWrite(RIGHT_MOTOR_FORWARD, TURN_SPEED); // Right motor reverse: IN1 = HIGH, IN2 = LOW
  digitalWrite(RIGHT_MOTOR_BACKWARD, LOW);
  delay(150); // Time needed for approximately 90-degree turn (will need calibration)
  
  // Stop after turning
  stopMotors();
  delay(200);
}


// Function to stop motors
void stopMotors() {
  digitalWrite(LEFT_MOTOR_FORWARD, LOW);
  digitalWrite(LEFT_MOTOR_BACKWARD, LOW);
  digitalWrite(RIGHT_MOTOR_FORWARD, LOW);
  digitalWrite(RIGHT_MOTOR_BACKWARD, LOW);
}