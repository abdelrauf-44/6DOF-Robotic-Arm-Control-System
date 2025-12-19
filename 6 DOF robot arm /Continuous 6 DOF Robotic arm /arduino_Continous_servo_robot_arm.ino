/*
 =========================================================================
 Filename        		: arduino_Continous_servo_robot arm.ino 
 Date Created    	    : 2025-07-23
 Date Completed 	    : 2025-08-07
 Author          		: Mohamed Abdelrauf Saleh 
 Compiler/IDE    	    : Arduino IDE V 2.3.6
 PC OS           		: Windows 10
 Description    		: Arduino code for controlling a 6-DOF robotic arm with continuous rotation servos via instructions from ESP32 and Blynk app.
 =========================================================================
*/
#include <Servo.h>


Servo Servo_1; // Gripper servo
Servo Servo_2; // (Unused/commented out)
Servo Servo_3; // Arm joint 1
Servo Servo_4; // Arm joint 2
Servo Servo_5; // Base servo
Servo Servo_6; // Wrist servo

// Pin assignments for servos
const int servo1Pin = 7;
const int servo2Pin = 2;  // Not used in code
const int servo3Pin = 3;
const int servo4Pin = 4;
const int servo5Pin = 5;
const int servo6Pin = 6;

// Input pins for instructions from ESP
const int Forward_pin = 8;
const int Right_pin = 9;
const int Backward_pin = 27;
const int Left_pin = 26;

#define lift_pin 52
#define put_pin 53
#define Grab_pin 24
#define place_pin 25

// Variables to store instructions
bool Forward = 0;
bool Backward = 0;
bool Left = 0;
bool Right = 0;
bool lift = 0;
bool put = 0;
bool Grab = 0;
bool place = 0;

// 8-bit register to encode all instructions
uint8_t int_instruction = 0; // [place | Grab | put | lift | Backward | Left | Right | Forward]

void setup() {
  // Set up instruction pins as inputs
  pinMode(Forward_pin, INPUT);
  pinMode(Right_pin, INPUT);
  pinMode(Backward_pin, INPUT);
  pinMode(Left_pin, INPUT);
  pinMode(lift_pin, INPUT);
  pinMode(put_pin, INPUT);
  pinMode(Grab_pin, INPUT);
  pinMode(place_pin, INPUT);

  // Attach servos to pins
  Serial.begin(9600);
  Servo_1.attach(servo1Pin);
  //Servo_2.attach(servo2Pin); // Not used
  Servo_3.attach(servo3Pin);
  Servo_4.attach(servo4Pin);
  Servo_5.attach(servo5Pin);
  Servo_6.attach(servo6Pin);
}

void loop() {
  // Read all instruction inputs (HIGH/LOW)
  Forward = digitalRead(Forward_pin);
  Backward = digitalRead(Backward_pin);
  Left = digitalRead(Left_pin);
  Right = digitalRead(Right_pin);
  lift = digitalRead(lift_pin);
  put = digitalRead(put_pin);
  Grab = digitalRead(Grab_pin);
  place = digitalRead(place_pin);

  // Pack into 8-bit register for efficient handling
  int_instruction = (place << 7) | (Grab << 6) | (put << 5) |
                    (lift << 4) | (Backward << 3) | (Left << 2) |
                    (Right << 1) | (Forward << 0);

  // Debug print (shows which instruction is received)
  Serial.print("instruction: ");

  // Debounce instructions
  delay(10);

  // Call main action logic
  process_instruction();
}

// Main instruction handler
void process_instruction() {
    switch(int_instruction){
        case 0b00000001: // Forward
            Serial.println("Forward");
            // Move the base forward
            for (int i = 1750; i > 1700; i--) {
                Servo_5.writeMicroseconds(i);
                delay(8);
            }
            Servo_5.writeMicroseconds(1500); // Stop
            break;
        case 0b00000010: // Right
            Serial.println("Right");
            for (int i = 1250; i < 1300; i++) {
                Servo_6.writeMicroseconds(i);
                delay(8);
            }
            break;
        case 0b00000100: // Left
            Serial.println("Left");
            for (int i = 1750; i > 1700; i--) {
                Servo_6.writeMicroseconds(i);
                delay(8);
            }
            break;
        case 0b00001000: // Backward
            Serial.println("Backward");
            for (int i = 1245; i < 1300; i++) {
                Servo_5.writeMicroseconds(i);
                delay(8);
            }
            Servo_5.writeMicroseconds(1500); // Stop
            break;
        case 0b00010000: // Lift
            Serial.println("Lift up");
            // Move relevant joints up
            for (int i = 1745; i > 1700; i--) {
                Servo_4.writeMicroseconds(i);
                delay(7);
            }
            Servo_4.writeMicroseconds(1500);
            for (int i = 1700; i < 1750; i++) {
                Servo_3.writeMicroseconds(i);
                delay(7);
            }
            Servo_3.writeMicroseconds(1500);
            break;
        case 0b00100000: // Put
            Serial.println("Put down");
            for (int i = 1245; i < 1300; i++) {
                Servo_4.writeMicroseconds(i);
                delay(7);
            }
            Servo_4.writeMicroseconds(1500);
            for (int i = 1300; i > 1245; i--) {
                Servo_3.writeMicroseconds(i);
                delay(7);
            }
            Servo_3.writeMicroseconds(1500);
            break;
        case 0b01000000: // Grab
            Serial.println("Grab");
            Servo_1.writeMicroseconds(1300); // Close gripper
            delay(500);
            Servo_1.writeMicroseconds(1500); // Stop
            break;
        case 0b10000000: // Place
            Serial.println("Place");
            Servo_1.writeMicroseconds(1800); // Open gripper
            delay(500);
            Servo_1.writeMicroseconds(1500); // Stop
            break;
        default:
            // Default: stop all servos
            Serial.println("Stop");
            Servo_1.writeMicroseconds(1500);
            Servo_3.writeMicroseconds(1500);
            Servo_4.writeMicroseconds(1500);
            Servo_5.writeMicroseconds(1500);
            Servo_6.writeMicroseconds(1500);
            break;
    }
}
/*
------------------------------------------------------------------------------
INSTRUCTIONS FOR NEXT DEVELOPER:

  - This code controls a 6-DOF robot arm using Arduino MEGA.
   - The arm is operated via instructions coming from an ESP32 (or similar module),
     typically sent from a remote control app like Blynk.
   - Each instruction is mapped to a digital pin, which is read by the Arduino.
   - The code encodes all instruction states into an 8-bit register
     and uses a switch statement to actuate the correct servo action.
   - All servos are controlled with writeMicroseconds() for more direct PWM control,
     which is necessary for continuous rotation servos.
   - Default behaviour: if no instruction, all servos are stopped (PWM=1500).
NOTES:
- If using an LED for status or debugging, uncomment ledPin and add digitalWrite() calls as needed.
- Make sure servo pin assignments match your actual wiring.
- For continuous rotation servos, pulse widths control direction and speed, not absolute angle.
------------------------------------------------------------------------------
*/
