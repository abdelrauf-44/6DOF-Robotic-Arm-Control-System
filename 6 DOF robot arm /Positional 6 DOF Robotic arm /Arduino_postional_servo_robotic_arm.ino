/*
 =========================================================================
 Filename        		: Arduino_postional_servo_robotic_arm.ino
 Date Created    	  : 2025-08-28
 Date Completed 	  : 2025-09-10
 Author          		: Mohamed Abdelrauf Saleh 
 Compiler/IDE    	  : Arduino IDE V 2.3.6
 PC OS           		: Windows 10
 Description    		: Arduino code for controlling a 4-DOF positional robotic arm with potentiometer input, recording and playback functionality.
=========================================================================
*/

#include <Servo.h>

// ====================== Servo Object Declarations =========================
// Create Servo objects for each joint of the robot arm
Servo servo_0; // Base joint (rotation of arm)
Servo servo_1; // Shoulder joint (vertical movement)
Servo servo_2; // Elbow joint (bending the arm)
Servo servo_3; // Wrist joint (rotation or pitch)
Servo servo_4; // Gripper (open/close)

// ===================== Input Pin Declarations =============================
// Analog pins for potentiometers controlling each joint
const int sensorPin0 = A0;  // Base
const int sensorPin1 = A1;  // Shoulder
const int sensorPin2 = A2;  // Elbow
const int sensorPin3 = A3;  // Wrist 
const int sensorPin4 = A4;  // Gripper

const int ledPin = 13;      // On-board LED for status indication

// ===================== Movement/Recording Variables =======================
// Arrays and variables for storing/processing joint positions and interpolation
float ist[5];      // Current interpolated positions for each joint
float sol[5];      // Target positions for next move step
float dir[5];      // Step increment for each joint during interpolation
float dif[5];      // Difference between current and target for each joint

// Arrays to record up to 180 steps for each joint
int joint0[180]; // Base joint positions
int joint1[180]; // Shoulder joint positions
int joint2[180]; // Elbow joint positions
int joint3[180]; // Wrist joint positions
int joint4[180]; // Gripper positions

// Control variables for recording and playback
int arrayStep = 0;    // Current step (for recording/playback)
int arrayMax = 0;     // Max recorded steps
int steps = 0;        // Current interpolation step
int stepsMax = 0;     // Max steps for current interpolation
int del = 600;        // Delay between interpolation steps (us)
int time = 600;       // Used for dynamic speed ramping

// Operation mode flags
bool playmode = false;         // True if in playback mode
bool recordmode = false;       // True if in recording mode
bool interpolateActive = false;// True if currently interpolating
bool Manualmode = false;       // True if in manual (potentiometer) mode

// Timing variables for non-blocking delays
unsigned long previousMicros = 0;
unsigned long currentMicros = 0;
unsigned long previousMillis = 0;
unsigned long currentMillis = 0;

// ========================== SETUP FUNCTION ================================
void setup() {
  pinMode(ledPin, OUTPUT);             // Status LED

  // Attach servos to corresponding digital pins
  servo_0.attach(3); // Base
  servo_1.attach(4); // Shoulder
  servo_2.attach(5); // Elbow
  servo_3.attach(7); // Wrist
  servo_4.attach(6); // Gripper

  Serial.begin(115200);
  Serial.println("Type 'manual', 'record', 'play', or 'clear' in Serial Monitor:");

  // Set initial positions for all joints for smooth startup
  ist[0] = 90;   // Base
  ist[1] = 180;  // Shoulder
  ist[2] = 156;  // Elbow
  ist[3] = 180;  // Wrist
  ist[4] = 90;   // Gripper (closed)
}

// =========================== MAIN LOOP ===================================
void loop() {
  currentMillis = millis();
  currentMicros = micros();

  // Print live servo angles and most recent recorded values for debugging
  Serial.print("Base angle -> ");
  Serial.print(servo_0.read());
  Serial.print("    recorded Base angle -> ");
  Serial.print(arrayStep > 0 ? joint0[arrayStep-1] : 0);
  Serial.print("    Shoulder angle -> ");
  Serial.print(servo_1.read());
  Serial.print("    recorded Shoulder angle -> ");
  Serial.print(arrayStep > 0 ? joint1[arrayStep-1] : 0);
  Serial.print("    Elbow angle -> ");
  Serial.print(servo_2.read());
  Serial.print("    recorded Elbow angle -> ");
  Serial.print(arrayStep > 0 ? joint2[arrayStep-1] : 0);
  Serial.print("    Gripper angle -> ");
  Serial.print(servo_3.read());
  Serial.println(" ");

  handleSerialCommands();   // Check for user commands (manual, record, play, clear)

  // ------------------------ Recording Mode -------------------------------
  // Record current positions from potentiometers to arrays
  if (recordmode) {
    readPot();        // Read potentiometer values
    mapping();        // Map analog values to servo angles
    record();         // Store current joint positions in arrays
    arrayStep++;      // Move to next recording step
    arrayMax = arrayStep;
    Serial.print("Recorded step "); Serial.print(arrayStep);
    Serial.print(": Base="); Serial.print(joint0[arrayStep-1]);
    Serial.print(" Shoulder="); Serial.print(joint1[arrayStep-1]);
    Serial.print(" Elbow="); Serial.print(joint2[arrayStep-1]);
    Serial.print(" Gripper="); Serial.println(joint3[arrayStep-1]);
    digitalWrite(ledPin, HIGH); delay(100); digitalWrite(ledPin, LOW); // Flash LED
    recordmode = false;  // End recording after one step
  }

  // ------------------------ Playback Mode -------------------------------
  // Play back recorded sequence with interpolation (smooth movement)
  if (playmode) {
    if (!interpolateActive) {
      // Start interpolation to next recorded step
      if (arrayStep < arrayMax) {
        ReadStep(arrayStep);         // Load target joint positions for this step
        calculateInterpolation();    // Calculate how to move smoothly to target
        steps = 0;                   // Reset interpolation step counter
        interpolateActive = true;    // Start interpolation
        Serial.print("Interpolating to step "); Serial.println(arrayStep + 1);
      } else {
        // All steps played, stop playback
        playmode = false;
        Serial.println("Playback finished.");
      }
    } else {
      // Continue interpolation if enough time has passed
      if (currentMicros - previousMicros > time) {
        previousMicros = currentMicros;
        playInterpolation();         // Move joints one step closer to target
      }
    }
  }
  
  // ------------------------ Manual Mode ---------------------------------
  // Use potentiometers to directly control the servos in real time
  if (Manualmode) {
    if (currentMillis - previousMillis > 25){
        previousMillis = currentMillis;
        readPot();
        mapping();
        move_servo();
    }
    // After moving, update ist[] so next interpolation starts from here
    ist[0] = joint0[arrayStep-1];
    ist[1] = joint1[arrayStep-1];
    ist[2] = joint2[arrayStep-1];
    ist[3] = joint3[arrayStep-1];
    ist[4] = joint4[arrayStep-1];
  }

  // -------------------- Idle/Default: Hold Last Position ----------------
  // If not in any special mode, hold servos at last ist[] values
  if ((!Manualmode && !playmode) && !recordmode){
      servo_0.write((int)ist[0]);
      servo_1.write((int)ist[1]);
      servo_2.write((int)ist[2]);
      servo_3.write((int)ist[3]);
      servo_4.write((int)ist[4]);
  }
}

// ====================== Helper and Utility Functions =====================

// Read analog values from potentiometers and store in ist[]
void readPot() {
  ist[0] = analogRead(sensorPin0); // Base
  ist[1] = analogRead(sensorPin1); // Shoulder
  ist[2] = analogRead(sensorPin2); // Elbow
  ist[3] = analogRead(sensorPin3); // Wrist
  ist[4] = analogRead(sensorPin4); // Gripper
}

// Map potentiometer ADC values to servo angles (customize as needed)
void mapping() {
  ist[0] = map(ist[0], 0, 1023, 0, 180);    // Base: full range
  ist[1] = map(ist[1], 0, 1023, 0, 180);    // Shoulder: full range
  ist[2] = map(ist[2], 0, 1023, 0, 156);    // Elbow: limited range
  ist[3] = map(ist[2], 0, 1023, 0, 128);    // Wrist: (WARNING - this should be ist[3], not ist[2]!)
  ist[4] = map(ist[3], 0, 1023, 90, 180);   // Gripper: (WARNING - this should be ist[4], not ist[3]!)
  // NOTE: There is a likely bug here. See comments above.
}

// Store current joint positions (from ist[]) into record arrays
void record() {
  joint0[arrayStep] = (int)ist[0];
  joint1[arrayStep] = (int)ist[1];
  joint2[arrayStep] = (int)ist[2];
  joint3[arrayStep] = (int)ist[3];
  joint4[arrayStep] = (int)ist[4];
}

// Load recorded joint positions for given index into sol[]
void ReadStep(int idx) {
  sol[0] = joint0[idx];
  sol[1] = joint1[idx];
  sol[2] = joint2[idx];
  sol[3] = joint3[idx];
  sol[4] = joint4[idx];
}

// Move all servos to angles specified in ist[]
void move_servo() {
  servo_0.write((int)ist[0]);
  servo_1.write((int)ist[1]);
  servo_2.write((int)ist[2]);
  servo_3.write((int)ist[3]);
  servo_4.write((int)ist[4]);
}

// Calculate the number of steps required and the increment for each joint
// to interpolate smoothly from current to target positions
void calculateInterpolation() {
  dif[0] = abs(ist[0] - sol[0]);
  dif[1] = abs(ist[1] - sol[1]);
  dif[2] = abs(ist[2] - sol[2]);
  dif[3] = abs(ist[3] - sol[3]);
  dif[4] = abs(ist[4] - sol[4]);

  // Find the maximum difference (longest movement) for interpolation count
  stepsMax = max(max(max(dif[0], dif[1]), max(dif[2], dif[3])), dif[4]);

  // Dynamic delay: slow down for small moves, speed up for big moves
  if (stepsMax < 300)
    del = 1200;
  else
    del = 600;

  // Set increment direction and size for each joint
  dir[0] = (sol[0] < ist[0]) ? -dif[0] / stepsMax : dif[0] / stepsMax;
  dir[1] = (sol[1] < ist[1]) ? -dif[1] / stepsMax : dif[1] / stepsMax;
  dir[2] = (sol[2] < ist[2]) ? -dif[2] / stepsMax : dif[2] / stepsMax;
  dir[3] = (sol[3] < ist[3]) ? -dif[3] / stepsMax : dif[3] / stepsMax;
  dir[4] = (sol[4] < ist[4]) ? -dif[4] / stepsMax : dif[4] / stepsMax;
}

// Step through interpolation, updating ist[], and move servos
void playInterpolation() {
  steps++;
  if (steps < stepsMax) {
    // Variable speed ramping at beginning and end of movement for smoothness
    if (steps == 20) time = del * 4;
    else if (steps == 40) time = del * 3;
    else if (steps == 80) time = del * 2;
    else if (steps == 100) time = del - 1;
    if (steps == stepsMax - 200) time = del * 2;
    else if (steps == stepsMax - 80) time = del * 3;
    else if (steps == stepsMax - 40) time = del * 4;
    else if (steps == stepsMax - 20) time = del * 5;

    // Update current position for each joint
    ist[0] += dir[0];
    ist[1] += dir[1];
    ist[2] += dir[2];
    ist[3] += dir[3];
    ist[4] += dir[4];

    move_servo(); // Move servos to new position
  } else {
    // At the end of interpolation for this step
    interpolateActive = false;
    arrayStep++;
    steps = 0;
    // Snap ist[] to exact target positions
    ist[0] = sol[0];
    ist[1] = sol[1];
    ist[2] = sol[2];
    ist[3] = sol[3];
    ist[4] = sol[4];
  }
}

// Handle serial commands from user for mode switching
void handleSerialCommands() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();

    if (command == "manual") {
      // Enter manual mode (direct potentiometer control)
      playmode = false;
      recordmode = false;
      interpolateActive = false;
      Manualmode = true; 
      Serial.println("Manual mode: Move potentiometers to control servos.");
    } else if (command == "record") {
      // Record current position to arrays
      if (arrayStep < 180) {
        recordmode = true;
        playmode = false;
        interpolateActive = false;
        Serial.println("Recording current potentiometer positions.");
      } else {
        Serial.println("Maximum steps recorded.");
      }
    } else if (command == "play") {
      // Play back recorded sequence
      if (arrayMax > 0) {
        playmode = true;
        interpolateActive = false;
        arrayStep = 0;
        Manualmode = false; 
        Serial.println("Playback mode: Interpolated movement between recorded steps.");
      } else {
        Serial.println("No recorded steps to play.");
      }
    } else if (command == "clear") {
      // Clear all recorded steps
      arrayStep = 0;
      arrayMax = 0;
      Serial.println("Recording cleared.");
    } else {
      Serial.println("Unknown command. Type 'manual', 'record', 'play', or 'clear'.");
    }
  }
}

/*

Notes for the next developer:

- Potential bugs in mapping(): The lines for wrist and gripper mapping use the wrong indices (ist[2] for wrist, ist[3] for gripper). They should probably be ist[3] and ist[4] respectively. Double-check and correct as needed based on your hardware wiring and potentiometer assignments.
The code supports manual positioning, recording a sequence, and smooth playback via interpolation.

- All timing is handled non-blocking for smooth control.

- Always test joint limits and ranges before using the robot on real hardware to avoid mechanical damage.
For more joints, expand array sizes and edit relevant sections.

- The code is designed for Arduino MEGA, so pin numbers and analog assignments assume MEGA compatibility.

*/