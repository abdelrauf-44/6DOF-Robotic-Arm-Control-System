/*
 =========================================================================
 Filename        		: ESP32_for_teseted_robotic_arm.ino
 Date Created    	: 2025-08-04
 Date Completed 	: 2025-08-10
 Author          		: Mohamed Abdelrauf Saleh 
 Compiler/IDE    	: Arduino IDE 2.3.6
 PC OS          		: Windows 10
 Description     	: ESP32 code for receiving remote control instructions from the Blynk App and sending them as digital signals to the Arduino MEGA to control a 6-DOF robotic arm for PCB component pick-and-place.
 =========================================================================
*/


/*************************************************************
  ESP32 + Blynk Remote Control for Robot Arm

  This sketch connects an ESP32 to WiFi and Blynk cloud,
  exposing 8 digital output pins to control an Arduino-based
  robot arm remotely via the Blynk app.

  Each output pin corresponds to a movement or action:
  Forward, Backward, Left, Right, Lift up, Put down, Grab, Place.

  The ESP32 receives commands from the Blynk app (virtual pins V0-V7)
  and sets the corresponding digital output pins HIGH or LOW.
  These pins are then read by the Arduino MEGA to actuate the robot arm.

  NOTE: This requires the ESP32 Arduino package:
    https://github.com/espressif/arduino-esp32

  Make sure to:
    - Select the correct ESP32 board in Tools -> Board
    - Update WiFi credentials and Blynk authentication token
 *************************************************************/

/* Uncomment this to enable debug prints */
//#define BLYNK_PRINT Serial


// ************ Section A **********************// 


/* Fill in information from Blynk Device Info here */
#define BLYNK_TEMPLATE_ID "TMPL6rXZ36Yk2"
#define BLYNK_TEMPLATE_NAME "ROBOT ARM"
#define BLYNK_AUTH_TOKEN "dqqgH_qsNZ69EEldWwtMoEmn5_eATT1_"

// Define output pins for each robot arm instruction
#define Forward_pin 0   // GPIO0: Move Forward (Base/Shoulder)
#define Right_pin 1     // GPIO1: Move Right
#define Backward_pin 2  // GPIO2: Move Backward
#define Left_pin 3      // GPIO3: Move Left
#define lift_pin 6      // GPIO6: Lift Up (Elbow/Wrist)
#define put_pin 7       // GPIO7: Put Down
#define Grab_pin 8      // GPIO8: Grab (Gripper close)
#define place_pin 9     // GPIO9: Place (Gripper open)

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>

// WiFi credentials for wireless connection
char ssid[] = "iPhone.se";      // Change to your WiFi SSID
char pass[] = "hamo4444";       // Change to your WiFi password




// ************ Section A **********************// 


// Each handler below is called when the Blynk app toggles a button.
// It receives the value (0 or 1) and sets the corresponding output pin.
BLYNK_WRITE(V0) {           // Forward Button in Blynk app
  int Forward = param.asInt();
  digitalWrite(Forward_pin, Forward);
}

BLYNK_WRITE(V1) {           // Left Button
  int Left = param.asInt();
  digitalWrite(Left_pin, Left);
}

BLYNK_WRITE(V2) {           // Backward Button
  int Backward = param.asInt();
  digitalWrite(Backward_pin, Backward);
}

BLYNK_WRITE(V3) {           // Right Button
  int Right = param.asInt();
  digitalWrite(Right_pin, Right);
}

BLYNK_WRITE(V4) {           // Grab Button
  int Grab = param.asInt();
  digitalWrite(Grab_pin, Grab);
}

BLYNK_WRITE(V5) {           // Place Button
  int place = param.asInt();
  digitalWrite(place_pin, place);
}

BLYNK_WRITE(V6) {           // Lift Up Button
  int lift = param.asInt();
  digitalWrite(lift_pin, lift);
}

BLYNK_WRITE(V7) {           // Put Down Button
  int put = param.asInt();
  digitalWrite(put_pin, put);
}

void setup()
{
  // Debug console for troubleshooting (optional)
  Serial.begin(9600);

  // Connect to Blynk cloud using provided token and WiFi credentials
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  // Configure all control pins as outputs (send signals to Arduino MEGA)
  pinMode(Forward_pin, OUTPUT);
  pinMode(Right_pin, OUTPUT);
  pinMode(Backward_pin, OUTPUT);
  pinMode(Left_pin, OUTPUT);
  pinMode(lift_pin, OUTPUT);
  pinMode(put_pin, OUTPUT);
  pinMode(Grab_pin, OUTPUT);
  pinMode(place_pin, OUTPUT);

  // Optional: set all pins LOW at startup
  digitalWrite(Forward_pin, LOW);
  digitalWrite(Right_pin, LOW);
  digitalWrite(Backward_pin, LOW);
  digitalWrite(Left_pin, LOW);
  digitalWrite(lift_pin, LOW);
  digitalWrite(put_pin, LOW);
  digitalWrite(Grab_pin, LOW);
  digitalWrite(place_pin, LOW);
}

// Main loop keeps Blynk connection alive and responsive
void loop()
{
  Blynk.run();
}

/*
------------------------------------------------------------------------------
NOTES FOR THE NEXT DEVELOPER:

- This code allows remote control of a robot arm via the Blynk app and ESP32.
- Each action button in the Blynk app (V0–V7) corresponds to a digital output pin.
- These pins should be connected to the Arduino MEGA's digital input pins.
- When a button is pressed, ESP32 sets the output HIGH; otherwise, LOW.
- On the Arduino, use digitalRead() to detect which action is requested.

- Make sure the ESP32 and Arduino MEGA share a common ground.
- Change pin numbers if any of GPIO0–GPIO9 are unavailable or reserved on your ESP32 board.
- Blynk cloud and WiFi connection are required for remote control.

- For troubleshooting, open Serial Monitor at 9600 baud.

- To add more actions, define new pins and add more BLYNK_WRITE handlers.

------------------------------------------------------------------------------
*/