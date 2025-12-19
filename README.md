# 🤖 6DOF Robotic Arm – Continuous & Positional Servo Versions

![Arduino](https://img.shields.io/badge/Arduino-MEGA-blue)
![ESP32](https://img.shields.io/badge/ESP32-Wireless-green)
![Robotics](https://img.shields.io/badge/Robotics-6DOF-orange)
![Status](https://img.shields.io/badge/Status-Completed-success)
![License](https://img.shields.io/badge/License-Educational-lightgrey)

This repository contains **two different 6-DOF robotic arm implementations** developed for learning, experimentation, and **PCB electronic component pick-and-place** applications.

The project is documented in a **simple and beginner-friendly way**, so anyone can follow and understand it.

---

## 📦 What Is Inside This Repository?

This repository includes code for **TWO robotic arms**:

- 🟢 **Continuous Servo Robotic Arm**
- 🔵 **Positional Servo Robotic Arm**

⚠️ **Important:**  
These two arms use **different types of servo motors** and **different control logic**.

---

## 🦾 Robotic Arm Versions Explained

### 🔹 1. Continuous Servo Robotic Arm

This version focuses on **wireless control and basic motion testing**.

**Key features:**
- Continuous rotation servos (360°)
- No position or angle feedback
- Wireless control using:
  - ESP32
  - Blynk mobile application
- Button-based predefined movements

**Main files:**
- `arduino_Continous_servo_robot arm.ino`
- `ESP32_for_continous_robotic_arm.ino`

🎥 **Demo Video – Continuous Servo Arm:**  
https://drive.google.com/file/d/1ZdjTwEBfqQyQjy-e3msprWd13XIOI8k5/view?usp=drive_link

✅ Best for:
- ESP32–Arduino communication
- PWM control for continuous servos
- Wireless robot control experiments

❌ Not suitable for precise positioning

---

### 🔹 2. Positional Servo Robotic Arm (Recommended)

This is the **final and recommended version** of the project.

**Key features:**
- Positional servos (0–180°)
- Accurate joint angle control
- Supports automation using teaching and playback

**Control modes:**
- Manual control using potentiometers
- Record joint positions (keyframes)
- Smooth playback with interpolation

**Main file:**
- `Arduino_postional_servo_robotic_arm.ino`

🎥 **Demo Video – Positional Servo Arm:**  
https://drive.google.com/file/d/1w9KOKcf74Jd9skc6fsZsKqrHLpISBwF7/view?usp=sharing

✅ Best for:
- Pick-and-place applications
- Repeatable PCB component placement
- Learning robotic automation concepts

---

## ▶️ How to Run the Project

### Continuous Servo Arm
1. Upload `arduino_Continous_servo_robot arm.ino` to **Arduino MEGA**
2. Upload `ESP32_for_continous_robotic_arm.ino` to **ESP32**
3. Configure WiFi and Blynk credentials
4. Power servos using an external power supply
5. Control the arm using the **Blynk app**

---

### Positional Servo Arm
1. Connect potentiometers to Arduino analog pins
2. Upload `Arduino_postional_servo_robotic_arm.ino` to **Arduino MEGA**
3. Open the Serial Monitor
4. Use the commands:
   - `manual` → manual joint control
   - `record` → save current position
   - `play` → replay motion
   - `clear` → erase recorded steps

---

## 🧠 MATLAB Kinematic Simulator

A MATLAB simulator was developed to:
- Validate workspace reachability
- Test forward and inverse kinematics
- Visualize joint motion before hardware execution

**File:**
- `robotic_arm_matlab_simulator.m`

---

## 🛠 Hardware Summary

- Arduino MEGA 2560
- ESP32 (continuous servo version)
- MG996R servo motors
  - Continuous rotation (360°)
  - Positional (180°)
- External 6–7.4V servo power supply
- Potentiometers for manual control

⚠️ **Always connect a common GND between Arduino, ESP32, and servo power supply**

---

## 🎓 Project Background

This project was developed for:
- Educational purposes
- Internship and academic training
- Learning control, automation, and robotics fundamentals

---

## 👤 Author

**Mohamed Abdelrauf Saleh Lazim**  
Electrical Engineering – Control & Automation  
Universiti Teknologi Malaysia (UTM)

---

## 📄 License

This project is shared for **educational and research purposes**.
