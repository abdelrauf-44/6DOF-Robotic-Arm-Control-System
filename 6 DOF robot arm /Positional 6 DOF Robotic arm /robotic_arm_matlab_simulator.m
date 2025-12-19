% =========================================================================
% Filename		: robotic_arm_matlab_simulator.m
% Date Created 	: 2025-08-13
% Date Completed 	: 2025-08-15
% Author 		: Mohamed Abdelrauf Saleh 
% Compiler 		: MATLAB R2023b
% PC OS 		: Windows 10
% 
% =========================================================================
% MATLAB Simulator for 6-DOF Robotic Arm (DIYMORE)
% =========================================================================
% This script simulates the kinematics of a 6-DOF robotic arm, allowing you
% to input a target point in cylindrical coordinates and visualize the arm's
% configuration after solving inverse kinematics.
% 
% KEY FEATURES:
% - User inputs target in cylindrical coordinates (theta, R, Z) and gripper orientation.
% - Robot arm is modeled with correct link lengths and joint limits.
% - Calculates and displays the required joint angles using inverse kinematics.
% - Plots the robot arm and a board (e.g., a PCB) for context.
% - Prints the solved joint angles and the final end-effector pose.
%
% USAGE:
% - Run the script and follow the input prompts.
% - Useful for testing kinematics before implementing on Arduino hardware.
%
% MAIN PURPOSE:
% To aid in programming and verifying pick-and-place tasks for a real
% robotic arm used to place electronic components on a PCB.
% =========================================================================

% ========================== USER INPUTS ==================================
theta = input("Enter the angle that the target at in degree: "); % Target angle in degrees
R = input("Enter the radial distance from the arm to the target in (cm): "); % Radial distance
Z = input("Enter the height of the tagret in (cm): "); % Height
orientation = input("Enter the orientation that the gripper will be at in radian ('Ex: pi, pi/2'): "); % Orientation (roll)

% ========================== BOARD (PCB) MODEL ============================
% Create a collision box to represent the PCB board area
board = collisionBox(0.30, 0.20, 0.001);  % (X length, Y length, Z thickness)
Tboard = trvec2tform([0.26 0 0]);         % Place board 26 cm in front of base
board.Pose = Tboard;

% ========================== ROBOT STRUCTURE ==============================
% Build a 6-DOF robot arm using MATLAB's rigidBodyTree

robot = rigidBodyTree('DataFormat','row','MaxNumBodies',6);

%% Base rotation joint (Joint 1)
body1 = rigidBody('base_link');
jnt1 = rigidBodyJoint('base_rotation','revolute');
setFixedTransform(jnt1,trvec2tform([0 0 0.055])); % base height 5.5 cm
jnt1.JointAxis = [0 0 1]; 
jnt1.PositionLimits = deg2rad([0 180]);
body1.Joint = jnt1;
addBody(robot,body1,'base');

%% Shoulder joint (Joint 2)
body2 = rigidBody('shoulder');
jnt2 = rigidBodyJoint('shoulder_pitch','revolute');
setFixedTransform(jnt2,trvec2tform([0 0 0.01])); % shoulder is 1cm above base
jnt2.JointAxis = [0 1 0];
jnt2.PositionLimits = deg2rad([0 180]);
body2.Joint = jnt2;
addBody(robot,body2,'base_link');

%% Elbow joint (Joint 3)
body3 = rigidBody('elbow');
jnt3 = rigidBodyJoint('elbow_pitch','revolute');
setFixedTransform(jnt3,trvec2tform([0 0 0.13])); % 13 cm link
jnt3.JointAxis = [0 1 0];
jnt3.PositionLimits = deg2rad([0 155]);
body3.Joint = jnt3;
addBody(robot,body3,'shoulder');

%% Wrist pitch joint (Joint 4)
body4 = rigidBody('wrist_pitch');
jnt4 = rigidBodyJoint('wrist_pitch','revolute');
setFixedTransform(jnt4,trvec2tform([0 0 0.11])); % 11 cm link
jnt4.JointAxis = [0 1 0];
jnt4.PositionLimits = deg2rad([0 140]);
body4.Joint = jnt4;
addBody(robot,body4,'elbow');

%% Wrist roll joint (Joint 5)
body5 = rigidBody('wrist_roll');
jnt5 = rigidBodyJoint('wrist_roll','revolute');
setFixedTransform(jnt5,trvec2tform([0 0 0.15])); % 15 cm link
jnt5.JointAxis = [1 0 0];
jnt5.PositionLimits = deg2rad([-180 180]);
body5.Joint = jnt5;
addBody(robot,body5,'wrist_pitch');

%% Gripper joint (Joint 6)
body6 = rigidBody('gripper');
jnt6 = rigidBodyJoint('gripper_act','revolute');
setFixedTransform(jnt6,trvec2tform([0.0 0.02 0])); % Gripper offset
jnt6.JointAxis = [0 1 0];
jnt6.PositionLimits = deg2rad([0 90]); % Gripper open/close
body6.Joint = jnt6;
addBody(robot,body6,'wrist_roll');

%% Show robot structure in command window
showdetails(robot);

% ========================== COORDINATE TRANSFORM =========================
% Function to convert cylindrical to Cartesian coordinates
cyl2cart = @(theta_deg,R,z) deal( ...
    R*cosd(theta_deg), ... % x
    R*sind(theta_deg), ... % y
    z);                    % z

[x,y,z] = cyl2cart(theta,R/100,Z/100); % Convert to meters for MATLAB

% ========================== INVERSE KINEMATICS (IK) ======================
ik = inverseKinematics('RigidBodyTree',robot);

% Define target pose (position + orientation)
targetPose = trvec2tform([x y z]) * axang2tform([0 1 0 orientation]);

% IK weights: prioritize orientation more than position
weights = [0.25 0.25 0.25 1 1 1];
initialGuess = robot.homeConfiguration;

% Solve IK (find joint angles for end-effector to reach target pose)
[configSol, solInfo] = ik('gripper',targetPose,weights,initialGuess);

% ========================== RESULTS & VISUALIZATION ======================

% Get the transform (pose) of the gripper in base frame
eeTform = getTransform(robot, configSol, 'gripper');

% Extract position
eePosition = tform2trvec(eeTform);

% Extract orientation (as roll-pitch-yaw)
eeOrientation = tform2eul(eeTform); % [Z Y X] Euler angles

% Display results
fprintf('\nEnd-Effector Position (m): X=%.3f, Y=%.3f, Z=%.3f\n', ...
        eePosition(1), eePosition(2), eePosition(3));

fprintf('End-Effector Orientation (deg): Roll=%.2f, Pitch=%.2f, Yaw=%.2f\n', ...
        rad2deg(eeOrientation(3)), rad2deg(eeOrientation(2)), rad2deg(eeOrientation(1)));

% Plot the robot arm at the calculated configuration, with the board
figure;
show(robot,configSol,'PreservePlot',false);
hold on
show(board)
title('6-DOF DIYMORE Robot Arm IK Solution');

% Print joint angles (degrees) for each joint
disp('Joint Angles (degrees):');
for i = 1:length(configSol)
    fprintf('%s : %.2f°\n', robot.Bodies{i}.Name, rad2deg(configSol(i)));
end

% =========================================================================
% END OF SCRIPT
% =========================================================================

% NOTES FOR FUTURE USERS/INTERNS:
% - Adjust link lengths and joint limits as per your actual hardware.
% - The script is a powerful tool for testing kinematics and planning
%   pick-and-place positions for the PCB soldering application.
% - You can use the printed joint angles as reference for Arduino code.
% - If you change the robot geometry, update the link lengths and axes above.
% =========================================================================