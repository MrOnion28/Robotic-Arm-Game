# Robotic Arm
This is a game where you can control a robotic arm to pick up objects and deposit them or let the robot do it automatically and you place the objects. It uses many different concepts to simulate accurate real-life behaviour and movement. For example, it uses real-life physics to simulate the acceleration and stopping distance of motors. It also uses for forward kinematics to calculate where the arm's joints will be with the current angles between them. It uses Cyclic Coordinate Descent(CCD) to find the optimum configuration for the arm to move to based of calculating which angle and joint position will bring the arm closer to its target. It then creates a motion plan of how to move to an object and how to get it to its destination based on the current arm angles and how to change them to the target angles of where the arm wants to be. It then update this motion plan when the bot moves.

# Playing the game
Playing the game is very simple: just click the link below!

Controls:

Click to place balls for the Robot to collect(it won't place if not in range)

Press 'a' to swap modes from automatic to manual and vice versa

Drag mouse if in manual mode to move arm to light grey line and press space to open/close the gripper

[Play demo here](https://golden-praline-4e3119.netlify.app)

<img width="948" height="488" alt="image" src="https://github.com/user-attachments/assets/be68dc5f-155d-4fe6-840b-ad2d7e56472e" />

# AI use
AI was used to help me make my project however its main function was to guide me through the steps of how to build this project not to generate code.

