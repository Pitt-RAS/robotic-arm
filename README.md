# robotic-arm
Repo for code, designs, media, and other files for Pitt-RAS's robot arms project! Sub-project README files are included in respective folders, which include code descriptions & project notes. Updated as of end of Fall 2026 semester.

Current projects include:
- **HEBI Arm**: A 5-axis arm donated by HEBI robotics, which serves as a platform for several sub-projects. As of Fall 2026, the Robotic Arms project is developing a new gripper for the arm. The HEBI arm is also used as a general platform for teaching new robotics club members robotic control fundamentals & ROS2.

- **Linear Arm**: The linear arm is a student-built 3-axis arm which runs along a linear rail. First developed in Fall 2022, the arm is designed to follow a CV2-based python control script to identify & mimic a user's hand movements. The most recent major update to the arm was completed in Fall 2026 by member Sasha Roth. Changes include:
    - Migrating all python hand tracking & C++ motor driver control code to a Raspberry Pi 4 module built into the arm chassis, rather than a laptop + arduino nano setup.
    - Design & fabrication of a custom PiHat PCB for power distribution circuitry, motor drivers, and peripheral connections.
    - Updating chassis to be sleeker + more user-friendly
    - Creating a built-in USB camera mount and digital display, to eliminate the use of a laptop.

- **Neurorobotics Studio**: As of Fall 2026, there is also a Neurorobotics Studio-based project in development using the HEBI arm.

Projects are always ongoing, and students are encouraged to join existing projects & create their own through RAS!

To see the old repo before 2025 go to [Old Repo](https://github.com/Pitt-RAS/robotic-arm-old)
