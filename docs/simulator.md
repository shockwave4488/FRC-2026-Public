# Startup the simulator
1. Build your code. In the VScode terminal type ".\gradlew build" when thats done go onto step 2
2. Startup simulator. Press ctrl+shift+p in VScode at the same time, then type "simulate robot code", and confirm SimGUI is checked and click OK.
3. Plug in a controller and on the robot simulation tab in the simulator window drag the controller (usually "wired controller") to joystick[0]
4. When done open advantage scope, click on 3d field and then open the game field on the bottom right tab
5. Click on File in AdvantageScope, connect to simulator, "default: network table 4" then click on it
6. Find and drag RobotPose under SmartDashboard to the field model from the left dashboard
7. On the robot simulation in robot state click enable Teleop
8. The robot should be driving and working.