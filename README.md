# Motor-Deadband-Analysis
 In Controller.cpp 2 new functions were created
 
 a] measureWheelSPeed to count and get encoder counts of both right and left wheel
 
 b] testDeadband to test when does both the motors get into sustained motion

 In Controller.h new states and parameters are defined for testing deadband.

 The deadband_receiver.py files help in retreving data over wifi from robot and also send command through laptopn to robot for start, stop and abort function.

 Measure_data_files contains all test data files retrived through robot tests over wifi.
