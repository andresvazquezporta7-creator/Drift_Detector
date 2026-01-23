RC Car Drift Detector (ESP32)
This project detects drift in a RC car by comparing:
- Expected yaw rate (from steering angle and wheel speed)
- Measured yaw rate (IMU)

Sensors:
- MT6701 magnetic encoder
- ICM20948 IMU

The system runs in real time on an ESP32 and indicates drift via LED.
