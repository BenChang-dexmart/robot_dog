# 2026-10-15 correction note for 2026-10-15_aaeon_final_check_0928.log (IMU)

Operator, 2026-10-15 after the check: the HI14 IMU was only lying on the desk for a bench test; it is not mounted on the dog.

- The readings in the log stand (hardware): at rest linear_acceleration z -9.738 m/s^2, /imu/euler x -179.4 deg.
- The log's sentence "the module is mounted upside down: /imu/data z points down" is wrong as a statement about the dog.
  It only describes how the module lay on the desk. The mounting direction on the dog is UNKNOWN until the IMU is installed
  and measured.
- HI14 datasheet 8.1: carrier frame RFU (X right, Y forward, Z up); the driver passes the axes through without rotation.
