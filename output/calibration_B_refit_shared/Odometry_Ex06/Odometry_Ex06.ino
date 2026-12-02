#include <Wire.h>

#include "RobotWifiAP.h"

/** @brief WiFi access-point and TCP server used for optional telemetry. */
RobotWifiAP_c server("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD", 80);

#include "Robot.h"
#include "RobotIMU.h"
#include "Controller.h"


/** @brief Hardware-facing interface to the Pololu robot. */
Robot_c robot;
/** @brief Direct interface to the 3Pi+ accelerometer, gyro, and magnetometer. */
RobotIMU_c imu;
/** @brief Supplied nominal line-following controller. */
Controller_c controller;


/** @brief Initialises serial, WiFi, IMU, and the supplied robot-controller baseline. */
void setup() {

  Serial.begin(115200);
  server.begin();

  robot.initialise("kskbl");
//  robot.initialise("team name");

  // Ex02 step 10: set the calibrated effective shared wheel radius (16.36 mm, selected in Ex02 step 9).
  // Called after robot.initialise(): initialise() does not use the odometry model, and these setters only
  // change the local model on the StampC3 (no I2C command; the 3Pi+ motion helper is not affected).
  // Ex06: nominal geometry (16.0 mm, 90.0 mm), same as the team firmware. Setters below are not used.
  // controller.odometry.setLeftWheelRadiusMm( 16.36 );
  // controller.odometry.setRightWheelRadiusMm( 16.36 );
  // Ex03: set the calibrated effective wheel separation (85.8 mm, mean of 20 calibration trials, trials 4-29).
  // wheelSeparationMm is a public member of OdometryModel_c (no setter), so it is assigned directly.
  // Only the local odometry model changes; the 3Pi+ motion helper geometry is not changed (nominal 86.18 mm).
  // controller.odometry.wheelSeparationMm = 85.8;

  // Robot_c starts the shared I2C bus before RobotIMU_c uses it. IMU readings
  // come directly from the sensor ICs and do not pass through the middleware.
  if (!imu.initialise() ) {
    Serial.println("Warning: LSM6DS33 IMU was not detected.");
    robot.setLED( 90, 50, 0, 100 ); // orange warning
  }

}


/** @brief Maintains telemetry transport and runs the controller repeatedly. */
void loop() {
  // Accept or maintain the optional Processing telemetry connection. The
  // controller continues to run even when no client is connected.
  server.update();

  
  // Run an iteration of the robot controller code.
  // Develop controller routines in Controller.cpp; edit parameters in Controller.h.
  // controller.update(robot, server);
  controller.update(robot, imu, server); // Ex05: pass the IMU to the controller

}
