#include "Controller.h"
// Ex04 labels for each Wi-Fi row: test name, direction, trial number. Change before each trial.
// Trials 1-6 (clockwise):
const char* SQUARE_LABEL = "square, clockwise, 1";
// Trials 7-11 (anticlockwise):
// const char* SQUARE_LABEL = "square, anticlockwise, 7";
// Ex05 labels for each Wi-Fi row: test name, trial number, condition. Change before each block; the trial number is the first trial of the block.
// Trial 1 (axis check):
// const char* GYRO_LABEL = "gyro, 1, axis_check";
// Trial 2 (commissioning):
// const char* GYRO_LABEL = "gyro, 2, commissioning";
// Trials 3-6 (stationary):
// const char* GYRO_LABEL = "gyro, 3, stationary";
// Trials 7-11 (clockwise):
// const char* GYRO_LABEL = "gyro, 7, clockwise";
// Trials 13-17 (anticlockwise):
// const char* GYRO_LABEL = "gyro, 12, anticlockwise";
// Trials 18-22 (clockwise, held back):
// const char* GYRO_LABEL = "gyro, 18, clockwise";
// Trials 23-27 (anticlockwise, held back):
const char* GYRO_LABEL = "gyro, 23, anticlockwise";
// Ex05 commanded turn (rad). 0.0 = stationary record, the motors are not used.
// Trials 1-6 (stationary):
// const float GYRO_TURN_RAD = 0.0;
// Trials 7-11 (clockwise):
// const float GYRO_TURN_RAD = -PI / 2.0;
// Trials 13-17 (anticlockwise):
// const float GYRO_TURN_RAD = PI / 2.0;
// Trials 18-22 (clockwise, held back):
// const float GYRO_TURN_RAD = -3.0 * PI / 4.0;
// Trials 23-27 (anticlockwise, held back):
const float GYRO_TURN_RAD = 3.0 * PI / 4.0;
// Ex05 record length (ms) after the button press. Turn records start the turn after 3 s still.
// Trial 1 (axis check):
// const unsigned long GYRO_RECORD_MS = 20000;
// Trial 2 (commissioning):
// const unsigned long GYRO_RECORD_MS = 5000;
// Trials 3-6 (stationary):
// const unsigned long GYRO_RECORD_MS = 30000;
// Trials 7-11 (clockwise):
// const unsigned long GYRO_RECORD_MS = 10000;
// Trials 13-17 (anticlockwise):
// const unsigned long GYRO_RECORD_MS = 10000;
// Trials 18-22 (clockwise, held back):
// const unsigned long GYRO_RECORD_MS = 10000;
// Trials 23-27 (anticlockwise, held back):
const unsigned long GYRO_RECORD_MS = 10000;
// Ex06 labels for each Wi-Fi row: test name, trial number, condition. Change before each trial.
// Conditions: C180_low/task/high_ccw/cw (calibration), H90_task_cw/ccw, H90_low/high_ccw/cw (held back), ARC_left/right (held back)
// Trial 1 (commissioning):
// const char* TURN_LABEL = "turnspeed, 1, pwm40_anticlockwise";
// Trials 2-7 (C180_task_ccw; trial 7 extra, same condition):
// const char* TURN_LABEL = "turnspeed, 2, C180_task_ccw";
// const char* TURN_LABEL = "turnspeed, 7, C180_task_ccw";   // extra trial, same condition as trials 2-6
// Trials 8-12:
// const char* TURN_LABEL = "turnspeed, 8, C180_low_cw";
// Trials 13-18:
// const char* TURN_LABEL = "turnspeed, 13, C180_high_ccw";
// Trials 19-23 (held back):
// const char* TURN_LABEL = "turnspeed, 19, H90_task_cw";
// Trials 24-29 (held back):
// const char* TURN_LABEL = "turnspeed, 24, ARC_left";
// Trials 30-34:
// const char* TURN_LABEL = "turnspeed, 30, C180_task_cw";
// Trials 35-40:
// const char* TURN_LABEL = "turnspeed, 35, C180_low_ccw";
// Trials 41-45:
// const char* TURN_LABEL = "turnspeed, 41, C180_high_cw";
// Trials 46-52 (held back):
// const char* TURN_LABEL = "turnspeed, 46, ARC_right";
// Trials 53-58 (held back):
// const char* TURN_LABEL = "turnspeed, 53, H90_low_ccw";
// Trials 59-63 (held back):
// const char* TURN_LABEL = "turnspeed, 59, H90_high_cw";
// Trials 68-73 (held back; 72 excluded):
// const char* TURN_LABEL = "turnspeed, 68, H90_task_ccw";
// Trials 74-80 (held back, check session; 74 and 75 excluded):
// const char* TURN_LABEL = "turnspeed, 74, C180_check_cw";
// Trials 81-86 (held back, check session; 81 excluded):
const char* TURN_LABEL = "turnspeed, 81, C180_check_ccw";
// Ex06 turn PWM (left, right). Trimmed with the team steady-state fits so both wheels turn at the same speed.
// const float TURN_LEFT_PWM = -31.0;  const float TURN_RIGHT_PWM = 30.0;   // anticlockwise, low
const float TURN_LEFT_PWM = -41.0;  const float TURN_RIGHT_PWM = 40.0;      // anticlockwise, task (team firmware)
// const float TURN_LEFT_PWM = -56.0;  const float TURN_RIGHT_PWM = 55.0;   // anticlockwise, high
// const float TURN_LEFT_PWM = 30.0;  const float TURN_RIGHT_PWM = -29.0;   // clockwise, low
// const float TURN_LEFT_PWM = 40.0;  const float TURN_RIGHT_PWM = -39.0;   // clockwise, task (team firmware)
// const float TURN_LEFT_PWM = 55.0;  const float TURN_RIGHT_PWM = -54.0;   // clockwise, high
// const float TURN_LEFT_PWM = 50.0;  const float TURN_RIGHT_PWM = 70.0;    // R200 arc, left (team firmware)
// const float TURN_LEFT_PWM = 71.0;  const float TURN_RIGHT_PWM = 49.0;    // R200 arc, right (team firmware)
// Ex06 PWM time (ms).
// const unsigned long TURN_MS = 1800;  // low (initial estimate)
// const unsigned long TURN_MS = 1200;  // task (trial 1, commissioning)
// const unsigned long TURN_MS = 1950;  // low, 180 deg
const unsigned long TURN_MS = 1220;     // task anticlockwise, 180 deg (team firmware)
// const unsigned long TURN_MS = 1240;  // task clockwise, 180 deg (team firmware)
// const unsigned long TURN_MS = 800;   // high, 180 deg
// const unsigned long TURN_MS = 780;   // high, 180 deg
// const unsigned long TURN_MS = 650;   // task clockwise, 90 deg (team firmware)
// const unsigned long TURN_MS = 1030;  // low, 90 deg
// const unsigned long TURN_MS = 420;   // high, 90 deg
// const unsigned long TURN_MS = 640;   // task anticlockwise, 90 deg
// const unsigned long TURN_MS = 1660;  // R200 arc, left (team firmware)
// const unsigned long TURN_MS = 1690;  // R200 arc, right (team firmware)
// Ex06 still time before the turn and logging time after it (ms).
const unsigned long STILL_MS = 1000;
const unsigned long SETTLE_MS = 2000;

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
const unsigned long Controller_c::RECOVERY_TIMEOUT_MS;
const uint16_t Controller_c::LINE_THRESHOLD;
constexpr float Controller_c::BASE_PWM;
constexpr float Controller_c::LINE_FOLLOW_GAIN;
constexpr float Controller_c::RECOVERY_LEFT_PWM;
constexpr float Controller_c::RECOVERY_RIGHT_PWM;

Controller_c::Controller_c()
  : update_timer(UPDATE_INTERVAL_MS),
    telemetry_timer(TELEMETRY_INTERVAL_MS) {
  reset();
}

void Controller_c::reset() {
  signal = 0;
  mode = WAITING;
  recovery_start_ms = 0;

}

uint8_t Controller_c::getSignal() const {
  return signal;
}

void Controller_c::setSignal(uint8_t requested_signal) {
  if (requested_signal == 0) {
    reset();
    return;
  }

  if (signal == 0) {
    signal = 1;
    mode = FOLLOWING_LINE;
    recovery_start_ms = 0;
  }
}

// void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
void Controller_c::update(Robot_c &robot, RobotIMU_c &imu, RobotWifiAP_c &server) {

  // Get the current count of milliseconds since the StampC3 was powered on.
  unsigned long now = robot.getMillis();

  // Check if our TaskTimer_c for the general controller update indicates
  // that it is the correct time to operate.  Note, we give the TaskTimer_c
  // the current count in milliseconds.
  // We do this because we don't want to query the robot faster than at 10ms
  // intervals.
  if (!update_timer.isReady(now)) {

    // TaskTimer_c says it is not ready, so we simply end this call to
    // the controller here by calling return.
    return;
  }

  // The TaskTimer_c was ready, so we now reset the TaskTimer_c so it
  // begins counting again.  We now run the remaining controller code.
  update_timer.resetTimer(now);

  // Ask the robot for latest information on surface reflectance sensors.
  robot.getSurfaceSensors();

  // Ask the robot for the latest encoder information, and then use this
  // to update the odometry on board the StampC3 (see OdometryModel.h).
  if (robot.getEncoders()) {
    odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  }

  // Pose estimation from the Pololu 3Pi robot itself.
  robot.getPose();

  // While waiting, a button press sets signal to 1 and starts the physical
  // robot's line follower, even without Processing connected. The transmitted
  // signal also starts an armed Digital Twin live comparison. This is a start
  // control, not a start/stop toggle; further presses are ignored while signal is 1.
  if (signal == 0) {
    if (robot.isButtonPressed()) {
      setSignal(1);
    }
  }

  // The user has started the demonstration, so we run the line following
  // controller code.
  if (signal == 1) {
    // runLineFollower(robot, now);
    // reportOdometry(robot, now); // Ex01 logger
    // Ex02: must stay inside 'if (signal == 1)' to make sure it runs only after the button press.
    // reportOdometryTranslation() starts the motion helper when the status is IDLE;
    // If it is outside of this block, it would run from power-on (mode == WAITING),
    // and the robot would start the motion helper without waiting for the button.
    // reportOdometryTranslation(robot, now); // Ex02 logger
    // reportOdometryRotation(robot, now); // Ex03 logger
    // testSquareMotion(robot, now); // Ex04 square benchmark
    // reportGyroscope(robot, imu, server, now); // Ex05 gyroscope logger
    reportTurnSpeed(robot, server, now); // Ex06 turn speed logger
  }

  // Use another TaskTimer_c to limit how often we transmit telemetry data
  // on WiFi and Serial.
  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
    // publishTelemetry(robot, server, now); // commented out
		// Report data over Wi-Fi when the controller is active
	// 	if( signal == 1 ) {
	// 		server.printf("%lu, %.3f, %.3f, %.3f, %ld, %ld, %s\n",
	// 						now,
	// 						odometry.pose.x,
	// 						odometry.pose.y,
	// 						odometry.pose.theta,
	// 						(long)robot.getLeftEncoderCount(),
	// 						(long)robot.getRightEncoderCount(),
	// 						SQUARE_LABEL
	// 						);
	// }
    // Ex04: the course block above stops after setSignal(0). Keep reporting while mode == STOPPED,
    // so the last rows are the odometry pose after the robot has stopped (to compare with the measured end pose).
    // if( mode == STOPPED ) {
    //   server.printf("%lu, %.3f, %.3f, %.3f, %ld, %ld, %s\n",
    //                 now,
    //                 odometry.pose.x,
    //                 odometry.pose.y,
    //                 odometry.pose.theta,
    //                 (long)robot.getLeftEncoderCount(),
    //                 (long)robot.getRightEncoderCount(),
    //                 SQUARE_LABEL
    //                 );
    // }

  }
}

bool Controller_c::lineDetected(const Robot_c &robot) const {
  // Note: only using the central sensor to detect a line.
  if (robot.surface.reading[2] >= LINE_THRESHOLD) {
    return true;
  }

  return false;
}

void Controller_c::runLineFollower(Robot_c &robot, unsigned long now) {
  bool line_detected = lineDetected(robot);

  if (!line_detected && mode == FOLLOWING_LINE) {
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
  }

  if (mode == SEARCHING_FOR_LINE) {
    if (line_detected) {
      mode = FOLLOWING_LINE;
    } else if (now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }
  }

  if (mode == STOPPED) {
    robot.setMotorPWM(0, 0);
    return;
  }

  if (mode == SEARCHING_FOR_LINE) {
    robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);
    return;
  }

  float error = (float)robot.surface.reading[1] - (float)robot.surface.reading[3];
  float turn = error * LINE_FOLLOW_GAIN;
  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
}

// Ex01 logger: prints one CSV row with time, left/right encoder counts, and odometry pose.
// No longer called in update(); kept as the original base code for reportOdometryTranslation().
void Controller_c::reportOdometry(Robot_c &robot, unsigned long now) {

  Serial.print( now );
	Serial.print( "," );
	Serial.print( robot.getLeftEncoderCount() );
	Serial.print( "," );
	Serial.print( robot.getRightEncoderCount() );
	Serial.print( "," );
	Serial.print( odometry.pose.x );
	Serial.print( "," );
	Serial.print( odometry.pose.y );
	Serial.print( "," );
	Serial.print( odometry.pose.theta );
	Serial.print( "\n" );
}

void Controller_c::reportOdometryTranslation(Robot_c &robot, unsigned long now) {

  // mode is not declared in this function and is not passed in as an argument.
  // It is a member variable of Controller_c (declared in Controller.h as "Mode mode;" using the Mode enum: WAITING, FOLLOWING_LINE, SEARCHING_FOR_LINE, STOPPED).
  // Because reportOdometryTranslation() is also a member function of Controller_c, it can use mode directly, same as runLineFollower().
  // mode is set to WAITING in reset(), and to FOLLOWING_LINE in setSignal(1).
  // Note: this is the controller's "mode", not robot.motion_status.mode (the motion helper's request type).

  // Only runs the motion helper and prints a row when the mode is not STOPPED.
  // When the motion helper reports COMPLETE, the mode changes to STOPPED, so this block will be skipped:
  // The motion helper will not be restarted, and no more rows are printed.
  if( mode != STOPPED ) {
  // Ask the 3Pi+ for the motion helper's current status over I2C and store it in robot.motion_status.
  // robot.motion_status.state: IDLE, RUNNING, COMPLETE, TIMEOUT or CANCELLED (see semtm0043-42.github.io/stampc3-reference.html).
  // This must run first, so that the checks below use the latest state rather than an old value.
  robot.getMotionStatus();

  if( robot.motion_status.state == MOTION_STATUS_IDLE ) {
  // IDLE: the motion helper has not received any request yet, for example just after the robot is powered on.
  // Request a straight-line motion with the commanded distance (positive = forward, negative = backward).
  // Once started, the status changes to RUNNING, so this branch will not be entered again. So, the move starts only once.
  // The value passed to startMoveDistance() is the commanded distance.
  // The real distance is separately measured with a ruler.
		robot.startMoveDistance(-125);
	} else if( robot.motion_status.state == MOTION_STATUS_COMPLETE ) {
  // COMPLETE: both encoders reach their targets. This also does not mean that the real distance equals the commanded distance.
  // setSignal(0)-> reset()-> signal = 0, mode = WAITING.
  // So, if 'mode = STOPPED;' was written before 'setSignal(0);', the mode would stay at WAITING.
  // No return here. So, one more row is printed after COMPLETE.
		setSignal(0);
		mode = STOPPED;

	}
  // RUNNING: no branch, so the motion helper is not restarted, it only checks the status and prints.
  // TIMEOUT/CANCELLED: no branch, so it will keep printing and never stop.
  // The given code has no branch for TIMEOUT/CANCELLED.

  // Labels: test name, trial number, commanded distance.
  // The trial number and commanded distance change for each trial.
	Serial.print("translation,115,-125,");
  // Data: time, left/right encoder counts, x, y, theta(rad).
	Serial.print( now );
	Serial.print( "," );
	Serial.print( robot.getLeftEncoderCount() );
	Serial.print( "," );
	Serial.print( robot.getRightEncoderCount() );
	Serial.print( "," );
	Serial.print( odometry.pose.x );
	Serial.print( "," );
	Serial.print( odometry.pose.y );
	Serial.print( "," );
	Serial.print( odometry.pose.theta );
	Serial.print( "\n" );

  }
}

void Controller_c::reportOdometryRotation(Robot_c &robot, unsigned long now) {

  // mode is not declared in this function and is not passed in as an argument.
  // It is a member variable of Controller_c (declared in Controller.h as "Mode mode;" using the Mode enum: WAITING, FOLLOWING_LINE, SEARCHING_FOR_LINE, STOPPED).
  // Because reportOdometryRotation() is also a member function of Controller_c, it can use mode directly, same as runLineFollower().
  // mode is set to WAITING in reset(), and to FOLLOWING_LINE in setSignal(1).
  // Note: this is the controller's "mode", not robot.motion_status.mode (the motion helper's request type).

  // Only runs the motion helper and prints a row when the mode is not STOPPED.
  // When the motion helper reports COMPLETE, the mode changes to STOPPED, so this block will be skipped:
  // The motion helper will not be restarted, and no more rows are printed.
  if( mode != STOPPED ) {
  // Ask the 3Pi+ for the motion helper's current status over I2C and store it in robot.motion_status.
  // robot.motion_status.state: IDLE, RUNNING, COMPLETE, TIMEOUT or CANCELLED (see semtm0043-42.github.io/stampc3-reference.html).
  // This must run first, so that the checks below use the latest state rather than an old value.
  robot.getMotionStatus();

  if( robot.motion_status.state == MOTION_STATUS_IDLE ) {
  // IDLE: the motion helper has not received any request yet, for example just after the robot is powered on.
  // Request an in-place rotation with the commanded angle in radians (positive = left turn/anticlockwise, negative = right turn/clockwise).
  // Once started, the status changes to RUNNING, so this branch will not be entered again. So, the rotation starts only once.
  // The value passed to startRotateAngle() is the commanded angle.
  // The real angle is measured separately on the printed test sheet.
		robot.startRotateAngle(-PI);
	} else if( robot.motion_status.state == MOTION_STATUS_COMPLETE ) {
 // COMPLETE: both encoders reach their targets. This also does not mean that the real angle equals the commanded angle.
  // setSignal(0)-> reset()-> signal = 0, mode = WAITING.
  // So, if 'mode = STOPPED;' was written before 'setSignal(0);', the mode would stay at WAITING.
  // No return here. So, one more row is printed after COMPLETE.
		setSignal(0);
		mode = STOPPED;

	}
  // RUNNING: no branch, so the motion helper is not restarted, it only checks the status and prints.
  // TIMEOUT/CANCELLED: no branch, so it will keep printing and never stop.
  // The given code has no branch for TIMEOUT/CANCELLED.

  // Labels: test name, trial number, commanded angle (rad).
  // The trial number and commanded angle change for each trial.
	Serial.print("rotation,60,-3.1416,");
  // Data: time, left/right encoder counts, x, y, theta(rad).
	Serial.print( now );
	Serial.print( "," );
	Serial.print( robot.getLeftEncoderCount() );
	Serial.print( "," );
	Serial.print( robot.getRightEncoderCount() );
	Serial.print( "," );
	Serial.print( odometry.pose.x );
	Serial.print( "," );
	Serial.print( odometry.pose.y );
	Serial.print( "," );
	Serial.print( odometry.pose.theta );
	Serial.print( "\n" );

  }
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms) {
  server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms,
    odometry.pose.x,
    odometry.pose.y,
    odometry.pose.theta,
    robot.getLeftMotorPWM(),
    robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(),
    (long)robot.getRightEncoderCount(),
    robot.surface.reading[0],
    robot.surface.reading[1],
    robot.surface.reading[2],
    robot.surface.reading[3],
    robot.surface.reading[4],
    signal
  );
  if ( Serial ) { // If serial is connected
    Serial.printf(
      "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
      timestamp_ms,
      odometry.pose.x,
      odometry.pose.y,
      odometry.pose.theta,
      robot.getLeftMotorPWM(),
      robot.getRightMotorPWM(),
      (long)robot.getLeftEncoderCount(),
      (long)robot.getRightEncoderCount(),
      robot.surface.reading[0],
      robot.surface.reading[1],
      robot.surface.reading[2],
      robot.surface.reading[3],
      robot.surface.reading[4],
      signal
    );
  }
}

void Controller_c::testSquareMotion( Robot_c &robot, unsigned long now ) {

	// Has the motion sequence finished?
	if ( mode != STOPPED ) {

		robot.getMotionStatus();

		// True before the first time the motion helper is called.
		if ( robot.motion_status.state == MOTION_STATUS_IDLE ) {

			// Initialise rotation count
			rotation_count = 0;

			// Configure new geometry
			// Ex04: effective radius from Ex02 (16.36 mm), effective separation from Ex03 (85.8 mm).
			robot.setMotionHelperGeometry( 16.36, 16.36, 85.8 );

			// Check it was received
			if ( robot.getMotionHelperGeometry() ) {
				Serial.printf("Set geometry: %.3f, %.3f, %.3f\n",
				robot.motion_geometry.left_wheel_radius_mm,
				robot.motion_geometry.right_wheel_radius_mm,
				robot.motion_geometry.wheel_separation_mm
			);

		} else {
			Serial.println("Failed to set new robot geometry");
			// Stop the robot.
			setSignal(0);
			mode = STOPPED;
			return;
		}

		// Start first movement
		// Ex04: side length 300 mm.
		robot.startMoveDistance( 300.0 );

	// Check for finished status for all subsequent status conditions
	} else if ( robot.motion_status.state == MOTION_STATUS_COMPLETE ) {

		// Just finished a distance travel?
		if ( robot.motion_status.mode == MOTION_MODE_DISTANCE ) {
			// Trigger next rotation
			// Ex04: clockwise square uses -PI / 2.0 (q = -1); anticlockwise uses PI / 2.0 (q = +1).
			// Trials 1-6 (clockwise):
			robot.startRotateAngle( -PI / 2.0 );
			// Trials 7-11 (anticlockwise):
			// robot.startRotateAngle( PI / 2.0 );
			return;
		}

		// Just finished a rotation?
		if ( robot.motion_status.mode == MOTION_MODE_ROTATION ) {
			rotation_count = rotation_count + 1;

			// Was that the fourth rotation?
			if ( rotation_count >= 4 ) {

				// Stop the robot.
				setSignal(0);
				mode = STOPPED;
				return;
			}

			// Trigger next forward translation
			robot.startMoveDistance( 300.0 );
			return;
		}

		} else {
			// Motion helper is running, do nothing.

		}
	}
}

void Controller_c::reportGyroscope(Robot_c &robot, RobotIMU_c &imu, RobotWifiAP_c &server, unsigned long now) {

  // Remember when the logger started (the first call after the button press).
  if( gyro_start_ms == 0 ) {
    gyro_start_ms = now;
  }

  // Turn record: stay still for 3 s, then start the turn once (the status is no longer IDLE after that).
  // Stationary record (GYRO_TURN_RAD = 0.0): the motors are never commanded.
  if( GYRO_TURN_RAD != 0.0 && now - gyro_start_ms >= 3000 ) {
    robot.getMotionStatus();
    if( robot.motion_status.state == MOTION_STATUS_IDLE ) {
      robot.startRotateAngle( GYRO_TURN_RAD );
    }
  }

  // End of the record: stop logging after GYRO_RECORD_MS.
  if( now - gyro_start_ms >= GYRO_RECORD_MS ) {
    setSignal(0);
  }

  if (imu.isSampleReady() && imu.read()) {
    RobotIMUSample_t sample = imu.getSample();
    // Convert and report this fresh sample here.
    // yaw_rate_dps uses gyro z (index 2) for now; change the index if the axis check shows another axis.
    float yaw_rate_dps = RobotIMU_c::gyroscopeToDegreesPerSecond( sample.gyroscope[2] );
    // test_name, trial_num, condition, sample_time_ms, imu_time_us, imu_sequence,
    // gyro_x_raw, gyro_y_raw, gyro_z_raw, yaw_rate_dps, left_encoder_count, right_encoder_count, odometry_theta_rad
    server.printf("%s, %lu, %lu, %lu, %d, %d, %d, %.4f, %ld, %ld, %.4f\n",
                  GYRO_LABEL,
                  now,
                  (unsigned long)sample.timestamp_us,
                  (unsigned long)sample.sequence,
                  sample.gyroscope[0],
                  sample.gyroscope[1],
                  sample.gyroscope[2],
                  yaw_rate_dps,
                  (long)robot.getLeftEncoderCount(),
                  (long)robot.getRightEncoderCount(),
                  odometry.pose.theta
                  );
  }
}

void Controller_c::reportTurnSpeed(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {

  // Remember when the logger started (the first call after the button press).
  if( turn_start_ms == 0 ) {
    turn_start_ms = now;
  }
  unsigned long t = now - turn_start_ms;

  // Still for STILL_MS, open-loop turn for TURN_MS, then motors off.
  if( t >= STILL_MS && t < STILL_MS + TURN_MS ) {
    robot.setMotorPWM( TURN_LEFT_PWM, TURN_RIGHT_PWM );
  } else {
    robot.setMotorPWM( 0, 0 );
  }

  // End of the record: SETTLE_MS after the turn, so the last rows are at rest.
  if( t >= STILL_MS + TURN_MS + SETTLE_MS ) {
    setSignal(0);
    mode = STOPPED;
  }

  // test_name, trial_num, condition, sample_time_ms, left_encoder_count, right_encoder_count,
  // x, y, theta, left_pwm, right_pwm
  server.printf("%s, %lu, %ld, %ld, %.3f, %.3f, %.4f, %d, %d\n",
                TURN_LABEL,
                now,
                (long)robot.getLeftEncoderCount(),
                (long)robot.getRightEncoderCount(),
                odometry.pose.x,
                odometry.pose.y,
                odometry.pose.theta,
                (int)robot.getLeftMotorPWM(),
                (int)robot.getRightMotorPWM()
                );
}