#include "Controller.h"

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

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {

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
    reportOdometryRotation(robot, now);
  }

  // Use another TaskTimer_c to limit how often we transmit telemetry data
  // on WiFi and Serial.
  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
    // publishTelemetry(robot, server, now); // commented out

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
  // Commanded angle (rad):
		// robot.startRotateAngle(PI / 2.0);
		// robot.startRotateAngle(-PI / 2.0);
		// robot.startRotateAngle(3.0 * PI / 4.0);
		// robot.startRotateAngle(-3.0 * PI / 4.0);
		// robot.startRotateAngle(PI);
		// robot.startRotateAngle(-PI);   // Ex03 trial 60; Ex06 anchor trial 60
		// robot.startRotateAngle(PI);    // Ex06 anchor trial 61
		// robot.startRotateAngle(-PI);   // anchor trials 64, 66
		robot.startRotateAngle(PI);       // anchor trials 65, 67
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
	// Serial.print("rotation,60,-3.1416,");   // Ex03 trial 60; Ex06 anchor trial 60
	// Serial.print("rotation,61,3.1416,");    // Ex06 anchor trial 61
	// Serial.print("rotation,64,-3.1416,");   // anchor trial 64
	// Serial.print("rotation,65,3.1416,");    // anchor trial 65
	// Serial.print("rotation,66,-3.1416,");   // anchor trial 66
	Serial.print("rotation,67,3.1416,");       // anchor trial 67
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
