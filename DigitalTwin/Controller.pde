/**
 * @brief Timed-PWM motion experiment controller shared conceptually with StampC3.
 * @details The controller reads cached robot values at a fixed interval and
 * commands requested PWM values. It is intentionally separate from the
 * physical-response models so those models can be revised independently.
 */
class Controller_c {
  /** @brief Minimum interval between control/acquisition updates, in ms. */
  final int UPDATE_INTERVAL_MS = 10;
  /** @brief Interval reserved for telemetry work, in ms. */
  final int TELEMETRY_INTERVAL_MS = 50;
  int signal = 0;
  // 单动作与 E5 组合路径试验：执行状态和动作编号，和StampC3那边对应
  final int PHASE_WAITING = 0, PHASE_RUNNING = 1, PHASE_SETTLING = 2, PHASE_DONE = 3;
  final int STRAIGHT_FWD = 0, TURN_LEFT = 1, TURN_RIGHT = 2, ARC_LEFT = 3, ARC_RIGHT = 4;
  final int ROUTE_E5_DUAL_ARC = 5;
  int phase = PHASE_WAITING;
  int motionStep = ROUTE_E5_DUAL_ARC;
  boolean routeStarted = false;
  long routeStartMs = 0, motionStartMs = 0, settlingStartMs = 0;
  int routeSegmentIndex = 0;
  PrintWriter telemetryWriter = null;
  boolean telemetryClosed = false;

  /** @brief TaskTimer_c to keep aligned with code from Arduino platform */
  TaskTimer_c update_timer = new TaskTimer_c( UPDATE_INTERVAL_MS );
  TaskTimer_c telemetry_timer = new TaskTimer_c( TELEMETRY_INTERVAL_MS );

  // 和StampC3一样，创建时先调用reset()，让reset()里选的动作生效
  Controller_c() {
    reset();
  }
  
  /** @brief Returns the controller to its inactive waiting state. */
  void reset() {
    signal = 0;
    // 每次试验只改这一行，选这次跑哪个动作
    // motionStep = STRAIGHT_FWD;
    // motionStep = TURN_LEFT;
    // motionStep = TURN_RIGHT;
    // motionStep = ARC_LEFT;
    // motionStep = ARC_RIGHT;
    motionStep = ROUTE_E5_DUAL_ARC;
    phase = PHASE_WAITING;
    routeStarted = false;
    routeStartMs = 0;
    motionStartMs = 0;
    settlingStartMs = 0;
    routeSegmentIndex = 0;
    if (telemetryWriter != null) {
      telemetryWriter.flush();
      telemetryWriter.close();
      telemetryWriter = null;
    }
    telemetryClosed = false;
  }

  /** @return The latched start signal: 0 while waiting, 1 once started. */
  int getSignal() {
    return signal;
  }

  /**
   * @brief Updates the latched start signal.
   * @param requested Zero resets the controller; a non-zero value starts it.
   */
  void setSignal(int requested) {
    if (requested == 0) {
      reset();
      return;
    }
    if (signal == 0) {
      signal = 1;
    }
  }

  /**
   * @brief Runs at most one periodic controller update.
   * @param robot Simulated robot supplying cached readings and accepting PWM.
   * @note No update occurs until UPDATE_INTERVAL_MS has elapsed in simulation
   * time.
   */
  void update(Robot_c robot) {
    long now = robot.getMillis();

    if ( !update_timer.isReady(now) ) {
      return;
    }

    update_timer.resetTimer( now );

    robot.getSurfaceSensors();
    robot.getEncoders();
    robot.getPose();

    if (signal == 1) {
      if (!routeStarted) {
        routeStarted = true;
        routeStartMs = now;
        println("START," + now);
      }
      updateMotion(robot, now);
    }

    if ( telemetry_timer.isReady(now) ) {
      telemetry_timer.resetTimer(now);
      publishTelemetry(robot); // Note: in simulation this is a dummy call
    }
  }

  /** @brief 每周期执行当前动作，跑完后一直停车。 */
  void updateMotion(Robot_c robot, long now) {
    if (phase == PHASE_DONE) {
      robot.setMotorPWM(0, 0);
      return;
    }
    // 开始后先静止1 s
    if (now - routeStartMs < 1000) {
      robot.setMotorPWM(0, 0);
      return;
    }
    // 按 data/forward_steady 与 data/reverse_steady 的 counts/s–PWM 拟合 + r=16mm, B=90mm 计算，和Controller.cpp保持一致
    switch (motionStep) {
      case STRAIGHT_FWD:
        runTimedPwm(robot, now, 58, 57, 1940);
        break;
      case TURN_LEFT:
        runTimedPwm(robot, now, -41, 40, 1250);  // 180° 第1组 B=90 r=16
        break;
      case TURN_RIGHT:
        runTimedPwm(robot, now, 40, -39, 1270);  // 180° 第1组 B=90 r=16
        break;
      case ARC_LEFT:
        // runTimedPwm(robot, now, 48, 68, 1730);  // 第1组 B=90 r=16
        // runTimedPwm(robot, now, 50, 70, 1610);  // 第2组 B=85.8 r=16.36
        runTimedPwm(robot, now, 50, 70, 1660);     // 第3组 B=85.8 r=16.36 +阶跃响应（转角补偿）
        break;
      case ARC_RIGHT:
        // runTimedPwm(robot, now, 69, 47, 1730);  // 第1组 B=90 r=16
        // runTimedPwm(robot, now, 71, 49, 1610);  // 第2组 B=85.8 r=16.36
        runTimedPwm(robot, now, 71, 49, 1690);     // 第3组 B=85.8 r=16.36 +阶跃响应（转角补偿）
        break;
      case ROUTE_E5_DUAL_ARC: {
        // 方案A：5段双180°+双弧+直行（100% 复用 E1–E3 原装动作，X∈[0,200], Y∈[0,200]）
        // 第1组：名义参数 B=90, r=16
        // int[][] routeDualArc = {
        //   { 48, 68, 1730 }, { 40, -39, 1270 }, { 69, 47, 1730 },
        //   {-41, 40, 1250 }, { 58,  57, 1110 }
        // };
        // 第2组：E0 几何校准 B=85.8, r=16.36
        // int[][] routeDualArc = {
        //   { 50, 70, 1610 }, { 40, -39, 1180 }, { 71, 49, 1610 },
        //   {-41, 40, 1160 }, { 57,  56, 1110 }
        // };
        // 第3组：E0 几何校准 + 阶跃响应补偿（默认启用，段间停顿 3000 ms）
        int[][] routeDualArc = {
          { 50, 70, 1660 }, { 40, -39, 1240 }, { 71, 49, 1690 },
          {-41, 40, 1220 }, { 57,  56, 1170 }
        };
        runRouteSequence(robot, now, routeDualArc, 3000, 2000);
        break;
      }
    }
  }

  /** @brief 按给定左右PWM跑durationMs，再停车记录settleMs（默认2000 ms）。 */
  int runTimedPwm(Robot_c robot, long nowMs, float leftPwm, float rightPwm, long durationMs) {
    return runTimedPwm(robot, nowMs, leftPwm, rightPwm, durationMs, 2000);
  }

  int runTimedPwm(Robot_c robot, long nowMs, float leftPwm, float rightPwm, long durationMs, long settleMs) {
    if (phase == PHASE_WAITING) {
      motionStartMs = nowMs;
      phase = PHASE_RUNNING;
      println("RUNNING," + nowMs);
    }
    if (phase == PHASE_RUNNING) {
      if (nowMs - motionStartMs >= durationMs) {
        phase = PHASE_SETTLING;
        settlingStartMs = nowMs;
        println("SETTLING," + nowMs);
      } else {
        robot.setMotorPWM(leftPwm, rightPwm);
      }
    }
    if (phase == PHASE_SETTLING) {
      robot.setMotorPWM(0, 0);
      if (nowMs - settlingStartMs >= settleMs) {
        phase = PHASE_DONE;
        println("DONE," + nowMs);
      }
    }
    return phase;
  }

  /** @brief 顺序执行多段路径，段间停顿 pauseMs，末段停顿 finalSettleMs。 */
  void runRouteSequence(Robot_c robot, long nowMs, int[][] segments, long pauseMs, long finalSettleMs) {
    if (routeSegmentIndex >= segments.length) {
      phase = PHASE_DONE;
      robot.setMotorPWM(0, 0);
      return;
    }
    int[] seg = segments[routeSegmentIndex];
    boolean isLast = (routeSegmentIndex + 1 >= segments.length);
    long settleMs = isLast ? finalSettleMs : pauseMs;
    if (runTimedPwm(robot, nowMs, seg[0], seg[1], seg[2], settleMs) == PHASE_DONE) {
      println("SEG_SETTLED,S" + (routeSegmentIndex + 1) + ",t=" + nowMs
        + ",x=" + nf(robot.odometry.pose.x, 0, 2)
        + ",y=" + nf(robot.odometry.pose.y, 0, 2)
        + ",theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 2));
      if (!isLast) {
        routeSegmentIndex++;
        phase = PHASE_WAITING;
      }
    }
  }

  /**
   * @brief Exports 50 ms simulated telemetry in the exact 14-column CSV format used by StampC3.
   * @note Writes DigitalTwin/sim_telemetry.csv and closes automatically when DONE.
   */
  void publishTelemetry(Robot_c robot) {
    if (signal == 0 || telemetryClosed) {
      return;
    }
    if (telemetryWriter == null) {
      telemetryWriter = createWriter("sim_telemetry.csv");
    }
    float[] dn = robot.sensorReadings();
    String line = String.format(
      java.util.Locale.US,
      "%d,%.2f,%.2f,%.5f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
      robot.getMillis(),
      robot.odometry.pose.x,
      robot.odometry.pose.y,
      robot.odometry.pose.theta,
      round(robot.motors.left.pwm),
      round(robot.motors.right.pwm),
      round(robot.odometry.encoders.left),
      round(robot.odometry.encoders.right),
      round(dn[0]),
      round(dn[1]),
      round(dn[2]),
      round(dn[3]),
      round(dn[4]),
      signal
    );
    telemetryWriter.println(line);
    telemetryWriter.flush();
    if (phase == PHASE_DONE) {
      telemetryWriter.close();
      telemetryWriter = null;
      telemetryClosed = true;
      println("SIM_CSV_SAVED,DigitalTwin/sim_telemetry.csv");
    }
  }
}
