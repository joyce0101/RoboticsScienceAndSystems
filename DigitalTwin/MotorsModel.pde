/**
 * @brief Paired motor-response model for the simulated robot.
 * @note Uses per-wheel forward and reverse counts/s vs PWM linear fits
 * from data/forward_steady/fit.json and data/reverse_steady/fit.json.
 */
class MotorsModel_c {
  // Deliberately simple starting assumption kept for baseline reference.
  final float maximumWheelSpeedMmPerMs = 0.25;
  MotorModel_c left = new MotorModel_c();
  MotorModel_c right = new MotorModel_c();

  /** @brief Stores requested left and right PWM values after limiting them. */
  void setPWM(float leftPwm, float rightPwm) {
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  /** @brief Resets dynamic motor speeds to rest. */
  void reset() {
    left.reset();
    right.reset();
  }

  /** @brief Advances both wheel-speed estimates over step dtMs using odometry mmPerEncoderCount. */
  void update(float mmPerEncoderCount, int dtMs) {
    left.update(mmPerEncoderCount, maximumWheelSpeedMmPerMs, dtMs);
    right.update(mmPerEncoderCount, maximumWheelSpeedMmPerMs, dtMs);
  }
}

/** @brief Response model for one motor (steady-state counts/s = k*(|PWM|-p0) + optional 1st-order step dynamics). */
class MotorModel_c {
  float pwm = 0;
  float speedMmPerMs = 0;
  // 公用小车稳态拟合参数（counts/s），在 DigitalTwin.pde 的 setup() 中分别设置
  float fwdCountsPerPwm = 0;
  float fwdDeadZonePwm = 0;
  float revCountsPerPwm = 0;
  float revDeadZonePwm = 0;

  // 第3代启停一阶动态参数（来自 output/step_response_shared/results.json）：
  // 启动时间常数 tau_up = tau_up_joint（左 97.35 ms, 右 88.65 ms），
  // 等效减速时间常数 tau_coast = tau_up - net_lag（左 30.81 ms, 右 29.16 ms），
  // 保证单段启停净动态时间损失严格等于实测 net_lag（左 66.54 ms, 右 59.49 ms），且避免把低速直行起步死区差直接外推到差速圆弧。
  // 设为 false 即可退回纯稳态瞬时仿真基线（第1/2代）。
  boolean enableStepDynamics = false;
  float startupTauMs = 0;
  float coastTauMs = 0;
  float currentSpeedMmPerMs = 0;

  /** @brief Resets instantaneous wheel speed to zero. */
  void reset() {
    pwm = 0;
    speedMmPerMs = 0;
    currentSpeedMmPerMs = 0;
  }

  /** @brief Limits and stores a requested PWM value in [-200, +200]. */
  void setPWM(float value) { pwm = constrain(value, -200, 200); }

  float targetSteadySpeedMmPerMs(float mmPerEncoderCount) {
    if (pwm > 0) {
      float countsPerSec = max(0.0, fwdCountsPerPwm * (pwm - fwdDeadZonePwm));
      return countsPerSec * mmPerEncoderCount / 1000.0;
    }
    if (pwm < 0) {
      float countsPerSec = max(0.0, revCountsPerPwm * (-pwm - revDeadZonePwm));
      return -countsPerSec * mmPerEncoderCount / 1000.0;
    }
    return 0;
  }

  /** @brief Advances motor state by dtMs and outputs step-averaged wheel speed in mm/ms. */
  void update(float mmPerEncoderCount, float maximumSpeed, int dtMs) {
    // 原来的线性映射，做基线对比时改回这一行
    // speedMmPerMs = map(pwm, -200, 200, -maximumSpeed, maximumSpeed);
    float steadyTarget = targetSteadySpeedMmPerMs(mmPerEncoderCount);
    if (!enableStepDynamics || dtMs <= 0) {
      currentSpeedMmPerMs = steadyTarget;
      speedMmPerMs = steadyTarget;
      return;
    }

    // 用 1 ms 子步积分精确累进一阶加减速，返回 dtMs 内的等效平均速度
    float distSum = 0;
    for (int k = 0; k < dtMs; k++) {
      if (pwm == 0) {
        if (coastTauMs > 0) {
          currentSpeedMmPerMs *= exp(-1.0 / coastTauMs);
        } else {
          currentSpeedMmPerMs = 0;
        }
        if (abs(currentSpeedMmPerMs) < 1e-6) {
          currentSpeedMmPerMs = 0;
        }
      } else {
        if (startupTauMs > 0) {
          currentSpeedMmPerMs += (steadyTarget - currentSpeedMmPerMs) * (1.0 - exp(-1.0 / startupTauMs));
        } else {
          currentSpeedMmPerMs = steadyTarget;
        }
      }
      distSum += currentSpeedMmPerMs;
    }
    speedMmPerMs = distSum / dtMs;
  }
}
