# motor练习总结

整理日期：2026-11-17。本文件记录本轮左右轮分开测试的死区、稳定轮速、线性与非线性拟合及 PWM 50、110、170 验证结果。课程来源：[Motors](https://semtm0043-42.github.io/motors.html)。

## 编译与操作

在项目根目录运行：

```bash
# 编译
pio run -e esp32-c3-devkitm-1

# 编译并烧录
pio run -e esp32-c3-devkitm-1 -t upload

# 查看串口设备
pio device list

# 打开串口并保存日志
pio device monitor -b 115200 --filter log2file
```

架空双轮，固定机身，打开电机电池电源。短按并松开启动按钮，等待整轮结束、车轮停止后，用 `Ctrl+C` 退出监视器并保存日志。`Ctrl+C` 只关闭监视器，不向电机发送停车指令。

左右轮分开测量，一次只驱动一只轮子，另一轮 PWM 为 0。在 `Controller.h` 中选择轮子：

```cpp
static const bool DB_TEST_RIGHT_WHEEL = false;   // 死区：false 左轮，true 右轮
static const bool SAT_TEST_RIGHT_WHEEL = false;  // 稳态：false 左轮，true 右轮
```

在 `Controller.cpp` 的 `update()` 中启用一个测试入口：

```cpp
if (signal == 1) {
  testSaturation(robot);
  // testDeadband(robot);
  // motorStartStopTest(robot, now);
}
```

切换测试或参数后重新编译、烧录。左右轮分别保存日志。

### 日志格式

死区和稳态测试统一输出 6 列，不自动打印表头：

```text
wheel,pwm,trial,phase,phase_ms,speed_mm_s
```

| 字段 | 含义 |
| --- | --- |
| `wheel` | `L` 左轮，`R` 右轮 |
| `pwm` | 所测轮子的请求 PWM |
| `trial` | 当前 PWM 的重复试验编号 |
| `phase` | 死区为 `RUN`；稳态测试为 `SETTLE`、`MEASURE` |
| `phase_ms` | 当前阶段开始后经过的时间，单位 ms |
| `speed_mm_s` | 所测轮子的最新测速窗口平均速度，单位 mm/s |

例如 `R,100,2,MEASURE,510,343.200` 表示右轮 PWM 100 的第 2 次试验，测量阶段经过 510 ms，最新窗口轮速为 343.200 mm/s。

## 练习进度

| 项目 | 内容 | 本轮记录 |
| --- | --- | --- |
| 1 | A Simple Movement Routine | 定时驱动、停车与非阻塞控制方法 |
| 2 | Measuring Wheel Speed: Encoders | 左右轮编码器换算 mm/s |
| 3 | Deadband | 左右轮 25～30，每档 3 次 |
| 4 | Saturation | 左右轮 40～180，每档 3 次；未出现饱和平台 |
| 5 | Gain | 左右轮分别拟合直线，完成 50、110、170 验证 |
| 6 | Non-linearity | 完成左右轮直线、二次、幂律比较及三档验证 |
| 7 | Slew-rate and lag | 待开展 |

## 1. A Simple Movement Routine

控制链路为：

```text
loop()
  → controller.update(robot, server)
  → testDeadband() 或 testSaturation()
  → robot.setMotorPWM(left, right)
```

`TaskTimer_c` 负责非阻塞计时：到期后切换阶段，每次结束明确发送 `robot.setMotorPWM(0, 0)`。`setSignal(0)` 复位测试状态，下一次按键可重新开始。

## 2. Measuring Wheel Speed: Encoders

先计算编码器计数增量，再除以实际时间间隔：

\[
v=\frac{\Delta N}{N_{\mathrm{rev}}}\,2\pi r\,\frac{1000}{\Delta t_{\mathrm{ms}}}.
\]

| 参数 | 本轮值 |
| --- | ---: |
| 轮半径 \(r\) | 16 mm |
| 每圈编码器计数 \(N_{\mathrm{rev}}\) | 358.3 counts/rev |
| 控制更新间隔 | 约 10 ms |
| 测速窗口 | 至少 100 ms，使用实际时间差 |

`measureWheelSpeed()` 在成功读取编码器后调用，首次读取建立计数与时间基线。左右轮分别计算，串口只输出当前所测轮子的速度。

## 3. Deadband: find where motion begins

### 配置与数据

本轮左右轮均扫描 PWM **25～30、步长 1、每档 3 次**。每次停车 2 s，再运行 3 s；每次记录 29 个 `RUN` 样本。

| 轮子 | 原始日志 |
| --- | --- |
| 左轮 | [device-monitor-261117-145450.log](logs/device-monitor-261117-145450.log) |
| 右轮 | [device-monitor-261117-135711.log](logs/device-monitor-261117-135711.log) |

### 结果

统计运行末 1 秒内的完整测速窗口；9 个窗口中至少 8 个为正速度，计为一次持续运动。

| PWM | 左轮持续运动次数 | 右轮持续运动次数 |
| --- | ---: | ---: |
| 25 | 3/3 | 3/3 |
| 26 | 3/3 | 3/3 |
| 27 | 2/3 | 3/3 |
| 28 | 0/3 | 3/3 |
| 29 | 0/3 | 3/3 |
| 30 | 2/3 | 3/3 |

![左右轮死区测试](docs/images/motor-deadband-refit-2026-11-17.png)

右轮在全部已测档位持续转动，最低已测档位为 25。左轮的启动结果不单调：27 第 3 次、28 和 29 的全部重复、30 第 1 次，共 8 次运行全程记录为零；用户确认这段没有断电、手动干预或轮子碰支架。本轮未得到单一启动阈值。

## 4. Saturation: find where power does not increase speed

### 配置与数据

左右轮均完成 PWM **40～180、步长 20、每档 3 次**。每次流程为：

```text
停车 3 s → SETTLE 0.5 s → MEASURE 1.5 s → 停车
```

| 轮子 | 原始日志 | MEASURE 样本数 |
| --- | --- | ---: |
| 左轮 | [device-monitor-261117-150056.log](logs/device-monitor-261117-150056.log) | 336 |
| 右轮 | [device-monitor-261117-145718.log](logs/device-monitor-261117-145718.log) | 336 |

右轮 180 的三次复测已合入 `device-monitor-261117-145718.log`，对应第 399～453 行。

### 稳定轮速

只取 `MEASURE`，先求每次试验均速，再求每档 PWM 均速。SD 为三次试验均值的样本标准差，速度单位均为 mm/s。

| PWM | 左轮均速 | 左轮 SD | 右轮均速 | 右轮 SD |
| --- | ---: | ---: | ---: | ---: |
| 40 | 118.627 | 0.759 | 128.440 | 0.116 |
| 60 | 192.726 | 0.117 | 207.144 | 0.116 |
| 80 | 267.227 | 0.116 | 285.317 | 0.116 |
| 100 | 342.328 | 0.306 | 363.956 | 0.116 |
| 120 | 416.894 | 0.117 | 442.596 | 0.347 |
| 140 | 492.796 | 0.306 | 521.035 | 0.416 |
| 160 | 566.429 | 0.504 | 600.617 | 0.400 |
| 180 | 638.725 | 0.233 | 676.431 | 0.742 |

两轮速度均随 PWM 持续增加，40～180 范围内没有出现饱和平台。

### CSV 文件

| 文件 | 内容 |
| --- | --- |
| [left_wheel_samples.csv](output/motor_csv_2026-11-17/left_wheel_samples.csv) | 左轮 977 条样本，含死区和稳态阶段 |
| [right_wheel_samples.csv](output/motor_csv_2026-11-17/right_wheel_samples.csv) | 右轮 975 条样本，含死区和稳态阶段 |
| [settled_trial_means.csv](output/motor_csv_2026-11-17/settled_trial_means.csv) | 左右轮共 48 个稳态试次均值，单位 mm/s |
| [motor_gain_colab.csv](output/motor_csv_2026-11-17/motor_gain_colab.csv) | 同一组试次均值，速度换算为 counts/s，适配课程 Colab |

样本 CSV 在六列测量数据后增加 `source_file`、`source_line`、`use_for_steady_fit`；最后一列为 1 的行用于稳态试次汇总。

## 5. Gain: measure the response slope

### 直线拟合

[analyse.py](output/motor_fit_2026-11-17/analyse.py) 直接读取左右轮样本 CSV，筛选 `MEASURE`，按试次、再按 PWM 求均值，分别做最小二乘直线拟合。两轮各使用 8 个 PWM 档位、24 次试验。

设 \(u\) 为 PWM，\(v\) 为轮速（mm/s）：

\[
\boxed{\hat v_L=3.726477u-30.443463}
\]

\[
\boxed{\hat v_R=3.922082u-28.236963}
\]

| 轮子 | R² | 拟合 RMSE（mm/s） | 拟合 MAE（mm/s） |
| --- | ---: | ---: | ---: |
| 左轮 | 0.99997547 | 0.845748 | 0.616008 |
| 右轮 | 0.99998603 | 0.671672 | 0.435206 |

![左右轮 PWM—速度直线拟合](docs/images/motor-speed-refit-2026-11-17.png)

散点表示各档均速，直线表示拟合关系。[拟合结果](output/motor_fit_2026-11-17/report.md)；[参数与各档均速](output/motor_fit_2026-11-17/results.json)。

### PWM 50、110、170 验证

这三个档位未参与上述拟合。左右轮分开测试，每个条件重复 3 次，每次有 14 条 `MEASURE`，共 18 次试验、252 个测量样本。保持已拟合的系数不变，比较实测均速与预测值。

\[
e=v_{\mathrm{measured}}-\hat v,\qquad
e_{\%}=\frac{e}{\hat v}\times100\%.
\]

| 轮子 | PWM | 实测均速（mm/s） | 预测（mm/s） | 误差（mm/s） | 相对误差 | 日志 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 左轮 | 50 | 155.580 | 155.880 | -0.301 | -0.193% | [154254](logs/device-monitor-261117-154254.log) |
| 右轮 | 50 | 166.959 | 167.867 | -0.909 | -0.541% | [153945](logs/device-monitor-261117-153945.log) |
| 左轮 | 110 | 380.158 | 379.469 | +0.689 | +0.182% | [154406](logs/device-monitor-261117-154406.log) |
| 右轮 | 110 | 403.105 | 403.192 | -0.087 | -0.022% | [154510](logs/device-monitor-261117-154510.log) |
| 左轮 | 170 | 601.953 | 603.058 | -1.105 | -0.183% | [154908](logs/device-monitor-261117-154908.log) |
| 右轮 | 170 | 638.458 | 638.517 | -0.059 | -0.009% | [154808](logs/device-monitor-261117-154808.log) |

本轮六个验证条件的均速相对误差绝对值均小于 **0.55%**，最大为右轮 PWM 50 的 **0.541%**。

## 6. Non-linearity

目标是比较直线、二次曲线和幂律曲线对 PWM—稳定轮速关系的描述与预测。

用本轮左右轮 CSV 中 PWM 40～180 的 8 档均速拟合，另外使用 PWM 50、110、170 验证。计算与图表由 [analyse.py](output/motor_fit_2026-11-17/analyse.py) 生成；[完整参数、误差与结论](output/motor_fit_2026-11-17/report.md)。

参考 [实验 6 Colab](https://colab.research.google.com/github/semtm0043-42/semtm0043-42.github.io/blob/main/notebooks/motor-exercise-06-model-comparison.ipynb)，各轮固定 \(x=(u-40)/140\)、\(y=(v-v_{40})/(v_{180}-v_{40})\)，速度边界取训练集端点均速。二次曲线用最小二乘拟合；幂律 \(y=x^\gamma\) 从 0.5～2.0 的 301 个候选指数中选择训练 MAE 最小者。验证数据不参与拟合。保留原拟合直线，并单列 Colab 固定的 \(y=x\) 端点连线作参考。

| 轮子 | 归一化二次曲线 | 幂律 |
| --- | --- | --- |
| 左轮 | \(y=-0.00126771+1.01181880x-0.00872727x^2\) | \(y=x^{0.995}\) |
| 右轮 | \(y=-0.00038048+1.00730366x-0.00529582x^2\) | \(y=x^{0.995}\) |

![左右轮响应曲线与训练残差](docs/images/motor-nonlinearity-2026-11-17.png)

上排散点是训练集各档均速，曲线接近重合；下排显示实测减预测的残差，单位 mm/s。

| 轮子 | 模型 | 训练 MAE（mm/s） | 验证 MAE（mm/s） | 验证 RMSE（mm/s） |
| --- | --- | ---: | ---: | ---: |
| 左轮 | 拟合直线 | 0.616008 | 0.698161 | 0.771523 |
| 左轮 | 二次曲线 | 0.660767 | 0.335549 | 0.453514 |
| 左轮 | 幂律 | 0.743031 | 0.489193 | 0.532625 |
| 右轮 | 拟合直线 | 0.435206 | 0.351394 | 0.528057 |
| 右轮 | 二次曲线 | 0.426770 | 0.415836 | 0.467662 |
| 右轮 | 幂律 | 0.514833 | 0.802008 | 0.884859 |

![左右轮三档验证残差](docs/images/motor-model-validation-2026-11-17.png)

**结论：左轮二次曲线有小幅预测改善，验证 MAE 减少约 0.363 mm/s；右轮二次曲线降低 RMSE，但 MAE 增加约 0.064 mm/s。幂律指数均接近 1，且右轮验证误差增加。左右轮没有一致的非线性预测改善，当前继续使用各轮的拟合直线。**

## 7. Slew-rate and lag

待开展。记录 PWM 阶跃后的速度随时间变化，测量启动过程、速度变化率与响应延迟。
