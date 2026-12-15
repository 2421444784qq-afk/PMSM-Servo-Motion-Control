# 单轴直流伺服控制 · V1.1

在 MATLAB 中进入项目目录，执行 `out = run_servo`。每次运行产生独立目录，路径保存在 out。用 `open_system(fullfile(out,'ServoAxis_V11.slx'))` 打开模型。重新生成前先保存个人修改并关闭旧模型。只做数值计算可执行 `out = run_servo(false)`。

## 实现与验收

| 阶段 | 文件与检查 |
|---|---|
| V0.1 | run_servo.m 记录 MATLAB 版本、产品与 Simulink 许可证检测结果 |
| V0.2 | servo_config.m 用矩阵指数对电枢和刚性机械轴进行零阶保持离散化。6 V 空载稳态速度应接近 69.7674 rad/s |
| V0.3 | controller.m 的 10 kHz 电流 PI，检查 1 A 给定后 100 ms 的误差 |
| V0.4 | 1 kHz 速度 PI，检查 60 rad/s 稳态跟踪 |
| V1.0 | 500 Hz 位置 P，10 mm 阶跃。电压限制 ±48 V，电流指令限制 ±8 A，两个 PI 采用条件积分 |
| V1.1 | trajectory.m 生成梯形和七段 S 曲线，覆盖正反向、零位移、短行程和无匀速段。参数为 200 mm/s、1000 mm/s²、10000 mm/s³，梯形不限制加加速度 |

电机参数是假设值，丝杠导程 10 mm/rev，直接传动，理想状态反馈。未纳入编码器量化、摩擦死区、轴系柔性或实机时间延迟。控制器用计数器分频，基础周期 100 μs。修改电机与增益请编辑 servo_config.m 后重新生成模型。

## 看结果

- metrics.csv 汇总各工况。refEnd_s 是指令结束时刻，motionRMSE_mm 从零时刻算到参考运动结束，finalError_mm 取 1.2 s 的绝对误差。位置验收要求最后 50 ms 的最大绝对误差小于 0.01 mm。
- tracking.png 比较 100 mm 梯形和 S 曲线。两者指令总时长不同。纯位置反馈在匀速段有约 200/45 = 4.44 mm 的滞后，留作 V1.2 前馈对照。
- 每组 CSV 的 command 按模式分别为 V、A、rad/s 或 mm。profile 文件依次为时间、位置、速度、加速度和加加速度，梯形第 5 列为零占位。load 工况从 0.4 s 起施加 0.08 N·m 负载。
- build_servo.m 将控制器嵌入 Cascade 模块。模型工作区 stim 的三列为时间、指令和负载，loopMode 取 0/1/2/3 分别表示开环、电流、速度和位置。Scope 顺序为电流、角速度、转角、电压、电流参考、速度参考。位置换算为转角乘以 10/(2π)。
- run.log 中 Simulink suite passed 表示 9 组工况的六路信号与 MATLAB 逐点差值均小于 1e-6。SKIPPED 表示仅执行了 MATLAB。
- 可选运行 python verify.py，需 NumPy、SciPy、Matplotlib。此脚本使用独立实现及固定的初始参数，在 reference 下产生对照结果。修改 MATLAB 参数不会同步更新 Python。
