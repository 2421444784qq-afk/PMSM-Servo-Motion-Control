# V3.0 | 表贴式永磁同步电机与磁场定向控制

MATLAB R2024b + Simulink。进入 V30 文件夹后运行 show_v30 打开已验收模型、图和统计表。源码包先执行 out = run_v30 再执行 show_v30。每次重跑前保存并关闭同名模型。结果目录包含可独立运行的 ServoAxis_V30.slx、11 份原始 CSV、metrics.csv、trace.mat、comparison.png 与日志。未改动 V1.4，未实施 V2.0 或 V2.1。

## 信号路径与整定

- plant30.m 按三相桥平均占空比重建相对浮动中性点的相电压，采用静止 αβ 坐标系电机方程和四阶 Runge-Kutta 积分。状态为 iα、iβ、机械角速度和连续机械角。d 轴与 q 轴电感相同。电磁转矩为 1.5 × 极对数 × 磁链 × iq。
- sense30.m 重建平衡三相电流，经 Clarke 和 Park 变换得到 id、iq。电角度为机械角乘极对数。编码器实验把机械角量化为每圈 2²⁰ 个计数，以相邻计数差计算转速，假设多圈计数已展开。其他工况使用理想角度与速度。
- outer30.m 位置 P 每 2 ms 更新，速度 PI 和轨迹前馈每 1 ms 更新，电流环每 100 μs 更新。表贴式电机采用 id*=0，iq* 由速度反馈、加速度及摩擦前馈、可选 DOB 组成。V1.3 的 RLS 与 V1.4 的 DOB 改用 iq 及新转矩常数。
- foc30.m 的 d/q 两轴 PI 采用 Kp=Lωc，Ki=Rωc，ωc=3000 rad/s。解耦项分别为 −ωeLiq 和 ωe(Lid+ψf)。电压矢量圆限幅为 Vdc/√3，并使用反计算抗积分饱和。速度 PI 的 Kp=(2ζωnJ−B)/Kt，Ki=Jωn²/Kt，其中 ζ=1、ωn=210 rad/s。位置增益为 45/s。
- pwm30.m 使用半个采样周期的电角度预测、逆 Park 与居中零序注入法计算 SVPWM 占空比。平均逆变器不模拟开关纹波、死区和功率器件损耗，未实现弱磁控制。
- config30.m 使用假设参数，48 V 母线、4 极对、相电阻 0.65 Ω、相电感 1.5 mH、磁链 0.020 Wb、Kt=0.12 N·m/A、J=0.0002 kg·m²、B=0.0004 N·m·s/rad、丝杠导程 10 mm/rev。±8 A 是 iq 指令限幅，实际峰值见 peakI_A。无实机验证。

## 模型工作区

默认工况为 100 mm S 曲线。options30 向量依次表示控制模式（1 电流、2 速度、3 位置）、DOB 开关、RLS 开关、编码器每圈计数（0 为理想反馈）、解耦开关。motionRef 的列为时间、模式对应指令（A、rad/s 或 mm）、位置模式的规划速度与加速度。mechanics 的列为时间、外部负载转矩、惯量倍率、摩擦倍率和锁轴标志。params30 参数顺序见 config30.m。只改变实际电机的惯量或摩擦时使用 mechanics。

## 试验与指标

- forward / reverse 为正反 100 mm S 形，trap 为梯形，noDecouple 关闭电压解耦，encoder20 开启量化和差分测速。RMSE_mm 和 peak_mm 在 S 形的前 0.8 s 或梯形的前 0.7 s 计算。end50ms_mm 是最后 50 ms 最大绝对位置误差。
- lockedIq 锁轴给定 +3 A 到 −3 A；speedRev 给定 +60 到 −60 rad/s。satRecovery 在模拟的 6 V 低母线电压下从不可达的 +7 A 转到可达的 −3 A，验证电压饱和退出。plateau1 和 plateau2 分别统计 0.55 至 0.60 s 及最后 50 ms 的实际电流或转速。非位置模式不报告位置误差。
- loadOff 与 loadOn 在 0.4 至 0.7 s 加载 0.08 N·m，比较 DOB。mismatch 在 0.4 s 将惯量与摩擦分别增加 30% 和 50%，同时启用 RLS 与 DOB，验证短时联调，不用该工况判断参数是否收敛。上述三组统计 0.4 至 0.8 s，包含卸载阶段。
- peakId_A、peakI_A、peakV_V、satTicks 分别为全程直轴电流绝对峰值、电流矢量模峰值、电压矢量模峰值、限压采样点数。各工况 CSV 记录实际转速、三相电流、dq 电流电压、占空比、参数估计、误差和转矩等。trace.mat 的 logs 各矩阵与 CSV 顺序相同，省略时间列。
