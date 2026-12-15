# 复现方法与验收

测试环境为 Windows 11、MATLAB R2024b 和 Simulink。测试机器安装了 Motor Control Blockset 与 Simscape Electrical，电机方程、坐标变换与 SVPWM 由仓库中的 MATLAB 函数实现。没有在其他 MATLAB 版本或精简安装中验证。

在仓库根目录打开 MATLAB，在当前会话中关闭同名模型，运行 `run_all`。也可以按下表进入一个阶段，只执行相应的运行入口。各阶段写入独立的临时命名子目录，输出目录完整路径见命令窗口。

| 阶段 | 运行 | 查看 | 成功标志 |
|---|---|---|---|
| V30 | `run_v30` | `show_v30` | V3.0 PASS |
| V11 | `run_servo` | `show_servo` | Simulink suite passed |
| V12 | `run_v12` | `show_v12` | V1.2 PASS |
| V13 | `run_v13` | `show_v13` | V1.3 PASS |
| V14 | `run_v14` | `show_v14` | V1.4 PASS |

每个阶段重新生成模型，执行场景仿真并检查指标。可用下列命令查看刚跑出的 V30 数据，比较加载前后两组的峰值和均方根误差。

```matlab
cd(fullfile('stages','V30'))
out = run_v30();
data = readtable(fullfile(out,'metrics.csv'),'ReadRowNames',true);
disp(data({'loadOff','loadOn'},{'peak_mm','RMSE_mm','peakI_A'}))
```

## 复核口径

以 [results](../results) 中的历史结果为参照，按列名、工况顺序和数值逐一核对。两组表的 NaN 位置必须一致。定量比较容差为绝对误差 1e-10 或相对误差 1e-7。V11 和 V12 还会在 MATLAB 数值循环和 Simulink 间逐点比对，两条路径共享控制器代码。

日志可能含本机路径和 MATLAB 安装信息，仅留在本地。分享实验结果时优先选用汇总表及图片。

在 MATLAB 完成全部五个阶段后，可回到仓库根目录运行以下命令。该检查器仅使用 Python 标准库，按运行日志的修改时间选择每个阶段最近的一次试验。如果试验中断或缺少验收标志，检查将报错。

```bash
python check_results.py
```

[检查器源码](../check_results.py) · [查看参考数据](../results/README.md)
