# 指标表

每个 CSV 对应一次完整的阶段测试。第一列为工况，列名中的 mm 为毫米、A 为安培、V 为伏特、s 为秒。NaN 表示指标不适用或窗口内未实现持续恢复，具体定义见各阶段文档。

| 文件 | 内容 | 统计说明 |
|---|---|---|
| [V11.csv](V11.csv) | 直流电机基线 | [开环、三闭环与轨迹](../stages/V11/README.md) |
| [V12.csv](V12.csv) | 前馈对比 | [运动段误差](../stages/V12/README.md) |
| [V13.csv](V13.csv) | RLS 更新 | [辨识收敛与末段误差](../stages/V13/README.md) |
| [V14.csv](V14.csv) | 直流伺服 DOB | [加载区间和恢复判据](../stages/V14/README.md) |
| [V30.csv](V30.csv) | PMSM 与 FOC | [位置、电流、转速与限压](../stages/V30/README.md) |

[返回实验图集](../docs/experiments.md)
