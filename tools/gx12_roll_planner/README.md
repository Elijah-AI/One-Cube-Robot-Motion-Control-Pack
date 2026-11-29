# GX12-02 双臂持卷离线规划

本工具从 GX12-02 标定 URDF 生成 18 轴的关节轨迹，供仿真和运控开发使用。程序只读模型、写本地文件，使用 MuJoCo 正运动学与带关节界限的最小二乘逆运动学。计算和复核无需 ROS 节点。

**当前工件带卷碰撞检查失败。** 在卷的外径 300 mm、内径约 77 mm、轴向厚度 170 mm、插深 65 mm 和双 TCP 总间距 30 mm 的标称装夹条件下，芯爪在入口处与卷材接触，持卷段左夹具固定座的 CAD 表面点进入卷材约 5 mm。现场带卷测试前须解决实际装夹干涉并重新核验。现有控制器的 MovePose 从当前状态重新规划；此工具没有执行轨迹的接口。导出的 CSV 从地面卷端面处的名义姿态开始，未规划从实机当前姿态到该起点的过渡。

## 屈肘翻卷轨迹

运行 `plan_elbow_led.py`。全部坐标以 `base_link` 为参考，位置单位为米。

| 时间 | 双 TCP 中点及方向 | 运动分工 |
|---|---|---|
| 0–4 s | (0.720, 0, 0.120) 竖直插入至 Z=0.055，局部 +X 向下 | 两只夹具保持同向，总间距 30 mm |
| 4–14 s | 原位上提 300 mm 至 Z=0.355 | 三个腿关节沿五次多项式过渡至持卷支撑姿态 |
| 14–39 s | 中点移至 (1.100, 0, 0.840)，+X 从竖直向下翻至水平向前 | 固定三个腿关节，双肘屈曲承担大部分绕基座 −Y 的角位移 |
| 39–40 s | 保持终点目标 | 两前臂接近水平，双肘接近 90° |

1. 规划双 TCP 的共同旋转和中点，左 TCP 相对右 TCP 始终位于 Y 正向 30 mm。腿部在进入和上提阶段预置三组姿态，翻转时只求解腰和双臂。两个方向均从同一个上提末态开始求解，相邻节点沿用上一节点的关节分支。
2. 每 200 ms 求一次有界逆运动学。在双端位姿和躯干间隙目标之上，将左右 J4 铰轴引向基座 +Y 轴，使屈肘时的旋转沿所需 −Y 方向。双臂 J4 的参考角从 −0.31 rad 过渡至 −1.65 rad。随翻转进度平方增加前臂水平及肘角约 90° 的权重。控制器自碰撞与 SDK 腕耦合约束须独立审核。
3. 对初步关节解插值至 100 ms，再对姿态参考作标准差 0.65 s 的高斯平滑，以平滑后关节姿态作初值重新求解每个时刻的原始双 TCP 约束。最后使用两端速度为零的三次样条导出 4 ms 序列。全程 40 s，共 10,001 帧。验证每帧的关节界限、中点（容差 1 mm）、双 TCP 差向量（0.1 mm）与绝对朝向（0.25°）。
4. 可按 `∑ (−Y · Jω,j) Δqj` 将 J4、腕、肩和腿对 14–39 s 转角的贡献分开统计；各项有正负，可相抵。此计算描述运动分工。真实的 J7 负担还取决于卷重、质心、夹持摩擦和实际驱动力矩。

使用所列默认参数时，离线 J4 转角贡献为左 63.33°、右 57.71°，同侧 J6 与 J7 合计为 9.67°、12.39°。三腿在翻转阶段的样条累计行程低于 0.000004°，全程峰速分别为 2.00、2.63、0.68°/s。翻转末的两肘为 89.81°、87.10°，左右前臂仰角为 −0.00015°、−0.256°。10,001 帧通过原生模式 1 自碰撞、关节边界与 SDK 耦合腕检查。卷与固定座的实物几何干涉仍存在。

本机参考轨迹 SHA-256 为 `ab31d4ea883c3c06828dd822bcef6916e124164f5730d2eef0206f1cf499d114`。参数、模型、数据环境和独立检查摘要见 `baseline_elbow_led.json`。

### 对称参考轨迹

`plan_symmetric.py` 保留初始 X=0.640、终点 (0.800, 0, 0.950) 的算法。它通过将两肘位置引向镜像、使末态前臂水平、肘角接近 90°，求得双臂近似对称的收尾姿态。其末端几何和时段与上述屈肘版本一致，腿关节在翻转过程中参与求解。下表给出两个入口共用的法兰转换。

| 法兰到 TCP | 平移 | 四元数 xyzw |
|---|---|---|
| 左 | (0.1134, 0, 0.094) | (0.5, −0.5, 0.5, 0.5) |
| 右 | (0.1175, 0, 0.111) | (−0.5, −0.5, −0.5, 0.5) |

## 离线复算

准备 Python、NumPy、SciPy、MuJoCo、Pinocchio 和 Coal。已复算环境的具体版本写在 `baseline.json`。Pinocchio 和 Coal 的 Python 导入名分别为 `pinocchio`、`coal`。提供完整的 GX12-02 抱卷模型包，包含 `urdf/onecube_robot_description.urdf` 及它引用的 `meshes/`。仓库或工作区内已有模型时可直接引用。下面在工作区根目录运行，将输入路径换为实际标定包根目录。

```bash
description_dir=/path/to/onecube_robot_description
result_dir=$(mktemp -d /tmp/gx12-roll-XXXXXXXX)
OPENBLAS_NUM_THREADS=1 python3 tools/gx12_roll_planner/plan_elbow_led.py \
  --urdf "$description_dir/urdf/onecube_robot_description.urdf" \
  --description-dir "$description_dir" --output-dir "$result_dir"
sha256sum "$result_dir/trajectory.csv"
```

`--x`、`--end-x`、`--end-z` 可修改初始和终点坐标，单位为米。中点的 Y 为 0；缺省时 `--description-dir` 取 URDF 所在目录的上一级。输出 `trajectory.csv` 的首列为秒，其余列按关节名记录弧度。输出 `motion.json` 包含阶段、几何误差、标定 URDF 摘要及 `kinematic_pass`。`kinematic_pass` 仅对应数值运动学验收。修改参数、末端或模型后，须重新核查生成轨迹的机身自碰撞、速度和 SDK 耦合腕限位，以及实物卷和夹具的几何、载荷与驱动力矩。

对称参考版本 `plan_symmetric.py` 的 SHA-256 为 `c991d03e28cd92eb536e2d4346b071f9d8999d7be7d13ed1fe2a81f840b8fa0a`。相同输入和验证环境下，重新生成的 CSV 已逐字节核对。不同数学库或硬件架构可能产生浮点差异。`baseline.json` 保存的是该参考轨迹在上述模型上的独立检查记录，含通过的自碰撞、URDF 与 SDK 限位检查，以及已检出的夹具干涉；计算新轨迹时不会自动重跑那些独立检查。

## 工作区 .17 上的离线复算

以下命令从 `ylf_wbc2` 加载模型包、ROS 的 Pinocchio 与碰撞库以及该工作区的专用 Python 依赖。若当前 shell 已启动其他工作区，请使用新 shell，确认包查询指向本机标定后的抱卷模型。

```bash
cd /home/it/ylf_wbc2
source /opt/ros/humble/setup.bash
source install/setup.bash
description_dir=$(ros2 pkg prefix --share onecube_robot_description)
result_dir=$(mktemp -d /tmp/gx12-roll-XXXXXXXX)
OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
  PYTHONPATH="$PWD/.offline_runtime/gx12_roll_mujoco_3.9.0:$PYTHONPATH" \
  /usr/bin/python3 tools/gx12_roll_planner/plan_elbow_led.py \
  --urdf "$description_dir/urdf/onecube_robot_description.urdf" \
  --description-dir "$description_dir" --output-dir "$result_dir"
cat "$result_dir/motion.json"
```

控制器离线数值应按该环境的 FK 误差、样本数、关节限位和姿态结果核对。可核查生成结果中的终点及肘角。该命令只生成离线文件。
