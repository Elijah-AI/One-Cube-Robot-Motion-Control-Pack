# GX12-02 对称持卷离线规划

本工具从 GX12-02 标定 URDF 生成 18 轴的关节轨迹，供仿真和运控开发使用。程序只读模型、写本地文件，使用 MuJoCo 正运动学与带关节界限的最小二乘逆运动学。计算和复核无需 ROS 节点。

**当前工件带卷碰撞检查失败。** 在卷的外径 300 mm、内径约 77 mm、轴向厚度 170 mm、插深 65 mm 和双 TCP 总间距 30 mm 的标称装夹条件下，芯爪在入口处与卷材接触，持卷段左夹具固定座的 CAD 表面点进入卷材约 5 mm。现场带卷测试前须解决实际装夹干涉并重新核验。现有控制器的 MovePose 从当前状态重新规划；此工具没有执行轨迹的接口。导出的 CSV 从地面卷端面处的名义姿态开始，未规划从实机当前姿态到该起点的过渡。

## 计算方法

1. 规划双 TCP 中点和共同朝向。前 4 s 的中点在 `base_link` 下由 (0.640, 0, 0.120) m 竖直插入至 Z=0.055 m，接下来 10 s 竖直提升 300 mm。14–39 s 的中点移动至 (0.800, 0, 0.950) m，TCP 局部 +X 由向下转至水平向前。最后保持 1 s。各运动段采用五次时间函数，左右手的目标位置差始终为 (0, 0.030, 0) m。
2. 三个名义关节姿态提供初值和冗余姿态参考。翻转段先联合求解中点、两 TCP 朝向和位置差，再通过肘、腕几何引导持卷姿态：压低前臂方向向量的竖直分量，让上臂与前臂的单位向量点积接近零，让双肘位置近似关于基座 XZ 平面镜像。姿态权重按翻转进度的平方增加。随后借助新姿态再次求解 TCP 目标。
3. 求解器同时考虑 URDF 关节边界、躯干相对两臂 Link2–5 的模型间隙和空载质心前移。每 100 ms 求一个节点，共 401 个；三次样条重采样至 4 ms，生成 10,001 个样本并复核每点的正运动学和关节限位。超过中点 1 mm、双 TCP 差向量 0.1 mm 或朝向 0.25° 的数值容差会返回非零状态。固定 TCP 变换按抱卷工具配置，平移单位为米，四元数顺序为 xyzw。

| 法兰到 TCP | 平移 | 四元数 xyzw |
|---|---|---|
| 左 | (0.1134, 0, 0.094) | (0.5, −0.5, 0.5, 0.5) |
| 右 | (0.1175, 0, 0.111) | (−0.5, −0.5, −0.5, 0.5) |

## 离线复算

准备 Python、NumPy、SciPy、MuJoCo、Pinocchio 和 Coal。已复算环境的具体版本写在 `baseline.json`。Pinocchio 和 Coal 的 Python 导入名分别为 `pinocchio`、`coal`。提供完整的 GX12-02 抱卷模型包，包含 `urdf/onecube_robot_description.urdf` 及它引用的 `meshes/`。仓库或工作区内已有模型时可直接引用。下面在工作区根目录运行，将输入路径换为实际标定包根目录。

```bash
description_dir=/path/to/onecube_robot_description
result_dir=$(mktemp -d /tmp/gx12-roll-XXXXXXXX)
OPENBLAS_NUM_THREADS=1 python3 tools/gx12_roll_planner/plan_symmetric.py \
  --urdf "$description_dir/urdf/onecube_robot_description.urdf" \
  --description-dir "$description_dir" --output-dir "$result_dir"
sha256sum "$result_dir/trajectory.csv"
```

`--x`、`--end-x`、`--end-z` 可修改初始和终点坐标，单位为米。中点的 Y 为 0；缺省时 `--description-dir` 取 URDF 所在目录的上一级。输出 `trajectory.csv` 的首列为秒，其余列按关节名记录弧度。输出 `motion.json` 包含阶段、几何误差、标定 URDF 摘要及 `kinematic_pass`。`kinematic_pass` 仅对应数值运动学验收。修改参数、末端或模型后，须重新核查生成轨迹的机身自碰撞、速度和 SDK 耦合腕限位，以及实物卷和夹具的几何、载荷与驱动力矩。

默认参考轨迹的 SHA-256 为 `c991d03e28cd92eb536e2d4346b071f9d8999d7be7d13ed1fe2a81f840b8fa0a`。相同输入和验证环境下，重新生成的 CSV 已逐字节核对。不同数学库或硬件架构可能产生浮点差异。`baseline.json` 保存的是该参考轨迹在上述模型上的独立检查记录，含通过的自碰撞、URDF 与 SDK 限位检查，以及已检出的夹具干涉；计算新轨迹时不会自动重跑那些独立检查。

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
  /usr/bin/python3 tools/gx12_roll_planner/plan_symmetric.py \
  --urdf "$description_dir/urdf/onecube_robot_description.urdf" \
  --description-dir "$description_dir" --output-dir "$result_dir"
cat "$result_dir/motion.json"
```

控制器离线数值应按该环境的 FK 误差、样本数、关节限位和姿态结果核对。默认位姿可与基准终点及肘角交叉复核。该命令只生成离线文件。
