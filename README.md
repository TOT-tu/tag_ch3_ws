# 基于通行空间与运动进展感知的改进 MPPI 局部轨迹优化方法
正式批次按 [V2B 批次手册](docs/V2B_BATCH.md) 分阶段执行。下方历史单局示例不用于批次启动。

CH3-V2A 离线交付。独立 Jazzy 点到点实验。运行使用仓库内的地图与脚本，无需挂载第二章目录。禁止与第二章批次并行运行。真实 AMCL、Nav2 规划与闭环均未实测。

## 设计与证据

[任务定义](src/tag_ch3_benchmark/config/tasks.yaml) 以 Gazebo world 的米、弧度描述出生和终点。via 只用于证明有一条无碰撞路径，不下发。T6 使用 Goal5 近似位姿，不能解释为逐帧复现。独立种子为 730000 + 10 × 任务序号 + 重复序号，只约束 Gazebo，不保证 MPPI 采样确定。

[地图审计](src/tag_ch3_benchmark/maps/audit.json) 对比 649002、649005 的探索结束 SLAM 图和世界碰撞投影。每个场景三个任务统一选用 world 图，坐标变换为恒等。按高度 0.08–0.55 m 的碰撞模型投影，5 mm 子格绘制后聚合为 5 cm 栅格，外部连通区域标未知。该投影是二维近似。SLAM 图仅作对照。

|任务|几何净空下界 m|world 栅格净空下界 m|SLAM 栅格净空下界 m|
|---|---:|---:|---:|
|T1 主走廊|1.6327|1.5824|1.5521|
|T2 侧门进入|0.0627|0.0124|−0.0180|
|T3 侧门驶出|0.0627|0.0124|−0.0180|
|T4 书架通道|0.0618|0.0324|0.0069|
|T5 书架绕障|0.4443|0.4324|0.3106|
|T6 困难目标|0.1566|0.1058|0.0500|

T2/T3 在 y=1.94–2.06 m 沿门框截取横断面，几何宽 0.74 m，world 栅格 0.70 m，SLAM 栅格 0.65 m。沿验证折线每 5 mm 以内取样，扣除车体含 padding 外接半径和半步误差。栅格另扣半格对角线，未知视为障碍。负下界仅表示未能给出该保守证明。正下界不保证实际规划路径及动态定位安全。六组均须实测 ComputePathToPose。

## 离线复核

需要 Python 3、PyYAML、NumPy、SciPy 和 OpenCV。普通复核不依赖历史运行原件。

```bash
cd ~/tag_ch3_ws
mkdir -p .tmp
export TMPDIR="$PWD/.tmp" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
b=src/tag_ch3_benchmark
python3 -B "$b/scripts/plan.py"
PYTHONPATH="$b/scripts" python3 -B -m unittest discover -s "$b/tests" -v
python3 -B "$b/scripts/persistent_lifecycle_gate.py" --self-test
```

只有重新生成地图才需要本机原作者 benchmark 的 simulation/worlds 与历史 TAG_CH2_V649/runs 下两个原件。scripts/maps.py 仅读输入，重建本仓 maps。禁止在运行期间重建。复制和裁剪来源见 [sources.json](docs/sources.json)，第二章参考提交 3541721858ec3634983125e472f97f8a3d65f571。fastdds_udp.xml 复制自同提交 scripts/e2/config。导航与 AMCL 配置源为原作者 bme_ros2_navigation/config，与 Jazzy 容器安装版 SHA 一致。AMCL 运行副本只覆写初始位姿。保留 navigation.yaml 全文，包含原生八个 Critic、12.5 Hz、700×30、vx_min=0、死区、膨胀及容差。

## 后续实机环境中的仿真准入

目前仅完成离线验证。先结束第二章任务并获得对应实测授权。桌面 robot 用户、DISPLAY=:0、XAUTHORITY、原 Jazzy 镜像和 Docker 均须可用。脚本按单容器运行，入口不编译，直接只读挂载 benchmark 包，结果在本仓 runs。首次仅做 T1 无行驶准入，人工核查地图、AMCL、TF、参数、种子、路径及进程清理。随后依次 T2–T6。下列是将来获批后单次调用示例，不含批量授权。

```bash
bash src/tag_ch3_benchmark/scripts/build_source.sh
python3 -B src/tag_ch3_benchmark/scripts/runner.py check --authorized
python3 -B src/tag_ch3_benchmark/scripts/runner.py probe T1 --authorized
# 六次同版规划全部通过并获闭环授权后
python3 -B src/tag_ch3_benchmark/scripts/runner.py drive T1 --repeat 1 --authorized
```

probe 只请求路径。drive 重新校验并只派发一次 NavigateToPose。每种模式有独立编号目录，任一异常保留现场、暂停，不自动重跑。仅 complete 写入代表入口已走完清理流程，导航结果以 result.json 为准。出现容器残留必须人工处置。导航墙钟保护为 600 s。动态参数回读覆盖控制器核心参数、八项权重、容差、速度死区与膨胀配置，完整配置另做文件哈希。待实测核对 ROS 接口兼容性与时钟分辨率。

## 第三章研究边界

commands.jsonl 以发布者 GID 匹配实际节点，未知单列。与 nav_diagnostic 的速度、里程计、动作状态和地图快照按仿真时间对齐，排除恢复行为和正常目标调姿。V2 未记录 700 条候选的权重，发布源无法证明左右权重抵消，仍需专门观测判断。软件死区是本平台冻结约束，未经真机标定不能等同电机静摩擦阈值。

V3 保留安全检查，研究共享 EDT 的轮廓净空与前向推进。只有实际进展不足、有效控制不足且存在安全可行样本时，才结合左右前方净空、路径方向与短时滞回偏好转向。遇净空下降、目标改变、路径重建或正常调姿时释放。无安全方向不施加激励。避免硬锁方向及固定权重比例。只评价前进或转向，原生行为树恢复单独统计。

## V2A 补充审阅

见 [论文交接](docs/CH3_THESIS_HANDOFF.md) 和 [项目台账](docs/PROJECT_LEDGER.md)。Jazzy Python 原始 commands.jsonl 保留无 GID 时的 UNKNOWN，逐条命令发布来源以 command_source.log 的 JSON 行为准。构建使用冻结镜像，单独编译被动观察器。离线验证可执行 bash src/tag_ch3_benchmark/tests/smoke.sh。check 在同桌面与同版本会话有效期 12 小时，失效须重做。规划端点偏移超过 0.15 m 且不超过 0.50 m 会标记，导航成功仍按原生终态判断。
