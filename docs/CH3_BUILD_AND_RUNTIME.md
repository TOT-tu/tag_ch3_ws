# 第三章构建与运行

## V2B 前验收矩阵

|入口|输入与必须观察的结果|初始状态|
|---|---|---|
|Session.start → Persistent → validate_summary|五节点同轮 ACTIVE，定位节点缺失或非 ACTIVE 拒绝|NOT_RUN|
|Client.ready/action → TF 记录|同戳两段与合成位姿，目标和终态绑定，断流禁止通过|NOT_RUN|
|jobs → Session.start|两场景恒等对齐，拒绝错误变换，固定图可回读|NOT_RUN|
|runner.check / probe / drive|图形预检、六条路径、十八次行驶及实际清理|NOT_RUN，另行授权|

## 隔离构建
仓库根目录执行。Jazzy 镜像固定，禁止拉取替代版。当前仅需 command_source。Nav2 1.3.13 / xtensor 是后续 MPPI 插件构建要求，先在独立断网编译容器验证版本和头文件，缺失即停，不安装或覆盖镜像。以下后半段为 V3 包建立后的模板，本轮未运行。

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
bash src/tag_ch3_benchmark/scripts/build_source.sh
# V3 only
image=sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59
mkdir -p .tmp/v3
docker run --rm --network none --pull=never --read-only --tmpfs /tmp \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL -e MAKEFLAGS \
  -v "$PWD/src:/src:ro" -v "$PWD/.tmp/v3:/work" -w /work "$image" bash -ec '
source /opt/ros/jazzy/setup.bash
prefix=$(ros2 pkg prefix nav2_mppi_controller)
grep -F "<version>1.3.13</version>" "$prefix/share/nav2_mppi_controller/package.xml"
echo "#include <xtensor/xtensor.hpp>" | c++ -std=c++17 -x c++ -fsyntax-only -
colcon build --base-paths /src --packages-select tag_ch3_mppi_critics --executor sequential'
```

## G0–G8
0. 明确授权阶段、槽位、恢复预算。检查 Git SHA、工作树、runs/ 编号和批锁。
1. 核对镜像 SHA、只读挂载、构建并发、观察器可执行权限和配置摘要，见 PROJECT_LEDGER.md。禁止与其他实验并行。
2. UID 1000、DISPLAY=:0、XAUTHORITY、磁盘超过 10 GiB、证据可写。授权后在根目录运行 `python3 -B src/tag_ch3_benchmark/scripts/runner.py check --authorized`。图形或导入失败禁止启动。缓存仅同会话同指纹有效 12 小时。
3. 另获授权后运行 `python3 -B src/tag_ch3_benchmark/scripts/runner.py probe T1 --authorized`。核实 seed.json、world、时钟和图形。配置 RMW 与实测分列，未查询写 NOT_VERIFIED。
4. Persistent GetState 常驻五客户端。planner_server、controller_server、bt_navigator、map_server、amcl 在初次和最终确认各自同轮全部 ACTIVE。gate.jsonl、gate.json、validated.json 留证。禁止 CLI 轮询、跨轮拼接和失败降级。
5. 核对地图内容、TF、传感器、起点、参数和 Action 身份。probe 仅规划。六个同版本 PLAN_PASS 和清理均通过方可另行授权 drive。
6. tf.jsonl 按仿真时钟 10 Hz 取最新共同时间，两段及合成值均为 [x米,y米,yaw弧度]。sim_ns 为采集时刻，tf_ns 为变换时刻。重复戳仅留事件，倒退或间隔达到 1 s 拒绝。world_start_pose.json 标明出生配置和记录墙钟，并非实测位姿。alignment.json 关联固定图与恒等变换。检查规划及导航请求、接受、UUID 和终态。
7. 检查终态、观察器、进程组、容器移除和 complete 版本一致。异常保留原目录暂停。
8. 批后按 AGENTS.md §0.13 自动验收、归档并回读。当前单局 runner 不提供批处理与 ZIP 自动化，批量启动前须另行落实。

## 本轮离线复核
基于 2c939f9。README 离线清单生成 18 个唯一编号，单测 20/20 PASS，生命周期自检 PASS。首次模拟 Action 测试未绑定临时证据目录，写 timeline 失败，修正测试目录后复验通过。五节点判定与摘要拒绝、双场景固定图复制与摘要、模拟导航 TF 事件与断流拒绝均为离线 PASS。真实 Session、ROS 回调时序、图形、清理及 G2–G8 实测 NOT_RUN。批量调度与自动归档 NOT_IMPLEMENTED。
