# 项目代码结构与实验台账

## 版本边界

|对象|本机与远端|分支与可核实提交|
|---|---|---|
|第二章 Algorithm|/home/robot/tag_ch2_ws · [仓库](https://github.com/TOT-tu/-tag_ch2_ws)|feature/ch2-v6-clean-rolling-exploration，V2A 建仓时最后一次本机观测 3541721858ec3634983125e472f97f8a3d65f571，V6.50e|
|第二章 Explorer|/home/robot/frontier_exploration_ros2_tagch2_dev · [仓库](https://github.com/TOT-tu/frontier_exploration_ros2_tagch2)|feature/ch2-v6-clean-rolling-exploration，历史 J-DA 运行身份 293275e147c5638c207ff97320e39d273bdae2ec，原生 O12 运行身份 4f3ef6f4c329c3103f03750f5b693da1f17d2ed7。当前 HEAD 未核实|
|第三章|/home/robot/tag_ch3_ws · [仓库](https://github.com/TOT-tu/tag_ch3_ws)|main，初版 0431bc58923608a370ac611136e550b2ec4c93bf，最新实现 4d2e3f98689f60f344e5d404210bce74f59d428f。文档提交另列，含本文的 HEAD 以 git rev-parse HEAD 或 [main 提交记录](https://github.com/TOT-tu/tag_ch3_ws/commits/main/) 为准|

本次未访问第二章仓库、运行目录及实验容器。上述第二章信息基于历史交接，不代表当前 GitHub HEAD 或已完成局数。算法源码 HEAD、运行部署 SHA、远端 SHA 分开记录。第二章原 60 局、96 局四方清单和回执、冻结部署、J-DA、O12、450 查询预算、外部基线、Nav2 参数和时限均不可改。第二章从 V6.51 首批 Bookstore 执行阶段接续，实时进度仅在另行授权巡检后更新。

第三章仅在本工作区写入。禁止跨仓 import、软链接、修改第二章或并行运行真实仿真。历史素材仅重建地图时只读引用，常规执行只依赖本仓和本机原作者镜像。V5 用独立只读部署组合。禁止上传 runs、凭据或原始日志。

## 目录与来源

- README.md 给出环境和运行顺序，docs/ 下有 TEST_MATRIX.md、sources.json、CH3_THESIS_HANDOFF.md 和本台账。
- src/tag_ch3_mppi_critics/ 只预留 README，V3 前无插件。
- src/tag_ch3_benchmark/ 的 CMakeLists.txt 和 package.xml 定义安装及只读命令来源采集器。
  - config/ 的 navigation.yaml、amcl_localization.yaml 取自原作者 bme_ros2_navigation。tasks.yaml 为 T1–T6，fastdds_udp.xml 为第二章同源 UDPv4 快照。
  - maps/ 含两场景各 world、slam 的 PGM/YAML 和 audit.json。默认 world，SLAM 只作对照。
  - launch/point_navigation.launch.py 复用冻结镜像的上游场景及出生实体，替换 Gazebo 启动并延迟 5 秒加载固定地图与导航。仍依赖上游 launch 布局，延迟不能替代准入。
  - scripts/geometry.py 裁剪两个场景解析、传感器地图恢复及坐标变换。maps.py 生成、复核地图。plan.py 生成清单及位姿、参数、路径、终态、观测校验。
  - scripts/runner.py 管理资源、会话预检、单容器和禁止覆盖。session.py 管理 AMCL 初值、种子、生命周期与清理。run_p2p.py 处理固定地图回读、TF、规划、导航和日志。
  - scripts/persistent_lifecycle_gate.py、lifecycle_gate_result.py、runtime_guards.py、nav_stall_observer.py、nav_stall_observer_bookstore_velocity_v1.json 复制自第二章 scripts/e1 或 e2。来源提交 3541721858ec3634983125e472f97f8a3d65f571，逐文件摘要及 geometry.py 裁剪函数见 [sources.json](sources.json)。
  - src/command_source.cpp 独立 rclcpp 订阅，scripts/build_source.sh 在断网镜像中以最大 2 并发构建。tests/test_offline.py 负责负例及模拟流程，tests/smoke.sh 和 jazzy_smoke.py 做断网双发布者验证。
- .tmp/ 为本地编译、测试及回读目录。runs/ 为独立证据目录。两者不提交。

## 冻结与新增判据

- 镜像 8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59。导航 YAML f1d5edf638534b9705b72746e1e8c9ef06092c614d3852a1fa5ee719a3c12237。定位模板 72e03de45d8384a0231298354a31c15c281dd96e3b860abf298e8bde15c3ced0。任务 0054f8deeebe71282863b6445c2b44f7aeccf38d5bd50222b2c18db7b41791d8。UDP 配置 f435c40db74803f71f6f4c0359f4cf135b2b2beda66264a097135e0d804752f2。world、PGM/YAML 摘要见 maps/audit.json。12.5 Hz、700×30、0.08 s、vx_min=0、八个评价项与死区等均不变。
- Jazzy 镜像 node.py 第 1583 行的静态注解只写单参。subscription.py 第 117–123 行通过绑定支持双参，executors.py 第 470–480 行向回调传递消息及信息。实际断网样本只有两个时间戳和两个序列号字段，Python 不可索引 publisher_gid。首次 C++ 测试取得 GID 但名称暂未发现，加入发现等待与即时重查后双来源首条消息通过。Python 先初始化端点，缺字段时写 UNKNOWN。以 C++ command_source.log 为来源证据，按时间戳、序号和速度联合比对，匹配歧义保留 UNKNOWN。无记录拒收，未知比例见 source_summary.json。合成测试不代表 Gazebo 中零丢数。
- 先执行 README 的 build_source.sh 和 runner.py check --authorized。会话凭据有效 12 小时，镜像、代码和观察器指纹、启动 ID、桌面、认证文件路径和修改时间、显示套接字等必须匹配。无跳过选项。每局仍检查磁盘、桌面、独占和运行证据。实际 GPU 预检、24 次运行开销未实测。
- Navfn GridBased.tolerance 为 0.50 m，作为本实验的欧氏终点偏移上限。起点仍为 0.15 m。成功路径偏移在 (0.15,0.50] m 时记录 path_check.offset_m 与 outside_arrival_radius，允许规划通过，仍向原目标导航。大于 0.50 m 时报告实值并停机。到达条件仍为 general_goal_checker 的 0.15 m 和 0.12 rad，规划成功不能算到达。
- Persistent GetState 已覆盖 planner_server、controller_server、bt_navigator、map_server、amcl，正式批次已回读。新增 scripts/evidence.py 管理固定图和 TF 证据。sources.json 记录复制时的来源，生命周期脚本已有本地修改。

## 阶段交接

|阶段|状态与已完成|门槛、缺口及下一步|
|---|---|---|
|V1|已完成历史分析、EDT 微基准、六任务筛选|关联支持预研，不能宣称死区为唯一原因|
|V2A|已完成独立代码、地图及离线复核。15 项单测、生命周期自检、断网合成双发布者通过|无真实仿真。先确认第二章资源释放和授权，查 README|
|V2B|规划 6/6，行驶 18/18 成功，归档 794 项回读通过|[报告与数据](v2b/README.md)。T6 三次复现、T4 一次，未达到两个任务各至少两次的筛查目标，先审查机理。|
|V3|预留包，未实现|V2B 支持方法后锁公式，验证无效数据、候选无解、滞回释放、安全回退和两插件 P95 预算|
|V4|拟 180 局，未授权|预登记任务、重复、基线和消融。按独立样本报告效果与实时开销|
|V5|拟 72 局，未授权|V4 结束后审核组合部署及旧数据可比性，开展 2×2 联合评估|

发生异常保留原目录，检查请求、容器日志、时间线、清理和结果。禁止自行删除编号、改冻结参数或把不完整记录补为成功。
