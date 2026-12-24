# CH3-V3A 离线原型

|生产入口|测试输入|断言|初始状态|
|---|---|---|---|
|pluginlib|安装后的两个类型|实际实例化|NOT_RUN|
|ProgressRecoveryCritic::score|正常、无历史、恢复接管、距离边界|每项增量等于零|NOT_RUN|
|同上|左右后方目标、镜像旋转|严格镜像且偏好正确方向|NOT_RUN|
|同上|无安全解、部分受阻|不鼓励碰撞|NOT_RUN|
|AdaptiveClearanceCritic::score|双墙、单墙、宽度过渡、开阔区|偏心、对齐、零增量和衰减|NOT_RUN|
|两条 score 连调|700×30、双门控开启|P95 < 5 ms|NOT_RUN|

## V3A 核验记录

上表六项最终均 PASS。使用 docs/CH3_BUILD_AND_RUNTIME.md 中的固定镜像，断网、只读挂载本包到 /pkg，独立构建目录 /work。首次编译库后主动停止了占位程序的慢链接，完整验证程序使用镜像已有 gold。容器内复核命令如下。

```bash
source /opt/ros/jazzy/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
colcon build --base-paths /pkg --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=gold
source install/setup.bash
ctest --test-dir build/tag_ch3_mppi_critics -V
```

Nav2 1.3.13 的 critic_function.hpp、goal_angle_critic.hpp 与 cost_critic.hpp 使用 mppi::critics::CriticFunction。通过基类取得 costmap_、节点和参数。critic_data.hpp 与 optimizer.hpp 确认 goal_ 独立于裁剪路径，state.pose 提供当前位姿，cvx/cwz 是控制样本，trajectories 提供预测位姿，costs 为累加目标。model_dt 是预测步长，计时取节点 ROS 时钟。critics.xml 与导出宏使用相同类型名。测试在安装环境动态加载两个插件，真实 score 使用合成 CriticData、Costmap2D、注入时间和历史。未执行生命周期配置与在线订阅联调。

### 待审参数

- 两项 cost_weight 初值各 1。脱困要求单一执行中 FollowPath、同节点 GID 指令连续，间隙不超过 0.25 s。非本节点指令含行为恢复和来源不明均清历史。过去 2 s 净位移 <5 cm、净转角 <5°、非零联合死区指令占比 ≥80%，距离 (0.15,0.50] m 且绝对方位差 ≥60°。相对 V2C 将上界从 0.40 改为 0.50，原回放命中数不可直接外推。
- 前 0.8 s 的死区比例与角速度差分平方均值（系数 0.1）、预测方位残差除以 π、反向转角正部相加。超过 170° 时沿用最多 0.5 s 的方向锁。全预测时域逐点要求 EDT 距离超过 0.305 m 加一格对角线。无安全可改善转向就不加分，未通过筛查的样本加本轮最大罚分。保守外接圆可能排除可行转向。
- 空间项选前方 1 m 内首个双侧致命栅格截面，未知边界不作为门框。宽度 0.75 到 0.85 m 用三次平滑函数衰减。每三步取样，按纵向距离加权，半格偏心免罚，加航向余弦损失与最差裕度不足平方。裕度按 EDT 减半格与车体横向投影估计，试验目标 8 cm。该近似不能证明旋转扫掠安全，保留原生碰撞判定。两插件独立建场，无跨帧缓存。
- 120×120、5 cm 栅格，700×30，双项激活，含弧线、直行与旋转，20 次预热后 200 次连调，中位 0.680186 ms，P95 0.778313 ms，最大 0.858421 ms。仅计两次 score，排除 ROS 回调及原生控制器。verify 编译参数末尾 -UNDEBUG，测试中预处理检查断言有效。未验证实际发布速度、真实门框识别、停滞改善和在线时限。下一步需独立授权。
