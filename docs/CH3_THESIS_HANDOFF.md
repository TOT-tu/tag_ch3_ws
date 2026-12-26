# 第三章 基于通行空间与运动进展感知的改进 MPPI 局部轨迹优化方法

## 写作与配图口径约定

先用窄门通行、低速指令归零等物理直觉解释问题，再引出变量和公式。用常用术语，避免黑话和反复免责声明。3.2 只写宏观量级，精确统计、样本分母与实验条件放入 3.5。正文、图例与图注分别标注“TF 定位估计轨迹”和“Gazebo 世界真值”。坐标对齐不改变数据来源，只有独立逐时刻采集的世界位姿才能标为真值。

**CH3-V6 定稿交接 · 实验已结束。** 以 [66cbe86 的 C++ 实现](https://github.com/TOT-tu/tag_ch3_ws/blob/66cbe86/src/tag_ch3_mppi_critics/critics.cpp) 为算法定义。研究结论分两层：给定导航目标时，改进方法缩短了若干侧向残差任务的观测耗时，斜向穿门时也改善了对齐。自主探索时，J-DA 的探索段平均节省 3.352 s，返航段增加 3.341 s，全程几乎持平。文中比较均为描述性统计，不作显著性推断。

|证据层|提交与有效样本|写作用途|
|---|---|---|
|V1、V2A、[V2B](v2b/README.md)、[V2C](../analysis/v2c/README.md)|历史截面、固定图、ca8c620、0a17a4e，18 局|问题来源与原生基线|
|[V3D](../analysis/v3d/README.md)、[V3E](../analysis/v3e/README.md)、[V3F](../analysis/v3f/README.md)|80e3ff4、215e29a、66cbe86|候选回放、状态机验证、四局冒烟，均不并入正式统计|
|[V4A](../analysis/v4a/README.md)、[V4B](../analysis/v4b/README.md)|d7d50a0、e833b8b，71 → 107 份有效回执|消融与六控制器比较。M0 复用 V2B，V4B 包含 V4A，禁止重复相加|
|[V4C](../analysis/v4c/README.md)|75e750e，35/36，17 对|近目标机制专项，独立于 T1–T6|
|[V5B](../analysis/v5b/README.md)|c9bf8b6，72 局，70 个主终点通过|实时 SLAM 联合验证，保留两局科研失败|

## 3.1 引言与问题提出

第二章 J-DA 用完整有向规划代价矩阵、最大可行视距和方向门控选择前沿。第三章研究选定目标后差速机器人怎样执行。切入点有两个：车头已与终点朝向一致，但位置还差一个侧向位移；车身接近门框时，局部代价梯度不能完整表达左右余量。前者需要允许短时间偏离终点朝向，后者需要在进门前兼顾横向偏移与车身角度。两项均作为 Nav2 原生 MPPI 采样轨迹的附加代价，在不同条件下触发，不接管速度输出。

## 3.2 复杂室内 MPPI 局部控制问题建模

令 $p=(x,y)$、$\theta$ 为机器人位置与航向，$g,\theta_g$ 为控制器目标，$r=\|g-p\|$，$\beta=\mathrm{wrap}(\arg(g-p)-\theta)$，$\delta_\theta=\mathrm{wrap}(\theta_g-\theta)$。角度按最短有符号差，左正右负，公式用弧度。前向速度 $v$、角速度 $\omega$ 分别以 m/s、rad/s 表示。对静止目标，差速模型给出 $\dot r=-v\cos\beta$。当目标落在侧后方，保持航向向前走反而增大距离，即使终点角误差接近零也可能需要先转向。

候选 $i$ 的总成本 $J_i=J_{i,原生}+J_{i,R}+J_{i,C}$，原生成本含控制正则。权重 $q_i\propto\exp[-(J_i-\min J)/\lambda]$，归一后加权更新控制序列。不同方向的角速度会相互抵消。写作时区分原始加权、约束与滤波、控制器发布、下游平滑器输出四个层次。软件死区不能直接等同于实车静摩擦。

## 3.3 面向执行速度死区的运动进展感知与停滞抑制

### 检测、锁存与释放

1. 对本控制器 GID 的实际上游指令，定义 $D=1$ 当且仅当 $|v|<0.03$、$|\omega|<0.08$ 且两者不同时为零。有效导航与 FollowPath 执行中，指令和位姿均覆盖 2 s，净位移 <0.05 m、净转角 <5°、指令中 $D=1$ 比例 ≥80% 才判低进展。进入还须 $0.15<r\le0.50$ m、$|\beta|\ge60°$ 且存在安全改善候选。V2C 初筛的 0.40 m 上界已被替代。
2. 初始转向 $s=\mathrm{sign}(\beta)$。进入后锁存，不再用 80% 条件反复关断。正常释放条件为 $r\le0.15$ m、$r>0.60$ m 或 $|\beta|\le20°$。持续达到 12 s 时限退出，按离散评分时刻判定。
3. NavigateToPose 换代、非本控制器指令接管、终点相对锚点漂移 >0.05 m、位姿跳变 >0.20 m、时间倒退或位姿／指令间隔 >0.25 s 等重置历史。相同导航下 FollowPath 重规划允许短暂空隙，暂停评分，超 0.25 s 清除。提交分数前重查代际与执行状态。ENDPOINT_CHANGED 不能直接解读为新的导航 UUID。

### 候选打分

先用全 30 点检查距离场 $F$，仅当每点 $F>0.305+\sqrt{2}h$ 才通过，$h=0.05$ m。以 $K=10$ 个预测点（0.8 s）为评价前段，$a_i$ 为末端相对当前的有符号转角，$b_i$ 为从预测末端重新指向目标的绝对方位差。$d_{ij}$ 是候选控制同时低于两阈值的指示量，**此处含全零**。定义

$$
L_i=\frac{\sum_{j=0}^{K-1}d_{ij}+0.1\sum_{j=1}^{K-1}(\omega_{ij}-\omega_{i,j-1})^2}{K}
+\frac{b_i}{\pi}+\max(0,-s a_i).
$$

至少一条安全轨迹同时满足 $s a_i>0$、$b_i<|\beta|$、前段至少一步越出联合死区时，安全候选加 $4L_i$，其余加安全候选中的最大附加代价。无安全候选即退出；有安全候选但无改进时零增量，已锁存者可保持等待。原生碰撞代价仍生效。该项不指定底盘必须如何运动。

## 3.4 基于局部无截断距离场的自适应通行空间安全裕度评价

0.74 m 几何门的理想中心距两侧各 0.37 m，超过 0.32 m 膨胀半径，含 padding 的车身正向每侧仅余 0.17 m。中心代价缺乏梯度时原生轮廓检查仍有效。局部图对代价 254、255 的格心做精确二维欧氏距离变换，乘分辨率并取到图边界距离的较小值，越界为零。无截断指超出膨胀半径仍有距离信息，范围仍限于局部图。

- 从最近路径点向前扫描 1 m，以前后约 0.30 m 弦估计切向，在 ±40° 内每 5° 探测双侧。格心起射，步长 $h/2$，射程 <0.86 m；未知、越界、缺侧即舍弃对应射线。按两侧障碍中心连线重投，法向偏离不超过 45°，横向一致性误差不超过 $h/2$。中心连线在单位法向 $n$ 上投影减 $h(|n_x|+|n_y|)$ 得宽度 $w$。取最窄有效截面，等宽保留靠前者。
- $z=\mathrm{clip}((0.85-w)/0.10,0,1)$，$G=z^2(3-2z)$。宽度 ≤0.75 m 全开，至 0.85 m 平滑退出，无合格截面零增量。各生效模块自行构造距离场，未实现按左右净空选择脱困方向。
- 每三步采样一次，沿喉部切向的有符号距离 $u$ 在 [−1,0.35] m 内取三角权 $f$，在 −1、0、0.35 处分别为 0、1、0，区间外为零。记绝对横移 $e$、相对切向偏角 $\psi$，余量 $c=F-h/2-0.20|\cos\psi|-0.23|\sin\psi|$，$[x]_+=\max(0,x)$。空间项权重 1，分母固定为 10 个采样点。

$$
J_{i,C}=G\left[\frac1{10}\sum_j f_j\left(\left(\frac{[e_j-h/2]_+}{w/2}\right)^2+1-\cos\psi_j\right)
+\max_j f_j\left(\frac{[0.08-c_j]_+}{0.08}\right)^2\right].
$$

## 3.5 仿真实验设计与结果分析

### 3.5.1 冻结环境与统计单位

ROS 2 Jazzy、Nav2 1.3.13，镜像 `sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59`。完整有效值见文末参数索引。固定图使用 world 碰撞投影与 AMCL，SLAM 对照图不作正式地图。PGM 未知灰度 128，空闲/占据阈值 0.25/0.65。机体半长宽 0.22/0.19 m，padding 0.01 m。局部图 6×6 m、0.05 m/格，膨胀 0.32 m、衰减 8；全局膨胀 0.70 m、衰减 3。规划器容差 0.50 m 与到达 0.15 m、0.12 rad 分开。进展检查 0.20 m / 20 s。平滑器 20 Hz，死区 [0.03,0,0.08]，其自身允许负线速度，MPPI 前向采样下限为 0。


MPPI 12.5 Hz，700 × 30，步长 0.08 s，时域 2.4 s，单迭代，DiffDrive，温度 0.3，γ=0.015，线速度 0–0.75 m/s，角速度上限 3.2 rad/s。原生八项幂次均为 1，依次为 Constraint 4、Cost 3、Goal 5、GoalAngle 2.8、PathAlign 8、PathFollow 5、PathAngle 2、PreferForward 8。M1 追加空间项 1，M2 追加脱困项 4，M3 同开。M4、M5 分别以 DWB、RPP 替换 FollowPath。公共约束一致，控制器内部实现不同，RPP 曲线段最终限幅依赖公共平滑器。

- 固定任务 NavigateToPose 上限 600 s。导航从 START_ATTEMPT 到终态。仿真时间、导航墙钟、含启动清理的会话墙钟分别统计。主表均值按局等权，失败和缺失须分别标识。相同任务与种子形成配对，种子不能保证规划及调度完全确定。
- V4 的死区比例对 /cmd_vel_nav 全样本计数，非零联合死区作分子。角速度 TV 为相邻指令绝对差之和，反转仅对绝对值 ≥0.08 的子序列计符号变化。20 s 窗末匹配在 [20,20.2) s，净位移 <0.2 m；窗口可重叠，不能乘 20 当总时长。
- 固定图里程为 map 帧 TF 相邻位置距离之和。保守净空下界为最近非自由格心距离减 $\sqrt{0.23^2+0.20^2}+h/\sqrt2$，负值不证明碰撞。门中取 y=2±0.06 m，按所在行左右非自由边界求中心，计算绝对横移与穿门方向误差。门中 TF 样本少，勿宣称毫米级精度。
- T 任务每个 3 次，种子为 730000 + 10×任务号 + 重复号。下表用世界坐标 (x m, y m, yaw rad)，via 仅作可行见证，不发送给控制器。

| 任务 | 场景 | 起点 | 终点 |
| --- | --- | --- | --- |
| T1 | corridor | [-7.0, 0.0, 0.0] | [7.0, 0.0, 0.0] |
| T2 | corridor | [-6.35, 0.3, 1.013] | [-4.5, 4.8, 1.571] |
| T3 | corridor | [4.5, 4.8, -2.062] | [7.0, 0.4, 0.0] |
| T4 | bookstore | [-6.9, -5.95, 0.0] | [5.5, -5.95, 0.0] |
| T5 | bookstore | [1.2, -4.75, 0.0] | [4.2, -4.75, 1.571] |
| T6 | bookstore | [-3.973, -4.746, -1.319] | [-2.256, -5.365, -0.166] |

### 3.5.2 V1 历史证据与 V2 原生复现

沿用 V1 分析时的固定截面，不随第二章正式批次增长。表中上游样本均来自 /cmd_vel_nav。联合死区指两个分量绝对值均低于各自阈值且至少一个非零。下游零速占比按 /cmd_vel_smoothed 自身样本计算，两列不能当作逐帧匹配概率。

|来源|窗口|上游样本|非零联合死区|下游全零|运动对照联合死区|
|---|---:|---:|---:|---:|---:|
|历史 Goal5|1|843|99.64%|99.81%|0.00%|
|V6.37 六局重复派发|131|16631|99.98%|99.98%|0.00%|
|V6.49 八局|45|5366|96.76%|96.94%|0.06%|
|V6.50 前 22 份已记账样本|124|14880|97.60%|97.86%|0.23%|
|合计|301|37720|—|—|—|

37,720 是窗口内全部有效上游记录数。Goal5 取 79–156.91 s，V6.37 在同点重复派发段两端各去 0.5 s。后两批取反馈恢复计数增加前 19 s，里程计覆盖超过 18.5 s、相对起点最大平移不超过 0.20 m、同 UUID 窗口不重叠。对照取同日志 0.12 s 内邻近里程计前向速度绝对值超过 0.10 m/s 的样本。历史有效角速度绝对值至少 0.08 rad/s 且间隔不超过 0.5 s 的相邻反向事件为零。不能外推到正常行驶过程。重复事件相关，WFD 在正式截面贡献 121/124 个窗口，不可当作独立样本或归为 J-DA 缺陷。原件留在历史档案，以上为 V1 转录，未在本仓复制原件。



前三项连续指标为各三局均值。死区按指令条数合并，窗口与恢复按次数合计。

|任务|仿真秒|TF 里程 m|最小净空下界 m|非零联合死区|停滞窗/可评窗|恢复|
|---|---:|---:|---:|---:|---:|---:|
|T1|19.87|13.93|1.510|0/746|0/0|0|
|T2|8.45|4.90|−0.006|0/318|0/0|0|
|T3|9.58|5.34|−0.078|0/360|0/0|0|
|T4|46.75|12.63|0.208|1003/1881|654/835|5|
|T5|10.13|4.17|0.219|0/464|0/0|0|
|T6|92.82|3.08|0.108|3871/4566|1932/2187|15|

V2A 完成离线几何核验，V2B 六任务规划准入通过，18/18 成功，T2-R2 取发车前恢复 P2。V2C 在 4 个长停滞样本中定位到 4,874 条非零联合死区指令，来源均为 controller_server。T4-R1 首段停滞位置约 (5.533, −6.141) m，r=0.193 m、β=98.62°，总耗时 103.43 s，R2/R3 约 18 s，不能把一次退化当作必然现象。T6 位于 **Bookstore**，三次停滞初始 r=0.251–0.305 m，β=98.42°–103.92°，终点朝向误差不足 1°。R1 在 9.37 s 开始首段死区，88.01–89.94 s 原地旋转，92.73 s 到达。反馈恢复 0→1→3→4→5，前四项为清图，最后才是 Spin。T2 门中心 x=−5.55 m、图宽 0.70 m；T3 实际 x=5.575 m、图宽 0.65 m，不用见证点 x=3.43 m 作图。

### 3.5.3 从候选抵消到封版

V3A 采用 pluginlib 原生评分接口。V3B/C 排除了把同一目标的 FollowPath 刷新当成新导航的历史重置。V3D 在 T6-R1 诊断 1210 帧、847000 条候选，平均每帧 329.44 条改善。改善组／其他组原生八项均值 1.9281/1.8918，GoalAngle 0.4382/0.3711。正负组加权贡献 +0.12133 与 −0.07792 rad/s，相消比例为负贡献绝对值除以正贡献，即 64.22%，并非 64.22% 的候选失效。合成 +0.04341，真实返回均值 +0.04750。表中 SG 为滤波，递推只更新滤波历史，未重采样。

| 权重 | 改善权重% | 滤波前rad/s | 滤波后rad/s | 一步越阈% | 递推越阈% |
| --- | --- | --- | --- | --- | --- |
| 1 | 55.3502 | 0.0434 | 0.0475 | 0.9091 | 0.9091 |
| 2 | 64.6844 | 0.0665 | 0.0677 | 13.8843 | 22.7273 |
| 4 | 78.9482 | 0.1025 | 0.099 | 90.0 | 96.7769 |
| 8 | 93.3018 | 0.1575 | 0.1468 | 99.1736 | 99.7521 |
| 12 | 97.8031 | 0.205 | 0.1878 | 98.0992 | 99.2562 |

选 4 为扫描中首个一步突破率达 90% 的权重。该批候选全部通过当前安全筛查，不能据此证明危险候选下同样有效。V3D 闭环仿真中 214 个触发周期分成 37 段，175 条正向越阈，段间 239 条反向越阈。只增强权重未解决反复启停。V3E 加入方向锁存与几何释放，11.34 s 进入，保持 8.25 s 后以 ALIGNED 释放。

|T6-R1 版本|仿真 s|死区 %|恢复|反转|
|---|---:|---:|---:|---:|
|原生|92.73|84.68|5|4|
|V3D|93.02|57.16|5|44|
|V3E|22.01|8.29|0|4|
|V3F|29.03|12.55|0|6|

V3F 在 T1/T3/T4/T6 的 R1 均成功。T6 两次进入，中间出现 ENDPOINT_CHANGED。T3 单次偏移 4.16→0.33 cm、航向 16.54→8.64°，门前后各 1 m 穿越 3.378→3.478 s。该例只有 2→1 个门中样本，正式效果用下节三种子表。700×30 联合评分预热 20、测 200 次，中位 0.742 ms、P95 0.805 ms、最大 0.918 ms，不含在线日志和其余控制链。

### 3.5.4 V4A 消融与 V4B 横向比较

M0–M3 共 72 个槽位，M4/M5 各 18 局。下表用六组全部完整回执。净空为逐局下界的均值，恢复为总次数，门指标只含 T2/T3。

| 组 | 成功/n | 仿真s | 墙钟s | 里程m | 死区% | 恢复 | 反转 | TV | 净空m | 门偏cm | 门角° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| M0 | 18/18 | 31.268 | 37.14 | 7.343 | 18.257 | 20.0 | 3.778 | 7.424 | 0.327 | 3.412 | 13.921 |
| M1 | 17/17 | 33.395 | 37.534 | 7.622 | 19.304 | 20.0 | 3.647 | 7.665 | 0.339 | 3.962 | 10.958 |
| M2 | 18/18 | 17.208 | 19.561 | 7.361 | 1.906 | 0.0 | 4.056 | 5.364 | 0.327 | 4.253 | 14.604 |
| M3 | 18/18 | 14.839 | 16.593 | 7.336 | 1.576 | 0.0 | 3.778 | 4.841 | 0.336 | 2.383 | 9.994 |
| M4 | 18/18 | 13.002 | 14.125 | 7.15 | 1.114 | 0.0 | 3.944 | 9.436 | 0.281 | 4.216 | 14.486 |
| M5 | 18/18 | 12.921 | 14.138 | 7.395 | 0.464 | 0.0 | 7.611 | 9.884 | 0.346 | 4.085 | 6.45 |

**共同 17 槽位敏感性分析**。所有组剔除 T6-R3，比较含 M1 时优先使用此表。

| 组 | 成功/n | 仿真s | 墙钟s | 里程m | 死区% | 恢复 | 反转 | TV | 净空m | 门偏cm | 门角° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| M0 | 17/17 | 27.641 | 32.1 | 7.595 | 14.327 | 15.0 | 3.765 | 6.764 | 0.34 | 3.412 | 13.921 |
| M1 | 17/17 | 33.395 | 37.534 | 7.622 | 19.304 | 20.0 | 3.647 | 7.665 | 0.339 | 3.962 | 10.958 |
| M2 | 17/17 | 15.944 | 17.73 | 7.602 | 1.461 | 0.0 | 3.941 | 4.954 | 0.34 | 4.253 | 14.604 |
| M3 | 17/17 | 14.404 | 15.853 | 7.59 | 0.975 | 0.0 | 3.765 | 4.69 | 0.349 | 2.383 | 9.994 |
| M4 | 17/17 | 13.295 | 14.285 | 7.428 | 1.098 | 0.0 | 3.882 | 9.008 | 0.3 | 4.216 | 14.486 |
| M5 | 17/17 | 13.122 | 14.214 | 7.635 | 0.491 | 0.0 | 7.824 | 9.88 | 0.36 | 4.085 | 6.45 |

**分任务导航仿真时间均值（s）**。仅 M1 的 T6 取两局，其余各三局。

| 任务 | M0 | M1 | M2 | M3 | M4 | M5 |
| --- | --- | --- | --- | --- | --- | --- |
| T1 | 19.87 | 19.95 | 19.86 | 19.89 | 19.86 | 19.31 |
| T2 | 8.45 | 8.41 | 8.48 | 8.35 | 9.95 | 8.3 |
| T3 | 9.58 | 9.9 | 9.49 | 9.84 | 9.95 | 9.23 |
| T4 | 46.75 | 51.17 | 22.04 | 18.5 | 19.56 | 19.13 |
| T5 | 10.13 | 37.72 | 10.25 | 10.06 | 11.12 | 11.52 |
| T6 | 92.82 | 93.14 | 33.12 | 22.39 | 7.57 | 10.04 |

- **独立 HOLD ①**：M1-T6-R3 导航 SUCCEEDED，观察器被 SIGKILL，缺关闭回执。两路 1460 条指令一致，末次反馈距结束 0.16 s，不能据此恢复完整资格。[独立审计](../analysis/v4a/m1_hold.json)保留，不补跑。d509c28 把观察器信号回调改为仅置位，主线程落盘后退出；缺现场栈，不能断言死锁是唯一根因。
- M3 相对 M0 全 18 局仿真均时降低 52.54%，死区比例相对降低约 91.37%，恢复 20→0。主要差异来自 T6 和偶发退化。T6 三局耗时 23.03、21.91、22.24 s，各一次脱困，空间项未命中。T4 的 M3 两项均未触发，不能将差异归功于插件。M1 在 T5-R1 耗时 93.04 s 且空间未命中。M3 与 M2 的差额不足以证明协同。
- T3 正式均值 M0→M3 为 4.59→3.29 cm、17.04→10.66°、净空下界 −0.078→−0.047 m、9.58→9.84 s。M1 航向改善但偏移增至 5.44 cm。六组总体 DWB/RPP 更快，DWB 里程最短，RPP 平均门中角误差最小，M3 的门中偏移与上游角速度 TV 最低。禁止把 TV 直接称为底盘舒适性。

### 3.5.5 V4C 专项泛化



36 次导航中 34 份标准回执、1 份受控 WARN、1 份工程 HOLD。主统计 35 份，配对分析按任务和重复号匹配，另去掉 M0 S6-R1，保留 17 对。有效全样本 M0 成功 12/18，M3 成功 17/17。若只看实际导航终态，M3 为 18/18。

- 第 8 局 M0 S4-R1 原 STATUS 拒绝不变。存在 EXECUTING 与反馈，独立观察器缺最后终态。Action、时间线、TF、Nav2 一致 ABORTED，观察器正常退出、无截断丢弃，4046 条指令匹配，清理通过。按授权记 WARN，计入失败分母。以后在 NAV_END 后最多等 2 秒排空。
- **独立 HOLD ②**：第 11 局 M3-S6-R1 状态和反馈全缺，排空等待 2 秒未收到，保留工程 HOLD。导航成功 1.34 s，GID 18/18，Nav2 确认两插件加载，17 个控制周期无脱困进入或窄通道命中。未推算恢复次数，未并入统计。
- 第 12–36 局增加发车前的拓扑门禁。核对 bt_navigator 和独立观察器的同类型、QoS 无错误端点，GID 稳定至少 0.8 s，15 s 超时。25/25 实测均先于 START_ATTEMPT，均取得状态和反馈。拓扑可见不能保证 DDS 每包送达。历史 11 局原件哈希复核通过。4 次发车前冷启动恢复，涉及 M0 S3-R1 两次、M3 S2-R1 与 S3-R2 各一次。

**分组结果**

表内为成功数/有效数、平均仿真秒、恢复总数。耗时含 ABORTED 至终态的时间。

|工况|M0|M3|
|---|---|---|
|S1 +105° 0.32 m|3/3 · 85.10 · 15|3/3 · 12.08 · 0|
|S2 −105° 0.32 m|0/3 · 293.86 · 45|3/3 · 14.69 · 0|
|S3 +95° 0.25 m|3/3 · 85.30 · 15|3/3 · 10.70 · 0|
|S4 −130° 0.43 m|0/3 · 292.92 · 45|3/3 · 61.57 · 7|
|S5 +115° 0.35 m|3/3 · 85.04 · 15|3/3 · 12.95 · 0|
|S6 +15° 0.35 m|3/3 · 1.38 · 0|2/2 · 1.39 · 0|

17 对中 M0/M3 分别成功 11/17、17/17，仿真均时 148.79/19.93 s，导航墙钟 159.47/21.56 s，里程 0.559/0.427 m，联合非零死区比例 83.50%/15.35%，20 s 重叠停滞窗口合计 21470/815，恢复 135/7。共同成功 11 对均时 69.92/10.00 s。角速度 TV 均值 21.57/6.29，反转次数 1.59/2.06，终点距离误差 0.145/0.109 m，朝向误差 0.057/0.078 rad。反转次数和最终朝向误差没有改善。TF 定位估计与固定栅格计算的保守净空下界最低均约 0.215 m，不能视作 Gazebo 真值。

M3 正工况 15/15 触发，26 次进入、2968 个评分周期，每次平均保持 8.51 s。12 次 ALIGNED，其余均在 S4。S4 三局分别 71.77、40.11、72.82 s，触及 12 s 上限 3、2、3 次，另有 ENDPOINT_CHANGED 4 次、GOAL_RADIUS 与 FOLLOW_GAP 各 1 次。全部 7 次恢复与 815 个停滞窗口集中在 S4，平均里程也略高于 M0。S6 有效两对均时 1.38/1.39 s，未见误触发，不据此宣称等效。空间插件 0/4560 周期检出，本组不能评价其窄门收益。

只有 S1/S2 是同点镜像。左右均脱困，耗时相差约 2.62 s，未证明统计等价。左右汇总排除 S6，场景汇总含负对照。两地图、少量预设残差工况支持跨点复现，不能外推至任意探索目标。


正式点位与种子见 [V4C 清单](../analysis/v4c/frozen.json)。S1–S3 为 Corridor，S4–S6 为 Bookstore。S1/S2 共用同一起点及种子，检验左右符号；S3/S4 同时改变距离与偏角，不能作独立单因素归因。S4 三局 M3 恢复依次为 3、1、3。35 局 GID 37997/37997，最大 TF 间隔 0.20 s。

### 3.5.6 V5B 实时 SLAM 联合验证

V5A 四局只作联调。V5B 为 O12（12/8）与 J-DA（4/4）分别搭配 M0/M3。保留第二章探索器、600 s 墙钟限制与 ROI 评价链，启用实时 SLAM。主终点要求配准合格、探索末图 ROI ≥99% 且返航成功。下表保留原始分母及各阶段失败处理。

主终点与首次返航率分母为各组 18。探索结束 ROI 只含真实末图，G2 有 17 张，其余各 18 张。71 张均达标。72 张可用地图均配准通过，其中 1 张为失败末次有效图。墙钟含启动和清理及失败局，不含冷启动恢复和局间等待。

|组|组合|通过及首次返航|末图 ROI 均值 %|单局墙钟 s|观测恢复总数|发生恢复局数|
|---|---|---:|---:|---:|---:|---:|
|G1|O12 M0|18/18|99.9989|127.36|68|4|
|G2|O12 M3|17/18|99.9994|154.56|8|2|
|G3|J-DA M0|17/18|99.9996|172.18|36|1|
|G4|J-DA M3|18/18|99.9969|145.59|2|2|

下表取各组成功局均值。TV 按每个执行区间内部角速度绝对差求和除以对应段累计米数。死区为控制器非零联合死区指令占比的逐局均值。最后两列为全部可观察样本累计，包含超时局。停滞按同 UUID 内 20 s 净位移不足 0.2 m 的窗口并集，不能解释为完全静止时长。恢复为反馈计数逐 UUID 最大值求和，按开始阶段归属。

|阶段|组|里程 m|仿真 s|TV/m|死区 %|停滞 s|恢复|
|---|---|---:|---:|---:|---:|---:|---:|
|探索|G1|34.15|66.13|0.6235|0.068|0|68|
|探索|G2|36.81|67.29|0.6461|0.072|0|8|
|探索|G3|37.56|79.36|0.7264|0.617|25.72|1|
|探索|G4|35.17|76.82|0.7264|1.804|25.32|2|
|返航|G1|8.98|16.59|0.7712|0|0|0|
|返航|G2|8.01|15.29|0.8053|0.092|0|0|
|返航|G3|10.87|19.12|0.6458|0|512.52|35|
|返航|G4|12.46|22.02|0.6376|0.032|0|0|
|全程|G1|43.13|82.73|0.6516|0.049|0|68|
|全程|G2|44.82|82.58|0.6703|0.074|0|8|
|全程|G3|48.43|98.49|0.6975|0.485|538.24|36|
|全程|G4|47.63|98.84|0.6981|1.529|25.32|2|

**配对与交互**
同一区组先求差再取均值。连续效率指标只比较共同成功样本；四组交互为 (G4−G3)−(G2−G1)，在 16 个四方共同成功区组重算。与二组差值的样本不同。主终点保留 18 区组，交互 +11.11 个百分点，仅由两个不同区组各一次失败产生，不能据此宣称显著优势。

|对比|区组|探索 Δm / Δs|返航 Δm / Δs|全程 Δm / Δs|全程 ΔTV/m|
|---|---:|---:|---:|---:|---:|
|G2−G1|17|+3.106 / +1.998|−1.039 / −1.489|+2.067 / +0.509|+0.0234|
|G4−G3|17|−2.084 / −3.352|+1.918 / +3.341|−0.166 / −0.011|−0.0037|
|交互|16|−4.998 / −4.989|+3.164 / +5.123|−1.835 / +0.134|−0.0266|

G4 相对 G3 探索里程 12/17 改善，耗时 9/17 改善，中位耗时差 −0.09 s。全程 Bookstore 平均 +0.33 s，Corridor −0.40 s。不能把探索节省直接写成全程提速。恢复总数受 352012 单局 63 次、352069 单局 36 次主导，反馈恢复不是物理停滞次数。有效样本只有 6 个不同起点，配对重复不可等同独立场景，数值按描述性结果解释。

**双插件核查**
36 局 M3 合计 40,477 个进展评分周期，探索与返航 ENTER、HOLD、EXIT、抢占退出均为 0。352070 的 282 个停滞检测周期距目标 1.331 m 左右，超过 0.50 m 触发半径，故未进入。316/320 次相邻切换可直接验证代际前进；352002、352032 各有一个仅 0.02 s 或 0 s 的目标，扣除两端各 60 ms 后无可用评分，对应 4 次切换不可判定。未发现跨目标误触发，未覆盖激活期间的抢占。
空间插件在 G2 探索 853/15807、返航 246/3392，G4 探索 1041/15996、返航 516/5237 个评分周期检出窄通道。合计 19/36 局至少检出一次。检出只表示存在受评价的窄通道，无法单凭检出证明轨迹改变。

**两个失败样本**
- 352021，B2-R2、G2。13 个导航目标，末次有效图 ROI 100%，无正式探索结束事件。先出现 ALL_ENDPOINTS_BLOCKED，随后 NO_VERIFIED_ENDPOINT，约 20.13 s、39 轮等待后上层请求停止，未触发正常返航。调度器至 600.007 s 墙钟才记 WALL_TIMEOUT；不将等待时间作为导航时间。0 次恢复、0 条非零联合死区，未见脱困进入。直接故障点为上层端点验证耗尽，无法从单局推断控制器导致。
- 352069，C2-R3、G3。探索段 86.20 s，末图 ROI 100%。首次返航约 302 s 后 ABORTED，第二次在总墙钟上限取消。返航期间 35 次反馈恢复、512.52 s 停滞窗口并集。配对 G4 成功，仍不能归因于未实际触发的脱困项。
两局均不得补跑，缺少闭合事件的耗时、里程不填零。352069 已完成探索段的里程按两个边界累计里程差额外保留。


联合实验采用窗口双向 P95 ≤0.20 m，至少 4 个合格角点，最大三角形面积 ≥4 m²，占据到墙中位残差 ≤0.15 m。两场景均限制 100 次导航提交。完整 18 区组中每种组合在各顺位出现 4 或 5 次。9 次启动前失败不计入正式分母，恢复编号须按实际 run 关联。前 37 局与后 35 局的只读回读及恢复预算差异、15 条关机期 −6 记录见 [V5B 归档说明](../analysis/v5b/README.md)。714 个目标均有执行与反馈；87316 条指令全匹配，TF 9.975–10.014 Hz，最大间隔 0.42 s。

## 3.6 本章小结

改进 MPPI 的证据最强处是给定目标下的侧向残差脱困。候选回放说明为什么低速指令会被抵消，V3D 与 V3E 的对照说明为什么仅加强惩罚仍不足以持续转向。空间项在斜向窄门改善航向与横移，效果受通道几何、定位与离散采样影响。自主探索的目标切换与返航起点改变了局部控制的作用条件。实测支持可集成性与部分阶段收益，全程提速、两插件普遍协同及真实机器人上的泛化仍未得到证明。

## 附录 A · 论文作图与审计索引

仓库 [TOT-tu/tag_ch3_ws](https://github.com/TOT-tu/tag_ch3_ws) 的 main 分支，本机根目录 `/home/robot/tag_ch3_ws/`。下表以仓库根为基准。CSV、JSON 与阶段报告可远端读取，`runs/` 仅在本机。先用逐局表筛选，再用原件核对，不执行调度脚本。

|建议图|数据与取数方法|
|---|---|
|3-1 侧向残差几何|analysis/v2c/phases.csv 的 x、y、yaw、bearing_deg、goal_m，叠加同任务 goal。画车头、视线、目标朝向三支箭头，区分 β 与 δθ|
|3-2 T4/T6 停滞时序|analysis/v2c/ 下 speed.csv、feedback.csv、spin.csv、t4_curve.csv、t4.png；用相对发车仿真秒对齐，清图与 Spin 分色|
|3-3 候选抵消与权重|analysis/v3d/ 下 groups.csv、cycles.csv、diagnostic_contrasts.csv、weights.csv。绘正负贡献和 SG 后曲线，标 ±0.08；不可将 1210 帧当 1210 局|
|3-4 锁存与释放|analysis/v3e/results.json、analysis/v3f/results.json；原件 cycles.csv 依次为时刻、r、β、执行、历史指令数、导航、代际、低进展，recovery_events.csv 为时刻、状态、原因、方向、保持秒|
|3-5 喉部与门中误差|analysis/v2c/doors.csv、analysis/v3f/results.json 的 detections_map、analysis/v4b/episodes.csv 的 door_cm 与 angle_deg。throat.csv 是局部帧，先对齐 TF；用 y=2 截面和真实门中心|
|3-6 消融与横向对照|analysis/v4a/ 与 analysis/v4b/ 各自的 episodes.csv、summary.csv。按 task、seed 配对，散点覆盖均值，标出 M1 缺口；不要拼接两份逐局表|
|3-7 镜像与边界|analysis/v4c/ 下 frozen.json、precheck.json、episodes.csv、groups.csv、summary.json。按 task、repeat、seed 对齐。S4 画分种子 ENTER/EXIT，S6 仅画两对|
|3-8 联合闭环|analysis/v5b/ 下 plan.json、metrics.json、episodes.csv、summary.csv、pairs.csv、block_deltas.csv、observed_pairs.csv。按 block、phase、contrast 画探索与返航 Δs，零线区分方向，交互效应单列|
|3-9 两类失败|352021 使用末次有效图，352069 标探索结束、首次返航失败及取消。缺失段留空，停滞并集与反馈恢复分轴|

### 本地原件定位

- M0 取 `runs/baseline_v2b_formal/drive/<attempt>/`，以 docs/v2b/trials.csv、archive.json 核对 P2。M1–M3 取 `runs/v4a_ablation/m{1,2,3}/continuation/attempts/drive/<attempt>/drive/<episode>/`。M4/M5 根为 `runs/v4b_baselines/recovery01/{m4_dwb,m5_rpp}/`，后接相同 continuation 结构。按实际 attempt 解析，勿把失败尝试算作新种子。
- V3 依次在 `runs/v3d_t6_diag_r3/`、`runs/v3d_t6_verify/`、`runs/v3e_t6_verify/`、`runs/v3f_joint_smoke/` 下查找同编号正式成功入口。V4C 以 `runs/v4c/review/*.json` 的 folder 相对 runs/v4c 取数，HOLD 在 M3/attempts 单列。归档摘要见各阶段 archives.json、results.json 或 summary.json。
- V5B 在 `runs/v5_joint/formal/episodes/<run>/episode/`，对齐文件在 `runs/v5_joint/formal/derived/<run>/alignment.json`。地图在 metrics/full_map_artifacts/，边界与累计量取 metrics/episode_boundary_events.jsonl、episode_interval_metrics.json、episode_timeseries.csv。用 actions.json、timeline.jsonl 和 UUID 切分，不跨取消点连线。
- 单局先读 request.json、world_start_pose.json、alignment.json 与 tf.jsonl。按 tf_ns 排序、事件按 sim_ns 标注，位置取 map_base，处理重复戳、航向解缠与定位修正。上游 commands.jsonl 与 command_source.log 交叉核对；nav_diagnostic/navigate_feedback.jsonl 取恢复计数。地图像素按 YAML 原点与分辨率换算，PGM 行轴翻转。动态 SLAM 图与固定参考图不可直接按像素重叠。
- 完整性凭据见 [M0](v2b/archive.json)、[V4A](../analysis/v4a/archives.json)、[V4B](../analysis/v4b/results.json)、[V4C](../analysis/v4c/summary.json)、[V5B](../analysis/v5b/README.md)。大体积 ZIP 不随文档上传。

## 附录 B · 参数与版本核对

[原始导航配置](../src/tag_ch3_benchmark/config/navigation.yaml)、[定位](../src/tag_ch3_benchmark/config/amcl_localization.yaml)、[点位](../src/tag_ch3_benchmark/config/tasks.yaml)、[地图](../src/tag_ch3_benchmark/maps/)、[来源](sources.json)、[算法实现](../src/tag_ch3_mppi_critics/critics.cpp)。以下直接转录显式配置。未显式指定的默认值以冻结镜像为准。运行开关与控制器名以各局回读核查，DWB/RPP 专属字段按配置指纹核对。V5 的 SLAM 启动链与部署由 runs/v5_joint/frozen/SHA256SUMS 锁定，第二章来源 102252fca8d4741e646cf8907b3467b86d2636e1，具体差异见 [V5A](../analysis/v5a/README.md)。

| 文件 | SHA-256 |
| --- | --- |
| src/tag_ch3_benchmark/config/navigation.yaml | f1d5edf638534b9705b72746e1e8c9ef06092c614d3852a1fa5ee719a3c12237 |
| src/tag_ch3_benchmark/config/tasks.yaml | 0054f8deeebe71282863b6445c2b44f7aeccf38d5bd50222b2c18db7b41791d8 |
| src/tag_ch3_benchmark/config/amcl_localization.yaml | 72e03de45d8384a0231298354a31c15c281dd96e3b860abf298e8bde15c3ced0 |
| src/tag_ch3_benchmark/config/fastdds_udp.xml | f435c40db74803f71f6f4c0359f4cf135b2b2beda66264a097135e0d804752f2 |
| src/tag_ch3_benchmark/maps/bookstore_world.pgm | f0abd8ad83678ca8afa01730d1609ed0575ac86dd43ab39aa068df1c1af76b40 |
| src/tag_ch3_benchmark/maps/bookstore_world.yaml | 7081d0bfe6ad3cb4d19dcf03fd0604267030a59b6816398a6f09160ee12cbd4e |
| src/tag_ch3_benchmark/maps/corridor_world.pgm | d595342294f60f2147e39138470fd4bfa842c75b63a76760a830d94236277855 |
| src/tag_ch3_benchmark/maps/corridor_world.yaml | f47043ff399b15f5e986b9ad9f760c15d244878e792ef6107134880e96834159 |
| src/tag_ch3_mppi_critics/critics.cpp | 4f48346028607ee4c16164b6ff402746c729f269452ddbe08cdbbb33d19207cc |
| runs/v4a_ablation/m1/overlay/src/tag_ch3_benchmark/config/navigation.yaml | a7b836115a107ca68941f4fad49ca652823325631545cabfbcd683a00cb70e41 |
| runs/v4a_ablation/m2/overlay/src/tag_ch3_benchmark/config/navigation.yaml | 6d596a7d17758f5222c3d5efcd2bd93c9d3fda8fbe32849f238d0e30dd83436d |
| runs/v4a_ablation/m3/overlay/src/tag_ch3_benchmark/config/navigation.yaml | 1a34f5d09f5a0bf6610a783680a280392e1f9423b63a86dfcb828c6cc673a05f |

### M0

```yaml
plugin: nav2_mppi_controller::MPPIController
time_steps: 30
model_dt: 0.08
batch_size: 700
ax_max: 3.5
ax_min: -3.5
ay_max: 3.0
az_max: 4.2
vx_std: 0.2
vy_std: 0.2
wz_std: 0.6
vx_max: 0.75
vx_min: 0.0
vy_max: 0.5
wz_max: 3.2
iteration_count: 1
prune_distance: 1.7
transform_tolerance: 0.1
temperature: 0.3
gamma: 0.015
motion_model: DiffDrive
visualize: false
regenerate_noises: true
TrajectoryVisualizer:
  trajectory_step: 5
  time_step: 3
AckermannConstraints:
  min_turning_r: 0.2
critics:
- ConstraintCritic
- CostCritic
- GoalCritic
- GoalAngleCritic
- PathAlignCritic
- PathFollowCritic
- PathAngleCritic
- PreferForwardCritic
ConstraintCritic:
  enabled: true
  cost_power: 1
  cost_weight: 4.0
GoalCritic:
  enabled: true
  cost_power: 1
  cost_weight: 5.0
  threshold_to_consider: 1.4
GoalAngleCritic:
  enabled: true
  cost_power: 1
  cost_weight: 2.8
  threshold_to_consider: 0.5
PreferForwardCritic:
  enabled: true
  cost_power: 1
  cost_weight: 8.0
  threshold_to_consider: 2.0
CostCritic:
  enabled: true
  cost_power: 1
  cost_weight: 3.0
  critical_cost: 300.0
  consider_footprint: true
  collision_cost: 1000000.0
  near_goal_distance: 1.0
  trajectory_point_step: 2
PathAlignCritic:
  enabled: true
  cost_power: 1
  cost_weight: 8.0
  max_path_occupancy_ratio: 0.05
  trajectory_point_step: 4
  threshold_to_consider: 0.5
  offset_from_furthest: 20
  use_path_orientations: false
PathFollowCritic:
  enabled: true
  cost_power: 1
  cost_weight: 5.0
  offset_from_furthest: 5
  threshold_to_consider: 1.4
PathAngleCritic:
  enabled: true
  cost_power: 1
  cost_weight: 2.0
  offset_from_furthest: 4
  threshold_to_consider: 0.5
  max_angle_to_furthest: 1.0
  mode: 0
```

### M1 新增项

```yaml
AdaptiveClearanceCritic:
  cost_weight: 1.0
```

### M2 新增项

```yaml
ProgressRecoveryCritic:
  cost_weight: 4.0
```

### M3 新增项

```yaml
ProgressRecoveryCritic:
  cost_weight: 4.0
AdaptiveClearanceCritic:
  cost_weight: 1.0
```

### M4

```yaml
plugin: dwb_core::DWBLocalPlanner
debug_trajectory_details: true
min_vel_x: 0.0
min_vel_y: 0.0
max_vel_x: 0.75
max_vel_y: 0.0
max_vel_theta: 3.2
min_speed_xy: 0.0
max_speed_xy: 0.75
min_speed_theta: 0.05
acc_lim_x: 1.2
acc_lim_y: 0.0
acc_lim_theta: 1.5
decel_lim_x: -1.2
decel_lim_y: 0.0
decel_lim_theta: -1.8
vx_samples: 20
vy_samples: 5
vtheta_samples: 30
sim_time: 1.2
linear_granularity: 0.05
angular_granularity: 0.025
transform_tolerance: 0.2
xy_goal_tolerance: 0.15
trans_stopped_velocity: 0.05
short_circuit_trajectory_evaluation: true
stateful: true
critics:
- RotateToGoal
- Oscillation
- BaseObstacle
- GoalAlign
- PathAlign
- PathDist
- GoalDist
BaseObstacle.scale: 0.02
PathAlign.scale: 24.0
PathAlign.forward_point_distance: 0.1
GoalAlign.scale: 20.0
GoalAlign.forward_point_distance: 0.1
PathDist.scale: 24.0
GoalDist.scale: 20.0
RotateToGoal.scale: 64.0
RotateToGoal.slowing_factor: 8.0
RotateToGoal.lookahead_time: -1.0
publish_cost_grid_pc: true
```

### M5

```yaml
plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
desired_linear_vel: 0.75
allow_reversing: false
use_rotate_to_heading: true
rotate_to_heading_angular_vel: 3.2
max_angular_accel: 4.2
inflation_cost_scaling_factor: 8.0
cost_scaling_dist: 0.32
use_collision_detection: true
```
