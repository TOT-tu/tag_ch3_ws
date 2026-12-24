# 原生 MPPI 独立批次

|入口|输入和断言|执行前|
|---|---|---|
|command_source、smoke.sh|断网双发布者匹配、首条归属、两端序列覆盖|NOT_RUN|
|Client.action → evaluate|600 s 超时，确认取消 UUID 与状态；拒绝不确定终态|NOT_RUN|
|Track.record|1–3 s 抖动留证，倒退和达到 3 s 拒绝|NOT_RUN|
|metrics|历史冒烟只读重算，缺帧、重复、非有限值及证据损坏检查|NOT_RUN|
|runner、ch3_batch|冲突、科学失败继续、工程异常停止、归档解压回读|NOT_RUN|
|冻结版本 check、六次 probe、18 次 drive|独立目录、同一指纹、真实运行|NOT_RUN，等待授权|

## 开跑前与分阶段执行

仅在对应阶段获批后执行。仓库根目录使用 robot 桌面会话，先核对磁盘、镜像、Git 与独占条件，按 CH3_BUILD_AND_RUNTIME.md 构建观察器。旧 runs/probe 和 runs/drive 不再作为准入或样本来源。正式工作目录固定为 runs/baseline_v2b。任务标签可重复，批次路径和版本指纹必须一起引用。

```bash
s=src/tag_ch3_benchmark/scripts
mkdir -p runs/baseline_v2b
# 第一阶段自动 check 和六次规划，不会行驶
nohup python3 -Bu "$s/ch3_batch.py" probe --authorized >>runs/baseline_v2b/launcher.log 2>&1 </dev/null &
echo $!
cat runs/baseline_v2b/batch_status.json
# 仅在第一阶段完成、审阅并单独授权后执行以下第二阶段
nohup python3 -Bu "$s/ch3_batch.py" drive --authorized >>runs/baseline_v2b/launcher.log 2>&1 </dev/null &
echo $!
```

第二阶段刷新 check，校验相同代码与二进制下的六份规划回执，按 R1–R3 各 T1–T6 顺序串行执行。目录独占，禁止并发手工启动单局。每阶段只允许一次。低频查看 batch_status.json、probe.log 或 drive.log 和 launcher.log。失联时结合 PID 核实，状态停留 RUNNING 不代表进程仍存活。HOLD 或异常退出仅保留现场并报告，禁止自行删除、换号或补跑。600 秒导航墙钟上限不变。只有取消响应成功、对应 UUID、终态 CANCELED 和状态话题一致的超时可继续。ABORTED 同样要求证据完整。参数、身份、清理、数据丢失、归档等异常均暂停。UNKNOWN 如实记录，不补填。

每局 runner 退出后才读取原件并写 metrics.json。结束时逐局重算，生成 drive/summary.json、drive/SHA256SUMS 和独立 drive.zip，解压到临时目录逐文件比对。ZIP 的 SHA-256 见 batch_status.json。压缩包只含 drive 树，规划回执和调度日志保留在批次目录。原始运行目录不得进入 Git。

## 指标解释

- 航行时间取 START_ATTEMPT 至 NAV_END，sim_s 是仿真秒，nav_wall_s 是单调墙钟秒。session_wall_s 覆盖容器内会话，runner_wall_s 含宿主启动清理。成功率按全部有可信终态的批次样本计算。
- 使用 map 帧 TF 定位估计，航行段折线里程，终点欧氏误差和绝对最短角差。tf_hz 只计定时行，间隔取变换戳。到达 1 s 的间隔计数，3 s 或回退拒绝。相同戳事件不当作新采样。定位陈旧达 1 s 仍不能发车。
- 最小净空为采样位置到非自由栅格中心的最近距离扣半格对角与含 padding 外接半径的保守下界。负值不能直接判定碰撞。T2/T3 按实际穿过的 y=1.94–2.06 m 截面自由区间估计平均绝对偏心，未穿越或非门任务用 null 并报告样本数。不是世界真值。
- 20 s 滑窗取首个达到 20 s 且不足 20.2 s 的终点，净位移小于 0.2 m 计停滞。重叠窗口不代表独立事件。总窗数为零表示无观察机会。恢复次数取导航反馈报告的最大值。
- 对 Python 上游指令全序列计算非零联合死区比例，角速度绝对值达到 0.08 rad/s 的符号切换次数和相邻速度差的绝对值总和（平滑性代理，随样本量变化）。跨通道按发布戳、序号、线角速度匹配，按 GID 查序列空洞。覆盖率以 Python 条数为分母，归属率以 C++ 条数为分母。两端共同丢失的首尾不能仅靠匹配证明。
- 离线复算使用 python3 -B src/tag_ch3_benchmark/scripts/metrics.py 原件目录 新输出路径。拒绝覆盖，旧 T1 可用于诊断，不能混入新批。

## 离线验收记录

- PASS：unittest discover 30 项，含模拟生产入口取消闭合、异常拒绝、TF 分级、进程名、调度顺延及损坏归档。Persistent 自检通过。调度测试使用模拟运行依赖，未执行真实批次。
- PASS：隔离编译后断网 Jazzy DDS 双发布者 100/100 跨渠道匹配。首次测试仅等发布端连接就发送，未等观察器就绪，C++ 收到零条。改为与正式入口一致的就绪条件后复测通过。真实 Nav2 高频场景待验证。
- PASS：历史 T1 只读回放，249 条对 237 条，检出缺失 12 条与 UNKNOWN 1 条。首版离线验证将观察器字符串状态当作数字，已按实际状态字段修复。旧样本不合新批覆盖要求。
- NOT_RUN：新版 check、六组真实 probe、真实 18 局和完整实测批归档。未授权。
