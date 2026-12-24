# CH3-V3E T6-R1

|验收入口|输入与断言|初始状态|
|---|---|---|
|ProgressRecoveryCritic::score|未停滞零增量，进入后死区低于一半和转动仍保持，方向锁存|NOT_RUN|
|History / score|角度、内外径、12 s、无安全候选、接管、断流、跳变、换目标均停止评分且清历史|NOT_RUN|
|pluginlib / CTest|原有回归与双插件 700×30 联合 P95 < 5 ms|NOT_RUN|
|host/v3d.py|独立指纹预检，6 项规划，一次 T6-R1，事件与控制对齐，TF、GID、清理及 ZIP 回读|NOT_RUN|

## 最终结果 COMPLETE

以上各项均 PASS。基于 80e3ff4，V3D 验证覆盖层复制到独立 runs/v3e_t6_verify，唯一清单差异为 CH3_V3E_VERIFY 编号前缀，重新独立编译动态库。navigation.yaml 逐字节一致，实际 params.json 与 V3D 完全相同，脱困权重 4，原生八项和空间项不变。真实 RMW 实现未独立查询。断网 Jazzy Release 构建，sequential、-j2、测试 -UNDEBUG。CTest scoring 1/1，双插件 700×30 预热 20、测量 200 次，中位 0.661 ms、P95 0.694 ms、最大 0.778 ms。宿主机离线测试 9/9。

### 启动与审计

T1–T5 规划通过。T6 首次 map_server/change_state 回包超时，180 s 初始准入失败。无规划、导航或 START_ATTEMPT。原记录保留 HOLD、CLEANUP_FAILED。benchmark 受控 SIGTERM 返回 -15，残余进程经 PIDFD 清空，empty=true，容器已删除。image_bridge 收到关机信号后约 25 ms 报发布器失效，旧门禁对任意 FATAL 报 NOT_COLD。宿主机仅对生命周期超时后同一 image_bridge 已收到退出信号再报该特定错误作区分，其他 FATAL 仍拦截。原 continuation 不动，resumed 复核前五项，T6_P2 规划通过。总计 6/6，同指纹仅一次 T6-R1 行驶，无行驶重试。

### 同种子 730061 对比

|方法|仿真 s|导航墙钟 s|里程 m|净空下界 m|死区|20 s 重叠停滞窗|恢复|反转|
|---|---|---|---|---|---|---|---|---|
|V2B|92.73|121.51|3.072|0.1081|84.68%|644|5|4|
|V3D|93.02|125.56|3.158|0.1083|57.16%|644|5|44|
|V3E|22.01|29.89|3.041|0.1082|8.29%|0|0|4|

发车后 11.34 s 进入 STALL_LATERAL，锁定正转。保持 8.25 s，19.59 s 时半径 0.2633 m、方位偏差 19.93° 触发 ALIGNED，2.42 s 后到达。一次 ENTER、147 次 GEOMETRY_PENDING、一次 FOLLOW_PAUSED（保留方向、暂停评分）、一次 EXIT。373 次评分入口有 354 个不同时间戳，保留重复采样；148 次实际加分，103600 条候选通过当前安全筛查，60802 条改善。位置误差 0.0884 m、朝向误差 0.0918 rad，均在容差内，但大于 V3D。单种子配对不能证明泛化或安全优势。位置与净空依赖定位估计。

TF 10 Hz，最大间隔 0.12 s，374/374 条指令归属 controller_server，无丢失或序列空洞。五节点持久准入通过，三个进程组均退出 0 且清空。resumed/drive.zip 解压逐项回读 47/47。用 python3 -B analysis/v3e/audit.py 从本机原件复核；results.json 和 drive.sha256 为摘要与清单。未开展其他行驶或批量实验。
