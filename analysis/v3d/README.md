# CH3-V3D T6-R1
核验矩阵
- 诊断用原生控制器派生类仅记录同次调用结果，权重 1 回放与返回控制量核对。700 条逐周期计数、改善组与其他组权重和为 1。
- 各配置按同输入比较。稳定的一步突破按至少 90% 触发帧滤波后沿目标方向达到 0.08 rad/s 判断，并另报连续滤波历史递推结果。检查危险样本权重和预测运动安全，不以单步回放代替真实闭环。
- 独立预检和六项只规划，诊断与验证各最多一次 T6-R1，清理、参数、指标和归档校验。

## 诊断层准入记录

首次 T1 规划前 HOLD，诊断控制器与 Critic 同库提前依赖 libmppi_critics.so，控制器创建后原生 ConstraintCritic 工厂不可用。无目标，benchmark 退出 0，进程组 empty，容器已删除。独立 loader 重现原故障；拆库后按真实顺序加载控制器及全部十个插件通过。保留原件，不覆盖。断网编译并发 2，原有离线测试通过。

以 c993cf7 为底本，load/fix 仅用于独立插件副本，load/loader.cpp 单独验证加载顺序。diagnostic.diff 相对 V3C 运行副本。诊断类原样返回基类输出，仅读取一次迭代中优化器持有的 costs 和返回控制量，作用域在同线程单次 computeVelocityCommands 内。原生八项先评分，随后记录独立 GoalAngle 对照、脱困项、通过安全筛查与改善条件的标志；最终成本含空间项和控制噪声代价。按温度 0.3 重建 softmax，检查偏移 1 和九点 SG 滤波。依据 [Nav2 1.3.13 optimizer.cpp](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_mppi_controller/src/optimizer.cpp) 和冻结镜像 tools/utils.hpp。扫描保持原候选与状态不变，递推仅替换滤波器历史，不模拟下一帧的采样与运动反馈。

### 启动前检查点
IN_PROGRESS。断网复现及修复后的插件顺序加载 PASS，CTest PASS。扫描脚本通过对称正负转向合成数据检查（初始测试夹具分隔符错误已纠正）。真实诊断、权重选择和验证 NOT_RUN，等待准入恢复授权。合成数据不用于选权。

### 受控恢复记录
[CH3_V3D_DIAG_R2_T1_R1](startup_hold.json) 保留 HOLD。真实环境已加载十项 Critic 并完成 MPPI 配置。smoother_server/change_state 回包超时，Persistent GetState 0/180 通过。未发送规划、导航目标。SIGINT、SIGTERM 后 lifecycle_manager_navigation 仍存活，PID 253 经 PIDFD SIGKILL 清空。benchmark 退出 -15，empty=true，容器已移除，保留 CLEANUP_FAILED。没有用于标定的真实候选。

### 第二次启动前恢复
[R3 证据摘要](startup_r3.json)。仅变更独立编号，动态库、观察器及配置保持一致。T1 和 T2 分别返回 558 和 199 个路径点，终点偏移均为 0 m。T3 的 map_server/get_state 请求失败，定位管理器中止，随后 global_costmap 等待 TF 超时。未发送 T3 规划或导航目标。退出 0，进程组为空，容器已移除。保留 T3 HOLD 与前两项同指纹回执。未运行真实行驶。
