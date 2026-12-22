# CH3-V2A 初始验收矩阵

|入口|输入及断言|初始状态|
|---|---|---|
|maps.py|两份 world、两局 SLAM 原件，哈希、门框断面、占据值、位姿变换、连续正净空、封门反例|NOT_RUN|
|plan.py|六任务各三次，种子及身份唯一，导航文件逐字节相同、篡改拒绝|NOT_RUN|
|run_p2p.py|两个模式，错误状态、空路径、错误终点、重复或未知终态均拦截，发布源不明保留未知|NOT_RUN|
|固定地图与 AMCL|实际生命周期、位姿、导航参数、六次 ComputePathToPose、动作及清理|NOT_RUN，须另行释放仿真资源|
|原生 MPPI 闭环|六任务各三次，真实终态、观测和统计|NOT_RUN|

## 本轮结果

- PASS。两套地图重新生成，移除跨仓 import 前后 9 个文件 SHA-256 相同。world 保守栅格净空 6/6 为正，SLAM 对照 4/6，详见 maps/audit.json。
- PASS。plan.py 输出 18 个独立任务。README 中 unittest 的 13 项离线断言及 persistent 生命周期自检通过。模拟依赖用于验证流程，不代替 ROS。
- NOT_RUN。真实启动与清理、AMCL 定位、动作服务与 GID 回读、六次无行驶规划及 18 次导航未执行。
- 配置保留原字节。amcl_localization.yaml 上游文件末尾含空白，按冻结要求不做格式化。
