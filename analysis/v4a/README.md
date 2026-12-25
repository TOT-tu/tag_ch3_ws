# V4A 核心消融
验收矩阵（初始 NOT_RUN）
- prepare 对照 V3F 冻结指纹、M0 原件及种子，三组仅切换插件。
- host/v3d.py 每组独立预检、6 次 PLAN_PASS、18 次唯一行驶，冷启动最多两次，异常保留 HOLD。
- 批后 audit 重算、参数回读、ZIP 解压哈希逐项一致；按组及任务汇总。
