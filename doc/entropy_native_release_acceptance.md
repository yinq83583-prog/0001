# 熵物局 Z1 · 原生版本验收记录（2026-12-29）

保留实际 CI 验收摘录，避免测试构件过期以及下载标签同名混淆。所有记录为 Windows x64 CI 软件 OpenGL/Mesa 环境，不等同于 Intel UHD 630 或实体打印实测。完整测试档案不需整包复制。

## Build 232 — 第一份跨对象真实支撑工程/曝光验收
- Commit: 47c801b898bcefa2403eada48f06a82265dedb72
- Run: 52393036315; 主 job 162062412629，终态 success。
- Native: All tests passed (38608 assertions in 111 test cases)；脚本 249 强制 GUI 门；PASS four GUI transitions with two plates and SLA STL import and LCD export。
- Selected actual GUI evidence:
  - Workspace smoke: actual cross-model miniature candidate review identified two real instances and drew three native members without writing supports
  - Workspace smoke: actual cross-model support add saved two identities and native exposure geometry, undo restored original plate
- 熵物局 Z1 Build 232 · Windows x64 · 便携版: https://github.com/yinq83583-prog/0001/actions/runs/52393036315/artifacts/18090484753
- 熵物局 Z1 Build 232 · Windows x64 · 安装版: https://github.com/yinq83583-prog/0001/actions/runs/52393036315/artifacts/18092527242
- Above package expiry 2027-03-28 21:50:38 UTC; test artifact 18090189608 expires 2027-01-02 22:05:45 UTC (Beijing 2027-01-03 06:05:45). Exact matching head SHA, expired=false as checked.
- Native test artifact: https://github.com/yinq83583-prog/0001/actions/runs/52393036315/artifacts/18090189608

## Build 242 — 原始标准、锥形及细针支撑柱样式
- Commit: db4028697fc958d0a57fe5292cd958c5746c3c19
- Run: 52439184952; 主 job 162217906612, all final success/skipped, cache save/drop/post/checkout success.
- Native: All tests passed (45481 assertions in 119 test cases); 259 GUI gates; PASS four GUI transitions with two plates and SLA STL import and LCD export.
- Selected actual GUI evidence: Workspace smoke: actual native tapered and fine needle shaft styles used the physical contact radius and each undo restored nominal shaft
- 熵物局 Z1 Build 242 · Windows x64 · 便携版: https://github.com/yinq83583-prog/0001/actions/runs/52439184952/artifacts/18112696177
- 熵物局 Z1 Build 242 · Windows x64 · 安装版: https://github.com/yinq83583-prog/0001/actions/runs/52439184952/artifacts/18112631330
- Above package expiry 2027-03-29 03:13:02 UTC; test artifact 18111776402 expires 2027-01-03 03:36:48 UTC. Exact matching head SHA, expired=false as checked.
- Native test artifact: https://github.com/yinq83583-prog/0001/actions/runs/52439184952/artifacts/18111776402



## Build 243 — 实际扩大连接段和真实模型/支撑碰撞正负例
- Commit: 8c2e86c42a185d715a1b41eba2d51e24c1df3b00
- Run 52453998057, main job 162266820854. All final jobs success/justified skipped; cache save/drop/post/checkout success. Native: All tests passed (45521 assertions in 120 test cases); 261 GUI gates, all previous gates retained; actual PASS four GUI transitions with two plates and SLA STL import and LCD export.
- Actual GUI evidence: Workspace smoke: actual expanded connector colliding with real model was rejected and undo cleared its request
- Actual GUI evidence: Workspace smoke: actual enlarged upper and lower native connecting diameters passed component clearance and undo restored original taper
- 熵物局 Z1 Build 243 · Windows x64 · 便携版: https://github.com/yinq83583-prog/0001/actions/runs/52453998057/artifacts/18118725120
- 熵物局 Z1 Build 243 · Windows x64 · 安装版: https://github.com/yinq83583-prog/0001/actions/runs/52453998057/artifacts/18118395818
- Above package expiry 2027-03-29 05:07:52 UTC; test 18116494549 expires 2027-01-03 05:24:52 UTC. Exact matching head, expired=false. Still no Intel UHD630 or physical printing acceptance.
- Native test artifact: https://github.com/yinq83583-prog/0001/actions/runs/52453998057/artifacts/18116494549
