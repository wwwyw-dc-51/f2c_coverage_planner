---
name: project-f2c-coverage-planner
description: ROS2 Fields2Cover 全覆盖路径规划 — v10.0 十全十美 | 21/21 PASS | 已结项冻结，不再自动更新
metadata: 
  node_type: memory
  type: project
  frozen: true
  lastVerified: 2026-07-25
---

> 📋 **速查卡**: 项目根目录 `CLAUDE.md` — 一键工作流、VM 命令、已知陷阱、测试基线

## 项目概述
ROS2 Humble + Fields2Cover 扫地机器人全覆盖路径规划。
- **开发目录**：`C:\Users\19015\Documents\f2c_coverage_planner\`
- **VM 类型**：VMware Workstation（另有 WSL2 环境，见 [[wsl2-f2c-setup]]）
- **VM IP**：`192.168.83.129` (主) / `192.168.83.130` (次) — DHCP 可能变动
- **VM 用户**：`dc`
- **VM ROS2 工作空间**：`~/f2c_coverage_planner/` (需 `source /opt/ros/humble/setup.bash`)
- **VM LD_LIBRARY_PATH**：需手动 `export LD_LIBRARY_PATH=~/f2c_coverage_planner/install/lib:~/f2c_coverage_planner/install/fields2cover/lib:~/f2c_coverage_planner/src/Fields2Cover/third_party/ortools-src/lib`
- **宿主机→VM**：ping 通 (<1ms)，scp 同步
- **WSL2 构建**：2026-07-24 跑通，Fields2Cover 从源码编译（非预编译），21/21 PASS，得分全面超越 VM 基线
- **GitHub**: `https://github.com/wwwyw-dc-51/f2c_coverage_planner`（已推送，master 分支）
- **最后更新**：2026-07-24 (WSL2 环境搭建 + 21/21 PASS + GitHub 交付)
- **当前版本**: v10.0 (commit `ea2cc43` on master)
- **项目状态**: ✅ **已交付完结** — ご主人様指示不再维护此项目
- **测试**: 74/74 gtest 通过 + batch **21/21 GATE PASS** (含 S7 工厂车间 100% 覆盖率)
- **管线**: PlannerCore only（C++），legacy 存档在 `legacy-dual-pipeline` 分支
- **Demo 对比**: 我们的优化版平均 ~99.9%，Demo 返璞归真版平均 ~82%（TSP 随机性大，每次结果不同）

## v9.11+ 核心改动 (2026-07-20)

| 改动 | 说明 |
|------|------|
| 🎯 边界补线距离感知 | `fillBoundaryGaps` skip 检查增加 `robot_half_width` 距离判断，贴边 swath 不再拦截补线 |
| 📐 robot_half_width 传参 | `generateSwathsForAllCells` 传入 `r_w*0.5` 替代硬编码 `0.0` |
| 📋 Skill 工作流规则 | f2c-coverage-planner skill 新增静态审查优先、改动最小化、测试纪律 |

## v9.11+ 2026-07-21 改动

| 改动 | 说明 |
|------|------|
| 🔍 v9.1 vs v9.11+ 全量对比 | 确认 v9.11+ 全面领先，S7 +17.9 分 |
| 🐛 足迹安全祖传 bug 确认 | FOOTPRINT_CLEARANCE 从 v9.1 就存在，v9.11+ 首次正确修复 |
| 🛡️ boundary_offset 安全网 | 参数校验 `boundary_offset >= robot_half_width`，当前参数无行为变化，未来参数变更时兜底 |
| 🔧 adjustSwathEndpointsAdaptive | 修复循环缩进 + 沿轨/垂轨区分逻辑，待接入调用链 |
| 🧹 死代码清理 | 移除废弃的 `generateSwathsForCell` |
| 🖼️ vis 修复 | cells +entry/exit, connections +path 坐标数组 |
| 🤖 robot 精确建模 | 矩形 footprint 90×80cm + 前部 φ45cm 清洁轮 ×2 |
| 📦 13 新场景 | 从新 demo workspace 复制 YAML，batch 扩展至 21 场景 |
| 🔀 管线分离 | PlannerCore only；旧双管线存档到 legacy-dual-pipeline 分支（GitHub） |
| 🔗 两轮安全合并 | Pass1: v9.11 顶点邻近+质心孔洞保护 + Pass2: x-span sweep 条带合并 |
| 🛡️ interior ring 安全网 | union 后检查 `Cell::size()>1`，含孔洞 cell 拒绝合并。**fix: mergeCellsWithSimilarDirection 原先漏了此检查导致 N3 98.1%** |
| 🧩 方案 1+2 混合分解 | 矩形孔洞走子矩形拆分，非矩形回退 difference。N3 98.1→99.97%，21/21 PASS |
| 👣 Codex footprint 安全 | physical_footprint.cpp + geometry_normalizer.cpp，编译 bug 已修，待 VM 编译测试 |
| 📊 全量 **21/21 PASS** | N3_dense 从 98.1% 修复至 99.97%（+mergeCellsWithSimilarDirection interior ring 检查 + UB 修复 union_result.size()==0 时不再访问 getGeometry(0)） |
| 🐛 mergeCellsWithSimilarDirection UB 修复 | `union_result.size() == 0` 时原代码错误访问 `getGeometry(0)` 导致 UB → 改为 `continue` 保留当前 cell |
| 📝 CLAUDE.md + 记忆双向同步 | 速查卡与记忆文件链接一致 |

## v9.12-stable — Codex 攻坚 (2026-07-23, tag `v9.12-stable`)

### 批次: batch_0723_0326 (最终版，127 文件)

| 场景 | 覆盖率 | 得分 | 重叠率 | 路径长 | 备注 |
|------|:------:|:----:|:-----:|:-----:|------|
| S1 | 100.00% | 97.5 | 6.2% | 355.4m | 最佳 |
| S2 | 100.00% | 92.1 | 16.0% | 513.0m | |
| S3 | 99.94% | 78.8 | 22.0% | 647.1m | |
| S4 | 100.00% | 92.2 | 18.8% | 58.1m | |
| S5 | 100.00% | 75.0 | 35.1% | 136.5m | |
| S6 | 100.00% | 75.3 | 21.7% | 116.1m | |
| **S7** | **100.00%** ✨ | **58.0** | **53.8%** | **896.9m** | **从 0% → 100%, hole_crossings=0** |
| S8 | 100.00% | 72.4 | 46.3% | 517.3m | |
| N1_ring | 100.00% | 75.4 | 28.8% | 370.5m | |
| N2_oblique | 99.78% | 69.2 | 23.4% | 3246.4m | 最大场景(2322m²) |
| **N3_dense** | 100.00% | **50.6** | **101.0%** | **546.1m** | 重叠从 116% 降至 101% |
| N4_wmixed | 100.00% | 70.1 | 37.7% | 805.0m | 重叠从 45.3% 降至 37.7% |
| N5_ucorr | 100.00% | 82.2 | 31.3% | 291.3m | |
| N6_llarge | 100.00% | 91.9 | 14.7% | 587.5m | 效率最佳 |
| N7_gate | 100.00% | 86.6 | 26.3% | 345.0m | |
| N8_ushape | 100.00% | 77.5 | 32.9% | 351.9m | |
| N9_wshelv | 100.00% | 64.1 | 46.4% | 650.4m | |
| N10_whoriz | 100.00% | 80.5 | 27.6% | 601.3m | |
| N11_whole | 100.00% | 76.0 | 32.2% | 714.3m | |
| N12_lware | 100.00% | 72.4 | 22.9% | 3135.0m | |
| N13_robs | 100.00% | 79.0 | 25.8% | 412.9m | |

**21/21 GATE PASS** 🎉

### Codex 核心修复

| 修复 | 文件 | 效果 |
|------|------|------|
| 🛡️ C-space 边界补线去重 | `boundary_filler.cpp` | 消除洞边界重复补线，N3 小回路 61→27，路径点 368→261 |
| 🔗 连接 JSON 增加实际路线 | `polygon_planner_node.cpp` | connections 保存 route_waypoints，1087 条连接全部含实际路径 |
| 📸 批测停止生成连接 PNG | `batch_test_v2.sh` | 减少绘图开销，连接数据保留在 data.json |
| 🐛 S7 "路径离开 C-space" | 多次迭代调试 | S7 从 `Planned path leaves C-space` → 100% 覆盖 |

### S7 工厂车间攻克过程

1. **旧版**: 0% 覆盖率，`Planned path leaves the C-space planning area` 循环失败
2. **S7_targeted**: 97.90% 修正覆盖率，51.0% 重叠率，得分 39.6
3. **S7_clean**: 100% 修正覆盖率，53.8% 重叠率，得分 57.8
4. **最终 (0326)**: 100% 覆盖率，53.8% 重叠率，得分 58.0，hole_crossings=0

### 已知待解决问题

1. **覆盖率口径混用**: 批测解析脚本可能将"修正后覆盖率"误解析为 `eval.coverage_rate`，可视化角标用修正值但图上仍有红点。需明确输出 raw/effective/unreachable/reachable_uncovered
2. **N3_dense 重叠 101%**: 虽从 116% 下降，仍是唯一重叠 >100% 的场景，需共线边界 swath 合并
3. **路径效率优化**: S7 路径长 896.9m 偏长，转弯 128 次偏多
4. **审计脚本误报**: `audit_test_report.py` 混用有效转弯与几何折点，YAML 映射不完整
| 🖼️ vis 修复 | `writeCoreVisualizationArtifact`: cells +entry/exit, connections +path 坐标数组 |
| 🤖 robot 精确建模 | 矩形 footprint 90×80cm + 前部 φ45cm 软质清洁轮 ×2，沿轨/垂轨方向区分 |
| 📦 13 新场景接入 | 从新 demo workspace 复制 13 个 YAML 到 test_polygons/，batch 扩展至 21 场景 |
| 🧪 batch 21 场景全量测试 | 运行中 (2026-07-21 14:00~)，含 ring/oblique/dense_shelves 等极端场景 |

## param-decouple 分支记录 (feat/param-decouple-0721)

- robot_width 拆分为 headland_reference_width + 物理 robot_width
- 所有 headland 计算切换到 headland_reference_width=0.75
- robot_width=0.90 仍导致 S6 FAIL → 隐藏依赖未识别
- 已回退 master，改动保留在分支

## FOOTPRINT_CLEARANCE 尝试记录 (2026-07-21)

### 尝试 1: step 9.6 接入 adjustSwathEndpointsAdaptive
- **做法**: 在 route 后处理阶段对每个 swath 做 adaptive 缩进
- **结果**: ❌ 覆盖率暴跌 (100%→80-90%)。沿轨方向 `robot_half_length=0.5625m` 把靠边界的 swath 端点全缩进了
- **教训**: route 后处理阶段不要缩进 swath 端点。端点缩进必须在 swath 生成阶段做

### 尝试 2: 接入 filterBoundarySwaths
- **做法**: 在 3 条 swath 生成路径中，fillBoundaryGaps 之前调用
- **结果**: ❌ S1 覆盖率 98.57%（回退后恢复 100%）。移除了贴边 swath 但 fillBoundaryGaps 补线位置不对
- **教训**: filterBoundarySwaths 改变了 swath 拓扑，需要更精确的 safe_dist 计算和补线协调

### 尝试 3: robot_half_width 传参修正 (r_w*0.5 → robot_width*0.5)
- **结果**: ❌ 无变化（当前 robot_width=0.75, r_w*0.5=0.45≈0.375？需重新核实）
- **当前回退**: fillBoundaryGaps 的 robot_half_width 参数回退到 r_w*0.5

### 已验证正确的改动
| 改动 | 状态 |
|------|:--:|
| boundary_offset >= robot_half_width 约束 | ✅ 安全网，8/8 PASS |
| adjustSwathEndpointsAdaptive 循环缩进+方向区分 | ✅ 函数增强完成，待正确接入 |
| generateSwathsForCell 死代码删除 | ✅ |
| generateSwathsForAllCells +robot_width 参数 | ✅ |
| vis cells/connections 修复 | ✅ C++ 端已修 |

## v9.8 核心改动 (2026-07-19)

| 改动 | 说明 |
|------|------|
| 🔫 C-space 退役 | `traversability_enabled` 默认 `false`，batch/run 脚本移除参数 |
| 🛡️ 安全门容差 | `path_sanity_check.hpp`：边界浮点 WARN 不阻断，真正越界 ERROR |
| 📐 Phase 4A | sweep alignment + adaptive headland + slant detection 从 legacy port 到 PlannerCore |
| 🕳️ 空隙分类器 | `classifyUncoveredGaps()` — 网格未覆盖点做连通分量+宽度分析，物理不可达空隙从分母扣除 |
| 📊 双覆盖率报告 | batch 报告同时显示原覆盖率和修正覆盖率 |
| 🖼️ 渲染修复 | 包围盒裁剪 + alpha 调高 + vis JSON 用 decomposition_cells |

## 项目结构 (v9.8)

```
src/yingshi_robot/
├── include/yingshi_robot/
│   ├── planner_params.hpp      (64行)  参数结构体 + 几何常量
│   ├── planner_config.hpp      (49行)  配置管理
│   ├── planner_core.hpp        (168行) PlannerCore (含 decomposition_cells)
│   ├── decomposer.hpp          (60行)  分解模块接口
│   ├── swath_generator.hpp     (74行)  Swath 生成接口 (+ Phase 4A 倾斜检测)
│   ├── boundary_filler.hpp     (96行)  边界补刀接口
│   ├── path_planner.hpp        (68行)  路径规划接口
│   ├── path_geometry.hpp       (61行)  路径几何工具
│   ├── path_sanity_check.hpp   (103行) 路径安全检查 (含边界容差)
│   ├── traversability.hpp      (48行)  可穿越性分析 (已退役，保留兼容)
│   └── artifact_sink.hpp       (69行)  平台临时目录接口
├── src/
│   ├── polygon_planner_node.cpp (4200+行) 主节点 (含 vis JSON 修复)
│   ├── planner_core.cpp         (508行)  PlannerCore (+ Phase 4A 优化)
│   ├── planner_config.cpp       (294行)  配置管理
│   ├── coverage_evaluator.hpp   (新增空隙分类器 classifyUncoveredGaps)
│   ├── decomposer.cpp           (531行)  扫描线分解
│   ├── swath_generator.cpp      (390行)  Swath 优化
│   ├── boundary_filler.cpp      (1302行) 边界补刀 + 孔洞检测/修复
│   ├── path_planner.cpp         (850行)  RDP 简化 + 掉头检测
│   └── traversability.cpp       (139行)  可穿越性分析 (已退役)
└── CMakeLists.txt
```

## 当前最佳配置

### 物理参数（2026-07-21 実測）
- **机器人主体**: 90cm(长) × 80cm(宽) 矩形
- **清洁轮**: 前部 × 2，φ45cm (R=22.5cm)，软质，圆心在短边上，两轮相切于中轴线
- **全宽**（含轮）: 90cm（轮子外缘 ±45cm）
- **全长**（含轮）: 112.5cm（主体 90 + 轮前伸 22.5）
- **轴对称**：左右对称，前后不对称（轮子只在前部）
- **footprint 建模**: 矩形 bounding box，半宽=45cm，半长前=56.25cm / 半长后=45cm
  - 沿轨方向 (robot_half_length): 保守取 0.5625m (含轮前伸)
  - 垂轨方向 (robot_half_width): 0.45m (含轮外缘)
- **当前代码参数** (尚未更新到新测量值):
  - robot_width = **0.75 m** (旧)
  - coverage_width = **0.90 m**
  - r_w = 0.873 (effective_width)
- **注意**: 当前 robot_width=0.75 是旧参数，实际全宽=0.90m。清洁宽度 coverage_width=0.90 恰好匹配
- turn_merge_distance = max(0.75, 1.05 × w_eff) = 0.91665 m
- min_turning_radius = 1.0 m

### 算法参数
mid_hl=0.20, no_hl=0.00, shrink=0.03, RDP=0.05, boundary=closed, turn=direct, sweep=true, merge=60°, swath_order_type=boustrophedon, eval_grid=true

### 评分公式
- 覆盖门控：G = clamp((c - 0.90) / 0.09, 0, 1)³
- 效率分 = 0.33×work_ratio + 0.27×distance + 0.15×turns + 0.15×overlap + 0.10×time
- 总分 = G × efficiency × 100
- 通过阈值：99%

## v9.11+ 8 场景基准 (2026-07-20, batch_0720_1720)

| 场景 | 覆盖率 | 得分 | 路径长 | 重叠率 |
|------|:------:|:----:|:-----:|:-----:|
| S1 矩形 20×15m | 100.00% | 97.2 | 368.7m | 7.8% |
| S2 L 形 | 100.00% | 91.9 | 536.1m | 14.9% |
| S3 含孔洞 | 99.98% | 80.1 | 640.2m | 17.1% |
| S4 窄走廊 | 100.00% | 89.2 | 60.2m | 29.1% |
| S5 不规则 | 100.00% | 80.8 | 135.8m | 24.1% |
| S6 多区域 | 100.00% | 72.4 | 140.3m | 31.2% |
| S7 工厂车间 | 99.20% | 80.1 | 713.4m | 20.8% |
| S8 缺口孔 | 100.00% | 83.4 | 444.2m | 23.9% |
| **平均** | **99.90%** | **84.4** | — | — |

> S7 找到物理不可达空隙，覆盖率从旧版 97.91% 提升至 98.07%。
> S7 cells 可视化：19 cells + 124 connections（修复前 1 cell + 0 connections）。
> gtest: 74/74 全部通过。

## 新 demo 参考 (2026-07-21, wxid_fbe57g7lvfvp11)

来源: `WeChat Files/wxid_fbe57g7lvfvp11/FileStorage/File/2026-07/f2c_demo_ws(1)/`

### 架构差异
| 维度 | 我们 (PlannerCore) | 新 demo |
|------|-------------------|---------|
| 前处理 | BoustrophedonDecomp | **自研凹分解**（直角凹点递归切分 + 孔洞边界分割 + S1b 小cell合并） |
| 后处理 | genRoute (Boustrophedon TSP) | genRoute (全局TSP)，经历 3 轮迭代 |
| swath 方向 | 全局优化 + 离群否决 | 逐 cell 最长边方向 |
| 参数 | ~10 个 | ~15 个 (min_hole_area/min_swath_length/min_cell_area/route_start_edge 等) |

### 可借鉴的 6 个优化方向
1. **凹分解** — 根洽 L/U 型切不开。`splitByLine` 绕开 f2c 的 `createLineUntilBorder` 缺陷
2. **孔洞边界分割** — "只切带洞块"防过度碎片
3. **S1b 小cell合并** — 保长边方向，5° 方向容差
4. **角度规范化 [0,π)** — 消除 180° 歧义，防止"统一角度但方向相反"
5. **最小外接矩形方向** — 比 longest edge 更鲁棒
6. **mid_hl 连接机制** — 防止 cell 间 Dubins 路径穿洞的关键

### 新场景 (13个)
已拷入 test_polygons/: ring, oblique_with_round_hole, dense_shelves, warehouse_mixed_shelves, u_corridor, l_shape_large, gate_shape, u_shape, warehouse_shelves, warehouse_horiz_shelves, warehouse_shelves_with_hole, large_warehouse, rect_multi_obstacles

## Cell 合并风险评估 (2026-07-21)

- **来源**: main-stable 分支 `8ac0700` sweep分解析带合并 + `7cdf9c6` union-find 合并
- **效果**: S7 从 20 cells → 2 cells，得分 +15.7。但 N2/N3/N4/N12 路径穿洞 FAIL
- **老板判断**: cell 合并当时就觉得有问题，效果还行先放着，新场景暴露穿洞后决定回滚
- **结论**: 已从 master 回滚。合并减少碎片的方向正确，但必须在路由层（visibility graph）修复穿洞后才能重新引入
- **关联**: [[feat/visibility-graph-path-planning]] — 可见图路由是 cell 合并的前置条件

## 分支说明 (2026-07-21)

| 分支 | 用途 | 状态 |
|------|------|:--:|
| `master` | 稳定基线 | ✅ v9.11 + vis修复 + 21场景batch |
| `main-stable` | v9.11+cell合并+可见图路由 | ⚠️ 有穿洞问题，保留供参考 |
| `feat/param-decouple-0721` | robot_width 参数解耦 | 🧪 实验性 |
| `feat/visibility-graph-path-planning` | 可见图路径规划 | 🔧 开发中 |

| 问题 | 状态 |
|------|:--:|
| FOOTPRINT_CLEARANCE — 边界补线忽略 robot_half_width | ✅ 距离感知 skip 已修复；filterBoundarySwaths/adjustSwathEndpointsAdaptive 接入待定 |
| robot 参数更新 — 新実測值 (90×80cm + φ45轮) 待录入配置 | 待办 |
| S7 窄长廊 (1m宽) 方向约束 — robot 宽 90cm 只能在走廊直走，不能横扫/掉头 | ✅ v9.12 已攻克(C-space 调整) |
| S7 98.07% — 复杂障碍物场景天花板，空隙分类器已排除物理不可达区域 | ✅ v9.12 已解决(100%覆盖) |
| S7 斜线路径 — cell 间 direct 直连产生对角线，考虑 Manhattan 路由 | 待优化(评分 58.0，路径长 896.9m 偏长) |
| ⚠️ Cell 合并 (sweep分解析带合并) — 减少碎片但引入穿洞风险 | **已回滚** |
| 双管线维护成本 — PlannerCore vs polygon_planner_node 两套管线 | 技术债 |
| CRLF 行尾 — batch_test_v2.sh 在 Windows 上 git 自动转 CRLF，VM bash 不兼容 | 已知，sed 修复 |
| cells/connections 可视化渲染异常 — `writeCoreVisualizationArtifact` 缺 entry/exit/path | ✅ 已修复 C++ 端 + Python 防御 |
| adjustSwathEndpointsAdaptive 接入点 — 不能在 route 后处理用（步 9.6 炸了覆盖），需在 swath 生成阶段接入 | 待接入 |
| filterBoundarySwaths 接入点 — 接入后 S1 覆盖率从 100%→95.91%，需重新设计接入方式 | 待设计 |
| F2C closestPointOnBorderTo — 可改进 adaptive：一步精确缩进替代固定步长循环 | 待探索 |

## 一键工作流

```bash
cd f2c_coverage_planner
bash scripts/sync_and_build.sh              # 仅同步+编译
bash scripts/sync_and_build.sh --test S1    # 单场景快速测试
bash scripts/sync_and_build.sh --batch      # 8场景全量基准
```

## GitHub
- **仓库**: `https://github.com/wwwyw-dc-51/f2c_coverage_planner`
- **Remote**: `origin` → `https://github.com/wwwyw-dc-51/f2c_coverage_planner.git`（PAT 认证）
- **用户**: wwwyw-dc-51 / 1901533086@qq.com

## VM Demo 工作空间

- **路径**: `~/f2c_demo_ws/`
- **包名**: `yingshi_demo`（二进制：`polygon_planner_demo`）
- **编译**: 依赖我们的 Fields2Cover 安装路径和 or-tools 库
- **RViz 脚本** (2026-07-22 修复):
  - 原版 `run_f2c_rviz_demo.sh` 有 4 个 bug：WORKSPACE_DIR 路径少算、RVIZ_CONFIG 包名错、LD_LIBRARY_PATH 缺 or-tools、ros2 run 包名错
  - 修复后一条龙：planner + RViz + 自动发图
- **参数**: `robot_width:=0.75 coverage_width:=0.90 min_hole_area:=0.0 route_planning_time_s:=5 min_cell_area:=5.0 decomposition_mode:=custom`
- **特点**: 使用 F2C 原生 RoutePlannerBase (TSP)，每次路径不同（随机性强）
- **对比**: 我们 greedy 贪心排序确定性强，demo TSP 随机性大
