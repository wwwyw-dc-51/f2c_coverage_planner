/**
 * @file swath_generator.cpp
 * @brief Swath 生成模块实现 — 角度优化、端点调整、斜边检测、几何变换
 *
 * 从 polygon_planner_node.cpp 提取，属于模块化重构 Step 3。
 */

#include "yingshi_robot/swath_generator.hpp"
#include "yingshi_robot/decomposer.hpp"
#include "yingshi_robot/boundary_filler.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace yingshi {

namespace {

std::vector<double> findSwathHoleIntersections(
    const f2c::types::Point& start,
    const f2c::types::Point& end,
    const std::vector<f2c::types::LinearRing>& hole_rings)
{
    constexpr double kTolerance = 1e-8;
    std::vector<double> parameters;
    const double sx = start.getX();
    const double sy = start.getY();
    const double dx = end.getX() - sx;
    const double dy = end.getY() - sy;
    if (std::hypot(dx, dy) <= kTolerance) return parameters;

    for (const auto& ring : hole_rings) {
        for (size_t edge = 0; edge + 1 < ring.size(); ++edge) {
            const double ax = ring.getGeometry(edge).getX();
            const double ay = ring.getGeometry(edge).getY();
            const double bx = ring.getGeometry(edge + 1).getX();
            const double by = ring.getGeometry(edge + 1).getY();
            const double edge_dx = bx - ax;
            const double edge_dy = by - ay;
            const double denominator = dx * edge_dy - dy * edge_dx;
            if (std::abs(denominator) <= kTolerance) continue;

            const double t = ((ax - sx) * edge_dy -
                              (ay - sy) * edge_dx) / denominator;
            const double u = ((ax - sx) * dy -
                              (ay - sy) * dx) / denominator;
            if (t > kTolerance && t < 1.0 - kTolerance &&
                u >= -kTolerance && u <= 1.0 + kTolerance) {
                parameters.push_back(t);
            }
        }
    }

    std::sort(parameters.begin(), parameters.end());
    parameters.erase(
        std::unique(
            parameters.begin(), parameters.end(),
            [kTolerance](double lhs, double rhs) {
                return std::abs(lhs - rhs) <= kTolerance;
            }),
        parameters.end());
    return parameters;
}

f2c::types::Swath makeSwathSegment(
    const f2c::types::Swath& source,
    double start_t,
    double end_t)
{
    const auto start = source.startPoint();
    const auto end = source.endPoint();
    const double x0 = start.getX() + start_t * (end.getX() - start.getX());
    const double y0 = start.getY() + start_t * (end.getY() - start.getY());
    const double x1 = start.getX() + end_t * (end.getX() - start.getX());
    const double y1 = start.getY() + end_t * (end.getY() - start.getY());

    auto result = source.clone();
    f2c::types::LineString path;
    path.addPoint(f2c::types::Point(x0, y0));
    path.addPoint(f2c::types::Point(x1, y1));
    result.setPath(path);
    return result;
}

}  // namespace


// ========== Swath 长度计算 ==========
double swathLength(const f2c::types::Swath& swath)
{
    const auto start_point = swath.startPoint();
    const auto end_point = swath.endPoint();
    const double dx = end_point.getX() - start_point.getX();
    const double dy = end_point.getY() - start_point.getY();
    return std::sqrt(dx * dx + dy * dy);
}

// ========== 过滤短 Swaths ==========
f2c::types::Swaths filterShortSwaths(
    const f2c::types::Swaths& swaths,
    double min_length,
    size_t& removed_count)
{
    removed_count = 0;
    if (min_length <= 0.0) {
        return swaths;
    }

    f2c::types::Swaths filtered_swaths;
    for (size_t i = 0; i < swaths.size(); ++i) {
        const auto& swath = swaths.at(i);
        const double length = swathLength(swath);
        if (length < min_length) {
            ++removed_count;
            continue;
        }
        filtered_swaths.push_back(swath);
    }

    return filtered_swaths;
}

// ========== 双向 Swath 端点调整 ==========
// distance > 0：端点向中心收缩（闭合边界安全模式，留转向空间）
// distance < 0：端点向外延伸（开放边界覆盖模式，牺牲重叠换覆盖率）
// distance = 0：不调整，保持原样
f2c::types::Swath adjustSwathEndpoints(
    const f2c::types::Swath& swath,
    double distance)
{
    if (distance == 0.0) {
        return swath;
    }

    f2c::types::Point start_point = swath.startPoint();
    f2c::types::Point end_point = swath.endPoint();

    double dx = end_point.getX() - start_point.getX();
    double dy = end_point.getY() - start_point.getY();
    double length = std::sqrt(dx * dx + dy * dy);

    double abs_distance = std::abs(distance);
    if (length <= 2.0 * abs_distance) {
        return swath;  // swath 太短，不做调整
    }

    double unit_dx = dx / length;
    double unit_dy = dy / length;

    f2c::types::Point new_start(
        start_point.getX() + distance * unit_dx,
        start_point.getY() + distance * unit_dy
    );
    f2c::types::Point new_end(
        end_point.getX() - distance * unit_dx,
        end_point.getY() - distance * unit_dy
    );

    f2c::types::LineString new_path(new_start, new_end);
    f2c::types::Swath adjusted_swath(new_path, swath.getWidth(), swath.getId(), swath.getType());

    return adjusted_swath;
}

size_t clipSwathsCrossingHoles(
    f2c::types::SwathsByCells& swaths_by_cells,
    const std::vector<f2c::types::LinearRing>& hole_rings,
    double min_swath_length)
{
    if (hole_rings.empty()) return 0;

    const double minimum_piece_length =
        std::max(0.0, min_swath_length) * 0.5;
    size_t clipped_count = 0;
    f2c::types::SwathsByCells clipped_by_cells;
    for (size_t cell_index = 0;
         cell_index < swaths_by_cells.size(); ++cell_index) {
        const auto source_swaths = swaths_by_cells.at(cell_index);
        std::vector<f2c::types::Swaths> cell_groups;
        bool cell_was_split = false;
        for (size_t swath_index = 0;
             swath_index < source_swaths.size(); ++swath_index) {
            const auto& source = source_swaths.at(swath_index);
            const auto start = source.startPoint();
            const auto end = source.endPoint();
            if (!segmentCrossesHole(
                    start.getX(), start.getY(), end.getX(), end.getY(),
                    hole_rings, 50)) {
                f2c::types::Swaths group;
                group.push_back(source);
                cell_groups.push_back(group);
                continue;
            }

            const auto intersections =
                findSwathHoleIntersections(start, end, hole_rings);
            if (intersections.size() < 2) {
                // 交叉检测与精确求交不一致时保留原 swath，交给后续安全门拒绝。
                f2c::types::Swaths group;
                group.push_back(source);
                cell_groups.push_back(group);
                continue;
            }

            f2c::types::Swaths split_groups;
            double previous_t = 0.0;
            for (const double intersection_t : intersections) {
                const double midpoint =
                    0.5 * (previous_t + intersection_t);
                const double mx = start.getX() +
                    midpoint * (end.getX() - start.getX());
                const double my = start.getY() +
                    midpoint * (end.getY() - start.getY());
                if (!pointInAnyHole(mx, my, hole_rings)) {
                    const auto piece = makeSwathSegment(
                        source, previous_t, intersection_t);
                    if (swathLength(piece) >= minimum_piece_length) {
                        split_groups.push_back(piece);
                    }
                }
                previous_t = intersection_t;
            }

            if (previous_t < 1.0) {
                const double midpoint = 0.5 * (previous_t + 1.0);
                const double mx = start.getX() +
                    midpoint * (end.getX() - start.getX());
                const double my = start.getY() +
                    midpoint * (end.getY() - start.getY());
                if (!pointInAnyHole(mx, my, hole_rings)) {
                    const auto piece = makeSwathSegment(
                        source, previous_t, 1.0);
                    if (swathLength(piece) >= minimum_piece_length) {
                        split_groups.push_back(piece);
                    }
                }
            }
            for (const auto& piece : split_groups) {
                f2c::types::Swaths group;
                group.push_back(piece);
                cell_groups.push_back(group);
            }
            cell_was_split = true;
            ++clipped_count;
        }
        if (!cell_was_split) {
            clipped_by_cells.push_back(source_swaths);
        } else {
            // 裁剪出的两段不能留在同一个组内，否则组内直连会重新穿过孔洞。
            for (const auto& group : cell_groups) {
                clipped_by_cells.push_back(group);
            }
        }
    }
    swaths_by_cells = clipped_by_cells;
    return clipped_count;
}

// ========== 计算多边形主方向 ==========
// 委托给 decomposer 模块的 computeCellMainDirection（逻辑完全一致）

// ========== 旋转 Cell（绕原点）==========
f2c::types::Cell rotateCell(const f2c::types::Cell& cell, double angle)
{
    double c = std::cos(angle), s = std::sin(angle);
    f2c::types::Cell result;

    // 旋转外环
    f2c::types::LinearRing rotated_ext;
    const auto& ext = cell.getExteriorRing();
    for (size_t i = 0; i < ext.size(); ++i) {
        double x = ext.getGeometry(i).getX();
        double y = ext.getGeometry(i).getY();
        rotated_ext.addPoint(f2c::types::Point(c*x - s*y, s*x + c*y));
    }
    result.addRing(rotated_ext);

    // 旋转内环（孔洞）
    for (size_t hi = 0; hi + 1 < cell.size(); ++hi) {
        f2c::types::LinearRing rotated_int;
        const auto& ir = cell.getInteriorRing(hi);
        for (size_t i = 0; i < ir.size(); ++i) {
            double x = ir.getGeometry(i).getX();
            double y = ir.getGeometry(i).getY();
            rotated_int.addPoint(f2c::types::Point(c*x - s*y, s*x + c*y));
        }
        result.addRing(rotated_int);
    }
    return result;
}

// ========== 旋转 Swath（绕原点）==========

// ========== 检测斜边并返回最佳 swath 角度 ==========
// 场景：sweep 分解产生水平条带，若 cell 贴着斜边界（如 notched L 形斜边），
// 水平 swath 会在斜边末端形成三角缝隙。此处检测 cell 是否贴近斜边界，
// 若是则返回斜边方向作为 swath 角度，使 swath 平行于斜边以减少末端三角。
double detectSlantedBoundaryAngle(
    const f2c::types::Cell& cell,
    const f2c::types::Cell& full_polygon,
    double default_angle,
    double cov_width)
{
    const auto& cell_ring = cell.getExteriorRing();
    const auto& poly_ring = full_polygon.getExteriorRing();
    if (cell_ring.size() < 3 || poly_ring.size() < 4) return default_angle;

    // ── 收集 cell 顶点，计算 bbox ──
    std::vector<std::pair<double,double>> cpts;
    double c_min_x=1e9, c_max_x=-1e9, c_min_y=1e9, c_max_y=-1e9;
    for (size_t i = 0; i + 1 < cell_ring.size(); ++i) {
        double cx = cell_ring.getGeometry(i).getX();
        double cy = cell_ring.getGeometry(i).getY();
        cpts.push_back({cx, cy});
        if (cx < c_min_x) c_min_x = cx;
        if (cx > c_max_x) c_max_x = cx;
        if (cy < c_min_y) c_min_y = cy;
        if (cy > c_max_y) c_max_y = cy;
    }

    // ── 扫描多边形外环，找到 cell 贴近的斜边 ──
    double best_len = 0.0;
    double best_angle = default_angle;
    const double slant_threshold = 0.9659;  // cos(15°)，边与默认方向夹角>15°视为斜边

    for (size_t pi = 0; pi + 1 < poly_ring.size(); ++pi) {
        double px1 = poly_ring.getGeometry(pi).getX();
        double py1 = poly_ring.getGeometry(pi).getY();
        double px2 = poly_ring.getGeometry(pi+1).getX();
        double py2 = poly_ring.getGeometry(pi+1).getY();

        double edx = px2 - px1, edy = py2 - py1;
        double elen = std::hypot(edx, edy);
        if (elen < 0.05) continue;

        // 检查是否为斜边（15° < 与默认方向夹角 < 75°）
        double cos_slant = std::abs(edx * std::cos(default_angle) + edy * std::sin(default_angle)) / elen;
        if (cos_slant > slant_threshold) continue;  // 夹角<15°，近似平行，跳过
        if (cos_slant < 0.2588) continue;           // 夹角>75°，近似垂直，跳过

        // 边 bbox 与 cell bbox 相交？
        double e_min_x = std::min(px1, px2), e_max_x = std::max(px1, px2);
        double e_min_y = std::min(py1, py2), e_max_y = std::max(py1, py2);
        if (e_max_x < c_min_x - cov_width || e_min_x > c_max_x + cov_width ||
            e_max_y < c_min_y - cov_width || e_min_y > c_max_y + cov_width) continue;

        // cell 顶点到边的最短距离
        double min_dist = 1e9;
        for (const auto& cp : cpts) {
            double t = ((cp.first - px1)*edx + (cp.second - py1)*edy) / (elen*elen);
            t = std::max(0.0, std::min(1.0, t));
            double nx = px1 + t*edx - cp.first;
            double ny = py1 + t*edy - cp.second;
            double d = std::hypot(nx, ny);
            if (d < min_dist) min_dist = d;
        }

        if (min_dist < cov_width * 1.5 && elen > best_len) {
            best_len = elen;
            best_angle = std::atan2(edy, edx);
        }
    }

    return best_angle;
}

// ========== Swath 多角度选择 ==========
// 对单个 Cell 尝试多个候选角度，返回 swaths 数量最少的方案
f2c::types::Swaths optimizeSwathAngle(
    const f2c::types::Cell& cell,
    f2c::sg::BruteForce& swath_generator,
    double cov_width,
    const std::vector<double>& angle_candidates)
{
    if (angle_candidates.empty()) {
        double default_angle = yingshi::computeCellMainDirection(cell);
        return swath_generator.generateSwaths(default_angle, cov_width, cell);
    }

    f2c::types::Swaths best_swaths;
    size_t best_count = std::numeric_limits<size_t>::max();

    for (double angle : angle_candidates) {
        auto candidate_swaths = swath_generator.generateSwaths(angle, cov_width, cell);
        size_t count = candidate_swaths.size();

        if (count > 0 && count < best_count) {
            best_count = count;
            best_swaths = candidate_swaths;
        }
    }

    return best_swaths;
}


// 安全版冗余 swath 去重：只删除“明显更短且被长 swath 几乎完全覆盖”的小补线。
size_t removeRedundantParallelSwaths(
    f2c::types::Swaths& swaths, double cov_width)
{
    const size_t n = swaths.size();
    if (n < 2 || cov_width <= 0.0) return 0;

    std::vector<bool> remove(n, false);
    for (size_t i = 0; i < n; ++i) {
        if (remove[i]) continue;
        const auto& a = swaths.at(i);
        const double ax1 = a.startPoint().getX();
        const double ay1 = a.startPoint().getY();
        const double ax2 = a.endPoint().getX();
        const double ay2 = a.endPoint().getY();
        const double alen = std::hypot(ax2 - ax1, ay2 - ay1);
        if (alen < 1e-9) continue;
        const double adx = (ax2 - ax1) / alen;
        const double ady = (ay2 - ay1) / alen;

        for (size_t j = i + 1; j < n; ++j) {
            if (remove[j]) continue;
            const auto& b = swaths.at(j);
            const double bx1 = b.startPoint().getX();
            const double by1 = b.startPoint().getY();
            const double bx2 = b.endPoint().getX();
            const double by2 = b.endPoint().getY();
            const double blen = std::hypot(bx2 - bx1, by2 - by1);
            if (blen < 1e-9) continue;
            const double bdx = (bx2 - bx1) / blen;
            const double bdy = (by2 - by1) / blen;

            const double parallel = std::abs(adx * bdx + ady * bdy);
            if (parallel < 0.999) continue;

            const double nx = -ady;
            const double ny = adx;
            const double amid_x = 0.5 * (ax1 + ax2);
            const double amid_y = 0.5 * (ay1 + ay2);
            const double bmid_x = 0.5 * (bx1 + bx2);
            const double bmid_y = 0.5 * (by1 + by2);
            const double normal_dist = std::abs(
                (bmid_x - amid_x) * nx + (bmid_y - amid_y) * ny);
            if (normal_dist > cov_width * 0.12) continue;

            const double b_start_along =
                (bx1 - ax1) * adx + (by1 - ay1) * ady;
            const double b_end_along =
                (bx2 - ax1) * adx + (by2 - ay1) * ady;
            const double overlap =
                std::min(alen, std::max(b_start_along, b_end_along)) -
                std::max(0.0, std::min(b_start_along, b_end_along));
            const double shorter = std::min(alen, blen);
            const double longer = std::max(alen, blen);
            // 只删明显更短的那根，且覆盖度非常高
            if (shorter < 0.7 * longer &&
                overlap > 0.95 * shorter) {
                remove[j] = true;
            }
        }
    }

    size_t removed = 0;
    f2c::types::Swaths kept;
    for (size_t i = 0; i < n; ++i) {
        if (remove[i]) {
            ++removed;
        } else {
            kept.push_back(swaths.at(i));
        }
    }
    swaths = kept;
    return removed;
}

// ========== 全 Cell Swath 生成 ==========
// 从 ROS 节点 planCoveragePath 提取的纯算法函数。
// 全局角度优化：测试所有候选角度，选总 swath 数最少的，所有 cell 用同一角度。
// 非全局时：逐 cell 独立 computeCellMainDirection + optimizeSwathAngle。
f2c::types::SwathsByCells generateSwathsForAllCells(
    const f2c::types::Cells& no_hl,
    const f2c::types::Cell& full_polygon,
    double r_w,
    double coverage_width,
    double swath_endpoint_shrink_distance,
    double min_swath_length,
    bool swath_angle_optimization,
    const std::vector<double>& swath_angle_candidates,
    double boundary_fill_offset,
    bool use_sweep_decomp,
    double robot_half_width)
{
    f2c::sg::BruteForce swath_gen;
    swath_gen.setAllowOverlap(true);
    f2c::types::SwathsByCells swaths_by_cells;

    if (swath_angle_optimization) {
        // ★ 全局优化：对所有 cell 测试同一角度，选总 swath 数最少的
        std::vector<double> cands = swath_angle_candidates;
        // 收集所有 cell 的边缘角度（全局候选）
        for (size_t ci = 0; ci < no_hl.size(); ++ci) {
            auto edge_cands = extractEdgeAngles(no_hl.getGeometry(ci), 2.0);
            cands.insert(cands.end(), edge_cands.begin(), edge_cands.end());
        }
        // 去重
        std::sort(cands.begin(), cands.end());
        cands.erase(std::unique(cands.begin(), cands.end(),
            [](double a, double b) { return std::abs(a-b) < 1e-4; }),
            cands.end());

        double best_ang = 0.0;  // 提升作用域，用于离群 veto
        if (!cands.empty()) {
            size_t best_total = std::numeric_limits<size_t>::max();
            std::vector<f2c::types::Swaths> best_cell_swaths;
            best_cell_swaths.reserve(no_hl.size());

            for (double ang : cands) {
                size_t total = 0;
                bool covers_all_cells = true;
                std::vector<f2c::types::Swaths> cell_swaths;
                cell_swaths.reserve(no_hl.size());
                for (size_t ci = 0; ci < no_hl.size(); ++ci) {
                    auto cs = swath_gen.generateSwaths(ang, r_w,
                        no_hl.getGeometry(ci));
                    size_t removed_count = 0;
                    cs = filterShortSwaths(
                        cs, min_swath_length, removed_count);
                    if (cs.size() == 0) {
                        covers_all_cells = false;
                        break;
                    }
                    total += cs.size();
                    cell_swaths.push_back(std::move(cs));
                }
                if (covers_all_cells && total < best_total) {
                    best_total = total;
                    best_ang = ang;
                    best_cell_swaths = std::move(cell_swaths);
                }
            }

            // 用最优全局角度生成 swaths + 边界间隙补填
            for (size_t ci = 0; ci < best_cell_swaths.size(); ++ci) {
                f2c::types::Swaths cs = best_cell_swaths[ci];
                fillBoundaryGaps(
                    cs, no_hl.getGeometry(ci), full_polygon,
                    best_ang, coverage_width,
                    swath_endpoint_shrink_distance, robot_half_width,
                    boundary_fill_offset);
                swaths_by_cells.push_back(cs);
            }

            // ★ 方向 B：全局收边 + per-cell 离群 veto
            // 全局角度选定后逐 cell 检查该角度是否对该 cell 离群
            if (swaths_by_cells.size() > 0) {
                for (size_t ci = 0; ci < no_hl.size(); ++ci) {
                    const auto& cell = no_hl.getGeometry(ci);
                    size_t global_cnt = swaths_by_cells.at(ci).size();
                    if (global_cnt == 0) continue;

                    // 1. 计算该 cell 的本地最优角度
                    double local_ang = computeCellMainDirection(cell);
                    if (use_sweep_decomp && full_polygon.size() > 0) {
                        double slant_ang = detectSlantedBoundaryAngle(
                            cell, full_polygon, local_ang, coverage_width);
                        if (std::abs(slant_ang - local_ang) > 0.05) {
                            local_ang = slant_ang;
                        }
                    }

                    // 2. 在本地候选角度中选最少 swath 数
                    std::vector<double> local_cands;
                    auto edge_angs = extractEdgeAngles(cell, 2.0);
                    local_cands.insert(local_cands.end(),
                        edge_angs.begin(), edge_angs.end());
                    for (double a : swath_angle_candidates) {
                        local_cands.push_back(a);
                    }
                    local_cands.push_back(local_ang);

                    auto local_swaths = optimizeSwathAngle(
                        cell, swath_gen, r_w, local_cands);
                    size_t local_best = local_swaths.size();

                    // 3. 角度偏差 guard：本地最优角偏离全局 > 30° 时不 override
                    //    防止 cell 间方向不一致导致连接段混乱
                    double ang_diff = std::abs(local_ang - best_ang);
                    if (ang_diff > M_PI / 2.0) ang_diff = M_PI - ang_diff;
                    if (ang_diff > M_PI / 6.0) continue;  // > 30°

                    // 4. 离群判断：全局角度 swath 数比本地最优多 100%+ 且多至少 3 条
                    if (local_best > 0 && global_cnt > local_best * 2.0
                        && global_cnt - local_best >= 3) {
                        auto cs = local_swaths;
                        fillBoundaryGaps(cs, cell, full_polygon,
                            local_ang, coverage_width,
                            swath_endpoint_shrink_distance, robot_half_width,
                            boundary_fill_offset);
                        size_t rm = 0;
                        cs = filterShortSwaths(cs, min_swath_length, rm);
                        if (cs.size() > 0) {
                            swaths_by_cells.at(ci) = cs;
                        }
                    }
                }
            }
        }
    }

    // 全局优化未生效时，走逐 cell 独立优化路径
    if (swaths_by_cells.sizeTotal() == 0) {
        f2c::types::SwathsByCells per_cell_swaths;
        for (size_t ci = 0; ci < no_hl.size(); ++ci) {
            const auto& sub = no_hl.getGeometry(ci);
            double ang = computeCellMainDirection(sub);

            // 斜边感知：sweep 分解产生的 cell 贴着斜边界时调整 swath 角度
            if (use_sweep_decomp && full_polygon.size() > 0) {
                double slant_ang = detectSlantedBoundaryAngle(sub, full_polygon, ang, coverage_width);
                if (std::abs(slant_ang - ang) > 0.05) ang = slant_ang;
            }

            f2c::types::Swaths cs;
            if (swath_angle_optimization) {
                auto cands = extractEdgeAngles(sub, 2.0);
                for (double a : swath_angle_candidates) cands.push_back(a);
                cands.push_back(ang);
                cs = optimizeSwathAngle(sub, swath_gen, r_w, cands);
            } else {
                cs = swath_gen.generateSwaths(ang, r_w, sub);
            }
            size_t rm = 0;
            cs = filterShortSwaths(cs, min_swath_length, rm);
            fillBoundaryGaps(
                cs, sub, full_polygon, ang, coverage_width,
                swath_endpoint_shrink_distance, robot_half_width,
                boundary_fill_offset);
            if (cs.size() == 0) {
                return f2c::types::SwathsByCells();
            }
            per_cell_swaths.push_back(cs);
        }
        swaths_by_cells = per_cell_swaths;
    }

    if (no_hl.size() == 1 && swaths_by_cells.size() == 1) {
        rebalanceNarrowCellSwaths(
            swaths_by_cells.at(0), no_hl.getGeometry(0), coverage_width);
    }

    // 安全版冗余平行 swath 去重：只对小而密集的 cell 执行，避免伤害大型开放场景的覆盖。
    for (size_t ci = 0; ci < swaths_by_cells.size(); ++ci) {
        if (swaths_by_cells.at(ci).size() <= 8) {
            removeRedundantParallelSwaths(swaths_by_cells.at(ci), coverage_width);
        }
    }

    return swaths_by_cells;
}

}  // namespace yingshi
