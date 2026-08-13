#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"  // 添加PoseArray消息类型
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include "fields2cover.h"  // Fields2Cover头文件
#if YINGSHI_EVAL_ENABLED
#include "coverage_evaluator.hpp"  // 评估模块 — 提供覆盖率/效率/曲率量化评分
#endif

// ── 模块化重构：独立算法模块 ──
#include "yingshi_robot/planner_params.hpp"
#include "yingshi_robot/planner_config.hpp"
#include "yingshi_robot/decomposer.hpp"
#include "yingshi_robot/swath_generator.hpp"
#include "yingshi_robot/boundary_filler.hpp"
#include "yingshi_robot/path_planner.hpp"
#include "yingshi_robot/path_geometry.hpp"
#include "yingshi_robot/path_sanity_check.hpp"
#include "yingshi_robot/planner_core.hpp"
#include "yingshi_robot/artifact_sink.hpp"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <utility>
#include <chrono>
#include <functional>
#include <stdexcept>

class PolygonPlannerNode : public rclcpp::Node
{
private:
    // 添加成员变量存储参数
    double robot_width_;
    double min_turning_radius_;
    double max_diff_curv_;
    double coverage_width_;
    double path_resolution_;  // 添加路径分辨率参数
    double mid_hl_width_ratio_;  // mid_hl 宽度比例（相对于覆盖宽度）
    double no_hl_width_ratio_;   // no_hl 宽度比例（相对于覆盖宽度）
    double min_hole_area_;       // 兼容旧参数；物理障碍不再按面积静默过滤
    bool traversability_enabled_;
    double cspace_clearance_margin_;
    double max_excluded_area_ratio_;
    double swath_endpoint_shrink_distance_;  // 条带端点向中心收缩的距离（米），用于留出机器人转向空间

    double min_swath_length_;

    // ── 评估参数 ──
    bool eval_enable_report_;
    double eval_grid_resolution_;
    bool eval_use_grid_method_;
    double eval_coverage_threshold_;
    std::string output_dir_;

    // ── 优化开关参数 ──
    bool swath_angle_optimization_;    // Swath 多角度选择（使用边缘方向剪枝）
    std::string swath_angle_candidates_; // 补充候选角度，留空则自动从多边形边缘提取
    std::vector<double> swath_angle_list_; // 解析后的角度列表
    bool filter_tiny_cells_;           // 过滤微小子区域
    double min_cell_area_ratio_;       // 最小面积 = ratio × cov_width × robot_width
    bool path_simplify_enabled_;       // RDP 路径简化
    double path_simplify_tolerance_;   // RDP 容差 (m)
    double path_simplify_turn_threshold_; // RDP 转弯检测角度阈值 (rad)
    double swath_overlap_ratio_;       // Swath 重叠率 (0~1)，0=刚好接上，0.03=3%重叠防漏缝
    bool ortools_exact_solve_;         // OR-Tools 求解器详细日志（genRoute show_log=true）
    bool decomposition_enabled_;       // 是否启用 Boustrophedon 分解（关=W1不分解）
    bool use_sweep_decomp_;           // ★ 扫描线分解：仅水平切分，孔洞→条带(7cells)而非网格(42cells)
    double merge_angle_threshold_;    // cell 合并角度阈值（度），默认45°
    std::string swath_order_type_;    // swath 排序算法：boustrophedon | snake | spiral | none
    std::string turn_planner_type_;   // "direct"/"dubins"/"dubins_cc"/"reeds_shepp"

    // ── 边界覆盖策略（统一闭合/开放边界） ──
    std::string boundary_type_;        // "closed"/"open"/"custom" — 边界语义预设
    double boundary_coverage_margin_;  // Swath 端点调整量：正=收缩(闭合), 负=延伸(开放), 0=原位
    double boundary_open_default_margin_; // open 边界默认延伸量 (m)，boundary_coverage_margin=0 时使用
public:
    PolygonPlannerNode()
    : Node("polygon_planner_node")
    {
        // 声明参数，设置默认值
        this->declare_parameter("robot_width", 0.75);
        this->declare_parameter("min_turning_radius", 0.01);  // 差速驱动近似原地转
        this->declare_parameter("max_diff_curv", 0.3);
        this->declare_parameter("coverage_width", 0.90);
        this->declare_parameter("path_resolution", 0.1);  // 添加路径分辨率参数
        this->declare_parameter("mid_hl_width_ratio", 0.20);  // mid_hl 宽度比例（相对于覆盖宽度）
        this->declare_parameter("no_hl_width_ratio", 0.0);   // no_hl 宽度比例（相对于覆盖宽度）
        this->declare_parameter("min_hole_area", 0.0);       // 已废弃：所有合法物理孔洞均保留
        this->declare_parameter("traversability_enabled", false);
        this->declare_parameter("cspace_clearance_margin", 0.0);
        this->declare_parameter("max_excluded_area_ratio", 0.05);
        this->declare_parameter("swath_endpoint_shrink_distance", 0.03);  // 条带端点向中心收缩的距离（米），batch 实测最优值

        // 获取参数值并存储
        this->declare_parameter("min_swath_length", 0.5);

        // ── 评估参数 ──
        this->declare_parameter("eval_enable_report", true);
        this->declare_parameter("eval_grid_resolution", 0.1);
        this->declare_parameter("eval_use_grid_method", true);
        this->declare_parameter("eval_coverage_threshold", 0.99);
        this->declare_parameter(
            "output_dir", yingshi::defaultArtifactDirectory());

        // ── 优化参数 ──
        this->declare_parameter("swath_angle_optimization", true);
        this->declare_parameter("swath_angle_candidates", "");  // 留空=自动提取多边形边缘角度
        this->declare_parameter("filter_tiny_cells", true);
        this->declare_parameter("min_cell_area_ratio", 2.0);
        this->declare_parameter("path_simplify_enabled", true);
        this->declare_parameter("path_simplify_tolerance", 0.05);
        this->declare_parameter("path_simplify_turn_threshold", 0.15);  // 转弯检测角度阈值 (rad)，~8.6°
        this->declare_parameter("swath_overlap_ratio", 0.03);  // Swath 重叠率 (0~1)，0.03=3%重叠
        this->declare_parameter("ortools_exact_solve", false);  // 启用 OR-Tools 求解器详细日志输出
        this->declare_parameter("decomposition_enabled", true);  // Boustrophedon 分解开关
        this->declare_parameter("use_sweep_decomp", true);     // 扫描线分解：仅水平切孔洞顶点→全宽条带
        this->declare_parameter("merge_angle_threshold", 60.0); // cell 合并角度阈值（度）
        this->declare_parameter("swath_order_type", "boustrophedon");
        this->declare_parameter("turn_planner_type", "direct");  // "direct"/"dubins"/"reeds_shepp"，差速驱动默认零半径欧氏连接

        // ── 边界覆盖策略参数 ──
        // boundary_type: "closed"=闭合硬边界（swath端点内缩留安全距离）
        //                "open"=开放软边界（swath端点外伸换覆盖率）
        //                "custom"=手动指定 boundary_coverage_margin
        this->declare_parameter("boundary_type", "closed");
        // boundary_coverage_margin: swath端点调整量（米）
        //   正值 = 向内收缩（闭合边界，留安全距离防撞墙）
        //   负值 = 向外延伸（开放边界，牺牲重叠换覆盖率）
        //   零值 = 不做调整（swath端点即为cell边界）
        this->declare_parameter("boundary_coverage_margin", -0.3);
        this->declare_parameter("boundary_open_default_margin", -0.3);  // open 边界默认延伸量 (m)，负值=向外延伸

        auto initial_state = readParameterState();
        const auto initial_issues =
            yingshi::validatePlannerConfig(
                plannerConfigSnapshot(initial_state));
        if (!initial_issues.empty()) {
            throw std::invalid_argument(
                "Invalid initial planner configuration: " +
                formatConfigIssues(initial_issues));
        }
        updateParsedAngleCandidates(initial_state);
        commitParameterState(std::move(initial_state));

        // 添加参数回调
        auto param_callback = 
            [this](const std::vector<rclcpp::Parameter> &parameters) -> rcl_interfaces::msg::SetParametersResult {
                auto result = rcl_interfaces::msg::SetParametersResult();
                try {
                    auto candidate = readParameterState(&parameters);
                    const auto issues = yingshi::validatePlannerConfig(
                        plannerConfigSnapshot(candidate));
                    if (!issues.empty()) {
                        result.successful = false;
                        result.reason = formatConfigIssues(issues);
                        RCLCPP_ERROR(
                            this->get_logger(),
                            "Rejected planner parameter update: %s",
                            result.reason.c_str());
                        return result;
                    }

                    updateParsedAngleCandidates(candidate);
                    // on-set 回调只验证。活动配置在参数服务器提交后，
                    // 由规划/发布入口读取并一次性应用。
                    parameters_dirty_ = true;
                } catch (const std::exception& exception) {
                    result.successful = false;
                    result.reason = std::string("Invalid parameter type: ") +
                                    exception.what();
                    return result;
                }

                result.successful = true;
                for (const auto &param : parameters) {
                    RCLCPP_INFO(this->get_logger(),
                        "Parameter '%s' changed to: %s",
                        param.get_name().c_str(),
                        param.value_to_string().c_str());
                }
                return result;
            };

        param_callback_handle_ = this->add_on_set_parameters_callback(param_callback);

        // 打印初始参数值
        RCLCPP_INFO(this->get_logger(), "Initial parameters:");
        RCLCPP_INFO(this->get_logger(), "robot_width: %.2f", robot_width_);
        RCLCPP_INFO(this->get_logger(), "min_turning_radius: %.2f", min_turning_radius_);
        RCLCPP_INFO(this->get_logger(), "max_diff_curv: %.2f", max_diff_curv_);
        RCLCPP_INFO(this->get_logger(), "coverage_width: %.2f", coverage_width_);
        RCLCPP_INFO(this->get_logger(), "path_resolution: %.2f", path_resolution_);
        RCLCPP_INFO(this->get_logger(), "mid_hl_width_ratio: %.2f", mid_hl_width_ratio_);
        RCLCPP_INFO(this->get_logger(), "no_hl_width_ratio: %.2f", no_hl_width_ratio_);
        RCLCPP_INFO(this->get_logger(), "min_hole_area: %.3f m²", min_hole_area_);
        RCLCPP_INFO(this->get_logger(), "traversability_enabled: %s",
                    traversability_enabled_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "cspace_clearance_margin: %.3f m",
                    cspace_clearance_margin_);
        RCLCPP_INFO(this->get_logger(), "max_excluded_area_ratio: %.2f%%",
                    max_excluded_area_ratio_ * 100.0);
        RCLCPP_INFO(this->get_logger(), "swath_endpoint_shrink_distance: %.3f m", swath_endpoint_shrink_distance_);
        RCLCPP_INFO(this->get_logger(), "min_swath_length: %.3f m", min_swath_length_);

        // 打印评估和优化参数
        RCLCPP_INFO(this->get_logger(), "--- Evaluation & Optimization ---");
        RCLCPP_INFO(this->get_logger(), "eval_enable_report: %s", eval_enable_report_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "eval_grid_resolution: %.2f m", eval_grid_resolution_);
        RCLCPP_INFO(this->get_logger(), "eval_use_grid_method: %s", eval_use_grid_method_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "swath_angle_optimization: %s", swath_angle_optimization_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "swath_angle_candidates: %s", swath_angle_candidates_.c_str());
        RCLCPP_INFO(this->get_logger(), "filter_tiny_cells: %s", filter_tiny_cells_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "path_simplify_enabled: %s (tolerance=%.2f m, turn_threshold=%.3f rad)",
                    path_simplify_enabled_ ? "true" : "false", path_simplify_tolerance_,
                    path_simplify_turn_threshold_);
        RCLCPP_INFO(this->get_logger(), "swath_overlap_ratio: %.1f%%",
                    swath_overlap_ratio_ * 100.0);
        RCLCPP_INFO(this->get_logger(), "ortools_exact_solve (verbose log): %s", ortools_exact_solve_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "decomposition_enabled: %s", decomposition_enabled_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "use_sweep_decomp: %s", use_sweep_decomp_ ? "true (horizontal strips)" : "false (grid)");
        RCLCPP_INFO(this->get_logger(), "turn_planner_type: %s", turn_planner_type_.c_str());
        RCLCPP_INFO(this->get_logger(), "--- Boundary Coverage Strategy ---");
        RCLCPP_INFO(this->get_logger(), "boundary_type: %s", boundary_type_.c_str());
        RCLCPP_INFO(this->get_logger(), "boundary_coverage_margin: %.3f m (%s)",
                    boundary_coverage_margin_,
                    boundary_coverage_margin_ > 0.0 ? "shrink inward (closed)" :
                    boundary_coverage_margin_ < 0.0 ? "extend outward (open)" : "no adjustment");
        RCLCPP_INFO(this->get_logger(), "boundary_open_default_margin: %.3f m", boundary_open_default_margin_);
        RCLCPP_INFO(this->get_logger(), "---------------------------------");

        // 创建多个多边形输入订阅器（最多4个）
        for (int i = 1; i <= 4; ++i) {
            auto polygon_sub = this->create_subscription<geometry_msgs::msg::Polygon>(
                "input_polygon_" + std::to_string(i), 10,
                [this, i](const geometry_msgs::msg::Polygon::SharedPtr msg) {
                    this->polygonCallback(msg, i);
                }
            );
            polygon_subs_.push_back(polygon_sub);
            
            // 创建holes订阅器
            auto holes_sub = this->create_subscription<geometry_msgs::msg::Polygon>(
                "input_polygon_" + std::to_string(i) + "_holes", 10,
                [this, i](const geometry_msgs::msg::Polygon::SharedPtr msg) {
                    this->holesCallback(msg, i);
                }
            );
            holes_subs_.push_back(holes_sub);
        }
        
        // 创建多个输出发布器（每个多边形对应一组）
        for (int i = 1; i <= 4; ++i) {
            // 路径发布器
            auto path_pub = this->create_publisher<nav_msgs::msg::Path>(
                "planned2_path_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            path_pubs_.push_back(path_pub);

            // 航向线端点发布器
            auto swath_points_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
                "swath_points_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            swath_points_pubs_.push_back(swath_points_pub);

            // 采样路径点发布器
            auto sampled_path_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
                "sampled_path_points_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            sampled_path_pubs_.push_back(sampled_path_pub);

            // 多边形轮廓发布器
            auto polygon_viz_pub = this->create_publisher<nav_msgs::msg::Path>(
                "polygon_outline_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            polygon_viz_pubs_.push_back(polygon_viz_pub);

            // Holes轮廓发布器
            auto holes_outline_pub = this->create_publisher<nav_msgs::msg::Path>(
                "holes_outline_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            holes_outline_pubs_.push_back(holes_outline_pub);

            // 区域分解轮廓发布器
            auto decomposition_outline_pub = this->create_publisher<nav_msgs::msg::Path>(
                "decomposition_outline_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            decomposition_outline_pubs_.push_back(decomposition_outline_pub);

            // 不可执行掉头段标记发布器
            auto infeasible_turn_pub = this->create_publisher<visualization_msgs::msg::Marker>(
                "infeasible_turns_" + std::to_string(i),
                rclcpp::QoS(10).transient_local()
            );
            infeasible_turn_pubs_.push_back(infeasible_turn_pub);
        }

        // 添加定时器，每秒重新发布一次路径和多边形
        timer_ = this->create_wall_timer(
          std::chrono::seconds(1),
          std::bind(&PolygonPlannerNode::publishLastPath, this));

        clear_cache_service_ = this->create_service<std_srvs::srv::Trigger>(
            "/clear_coverage_planner_cache",
            [this](
                const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                clearAllPlanningCaches(true);
                response->success = true;
                response->message = "Coverage planner cache cleared";
                RCLCPP_INFO(this->get_logger(), "Coverage planner cache cleared by service");
            });

        // 初始化数组
        polygon_received_.fill(false);
        holes_received_.fill(false);

        // Humble 没有 post-set 回调；用轻量定时器在参数服务器提交后尽快应用。
        parameter_refresh_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() {
                if (parameters_dirty_) {
                    refreshCommittedParameterState();
                }
            });
        
        RCLCPP_INFO(this->get_logger(), "PolygonPlannerNode started with support for 4 polygons");
    }

private:
    // 存储多个多边形的数据（使用数组索引0-3对应多边形1-4）
    std::array<nav_msgs::msg::Path, 4> last_paths_;           // 存储4个多边形的路径
    std::array<std::vector<nav_msgs::msg::Path>, 4>
        last_component_paths_;  // C-space 断开分量路径，不允许展平
    std::array<geometry_msgs::msg::PoseArray, 4> last_swath_points_;  // 存储4个多边形的航向线端点
    std::array<geometry_msgs::msg::PoseArray, 4> last_sampled_points_;  // 存储4个多边形的采样点
    std::array<geometry_msgs::msg::Polygon, 4> last_polygons_;  // 存储4个多边形
    std::array<std::vector<geometry_msgs::msg::Polygon>, 4> last_holes_;  // 存储4个多边形的holes列表
    std::array<nav_msgs::msg::Path, 4> last_holes_outlines_;  // 存储4个多边形的holes轮廓路径
    std::array<nav_msgs::msg::Path, 4> last_decomposition_outlines_;  // 存储4个多边形的区域分解轮廓路径
    std::array<visualization_msgs::msg::Marker, 4> last_infeasible_turn_markers_; // 不可执行掉头标记
    std::array<bool, 4> polygon_received_;  // 标记哪些多边形已接收
    std::array<bool, 4> holes_received_;  // 标记holes消息是否已接收（即使为空，也表示已明确知道没有holes）
    size_t vis_json_cell_count_ = 0;  // Vis JSON 多 cell 追加计数器（per polygon处理）

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr parameter_refresh_timer_;
    OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    bool parameters_dirty_ = false;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_cache_service_;
    
    // 多个发布器和订阅器
    std::vector<rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr> polygon_subs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr> holes_subs_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> path_pubs_;
    std::array<
        std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr>, 4>
        component_path_pubs_;
    std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr> swath_points_pubs_;
    std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr> sampled_path_pubs_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> polygon_viz_pubs_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> holes_outline_pubs_;
    std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> decomposition_outline_pubs_;
    std::vector<rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr> infeasible_turn_pubs_;

    struct NodeParameterState {
        double robot_width;
        double min_turning_radius;
        double max_diff_curv;
        double coverage_width;
        double path_resolution;
        double mid_hl_width_ratio;
        double no_hl_width_ratio;
        double min_hole_area;
        bool traversability_enabled;
        double cspace_clearance_margin;
        double max_excluded_area_ratio;
        double swath_endpoint_shrink_distance;
        double min_swath_length;
        bool eval_enable_report;
        double eval_grid_resolution;
        bool eval_use_grid_method;
        double eval_coverage_threshold;
        std::string output_dir;
        bool swath_angle_optimization;
        std::string swath_angle_candidates;
        std::vector<double> swath_angle_list;
        bool filter_tiny_cells;
        double min_cell_area_ratio;
        bool path_simplify_enabled;
        double path_simplify_tolerance;
        double path_simplify_turn_threshold;
        double swath_overlap_ratio;
        bool ortools_exact_solve;
        bool decomposition_enabled;
        bool use_sweep_decomp;
        double merge_angle_threshold;
        std::string swath_order_type;
        std::string turn_planner_type;
        std::string boundary_type;
        double boundary_coverage_margin;
        double boundary_open_default_margin;
    };

    static yingshi::PlannerConfig plannerConfigSnapshot(
        const NodeParameterState& state)
    {
        yingshi::PlannerConfig config;

        config.decomposer.use_sweep = state.use_sweep_decomp;
        config.decomposer.merge_angle_threshold =
            state.merge_angle_threshold;
        config.decomposer.filter_tiny = state.filter_tiny_cells;
        config.decomposer.min_cell_area_ratio = state.min_cell_area_ratio;

        config.swath.coverage_width = state.coverage_width;
        config.swath.swath_overlap_ratio = state.swath_overlap_ratio;
        config.swath.angle_optimization = state.swath_angle_optimization;
        config.swath.min_swath_length = state.min_swath_length;
        config.swath.endpoint_shrink =
            state.swath_endpoint_shrink_distance;
        config.swath.angle_candidates = state.swath_angle_candidates;

        config.fill.coverage_width = state.coverage_width;
        config.fill.boundary_type = state.boundary_type;
        config.fill.boundary_margin = state.boundary_coverage_margin;
        config.fill.open_default_margin = state.boundary_open_default_margin;

        config.path.turn_planner_type = state.turn_planner_type;
        config.path.swath_order_type = state.swath_order_type;
        config.path.simplify_enabled = state.path_simplify_enabled;
        config.path.simplify_tolerance = state.path_simplify_tolerance;
        config.path.simplify_turn_threshold =
            state.path_simplify_turn_threshold;
        config.path.ortools_exact_solve = state.ortools_exact_solve;
        config.path.max_diff_curv = state.max_diff_curv;
        config.path.min_turning_radius = state.min_turning_radius;
        config.path.robot_width = state.robot_width;
        config.path.coverage_width = state.coverage_width;
        config.path.path_resolution = state.path_resolution;
        config.path.swath_overlap_ratio = state.swath_overlap_ratio;
        config.path.boundary_type = state.boundary_type;
        config.path.endpoint_shrink =
            state.swath_endpoint_shrink_distance;
        config.path.boundary_margin = state.boundary_coverage_margin;

        config.runtime.mid_hl_width_ratio = state.mid_hl_width_ratio;
        config.runtime.no_hl_width_ratio = state.no_hl_width_ratio;
        config.runtime.min_hole_area = state.min_hole_area;
        config.runtime.cspace_clearance_margin =
            state.cspace_clearance_margin;
        config.runtime.max_excluded_area_ratio =
            state.max_excluded_area_ratio;
        config.runtime.eval_grid_resolution = state.eval_grid_resolution;
        config.runtime.eval_coverage_threshold =
            state.eval_coverage_threshold;
        return config;
    }

    static std::string formatConfigIssues(
        const std::vector<yingshi::PlannerConfigIssue>& issues)
    {
        std::ostringstream message;
        for (std::size_t i = 0; i < issues.size(); ++i) {
            if (i > 0) {
                message << "; ";
            }
            message << issues[i].field << ": " << issues[i].message;
        }
        return message.str();
    }

    static void updateParsedAngleCandidates(NodeParameterState& state)
    {
        std::vector<double> parsed_angles;
        std::istringstream angle_stream(state.swath_angle_candidates);
        std::string token;
        while (std::getline(angle_stream, token, ',')) {
            parsed_angles.push_back(std::stod(token) * M_PI / 180.0);
        }
        state.swath_angle_list = std::move(parsed_angles);
    }

    NodeParameterState readParameterState(
        const std::vector<rclcpp::Parameter>* new_params = nullptr) const
    {
        // 辅助 lambda：从回调参数中查找最新值，找不到则用 get_parameter（初始加载路径）
        auto get_double = [&](const std::string& name) -> double {
            if (new_params) for (auto& p : *new_params) if (p.get_name() == name) return p.as_double();
            return this->get_parameter(name).as_double();
        };
        auto get_bool = [&](const std::string& name) -> bool {
            if (new_params) for (auto& p : *new_params) if (p.get_name() == name) return p.as_bool();
            return this->get_parameter(name).as_bool();
        };
        auto get_string = [&](const std::string& name) -> std::string {
            if (new_params) for (auto& p : *new_params) if (p.get_name() == name) return p.as_string();
            return this->get_parameter(name).as_string();
        };
        NodeParameterState state;
        // 更新参数值（优先用回调中的新值，避免 ROS2 参数回调时序问题）
        state.robot_width = get_double("robot_width");
        state.min_turning_radius = get_double("min_turning_radius");
        state.max_diff_curv = get_double("max_diff_curv");
        state.coverage_width = get_double("coverage_width");
        state.path_resolution = get_double("path_resolution");
        state.mid_hl_width_ratio = get_double("mid_hl_width_ratio");
        state.no_hl_width_ratio = get_double("no_hl_width_ratio");
        state.min_hole_area = get_double("min_hole_area");
        state.traversability_enabled =
            get_bool("traversability_enabled");
        state.cspace_clearance_margin =
            get_double("cspace_clearance_margin");
        state.max_excluded_area_ratio =
            get_double("max_excluded_area_ratio");
        state.swath_endpoint_shrink_distance =
            get_double("swath_endpoint_shrink_distance");
        state.min_swath_length = get_double("min_swath_length");

        // ── 评估参数 ──
        state.eval_enable_report = get_bool("eval_enable_report");
        state.eval_grid_resolution = get_double("eval_grid_resolution");
        state.eval_use_grid_method = get_bool("eval_use_grid_method");
        state.eval_coverage_threshold =
            get_double("eval_coverage_threshold");
        state.output_dir = get_string("output_dir");

        // ── 优化参数 ──
        state.swath_angle_optimization =
            get_bool("swath_angle_optimization");
        state.swath_angle_candidates =
            get_string("swath_angle_candidates");
        state.filter_tiny_cells = get_bool("filter_tiny_cells");
        state.min_cell_area_ratio = get_double("min_cell_area_ratio");
        state.path_simplify_enabled =
            get_bool("path_simplify_enabled");
        state.path_simplify_tolerance =
            get_double("path_simplify_tolerance");
        state.path_simplify_turn_threshold =
            get_double("path_simplify_turn_threshold");
        state.swath_overlap_ratio = get_double("swath_overlap_ratio");
        state.ortools_exact_solve = get_bool("ortools_exact_solve");
        state.decomposition_enabled = get_bool("decomposition_enabled");
        state.use_sweep_decomp = get_bool("use_sweep_decomp");
        state.merge_angle_threshold = get_double("merge_angle_threshold");
        state.swath_order_type = get_string("swath_order_type");
        state.turn_planner_type = get_string("turn_planner_type");

        // ── 边界覆盖策略 ──
        state.boundary_type = get_string("boundary_type");
        state.boundary_coverage_margin =
            get_double("boundary_coverage_margin");
        state.boundary_open_default_margin =
            get_double("boundary_open_default_margin");
        return state;
    }

    void commitParameterState(NodeParameterState state)
    {
        robot_width_ = state.robot_width;
        min_turning_radius_ = state.min_turning_radius;
        max_diff_curv_ = state.max_diff_curv;
        coverage_width_ = state.coverage_width;
        path_resolution_ = state.path_resolution;
        mid_hl_width_ratio_ = state.mid_hl_width_ratio;
        no_hl_width_ratio_ = state.no_hl_width_ratio;
        min_hole_area_ = state.min_hole_area;
        traversability_enabled_ = state.traversability_enabled;
        cspace_clearance_margin_ = state.cspace_clearance_margin;
        max_excluded_area_ratio_ = state.max_excluded_area_ratio;
        swath_endpoint_shrink_distance_ =
            state.swath_endpoint_shrink_distance;
        min_swath_length_ = state.min_swath_length;
        eval_enable_report_ = state.eval_enable_report;
        eval_grid_resolution_ = state.eval_grid_resolution;
        eval_use_grid_method_ = state.eval_use_grid_method;
        eval_coverage_threshold_ = state.eval_coverage_threshold;
        output_dir_ = std::move(state.output_dir);
        swath_angle_optimization_ = state.swath_angle_optimization;
        swath_angle_candidates_ = std::move(state.swath_angle_candidates);
        swath_angle_list_ = std::move(state.swath_angle_list);
        filter_tiny_cells_ = state.filter_tiny_cells;
        min_cell_area_ratio_ = state.min_cell_area_ratio;
        path_simplify_enabled_ = state.path_simplify_enabled;
        path_simplify_tolerance_ = state.path_simplify_tolerance;
        path_simplify_turn_threshold_ =
            state.path_simplify_turn_threshold;
        swath_overlap_ratio_ = state.swath_overlap_ratio;
        ortools_exact_solve_ = state.ortools_exact_solve;
        decomposition_enabled_ = state.decomposition_enabled;
        use_sweep_decomp_ = state.use_sweep_decomp;
        merge_angle_threshold_ = state.merge_angle_threshold;
        swath_order_type_ = std::move(state.swath_order_type);
        turn_planner_type_ = std::move(state.turn_planner_type);
        boundary_type_ = std::move(state.boundary_type);
        boundary_coverage_margin_ = state.boundary_coverage_margin;
        boundary_open_default_margin_ =
            state.boundary_open_default_margin;
    }

    bool planningStateEquivalent(const NodeParameterState& state) const
    {
        return
            state.robot_width == robot_width_ &&
            state.min_turning_radius == min_turning_radius_ &&
            state.max_diff_curv == max_diff_curv_ &&
            state.coverage_width == coverage_width_ &&
            state.path_resolution == path_resolution_ &&
            state.mid_hl_width_ratio == mid_hl_width_ratio_ &&
            state.no_hl_width_ratio == no_hl_width_ratio_ &&
            state.min_hole_area == min_hole_area_ &&
            state.traversability_enabled == traversability_enabled_ &&
            state.cspace_clearance_margin == cspace_clearance_margin_ &&
            state.max_excluded_area_ratio == max_excluded_area_ratio_ &&
            state.swath_endpoint_shrink_distance ==
                swath_endpoint_shrink_distance_ &&
            state.min_swath_length == min_swath_length_ &&
            state.swath_angle_optimization ==
                swath_angle_optimization_ &&
            state.swath_angle_candidates == swath_angle_candidates_ &&
            state.filter_tiny_cells == filter_tiny_cells_ &&
            state.min_cell_area_ratio == min_cell_area_ratio_ &&
            state.path_simplify_enabled == path_simplify_enabled_ &&
            state.path_simplify_tolerance == path_simplify_tolerance_ &&
            state.path_simplify_turn_threshold ==
                path_simplify_turn_threshold_ &&
            state.swath_overlap_ratio == swath_overlap_ratio_ &&
            state.ortools_exact_solve == ortools_exact_solve_ &&
            state.decomposition_enabled == decomposition_enabled_ &&
            state.use_sweep_decomp == use_sweep_decomp_ &&
            state.merge_angle_threshold == merge_angle_threshold_ &&
            state.swath_order_type == swath_order_type_ &&
            state.turn_planner_type == turn_planner_type_ &&
            state.boundary_type == boundary_type_ &&
            state.boundary_coverage_margin == boundary_coverage_margin_ &&
            state.boundary_open_default_margin ==
                boundary_open_default_margin_;
    }

    bool refreshCommittedParameterState()
    {
        if (!parameters_dirty_) {
            return true;
        }

        try {
            auto committed = readParameterState();
            const auto issues = yingshi::validatePlannerConfig(
                plannerConfigSnapshot(committed));
            if (!issues.empty()) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Committed planner parameters are invalid: %s",
                    formatConfigIssues(issues).c_str());
                return false;
            }

            updateParsedAngleCandidates(committed);
            const bool invalidate_cache =
                !planningStateEquivalent(committed);
            commitParameterState(std::move(committed));
            parameters_dirty_ = false;
            if (invalidate_cache) {
                invalidateAllPlanningCaches();
            }
            return true;
        } catch (const std::exception& exception) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to apply committed planner parameters: %s",
                exception.what());
            return false;
        }
    }

    void publishEmptyPlanningOutputs(int index)
    {
        if (index < 0 || index >= 4) {
            return;
        }

        nav_msgs::msg::Path empty_path;
        empty_path.header.frame_id = "map";
        empty_path.header.stamp = this->now();

        geometry_msgs::msg::PoseArray empty_pose_array;
        empty_pose_array.header.frame_id = "map";
        empty_pose_array.header.stamp = this->now();

        path_pubs_[index]->publish(empty_path);
        for (const auto& publisher : component_path_pubs_[index]) {
            publisher->publish(empty_path);
        }
        swath_points_pubs_[index]->publish(empty_pose_array);
        sampled_path_pubs_[index]->publish(empty_pose_array);
        polygon_viz_pubs_[index]->publish(empty_path);
        holes_outline_pubs_[index]->publish(empty_path);
        decomposition_outline_pubs_[index]->publish(empty_path);
    }

    void clearPlanningCacheForPolygon(int index, bool publish_empty_outputs)
    {
        if (index < 0 || index >= 4) {
            return;
        }

        last_paths_[index] = nav_msgs::msg::Path();
        last_component_paths_[index].clear();
        last_swath_points_[index] = geometry_msgs::msg::PoseArray();
        last_sampled_points_[index] = geometry_msgs::msg::PoseArray();
        last_polygons_[index] = geometry_msgs::msg::Polygon();
        last_holes_[index].clear();
        last_holes_outlines_[index] = nav_msgs::msg::Path();
        last_decomposition_outlines_[index] = nav_msgs::msg::Path();
        last_infeasible_turn_markers_[index] = visualization_msgs::msg::Marker();
        polygon_received_[index] = false;
        holes_received_[index] = false;

        if (publish_empty_outputs) {
            publishEmptyPlanningOutputs(index);
        }
        component_path_pubs_[index].clear();

        // 清除 RViz 中的旧 marker（掉头标记等）
        {
            visualization_msgs::msg::Marker clear;
            clear.header.frame_id = "map";
            clear.header.stamp = this->now();
            clear.ns = "infeasible_turns";
            clear.id = 0;
            clear.action = visualization_msgs::msg::Marker::DELETE;
            infeasible_turn_pubs_[index]->publish(clear);
        }

        RCLCPP_INFO(this->get_logger(),
                    "Cleared cached planning outputs for polygon_%d", index + 1);
    }

    void clearAllPlanningCaches(bool publish_empty_outputs)
    {
        for (int i = 0; i < 4; ++i) {
            clearPlanningCacheForPolygon(i, publish_empty_outputs);
        }
    }

    void invalidateAllPlanningCaches() noexcept
    {
        // 先关闭周期发布开关，确保即使清理/发布抛异常也不会复用旧路径。
        polygon_received_.fill(false);
        holes_received_.fill(false);
        for (int i = 0; i < 4; ++i) {
            try {
                clearPlanningCacheForPolygon(i, false);
            } catch (const std::exception& exception) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to clear planning cache %d: %s",
                    i + 1, exception.what());
            } catch (...) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to clear planning cache %d: unknown error",
                    i + 1);
            }
        }
        for (int i = 0; i < 4; ++i) {
            try {
                publishEmptyPlanningOutputs(i);
            } catch (const std::exception& exception) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to publish empty planning output %d: %s",
                    i + 1, exception.what());
            } catch (...) {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to publish empty planning output %d: unknown error",
                    i + 1);
            }
        }
    }
    

    void publishLastPath()
    {
        if (!refreshCommittedParameterState()) {
            return;
        }
        // 为每个已接收的多边形重新发布路径
        for (int i = 0; i < 4; ++i) {
            if (!polygon_received_[i]) continue;
            
            if (!last_paths_[i].poses.empty()) {
                // 保留原始规划时间戳，不刷新——旧计划不得伪装成新计划。
                path_pubs_[i]->publish(last_paths_[i]);
            }
            for (std::size_t component = 0;
                 component < last_component_paths_[i].size() &&
                 component < component_path_pubs_[i].size(); ++component) {
                if (!last_component_paths_[i][component].poses.empty()) {
                    component_path_pubs_[i][component]->publish(
                        last_component_paths_[i][component]);
                }
            }
            if (!last_swath_points_[i].poses.empty()) {
                swath_points_pubs_[i]->publish(last_swath_points_[i]);
            }
            if (!last_sampled_points_[i].poses.empty()) {
                sampled_path_pubs_[i]->publish(last_sampled_points_[i]);
            }
            if (last_polygons_[i].points.size() > 0) {
                auto outline = createPolygonPath(last_polygons_[i]);
                polygon_viz_pubs_[i]->publish(outline);
            }
            if (!last_holes_outlines_[i].poses.empty()) {
                holes_outline_pubs_[i]->publish(last_holes_outlines_[i]);
            }
            if (!last_decomposition_outlines_[i].poses.empty()) {
                decomposition_outline_pubs_[i]->publish(last_decomposition_outlines_[i]);
            }
            if (!last_infeasible_turn_markers_[i].points.empty()) {
                infeasible_turn_pubs_[i]->publish(last_infeasible_turn_markers_[i]);
            }
        }
    }

    nav_msgs::msg::Path createPolygonPath(const geometry_msgs::msg::Polygon& polygon)
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = "map";
        path.header.stamp = this->now();

        // 添加多边形的顶点
        for (const auto& point : polygon.points) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = point.x;
            pose.pose.position.y = point.y;
            pose.pose.position.z = 0.0;
            
            // 设置一个默认的朝向（这里不太重要，因为我们只关心位置）
            pose.pose.orientation.w = 1.0;
            pose.pose.orientation.x = 0.0;
            pose.pose.orientation.y = 0.0;
            pose.pose.orientation.z = 0.0;
            
            path.poses.push_back(pose);
        }

        // 如果多边形未闭合，添加闭合点
        if (!polygon.points.empty() && 
            (polygon.points.front().x != polygon.points.back().x ||
             polygon.points.front().y != polygon.points.back().y)) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = polygon.points.front().x;
            pose.pose.position.y = polygon.points.front().y;
            pose.pose.position.z = 0.0;
            pose.pose.orientation.w = 1.0;
            path.poses.push_back(pose);
        }

        return path;
    }

    // 计算 Polygon 的面积（使用鞋带公式）
    double calculatePolygonArea(const geometry_msgs::msg::Polygon& polygon) const
    {
        if (polygon.points.size() < 3) {
            return 0.0;
        }
        
        double area = 0.0;
        size_t n = polygon.points.size();
        
        // 使用鞋带公式（Shoelace formula）计算多边形面积
        for (size_t i = 0; i < n; ++i) {
            size_t next_i = (i + 1) % n;
            area += polygon.points[i].x * polygon.points[next_i].y;
            area -= polygon.points[next_i].x * polygon.points[i].y;
        }
        
        // 返回绝对值的一半
        return std::abs(area) / 2.0;
    }

    nav_msgs::msg::Path createHolesOutlinePath(const std::vector<geometry_msgs::msg::Polygon>& holes)
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = "map";
        path.header.stamp = this->now();

        // 为每个hole创建轮廓路径
        for (size_t hole_idx = 0; hole_idx < holes.size(); ++hole_idx) {
            const auto& hole = holes[hole_idx];
            
            if (hole.points.size() < 3) {
                continue;
            }

            // 添加当前hole的所有点
            for (const auto& point : hole.points) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header = path.header;
                pose.pose.position.x = point.x;
                pose.pose.position.y = point.y;
                pose.pose.position.z = 0.0;
                
                // 设置朝向
                pose.pose.orientation.w = 1.0;
                pose.pose.orientation.x = 0.0;
                pose.pose.orientation.y = 0.0;
                pose.pose.orientation.z = 0.0;
                
                path.poses.push_back(pose);
            }

            // 确保hole闭合（如果未闭合，添加第一个点）
            if (!hole.points.empty() && 
                (hole.points.front().x != hole.points.back().x ||
                 hole.points.front().y != hole.points.back().y)) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header = path.header;
                pose.pose.position.x = hole.points.front().x;
                pose.pose.position.y = hole.points.front().y;
                pose.pose.position.z = 0.0;
                pose.pose.orientation.w = 1.0;
                path.poses.push_back(pose);
            }
        }

        return path;
    }

    nav_msgs::msg::Path createDecompositionOutlinePath(const f2c::types::Cells& cells)
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = "map";
        path.header.stamp = this->now();

        // 每个 cell 外环后插入一个"抬笔点"来切断 cell 间连线
        for (size_t cell_idx = 0; cell_idx < cells.size(); ++cell_idx) {
            f2c::types::Cell f2c_cell = cells.getGeometry(cell_idx);

            const auto& exterior_ring = f2c_cell.getExteriorRing();
            if (exterior_ring.size() >= 3) {
                for (size_t pi = 0; pi < exterior_ring.size(); ++pi) {
                    const auto& pt = exterior_ring.getGeometry(pi);
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = pt.getX();
                    pose.pose.position.y = pt.getY();
                    pose.pose.position.z = 0.0;
                    pose.pose.orientation.w = 1.0;
                    path.poses.push_back(pose);
                }
                // 闭合
                const auto& fp = exterior_ring.getGeometry(0);
                const auto& lp = exterior_ring.getGeometry(exterior_ring.size() - 1);
                if (std::abs(fp.getX() - lp.getX()) > 1e-6 ||
                    std::abs(fp.getY() - lp.getY()) > 1e-6) {
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = fp.getX();
                    pose.pose.position.y = fp.getY();
                    pose.pose.position.z = 0.0;
                    pose.pose.orientation.w = 1.0;
                    path.poses.push_back(pose);
                }
            }

            // 内环（孔洞边界）
            for (size_t ri = 0; ri + 1 < f2c_cell.size(); ++ri) {
                const auto& ir = f2c_cell.getInteriorRing(ri);
                if (ir.size() < 3) continue;
                for (size_t pi = 0; pi < ir.size(); ++pi) {
                    const auto& pt = ir.getGeometry(pi);
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = pt.getX();
                    pose.pose.position.y = pt.getY();
                    pose.pose.position.z = 0.0;
                    pose.pose.orientation.w = 1.0;
                    path.poses.push_back(pose);
                }
                const auto& fp = ir.getGeometry(0);
                const auto& lp = ir.getGeometry(ir.size() - 1);
                if (std::abs(fp.getX() - lp.getX()) > 1e-6 ||
                    std::abs(fp.getY() - lp.getY()) > 1e-6) {
                    geometry_msgs::msg::PoseStamped pose;
                    pose.header = path.header;
                    pose.pose.position.x = fp.getX();
                    pose.pose.position.y = fp.getY();
                    pose.pose.position.z = 0.0;
                    pose.pose.orientation.w = 1.0;
                    path.poses.push_back(pose);
                }
            }
        }

        return path;
    }

    void holesCallback(const geometry_msgs::msg::Polygon::SharedPtr msg, int polygon_id)
    {
        if (!refreshCommittedParameterState()) {
            return;
        }
        int index = polygon_id - 1;  // 转换为数组索引 (1-4 -> 0-3)
        
        // 解析holes消息（使用特殊标记x=1e10分隔不同的hole）
        std::vector<geometry_msgs::msg::Polygon> holes;
        geometry_msgs::msg::Polygon current_hole;
        const double HOLE_SEPARATOR = 1e10;  // 特殊标记值
        
        for (const auto& point : msg->points) {
            if (std::abs(point.x - HOLE_SEPARATOR) < 1.0) {
                // 遇到分隔符，保存当前hole并开始新的hole
                if (current_hole.points.size() >= 3) {
                    holes.push_back(current_hole);
                }
                current_hole.points.clear();
            } else {
                current_hole.points.push_back(point);
            }
        }
        
        // 添加最后一个hole
        if (current_hole.points.size() >= 3) {
            holes.push_back(current_hole);
        }
        
        // 计算每个hole的面积并打印
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Received %zu holes for polygon_%d (before filtering):", 
                    holes.size(), polygon_id);
        double total_area = 0.0;
        for (size_t i = 0; i < holes.size(); ++i) {
            double area = calculatePolygonArea(holes[i]);
            total_area += area;
            RCLCPP_INFO(this->get_logger(), 
                       "  Hole %zu: %zu points, area=%.3f m²", 
                       i, holes[i].points.size(), area);
        }
        RCLCPP_INFO(this->get_logger(), 
                   "  Total area of all holes: %.3f m²", total_area);
        RCLCPP_INFO(this->get_logger(), "========================================");
        
        // 物理障碍不能按面积静默删除；旧参数仅保留启动兼容。
        std::vector<geometry_msgs::msg::Polygon> filtered_holes = holes;
        if (min_hole_area_ > 0.0) {
            RCLCPP_WARN(this->get_logger(),
                "min_hole_area=%.3f is deprecated and ignored; "
                "all %zu valid physical holes are preserved",
                min_hole_area_, holes.size());
        }
        
        // 保存过滤后的holes
        last_holes_[index] = filtered_holes;
        holes_received_[index] = true;  // 标记holes消息已接收（即使为空）

        // 创建并发布holes轮廓路径（使用过滤后的holes）
        nav_msgs::msg::Path holes_outline = createHolesOutlinePath(filtered_holes);
        last_holes_outlines_[index] = holes_outline;
        holes_outline_pubs_[index]->publish(holes_outline);
        RCLCPP_INFO(this->get_logger(), 
                   "Published holes outline to topic: /holes_outline_%d", polygon_id);
        RCLCPP_INFO(this->get_logger(), 
                   "  Total holes (filtered): %zu, Total points in path: %zu", 
                   filtered_holes.size(), holes_outline.poses.size());

        // 如果多边形已接收，规划路径（包含holes）
        if (polygon_received_[index]) {
            RCLCPP_INFO(this->get_logger(), 
                       "Polygon and holes both received, starting path planning with %zu holes (after filtering)", 
                       filtered_holes.size());
            planWithCore(last_polygons_[index], polygon_id);
        } else {
            RCLCPP_INFO(this->get_logger(), 
                       "Holes received, waiting for polygon before path planning...");
        }
    }

    void polygonCallback(const geometry_msgs::msg::Polygon::SharedPtr msg, int polygon_id)
    {
        if (!refreshCommittedParameterState()) {
            return;
        }
        int index = polygon_id - 1;  // 转换为数组索引 (1-4 -> 0-3)

        RCLCPP_INFO(this->get_logger(), "Received polygon_%d with %zu points:",
                    polygon_id, msg->points.size());
        for (size_t i = 0; i < msg->points.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "Point %zu: (%.2f, %.2f, %.2f)", 
                        i, msg->points[i].x, msg->points[i].y, msg->points[i].z);
        }

        // 保存多边形并发布可视化路径
        last_polygons_[index] = *msg;
        polygon_received_[index] = true;
        
        auto outline = createPolygonPath(last_polygons_[index]);
        polygon_viz_pubs_[index]->publish(outline);
        RCLCPP_INFO(this->get_logger(), "Published polygon_%d outline with %zu points", 
                    polygon_id, outline.poses.size());

        // 检查holes消息是否已接收
        // 如果holes消息已接收（即使为空），说明holes信息完整，可以规划
        // 如果holes消息未接收，等待holes消息到达
        // 这样可以避免先规划一次没有holes的路径，然后再规划一次有holes的路径
        if (holes_received_[index]) {
            RCLCPP_INFO(this->get_logger(), 
                       "Polygon and holes both received, starting path planning with %zu holes", 
                       last_holes_[index].size());
            planWithCore(*msg, polygon_id);
        } else {
            RCLCPP_INFO(this->get_logger(), 
                       "Polygon received, waiting for holes message before path planning...");
            RCLCPP_INFO(this->get_logger(), 
                       "  (Note: Even if there are no holes, an empty holes message will be sent)");
        }
    }

    // ========== PlannerCore 桥接（P2 迁移）==========

    void ensureComponentPathPublishers(int polygon_index, std::size_t count)
    {
        auto& publishers = component_path_pubs_[polygon_index];
        while (publishers.size() < count) {
            const std::size_t component_index = publishers.size();
            publishers.push_back(
                this->create_publisher<nav_msgs::msg::Path>(
                    "planned2_path_" +
                        std::to_string(polygon_index + 1) +
                        "_component_" +
                        std::to_string(component_index + 1),
                    rclcpp::QoS(10).transient_local()));
        }
    }

    nav_msgs::msg::Path makePathMessage(
        const f2c::types::Path& path)
    {
        nav_msgs::msg::Path message;
        message.header.frame_id = "map";
        message.header.stamp = this->now();
        const auto waypoints = yingshi::materializePathWaypoints(path);
        for (const auto& waypoint : waypoints) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = message.header;
            pose.pose.position.x = waypoint.point.getX();
            pose.pose.position.y = waypoint.point.getY();
            pose.pose.position.z = 0.0;
            pose.pose.orientation.w = std::cos(waypoint.angle / 2.0);
            pose.pose.orientation.z = std::sin(waypoint.angle / 2.0);
            message.poses.push_back(pose);
        }
        return message;
    }

    void writeCoreVisualizationArtifact(
        const yingshi::PlanningResult& result,
        const f2c::types::Swaths& all_swaths,
        int polygon_id)
    {
        std::ostringstream json;
        json << std::setprecision(12);
        json << "{\n  \"path\": [";
        if (result.component_plans.size() == 1) {
            const auto& points = result.component_plans.front().path_points;
            for (std::size_t i = 0; i < points.size(); ++i) {
                if (i > 0) json << ",";
                json << "\n    {\"x\":" << points[i].getX()
                     << ",\"y\":" << points[i].getY() << "}";
            }
            if (!points.empty()) json << "\n  ";
        }
        json << "],\n  \"component_paths\": [";
        for (std::size_t component_index = 0;
             component_index < result.component_plans.size();
             ++component_index) {
            if (component_index > 0) json << ",";
            json << "\n    [";
            const auto& points =
                result.component_plans[component_index].path_points;
            for (std::size_t point = 0; point < points.size(); ++point) {
                if (point > 0) json << ",";
                json << "{\"x\":" << points[point].getX()
                     << ",\"y\":" << points[point].getY() << "}";
            }
            json << "]";
        }
        if (!result.component_plans.empty()) json << "\n  ";
        json << "],\n  \"swaths\": [";
        for (std::size_t i = 0; i < all_swaths.size(); ++i) {
            if (i > 0) json << ",";
            const auto& swath = all_swaths.at(i);
            json << "\n    {\"points\":[{\"x\":"
                 << swath.startPoint().getX() << ",\"y\":"
                 << swath.startPoint().getY() << "},{\"x\":"
                 << swath.endPoint().getX() << ",\"y\":"
                 << swath.endPoint().getY() << "}]}";
        }
        if (all_swaths.size() > 0) json << "\n  ";
        json << "],\n  \"cells\": [";
        // 使用各 component 的 decomposition_cells（真实分解 cell）
        // 而非 planning_polygon（C-space 收缩后外边界，只反映分量轮廓）
        {
            std::size_t global_cell_id = 0;
            for (std::size_t comp_idx = 0;
                 comp_idx < result.component_plans.size(); ++comp_idx) {
                const auto& comp = result.component_plans[comp_idx];
                const auto& dc = comp.decomposition_cells;
                const auto& swaths_by_cells = comp.cells_with_swaths;
                for (std::size_t ci = 0; ci < dc.size(); ++ci) {
                    if (global_cell_id > 0) json << ",";
                    const auto& ring = dc.getGeometry(ci).getExteriorRing();
                    json << "\n    {\"id\":" << global_cell_id
                         << ",\"boundary\":[";
                    for (std::size_t point = 0; point < ring.size(); ++point) {
                        if (point > 0) json << ",";
                        json << "[" << ring.getGeometry(point).getX()
                             << "," << ring.getGeometry(point).getY() << "]";
                    }
                    std::size_t cell_swath_count = 0;
                    if (ci < swaths_by_cells.size()) {
                        cell_swath_count = swaths_by_cells.at(ci).size();
                    }
                    json << "],\"swath_count\":" << cell_swath_count
                         << ",\"area\":" << dc.getGeometry(ci).area() << "}";
                    ++global_cell_id;
                }
            }
        }
        if (!result.component_plans.empty()) json << "\n  ";
        json << "],\n  \"connections\": [";
        // 序列化真实 route 控制折线；仅输出 from/to cell 会让连接图
        // 退化成“只有 cell、没有连接线”的空图。
        bool first_connection = true;
        for (std::size_t component_index = 0;
             component_index < result.component_plans.size();
             ++component_index) {
            const auto& component = result.component_plans[component_index];
            const auto& route = component.route;
            const std::size_t group_count = route.sizeVectorSwaths();
            const std::size_t connection_count = route.sizeConnections();
            for (std::size_t group_index = 1;
                 group_index < group_count && group_index < connection_count;
                 ++group_index) {
                const auto& previous_swaths =
                    route.getSwaths(group_index - 1);
                const auto& next_swaths = route.getSwaths(group_index);
                if (previous_swaths.size() == 0 || next_swaths.size() == 0) {
                    continue;
                }

                const auto& from_point =
                    previous_swaths.at(previous_swaths.size() - 1).endPoint();
                const auto& to_point = next_swaths.at(0).startPoint();
                const auto& connection = route.getConnection(group_index);

                if (!first_connection) json << ",";
                first_connection = false;
                json << "\n    {\"from_cell\":" << (group_index - 1)
                     << ",\"to_cell\":" << group_index
                     << ",\"component\":" << component_index
                     << ",\"source\":\"route_waypoints\",\"path\":[["
                     << from_point.getX() << "," << from_point.getY() << "]";
                for (size_t point_index = 0;
                     point_index < connection.size(); ++point_index) {
                    const auto& point = connection.getGeometry(point_index);
                    json << ",[" << point.getX() << "," << point.getY() << "]";
                }
                json << ",[" << to_point.getX() << "," << to_point.getY()
                     << "]]";
                json << "}";
            }
        }
        if (!first_connection) json << "\n  ";
        json << "],\n  \"cspace\": {"
             << "\"valid\":"
             << (result.traversability.analysis_valid ? "true" : "false")
             << ",\"original_area\":"
             << result.traversability.original_area
             << ",\"reachable_area\":"
             << result.traversability.reachable_area
             << ",\"excluded_area\":"
             << result.traversability.excluded_area
             << ",\"excluded_ratio\":"
             << result.traversability.excluded_area_ratio
             << ",\"component_count\":"
             << result.traversability.component_count
             << ",\"requires_repositioning\":"
             << (result.traversability.requires_repositioning
                    ? "true" : "false")
             << "}\n}\n";

        yingshi::FileSink sink(output_dir_);
        const std::string filename = "f2c_vis_polygon_" +
            std::to_string(polygon_id) + ".json";
        sink.write(filename, json.str());
        RCLCPP_INFO(this->get_logger(),
            "Core visualization artifact saved: %s/%s",
            output_dir_.c_str(), filename.c_str());
    }

    // 从当前 ROS 参数和消息构建纯算法请求
    yingshi::PlanningRequest buildPlanningRequest(
        const geometry_msgs::msg::Polygon& polygon_msg,
        int polygon_id) const
    {
        yingshi::PlanningRequest req;
        int idx = polygon_id - 1;

        // 几何输入
        f2c::types::LinearRing ring;
        for (const auto& p : polygon_msg.points)
            ring.addPoint(f2c::types::Point(p.x, p.y));
        if (polygon_msg.points.size() > 0 &&
            (polygon_msg.points.front().x != polygon_msg.points.back().x ||
             polygon_msg.points.front().y != polygon_msg.points.back().y))
            ring.addPoint(f2c::types::Point(
                polygon_msg.points.front().x,
                polygon_msg.points.front().y));

        req.polygon.setGeometry(0, ring);
        for (size_t hi = 0; hi < last_holes_[idx].size(); ++hi) {
            const auto& h = last_holes_[idx][hi];
            if (h.points.size() < 3) continue;
            f2c::types::LinearRing hr;
            for (const auto& hp : h.points)
                hr.addPoint(f2c::types::Point(hp.x, hp.y));
            // 闭合 ring
            if (hr.size() >= 3) {
                const auto& first = h.points.front();
                const auto& last = h.points.back();
                if (first.x != last.x || first.y != last.y)
                    hr.addPoint(f2c::types::Point(first.x, first.y));
            }
            if (hr.size() >= 4) {
                req.holes.push_back(hr);
                req.polygon.addRing(hr);  // 作为内环加入 polygon
            }
        }

        // 机器人参数
        req.robot_width = robot_width_;
        req.coverage_width = coverage_width_;
        req.min_turning_radius = min_turning_radius_;
        req.max_diff_curv = max_diff_curv_;

        // Headland 参数
        req.mid_hl_width_ratio = mid_hl_width_ratio_;
        req.no_hl_width_ratio = no_hl_width_ratio_;

        // Swath 参数
        req.swath_overlap_ratio = swath_overlap_ratio_;
        req.swath_endpoint_shrink_distance = swath_endpoint_shrink_distance_;
        req.min_swath_length = min_swath_length_;

        // 分解参数
        req.decomposition_enabled = decomposition_enabled_;
        req.use_sweep_decomp = use_sweep_decomp_;
        req.merge_angle_threshold = merge_angle_threshold_;

        // Swath 优化
        req.swath_angle_optimization = swath_angle_optimization_;
        req.swath_angle_candidates = swath_angle_list_;

        // 排序 + 路径
        req.swath_order_type = swath_order_type_;
        req.turn_planner_type = turn_planner_type_;
        req.path_simplify_enabled = path_simplify_enabled_;
        req.path_simplify_tolerance = path_simplify_tolerance_;
        req.path_simplify_turn_threshold = path_simplify_turn_threshold_;

        // 过滤
        req.filter_tiny_cells = filter_tiny_cells_;
        req.min_cell_area_ratio = min_cell_area_ratio_;

        // 边界策略
        req.boundary_type = boundary_type_;
        req.boundary_coverage_margin = boundary_coverage_margin_;
        req.boundary_open_default_margin = boundary_open_default_margin_;

        // C-space 前处理
        req.traversability_enabled = traversability_enabled_;
        req.cspace_clearance_margin = cspace_clearance_margin_;
        req.max_excluded_area_ratio = max_excluded_area_ratio_;
        req.physical_collision_check_enabled = true;

        // 实体碰撞检查独立于 robot_width，不参与 headland/Sweep 拓扑。
        req.physical_collision_check_enabled = true;

        return req;
    }

    yingshi::PlannerCore core_;  // P2: 纯算法规划核心

    // ========== PlannerCore 规划路径（P2 迁移）==========
    void planWithCore(const geometry_msgs::msg::Polygon& polygon, int polygon_id)
    {
        int index = polygon_id - 1;
        auto planning_start = std::chrono::steady_clock::now();
        try {

        // 1. 构建纯算法请求
        auto req = buildPlanningRequest(polygon, polygon_id);

        // 2. 执行规划
        auto result = core_.plan(req);

        if (req.traversability_enabled) {
            const auto& report = result.traversability;
            if (report.analysis_valid) {
                RCLCPP_INFO(this->get_logger(),
                    "CSPACE_REPORT polygon=%d valid=true "
                    "original_area=%.6f reachable_area=%.6f "
                    "excluded_area=%.6f excluded_ratio=%.9f "
                    "max_ratio=%.9f components=%zu "
                    "requires_repositioning=%s gate=%s",
                    polygon_id, report.original_area,
                    report.reachable_area, report.excluded_area,
                    report.excluded_area_ratio,
                    req.max_excluded_area_ratio,
                    report.component_count,
                    report.requires_repositioning ? "true" : "false",
                    report.exclusion_limit_exceeded ? "FAIL" : "PASS");
            } else {
                RCLCPP_ERROR(this->get_logger(),
                    "CSPACE_REPORT polygon=%d valid=false error=%s",
                    polygon_id, report.error_message.c_str());
            }
        }

        if (!result.success) {
            if (result.physical_collision.collision) {
                RCLCPP_ERROR(this->get_logger(),
                    "Physical footprint gate: %s (checked_poses=%zu, state=%zu)",
                    result.physical_collision.message.c_str(),
                    result.physical_collision.checked_poses,
                    result.physical_collision.collision_state_index);
            }
            RCLCPP_ERROR(this->get_logger(),
                "PlannerCore plan() failed: %s", result.error_message.c_str());
            clearPlanningCacheForPolygon(index, true);
            return;
        }

        RCLCPP_INFO(this->get_logger(),
            "PlannerCore: %zu swaths, %zu connections, %.1f ms",
            result.total_swaths, result.total_connections,
            result.planning_time_ms);

        if (result.path_has_crossings) {
            RCLCPP_WARN(this->get_logger(),
                "⚠ PlannerCore: %zu hole-crossing segments detected",
                result.hole_crossing_segments);
        }

        if (result.component_plans.empty()) {
            RCLCPP_ERROR(this->get_logger(),
                "PlannerCore returned success without component paths");
            clearPlanningCacheForPolygon(index, true);
            return;
        }

        // 3. 每个中心可达分量独立执行发布前安全检查。
        std::vector<nav_msgs::msg::Path> component_messages;
        component_messages.reserve(result.component_plans.size());
        std::size_t published_waypoint_count = 0;
        for (const auto& component : result.component_plans) {
            std::vector<f2c::types::LinearRing> sanity_holes;
            for (std::size_t hole = 0;
                 hole + 1 < component.planning_polygon.size(); ++hole) {
                sanity_holes.push_back(
                    component.planning_polygon.getInteriorRing(hole));
            }
            auto sanity = yingshi::checkPathSanity(
                component.path, component.path_points,
                component.planning_polygon, sanity_holes,
                component.total_swaths);
            if (!sanity.passed) {
                for (const auto& iss : sanity.issues) {
                    if (iss.severity == yingshi::SanityIssue::Severity::ERROR)
                        RCLCPP_ERROR(this->get_logger(), "Core Sanity: %s", iss.message.c_str());
                    else
                        RCLCPP_WARN(this->get_logger(), "Core Sanity: %s", iss.message.c_str());
                }
                RCLCPP_ERROR(this->get_logger(),
                    "Core path rejected by publish safety gate");
                clearPlanningCacheForPolygon(index, true);
                return;
            }
            component_messages.push_back(
                makePathMessage(component.path));
            published_waypoint_count +=
                component_messages.back().poses.size();
        }

        nav_msgs::msg::Path empty_path;
        empty_path.header.frame_id = "map";
        empty_path.header.stamp = this->now();
        if (component_messages.size() == 1) {
            last_paths_[index] = component_messages.front();
            path_pubs_[index]->publish(last_paths_[index]);
            last_component_paths_[index].clear();
            for (const auto& publisher : component_path_pubs_[index]) {
                publisher->publish(empty_path);
            }
            component_path_pubs_[index].clear();
        } else {
            last_paths_[index] = empty_path;
            path_pubs_[index]->publish(empty_path);
            ensureComponentPathPublishers(
                index, component_messages.size());
            last_component_paths_[index] = component_messages;
            for (std::size_t component = 0;
                 component < component_messages.size(); ++component) {
                component_path_pubs_[index][component]->publish(
                    component_messages[component]);
            }
            for (std::size_t component = component_messages.size();
                 component < component_path_pubs_[index].size();
                 ++component) {
                component_path_pubs_[index][component]->publish(empty_path);
            }
            component_path_pubs_[index].resize(
                component_messages.size());
            RCLCPP_WARN(this->get_logger(),
                "C-space split polygon_%d into %zu independent paths; "
                "robot repositioning is required between component topics",
                polygon_id, component_messages.size());
        }

        // 4. 发布 swath 端点（可视化）
        geometry_msgs::msg::PoseArray swath_pts;
        swath_pts.header.frame_id = "map";
        swath_pts.header.stamp = this->now();

        // 从各分量 Route 提取 swaths；只合并可视化点，不构造跨区路径。
        f2c::types::Swaths all_swaths;
        for (const auto& component : result.component_plans) {
            for (size_t i = 0;
                 i < component.route.sizeVectorSwaths(); ++i) {
                const auto& swaths = component.route.getSwaths(i);
                for (size_t j = 0; j < swaths.size(); ++j) {
                    all_swaths.push_back(swaths.at(j));
                }
            }
        }
        writeCoreVisualizationArtifact(result, all_swaths, polygon_id);

        for (const auto& sw : all_swaths) {
            geometry_msgs::msg::Pose sp, ep;
            sp.position.x = sw.startPoint().getX();
            sp.position.y = sw.startPoint().getY();
            sp.position.z = 0.0;
            ep.position.x = sw.endPoint().getX();
            ep.position.y = sw.endPoint().getY();
            ep.position.z = 0.0;
            double dx = ep.position.x - sp.position.x;
            double dy = ep.position.y - sp.position.y;
            double yaw = std::atan2(dy, dx);
            sp.orientation.w = std::cos(yaw / 2.0);
            sp.orientation.z = std::sin(yaw / 2.0);
            ep.orientation = sp.orientation;
            swath_pts.poses.push_back(sp);
            swath_pts.poses.push_back(ep);
        }

        last_swath_points_[index] = swath_pts;
        swath_points_pubs_[index]->publish(swath_pts);

        // 5. 发布采样路径点（在 swath 线上均匀采样）
        geometry_msgs::msg::PoseArray sampled_pts;
        sampled_pts.header.frame_id = "map";
        sampled_pts.header.stamp = this->now();

        for (const auto& sw : all_swaths) {
            double dx = sw.endPoint().getX() - sw.startPoint().getX();
            double dy = sw.endPoint().getY() - sw.startPoint().getY();
            double len = std::hypot(dx, dy);
            double yaw = std::atan2(dy, dx);
            int n = std::max(2, static_cast<int>(len / path_resolution_));
            for (int i = 0; i < n; ++i) {
                double r = static_cast<double>(i) / (n - 1);
                geometry_msgs::msg::Pose p;
                p.position.x = sw.startPoint().getX() + r * dx;
                p.position.y = sw.startPoint().getY() + r * dy;
                p.position.z = 0.0;
                p.orientation.w = std::cos(yaw / 2.0);
                p.orientation.z = std::sin(yaw / 2.0);
                sampled_pts.poses.push_back(p);
            }
        }

        last_sampled_points_[index] = sampled_pts;
        sampled_path_pubs_[index]->publish(sampled_pts);

        // 6. 清除可能残留的掉头不可执行标记（direct 模式无转弯曲线）
        {
            visualization_msgs::msg::Marker clear;
            clear.header.frame_id = "map";
            clear.header.stamp = this->now();
            clear.ns = "infeasible_turns";
            clear.id = 0;
            clear.action = visualization_msgs::msg::Marker::DELETE;
            infeasible_turn_pubs_[index]->publish(clear);
            last_infeasible_turn_markers_[index] = visualization_msgs::msg::Marker();
        }

        // 7. Core 已对每个分量做完整线段安全门，这里只输出聚合诊断。
        RCLCPP_INFO(this->get_logger(),
            "Core safety: hole_crossings=%zu, cspace_excursions=%zu",
            result.hole_crossing_segments,
            result.out_of_planning_area_segments);

        // 8. 评估（复用 PlannerCore 结果，重建需要的中间变量）
#if YINGSHI_EVAL_ENABLED
        if (eval_enable_report_) {
            EvalParams eval_params;
            eval_params.max_diff_curv = max_diff_curv_;
            eval_params.coverage_width = coverage_width_;
            eval_params.swath_overlap_ratio = swath_overlap_ratio_;
            eval_params.turn_planner_type = turn_planner_type_.c_str();
            eval_params.grid_resolution = eval_grid_resolution_;
            eval_params.coverage_threshold = eval_coverage_threshold_;
            eval_params.turn_angle_threshold = 30.0;
            eval_params.use_grid_method = eval_use_grid_method_;
            eval_params.robot_width = robot_width_;

            for (std::size_t component_index = 0;
                 component_index < result.component_plans.size();
                 ++component_index) {
                const auto& component =
                    result.component_plans[component_index];
                std::vector<f2c::types::LinearRing> eval_hole_rings;
                // C-space coverage_target may be split into hole-free cells.
                // Keep the original center-space obstacle rings for gap
                // reachability classification; otherwise shelf gaps silently
                // disappear from the denominator correction input.
                for (std::size_t hole = 0;
                     hole + 1 < component.planning_polygon.size(); ++hole) {
                    eval_hole_rings.push_back(
                        component.planning_polygon.getInteriorRing(hole));
                }

                f2c::types::Swaths eval_swaths;
                for (size_t route_index = 0;
                     route_index < component.route.sizeVectorSwaths();
                     ++route_index) {
                    const auto& route_swaths =
                        component.route.getSwaths(route_index);
                    for (size_t swath = 0;
                         swath < route_swaths.size(); ++swath) {
                        eval_swaths.push_back(route_swaths.at(swath));
                    }
                }

                if (eval_use_grid_method_) {
                    const double estimated_area =
                        component.coverage_target.area();
                    const int estimated_points = static_cast<int>(
                        estimated_area /
                        (eval_grid_resolution_ * eval_grid_resolution_));
                    RCLCPP_INFO(this->get_logger(),
                        "Core eval component=%zu: area=%.1f m², "
                        "resolution=%.2f m, est_grid_points=%d, "
                        "path_points=%zu",
                        component_index + 1, estimated_area,
                        eval_grid_resolution_, estimated_points,
                        component.path_points.size());
                }

                EvalResult eval_result = evaluatePlan(
                    component.path, eval_swaths,
                    component.coverage_target, eval_hole_rings,
                    component.planning_time_ms, eval_params);

                std::string scenario_label =
                    "polygon_" + std::to_string(polygon_id);
                if (result.component_plans.size() > 1) {
                    scenario_label += "_component_" +
                        std::to_string(component_index + 1);
                }
                std::string report = formatEvalReport(
                    eval_result, scenario_label.c_str());
                RCLCPP_INFO(
                    this->get_logger(), "Core %s", report.c_str());

                if (eval_use_grid_method_ &&
                    eval_result.grid_resolution > 0.0) {
                    std::string grid_path = output_dir_ +
                        "/f2c_grid_" + scenario_label + ".json";
                    writeGridJson(eval_result, grid_path);
                }
            }
        }
#endif

        auto planning_end = std::chrono::steady_clock::now();
        double total_ms = std::chrono::duration<double, std::milli>(
            planning_end - planning_start).count();
        RCLCPP_INFO(this->get_logger(),
            "PLANNERCORE_COMPLETE polygon=%d components=%zu",
            polygon_id, result.component_plans.size());
        RCLCPP_INFO(this->get_logger(),
            "PlannerCore done: %zu path waypoints, %.1f ms total (plan=%.1f ms)",
            published_waypoint_count, total_ms, result.planning_time_ms);
        } catch (const std::exception& exception) {
            RCLCPP_ERROR(this->get_logger(),
                "PlannerCore adapter failed: %s", exception.what());
            clearPlanningCacheForPolygon(index, true);
        } catch (...) {
            RCLCPP_ERROR(this->get_logger(),
                "PlannerCore adapter failed with a non-C++ exception");
            clearPlanningCacheForPolygon(index, true);
        }
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PolygonPlannerNode>());
    rclcpp::shutdown();
    return 0;
}
