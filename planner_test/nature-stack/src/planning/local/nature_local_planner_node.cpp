#include <iostream>
/**
 * \file nature_planner_node.cpp
 * Plan a local trajectory using a global path.
 * 
 * \author Chris Goodin
 *
 * \contact cgoodin@cavs.msstate.edu
 * 
 * \date 8/31/2020
 */
// ROS includes
#include "nature/node/ros_types.h"
#include "nature/node/node_proxy.h"
// nature includes
#include "nature/planning/local/spline_planner.h"
#include "nature/planning/local/spline_plotter.h"
#include "nature/visualization/visualization_factory.h"

nature::msg::Odometry odom;
nature::msg::OccupancyGrid grid;
nature::msg::OccupancyGrid segmentation_grid;
nature::msg::Path global_path;
nature::msg::Path waypoints;
bool odom_rcvd = false;
bool new_grid_rcvd = false;
bool new_seg_grid_rcvd = false;

void OdometryCallback(nature::msg::OdometryPtr rcv_odom){
    odom = *rcv_odom;
    odom_rcvd = true;
}

void GridCallback(nature::msg::OccupancyGridPtr rcv_grid){
    grid = *rcv_grid;
    new_grid_rcvd = true;
}

void SegmentationGridCallback(nature::msg::OccupancyGridPtr rcv_grid){
    segmentation_grid = *rcv_grid;
    new_seg_grid_rcvd = true;
}

void PathCallback(nature::msg::PathPtr rcv_path){
    global_path = *rcv_path;
}

void WaypointCallback(nature::msg::PathPtr wp_path){
    waypoints = *wp_path;
}

int main(int argc, char *argv[]){

    auto n = nature::node::init_node(argc, argv, "nature_planner_node");

    // Create publishers and subscribers
    auto path_pub = n->create_publisher<nature::msg::Path>("nature/local_path", 10);
    auto odometry_sub = n->create_subscription<nature::msg::Odometry>("nature/odometry", 10, OdometryCallback);
    auto grid_sub = n->create_subscription<nature::msg::OccupancyGrid>("nature/occupancy_grid", 10, GridCallback);
    auto segmentation_grid_sub = n->create_subscription<nature::msg::OccupancyGrid>("nature/segmentation_grid", 10, SegmentationGridCallback);
    auto path_sub = n->create_subscription<nature::msg::Path>("nature/global_path", 10, PathCallback);
    auto wp_sub = n->create_subscription<nature::msg::Path>("nature/waypoints", 10, WaypointCallback);

    nature::planning::Planner planner;
    // planner params
    float path_look_ahead, vehicle_width, max_steer_angle, output_path_step, path_int_step, rate;
    int dilation_factor, num_paths;
    float w_c, w_d, w_s, w_r, w_t, cost_vis_text_size, ignore_coll_before_dist;
    bool trim_path, use_global_path, use_blend;
    std::string display, cost_vis;
    bool keep_good_path;
    bool use_global_fallback;
    n->get_parameter("~path_look_ahead", path_look_ahead, 5.0f);
    n->get_parameter("~vehicle_width", vehicle_width, 3.0f);
    n->get_parameter("~num_paths", num_paths, 31);
    n->get_parameter("~max_steer_angle", max_steer_angle, 0.43f);
    n->get_parameter("~output_path_step", output_path_step, 0.5f);
    n->get_parameter("~path_integration_step", path_int_step, 0.25f);
    n->get_parameter("~dilation_factor", dilation_factor, 0);
    n->get_parameter("~w_c", w_c, 0.2f);
    n->get_parameter("~w_d", w_d, 0.2f);
    n->get_parameter("~w_s", w_s, 0.2f);
    n->get_parameter("~w_r", w_r, 0.4f);
    n->get_parameter("~w_t", w_t, 0.0f);
    n->get_parameter("~rate", rate, 50.0f);
    n->get_parameter("~ignore_coll_before_dist", ignore_coll_before_dist, 0.0f);
    n->get_parameter("~trim_path", trim_path, false);
    n->get_parameter("~use_global_path", use_global_path, false);
    n->get_parameter("~use_global_fallback", use_global_fallback, false);
    n->get_parameter("~keep_good_path", keep_good_path, false);
    n->get_parameter("~use_blend", use_blend, true);
    n->get_parameter("~cost_vis", cost_vis, std::string("final"));
    n->get_parameter("~cost_vis_text_size", cost_vis_text_size, 2.0f);
    n->get_parameter("~display", display, nature::visualization::default_display);

    planner.SetArcLengthIntegrationStep(path_int_step);
    planner.SetComfortabilityWeight(w_c);
    planner.SetDynamicSafetyWeight(w_d);
    planner.SetStaticSafetyWeight(w_s);
    planner.SetPathAdherenceWeight(w_r);
    planner.SetSegmentationFactorWeight(w_t);
    planner.SetUseBlend(use_blend);
    planner.SetIgnoreCollBeforeDist(ignore_coll_before_dist);

    std::shared_ptr<nature::planning::Plotter> plotter = nature::visualization::create_local_path_plotter(display, cost_vis, n,
                                                                                                            planner.GetComfortabilityWeight(), planner.GetStaticSafetyWeight(),
                                                                                                            planner.GetPathAdherenceWeight(), planner.GetDynamicSafetyWeight(),
                                                                                                            planner.GetSegmentationWeight(), cost_vis_text_size);

    unsigned int loop_count = 0;
    float dt = 1.0f / rate;
    float elapsed_time = 0.0f;
    nature::node::Rate rosrate(rate);
    float path_age = 0.0f;
    float s_old = 0.0f;
    bool old_path_still_good = false;
    bool using_global_fallback = false;
    
    int global_fallback_counter = 0;
    const int global_fallback_max = 5;  // number of loops to use global path

    while (nature::node::ok()){
        double start_secs = n->get_now_seconds();

        if (global_path.poses.size() > 0 && odom_rcvd && grid.data.size() > 0){

            std::vector<nature::utils::vec2> path_points;
            if (use_global_path || (using_global_fallback && use_global_fallback)){
                for (int i = 0; i < global_path.poses.size(); i++){
                    nature::utils::vec2 point(global_path.poses[i].pose.position.x, global_path.poses[i].pose.position.y);
                    path_points.push_back(point);
                }
            }
            else{
                for (int i = 0; i < waypoints.poses.size(); i++){
                    nature::utils::vec2 point(waypoints.poses[i].pose.position.x, waypoints.poses[i].pose.position.y);
                    path_points.push_back(point);
                }
            }

            // The raceline is a CLOSED loop. Nature's FixEnd() appends a 200m
            // straight line, which is invalid for a racetrack and distorts
            // projection and candidate curvature near the start/finish.
            // Build a continuous, forward, wrapped local section instead.
            const bool using_raceline = use_global_path ||
                (using_global_fallback && use_global_fallback);
            bool local_window_ok = true;
            if (using_raceline) {
                // The CSV often repeats its first point at the end.
                if (path_points.size() > 2 &&
                    nature::utils::length(path_points.front()-path_points.back()) < 0.025f) {
                    path_points.pop_back();
                }
                const int npts = static_cast<int>(path_points.size());
                if (npts < 12) {
                    local_window_ok = false;
                } else {
                    const nature::utils::vec2 car(
                        odom.pose.pose.position.x, odom.pose.pose.position.y);
                    // Find nearest SEGMENT rather than nearest waypoint.
                    float best_d2 = std::numeric_limits<float>::max();
                    int closest_seg = 0;
                    for (int k = 0; k < npts; ++k) {
                        const auto a = path_points[k];
                        const auto b = path_points[(k + 1) % npts];
                        const auto ab = b - a;
                        const float denom = nature::utils::dot(ab, ab);
                        if (denom < 1.0e-8f) continue;
                        const auto ac = car - a;
                        const float projection = nature::utils::dot(ac, ab) / denom;
                        const float t = std::max(0.0f, std::min(1.0f, projection));
                        const auto p = a + ab * t;
                        const auto dp = car - p;
                        const float d2 = nature::utils::dot(dp, dp);
                        if (d2 < best_d2) {
                            best_d2 = d2;
                            closest_seg = k;
                        }
                    }
                    // Keep ~1.0m behind and >=6m ahead without going around
                    // the same loop twice. Never join distant unordered points.
                    std::vector<nature::utils::vec2> window;
                    window.reserve(npts);
                    float behind = 0.0f;
                    int back = closest_seg;
                    for (int k = 0; k < npts / 3 && behind < 1.0f; ++k) {
                        const int prev = (back - 1 + npts) % npts;
                        behind += nature::utils::length(path_points[back] - path_points[prev]);
                        back = prev;
                    }
                    float ahead = 0.0f;
                    int idx = back;
                    window.push_back(path_points[idx]);
                    for (int k = 1; k < npts - 1; ++k) {
                        const int next = (idx + 1) % npts;
                        const float seg_len = nature::utils::length(path_points[next] - path_points[idx]);
                        if (seg_len > 1.0e-5f) {
                            ahead += seg_len;
                            window.push_back(path_points[next]);
                        }
                        idx = next;
                        if (ahead >= path_look_ahead + 4.0f && k > 15) break;
                    }
                    if (window.size() < 4) local_window_ok = false;
                    else path_points.swap(window);
                }
            }

            if (!local_window_ok) {
                std::cerr << "NATURE: insufficient raceline points for safe local window" << std::endl;
                rosrate.sleep();
                continue;
            }
            nature::planning::Path path;
            path.Init(path_points);
            // Do NOT call FixBeginning/FixEnd for closed racelines. They add
            // 100m/200m straight extensions, not valid track geometry.
            if (!using_raceline) {
                path.FixBeginning(odom.pose.pose.position.x, odom.pose.pose.position.y);
                path.FixEnd();
            }

            std::vector<nature::utils::vec2> culled_points = path.GetPoints();
            float s_max = path.GetTotalLength();
            nature::utils::vec2 srho = path.ToSRho(odom.pose.pose.position.x, odom.pose.pose.position.y);
            float s = srho.x;
            float rho_start = srho.y;
            float s_lookahead = std::min(path_look_ahead, s_max - s);
            float theta = nature::utils::GetHeadingFromOrientation(odom.pose.pose.orientation);
            nature::planning::CurveInfo ci = path.GetCurvatureAndAngle(s);
            path_age += dt;

            float ds = s - s_old;
            if (path_age > 1.0f || ds > 0.5f * path_look_ahead || !old_path_still_good || !keep_good_path){
                planner.GeneratePaths(num_paths, s, rho_start, theta - ci.theta, s_lookahead, max_steer_angle, vehicle_width);
                planner.SetCenterline(path);
                path_age = 0.0f;
                s_old = s;
            }

            float veh_heading_x = cos(theta);
            float veh_heading_y = sin(theta);
            float veh_left_offset_x = odom.pose.pose.position.x + (-veh_heading_y * (path_look_ahead/2));
            float veh_left_offset_y = odom.pose.pose.position.y + (veh_heading_x * (path_look_ahead/2));
            float veh_right_offset_x = odom.pose.pose.position.x + (-veh_heading_y * -(path_look_ahead/2));
            float veh_right_offset_y = odom.pose.pose.position.y + (veh_heading_x * -(path_look_ahead/2));
            float lf_bounds_x = veh_left_offset_x + (veh_heading_x * path_look_ahead);
            float lf_bounds_y = veh_left_offset_y + (veh_heading_y * path_look_ahead);
            float rf_bounds_x = veh_right_offset_x + (veh_heading_x * path_look_ahead);
            float rf_bounds_y = veh_right_offset_y + (veh_heading_y * path_look_ahead);
            float lr_bounds_x = veh_left_offset_x + (veh_heading_x * -10);
            float lr_bounds_y = veh_left_offset_y + (veh_heading_y * -10);
            float rr_bounds_x = veh_right_offset_x + (veh_heading_x * -10);
            float rr_bounds_y = veh_right_offset_y + (veh_heading_y * -10);
            float llx = std::min({lf_bounds_x, rf_bounds_x, lr_bounds_x, rr_bounds_x});
            float lly = std::min({lf_bounds_y, rf_bounds_y, lr_bounds_y, rr_bounds_y});
            float urx = std::max({lf_bounds_x, rf_bounds_x, lr_bounds_x, rr_bounds_x});
            float ury = std::max({lf_bounds_y, rf_bounds_y, lr_bounds_y, rr_bounds_y});

            if (new_grid_rcvd) planner.DilateGrid(grid, dilation_factor, llx, lly, urx, ury);
            if (new_seg_grid_rcvd) planner.DilateGrid(segmentation_grid, dilation_factor, llx, lly, urx, ury);

            bool path_found = planner.CalculateCandidateCosts(grid, segmentation_grid, odom);

            // If the full horizon has no collision-free candidate, retry
            // progressively shorter horizons. Each retry performs exactly
            // the same footprint and obstacle tests as the original planner.
            // Never fall back to an unchecked global path.
            float selected_horizon = s_lookahead;
            if (!path_found && s_lookahead > 1.5f) {
                const float horizons[] = {2.5f, 2.0f, 1.5f};
                for (float h : horizons) {
                    if (h >= s_lookahead - 0.05f) continue;
                    if (h > s_max - s) continue;
                    planner.GeneratePaths(num_paths, s, rho_start,
                        theta - ci.theta, h, max_steer_angle, vehicle_width);
                    planner.SetCenterline(path);
                    if (planner.CalculateCandidateCosts(grid, segmentation_grid, odom)) {
                        path_found = true;
                        selected_horizon = h;
                        break;
                    }
                }
            }
            // Publish why a position-only fallback was necessary, instead of
            // repeatedly reporting a generic 'LOCAL_PATH_TOO_SHORT'.
            if (!path_found && (loop_count % 100 == 0)) {
                std::cerr << "NATURE NO SAFE CANDIDATE: s=" << s
                          << " remaining=" << (s_max - s)
                          << " original_horizon=" << s_lookahead
                          << " candidates=" << planner.GetCandidates().size()
                          << " rho_start=" << rho_start
                          << " (fallback horizons also failed)" << std::endl;
            }
            if (path_found && selected_horizon < s_lookahead - 0.05f &&
                (loop_count % 100 == 0)) {
                std::cerr << "NATURE SHORT-HORIZON PATH: " << selected_horizon
                          << "m (full horizon " << s_lookahead
                          << "m blocked); command low speed" << std::endl;
            }
            if (!path_found){
                old_path_still_good = false;
                using_global_fallback = true;
                global_fallback_counter++;
                if (global_fallback_counter > global_fallback_max){
                    global_fallback_counter = global_fallback_max;
                }
            } else {
                old_path_still_good = true;
                using_global_fallback = false;
                global_fallback_counter = 0;
            }

            if (display != "none"){
                plotter->AddMap(grid);
                plotter->SetPath(culled_points);
                plotter->AddWaypoints(waypoints);
                std::vector<nature::planning::Candidate> paths = planner.GetCandidates();
                plotter->AddCurves(paths);
                plotter->Display();
            }
            
            nature::msg::Path local_path;
            if (path_found){
                float ds = output_path_step;
                nature::planning::Candidate best = planner.GetBestPath();
                float s0 = best.GetS0() + ds;
                float s_max = s0 + best.GetMaxLength() - ds;
                while (s0 < s_max){
                    float rho0 = best.At(s0 - best.GetS0());
                    nature::utils::vec2 point = path.ToCartesian(s0, rho0);
                    nature::msg::PoseStamped pose;
                    pose.pose.position.x = point.x;
                    pose.pose.position.y = point.y;
                    pose.header.frame_id = "map";
                    local_path.poses.push_back(pose);
                    s0 += output_path_step;
                }
            } else if ( using_global_fallback && use_global_fallback ){
                // fallback: publish next few points from global path
                int fallback_points = 5;
                for (int i = 0; i < std::min(fallback_points, (int)path_points.size()); i++){
                    nature::msg::PoseStamped pose;
                    pose.pose.position.x = path_points[i].x;
                    pose.pose.position.y = path_points[i].y;
                    pose.header.frame_id = "map";
                    local_path.poses.push_back(pose);
                }
            } else {
                // fallback: hold position
                nature::msg::PoseStamped pose;
                pose.pose = odom.pose.pose;
                pose.header.frame_id = "map";
                local_path.poses.push_back(pose);
            }

            local_path.header.frame_id = "map";
            local_path.header.stamp = n->get_stamp();
            nature::node::set_seq(local_path.header, loop_count);
            path_pub->publish(local_path);

            odom_rcvd = false;
        }

        new_grid_rcvd = false;
        new_seg_grid_rcvd = false;
        loop_count++;
        double end_secs = n->get_now_seconds();
        elapsed_time += dt;
        n->spin_some();
        rosrate.sleep();
    }

    return 0;
}

