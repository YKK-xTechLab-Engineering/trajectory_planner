/*
*	File: poly_RRTStar_goal_node.cpp
*	---------------
*   Polynomial trajectory with RRT* navigation (ROS 2 version).
*/

#include <rclcpp/rclcpp.hpp>
#include <global_planner/rrtStarOctomap.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <trajectory_planner/polyTrajOctomap.hpp>
#include <thread>
#include <vector>
#include <iostream>

using std::cout;
using std::endl;

bool firstTime = true;
bool newMsg = false;
std::vector<double> newPoint{0, 0, 1.0};

void clickedPointCB(const geometry_msgs::msg::PoseStamped::SharedPtr cp) {
    newPoint[0] = cp->pose.position.x;
    newPoint[1] = cp->pose.position.y;
    newPoint[2] = 1.0; // Set height to 1.0 m
    newMsg = true;

    RCLCPP_INFO(rclcpp::get_logger("Callback"), "New point received: (%.2f, %.2f, %.2f)", newPoint[0], newPoint[1], newPoint[2]);
}

rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startVisPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr goalVisPub;
bool initStart = false;
visualization_msgs::msg::Marker startMarker;
bool initGoal = false;
visualization_msgs::msg::Marker goalMarker;

void publishStartVis() {
    rclcpp::Rate rate(10);
    while (rclcpp::ok()) {
        if (initStart) {
            startVisPub->publish(startMarker);
        }
        rate.sleep();
    }
}

void publishGoalVis() {
    rclcpp::Rate rate(10);
    while (rclcpp::ok()) {
        if (initGoal) {
            goalVisPub->publish(goalMarker);
        }
        rate.sleep();
    }
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("Poly_RRT_goal_test_node");

    // Subscriber for clicked start and goal points
    auto clickedPointSub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/clicked_point", 10, clickedPointCB);

    // Publishers
    auto posePub = node->create_publisher<geometry_msgs::msg::PoseStamped>("/trajectory_pose", 10);
    startVisPub = node->create_publisher<visualization_msgs::msg::Marker>("/start_position", 10);
    goalVisPub = node->create_publisher<visualization_msgs::msg::Marker>("/goal_position", 10);

    // Threads for visualization
    std::thread startVisWorker = std::thread(publishStartVis);
    std::thread goalVisWorker = std::thread(publishGoalVis);

    const int N = 3; // Dimension
    globalPlanner::rrtStarOctomap<N> rrtStarPlanner(node);
    RCLCPP_INFO(node->get_logger(), "Initialized RRT* Planner");

    trajPlanner::polyTrajOctomap polyPlanner(node);
    RCLCPP_INFO(node->get_logger(), "Initialized Polynomial Trajectory Planner");

    std::vector<double> start;
    std::vector<double> goal;
    int countLoop = 0;
    rclcpp::Rate rate(10);

    while (rclcpp::ok()) {
        RCLCPP_INFO(node->get_logger(), "----------------------------------------------------");
        RCLCPP_INFO(node->get_logger(), "[Planner Node]: Request No. %d", countLoop + 1);

        if (firstTime) {
            RCLCPP_INFO(node->get_logger(), "[Planner Node]: Waiting for start point...");
        }

        // Wait for start point
        while (rclcpp::ok()) {
            if (newMsg) {
                if (firstTime) {
                    start = newPoint;
                    firstTime = false;
                    newMsg = false;
                } else {
                    start = goal;
                }

                rrtStarPlanner.updateStart(start);

                RCLCPP_INFO(node->get_logger(), "[Planner Node]: Start point set: (%.2f, %.2f, %.2f)", start[0], start[1], start[2]);

                // Visualization
                initStart = true;
                initGoal = false;
                startMarker.header.frame_id = "map";
                startMarker.header.stamp = node->now();
                startMarker.ns = "start_vis";
                startMarker.id = 0;
                startMarker.type = visualization_msgs::msg::Marker::SPHERE;
                startMarker.action = visualization_msgs::msg::Marker::ADD;
                startMarker.pose.position.x = start[0];
                startMarker.pose.position.y = start[1];
                startMarker.pose.position.z = start[2];
                startMarker.lifetime = rclcpp::Duration::from_seconds(0.5);
                startMarker.scale.x = 0.4;
                startMarker.scale.y = 0.4;
                startMarker.scale.z = 0.4;
                startMarker.color.a = 0.7;
                startMarker.color.r = 1.0;
                startMarker.color.g = 0.5;
                startMarker.color.b = 1.0;
                break;
            }
            rclcpp::spin_some(node);
            rate.sleep();
        }

        RCLCPP_INFO(node->get_logger(), "[Planner Node]: Waiting for goal point...");

        // Wait for goal point
        while (rclcpp::ok()) {
            if (newMsg) {
                goal = newPoint;
                rrtStarPlanner.updateGoal(goal);
                newMsg = false;

                RCLCPP_INFO(node->get_logger(), "[Planner Node]: Goal point set: (%.2f, %.2f, %.2f)", goal[0], goal[1], goal[2]);

                // Visualization
                initGoal = true;
                goalMarker.header.frame_id = "map";
                goalMarker.header.stamp = node->now();
                goalMarker.ns = "goal_vis";
                goalMarker.id = 0;
                goalMarker.type = visualization_msgs::msg::Marker::SPHERE;
                goalMarker.action = visualization_msgs::msg::Marker::ADD;
                goalMarker.pose.position.x = goal[0];
                goalMarker.pose.position.y = goal[1];
                goalMarker.pose.position.z = goal[2];
                goalMarker.lifetime = rclcpp::Duration::from_seconds(0.5);
                goalMarker.scale.x = 0.4;
                goalMarker.scale.y = 0.4;
                goalMarker.scale.z = 0.4;
                goalMarker.color.a = 0.7;
                goalMarker.color.r = 0.2;
                goalMarker.color.g = 1.0;
                goalMarker.color.b = 0.2;
                break;
            }
            rclcpp::spin_some(node);
            rate.sleep();
        }

        // Generate waypoint path
        nav_msgs::msg::Path path;
        rrtStarPlanner.makePlan(path);

        // Generate trajectory
        polyPlanner.updatePath(path);
        polyPlanner.makePlan();
        double duration = polyPlanner.getDuration();
        RCLCPP_INFO(node->get_logger(), "[Planner Node]: Trajectory duration: %.2f seconds.", duration);

        // Publish trajectory poses over time
        rclcpp::Time startTime = node->now();
        rclcpp::Time currTime = node->now();
        rclcpp::Rate trajRate(50);
        double dt = (currTime - startTime).seconds();
        geometry_msgs::msg::PoseStamped p;

        while (dt <= duration) {
            currTime = node->now();
            dt = (currTime - startTime).seconds();

            if (dt > duration) {
                break;
            }

            p = polyPlanner.getPose(dt);
            posePub->publish(p);
            trajRate.sleep();
        }

        // Prepare for next iteration
        goal[0] = p.pose.position.x;
        goal[1] = p.pose.position.y;
        goal[2] = p.pose.position.z;

        if (goal[0] == 0 && goal[1] == 0 && goal[2] == 0) { // Fix corner case
            firstTime = true;
        }

        ++countLoop;
        RCLCPP_INFO(node->get_logger(), "----------------------------------------------------");
    }

    // Join threads
    startVisWorker.join();
    goalVisWorker.join();

    rclcpp::shutdown();
    return 0;
}
