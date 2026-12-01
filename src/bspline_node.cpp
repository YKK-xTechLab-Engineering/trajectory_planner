/*
*	File: bspline_navigation_node.cpp
*	---------------
*   Polynomial trajectory with B-Spline navigation (ROS 2 version).
*/

#include <rclcpp/rclcpp.hpp>
#include <map_manager/occupancyMap.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <trajectory_planner/polyTrajOccMap.hpp>
#include <trajectory_planner/bsplineTraj.hpp>
#include <thread>
#include <vector>
#include <iostream>
#include <Eigen/Dense>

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

// Global publishers
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startVisPub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr goalVisPub;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr originalBsplinePub;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr originalCptsPub;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr inputTrajPub;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr inputTrajPointPub;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr originalCptsBeforePub;

bool initStart = false;
visualization_msgs::msg::Marker startMarker;
bool initGoal = false;
visualization_msgs::msg::Marker goalMarker;
Eigen::MatrixXd originCpts;
double controlPointTs;
nav_msgs::msg::Path inputTraj;
Eigen::MatrixXd controlPointsBefore;

// Visualization threads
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

void publishTraj(const Eigen::MatrixXd& controlPoints, const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr& cptPublisher,
                 const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& trajPublisher, std::string ns, double r, double g, double b, double ts) {
    if (controlPoints.cols() == 0) return;

    visualization_msgs::msg::MarkerArray msg;
    for (int i = 0; i < controlPoints.cols(); ++i) {
        visualization_msgs::msg::Marker point;
        point.header.frame_id = "map";
        point.header.stamp = rclcpp::Clock().now();
        point.ns = ns;
        point.id = i;
        point.type = visualization_msgs::msg::Marker::SPHERE;
        point.action = visualization_msgs::msg::Marker::ADD;
        point.pose.position.x = controlPoints(0, i);
        point.pose.position.y = controlPoints(1, i);
        point.pose.position.z = controlPoints(2, i);
        point.lifetime = rclcpp::Duration::from_seconds(0.05);
        point.scale.x = 0.2;
        point.scale.y = 0.2;
        point.scale.z = 0.2;
        point.color.a = 1.0;
        point.color.r = r;
        point.color.g = g;
        point.color.b = b;
        msg.markers.push_back(point);
    }
    cptPublisher->publish(msg);

    nav_msgs::msg::Path traj;
    trajPlanner::bspline bsplineTraj(3, controlPoints, ts);
    for (double t = 0; t <= bsplineTraj.getDuration(); t += 0.1) {
        Eigen::Vector3d p = bsplineTraj.at(t);
        geometry_msgs::msg::PoseStamped ps;
        ps.pose.position.x = p(0);
        ps.pose.position.y = p(1);
        ps.pose.position.z = p(2);
        traj.poses.push_back(ps);
    }
    traj.header.frame_id = "map";
    trajPublisher->publish(traj);
}

// Trajectory publishing thread
void publishTrajThread() {
    rclcpp::Rate rate(30);
    while (rclcpp::ok()) {
        if (!inputTraj.poses.empty()) {
            inputTrajPub->publish(inputTraj);
            publishTraj(originCpts, originalCptsPub, originalBsplinePub, "origin", 0, 0, 1, controlPointTs);
        }
        rate.sleep();
    }
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("bspline_navigation_node");

    // Subscriber for clicked start and goal points
    auto clickedPointSub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10, clickedPointCB);

    // Publishers
    startVisPub = node->create_publisher<visualization_msgs::msg::Marker>("/start_position", 10);
    goalVisPub = node->create_publisher<visualization_msgs::msg::Marker>("/goal_position", 10);
    originalBsplinePub = node->create_publisher<nav_msgs::msg::Path>("/original_trajectory", 10);
    originalCptsPub = node->create_publisher<visualization_msgs::msg::MarkerArray>("/original_control_points", 10);
    inputTrajPub = node->create_publisher<nav_msgs::msg::Path>("/input_traj", 10);
    inputTrajPointPub = node->create_publisher<visualization_msgs::msg::MarkerArray>("/input_traj_point", 10);
    originalCptsBeforePub = node->create_publisher<visualization_msgs::msg::MarkerArray>("/control_points_before", 10);

    // Start visualization threads
    std::thread startVisThread = std::thread(publishStartVis);
    std::thread goalVisThread = std::thread(publishGoalVis);
    std::thread trajVisThread = std::thread(publishTrajThread);

    // Parameters
    double desiredVel, desiredAcc;
    node->declare_parameter("desired_velocity", 1.0);
    node->declare_parameter("desired_acceleration", 1.0);
    node->get_parameter("desired_velocity", desiredVel);
    node->get_parameter("desired_acceleration", desiredAcc);

    // Map manager
    auto map = std::make_shared<mapManager::occMap>(node);
    // map->initMap();

    // Polynomial trajectory planner
    auto polyTraj = std::make_shared<trajPlanner::polyTrajOccMap>(node);
    polyTraj->setMap(map);
    polyTraj->updateDesiredVel(desiredVel);
    polyTraj->updateDesiredAcc(desiredAcc);

    // B-spline trajectory planner
    auto bsplineTraj = std::make_shared<trajPlanner::bsplineTraj>(node);
    bsplineTraj->setMap(map);
    bsplineTraj->updateMaxVel(desiredVel);
    bsplineTraj->updateMaxAcc(desiredAcc);

    // Main loop
    std::vector<double> start, goal;
    std::vector<std::vector<double>> waypoints (2);
    int countLoop = 0;
    rclcpp::Rate rate(10);
    while (rclcpp::ok()) {
        RCLCPP_INFO(node->get_logger(), "----------------------------------------------------");
        RCLCPP_INFO(node->get_logger(), "[Planner Node]: Request No. %d", countLoop + 1);

        if (firstTime) {
            RCLCPP_INFO(node->get_logger(), "[Planner Node]: Wait for start point...");
        }

        while (rclcpp::ok()) {
            if (newMsg) {
                if (firstTime) {
                    start = newPoint;
                    firstTime = false;
                    newMsg = false;
                } else {
                    start = goal;
                }

                RCLCPP_INFO(node->get_logger(), "[Planner Node]: Start point OK. (%.2f, %.2f, %.2f)", start[0], start[1], start[2]);
                waypoints[0] = start;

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

                startVisPub->publish(startMarker);
                break;
            }
            rclcpp::spin_some(node);
            rate.sleep();
        }

        RCLCPP_INFO(node->get_logger(), "[Planner Node]: Wait for goal point...");

        while (rclcpp::ok()) {
            if (newMsg) {
                goal = newPoint;
                newMsg = false;

                RCLCPP_INFO(node->get_logger(), "[Planner Node]: Goal point OK. (%.2f, %.2f, %.2f)", goal[0], goal[1], goal[2]);
                waypoints[1] = goal;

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

                goalVisPub->publish(goalMarker);
                break;
            }
            rclcpp::spin_some(node);
            rate.sleep();
        }

        std::vector<Eigen::Vector3d> startEndConditions;
        Eigen::Vector3d currVel(0.0, 0.0, 0.0);
        Eigen::Vector3d currAcc(0.0, 0.0, 0.0);
        Eigen::Vector3d endVel(0.0, 0.0, 0.0);
        Eigen::Vector3d endAcc(0.0, 0.0, 0.0);

        startEndConditions.push_back(currVel);
        startEndConditions.push_back(endVel);
        startEndConditions.push_back(currAcc);
        startEndConditions.push_back(endAcc);

        // Min snap trajectory generation
        nav_msgs::msg::Path waypointsMsg;
        geometry_msgs::msg::PoseStamped pStart, pGoal;

        pStart.pose.position.x = waypoints[0][0];
        pStart.pose.position.y = waypoints[0][1];
        pStart.pose.position.z = waypoints[0][2];

        pGoal.pose.position.x = waypoints[1][0];
        pGoal.pose.position.y = waypoints[1][1];
        pGoal.pose.position.z = waypoints[1][2];

        waypointsMsg.poses = {pStart, pGoal};
        polyTraj->updatePath(waypointsMsg, startEndConditions);
        polyTraj->makePlan(false);

        // Adjust input trajectory length
        nav_msgs::msg::Path adjustedInputPolyTraj;
        bool satisfyDistanceCheck = false;
        double initTs = bsplineTraj->getInitTs();
        double dtTemp = initTs;
        double finalTimeTemp;

        auto startTime = node->now();
        while (rclcpp::ok()) {
            auto currTime = node->now();
            if ((currTime - startTime).seconds() >= 0.05) {
                RCLCPP_WARN(node->get_logger(), "[AutoFlight]: Exceed path check time. Use the best.");
                break;
            }

            nav_msgs::msg::Path inputPolyTraj = polyTraj->getTrajectory(dtTemp);
            satisfyDistanceCheck = bsplineTraj->inputPathCheck(inputPolyTraj, adjustedInputPolyTraj, dtTemp, finalTimeTemp);
            if (satisfyDistanceCheck) break;

            dtTemp *= 0.8;
        }
        inputTraj = adjustedInputPolyTraj;

        // B-spline trajectory
        bool updateSuccess = bsplineTraj->updatePath(inputTraj, startEndConditions);
        controlPointsBefore = bsplineTraj->getControlPoints();
        if (updateSuccess) {
            bool planSuccess = bsplineTraj->makePlan();
            originCpts = bsplineTraj->getControlPoints();
            RCLCPP_INFO(node->get_logger(), "Original Plan success: %d", planSuccess);
        }
        controlPointTs = bsplineTraj->getControlPointTs();

        firstTime = true;
        ++countLoop;
        RCLCPP_INFO(node->get_logger(), "----------------------------------------------------");
    }


    return 0;
}

