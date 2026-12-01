/*
*	File: poly_RRT_node.cpp
*	---------------
*   polynomial trajectory with RRT for two points
*/
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <global_planner/rrtOctomap.h>
#include <trajectory_planner/polyTrajOctomap.hpp>
#include <thread>
#include <vector>
#include <iostream>

using std::cout;
using std::endl;


bool newMsg = false;
std::vector<double> newPoint {0, 0, 1.0};

void clickedPointCB(const geometry_msgs::msg::PoseStamped::SharedPtr cp){
	newPoint[0] = cp->pose.position.x;
	newPoint[1] = cp->pose.position.y;
	newPoint[2] = 1.0; // set height to be 1.0 m
	newMsg = true;
}

rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr startVisPub_;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr goalVisPub_;
rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr clickedPointSub_;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub_;
bool initStart = false;
visualization_msgs::msg::Marker startMarker;
bool initGoal = false;
visualization_msgs::msg::Marker goalMarker;

void publishStartVis(){
	rclcpp::Rate rate(10);
	while (rclcpp::ok()){
		if (initStart){
			startVisPub_->publish(startMarker);
		}
		rate.sleep();
	}
}

void publishGoalVis(){
	rclcpp::Rate rate(10);
	while (rclcpp::ok()){
		if (initGoal){
			goalVisPub_->publish(goalMarker);
		}
		rate.sleep();
	}
}	

int main(int argc, char** argv){
	rclcpp::init(argc, argv);
	auto node = std::make_shared<rclcpp::Node>("Poly_RRT_test_node");

	// subscriber for clicked start and goal:
	clickedPointSub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>("/clicked_point", 10, clickedPointCB);
	posePub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("/trajectory_pose", 10);
	startVisPub_ = node->create_publisher<visualization_msgs::msg::Marker>("/start_position", 10);
    goalVisPub_ = node->create_publisher<visualization_msgs::msg::Marker>("/goal_position", 10);
	std::thread startVisWorker_ = std::thread(publishStartVis);
	std::thread goalVisWorker_ = std::thread(publishGoalVis);
	
	const int N = 3; // dimension
	globalPlanner::rrtOctomap<N> rrtplanner (node);
	cout << rrtplanner << endl;

	trajPlanner::polyTrajOctomap polyPlanner (node);
	cout << polyPlanner << endl;

	int countLoop = 0;
	rclcpp::Rate rate(10);
	while (rclcpp::ok()){
		cout << "----------------------------------------------------" << endl;
		cout << "[Planner Node]: Request No. " << countLoop+1 << endl;
		cout << "[Planner Node]: Wait for start point..." << endl;
		while (rclcpp::ok()){
			if (newMsg){
				std::vector<double> start = newPoint;
				rrtplanner.updateStart(start);
				newMsg = false;
				cout << "[Planner Node]: start point OK. (" << start[0] << " " << start[1] << " " << start[2] << ")" << endl;
				
				// visualization:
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

		cout << "[Planner Node]: Wait for goal point..." << endl;
		while (rclcpp::ok()){
			if (newMsg){
				std::vector<double> goal = newPoint;
				rrtplanner.updateGoal(goal);
				newMsg = false;
				cout << "[Planner Node]: goal point OK. (" << goal[0] << " " << goal[1] << " " << goal[2] << ")" << endl;
				
				// visualizaiton:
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
		rrtplanner.makePlan(path);


		// generate trajectory:
		polyPlanner.updatePath(path);
		polyPlanner.makePlan();
		double duration = polyPlanner.getDuration();
		cout << "[Planner Node]: Duration: " << duration << "s." << endl;

		++countLoop;
		cout << "----------------------------------------------------" << endl;
	}

    startVisWorker_.join();
    goalVisWorker_.join();
    rclcpp::shutdown();
	return 0;
}
