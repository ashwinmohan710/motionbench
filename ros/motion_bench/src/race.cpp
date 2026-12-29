// Runs four OMPL planners, through MoveIt 2, on every problem in a text file.
// For each try it records whether a path was found, the planning time and the joint trajectory.
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;

namespace {

const std::vector<std::string> PLANNERS = {"RRTConnect", "RRTstar", "PRM", "BKPIECE"};
constexpr double BUDGET_SECONDS = 3.0;

struct Problem {
  std::string family;
  int index = 0;
  std::vector<double> start, goal;
  std::vector<moveit_msgs::msg::CollisionObject> objects;
};

std::vector<Problem> read(const std::string& path) {
  std::ifstream in(path);
  std::vector<Problem> problems;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream words(line);
    std::string kind;
    words >> kind;
    if (kind == "problem") {
      problems.emplace_back();
      words >> problems.back().family >> problems.back().index;
    } else if (kind == "start" || kind == "goal") {
      auto& joints = kind == "start" ? problems.back().start : problems.back().goal;
      for (double q; words >> q;) joints.push_back(q);
    } else if (kind == "box" || kind == "cylinder" || kind == "sphere") {
      moveit_msgs::msg::CollisionObject object;
      shape_msgs::msg::SolidPrimitive shape;
      words >> object.id;
      shape.type = kind == "box"        ? shape_msgs::msg::SolidPrimitive::BOX
                   : kind == "cylinder" ? shape_msgs::msg::SolidPrimitive::CYLINDER
                                        : shape_msgs::msg::SolidPrimitive::SPHERE;
      const int sizes = kind == "box" ? 3 : kind == "cylinder" ? 2 : 1;
      for (int i = 0; i < sizes; ++i) {
        double value;
        words >> value;
        shape.dimensions.push_back(value);
      }
      geometry_msgs::msg::Pose pose;
      words >> pose.position.x >> pose.position.y >> pose.position.z >> pose.orientation.x >> pose.orientation.y >>
          pose.orientation.z >> pose.orientation.w;
      object.header.frame_id = "panda_link0";
      object.primitives.push_back(shape);
      object.primitive_poses.push_back(pose);
      object.operation = moveit_msgs::msg::CollisionObject::ADD;
      problems.back().objects.push_back(object);
    }
  }
  return problems;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("race", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto problems = read(node->get_parameter("problems").as_string());
  std::ofstream out(node->get_parameter("out").as_string());
  out.precision(5);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  MoveGroupInterface arm(node, "panda_arm");
  PlanningSceneInterface scene;
  arm.setPlanningPipelineId("ompl");
  arm.setPlanningTime(BUDGET_SECONDS);
  arm.setNumPlanningAttempts(1);

  out << "{\"budget\":" << BUDGET_SECONDS << ",\"runs\":[";
  bool first_run = true;
  std::vector<std::string> present;
  for (const auto& problem : problems) {
    if (!present.empty()) scene.removeCollisionObjects(present);
    present.clear();
    for (const auto& object : problem.objects) present.push_back(object.id);
    scene.applyCollisionObjects(problem.objects);

    for (const auto& planner : PLANNERS) {
      moveit::core::RobotState start(arm.getRobotModel());
      start.setToDefaultValues();
      start.setJointGroupPositions("panda_arm", problem.start);
      // Open the gripper: the goals reach around a can, and closed fingers would be inside it.
      const double open = 0.04;
      start.setJointPositions("panda_finger_joint1", &open);
      start.setJointPositions("panda_finger_joint2", &open);
      start.update();
      arm.setStartState(start);
      const bool in_bounds = arm.setJointValueTarget(problem.goal);
      arm.setPlannerId(planner);
      MoveGroupInterface::Plan plan;
      const auto code = arm.plan(plan);
      const bool ok = code == moveit::core::MoveItErrorCode::SUCCESS;

      out << (first_run ? "" : ",") << "\n{\"family\":\"" << problem.family << "\",\"index\":" << problem.index
          << ",\"planner\":\"" << planner << "\",\"ok\":" << (ok ? "true" : "false") << ",\"code\":" << code.val
          << ",\"goal_in_bounds\":" << (in_bounds ? "true" : "false") << ",\"seconds\":" << (ok ? plan.planning_time : 0.0)
          << ",\"points\":[";
      first_run = false;
      if (ok) {
        bool first_point = true;
        for (const auto& point : plan.trajectory.joint_trajectory.points) {
          out << (first_point ? "" : ",") << "["
              << point.time_from_start.sec + point.time_from_start.nanosec * 1e-9;
          for (double q : point.positions) out << "," << q;
          out << "]";
          first_point = false;
        }
      }
      out << "]}";
      out.flush();
      RCLCPP_INFO(node->get_logger(), "%s %d %s %s %.3f", problem.family.c_str(), problem.index, planner.c_str(),
                  ok ? "solved" : "failed", ok ? plan.planning_time : 0.0);
    }
  }
  out << "]}\n";
  out.close();
  rclcpp::shutdown();
  spinner.join();
  return 0;
}
