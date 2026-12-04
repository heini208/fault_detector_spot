// In-process native planning only: no driver, action client, or trajectory execution.
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <urdf_parser/urdf_parser.h>
#include <yaml-cpp/yaml.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/ompl_interface/ompl_interface.h>
#include <moveit/ompl_interface/model_based_planning_context.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/robot_state/conversions.h>

void require(bool condition, const std::string& message)
{
  if (!condition) throw std::runtime_error(message);
}

std::string read(const std::string& path)
{
  std::ifstream input(path, std::ios::binary);
  require(bool(input), "Cannot read " + path);
  return std::string(std::istreambuf_iterator<char>(input), {});
}

collision_detection::CollisionResult collisions(
    const planning_scene::PlanningScenePtr& scene, const moveit::core::RobotState& state)
{
  collision_detection::CollisionRequest request;
  // Match the native arm planner's scope. Passive leg/body contacts in the
  // illustrative initial_positions.yaml do not establish whole-body safety.
  request.group_name = "arm";
  request.contacts = true;
  request.max_contacts = 100;
  collision_detection::CollisionResult result;
  scene->checkCollision(request, result, state);
  return result;
}

int main(int argc, char** argv)
{
  try
  {
    require(argc == 3, "Expected config directory and serialized head attachment");
    const std::string config = argv[1];
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("native_moveit_check", rclcpp::NodeOptions()
        .start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false));
    auto urdf = urdf::parseURDF(read(config + "/spot.urdf"));
    require(bool(urdf), "URDF parse failed");
    auto srdf = std::make_shared<srdf::Model>();
    require(srdf->initString(*urdf, read(config + "/spot.srdf")), "SRDF parse failed");
    auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    for (const auto link : model->getLinkModels())
      require(link->getShapes().size() == urdf->getLink(link->getName())->collision_array.size(),
              "Robot collision geometry did not load for " + link->getName());
    for (const auto& entry : YAML::LoadFile(config + "/joint_limits.yaml")["joint_limits"])
    {
      const auto limit = entry.second;
      if (!limit["has_position_limits"] || !limit["has_position_limits"].as<bool>()) continue;
      const auto name = entry.first.as<std::string>();
      auto bounds = model->getVariableBounds(name);
      bounds.position_bounded_ = true;
      bounds.min_position_ = limit["min_position"].as<double>();
      bounds.max_position_ = limit["max_position"].as<double>();
      model->getJointModel(name)->setVariableBounds(name, bounds);
    }
    auto scene = std::make_shared<planning_scene::PlanningScene>(model);
    auto& start = scene->getCurrentStateNonConst();
    start.setToDefaultValues();
    for (const auto& joint : YAML::LoadFile(config + "/initial_positions.yaml"))
      start.setVariablePosition(joint.first.as<std::string>(), joint.second.as<double>());
    start.update();

    const auto bytes = read(argv[2]);
    rclcpp::SerializedMessage serialized(bytes.size());
    auto& buffer = serialized.get_rcl_serialized_message();
    std::memcpy(buffer.buffer, bytes.data(), bytes.size());
    buffer.buffer_length = bytes.size();
    moveit_msgs::msg::AttachedCollisionObject head;
    rclcpp::Serialization<moveit_msgs::msg::AttachedCollisionObject>().deserialize_message(&serialized, &head);
    require(head.link_name == "sensor_head_slot" && head.object.meshes.size() == 1,
            "Expected production slot attachment with one sensor mesh");
    require(scene->processAttachedCollisionObjectMsg(head), "Head attachment rejected");
    require(start.hasAttachedBody(head.object.id), "Sensor head was not attached");
    require(start.satisfiesBounds() && !collisions(scene, start).collision, "Start is invalid");
    auto goal = start;
    goal.setVariablePosition("arm_sh0", 0.4);
    goal.update();
    require(goal.satisfiesBounds() && !collisions(scene, goal).collision, "Clear goal is invalid");

    const auto ompl_config = YAML::LoadFile(config + "/ompl_planning.yaml");
    const auto planner_id = ompl_config["arm"]["planner_configs"][0].as<std::string>();
    planning_interface::PlannerConfigurationSettings settings;
    settings.name = settings.group = "arm";
    for (const auto& entry : ompl_config["planner_configs"][planner_id])
      settings.config[entry.first.as<std::string>()] = entry.second.as<std::string>();
    settings.config["longest_valid_segment_fraction"] =
        ompl_config["arm"]["longest_valid_segment_fraction"].as<std::string>();
    ompl_interface::OMPLInterface planner(model, {{"arm", settings}}, node, "ompl");
    planning_interface::MotionPlanRequest request;
    request.group_name = "arm";
    request.allowed_planning_time = 2.0;
    request.num_planning_attempts = 1;
    request.workspace_parameters.header.frame_id = model->getModelFrame();
    request.workspace_parameters.min_corner.x = request.workspace_parameters.min_corner.y =
        request.workspace_parameters.min_corner.z = -2.0;
    request.workspace_parameters.max_corner.x = request.workspace_parameters.max_corner.y =
        request.workspace_parameters.max_corner.z = 2.0;
    moveit::core::robotStateToRobotStateMsg(start, request.start_state);
    const auto group = model->getJointModelGroup("arm");
    request.goal_constraints = {kinematic_constraints::constructGoalConstraints(goal, group, 1e-4)};

    auto solve = [&](bool expected_success) {
      moveit_msgs::msg::MoveItErrorCodes error;
      auto context = planner.getPlanningContext(scene, request, error);
      require(bool(context), "Native planning context unavailable: " + std::to_string(error.val));
      planning_interface::MotionPlanResponse response;
      const bool solved = context->solve(response);
      require(solved == expected_success, "Unexpected native solver outcome");
      require((response.error_code_.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) == expected_success,
              "Solver result and error code disagree");
      if (!solved) return;
      const auto path = response.trajectory_;
      require(path && path->getWayPointCount() >= 2, "Planner returned no moving trajectory");
      require(path->getFirstWayPoint().distance(start, group) < 1e-3, "Wrong path start");
      require(path->getLastWayPoint().distance(goal, group) < 1e-3, "Wrong path goal");
      // Check returned states and ten subdivisions of each edge independently
      // of OMPL's success flag. This is sampled validation, not a continuous proof.
      for (std::size_t i = 1; i < path->getWayPointCount(); ++i)
        for (int fraction = 0; fraction <= 10; ++fraction)
        {
          auto sample = path->getWayPoint(i - 1);
          sample.interpolate(path->getWayPoint(i), fraction / 10.0, sample);
          sample.update();
          require(sample.hasAttachedBody(head.object.id), "Trajectory lost the attached head");
          require(sample.satisfiesBounds() && !collisions(scene, sample).collision,
                  "Native trajectory contains an invalid sampled state");
        }
    };
    solve(true);

    // The test mesh is centered 0.10 m along hand X; only it reaches this box.
    const auto center = goal.getGlobalLinkTransform("hand") * Eigen::Vector3d(0.1, 0, 0);
    moveit_msgs::msg::CollisionObject obstacle;
    obstacle.id = "target_obstacle";
    obstacle.header.frame_id = model->getModelFrame();
    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions = {0.08, 0.08, 0.08};
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    pose.position.x = center.x(); pose.position.y = center.y(); pose.position.z = center.z();
    obstacle.primitives = {box}; obstacle.primitive_poses = {pose};
    obstacle.operation = obstacle.ADD;
    require(scene->processCollisionObjectMsg(obstacle), "Obstacle rejected");
    require(!collisions(scene, start).collision, "Obstacle blocks start instead of goal");
    const auto blocked = collisions(scene, goal);
    const auto pair = std::minmax(head.object.id, obstacle.id);
    require(blocked.collision && blocked.contacts.count({pair.first, pair.second}) == 1,
            "Missing sensor-head/obstacle collision");
    auto bare_goal = goal;
    bare_goal.clearAttachedBodies();
    require(!collisions(scene, bare_goal).collision, "Goal also blocked without sensor head");
    solve(false);

    obstacle.operation = obstacle.REMOVE;
    require(scene->processCollisionObjectMsg(obstacle), "Obstacle removal rejected");
    require(!collisions(scene, goal).collision, "Goal remains blocked after removal");
    solve(true);
    std::cout << "NATIVE_MOVEIT_PASS clear_plan head_only_block restored_plan\n";
    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception& exception)
  {
    std::cerr << "Native MoveIt verification failed: " << exception.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
