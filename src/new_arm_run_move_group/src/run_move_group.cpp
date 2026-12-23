// MoveIt で指定した姿勢への軌道を計画・実行し、必要に応じて Servo の操作に戻す。
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cstdlib>
#include <exception>
#include <future>
#include <string>
#include <thread>

namespace
{
const auto LOGGER = rclcpp::get_logger("move_group_demo");
// 引数なしで呼び出し、成功フラグとメッセージを受け取る ROS 2 サービス型の別名。
using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

// Servo の一時停止・再開を要求するサービスを呼び出す。
bool callServo(const rclcpp::Client<Trigger>::SharedPtr& client)
{
  if (!client->wait_for_service(3s)) {
    RCLCPP_ERROR(LOGGER, "Servo service is unavailable: %s", client->get_service_name());
    return false;
  }

  // 非同期に要求を送り、応答は最大3秒待つ。タイムアウトした要求は待機リストから外す。
  auto request = client->async_send_request(std::make_shared<Trigger::Request>());
  if (request.wait_for(3s) != std::future_status::ready) {
    client->remove_pending_request(request);
    RCLCPP_ERROR(LOGGER, "Servo service did not respond: %s", client->get_service_name());
    return false;
  }
  const auto response = request.get();
  if (!response->success) {
    RCLCPP_ERROR(LOGGER, "%s failed: %s", client->get_service_name(), response->message.c_str());
  }
  return response->success;
}

bool addObstacle(const std::string& planning_frame)
{
  moveit_msgs::msg::CollisionObject box;
  box.header.frame_id = planning_frame;
  box.id = "box1";
  box.operation = moveit_msgs::msg::CollisionObject::ADD;

  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape_msgs::msg::SolidPrimitive::BOX;
  shape.dimensions = {0.1, 1.5, 0.5};

  geometry_msgs::msg::Pose box_pose;
  box_pose.orientation.w = 1.0;
  box_pose.position.x = 0.48;
  box_pose.position.z = 0.25;
  box.primitives.push_back(shape);
  box.primitive_poses.push_back(box_pose);

  // move_group が箱を登録したことを確認してから計画する。
  //applyCollisionObject() は、登録に成功したかどうかを返す。
  moveit::planning_interface::PlanningSceneInterface planning_scene;
  if (!planning_scene.applyCollisionObject(box)) {
    RCLCPP_ERROR(LOGGER, "Could not add '%s' to the planning scene.", box.id.c_str());
    return false;
  }
  RCLCPP_INFO(LOGGER, "Added '%s' to the planning scene in frame '%s'.",
              box.id.c_str(), planning_frame.c_str());
  return true;
}

// new_arm を現在の姿勢から SRDF の指定された名前付き姿勢へ移動させる。
int moveToPose(const rclcpp::Node::SharedPtr& node, const std::string& pose)
{
  moveit::planning_interface::MoveGroupInterface move_group(
      node, "new_arm", nullptr, rclcpp::Duration::from_seconds(10.0));

  if (!addObstacle(move_group.getPlanningFrame())) {
    return EXIT_FAILURE;
  }
  if (pose == "none" || pose.empty()) {
    RCLCPP_INFO(LOGGER, "No target pose specified. Skipping motion.");
    return EXIT_SUCCESS;
  }

  // /joint_states から現在の関節状態を取得できるまで最大5秒待つ。
  if (!move_group.getCurrentState(5.0)) {
    RCLCPP_ERROR(LOGGER, "No current joint state. Check /joint_states and /clock.");
    return EXIT_FAILURE;
  }

  // SRDF の名前付き姿勢を目標に設定する。
  if (!move_group.setNamedTarget(pose)) {
    RCLCPP_ERROR(LOGGER, "Could not set named target '%s' for planning group 'new_arm'.", pose.c_str());
    return EXIT_FAILURE;
  }

  // 現在の関節状態を始点にして、最大10秒で動作計画を立てる。
  move_group.setStartStateToCurrentState();
  move_group.setPlanningTime(10.0);
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto planning_result = move_group.plan(plan);
  if (planning_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(LOGGER, "Planning failed (MoveIt error %d).", planning_result.val);
    return EXIT_FAILURE;
  }

  if (plan.trajectory_.joint_trajectory.points.empty()) {
    RCLCPP_ERROR(LOGGER, "Planning returned an empty joint trajectory.");
    return EXIT_FAILURE;
  }

  // 計画した軌道を実行し、結果を確認する。
  const auto execution_result = move_group.execute(plan);
  if (execution_result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(LOGGER, "Execution failed (MoveIt error %d).", execution_result.val);
    return EXIT_FAILURE;
  }
  RCLCPP_INFO(LOGGER, "Controller reported successful execution.");
  return EXIT_SUCCESS;
}
}  // namespace

int main(int argc, char** argv)
{
  // ROS 2 を初期化し、launch から渡されたパラメータをノードに自動で宣言する。
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("move_group_interface", node_options);
  std::string pose = "none";
  node->get_parameter("pose", pose);
  // manage_servo が true のときは、計画・実行の前後で Servo を一時停止・再開する。
  bool manage_servo = false;
  node->get_parameter("manage_servo", manage_servo);

  // サービス応答や関節状態を受信できるよう、ROS のコールバックを別スレッドで処理する。
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  int result = EXIT_FAILURE;
  rclcpp::Client<Trigger>::SharedPtr resume_servo;
  bool pause_requested = false;
  try {
    if (manage_servo && pose != "none" && !pose.empty()) {
      // Servo を再始動し、軌道実行後の関節位置から保持位置を初期化する。
      resume_servo = node->create_client<Trigger>("/servo_node/start_servo");
      auto pause_servo = node->create_client<Trigger>("/servo_node/pause_servo");
      // 一時停止と再開の両方が利用でき、一時停止に成功したら軌道計画へ進む。
      if (resume_servo->wait_for_service(3s) && pause_servo->wait_for_service(3s)) {
        pause_requested = true;
        if (callServo(pause_servo)) {
          RCLCPP_INFO(LOGGER, "Servo paused for planned motion.");
          result = moveToPose(node, pose);
        }
      } else {
        RCLCPP_ERROR(LOGGER, "Servo pause/resume services are unavailable. Motion canceled.");
      }
    } else {
      result = moveToPose(node, pose);
    }
  } catch (const std::exception& error) {
    RCLCPP_ERROR(LOGGER, "%s", error.what());
  }

  // 計画や実行に失敗した場合も、一時停止を要求していれば Servo の再開を試みる。
  if (pause_requested && rclcpp::ok()) {
    try {
      if (callServo(resume_servo)) {
        RCLCPP_INFO(LOGGER, "Servo resumed for teleoperation.");
      } else {
        result = EXIT_FAILURE;
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR(LOGGER, "Could not resume Servo: %s", error.what());
      result = EXIT_FAILURE;
    }
  }

  // ROS 2 を停止し、コールバックを処理するスレッドの終了を待つ。
  rclcpp::shutdown();
  spin_thread.join();
  return result;
}
