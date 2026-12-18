// Copyright (c) 2026 Zeyad Kandil

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "ik_arm/action/compute_ik.hpp"
#include "ik_arm/ik_arm_node.hpp"

namespace ik_arm
{
namespace
{

using ComputeIK = ik_arm::action::ComputeIK;
using namespace std::chrono_literals;

geometry_msgs::msg::Pose makePose(double x, double y, double z)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  return pose;
}

class JointStateProbe : public rclcpp::Node
{
public:
  JointStateProbe()
  : Node("ik_action_test_probe")
  {
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        joints_ = msg->position;
        received_ = true;
      });
  }

  bool waitForState(std::vector<double> & out, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (received_) {
          out = joints_;
          return true;
        }
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  std::vector<double> latest()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return joints_;
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  std::mutex mutex_;
  std::vector<double> joints_;
  bool received_ = false;
};

double maxAbsDiff(const std::vector<double> & a, const std::vector<double> & b)
{
  if (a.size() != b.size()) {
    return std::numeric_limits<double>::infinity();
  }
  double diff = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    diff = std::max(diff, std::abs(a[i] - b[i]));
  }
  return diff;
}

}  // namespace

TEST(IKArmActionTest, ReachableSucceedsAndUnreachableAbortsWithoutMotion)
{
  rclcpp::init(0, nullptr);

  auto server = std::make_shared<IKArmNode>();
  auto probe = std::make_shared<JointStateProbe>();

  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(server);
  executor->add_node(probe);
  std::thread spinner([executor]() {executor->spin();});

  auto client = rclcpp_action::create_client<ComputeIK>(probe, "/compute_ik");
  ASSERT_TRUE(client->wait_for_action_server(10s));

  std::vector<double> initial;
  ASSERT_TRUE(probe->waitForState(initial, 3000ms));

  // Reachable goal: a small move from the zero/home configuration.
  geometry_msgs::msg::Pose reachable = makePose(0.45, 0.0, 0.75);
  auto goal = std::make_shared<ComputeIK::Goal>();
  goal->target_pose = reachable;
  auto goal_future = client->async_send_goal(*goal);
  ASSERT_EQ(goal_future.wait_for(10s), std::future_status::ready);
  auto goal_handle = goal_future.get();
  ASSERT_NE(goal_handle, nullptr);
  auto result_future = client->async_get_result(goal_handle);
  ASSERT_EQ(result_future.wait_for(30s), std::future_status::ready);
  auto wrapped = result_future.get();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_TRUE(wrapped.result->success);
  ASSERT_EQ(wrapped.result->joint_positions.size(), 6U);

  // Wait for the arm's smooth controller to reach the IK solution.
  bool moved = false;
  const auto move_deadline = std::chrono::steady_clock::now() + 10s;
  while (std::chrono::steady_clock::now() < move_deadline) {
    const auto current = probe->latest();
    if (maxAbsDiff(current, initial) > 0.05) {
      moved = true;
      break;
    }
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_TRUE(moved);

  // Wait until the reachable motion has settled before testing a failed goal.
  std::vector<double> settled;
  ASSERT_TRUE(probe->waitForState(settled, 1000ms));
  const auto settle_deadline = std::chrono::steady_clock::now() + 10s;
  while (std::chrono::steady_clock::now() < settle_deadline) {
    std::this_thread::sleep_for(250ms);
    const auto current = probe->latest();
    if (maxAbsDiff(current, settled) < 2e-3) {
      settled = current;
      break;
    }
    settled = current;
  }
  const auto settled_final = probe->latest();

  // Unreachable goal must abort and must not change the commanded target.
  geometry_msgs::msg::Pose unreachable = makePose(5.0, 5.0, 5.0);
  auto bad_goal = std::make_shared<ComputeIK::Goal>();
  bad_goal->target_pose = unreachable;
  auto bad_goal_future = client->async_send_goal(*bad_goal);
  ASSERT_EQ(bad_goal_future.wait_for(10s), std::future_status::ready);
  auto bad_goal_handle = bad_goal_future.get();
  ASSERT_NE(bad_goal_handle, nullptr);
  auto bad_result_future = client->async_get_result(bad_goal_handle);
  ASSERT_EQ(bad_result_future.wait_for(30s), std::future_status::ready);
  auto bad_wrapped = bad_result_future.get();

  EXPECT_EQ(bad_wrapped.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(bad_wrapped.result, nullptr);
  EXPECT_FALSE(bad_wrapped.result->success);
  EXPECT_GT(bad_wrapped.result->position_error, 1.0);

  std::this_thread::sleep_for(1500ms);
  const auto after_failure = probe->latest();
  EXPECT_LT(maxAbsDiff(after_failure, settled_final), 5e-3)
    << "Arm moved after an unreachable goal aborted";

  client.reset();
  probe.reset();
  server.reset();
  executor->cancel();
  spinner.join();
  rclcpp::shutdown();
}

}  // namespace ik_arm

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
