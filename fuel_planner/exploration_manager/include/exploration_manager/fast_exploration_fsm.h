#ifndef _FAST_EXPLORATION_FSM_H_
#define _FAST_EXPLORATION_FSM_H_

#include <Eigen/Eigen>

#include <ros/ros.h>
#include <fuel_interfaces/action/explore.hpp>
#include <quadrotor_msgs/PositionCommand.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/Empty.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/Marker.h>

#include <algorithm>
#include <iostream>
#include <vector>
#include <memory>
#include <string>

using Eigen::Vector3d;
using std::vector;
using std::shared_ptr;
using std::unique_ptr;
using std::string;

namespace fast_planner {
class FastPlannerManager;
class FastExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, PUB_TRAJ, EXEC_TRAJ, STOPPING };

class FastExplorationFSM {
private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FastExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, safety_timer_, vis_timer_, frontier_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  ros::Publisher replan_pub_, new_pub_, bspline_pub_;

  using Explore = fuel_interfaces::action::Explore;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Explore>;
  rclcpp_action::Server<Explore>::SharedPtr action_server_;
  shared_ptr<GoalHandle> goal_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr stop_pub_;
  rclcpp::Subscription<quadrotor_msgs::PositionCommand>::SharedPtr command_sub_;
  int consecutive_failures_;
  bool trajectory_sent_;
  string stop_error_;
  std_msgs::msg::UInt32 stop_request_;

  /**
   * @brief 检查停止请求和位置指令两个话题的连接状态
   * @return 连接异常时返回具体原因，连接正常时返回 nullptr
   */
  const char* trajectoryServerError() const;

  /**
   * @brief 检查是否可以接收新的探索任务，同一时间只执行一个任务
   * @param id 探索任务的唯一标识
   * @param goal 启动探索的请求，仅含预留字段
   * @return 是否接受并执行该任务
   */
  rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID& id,
                                         shared_ptr<const Explore::Goal> goal);

  /**
   * @brief 从最新的实测位姿开始规划
   * @param goal 已接受的探索任务
   */
  void handleAccepted(shared_ptr<GoalHandle> goal);

  /**
   * @brief 处理当前探索任务的取消请求
   * @return 是否接受取消请求
   */
  rclcpp_action::CancelResponse handleCancel(shared_ptr<GoalHandle>);

  /** @brief 反馈当前状态机状态和可探索的前沿簇数量 */
  void publishFeedback();

  /**
   * @brief 请求轨迹服务清除旧轨迹并切换到悬停指令
   * @param error 轨迹服务切换指令后返回的失败原因，正常结束或取消时为空
   */
  void beginStop(const string& error = {});

  /**
   * @brief 收到与本次停止请求编号一致的位置指令后，结束停止流程
   * @param cmd 轨迹服务发布的位置指令
   */
  void commandCallback(const quadrotor_msgs::PositionCommand& cmd);

  /** @brief 返回尚未发送的任务结果并回到 WAIT_TRIGGER 状态 */
  void finishExploration();

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call);

  /* ROS functions */
  void FSMCallback(const ros::TimerEvent& e);
  void safetyCallback(const ros::TimerEvent& e);
  void frontierCallback(const ros::TimerEvent& e);
  void odometryCallback(const nav_msgs::OdometryConstPtr& msg);
  void visualize();

public:
  FastExplorationFSM(/* args */) {
  }
  ~FastExplorationFSM() {
  }

  void init(ros::NodeHandle& nh);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace fast_planner

#endif