
#include <plan_manage/planner_manager.h>
#include <exploration_manager/fast_exploration_manager.h>
#include <traj_utils/planning_visualization.h>

#include <exploration_manager/fast_exploration_fsm.h>
#include <exploration_manager/expl_data.h>
#include <geometry_msgs/Point.h>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>

#include <functional>

using Eigen::Vector4d;

namespace fast_planner {
namespace {
constexpr int kMaxPlanFailures = 3;
}  // 匿名命名空间

void FastExplorationFSM::init(ros::NodeHandle& nh) {
  fp_.reset(new FSMParam);
  fd_.reset(new FSMData);

  /*  Fsm param  */
  nh.param("fsm/thresh_replan1", fp_->replan_thresh1_, -1.0);
  nh.param("fsm/thresh_replan2", fp_->replan_thresh2_, -1.0);
  nh.param("fsm/thresh_replan3", fp_->replan_thresh3_, -1.0);
  nh.param("fsm/replan_time", fp_->replan_time_, -1.0);

  /* Initialize main modules */
  expl_manager_.reset(new FastExplorationManager);
  expl_manager_->initialize(nh);
  visualization_.reset(new PlanningVisualization(nh));

  planner_manager_ = expl_manager_->planner_manager_;
  state_ = EXPL_STATE::INIT;
  fd_->state_str_ = { "INIT", "WAIT_TRIGGER", "PLAN_TRAJ", "PUB_TRAJ", "EXEC_TRAJ", "STOPPING" };

  /* Ros sub, pub and timer */
  exec_timer_ = nh.createTimer(ros::Duration(0.01), &FastExplorationFSM::FSMCallback, this);
  safety_timer_ = nh.createTimer(ros::Duration(0.05), &FastExplorationFSM::safetyCallback, this);
  frontier_timer_ = nh.createTimer(ros::Duration(0.5), &FastExplorationFSM::frontierCallback, this);

  using namespace std::placeholders;
  action_server_ = rclcpp_action::create_server<Explore>(
      nh.node(), "fuel/explore", std::bind(&FastExplorationFSM::handleGoal, this, _1, _2),
      std::bind(&FastExplorationFSM::handleCancel, this, _1),
      std::bind(&FastExplorationFSM::handleAccepted, this, _1));
  stop_pub_ = nh.node()->create_publisher<std_msgs::msg::UInt32>("fuel/stop", 1);
  command_sub_ = nh.node()->create_subscription<quadrotor_msgs::PositionCommand>(
      "fuel/position_cmd", 1, std::bind(&FastExplorationFSM::commandCallback, this, _1));
  odom_sub_ = nh.node()->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_world", rclcpp::QoS(1).best_effort(),
      std::bind(&FastExplorationFSM::odometryCallback, this, _1));

  replan_pub_ = nh.advertise<std_msgs::Empty>("/planning/replan", 10);
  new_pub_ = nh.advertise<std_msgs::Empty>("/planning/new", 10);
  bspline_pub_ = nh.advertise<bspline::Bspline>("/planning/bspline", 10);
}

const char* FastExplorationFSM::trajectoryServerError() const {
  if (stop_pub_->get_subscription_count() == 0) return "No subscriber on fuel/stop";
  if (command_sub_->get_publisher_count() == 0) return "No publisher on fuel/position_cmd";
  return nullptr;
}

rclcpp_action::GoalResponse FastExplorationFSM::handleGoal(
    const rclcpp_action::GoalUUID&, shared_ptr<const Explore::Goal>) {
  const auto& map = planner_manager_->edt_environment_->sdf_map_;
  const char* error;
  if (state_ == INIT)
    error = "No odometry received";
  else if (state_ != WAIT_TRIGGER)
    error = fd_->state_str_[state_].c_str();
  else if (!map->isReady())
    error = "Waiting for the first ESDF update";
  else if (!map->isInMap(fd_->odom_pos_))
    error = "Odometry position outside the map";
  else
    error = trajectoryServerError();

  if (error) {
    ROS_WARN("Explore rejected: %s", error);
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void FastExplorationFSM::handleAccepted(shared_ptr<GoalHandle> goal) {
  goal_ = goal;
  stop_error_.clear();
  trajectory_sent_ = false;
  consecutive_failures_ = 0;
  new_pub_.publish(std_msgs::Empty());
  transitState(PLAN_TRAJ, "Explore");
}

rclcpp_action::CancelResponse FastExplorationFSM::handleCancel(shared_ptr<GoalHandle>) {
  if (state_ == STOPPING) return rclcpp_action::CancelResponse::REJECT;
  beginStop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void FastExplorationFSM::publishFeedback() {
  if (!goal_ || goal_->is_canceling()) return;
  auto feedback = std::make_shared<Explore::Feedback>();
  feedback->state = fd_->state_str_[state_];
  feedback->frontier_count = expl_manager_->ed_->frontiers_.size();
  goal_->publish_feedback(feedback);
}

void FastExplorationFSM::beginStop(const string& error) {
  stop_error_ = error;
  if (!error.empty()) ROS_ERROR("Explore failed: %s", error.c_str());

  // 为停止请求分配新编号，避免与已规划但尚未发布的轨迹共用编号
  stop_request_.data = ++planner_manager_->local_data_.traj_id_;
  stop_pub_->publish(stop_request_);
  transitState(STOPPING, "Explore");
}

void FastExplorationFSM::commandCallback(const quadrotor_msgs::PositionCommand& cmd) {
  if (state_ == STOPPING && cmd.trajectory_id == stop_request_.data) finishExploration();
}

void FastExplorationFSM::finishExploration() {
  if (goal_) {
    auto result = std::make_shared<Explore::Result>();
    if (goal_->is_canceling()) {
      result->message = "Exploration canceled";
      goal_->canceled(result);
    } else if (stop_error_.empty()) {
      result->message = "No coverable frontier";
      goal_->succeed(result);
    } else {
      result->message = stop_error_;
      goal_->abort(result);
    }
    goal_.reset();
  }
  transitState(WAIT_TRIGGER, "Explore");
}

void FastExplorationFSM::FSMCallback(const ros::TimerEvent& e) {
  switch (state_) {
    case INIT:
    case WAIT_TRIGGER:
    case STOPPING:
      break;

    case PLAN_TRAJ: {
      if (!trajectory_sent_ || consecutive_failures_ > 0) {
        // 首次规划或规划失败后重试时，使用实测状态作为规划起点
        fd_->start_pt_ = fd_->odom_pos_;
        fd_->start_vel_ = fd_->odom_vel_;
        fd_->start_acc_.setZero();

        fd_->start_yaw_(0) = fd_->odom_yaw_;
        fd_->start_yaw_(1) = fd_->start_yaw_(2) = 0.0;
      } else {
        // Replan from non-static state, starting from 'replan_time' seconds later
        LocalTrajData* info = &planner_manager_->local_data_;
        double t_r = (ros::Time::now() - info->start_time_).toSec() + fp_->replan_time_;

        fd_->start_pt_ = info->position_traj_.evaluateDeBoorT(t_r);
        fd_->start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_r);
        fd_->start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_r);
        fd_->start_yaw_(0) = info->yaw_traj_.evaluateDeBoorT(t_r)[0];
        fd_->start_yaw_(1) = info->yawdot_traj_.evaluateDeBoorT(t_r)[0];
        fd_->start_yaw_(2) = info->yawdotdot_traj_.evaluateDeBoorT(t_r)[0];
      }

      // Inform traj_server the replanning
      replan_pub_.publish(std_msgs::Empty());
      int res = callExplorationPlanner();
      if (res == SUCCEED) {
        consecutive_failures_ = 0;
        transitState(PUB_TRAJ, "FSM");
      } else if (res == NO_FRONTIER) {
        if (trajectory_sent_)
          beginStop();
        else
          finishExploration();
      } else if (res == FAIL && ++consecutive_failures_ >= kMaxPlanFailures) {
        beginStop("Three consecutive planning failures");
      }
      break;
    }

    case PUB_TRAJ: {
      double dt = (ros::Time::now() - fd_->newest_traj_.start_time).toSec();
      if (dt > 0) {
        bspline_pub_.publish(fd_->newest_traj_);
        trajectory_sent_ = true;
        transitState(EXEC_TRAJ, "FSM");
        visualize();
      }
      break;
    }

    case EXEC_TRAJ: {
      LocalTrajData* info = &planner_manager_->local_data_;
      double t_cur = (ros::Time::now() - info->start_time_).toSec();

      // Replan if traj is almost fully executed
      double time_to_end = info->duration_ - t_cur;
      if (time_to_end < fp_->replan_thresh1_) {
        transitState(PLAN_TRAJ, "FSM");
        ROS_WARN("Replan: traj fully executed=================================");
        return;
      }
      // Replan if next frontier to be visited is covered
      if (t_cur > fp_->replan_thresh2_ && expl_manager_->frontier_finder_->isFrontierCovered()) {
        transitState(PLAN_TRAJ, "FSM");
        ROS_WARN("Replan: cluster covered=====================================");
        return;
      }
      // Replan after some time
      if (t_cur > fp_->replan_thresh3_ && !classic_) {
        transitState(PLAN_TRAJ, "FSM");
        ROS_WARN("Replan: periodic call=======================================");
      }
      break;
    }
  }
}

int FastExplorationFSM::callExplorationPlanner() {
  ros::Time time_r = ros::Time::now() + ros::Duration(fp_->replan_time_);

  int res = expl_manager_->planExploreMotion(fd_->start_pt_, fd_->start_vel_, fd_->start_acc_,
                                             fd_->start_yaw_);
  classic_ = false;

  // int res = expl_manager_->classicFrontier(fd_->start_pt_, fd_->start_yaw_[0]);
  // classic_ = true;

  // int res = expl_manager_->rapidFrontier(fd_->start_pt_, fd_->start_vel_, fd_->start_yaw_[0],
  // classic_);

  if (res == SUCCEED) {
    auto info = &planner_manager_->local_data_;
    info->start_time_ = (ros::Time::now() - time_r).toSec() > 0 ? ros::Time::now() : time_r;

    bspline::Bspline bspline;
    bspline.order = planner_manager_->pp_.bspline_degree_;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;
    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    for (int i = 0; i < pos_pts.rows(); ++i) {
      geometry_msgs::Point pt;
      pt.x = pos_pts(i, 0);
      pt.y = pos_pts(i, 1);
      pt.z = pos_pts(i, 2);
      bspline.pos_pts.push_back(pt);
    }
    Eigen::VectorXd knots = info->position_traj_.getKnot();
    for (int i = 0; i < knots.rows(); ++i) {
      bspline.knots.push_back(knots(i));
    }
    Eigen::MatrixXd yaw_pts = info->yaw_traj_.getControlPoint();
    for (int i = 0; i < yaw_pts.rows(); ++i) {
      double yaw = yaw_pts(i, 0);
      bspline.yaw_pts.push_back(yaw);
    }
    bspline.yaw_dt = info->yaw_traj_.getKnotSpan();
    fd_->newest_traj_ = bspline;
  }
  return res;
}

void FastExplorationFSM::visualize() {
  auto info = &planner_manager_->local_data_;
  auto ed_ptr = expl_manager_->ed_;

  // Draw updated box
  // Vector3d bmin, bmax;
  // planner_manager_->edt_environment_->sdf_map_->getUpdatedBox(bmin, bmax);
  // visualization_->drawBox((bmin + bmax) / 2.0, bmax - bmin, Vector4d(0, 1, 0, 0.3), "updated_box", 0,
  // 4);

  // Draw frontier
  static int last_ftr_num = 0;
  for (int i = 0; i < ed_ptr->frontiers_.size(); ++i) {
    visualization_->drawCubes(ed_ptr->frontiers_[i], 0.1,
                              visualization_->getColor(double(i) / ed_ptr->frontiers_.size(), 0.4),
                              "frontier", i, 4);
    // visualization_->drawBox(ed_ptr->frontier_boxes_[i].first, ed_ptr->frontier_boxes_[i].second,
    //                         Vector4d(0.5, 0, 1, 0.3), "frontier_boxes", i, 4);
  }
  for (int i = ed_ptr->frontiers_.size(); i < last_ftr_num; ++i) {
    visualization_->drawCubes({}, 0.1, Vector4d(0, 0, 0, 1), "frontier", i, 4);
    // visualization_->drawBox(Vector3d(0, 0, 0), Vector3d(0, 0, 0), Vector4d(1, 0, 0, 0.3),
    // "frontier_boxes", i, 4);
  }
  last_ftr_num = ed_ptr->frontiers_.size();
  // for (int i = 0; i < ed_ptr->dead_frontiers_.size(); ++i)
  //   visualization_->drawCubes(ed_ptr->dead_frontiers_[i], 0.1, Vector4d(0, 0, 0, 0.5), "dead_frontier",
  //                             i, 4);
  // for (int i = ed_ptr->dead_frontiers_.size(); i < 5; ++i)
  //   visualization_->drawCubes({}, 0.1, Vector4d(0, 0, 0, 0.5), "dead_frontier", i, 4);

  // Draw global top viewpoints info
  // visualization_->drawSpheres(ed_ptr->points_, 0.2, Vector4d(0, 0.5, 0, 1), "points", 0, 6);
  // visualization_->drawLines(ed_ptr->global_tour_, 0.07, Vector4d(0, 0.5, 0, 1), "global_tour", 0, 6);
  // visualization_->drawLines(ed_ptr->points_, ed_ptr->views_, 0.05, Vector4d(0, 1, 0.5, 1), "view", 0, 6);
  // visualization_->drawLines(ed_ptr->points_, ed_ptr->averages_, 0.03, Vector4d(1, 0, 0, 1),
  // "point-average", 0, 6);

  // Draw local refined viewpoints info
  // visualization_->drawSpheres(ed_ptr->refined_points_, 0.2, Vector4d(0, 0, 1, 1), "refined_pts", 0, 6);
  // visualization_->drawLines(ed_ptr->refined_points_, ed_ptr->refined_views_, 0.05,
  //                           Vector4d(0.5, 0, 1, 1), "refined_view", 0, 6);
  // visualization_->drawLines(ed_ptr->refined_tour_, 0.07, Vector4d(0, 0, 1, 1), "refined_tour", 0, 6);
  // visualization_->drawLines(ed_ptr->refined_views1_, ed_ptr->refined_views2_, 0.04, Vector4d(0, 0, 0,
  // 1),
  //                           "refined_view", 0, 6);
  // visualization_->drawLines(ed_ptr->refined_points_, ed_ptr->unrefined_points_, 0.05, Vector4d(1, 1,
  // 0, 1),
  //                           "refine_pair", 0, 6);
  // for (int i = 0; i < ed_ptr->n_points_.size(); ++i)
  //   visualization_->drawSpheres(ed_ptr->n_points_[i], 0.1,
  //                               visualization_->getColor(double(ed_ptr->refined_ids_[i]) /
  //                               ed_ptr->frontiers_.size()),
  //                               "n_points", i, 6);
  // for (int i = ed_ptr->n_points_.size(); i < 15; ++i)
  //   visualization_->drawSpheres({}, 0.1, Vector4d(0, 0, 0, 1), "n_points", i, 6);

  // Draw trajectory
  // visualization_->drawSpheres({ ed_ptr->next_goal_ }, 0.3, Vector4d(0, 1, 1, 1), "next_goal", 0, 6);
  visualization_->drawBspline(info->position_traj_, 0.1, Vector4d(1.0, 0.0, 0.0, 1), false, 0.15,
                              Vector4d(1, 1, 0, 1));
  // visualization_->drawSpheres(plan_data->kino_path_, 0.1, Vector4d(1, 0, 1, 1), "kino_path", 0, 0);
  // visualization_->drawLines(ed_ptr->path_next_goal_, 0.05, Vector4d(0, 1, 1, 1), "next_goal", 1, 6);
}

void FastExplorationFSM::frontierCallback(const ros::TimerEvent& e) {
  publishFeedback();
  if (state_ == STOPPING) stop_pub_->publish(stop_request_);

  if (state_ == WAIT_TRIGGER && planner_manager_->edt_environment_->sdf_map_->isReady()) {
    auto ft = expl_manager_->frontier_finder_;
    auto ed = expl_manager_->ed_;
    ft->searchFrontiers();
    ft->computeFrontiersToVisit();
    ft->updateFrontierCostMatrix();

    ft->getFrontiers(ed->frontiers_);
    ft->getFrontierBoxes(ed->frontier_boxes_);

    // Draw frontier and bounding box
    for (int i = 0; i < ed->frontiers_.size(); ++i) {
      visualization_->drawCubes(ed->frontiers_[i], 0.1,
                                visualization_->getColor(double(i) / ed->frontiers_.size(), 0.4),
                                "frontier", i, 4);
      // visualization_->drawBox(ed->frontier_boxes_[i].first, ed->frontier_boxes_[i].second,
      // Vector4d(0.5, 0, 1, 0.3),
      //                         "frontier_boxes", i, 4);
    }
    for (int i = ed->frontiers_.size(); i < 50; ++i) {
      visualization_->drawCubes({}, 0.1, Vector4d(0, 0, 0, 1), "frontier", i, 4);
      // visualization_->drawBox(Vector3d(0, 0, 0), Vector3d(0, 0, 0), Vector4d(1, 0, 0, 0.3),
      // "frontier_boxes", i, 4);
    }
  }
}

void FastExplorationFSM::safetyCallback(const ros::TimerEvent& e) {
  if (!goal_) return;
  if (const char* error = trajectoryServerError()) {
    if (state_ != STOPPING) beginStop(error);
    // 立即报告断连，收到轨迹服务的停止回执后再退出 STOPPING
    auto result = std::make_shared<Explore::Result>();
    result->message = stop_error_.empty() ? error : stop_error_;
    goal_->abort(result);
    goal_.reset();
    return;
  }

  if (state_ == EXPL_STATE::EXEC_TRAJ) {
    // Check safety and trigger replan if necessary
    double dist;
    bool safe = planner_manager_->checkTrajCollision(dist);
    if (!safe) {
      ROS_WARN("Replan: collision detected==================================");
      transitState(PLAN_TRAJ, "safetyCallback");
    }
  }
}

void FastExplorationFSM::odometryCallback(const nav_msgs::OdometryConstPtr& msg) {
  const auto& p = msg->pose.pose.position;
  const auto& v = msg->twist.twist.linear;
  const auto& q = msg->pose.pose.orientation;
  const Vector3d position(p.x, p.y, p.z), velocity(v.x, v.y, v.z);
  Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
  if (!position.allFinite() || !velocity.allFinite() ||
      !(std::abs(orientation.norm() - 1.0) < 0.01)) {
    ROS_WARN("Invalid odometry position, velocity or orientation");
    return;
  }
  orientation.normalize();
  fd_->odom_pos_ = position;
  fd_->odom_vel_ = orientation * velocity;
  const Vector3d heading = orientation * Vector3d::UnitX();
  fd_->odom_yaw_ = atan2(heading.y(), heading.x());

  if (state_ == INIT)
    transitState(WAIT_TRIGGER, "Odometry");
  else if (goal_ && state_ != STOPPING &&
           !planner_manager_->edt_environment_->sdf_map_->isInMap(position))
    beginStop("Odometry position outside the map");
}

void FastExplorationFSM::transitState(EXPL_STATE new_state, string pos_call) {
  int pre_s = int(state_);
  state_ = new_state;
  publishFeedback();
  cout << "[" + pos_call + "]: from " + fd_->state_str_[pre_s] + " to " + fd_->state_str_[int(new_state)]
       << endl;
}
}  // namespace fast_planner
