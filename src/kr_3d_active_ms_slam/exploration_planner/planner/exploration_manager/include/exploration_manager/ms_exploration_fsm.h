#ifndef _MS_EXPLORATION_FSM_H_
#define _MS_EXPLORATION_FSM_H_

#include <Eigen/Eigen>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <ros/spinner.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/Marker.h>

#include <algorithm>
#include <iostream>
#include <vector>
#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <cstdint>
#include <std_srvs/SetBool.h>
#include <std_msgs/String.h>

#include "gcopter/trajectory.hpp"
#include "sloam_msgs/ActiveLoopClosureAction.h"
#include <actionlib/client/simple_action_client.h>
#include <actionlib/server/simple_action_server.h>


using Eigen::Vector3d;
using std::vector;
using std::shared_ptr;
using std::unique_ptr;
using std::string;

namespace ms_planner {
class msPlannerManager;
class msExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { 
  INIT, 
  WAIT_TRIGGER, 
  INIT_ROTATE,
  PLAN_BEHAVIOR, 
  REPLAN_TRAJ, 
  EXEC_TRAJ, 
  FINISH, 
  EMERGENCY_STOP,
  CLOSURE_PANO};

class msExplorationFSM {
private:
  /* planning utils */
  shared_ptr<msPlannerManager> planner_manager_;
  shared_ptr<msExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;
  bool flag_escape_emergency_;
  bool planning_only_ = false;
  bool handheld_auto_ = false, handheld_armed_ = false;
  bool handheld_has_goal_ = false, handheld_waiting_ = false, handheld_closure_wait_ = false;
  std::atomic<std::uint64_t> handheld_closure_result_{0};
  size_t handheld_closure_request_ = 0;
  ros::Time handheld_last_plan_, handheld_wait_start_, handheld_closure_start_, slam_odom_time_;
  // > 0: a goal counts as reached when the horizontal distance is within 0.5 m and the height
  // difference within this (m); 0: 3D distance within 0.5 m (original rule).
  double handheld_reach_dz_ = 0.0;
  // Heading error (rad) accepted for "reached"; 0.2 by default. A drone flown by hand took
  // 20-33 s to hold the heading within 0.2 rad (2026-12-23), so flights use more.
  double handheld_reach_yaw_ = 0.2;
  ros::Time handheld_prev_tick_;  // start of the previous handheldStep, to see if the node was blocked
  ros::Time handheld_observation_since_;
  Vector3d handheld_plan_pos_ = Vector3d::Zero(), handheld_goal_ = Vector3d::Zero();
  double handheld_plan_yaw_ = 0, handheld_goal_yaw_ = 0;
  std::pair<std::string, size_t> handheld_goal_token_;
  ros::Publisher handheld_status_pub_;
  ros::Publisher handheld_path_pub_, handheld_goal_pub_;
  ros::ServiceServer handheld_enable_srv_;
  std::string handheld_last_status_;
  bool handheldEnable(std_srvs::SetBool::Request&, std_srvs::SetBool::Response&);
  void handheldStep();
  void handheldStatus(const std::string&);
  void handheldVisualize(bool local_valid);
  void handheldCancelClosure();

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, safety_timer_, vis_timer_, frontier_timer_;
  // Handheld/flight mode spins single-threaded; the frontier update (frontier search and A*
  // cost matrix, 0.5-1.8 s on a large map) runs on its own queue and thread so it does not
  // block odometry and the planner (2026-12-23 flight: 51 s with no goal).
  ros::CallbackQueue frontier_queue_;
  std::unique_ptr<ros::AsyncSpinner> frontier_spinner_;
  ros::WallTime frontier_last_end_;
  ros::Subscriber trigger_sub_, odom_sub_slam_, odom_sub_vio_;
  ros::Publisher replan_pub_, new_pub_, bspline_pub_, traj_goal_pub_;
  std::string srv_name_;
  
  ros::Time odom_time_, plan_stime_, behavior_stime_;
  ros::Time closure_trigger_time_;
  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call);

  /* ROS functions */
  void FSMCallback(const ros::TimerEvent& e);
  void safetyCallback(const ros::TimerEvent& e);
  void frontierCallback(const ros::TimerEvent& e);
  void triggerCallback(const nav_msgs::PathConstPtr& msg);
  void odometryCallbackSlam(const nav_msgs::OdometryConstPtr& msg);  
  void odometryCallbackVio(const nav_msgs::OdometryConstPtr& msg);
  void activeClosureDoneCB(const actionlib::SimpleClientGoalState &state,
                        const sloam_msgs::ActiveLoopClosureResultConstPtr &result);
  void triggerClosureService();
  void abortClosure();
  void visualize();
  void publishTraj();
  void updateStartState(double delay = 0.01);
  Vector3d replan_next_pos_;
  double replan_next_yaw_;
  bool has_traj_ = false;
  double priodic_time_ = 0.0;

  inline double range(double angle){
    // range the angle into [-PI, PI)
    double psi = angle;

    while (psi < -M_PI)
      psi += 2 * M_PI;
    while (psi >= M_PI)
      psi -= 2 * M_PI;

    return psi;
  }

  std::vector<double> init_target_yaw_;
  double cur_target_yaw_;
  Eigen::Vector3d cur_target_pos_;
  bool set_init_yaw_ = false;

  int stopping_counter = 1;
  bool random_rotate_ = false;
  // INIT_ROTATE hover point, kept over consecutive rotations (see rotateAnchor()).
  Eigen::Vector3d rotate_anchor_;
  bool rotate_anchor_valid_ = false;
  ros::Time rotate_start_;  // when INIT_ROTATE sent its goal (status 1 watchdog)
  Eigen::Vector3d rotateAnchor();
  int closure_pano_counter = 2;

  // Active Loop Closure Stuff
  typedef actionlib::SimpleActionClient<sloam_msgs::ActiveLoopClosureAction> ActiveClosureClientType;
  std::unique_ptr<ActiveClosureClientType> active_closure_client_ptr_;

 public:
  msExplorationFSM(/* args */) {
  }
  ~msExplorationFSM() {
  }

  void init(ros::NodeHandle& nh);


  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace

#endif
