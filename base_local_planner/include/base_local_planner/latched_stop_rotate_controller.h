/*
 * latched_stop_rotate_controller.h
 *
 *  Created on: Apr 16, 2012
 *      Author: tkruse
 */

#ifndef LATCHED_STOP_ROTATE_CONTROLLER_H_
#define LATCHED_STOP_ROTATE_CONTROLLER_H_

#include <string>

#include <Eigen/Core>

#include <base_local_planner/local_planner_util.h>
#include <base_local_planner/odometry_helper_ros.h>

namespace base_local_planner {

/**
 * @class LatchedStopRotateController
 * @brief 锁定停止旋转控制器
 *
 * 用于处理机器人到达目标位置后的停止和旋转行为
 * 特性:
 * - 锁定XY容差:一旦机器人进入目标区域,锁定XY位置,不再离开
 * - 停止控制:考虑加速度限制的安全停止
 * - 目标朝向:到达目标位置后,旋转到目标朝向
 */
class LatchedStopRotateController {
public:
  /**
   * @brief 构造函数
   *
   * @param name 控制器名称
   */
  LatchedStopRotateController(const std::string& name = "");
  
  /**
   * @brief 析构函数
   */
  virtual ~LatchedStopRotateController();

  /**
   * @brief 检查是否到达目标位置
   *
   * @param planner_util 局部规划器工具
   * @param global_pose 机器人全局位姿
   * @return true:已到达位置目标
   */
  bool isPositionReached(LocalPlannerUtil* planner_util,
                         const geometry_msgs::PoseStamped& global_pose);

  /**
   * @brief 检查是否到达目标(位置+朝向)
   *
   * @param planner_util 局部规划器工具
   * @param odom_helper 里程计辅助工具
   * @param global_pose 机器人全局位姿
   * @return true:已完全到达目标
   */
  bool isGoalReached(LocalPlannerUtil* planner_util,
      OdometryHelperRos& odom_helper,
      const geometry_msgs::PoseStamped& global_pose);

  /**
   * @brief 重置锁定状态
   *
   * 清除XY容差锁定,允许机器人重新进入目标区域
   */
  void resetLatching() {
    xy_tolerance_latch_ = false;
  }

  /**
   * @brief 考虑加速度限制的安全停止
   *
   * 生成安全的停止命令,使机器人考虑加速度限制停下来
   *
   * @param global_pose 机器人全局位姿
   * @param robot_vel 机器人速度
   * @param cmd_vel 输出:速度命令
   * @param acc_lim 加速度限制
   * @param sim_period 仿真周期
   * @param obstacle_check 障碍物检查函数
   * @return true:生成了有效轨迹
   */
  bool stopWithAccLimits(const geometry_msgs::PoseStamped& global_pose,
      const geometry_msgs::PoseStamped& robot_vel,
      geometry_msgs::Twist& cmd_vel,
      Eigen::Vector3f acc_lim,
      double sim_period,
      boost::function<bool (Eigen::Vector3f pos,
                            Eigen::Vector3f vel,
                            Eigen::Vector3f vel_samples)> obstacle_check);

  /**
   * @brief 旋转到目标朝向
   *
   * 当机器人到达目标位置后,旋转到目标朝向
   *
   * @param global_pose 机器人全局位姿
   * @param robot_vel 机器人速度
   * @param goal_th 目标朝向角
   * @param cmd_vel 输出:速度命令
   * @param acc_lim 加速度限制
   * @param sim_period 仿真周期
   * @param limits 规划器限制参数
   * @param obstacle_check 障碍物检查函数
   * @return true:生成了有效轨迹
   */
  bool rotateToGoal(const geometry_msgs::PoseStamped& global_pose,
      const geometry_msgs::PoseStamped& robot_vel,
      double goal_th,
      geometry_msgs::Twist& cmd_vel,
      Eigen::Vector3f acc_lim,
      double sim_period,
      base_local_planner::LocalPlannerLimits& limits,
      boost::function<bool (Eigen::Vector3f pos,
                            Eigen::Vector3f vel,
                            Eigen::Vector3f vel_samples)> obstacle_check);

  /**
   * @brief 计算停止或旋转的速度命令
   *
   * 根据情况决定是停止还是旋转到目标朝向
   *
   * @param cmd_vel 输出:速度命令
   * @param acc_lim 加速度限制
   * @param sim_period 仿真周期
   * @param planner_util 局部规划器工具
   * @param odom_helper 里程计辅助工具
   * @param global_pose 机器人全局位姿
   * @param obstacle_check 障碍物检查函数
   * @return true:成功生成命令
   */
  bool computeVelocityCommandsStopRotate(geometry_msgs::Twist& cmd_vel,
      Eigen::Vector3f acc_lim,
      double sim_period,
      LocalPlannerUtil* planner_util,
      OdometryHelperRos& odom_helper,
      const geometry_msgs::PoseStamped& global_pose,
      boost::function<bool (Eigen::Vector3f pos,
                            Eigen::Vector3f vel,
                            Eigen::Vector3f vel_samples)> obstacle_check);

private:
  /**
   * @brief 符号函数
   * @return x的正负符号
   */
  inline double sign(double x){
    return x < 0.0 ? -1.0 : 1.0;
  }


  // 锁定相关标志
  bool latch_xy_goal_tolerance_; ///< 是否启用XY容差锁定
  bool xy_tolerance_latch_; ///< 当前是否已锁定XY容差
  bool rotating_to_goal_; ///< 是否正在旋转到目标朝向
};

} /* namespace base_local_planner */
#endif /* LATCHED_STOP_ROTATE_CONTROLLER_H_ */
