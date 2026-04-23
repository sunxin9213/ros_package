/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2009, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *
 * @file rotate_recovery.cpp
 * @brief 旋转恢复行为实现文件
 *
 * 本文件实现了RotateRecovery类,用于在机器人导航卡住时执行原地旋转恢复:
 * - 当局部规划器无法找到有效路径时触发
 * - 机器人会在原地旋转180度,然后转回原方向
 * - 旋转过程中持续检测碰撞,确保安全
 * - 旋转完成后,导航栈会重新尝试规划路径
 *********************************************************************/

// ROS相关头文件
#include <rotate_recovery/rotate_recovery.h>        // 本类的头文件
#include <pluginlib/class_list_macros.h>           // pluginlib宏,用于插件注册
#include <nav_core/parameter_magic.h>             // 参数加载工具(支持参数名兼容)
#include <tf2/utils.h>                              // TF2工具,用于获取姿态的偏航角
#include <ros/ros.h>                               // ROS节点句柄
#include <geometry_msgs/Twist.h>                   // 速度命令消息
#include <geometry_msgs/Point.h>                   // 点消息(用于足迹)
#include <angles/angles.h>                        // 角度计算工具
#include <algorithm>                               // 算法工具(如std::min, std::max)
#include <string>                                  // 字符串


// ========================================================================
// 插件注册: 使用pluginlib将此类注册为RecoveryBehavior插件
// 这使得move_base可以通过动态加载的方式使用此恢复行为
// ========================================================================
PLUGINLIB_EXPORT_CLASS(rotate_recovery::RotateRecovery, nav_core::RecoveryBehavior)

namespace rotate_recovery
{

// ============================================================================
// 构造函数
// ============================================================================
/**
 * @brief 构造函数,初始化所有成员变量为默认值
 *
 * 初始化列表:
 * - local_costmap_: 设为NULL,表示尚未关联代价地图
 * - initialized_: 设为false,表示尚未初始化
 * - world_model_: 设为NULL,将在initialize中创建
 */
RotateRecovery::RotateRecovery(): local_costmap_(NULL), initialized_(false), world_model_(NULL)
{
}

// ============================================================================
// 初始化函数
// ============================================================================
/**
 * @brief 初始化旋转恢复行为
 *
 * 此函数完成以下工作:
 * 1. 保存局部代价地图指针
 * 2. 从参数服务器加载配置参数
 * 3. 创建代价地图模型用于碰撞检测
 *
 * 参数说明:
 * - sim_granularity: 仿真粒度,控制碰撞检测的精度,默认0.017弧度(约1度)
 * - frequency: 控制频率,默认20Hz
 * - acc_lim_th: 角加速度限制,单位rad/s²
 * - max_rotational_vel: 最大旋转速度,单位rad/s
 * - min_rotational_vel: 最小原地旋转速度,单位rad/s
 * - tolerance: 角度容差,用于判断是否到达目标角度,默认0.10弧度
 *
 * 参数兼容性处理:
 * - 使用loadParameterWithDeprecation支持旧参数名到新参数名的转换
 * - 例如: acc_lim_theta -> acc_lim_th
 * - 例如: max_vel_theta -> max_rotational_vel
 */
void RotateRecovery::initialize(std::string name, tf2_ros::Buffer*,
                                costmap_2d::Costmap2DROS*, costmap_2d::Costmap2DROS* local_costmap)
{
  // 检查是否已经初始化,防止重复初始化
  if (!initialized_)
  {
    // 保存局部代价地图指针
    local_costmap_ = local_costmap;

    // 创建节点句柄用于读取参数
    // private_nh: 用于读取本插件的私有参数(~命名空间)
    ros::NodeHandle private_nh("~/" + name);
    // blp_nh: 用于读取TrajectoryPlannerROS相关的参数(保持向后兼容)
    ros::NodeHandle blp_nh("~/TrajectoryPlannerROS");

    // 从参数服务器加载参数,带默认值
    // sim_granularity: 碰撞检测的步长,默认0.017弧度(约1度)
    private_nh.param("sim_granularity", sim_granularity_, 0.017);
    // frequency: 发布速度命令的频率,默认20Hz
    private_nh.param("frequency", frequency_, 20.0);

    // 加载运动学参数(支持参数名兼容)
    // acc_lim_th: 角加速度限制(rad/s²)
    acc_lim_th_ = nav_core::loadParameterWithDeprecation(blp_nh, "acc_lim_theta", "acc_lim_th", 3.2);
    // max_rotational_vel: 最大旋转速度(rad/s)
    max_rotational_vel_ = nav_core::loadParameterWithDeprecation(blp_nh, "max_vel_theta", "max_rotational_vel", 1.0);
    // min_rotational_vel: 最小原地旋转速度(rad/s)
    min_rotational_vel_ = nav_core::loadParameterWithDeprecation(blp_nh, "min_in_place_vel_theta", "min_in_place_rotational_vel", 0.4);
    // tolerance: 角度容差(rad)
    blp_nh.param("yaw_goal_tolerance", tolerance_, 0.10);

    // 创建代价地图模型,用于计算机器人足迹的碰撞代价
    // 传入代价地图的指针,用于查询每个位置的代价值
    world_model_ = new base_local_planner::CostmapModel(*local_costmap_->getCostmap());

    // 标记为已初始化
    initialized_ = true;
  }
  else
  {
    // 如果重复初始化,输出错误信息
    ROS_ERROR("You should not call initialize twice on this object, doing nothing");
  }
}

// ============================================================================
// 析构函数
// ============================================================================
/**
 * @brief 析构函数,释放动态分配的资源
 *
 * 释放world_model_指针,避免内存泄漏
 */
RotateRecovery::~RotateRecovery()
{
  delete world_model_;
}

// ============================================================================
// 执行旋转恢复行为
// ============================================================================
/**
 * @brief 执行旋转恢复行为 - 核心功能函数
 *
 * 恢复行为的工作流程:
 * 1. 检查初始化状态和代价地图有效性
 * 2. 获取机器人当前姿态和朝向角
 * 3. 循环执行以下操作直到完成旋转:
 *    a. 计算还需要旋转的角度(先转180度,再转回起点)
 *    b. 使用世界模型检查旋转轨迹是否有碰撞风险
 *    c. 根据剩余距离计算合适的旋转速度(保证能停下来)
 *    d. 发布旋转速度命令
 *
 * 速度计算原理:
 * - 使用运动学公式: v = sqrt(2 * a * d)
 * - 其中a是角加速度,d是剩余旋转角度
 * - 这样计算出的速度可以让机器人在到达目标角度时刚好停下
 *
 * 碰撞检测:
 * - 使用sim_granularity作为步长,在旋转轨迹上采样多个点
 * - 对每个采样点,使用footprintCost计算机器人足迹的碰撞代价
 * - 如果任意点的代价小于0,表示会发生碰撞,立即终止恢复行为
 */
void RotateRecovery::runBehavior()
{
  // 检查是否已初始化
  if (!initialized_)
  {
    ROS_ERROR("This object must be initialized before runBehavior is called");
    return;
  }

  // 检查代价地图是否有效
  if (local_costmap_ == NULL)
  {
    ROS_ERROR("The costmap passed to the RotateRecovery object cannot be NULL. Doing nothing.");
    return;
  }
  
  // 输出警告信息,表示开始执行恢复行为
  ROS_WARN("Rotate recovery behavior started.");

  // 创建控制循环的Rate对象,用于控制循环频率
  ros::Rate r(frequency_);
  // 创建节点句柄用于发布消息
  ros::NodeHandle n;
  // 创建速度命令发布者,发布到cmd_vel话题
  ros::Publisher vel_pub = n.advertise<geometry_msgs::Twist>("cmd_vel", 10);

  // 获取机器人当前姿态
  geometry_msgs::PoseStamped global_pose;
  local_costmap_->getRobotPose(global_pose);

  // 获取当前偏航角(朝向角)
  double current_angle = tf2::getYaw(global_pose.pose.orientation);
  // 记录起始角度,作为旋转的参考
  double start_angle = current_angle;

  // 标记是否已经转过180度
  bool got_180 = false;

  // 主循环: 持续发布旋转命令直到完成旋转或节点关闭
  // 退出条件:
  // - ROS节点关闭(n.ok()返回false)
  // - 已经转过180度 且 当前角度与起始角度的差小于容差
  while (n.ok() &&
         (!got_180 ||
          std::fabs(angles::shortest_angular_distance(current_angle, start_angle)) > tolerance_))
  {
    // 更新当前角度 - 实时获取机器人最新姿态
    local_costmap_->getRobotPose(global_pose);
    current_angle = tf2::getYaw(global_pose.pose.orientation);

    // ========================================================================
    // 计算剩余需要旋转的角度
    // 策略: 先转180度,然后再转回起点
    // ========================================================================
    double dist_left;  // 剩余旋转角度
    
    if (!got_180)
    {
      // 情况1: 还没转到180度
      // 需要旋转: π(180度) + 当前到180度的距离
      // 计算当前角度到180度(π弧度)的角度差
      double distance_to_180 = std::fabs(angles::shortest_angular_distance(current_angle, start_angle + M_PI));
      // 总距离 = 180度 + 到180度的距离
      dist_left = M_PI + distance_to_180;

      // 如果已经非常接近180度(小于容差),标记已转过180
      if (distance_to_180 < tolerance_)
      {
        got_180 = true;
      }
    }
    else
    {
      // 情况2: 已经转过180度
      // 只需要转回起始角度
      dist_left = std::fabs(angles::shortest_angular_distance(current_angle, start_angle));
    }

    // 获取机器人位置
    double x = global_pose.pose.position.x, y = global_pose.pose.position.y;

    // ========================================================================
    // 碰撞检测: 前向模拟旋转轨迹
    // 从当前位置开始,模拟每一步旋转,检查是否会碰撞
    // ========================================================================
    double sim_angle = 0.0;  // 当前模拟到的角度
    while (sim_angle < dist_left)
    {
      // 计算当前模拟点的绝对角度
      double theta = current_angle + sim_angle;

      // 使用世界模型计算该位置的碰撞代价
      // footprintCost参数:
      // - x, y: 机器人位置
      // - theta: 机器人朝向
      // - footprint: 机器人足迹(多边形)
      // - cost: 缩放因子(这里为0,表示使用原始足迹)
      // - cache: 是否使用缓存(这里不用)
      double footprint_cost = world_model_->footprintCost(x, y, theta, local_costmap_->getRobotFootprint(), 0.0, 0.0);
      
      // 如果代价小于0,表示该位置不可通行(有碰撞风险)
      if (footprint_cost < 0.0)
      {
        ROS_ERROR("Rotate recovery can't rotate in place because there is a potential collision. Cost: %.2f",
                  footprint_cost);
        return;  // 立即终止恢复行为
      }

      // 前进到下一个模拟点
      sim_angle += sim_granularity_;
    }

    // ========================================================================
    // 计算合适的旋转速度
    // 使用运动学公式: v = sqrt(2 * a * d)
    // 这样可以让机器人在到达目标角度时刚好停下
    // ========================================================================
    double vel = sqrt(2 * acc_lim_th_ * dist_left);

    // 限制速度在允许范围内
    // 确保速度不小于最小值,不大于最大值
    vel = std::min(std::max(vel, min_rotational_vel_), max_rotational_vel_);

    // ========================================================================
    // 构建并发布速度命令
    // - linear.x, linear.y: 设为0,表示只旋转不移动
    // - angular.z: 设为计算出的速度
    // 正值表示逆时针旋转,负值表示顺时针旋转
    // ========================================================================
    geometry_msgs::Twist cmd_vel;
    cmd_vel.linear.x = 0.0;
    cmd_vel.linear.y = 0.0;
    cmd_vel.angular.z = vel;

    // 发布速度命令到cmd_vel话题
    vel_pub.publish(cmd_vel);

    // 等待,维持控制频率
    r.sleep();
  }
}
};  // namespace rotate_recovery
