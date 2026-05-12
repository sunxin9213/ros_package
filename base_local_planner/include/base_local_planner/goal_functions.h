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
*********************************************************************/
/**
 * @file goal_functions.h
 * @brief 目标函数工具头文件
 *
 * 提供局部规划器常用的目标相关工具函数:
 * - 计算到目标的距离和角度差
 * - 全局路径变换和裁剪
 * - 目标到达检测
 * - 路径发布和可视化
 */

#ifndef BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_
#define BASE_LOCAL_PLANNER_GOAL_FUNCTIONS_H_

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Point.h>
#include <tf2_ros/buffer.h>

#include <string>
#include <cmath>

#include <angles/angles.h>
#include <costmap_2d/costmap_2d.h>

namespace base_local_planner {

  /**
   * @brief 计算到目标位置的欧几里得距离
   *
   * 用于判断机器人是否到达目标位置
   * 计算机器人当前位置(global_pose)到目标点(goal_x, goal_y)的直线距离
   *
   * @param global_pose 机器人在全局坐标系中的位姿
   * @param goal_x 目标点的x坐标
   * @param goal_y 目标点的y坐标
   * @return 机器人到目标的距离(米)
   */
  double getGoalPositionDistance(const geometry_msgs::PoseStamped& global_pose, double goal_x, double goal_y);

  /**
   * @brief 计算到目标朝向的角度差
   *
   * 用于判断机器人是否完成目标朝向的调整
   * 计算机器人当前朝向与目标朝向之间的最小角度差
   *
   * @param global_pose 机器人在全局坐标系中的位姿
   * @param goal_th 目标朝向角度(弧度)
   * @return 角度差(弧度，范围为[-π, π])
   */
  double getGoalOrientationAngleDifference(const geometry_msgs::PoseStamped& global_pose, double goal_th);

  /**
   * @brief 发布路径用于可视化
   *
   * 将规划路径发布到RViz进行可视化显示
   *
   * @param path 要发布的路径点序列
   * @param pub ROS发布者
   */
  void publishPlan(const std::vector<geometry_msgs::PoseStamped>& path, const ros::Publisher& pub);

  /**
   * @brief 裁剪全局路径
   *
   * 移除已经走过的路径部分，减少计算量
   * 从全局路径中移除距离机器人当前位置过远的路径点
   *
   * @param global_pose 机器人在全局坐标系中的当前位姿
   * @param plan 要裁剪的路径(输入输出)
   * @param global_plan 规划器坐标系中的路径(输入输出)
   */
  void prunePlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& plan, std::vector<geometry_msgs::PoseStamped>& global_plan);

  /**
   * @brief 变换全局路径到代价地图坐标系
   *
   * 将全局路径从规划器框架变换到代价地图框架
   * 只保留在代价地图范围内的路径部分
   *
   * @param tf tf2缓冲区引用
   * @param global_plan 要变换的全局路径
   * @param global_robot_pose 机器人在全局坐标系中的位姿
   * @param costmap 代价地图引用(用于计算变换窗口大小)
   * @param global_frame 目标坐标系名称
   * @param transformed_plan 输出: 变换后的路径
   * @return true 变换成功, false 变换失败
   */
  bool transformGlobalPlan(const tf2_ros::Buffer& tf,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const geometry_msgs::PoseStamped& global_robot_pose,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      std::vector<geometry_msgs::PoseStamped>& transformed_plan);

  /**
   * @brief 获取路径的最后一个位姿作为目标
   *
   * 从全局路径中提取目标点(路径的最后一个点)
   *
   * @param tf tf2缓冲区引用
   * @param global_plan 全局路径
   * @param global_frame 全局坐标系名称
   * @param goal_pose 输出: 目标位姿
   * @return true 获取成功, false 失败
   */
  bool getGoalPose(const tf2_ros::Buffer& tf,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const std::string& global_frame,
      geometry_msgs::PoseStamped &goal_pose);

  /**
   * @brief 检查是否到达目标
   *
   * 综合判断机器人是否到达目标:
   * 1. 位置是否在xy_goal_tolerance范围内
   * 2. 朝向是否在yaw_goal_tolerance范围内
   * 3. 机器人是否已停止移动
   *
   * @param tf tf2缓冲区引用
   * @param global_plan 全局路径
   * @param costmap 代价地图
   * @param global_frame 全局坐标系名称
   * @param global_pose 机器人当前全局位姿
   * @param base_odom 里程计数据
   * @param rot_stopped_vel 角速度停止阈值
   * @param trans_stopped_vel 线速度停止阈值
   * @param xy_goal_tolerance 位置容差
   * @param yaw_goal_tolerance 角度容差
   * @return true 已到达目标, false 未到达
   */
  bool isGoalReached(const tf2_ros::Buffer& tf,
      const std::vector<geometry_msgs::PoseStamped>& global_plan,
      const costmap_2d::Costmap2D& costmap,
      const std::string& global_frame,
      geometry_msgs::PoseStamped& global_pose,
      const nav_msgs::Odometry& base_odom,
      double rot_stopped_vel, double trans_stopped_vel,
      double xy_goal_tolerance, double yaw_goal_tolerance);

  /**
   * @brief 检查机器人是否停止
   *
   * 根据里程计数据判断机器人是否已停止移动
   * 用于判断机器人是否到达目标后的稳定状态
   *
   * @param base_odom 里程计数据
   * @param rot_stopped_velocity 角速度停止阈值
   * @param trans_stopped_velocity 线速度停止阈值
   * @return true 机器人已停止, false 机器人仍在移动
   */
  bool stopped(const nav_msgs::Odometry& base_odom,
      const double& rot_stopped_velocity,
      const double& trans_stopped_velocity);
};
#endif
