/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2008, Willow Garage, Inc.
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
#ifndef NAV_CORE_BASE_LOCAL_PLANNER_H
#define NAV_CORE_BASE_LOCAL_PLANNER_H

/**
 * @file base_local_planner.h
 * @brief 局部规划器基类头文件
 *
 * 本文件定义了局部规划器的抽象接口，是ROS导航栈中所有局部规划器的基类。
 * 所有作为插件实现的局部规划器(如DWA、TEB、 trajectory_base_local_planner等)都必须继承自这个接口。
 *
 * 局部规划器的作用：
 * - 根据机器人当前状态(位置、速度)和全局路径，计算下一时刻的速度命令
 * - 实时避障：检测并避开动态障碍物
 * - 目标到达：判断是否已到达目标位置
 * - 速度平滑：生成平滑的速度命令避免机器人抖动
 */

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <tf2_ros/buffer.h>

namespace nav_core {
  /**
   * @class BaseLocalPlanner
   * @brief 局部规划器基类接口
   *
   * 所有局部规划器必须实现以下接口：
   * 1. initialize() - 初始化规划器
   * 2. setPlan() - 设置全局规划路径
   * 3. computeVelocityCommands() - 计算速度命令
   * 4. isGoalReached() - 检查目标是否到达
   *
   * 局部规划器的工作流程：
   * 1. 获取机器人当前位姿(通过tf或costmap获取)
   * 2. 获取全局规划路径(由move_base传入)
   * 3. 获取机器人当前速度(来自odometry)
   * 4. 使用局部规划算法(如DWA、TEB等)计算最优轨迹
   * 5. 将轨迹转换为速度命令(linear.x, linear.y, angular.z)
   * 6. 将速度命令发送给机器人底盘
   */
  class BaseLocalPlanner{
    public:
      /**
       * @brief 根据机器人当前位置、姿态和速度，计算要发送的速度命令
       * @param cmd_vel 输出：计算得到的速度命令，包含线速度和角速度
       * @return 成功找到有效速度命令返回true，否则返回false
       *
       * 这是局部规划器的核心函数，每个控制周期(通常20Hz)由move_base调用一次。
       * 函数需要：
       * - 检测周围障碍物
       * - 采样多组候选速度
       * - 模拟机器人运动轨迹
       * - 评估轨迹代价并选择最优
       * - 输出速度命令给机器人底盘
       */
      virtual bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel) = 0;

      /**
       * @brief 检查目标位姿是否已被局部规划器达成
       * @return 已到达目标返回true，否则返回false
       *
       * 判断依据通常包括：
       * - 机器人与目标的距离在xy容差范围内
       * - 机器人朝向与目标朝向的偏差在角度容差范围内
       * - 机器人已完全停止
       */
      virtual bool isGoalReached() = 0;

      /**
       * @brief 设置局部规划器要跟随的全局规划路径
       * @param plan 全局规划路径，由一系列位姿点组成
       * @return 规划更新成功返回true
       *
       * 当move_base接收到新的全局规划时会调用此函数。
       * 局部规划器需要根据新规划更新内部状态。
       */
      virtual bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) = 0;

      /**
       * @brief 初始化局部规划器
       * @param name 规划器名称，用于获取私有参数
       * @param tf 坐标变换缓冲区指针，用于坐标变换
       * @param costmap_ros 代价地图ROS封装，用于获取障碍物信息
       *
       * 在此函数中规划器应该：
       * - 读取参数服务器上的配置参数
       * - 初始化代价函数
       * - 创建轨迹生成器和评估器
       * - 初始化可视化发布者
       */
      virtual void initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros) = 0;

      /**
       * @brief 虚析构函数
       */
      virtual ~BaseLocalPlanner(){}

    protected:
      BaseLocalPlanner(){}
  };
};  // namespace nav_core

#endif  // NAV_CORE_BASE_LOCAL_PLANNER_H
