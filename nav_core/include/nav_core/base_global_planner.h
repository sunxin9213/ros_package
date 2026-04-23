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
#ifndef NAV_CORE_BASE_GLOBAL_PLANNER_H
#define NAV_CORE_BASE_GLOBAL_PLANNER_H

/**
 * @file base_global_planner.h
 * @brief 全局规划器基类头文件
 *
 * 本文件定义了全局规划器的抽象接口，是ROS导航栈中所有全局规划器的基类。
 * 所有作为插件实现的全局规划器(如A*、Dijkstra等)都必须继承自这个接口。
 *
 * 全局规划器的作用：
 * 在已知地图(代价地图)上，根据起始点和目标点计算出一条全局路径。
 * 这条路径是机器人在整个导航过程中需要遵循的参考路径。
 */

#include <geometry_msgs/PoseStamped.h>
#include <costmap_2d/costmap_2d_ros.h>

namespace nav_core {
  /**
   * @class BaseGlobalPlanner
   * @brief 全局规划器基类接口
   *
   * 所有全局规划器必须实现以下接口：
   * 1. initialize() - 初始化规划器
   * 2. makePlan() - 根据起始和目标位姿计算路径
   *
   * 全局规划器的工作流程：
   * 1. 接收起始点位姿(通常为机器人当前位置)
   * 2. 接收目标点位姿(用户指定或通过action获取)
   * 3. 读取代价地图了解障碍物分布
   * 4. 使用搜索算法(A*、Dijkstra等)在代价地图上搜索可行路径
   * 5. 返回一系列位姿点组成的路径供局部规划器使用
   */
  class BaseGlobalPlanner{
    public:
      /**
       * @brief 根据目标位姿计算全局路径
       * @param start 起始位姿
       * @param goal 目标位姿
       * @param plan 输出的路径，由一系列位姿点组成
       * @return 成功找到有效路径返回true，否则返回false
       *
       * 这是全局规划器的核心函数，由move_base调用。
       * 规划器需要在代价地图上搜索从起点到目标点的最优路径。
       */
      virtual bool makePlan(const geometry_msgs::PoseStamped& start,
          const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan) = 0;

      /**
       * @brief 根据目标位姿计算全局路径(带路径代价)
       * @param start 起始位姿
       * @param goal 目标位姿
       * @param plan 输出的路径
       * @param cost 输出的路径代价(可用于路径选择)
       * @return 成功找到有效路径返回true，否则返回false
       *
       * 这个重载版本允许规划器返回计算得到的路径代价，
       * 使得调用者可以比较不同路径的优劣。
       */
      virtual bool makePlan(const geometry_msgs::PoseStamped& start,
                            const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan,
                            double& cost)
      {
        cost = 0;
        return makePlan(start, goal, plan);
      }

      /**
       * @brief 初始化全局规划器
       * @param name 规划器名称，用于获取私有参数
       * @param costmap_ros 代价地图的ROS封装指针，规划器使用它来获取障碍物信息
       *
       * 在此函数中规划器应该：
       * - 读取参数服务器上的配置参数
       * - 初始化内部数据结构
       * - 准备规划算法所需的资源
       */
      virtual void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) = 0;

      /**
       * @brief 虚析构函数
       */
      virtual ~BaseGlobalPlanner(){}

    protected:
      BaseGlobalPlanner(){}
  };
};  // namespace nav_core

#endif  // NAV_CORE_BASE_GLOBAL_PLANNER_H