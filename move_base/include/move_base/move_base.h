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
*   * Neither the name of the Willow Garage nor the names of its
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
#ifndef NAV_MOVE_BASE_ACTION_H_
#define NAV_MOVE_BASE_ACTION_H_

/**
 * @file move_base.h
 * @brief move_base核心头文件
 *
 * 本文件定义了MoveBase类，是ROS导航栈的核心。
 * move_base是整个导航系统的总控制器，负责协调全局规划、局部规划和恢复行为。
 *
 * move_base的工作流程：
 * 1. 接收目标位置(通过action或话题)
 * 2. 调用全局规划器生成全局路径
 * 3. 循环调用局部规划器生成速度命令
 * 4. 处理各种异常情况(规划失败、振荡等)并触发恢复行为
 * 5. 判断目标是否到达
 *
 * 架构概述：
 * ┌─────────────────────────────────────────────┐
 * │                 move_base                   │
 * │  ┌───────────────────────────────────────┐  │
 * │  │         全局规划器 (Global Planner)     │  │
 * │  │     (nav_core::BaseGlobalPlanner)     │  │
 * │  └───────────────────────────────────────┘  │
 * │                     ↓                       │
 * │  ┌───────────────────────────────────────┐  │
 * │  │         局部规划器 (Local Planner)      │  │
 * │  │     (nav_core::BaseLocalPlanner)      │  │
 * │  └───────────────────────────────────────┘  │
 * │                     ↓                       │
 * │  ┌───────────────────────────────────────┐  │
 * │  │     恢复行为 (Recovery Behaviors)     │  │
 * │  └───────────────────────────────────────┘  │
 * └─────────────────────────────────────────────┘
 */

#include <vector>
#include <string>

#include <ros/ros.h>

#include <actionlib/server/simple_action_server.h>
#include <move_base_msgs/MoveBaseAction.h>

#include <nav_core/base_local_planner.h>
#include <nav_core/base_global_planner.h>
#include <nav_core/recovery_behavior.h>
#include <geometry_msgs/PoseStamped.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d.h>
#include <nav_msgs/GetPlan.h>

#include <pluginlib/class_loader.hpp>
#include <std_srvs/Empty.h>

#include <dynamic_reconfigure/server.h>
#include "move_base/MoveBaseConfig.h"

namespace move_base {
  // 类型定义，简化action server的使用
  typedef actionlib::SimpleActionServer<move_base_msgs::MoveBaseAction> MoveBaseActionServer;

  /**
   * @enum MoveBaseState
   * @brief move_base的状态枚举
   *
   * 状态说明：
   * - PLANNING: 正在规划状态，正在调用全局规划器生成路径
   * - CONTROLLING: 控制状态，正在调用局部规划器生成速度命令
   * - CLEARING: 清除/恢复状态，正在执行恢复行为
   */
  enum MoveBaseState {
    PLANNING,      /**< 正在规划全局路径 */
    CONTROLLING,   /**< 正在执行局部控制 */
    CLEARING       /**< 正在执行恢复行为 */
  };

  /**
   * @enum RecoveryTrigger
   * @brief 恢复行为触发器枚举
   *
   * 说明恢复行为是因为什么触发的：
   * - PLANNING_R: 因为规划失败而触发恢复
   * - CONTROLLING_R: 因为控制失败而触发恢复
   * - OSCILLATION_R: 因为检测到振荡而触发恢复
   */
  enum RecoveryTrigger
  {
    PLANNING_R,      /**< 规划相关恢复 */
    CONTROLLING_R,   /**< 控制相关恢复 */
    OSCILLATION_R    /**< 振荡相关恢复 */
  };

  /**
   * @class MoveBase
   * @brief 导航基座移动控制器
   *
   * 这是ROS导航栈的核心类，使用actionlib::ActionServer接口来移动机器人底盘到目标位置。
   * 它整合了全局规划器、局部规划器和恢复行为，提供完整的导航功能。
   *
   * 核心功能：
   * - 接收目标位置(通过MoveBaseAction)
   * - 调用全局规划器生成全局路径
   * - 调用局部规划器生成速度命令
   * - 处理异常情况并执行恢复行为
   * - 判断目标是否成功到达
   */
  class MoveBase {
    public:
      /**
       * @brief 构造函数
       * @param tf TransformListener的引用，用于坐标变换
       */
      MoveBase(tf2_ros::Buffer& tf);

      /**
       * @brief 析构函数 - 清理资源
       */
      virtual ~MoveBase();

      /**
       * @brief 执行一个控制周期
       * @param goal 要到达的目标位置
       * @param global_plan 全局规划路径
       * @return 目标处理完成返回true，否则返回false
       *
       * 这是move_base的核心执行函数，每个控制周期调用一次。
       * 流程：规划 → 控制 → 检查目标
       */
      bool executeCycle(geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& global_plan);

    private:
      /**
       * @brief 清除代价地图的服务回调
       * @param req 服务请求
       * @param resp 服务响应
       * @return 服务调用成功返回true
       */
      bool clearCostmapsService(std_srvs::Empty::Request &req, std_srvs::Empty::Response &resp);

      /**
       * @brief 获取规划路径的服务回调
       * @param req 目标请求
       * @param resp 规划路径响应
       * @return 规划成功返回true
       */
      bool planService(nav_msgs::GetPlan::Request &req, nav_msgs::GetPlan::Response &resp);

      /**
       * @brief 生成新的全局规划
       * @param goal 目标位置
       * @param plan 输出的规划路径
       * @return 规划成功返回true
       */
      bool makePlan(const geometry_msgs::PoseStamped& goal, std::vector<geometry_msgs::PoseStamped>& plan);

      /**
       * @brief 从参数服务器加载恢复行为
       * @param node NodeHandle
       * @return 加载成功返回true
       */
      bool loadRecoveryBehaviors(ros::NodeHandle node);

      /**
       * @brief 加载默认恢复行为
       */
      void loadDefaultRecoveryBehaviors();

      /**
       * @brief 清除机器人周围窗口内的障碍物
       * @param size_x 窗口x方向大小
       * @param size_y 窗口y方向大小
       */
      void clearCostmapWindows(double size_x, double size_y);

      /**
       * @brief 发布零速度命令使机器人停止
       */
      void publishZeroVelocity();

      /**
       * @brief 重置move_base状态并发送零速度命令
       */
      void resetState();

      /** @brief 目标话题回调函数 */
      void goalCB(const geometry_msgs::PoseStamped::ConstPtr& goal);

      /** @brief 规划线程函数 */
      void planThread();

      /** @brief action执行回调函数 */
      void executeCb(const move_base_msgs::MoveBaseGoalConstPtr& move_base_goal);

      /** @brief 检查四元数是否有效 */
      bool isQuaternionValid(const geometry_msgs::Quaternion& q);

      /** @brief 获取机器人当前位姿 */
      bool getRobotPose(geometry_msgs::PoseStamped& global_pose, costmap_2d::Costmap2DROS* costmap);

      /** @brief 计算两个位姿之间的距离 */
      double distance(const geometry_msgs::PoseStamped& p1, const geometry_msgs::PoseStamped& p2);

      /** @brief 将目标坐标转换到全局坐标系 */
      geometry_msgs::PoseStamped goalToGlobalFrame(const geometry_msgs::PoseStamped& goal_pose_msg);

      /**
       * @brief 用于定期唤醒规划器的定时器回调
       */
      void wakePlanner(const ros::TimerEvent& event);

      /** @brief TF变换缓冲区引用 */
      tf2_ros::Buffer& tf_;

      /** @brief MoveBase Action Server */
      MoveBaseActionServer* as_;

      /** @brief 局部规划器智能指针 */
      boost::shared_ptr<nav_core::BaseLocalPlanner> tc_;
      
      /** @brief 代价地图ROS封装 */
      costmap_2d::Costmap2DROS* planner_costmap_ros_, *controller_costmap_ros_;

      /** @brief 全局规划器智能指针 */
      boost::shared_ptr<nav_core::BaseGlobalPlanner> planner_;
      
      /** @brief 机器人基座坐标系和全局坐标系 */
      std::string robot_base_frame_, global_frame_;

      /** @brief 恢复行为列表 */
      std::vector<boost::shared_ptr<nav_core::RecoveryBehavior> > recovery_behaviors_;
      std::vector<std::string> recovery_behavior_names_;
      
      /** @brief 当前恢复行为索引 */
      unsigned int recovery_index_;

      /** @brief 机器人全局位姿 */
      geometry_msgs::PoseStamped global_pose_;
      
      /** @brief 规划频率和控制频率 */
      double planner_frequency_, controller_frequency_, inscribed_radius_, circumscribed_radius_;
      
      /** @brief 规划器和控制器的耐心时间 */
      double planner_patience_, controller_patience_;
      
      /** @brief 最大规划重试次数 */
      int32_t max_planning_retries_;
      uint32_t planning_retries_;
      
      /** @brief 保守重置距离和清除半径 */
      double conservative_reset_dist_, clearing_radius_;
      
      /** @brief ROS发布者和订阅者 */
      ros::Publisher current_goal_pub_, vel_pub_, action_goal_pub_, recovery_status_pub_;
      ros::Subscriber goal_sub_;
      ros::ServiceServer make_plan_srv_, clear_costmaps_srv_;
      
      /** @brief 各种标志位 */
      bool shutdown_costmaps_, clearing_rotation_allowed_, recovery_behavior_enabled_;
      bool make_plan_clear_costmap_, make_plan_add_unreachable_goal_;
      double oscillation_timeout_, oscillation_distance_;

      /** @brief 当前状态和恢复触发器 */
      MoveBaseState state_;
      RecoveryTrigger recovery_trigger_;

      /** @brief 时间戳用于超时检测 */
      ros::Time last_valid_plan_, last_valid_control_, last_oscillation_reset_;
      geometry_msgs::PoseStamped oscillation_pose_;
      
      /** @brief 插件加载器 */
      pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> bgp_loader_;
      pluginlib::ClassLoader<nav_core::BaseLocalPlanner> blp_loader_;
      pluginlib::ClassLoader<nav_core::RecoveryBehavior> recovery_loader_;

      // 三重缓冲规划路径
      std::vector<geometry_msgs::PoseStamped>* planner_plan_;
      std::vector<geometry_msgs::PoseStamped>* latest_plan_;
      std::vector<geometry_msgs::PoseStamped>* controller_plan_;

      // 规划器线程相关
      bool runPlanner_;
      boost::recursive_mutex planner_mutex_;
      boost::condition_variable_any planner_cond_;
      geometry_msgs::PoseStamped planner_goal_;
      boost::thread* planner_thread_;

      /** @brief 配置互斥锁 */
      boost::recursive_mutex configuration_mutex_;
      
      /** @brief 动态配置服务器 */
      dynamic_reconfigure::Server<move_base::MoveBaseConfig> *dsrv_;
      
      /** @brief 配置回调函数 */
      void reconfigureCB(move_base::MoveBaseConfig &config, uint32_t level);

      /** @brief 配置变量 */
      move_base::MoveBaseConfig last_config_;
      move_base::MoveBaseConfig default_config_;
      bool setup_, p_freq_change_, c_freq_change_;
      bool new_global_plan_;
  };
};
#endif

