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
#ifndef DWA_LOCAL_PLANNER_DWA_PLANNER_ROS_H_
#define DWA_LOCAL_PLANNER_DWA_PLANNER_ROS_H_

/**
 * @file dwa_planner_ros.h
 * @brief DWA局部规划器的ROS封装头文件
 *
 * 本文件定义了DWAPlannerROS类，它是DWAPlanner的ROS接口封装
 * 实现了nav_core::BaseLocalPlanner接口，可以作为move_base的插件使用
 *
 * 主要功能：
 * - 提供ROS标准的局部规划器接口
 * - 处理ROS话题订阅/发布
 * - 管理动态参数配置
 * - 与tf系统集成进行坐标变换
 */

#include <boost/shared_ptr.hpp>
#include <boost/thread.hpp>

#include <tf2_ros/buffer.h>

#include <dynamic_reconfigure/server.h>
#include <dwa_local_planner/DWAPlannerConfig.h>

#include <angles/angles.h>

#include <nav_msgs/Odometry.h>

#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_local_planner.h>
#include <base_local_planner/latched_stop_rotate_controller.h>

#include <base_local_planner/odometry_helper_ros.h>

#include <dwa_local_planner/dwa_planner.h>

namespace dwa_local_planner {
  /**
   * @class DWAPlannerROS
   * @brief DWA局部规划器的ROS封装类
   *
   * 此类是DWAPlanner的ROS接口，实现了nav_core::BaseLocalPlanner接口，
   * 可以作为插件被move_base节点加载使用
   *
   * 工作流程：
   * 1. 初始化时创建DWAPlanner实例和必要的ROS发布者/订阅者
   * 2. computeVelocityCommands被move_base调用时：
   *    - 获取机器人当前位姿
   *    - 获取全局规划路径
   *    - 调用DWAPlanner计算最优轨迹和速度命令
   *    - 返回速度命令给move_base
   * 3. 支持动态参数配置，可在线调整规划器参数
   */
  class DWAPlannerROS : public nav_core::BaseLocalPlanner {
    public:
      /**
       * @brief 构造函数 - 默认构造函数
       *
       * 仅进行简单的成员变量初始化，实际初始化在initialize()中完成
       */
      DWAPlannerROS();

      /**
       * @brief 初始化ROS封装
       * @param name 规划器名称，用于获取私有参数
       * @param tf 变换缓冲区指针，用于坐标变换
       * @param costmap_ros 代价地图ROS封装
       *
       * 完成以下初始化工作：
       * - 创建ROS发布者(全局路径、局部路径可视化)
       * - 初始化规划工具类
       * - 创建DWAPlanner实例
       * - 设置odometry话题
       * - 启动动态配置服务
       */
      void initialize(std::string name, tf2_ros::Buffer* tf,
          costmap_2d::Costmap2DROS* costmap_ros);

      /**
       * @brief 析构函数 - 清理资源
       *
       * 主要释放动态配置服务器等资源
       */
      ~DWAPlannerROS();

      /**
       * @brief 计算速度命令发送给机器人底盘
       * @param cmd_vel 输出：计算得到的速度命令
       * @return 找到有效轨迹返回true，否则返回false
       *
       * 这是BaseLocalPlanner接口的主要函数，由move_base调用
       * 内部调度到DWA采样控制或停止旋转控制
       */
      bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel);


      /**
       * @brief 使用动态窗口法计算速度命令
       * @param global_pose 机器人当前的全局位姿
       * @param cmd_vel 输出：计算得到的速度命令
       * @return 找到有效轨迹返回true，否则返回false
       *
       * 核心DWA算法实现：
       * 1. 获取机器人当前速度(来自odometry)
       * 2. 调用DWAPlanner::findBestPath获取最优轨迹
       * 3. 将轨迹转换为速度命令
       * 4. 发布局部路径用于可视化
       */
      bool dwaComputeVelocityCommands(geometry_msgs::PoseStamped& global_pose, geometry_msgs::Twist& cmd_vel);

      /**
       * @brief 设置规划器要跟随的全局规划路径
       * @param orig_global_plan 全局规划路径
       * @return 规划更新成功返回true
       *
       * 当move_base接收到新的全局规划时调用此函数
       */
      bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

      /**
       * @brief 检查是否已达到目标位置
       * @return 到达目标返回true，否则返回false
       *
       * 使用LatchedStopRotateController判断是否满足以下条件：
       * - 机器人位置在目标xy容差范围内
       * - 机器人朝向在目标角度容差范围内
       */
      bool isGoalReached();



      /**
       * @brief 检查规划器是否已初始化
       * @return 已初始化返回true
       */
      bool isInitialized() {
        return initialized_;
      }

    private:
      /**
       * @brief 动态配置回调函数
       * @param config 新的配置参数
       * @param level 配置改变的级别
       *
       * 当通过rqt_reconfigure等工具修改参数时调用
       * 更新通用局部规划限制和DWA特定配置
       */
      void reconfigureCB(DWAPlannerConfig &config, uint32_t level);

      /**
       * @brief 发布局部规划路径用于可视化
       * @param path 局部规划路径
       */
      void publishLocalPlan(std::vector<geometry_msgs::PoseStamped>& path);

      /**
       * @brief 发布全局规划路径用于可视化
       * @param path 全局规划路径
       */
      void publishGlobalPlan(std::vector<geometry_msgs::PoseStamped>& path);

      /** @brief TF变换缓冲区指针，用于坐标变换 */
      tf2_ros::Buffer* tf_;

      /** @brief 全局规划路径可视化发布者 */
      ros::Publisher g_plan_pub_;
      /** @brief 局部规划路径可视化发布者 */
      ros::Publisher l_plan_pub_;

      /** @brief 本地规划工具类 */
      base_local_planner::LocalPlannerUtil planner_util_;

      /** @brief DWA规划器智能指针 - 实际执行轨迹计算的核心控制器 */
      boost::shared_ptr<DWAPlanner> dp_;

      /** @brief 代价地图ROS封装指针 */
      costmap_2d::Costmap2DROS* costmap_ros_;

      /** @brief 动态配置服务器指针 */
      dynamic_reconfigure::Server<DWAPlannerConfig> *dsrv_;
      
      /** @brief 默认配置备份 */
      dwa_local_planner::DWAPlannerConfig default_config_;
      
      /** @brief 是否已经进行过初始设置 */
      bool setup_;
      
      /** @brief 机器人当前位姿 */
      geometry_msgs::PoseStamped current_pose_;

      /** @brief 锁定停止旋转控制器 - 用于到达目标前的最后阶段 */
      base_local_planner::LatchedStopRotateController latchedStopRotateController_;


      /** @brief 规划器是否已初始化 */
      bool initialized_;


      /** @brief Odometry帮助类 - 获取机器人速度 */
      base_local_planner::OdometryHelperRos odom_helper_;
      
      /** @brief Odometry话题名称 */
      std::string odom_topic_;
  };
};
#endif
