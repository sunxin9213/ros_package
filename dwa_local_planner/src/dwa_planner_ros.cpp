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
 * @file dwa_planner_ros.cpp
 * @brief DWA局部规划器的ROS接口实现文件
 * 
 * 本文件实现了DWAPlannerROS类的所有成员函数
 * 负责与ROS系统的交互，包括：
 * - 订阅/发布ROS话题
 * - 处理坐标变换(tf)
 * - 提供标准的局部规划器接口给move_base
 * - 管理动态参数配置
 */

#include <dwa_local_planner/dwa_planner_ros.h>
#include <Eigen/Core>
#include <cmath>

#include <ros/console.h>

#include <pluginlib/class_list_macros.h>

#include <base_local_planner/goal_functions.h>
#include <nav_msgs/Path.h>
#include <tf2/utils.h>

#include <nav_core/parameter_magic.h>

//register this planner as a BaseLocalPlanner plugin
// 将此规划器注册为BaseLocalPlanner插件，使其可以被move_base加载
PLUGINLIB_EXPORT_CLASS(dwa_local_planner::DWAPlannerROS, nav_core::BaseLocalPlanner)

namespace dwa_local_planner {

  /**
   * @brief 动态配置回调函数
   * @param config 新的配置参数
   * @param level 配置改变的级别
   * 
   * 当通过rqt_reconfigure或dynamic_reconfigure修改参数时调用
   * 更新通用局部规划限制和DWA特定配置
   */
  void DWAPlannerROS::reconfigureCB(DWAPlannerConfig &config, uint32_t level) {
      // 如果已经初始化过，并且收到恢复默认配置的请求
      if (setup_ && config.restore_defaults) {
        config = default_config_;      // 恢复到默认配置
        config.restore_defaults = false; // 重置标志
      }
      
      // 首次配置时保存默认配置
      if ( ! setup_) {
        default_config_ = config;
        setup_ = true;
      }

      // 更新通用局部规划器的限制参数
      base_local_planner::LocalPlannerLimits limits;
      limits.max_vel_trans = config.max_vel_trans;      // 最大平移速度
      limits.min_vel_trans = config.min_vel_trans;      // 最小平移速度
      limits.max_vel_x = config.max_vel_x;             // X方向最大速度
      limits.min_vel_x = config.min_vel_x;             // X方向最小速度
      limits.max_vel_y = config.max_vel_y;             // Y方向最大速度(全向轮机器人)
      limits.min_vel_y = config.min_vel_y;             // Y方向最小速度
      limits.max_vel_theta = config.max_vel_theta;     // 最大角速度
      limits.min_vel_theta = config.min_vel_theta;     // 最小角速度
      limits.acc_lim_x = config.acc_lim_x;             // X方向加速度限制
      limits.acc_lim_y = config.acc_lim_y;             // Y方向加速度限制
      limits.acc_lim_theta = config.acc_lim_theta;     // 角加速度限制
      limits.acc_lim_trans = config.acc_lim_trans;     // 平移加速度限制
      limits.xy_goal_tolerance = config.xy_goal_tolerance;     // 到达目标的XY容差
      limits.yaw_goal_tolerance = config.yaw_goal_tolerance; // 到达目标的角度容差
      limits.prune_plan = config.prune_plan;           // 是否裁剪已走过的路径
      limits.trans_stopped_vel = config.trans_stopped_vel;   // 判定平移停止的速度阈值
      limits.theta_stopped_vel = config.theta_stopped_vel;   // 判定旋转停止的速度阈值
      planner_util_.reconfigureCB(limits, config.restore_defaults);

      // 更新DWA特定配置
      dp_->reconfigure(config);
  }

  /**
   * @brief 默认构造函数
   * 
   * 仅进行简单的成员变量初始化
   */
  DWAPlannerROS::DWAPlannerROS() : initialized_(false),
      odom_helper_("odom"), setup_(false) {

  }

  /**
   * @brief 初始化ROS封装
   * @param name 规划器名称，用于获取私有参数
   * @param tf 变换缓冲区指针，用于坐标变换
   * @param costmap_ros 代价地图ROS封装
   * 
   * 完成以下初始化工作：
   * 1. 创建ROS发布者(全局路径、局部路径可视化)
   * 2. 初始化规划工具类
   * 3. 创建DWAPlanner实例
   * 4. 设置odometry话题
   * 5. 启动动态配置服务
   */
  void DWAPlannerROS::initialize(
      std::string name,
      tf2_ros::Buffer* tf,
      costmap_2d::Costmap2DROS* costmap_ros) {
    if (! isInitialized()) {

      ros::NodeHandle private_nh("~/" + name);
      
      // 创建全局规划路径可视化发布者
      g_plan_pub_ = private_nh.advertise<nav_msgs::Path>("global_plan", 1);
      // 创建局部规划路径可视化发布者
      l_plan_pub_ = private_nh.advertise<nav_msgs::Path>("local_plan", 1);
      
      // 保存tf和costmap指针
      tf_ = tf;
      costmap_ros_ = costmap_ros;
      
      // 获取机器人当前位姿
      costmap_ros_->getRobotPose(current_pose_);

      // 获取代价地图
      costmap_2d::Costmap2D* costmap = costmap_ros_->getCostmap();

      // 初始化本地规划工具类
      planner_util_.initialize(tf, costmap, costmap_ros_->getGlobalFrameID());

      // 创建实际的DWA规划器实例
      dp_ = boost::shared_ptr<DWAPlanner>(new DWAPlanner(name, &planner_util_));

      // 设置odometry话题(如果参数中有指定)
      if( private_nh.getParam( "odom_topic", odom_topic_ ))
      {
        odom_helper_.setOdomTopic( odom_topic_ );
      }
      
      // 标记已初始化
      initialized_ = true;

      // 警告关于已废弃的参数名 - 移除这些将在未来版本中
      nav_core::warnRenamedParameter(private_nh, "max_vel_trans", "max_trans_vel");
      nav_core::warnRenamedParameter(private_nh, "min_vel_trans", "min_trans_vel");
      nav_core::warnRenamedParameter(private_nh, "max_vel_theta", "max_rot_vel");
      nav_core::warnRenamedParameter(private_nh, "min_vel_theta", "min_rot_vel");
      nav_core::warnRenamedParameter(private_nh, "acc_lim_trans", "acc_limit_trans");
      nav_core::warnRenamedParameter(private_nh, "theta_stopped_vel", "rot_stopped_vel");

      // 创建动态配置服务器
      dsrv_ = new dynamic_reconfigure::Server<DWAPlannerConfig>(private_nh);
      // 设置回调函数
      dynamic_reconfigure::Server<DWAPlannerConfig>::CallbackType cb = boost::bind(&DWAPlannerROS::reconfigureCB, this, _1, _2);
      dsrv_->setCallback(cb);
    }
    else{
      ROS_WARN("此规划器已经初始化，不做任何操作");
    }
  }
  
  /**
   * @brief 设置规划器要跟随的全局规划路径
   * @param orig_global_plan 全局规划路径
   * @return 规划更新成功返回true
   * 
   * 当move_base接收到新的全局规划时调用此函数
   */
  bool DWAPlannerROS::setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
    if (! isInitialized()) {
      ROS_ERROR("此规划器未初始化，请先调用initialize()");
      return false;
    }
    // 当收到新规划时，清除目标容差的锁定
    latchedStopRotateController_.resetLatching();

    ROS_INFO("收到新规划");
    return dp_->setPlan(orig_global_plan);
  }

  /**
   * @brief 检查是否已达到目标位置
   * @return 到达目标返回true，否则返回false
   * 
   * 使用LatchedStopRotateController判断是否满足以下条件：
   * 1. 机器人位置在目标xy容差范围内
   * 2. 机器人朝向在目标角度容差范围内
   * 3. 机器人速度足够小(已停止)
   */
  bool DWAPlannerROS::isGoalReached() {
    if (! isInitialized()) {
      ROS_ERROR("此规划器未初始化，请先调用initialize()");
      return false;
    }
    if ( ! costmap_ros_->getRobotPose(current_pose_)) {
      ROS_ERROR("无法获取机器人位姿");
      return false;
    }

    // 使用锁定停止旋转控制器检查目标是否到达
    if(latchedStopRotateController_.isGoalReached(&planner_util_, odom_helper_, current_pose_)) {
      ROS_INFO("目标到达");
      return true;
    } else {
      return false;
    }
  }

  /**
   * @brief 发布局部规划路径用于可视化
   * @param path 局部规划路径
   */
  void DWAPlannerROS::publishLocalPlan(std::vector<geometry_msgs::PoseStamped>& path) {
    base_local_planner::publishPlan(path, l_plan_pub_);
  }


  /**
   * @brief 发布全局规划路径用于可视化
   * @param path 全局规划路径
   */
  void DWAPlannerROS::publishGlobalPlan(std::vector<geometry_msgs::PoseStamped>& path) {
    base_local_planner::publishPlan(path, g_plan_pub_);
  }

  /**
   * @brief 析构函数
   * 
   * 清理动态分配的资源
   */
  DWAPlannerROS::~DWAPlannerROS(){
    // 清理动态配置服务器
    delete dsrv_;
  }



  /**
   * @brief 使用动态窗口法(DWA)计算速度命令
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
  bool DWAPlannerROS::dwaComputeVelocityCommands(geometry_msgs::PoseStamped &global_pose, geometry_msgs::Twist& cmd_vel) {
    // 动态窗口采样方法获取有用的速度命令
    if(! isInitialized()){
      ROS_ERROR("此规划器未初始化，请先调用initialize()");
      return false;
    }

    // 获取机器人当前速度(来自odometry话题)
    geometry_msgs::PoseStamped robot_vel;
    odom_helper_.getRobotVel(robot_vel);

    /* 计时用(取消注释以调试性能)
    struct timeval start, end;
    double start_t, end_t, t_diff;
    gettimeofday(&start, NULL);
    */

    // 计算要跟随的轨迹
    geometry_msgs::PoseStamped drive_cmds;
    drive_cmds.header.frame_id = costmap_ros_->getBaseFrameID();
    
    // 调用DWA规划器查找最佳路径(传入更新后的足迹)
    base_local_planner::Trajectory path = dp_->findBestPath(global_pose, robot_vel, drive_cmds);
    // ROS_ERROR("最佳: %.2f, %.2f, %.2f, %.2f", path.xv_, path.yv_, path.thetav_, path.cost_);

    /* 计时用(取消注释以调试性能)
    gettimeofday(&end, NULL);
    start_t = start.tv_sec + double(start.tv_usec) / 1e6;
    end_t = end.tv_sec + double(end.tv_usec) / 1e6;
    t_diff = end_t - start_t;
    ROS_INFO("周期时间: %.9f", t_diff);
    */

    // 传递速度命令
    cmd_vel.linear.x = drive_cmds.pose.position.x;
    cmd_vel.linear.y = drive_cmds.pose.position.y;
    cmd_vel.angular.z = tf2::getYaw(drive_cmds.pose.orientation);

    // 如果无法移动，通知用户
    std::vector<geometry_msgs::PoseStamped> local_plan;
    if(path.cost_ < 0) {
      ROS_DEBUG_NAMED("dwa_local_planner",
          "DWA局部规划器未能找到有效规划，代价函数丢弃了所有候选。这可能意味着障碍物离机器人太近。");
      local_plan.clear();
      publishLocalPlan(local_plan);
      return false;
    }

    ROS_DEBUG_NAMED("dwa_local_planner", "本周期找到有效速度命令 (%.2f, %.2f, %.2f)", 
                    cmd_vel.linear.x, cmd_vel.linear.y, cmd_vel.angular.z);

    // 填充局部规划用于可视化
    for(unsigned int i = 0; i < path.getPointsSize(); ++i) {
      double p_x, p_y, p_th;
      path.getPoint(i, p_x, p_y, p_th);

      geometry_msgs::PoseStamped p;
      p.header.frame_id = costmap_ros_->getGlobalFrameID();
      p.header.stamp = ros::Time::now();
      p.pose.position.x = p_x;
      p.pose.position.y = p_y;
      p.pose.position.z = 0.0;
      tf2::Quaternion q;
      q.setRPY(0, 0, p_th);
      tf2::convert(q, p.pose.orientation);
      local_plan.push_back(p);
    }

    // 发布信息到可视化器
    publishLocalPlan(local_plan);
    return true;
  }




  /**
   * @brief 计算速度命令发送给机器人底盘
   * @param cmd_vel 输出：计算得到的速度命令
   * @return 成功返回true，否则返回false
   * 
   * 这是BaseLocalPlanner接口的主要函数，由move_base调用
   * 
   * 工作流程：
   * 1. 获取机器人当前位姿
   * 2. 获取局部规划路径
   * 3. 更新DWA规划器的代价函数
   * 4. 判断是否接近目标：
   *    - 如果接近目标：使用锁定停止旋转控制器
   *    - 否则：使用DWA算法计算速度命令
   */
  bool DWAPlannerROS::computeVelocityCommands(geometry_msgs::Twist& cmd_vel) {
    // 根据是否足够接近目标来调度DWA采样控制或停止旋转控制
    if ( ! costmap_ros_->getRobotPose(current_pose_)) {
      ROS_ERROR("无法获取机器人位姿");
      return false;
    }
    
    // 获取局部规划(将全局规划转换到局部坐标系)
    std::vector<geometry_msgs::PoseStamped> transformed_plan;
    if ( ! planner_util_.getLocalPlan(current_pose_, transformed_plan)) {
      ROS_ERROR("无法获取局部规划");
      return false;
    }

    // 如果收到的全局规划为空，则不执行任何操作
    if(transformed_plan.empty()) {
      ROS_WARN_NAMED("dwa_local_planner", "收到空的转换后规划");
      return false;
    }
    ROS_DEBUG_NAMED("dwa_local_planner", "收到转换后的规划，包含 %zu 个点", transformed_plan.size());

    // 即使只是停止和旋转，也更新DWA规划器中的规划，以便checkTrajectory可以工作
    dp_->updatePlanAndLocalCosts(current_pose_, transformed_plan, costmap_ros_->getRobotFootprint());

    // 检查是否已达到目标位置
    if (latchedStopRotateController_.isPositionReached(&planner_util_, current_pose_)) {
      // 发布空规划，因为已到达目标位置
      std::vector<geometry_msgs::PoseStamped> local_plan;
      std::vector<geometry_msgs::PoseStamped> transformed_plan;
      publishGlobalPlan(transformed_plan);
      publishLocalPlan(local_plan);
      base_local_planner::LocalPlannerLimits limits = planner_util_.getCurrentLimits();
      
      // 计算停止旋转的速度命令
      return latchedStopRotateController_.computeVelocityCommandsStopRotate(
          cmd_vel,
          limits.getAccLimits(),         // 加速度限制
          dp_->getSimPeriod(),          // 仿真周期
          &planner_util_,               // 规划工具
          odom_helper_,                 // odometry帮助类
          current_pose_,               // 当前位姿
          // 绑定函数用于检查轨迹合法性
          boost::bind(&DWAPlanner::checkTrajectory, dp_, _1, _2, _3));
    } else {
      // 使用DWA算法计算速度命令
      bool isOk = dwaComputeVelocityCommands(current_pose_, cmd_vel);
      if (isOk) {
        // 发布全局规划用于可视化
        publishGlobalPlan(transformed_plan);
      } else {
        ROS_WARN_NAMED("dwa_local_planner", "DWA规划器未能生成路径");
        std::vector<geometry_msgs::PoseStamped> empty_plan;
        publishGlobalPlan(empty_plan);
      }
      return isOk;
    }
  }


};
