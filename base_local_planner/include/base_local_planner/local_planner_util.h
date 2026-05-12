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

#ifndef ABSTRACT_LOCAL_PLANNER_ODOM_H_
#define ABSTRACT_LOCAL_PLANNER_ODOM_H_

#include <nav_core/base_local_planner.h>

#include <boost/thread.hpp>

#include <costmap_2d/costmap_2d.h>
#include <tf2_ros/buffer.h>

#include <base_local_planner/local_planner_limits.h>


namespace base_local_planner {

/**
 * @class LocalPlannerUtil
 * @brief 局部规划器工具类
 *
 * 实现了许多局部规划器实现可能需要的基础设施代码
 * 提供以下功能:
 * - 全局规划管理
 * - 代价地图访问
 * - 坐标系转换
 * - 参数动态配置
 * - 局部规划获取
 */
class LocalPlannerUtil {

private:
  std::string name_; ///< 规划器名称
  std::string global_frame_; ///< 全局坐标系

  costmap_2d::Costmap2D* costmap_; ///< 代价地图指针
  tf2_ros::Buffer* tf_; ///< TF变换缓冲区指针


  std::vector<geometry_msgs::PoseStamped> global_plan_; ///< 全局规划路径


  boost::mutex limits_configuration_mutex_; ///< 限制配置互斥锁
  bool setup_; ///< 是否已设置
  LocalPlannerLimits default_limits_; ///< 默认限制参数
  LocalPlannerLimits limits_; ///< 当前限制参数
  bool initialized_; ///< 是否已初始化

public:

  /**
   * @brief 动态参数配置回调函数
   *
   * 当动态参数服务器更新参数时调用此函数
   *
   * @param config 新的配置参数
   * @param restore_defaults 是否恢复默认参数
   */
  void reconfigureCB(LocalPlannerLimits &config, bool restore_defaults);

  /**
   * @brief 默认构造函数
   */
  LocalPlannerUtil() : initialized_(false) {}

  /**
   * @brief 析构函数
   */
  ~LocalPlannerUtil() {
  }

  /**
   * @brief 初始化局部规划器工具
   *
   * @param tf TF变换缓冲区指针
   * @param costmap 代价地图指针
   * @param global_frame 全局坐标系
   */
  void initialize(tf2_ros::Buffer* tf,
      costmap_2d::Costmap2D* costmap,
      std::string global_frame);

  /**
   * @brief 获取全局目标点
   *
   * @param goal_pose 输出:目标位姿
   * @return true:成功获取; false:获取失败
   */
  bool getGoal(geometry_msgs::PoseStamped& goal_pose);

  /**
   * @brief 设置全局规划路径
   *
   * @param orig_global_plan 全局规划路径
   * @return true:成功设置; false:设置失败
   */
  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

  /**
   * @brief 获取局部规划
   *
   * 将全局规划转换为局部规划(在代价地图坐标系中)
   *
   * @param global_pose 机器人全局位姿
   * @param transformed_plan 输出:转换后的局部规划
   * @return true:成功获取; false:获取失败
   */
  bool getLocalPlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& transformed_plan);

  /**
   * @brief 获取代价地图指针
   * @return 代价地图指针
   */
  costmap_2d::Costmap2D* getCostmap();

  /**
   * @brief 获取当前限制参数
   * @return 当前限制参数
   */
  LocalPlannerLimits getCurrentLimits();

  /**
   * @brief 获取全局坐标系
   * @return 全局坐标系名称
   */
  std::string getGlobalFrame(){ return global_frame_; }
};




};

#endif /* ABSTRACT_LOCAL_PLANNER_ODOM_H_ */
