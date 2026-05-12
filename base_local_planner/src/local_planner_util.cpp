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

/**
 * @file local_planner_util.cpp
 * @brief 局部规划器工具实现文件
 *
 * 提供局部规划器的通用工具功能:
 * - 初始化管理
 * - 参数配置
 * - 全局路径管理
 */

#include <base_local_planner/local_planner_util.h>

#include <base_local_planner/goal_functions.h>

namespace base_local_planner {

/**
 * @brief 初始化局部规划器工具
 *
 * @param tf tf2缓冲区指针，用于坐标变换
 * @param costmap 代价地图指针
 * @param global_frame 全局坐标系名称
 *
 * @note 只能初始化一次，重复初始化会输出警告
 */
void LocalPlannerUtil::initialize(
    tf2_ros::Buffer* tf,
    costmap_2d::Costmap2D* costmap,
    std::string global_frame) {
  if(!initialized_) {
    tf_ = tf;
    costmap_ = costmap;
    global_frame_ = global_frame;
    initialized_ = true;
  }
  else{
    ROS_WARN("Planner utils have already been initialized, doing nothing.");
  }
}

/**
 * @brief 动态参数配置回调
 *
 * 当使用dynamic_reconfigure修改参数时调用此函数
 *
 * @param config 新的参数配置
 * @param restore_defaults 是否恢复默认参数
 */
void LocalPlannerUtil::reconfigureCB(LocalPlannerLimits &config, bool restore_defaults)
{
  // 如果要求恢复默认参数且已配置过，则恢复
  if(setup_ && restore_defaults) {
    config = default_limits_;
  }

  // 首次配置时保存默认参数
  if(!setup_) {
    default_limits_ = config;
    setup_ = true;
  }
  
  // 线程安全地更新参数
  boost::mutex::scoped_lock l(limits_configuration_mutex_);
  limits_ = LocalPlannerLimits(config);
}

/**
 * @brief 获取代价地图指针
 *
 * @return 代价地图对象的指针
 */
costmap_2d::Costmap2D* LocalPlannerUtil::getCostmap() {
  return costmap_;
}

/**
 * @brief 获取当前的速度和加速度限制参数
 *
 * @return LocalPlannerLimits结构体，包含速度/加速度限制
 */
LocalPlannerLimits LocalPlannerUtil::getCurrentLimits() {
  boost::mutex::scoped_lock l(limits_configuration_mutex_);
  return limits_;
}

/**
 * @brief 获取全局目标点
 *
 * 从全局路径中提取目标点(路径的最后一个点)
 *
 * @param goal_pose 输出: 目标位姿
 * @return true 获取成功, false 失败
 */
bool LocalPlannerUtil::getGoal(geometry_msgs::PoseStamped& goal_pose) {
  // 假设全局目标是全局路径的最后一个点
  return base_local_planner::getGoalPose(*tf_,
        global_plan_,
        global_frame_,
        goal_pose);
}

/**
 * @brief 设置全局路径
 *
 * 当导航接收到新的全局路径时调用
 *
 * @param orig_global_plan 新的全局路径
 * @return true 设置成功
 */
bool LocalPlannerUtil::setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
  if(!initialized_){
    ROS_ERROR("Planner utils have not been initialized, please call initialize() first");
    return false;
  }

  // 清空旧的全局路径
  global_plan_.clear();

  // 设置新的全局路径
  global_plan_ = orig_global_plan;

  return true;
}

/**
 * @brief 获取局部路径
 *
 * 将全局路径变换到机器人当前坐标系，并进行裁剪
 *
 * @param global_pose 机器人在全局坐标系中的当前位姿
 * @param transformed_plan 输出: 变换后的局部路径
 * @return true 获取成功, false 失败
 */
bool LocalPlannerUtil::getLocalPlan(const geometry_msgs::PoseStamped& global_pose, std::vector<geometry_msgs::PoseStamped>& transformed_plan) {
  // 将全局路径变换到当前坐标系
  if(!base_local_planner::transformGlobalPlan(
      *tf_,
      global_plan_,
      global_pose,
      *costmap_,
      global_frame_,
      transformed_plan)) {
    ROS_WARN("Could not transform the global plan to the frame of the controller");
    return false;
  }

  // 根据机器人位置裁剪路径(移除已走过的部分)
  if(limits_.prune_plan) {
    base_local_planner::prunePlan(global_pose, transformed_plan, global_plan_);
  }
  return true;
}




} // namespace
