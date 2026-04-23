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
#ifndef ROTATE_RECOVERY_ROTATE_RECOVERY_H
#define ROTATE_RECOVERY_ROTATE_RECOVERY_H
#include <nav_core/recovery_behavior.h>      // 导航核心恢复行为接口
#include <costmap_2d/costmap_2d_ros.h>       // 代价地图ROS封装
#include <tf2_ros/buffer.h>                   // TF2变换缓冲
#include <base_local_planner/costmap_model.h> // 代价地图模型(用于碰撞检测)
#include <string>

namespace rotate_recovery
{

/**
 * @class RotateRecovery
 * @brief 旋转恢复行为类 - 使机器人在原地旋转以尝试清除障碍物
 *
 * 当导航失败时(例如机器人卡住),此恢复行为会让机器人进行原地旋转:
 * 1. 首先旋转180度
 * 2. 然后转回原来方向
 *
 * 这样做的好处:
 * - 可以让机器人从死胡同或卡住的状态中解脱
 * - 旋转过程中可以更新激光雷达数据,发现新的可通行区域
 * - 原地旋转不需要很大的空间
 */
class RotateRecovery : public nav_core::RecoveryBehavior
{
public:
  /**
   * @brief 构造函数
   *
   * 注意: 仅仅创建对象,实际的初始化需要调用initialize()方法
   */
  RotateRecovery();

  /**
   * @brief 初始化旋转恢复行为
   *
   * 从参数服务器加载配置参数,包括:
   * - sim_granularity: 仿真粒度(弧度),默认0.017弧度(约1度)
   * - frequency: 控制频率,默认20Hz
   * - acc_lim_th: 角加速度限制
   * - max_rotational_vel: 最大旋转速度
   * - min_rotational_vel: 最小原地旋转速度
   * - tolerance: 角度容差(弧度),判断是否到达目标角度
   *
   * @param name 命名空间名称,用于加载私有参数
   * @param tf TF变换缓冲指针(当前未使用)
   * @param global_costmap 全局代价地图指针(当前未使用)
   * @param local_costmap 局部代价地图指针,用于获取机器人的位置和足迹
   */
  void initialize(std::string name, tf2_ros::Buffer*,
                  costmap_2d::Costmap2DROS*, costmap_2d::Costmap2DROS* local_costmap);

  /**
   * @brief 执行旋转恢复行为
   *
   * 这是恢复行为的主要执行函数,会:
   * 1. 获取机器人当前姿态
   * 2. 计算需要旋转的角度(先转180度,再转回来)
   * 3. 循环发布旋转命令直到完成或检测到碰撞
   * 4. 使用世界模型检查轨迹是否有碰撞风险
   */
  void runBehavior();

  /**
   * @brief 析构函数,释放动态分配的资源
   */
  ~RotateRecovery();

private:
  costmap_2d::Costmap2DROS* local_costmap_;  //!< 局部代价地图指针,用于获取机器人状态
  bool initialized_;                          //!< 标记是否已初始化
  double sim_granularity_;                    //!< 仿真粒度(弧度),用于碰撞检查的步长
  double min_rotational_vel_;                 //!< 最小旋转速度(rad/s)
  double max_rotational_vel_;                 //!< 最大旋转速度(rad/s)
  double acc_lim_th_;                         //!< 角加速度限制(rad/s²)
  double tolerance_;                          //!< 角度容差(弧度),用于判断是否到达目标
  double frequency_;                          //!< 控制循环频率(Hz)
  base_local_planner::CostmapModel* world_model_;  //!< 代价地图模型,用于计算足迹碰撞代价
};
};  // namespace rotate_recovery
#endif  // ROTATE_RECOVERY_ROTATE_RECOVERY_H
