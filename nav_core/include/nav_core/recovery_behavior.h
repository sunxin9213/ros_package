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
#ifndef NAV_CORE_RECOVERY_BEHAVIOR_H
#define NAV_CORE_RECOVERY_BEHAVIOR_H

/**
 * @file recovery_behavior.h
 * @brief 恢复行为基类头文件
 *
 * 本文件定义了恢复行为的抽象接口。
 * 当导航过程中出现问题(如机器人卡住、规划失败等)时，
 * 恢复行为会被触发以尝试解决问题。
 *
 * 典型的恢复行为包括：
 * 1. 清除代价地图 - 清除局部或全局代价地图中的障碍物信息
 * 2. 旋转恢复 - 原地旋转以发现新路径
 * 3. 后退 - 向后移动以摆脱困境
 */

#include <costmap_2d/costmap_2d_ros.h>
#include <tf2_ros/buffer.h>

namespace nav_core {
  /**
   * @class RecoveryBehavior
   * @brief 恢复行为基类接口
   *
   * 所有恢复行为必须实现以下接口：
   * 1. initialize() - 初始化恢复行为
   * 2. runBehavior() - 执行恢复行为
   *
   * 恢复行为触发条件(由move_base控制)：
   * - 局部规划失败次数超过阈值
   * - 机器人无法移动到目标
   * - 检测到振荡(来回摆动)
   */
  class RecoveryBehavior{
    public:
      /**
       * @brief 初始化恢复行为
       * @param name 恢复行为名称
       * @param tf 坐标变换缓冲区指针
       * @param global_costmap 全局代价地图指针
       * @param local_costmap 局部代价地图指针
       */
      virtual void initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* global_costmap, costmap_2d::Costmap2DROS* local_costmap) = 0;

      /**
       * @brief 执行恢复行为
       *
       * 此函数实现具体的恢复逻辑，如：
       * - 清除代价地图
       * - 旋转
       * - 后退
       * - 重新规划路径
       */
      virtual void runBehavior() = 0;

      /**
       * @brief 虚析构函数
       */
      virtual ~RecoveryBehavior(){}

    protected:
      RecoveryBehavior(){}
  };
};  // namespace nav_core

#endif  // NAV_CORE_RECOVERY_BEHAVIOR_H
