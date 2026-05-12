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
 * Author: TKruse
 *********************************************************************/

#ifndef PREFER_FORWARD_COST_FUNCTION_H_
#define PREFER_FORWARD_COST_FUNCTION_H_

#include <base_local_planner/trajectory_cost_function.h>

namespace base_local_planner {

/**
 * @class PreferForwardCostFunction
 * @brief 前进偏好代价函数
 *
 * 优先选择向前运动的轨迹,惩罚向后运动的轨迹
 * 对于某些底盘设计,后退运动可能不灵活或不安全
 * 此代价函数鼓励机器人向前运动
 */
class PreferForwardCostFunction: public base_local_planner::TrajectoryCostFunction {
public:
  /**
   * @brief 构造函数
   *
   * @param penalty 惩罚因子(越高越偏好前进)
   */
  PreferForwardCostFunction(double penalty) : penalty_(penalty) {}
  
  /**
   * @brief 析构函数
   */
  ~PreferForwardCostFunction() {}

  /**
   * @brief 对轨迹进行评分
   *
   * @param traj 待评分的轨迹
   * @return 代价分数(正值表示前进,负值表示后退)
   */
  double scoreTrajectory(Trajectory &traj);

  /**
   * @brief 准备函数
   * @return 总是返回true
   */
  bool prepare() {return true;};

  /**
   * @brief 设置惩罚因子
   *
   * @param penalty 惩罚因子
   */
  void setPenalty(double penalty) {
    penalty_ = penalty;
  }

private:
  double penalty_; ///< 惩罚因子(越高越偏好前进运动)
};

} /* namespace base_local_planner */
#endif /* PREFER_FORWARD_COST_FUNCTION_H_ */
