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

#ifndef TRAJECTORYCOSTFUNCTION_H_
#define TRAJECTORYCOSTFUNCTION_H_

#include <base_local_planner/trajectory.h>

namespace base_local_planner {

/**
 * @class TrajectoryCostFunction
 * @brief 轨迹代价函数抽象基类
 *
 * 提供轨迹评分接口,用于评估候选轨迹的优劣
 * 在每次采样过程中,会使用代价函数对一组轨迹进行评分
 *
 * 使用方式:
 * 1. prepare() 在每批轨迹评分前调用,用于准备上下文
 * 2. scoreTrajectory() 对每条轨迹进行评分
 *
 * 常见实现:
 * - ObstacleCostFunction: 障碍物碰撞检测
 * - OscillationCostFunction: 震荡检测
 * - MapGridCostFunction: 路径接近度
 * - PreferForwardCostFunction: 前进偏好
 * - TwirlingCostFunction: 旋转代价
 */
class TrajectoryCostFunction {
public:

  /**
   * @brief 准备函数
   *
   * 在每批轨迹评分前调用,用于更新上下文信息
   * 子类可以重写此函数
   *
   * @return false表示有错误,导致轨迹评分失败
   */
  virtual bool prepare() = 0;

  /**
   * @brief 对轨迹进行评分
   *
   * @param traj 待评分的轨迹
   * @return 轨迹代价分数(负值表示不可行)
   */
  virtual double scoreTrajectory(Trajectory &traj) = 0;

  /**
   * @brief 获取代价缩放因子
   * @return 缩放因子
   */
  double getScale() {
    return scale_;
  }

  /**
   * @brief 设置代价缩放因子
   *
   * @param scale 缩放因子,用于调整代价权重
   */
  void setScale(double scale) {
    scale_ = scale;
  }

  /**
   * @brief 虚析构函数
   */
  virtual ~TrajectoryCostFunction() {}

protected:
  /**
   * @brief 构造函数
   *
   * @param scale 代价缩放因子(默认1.0)
   */
  TrajectoryCostFunction(double scale = 1.0): scale_(scale) {}

private:
  double scale_; ///< 代价缩放因子
};

}

#endif /* TRAJECTORYCOSTFUNCTION_H_ */
