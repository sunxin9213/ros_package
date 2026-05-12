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

#ifndef OSCILLATION_COST_FUNCTION_H_
#define OSCILLATION_COST_FUNCTION_H_

#include <base_local_planner/trajectory_cost_function.h>
#include <Eigen/Core>

namespace base_local_planner {

/**
 * @class OscillationCostFunction
 * @brief 震荡检测代价函数
 *
 * 用于检测和防止机器人运动时的震荡行为
 * 跟踪机器人的运动方向(前进、后退、左转、右转、横移)
 * 如果检测到反复改变运动方向,则增加代价以避免选择导致震荡的轨迹
 *
 * 震荡类型:
 * - 前进/后退震荡: 反复在前进和后退之间切换
 * - 左转/右转震荡: 反复在左转和右转之间切换
 * - 横移震荡: 反复在左右横移之间切换
 */
class OscillationCostFunction: public base_local_planner::TrajectoryCostFunction {
public:
  /**
   * @brief 默认构造函数
   */
  OscillationCostFunction();
  
  /**
   * @brief 析构函数
   */
  virtual ~OscillationCostFunction();

  /**
   * @brief 对轨迹进行评分
   *
   * @param traj 待评分的轨迹
   * @return 轨迹代价(负值表示震荡,正值或0表示正常)
   */
  double scoreTrajectory(Trajectory &traj);

  /**
   * @brief 准备函数
   * @return 总是返回true
   */
  bool prepare() {return true;};

  /**
   * @brief 重置震荡标志
   *
   * 清除所有震荡检测标志,允许机器人重新选择任何方向的运动
   */
  void resetOscillationFlags();


  /**
   * @brief 更新震荡标志
   *
   * 根据机器人当前位置和选中的轨迹更新震荡检测标志
   *
   * @param pos 机器人当前位置
   * @param traj 选中的轨迹
   * @param min_vel_trans 最小平移速度阈值
   */
  void updateOscillationFlags(Eigen::Vector3f pos, base_local_planner::Trajectory* traj, double min_vel_trans);

  /**
   * @brief 设置震荡重置距离和角度
   *
   * @param dist 平移震荡重置距离(m)
   * @param angle 旋转震荡重置角度(rad)
   */
  void setOscillationResetDist(double dist, double angle);

private:

  /**
   * @brief 如果可能则重置震荡标志
   *
   * 当机器人移动一定距离后,清除震荡标志
   *
   * @param pos 当前位置
   * @param prev 上次位置
   */
  void resetOscillationFlagsIfPossible(const Eigen::Vector3f& pos, const Eigen::Vector3f& prev);

  /**
   * @brief 设置震荡标志
   *
   * 当选中某个轨迹后,根据轨迹的运动方向设置相应的标志
   * 以防止机器人在下一帧选择相反方向的运动
   *
   * @param t 选中的轨迹
   * @param min_vel_trans 最小平移速度阈值
   * @return true:设置了标志; false:未设置
   */
  bool setOscillationFlags(base_local_planner::Trajectory* t, double min_vel_trans);

  // 震荡检测标志
  bool strafe_pos_only_, strafe_neg_only_, strafing_pos_, strafing_neg_; ///< 横移震荡标志
  bool rot_pos_only_, rot_neg_only_, rotating_pos_, rotating_neg_; ///< 旋转震荡标志
  bool forward_pos_only_, forward_neg_only_, forward_pos_, forward_neg_; ///< 前进震荡标志

  // 参数
  double oscillation_reset_dist_; ///< 震荡重置平移距离
  double oscillation_reset_angle_; ///< 震荡重置旋转角度

  Eigen::Vector3f prev_stationary_pos_; ///< 上次静止位置
};

} /* namespace base_local_planner */
#endif /* OSCILLATION_COST_FUNCTION_H_ */
