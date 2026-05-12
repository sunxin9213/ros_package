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

/**
 * @file oscillation_cost_function.cpp
 * @brief 震荡代价函数实现文件
 *
 * 用于检测和防止机器人在一个方向上反复震荡
 * 如果机器人频繁切换运动方向(如前进->后退->前进)，会触发震荡标志
 * 被标记震荡的运动方向将被惩罚，禁止执行
 */

#include <base_local_planner/oscillation_cost_function.h>

#include <cmath>

namespace base_local_planner {

/**
 * @brief 默认构造函数
 */
OscillationCostFunction::OscillationCostFunction() {
}

/**
 * @brief 析构函数
 */
OscillationCostFunction::~OscillationCostFunction() {
  prev_stationary_pos_ = Eigen::Vector3f::Zero();
}

/**
 * @brief 设置震荡重置距离和角度
 *
 * 当机器人移动超过此距离或角度时，清除震荡标志
 *
 * @param dist 重置距离阈值(米)
 * @param angle 重置角度阈值(弧度)
 */
void OscillationCostFunction::setOscillationResetDist(double dist, double angle) {
  oscillation_reset_dist_ = dist;
  oscillation_reset_angle_ = angle;
}

/**
 * @brief 更新震荡标志
 *
 * 检测轨迹是否会导致震荡，并检查是否可以重置震荡标志
 *
 * @param pos 机器人当前位置
 * @param traj 候选轨迹
 * @param min_vel_trans 最小平移速度阈值
 */
void OscillationCostFunction::updateOscillationFlags(Eigen::Vector3f pos, base_local_planner::Trajectory* traj, double min_vel_trans) {
  if (traj->cost_ >= 0) {
    if (setOscillationFlags(traj, min_vel_trans)) {
      prev_stationary_pos_ = pos;
    }
    // 如果有限制条件，检查是否可以重置震荡标志
    if(forward_pos_only_ || forward_neg_only_
        || strafe_pos_only_ || strafe_neg_only_
        || rot_pos_only_ || rot_neg_only_){
      resetOscillationFlagsIfPossible(pos, prev_stationary_pos_);
    }
  }
}

/**
 * @brief 检查是否可以重置震荡标志
 *
 * 如果机器人移动超过设定阈值，则清除所有震荡标志
 *
 * @param pos 当前位置
 * @param prev 上次位置
 */
void OscillationCostFunction::resetOscillationFlagsIfPossible(const Eigen::Vector3f& pos, const Eigen::Vector3f& prev) {
  double x_diff = pos[0] - prev[0];
  double y_diff = pos[1] - prev[1];
  double sq_dist = x_diff * x_diff + y_diff * y_diff;

  double th_diff = pos[2] - prev[2];

  // 如果移动距离足够远，可以重置标志
  if (sq_dist > oscillation_reset_dist_ * oscillation_reset_dist_ ||
      fabs(th_diff) > oscillation_reset_angle_) {
    resetOscillationFlags();
  }
}

/**
 * @brief 重置所有震荡标志
 *
 * 清除所有方向震荡限制，允许机器人向任何方向运动
 */
void OscillationCostFunction::resetOscillationFlags() {
  strafe_pos_only_ = false;
  strafe_neg_only_ = false;
  strafing_pos_ = false;
  strafing_neg_ = false;

  rot_pos_only_ = false;
  rot_neg_only_ = false;
  rotating_pos_ = false;
  rotating_neg_ = false;

  forward_pos_only_ = false;
  forward_neg_only_ = false;
  forward_pos_ = false;
  forward_neg_ = false;
}

bool OscillationCostFunction::setOscillationFlags(base_local_planner::Trajectory* t, double min_vel_trans) {
  bool flag_set = false;
  //set oscillation flags for moving forward and backward
  if (t->xv_ < 0.0) {
    if (forward_pos_) {
      forward_neg_only_ = true;
      flag_set = true;
    }
    forward_pos_ = false;
    forward_neg_ = true;
  }
  if (t->xv_ > 0.0) {
    if (forward_neg_) {
      forward_pos_only_ = true;
      flag_set = true;
    }
    forward_neg_ = false;
    forward_pos_ = true;
  }

  //we'll only set flags for strafing and rotating when we're not moving forward at all
  if (fabs(t->xv_) <= min_vel_trans) {
    //check negative strafe
    if (t->yv_ < 0) {
      if (strafing_pos_) {
        strafe_neg_only_ = true;
        flag_set = true;
      }
      strafing_pos_ = false;
      strafing_neg_ = true;
    }

    //check positive strafe
    if (t->yv_ > 0) {
      if (strafing_neg_) {
        strafe_pos_only_ = true;
        flag_set = true;
      }
      strafing_neg_ = false;
      strafing_pos_ = true;
    }

    //check negative rotation
    if (t->thetav_ < 0) {
      if (rotating_pos_) {
        rot_neg_only_ = true;
        flag_set = true;
      }
      rotating_pos_ = false;
      rotating_neg_ = true;
    }

    //check positive rotation
    if (t->thetav_ > 0) {
      if (rotating_neg_) {
        rot_pos_only_ = true;
        flag_set = true;
      }
      rotating_neg_ = false;
      rotating_pos_ = true;
    }
  }
  return flag_set;
}

/**
 * @brief 评估轨迹的震荡代价
 *
 * 如果轨迹与震荡标志冲突，返回惩罚值
 * 否则返回0(无代价)
 *
 * @param traj 要评估的轨迹
 * @return 0.0 允许运动, -5.0 禁止该方向运动
 */
double OscillationCostFunction::scoreTrajectory(Trajectory &traj) {
  // 如果被标记为只能前进，却要后退
  if ((forward_pos_only_ && traj.xv_ < 0.0) ||
      // 被标记为只能后退，却要前进
      (forward_neg_only_ && traj.xv_ > 0.0) ||
      // 被标记为只能左移，却要右移
      (strafe_pos_only_  && traj.yv_ < 0.0) ||
      // 被标记为只能右移，却要左移
      (strafe_neg_only_  && traj.yv_ > 0.0) ||
      // 被标记为只能正转，却要反转
      (rot_pos_only_     && traj.thetav_ < 0.0) ||
      // 被标记为只能反转，却要正转
      (rot_neg_only_     && traj.thetav_ > 0.0)) {
    return -5.0;  // 禁止该方向运动
  }
  return 0.0;
}

} /* namespace base_local_planner */
