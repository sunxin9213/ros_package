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

#ifndef OBSTACLE_COST_FUNCTION_H_
#define OBSTACLE_COST_FUNCTION_H_

#include <base_local_planner/trajectory_cost_function.h>

#include <base_local_planner/costmap_model.h>
#include <costmap_2d/costmap_2d.h>

namespace base_local_planner {

/**
 * @class ObstacleCostFunction
 * @brief 障碍物代价函数
 *
 * 使用代价地图检测轨迹是否与障碍物碰撞
 * 如果机器人的足迹在轨迹的任何一点与障碍物重叠,则返回负代价
 *
 * 特性:
 * - 支持足迹缩放:根据速度动态调整足迹大小
 * - 支持代价累加:可以选择对轨迹上所有点求和或取最大
 * - 使用世界模型进行精确的碰撞检测
 */
class ObstacleCostFunction : public TrajectoryCostFunction {

public:
  /**
   * @brief 构造函数
   *
   * @param costmap 代价地图指针
   */
  ObstacleCostFunction(costmap_2d::Costmap2D* costmap);
  
  /**
   * @brief 析构函数
   */
  ~ObstacleCostFunction();

  /**
   * @brief 准备函数
   * @return true:准备成功
   */
  bool prepare();
  
  /**
   * @brief 对轨迹进行障碍物代价评分
   *
   * 检查轨迹上所有点是否有障碍物碰撞
   *
   * @param traj 待评分的轨迹
   * @return 代价值:
   *   - 负值:轨迹与障碍物碰撞
   *   - 正值或0:轨迹安全(代价值表示安全程度)
   */
  double scoreTrajectory(Trajectory &traj);

  /**
   * @brief 设置是否累加分数
   *
   * @param score_sums true:对轨迹所有点代价求和; false:取最大值
   */
  void setSumScores(bool score_sums){ sum_scores_=score_sums; }

  /**
   * @brief 设置参数
   *
   * @param max_trans_vel 最大平移速度
   * @param max_scaling_factor 最大足迹缩放因子
   * @param scaling_speed 缩放速度阈值
   */
  void setParams(double max_trans_vel, double max_scaling_factor, double scaling_speed);
  
  /**
   * @brief 设置机器人足迹
   *
   * @param footprint_spec 机器人足迹(凸多边形顶点列表)
   */
  void setFootprint(std::vector<geometry_msgs::Point> footprint_spec);

  /**
   * @brief 计算足迹缩放因子
   *
   * 根据轨迹速度计算足迹应该缩放的比例
   * 使得高速运动时足迹更大,以提高安全性
   *
   * @param traj 轨迹
   * @param scaling_speed 缩放速度阈值
   * @param max_trans_vel 最大平移速度
   * @param max_scaling_factor 最大缩放因子
   * @return 缩放因子(1.0表示不缩放)
   */
  static double getScalingFactor(Trajectory &traj, double scaling_speed, double max_trans_vel, double max_scaling_factor);
  
  /**
   * @brief 计算单个点的足迹代价
   *
   * @param x x坐标(世界)
   * @param y y坐标(世界)
   * @param th 航向角
   * @param scale 足迹缩放因子
   * @param footprint_spec 足迹规格
   * @param costmap 代价地图
   * @param world_model 世界模型
   * @return 代价值
   */
  static double footprintCost(
      const double& x,
      const double& y,
      const double& th,
      double scale,
      std::vector<geometry_msgs::Point> footprint_spec,
      costmap_2d::Costmap2D* costmap,
      base_local_planner::WorldModel* world_model);

private:
  costmap_2d::Costmap2D* costmap_; ///< 代价地图指针
  std::vector<geometry_msgs::Point> footprint_spec_; ///< 机器人足迹
  base_local_planner::WorldModel* world_model_; ///< 世界模型指针
  double max_trans_vel_; ///< 最大平移速度
  bool sum_scores_; ///< 是否累加分数
  double max_scaling_factor_; ///< 最大缩放因子
  double scaling_speed_; ///< 缩放速度阈值
};

} /* namespace base_local_planner */
#endif /* OBSTACLE_COST_FUNCTION_H_ */
