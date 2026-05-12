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
 * @file map_grid_cost_function.h
 * @brief 地图网格代价函数头文件
 *
 * 基于地图网格的轨迹代价计算类:
 * - 使用距离场(Distance Field)评估轨迹
 * - 支持局部目标函数和全局路径函数
 * - 多种代价聚合方式(最后点/求和/乘积)
 * - 计算效率高，可快速评估数百条轨迹
 */

#ifndef MAP_GRID_COST_FUNCTION_H_
#define MAP_GRID_COST_FUNCTION_H_

#include <base_local_planner/trajectory_cost_function.h>

#include <costmap_2d/costmap_2d.h>
#include <base_local_planner/map_grid.h>

namespace base_local_planner {

/**
 * @brief 代价聚合类型枚举
 *
 * 用于指定如何将轨迹上多个点的代价合并为单一代价值:
 * - Last: 只使用轨迹最后一点的值(如果之前没有碰撞)
 * - Sum: 将轨迹上所有点的值求和
 * - Product: 将轨迹上所有(非零)点的值相乘
 */
enum CostAggregationType { Last, Sum, Product};

/**
 * @brief 地图网格代价函数类
 *
 * 基于地图网格的轨迹代价评估器:
 * - 地图网格覆盖代价地图区域，包含障碍物信息
 * - 通过设置某些单元格距离为0，然后向周围传播距离
 * - 填充可到达区域，用于计算到目标的路径距离
 *
 * 使用网格地图的方法具有计算效率高的优点
 * 可以快速对数百条轨迹进行评分
 *
 * 可用于:
 * - 偏好沿指定路径行驶的轨迹
 * - 偏好接近目标的轨迹
 *
 * @param costmap_ros 代价地图对象引用，提供机器人周围障碍物更新
 * @param xshift 评分点相对于机器人中心位姿的x方向偏移
 * @param yshift 评分点相对于机器人中心位姿的y方向偏移
 * @param is_local_goal_function 是否为局部目标函数(评分局部目标而非整个路径)
 * @param aggregationType 轨迹上代价的聚合方式
 */
class MapGridCostFunction: public base_local_planner::TrajectoryCostFunction {
public:
  /**
   * @brief 构造函数
   * @param costmap 代价地图指针
   * @param xshift 评分点x方向偏移(米)
   * @param yshift 评分点y方向偏移(米)
   * @param is_local_goal_function 是否为局部目标函数
   * @param aggregationType 代价聚合类型
   */
  MapGridCostFunction(costmap_2d::Costmap2D* costmap,
      double xshift = 0.0,
      double yshift = 0.0,
      bool is_local_goal_function = false,
      CostAggregationType aggregationType = Last);

  ~MapGridCostFunction() {}

  /**
   * @brief 设置目标位姿列表
   *
   * 在网格上设置目标线段，将对应单元格的距记为0
   * 这会重置网格并进行距离传播计算
   *
   * @param target_poses 目标位姿向量
   */
  void setTargetPoses(std::vector<geometry_msgs::PoseStamped> target_poses);

  /**
   * @brief 设置评分点x方向偏移
   * @param xshift 偏移量(米)
   */
  void setXShift(double xshift) {xshift_ = xshift;}
  
  /**
   * @brief 设置评分点y方向偏移
   * @param yshift 偏移量(米)
   */
  void setYShift(double yshift) {yshift_ = yshift;}

  /**
   * @brief 设置路径失败时是否停止评估
   *
   * 如果设为true，轨迹上任何一点失败都会导致整条轨迹被拒绝
   * 默认值为true
   *
   * @param stop_on_failure 是否在失败时停止
   */
  void setStopOnFailure(bool stop_on_failure) {stop_on_failure_ = stop_on_failure;}

  /**
   * @brief 准备函数，在评分前调用
   *
   * 重置路径距离场并进行波前传播
   * 根据is_local_goal_function设置局部目标或全局目标单元
   *
   * @return true 准备成功
   */
  bool prepare();

  /**
   * @brief 对轨迹进行评分
   *
   * 遍历轨迹上的采样点，根据地图网格中的距离值计算代价
   * 支持多种聚合方式: Last(最后点)、Sum(求和)、Product(乘积)
   *
   * @param traj 待评分的轨迹
   * @return 轨迹代价，负值表示无效轨迹
   */
  double scoreTrajectory(Trajectory &traj);

  /**
   * @brief 获取障碍物代价常量
   *
   * 返回表示单元格在障碍物内的代价值
   *
   * @return 障碍物代价值
   */
  double obstacleCosts() {
    return map_.obstacleCosts();
  }

  /**
   * @brief 获取不可达单元代价常量
   *
   * 返回表示单元格未被波前传播到达的代价值
   * (例如被墙壁阻挡，位于网格覆盖区域之外)
   *
   * @return 不可达单元代价值
   */
  double unreachableCellCosts() {
    return map_.unreachableCellCosts();
  }

  /**
   * @brief 获取指定单元格的代价(用于调试)
   *
   * @param cx 单元格x坐标
   * @param cy 单元格y坐标
   * @return 该单元格的代价值
   */
  double getCellCosts(unsigned int cx, unsigned int cy);

private:
  /// 目标位姿列表
  std::vector<geometry_msgs::PoseStamped> target_poses_;
  /// 代价地图指针
  costmap_2d::Costmap2D* costmap_;

  /// 地图网格对象
  base_local_planner::MapGrid map_;
  /// 代价聚合类型
  CostAggregationType aggregationType_;
  
  /// 评分点相对于机器人中心的偏移
  /// xshift和yshift允许对机器人中心以外的点进行评分(如车头或车尾)
  /// 这有助于对齐或保持特定车轮在轨迹上，默认都为0
  double xshift_;
  double yshift_;
  
  /// 是否使用局部目标函数
  /// 如果为true，在路径上寻找合适的局部目标
  /// 否则使用完整路径计算代价
  bool is_local_goal_function_;
  
  /// 路径失败时是否停止
  bool stop_on_failure_;
};

} /* namespace base_local_planner */
#endif /* MAP_GRID_COST_FUNCTION_H_ */
