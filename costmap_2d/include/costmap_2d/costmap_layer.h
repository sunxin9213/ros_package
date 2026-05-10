/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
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
 *     from this software without any specific prior written permission.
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
 *         David V. Lu!!
 *********************************************************************/

/**
 * @file costmap_layer.h
 * @brief 代价地图图层基类定义
 * 
 * 本文件定义了 CostmapLayer 类，它是所有代价地图图层（如静态层、障碍物层、膨胀层）
 * 的中间基类。CostmapLayer 同时继承自 Layer（图层接口）和 Costmap2D（二维代价地图），
 * 提供了将本图层代价数据合并到主地图的多种策略。
 * 
 * 类继承关系：
 *   Layer (接口层)        Costmap2D (数据层)
 *        \                    /
 *         \                  /
 *          →  CostmapLayer  ←  (中间基类，维护自己的栅格数据)
 *                  |
 *            ------------
 *            |          |
 *        StaticLayer  ObstacleLayer (继承CostmapLayer，有独立栅格数据)
 *
 *   Layer (接口层)
 *        |
 *   InflationLayer (直接继承Layer，无独立栅格数据，直接操作主地图)
 * 
 * 核心功能：
 * - 提供多种代价合并策略（最大值、覆盖、累加等）
 * - 管理额外边界区域
 * - 支持图层尺寸与主地图匹配
 */

#ifndef COSTMAP_2D_COSTMAP_LAYER_H_
#define COSTMAP_2D_COSTMAP_LAYER_H_

#include <ros/ros.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>

namespace costmap_2d
{

/**
 * @class CostmapLayer
 * @brief 代价地图图层的中间基类
 * 
 * CostmapLayer 是 Layer 和 Costmap2D 的多重继承组合：
 * - 继承 Layer：提供图层生命周期管理接口
 * - 继承 Costmap2D：每个图层维护自己的代价地图数据
 * 
 * 这种设计允许每个图层独立管理自己的栅格数据，
 * 然后通过 updateCosts() 方法将数据合并到主地图。
 */
class CostmapLayer : public Layer, public Costmap2D
{
public:
  /**
   * @brief 默认构造函数
   * 
   * 初始化额外边界相关的成员变量。
   * 额外边界用于处理外部数据源对地图的修改。
   */
  CostmapLayer() : has_extra_bounds_(false),
    extra_min_x_(1e6), extra_max_x_(-1e6),
    extra_min_y_(1e6), extra_max_y_(-1e6) {}

  /**
   * @brief 检查图层是否为离散化地图
   * @return 始终返回 true，表示这是一个栅格化的代价地图图层
   */
  bool isDiscretized()
  {
    return true;
  }

  /**
   * @brief 调整图层尺寸以匹配主地图
   * 
   * 当主地图尺寸改变时，调用此方法使图层尺寸与主地图保持一致。
   * 子类可以重写此方法以执行额外的初始化操作。
   */
  virtual void matchSize();

  /**
   * @brief 清除指定区域以外的所有栅格
   * 
   * 将指定矩形区域以外的所有栅格设置为 NO_INFORMATION（未知状态），
   * 保留指定区域内的数据不变。
   * 
   * @param start_x 保留区域起始 X 坐标（栅格索引）
   * @param start_y 保留区域起始 Y 坐标（栅格索引）
   * @param end_x 保留区域结束 X 坐标（栅格索引）
   * @param end_y 保留区域结束 Y 坐标（栅格索引）
   */
  virtual void clearArea(int start_x, int start_y, int end_x, int end_y);

  /**
   * @brief 添加额外边界区域
   * 
   * 当外部数据源修改了地图值时，应调用此方法通知系统包含该区域。
   * 这确保了 updateBounds() 能够包含所有需要更新的区域。
   * 
   * 使用场景示例：
   * - 用户通过 RViz 工具手动标记障碍物
   * - 外部节点发布障碍物信息
   * 
   * @param mx0 边界框最小 X 坐标（世界坐标，米）
   * @param my0 边界框最小 Y 坐标（世界坐标，米）
   * @param mx1 边界框最大 X 坐标（世界坐标，米）
   * @param my1 边界框最大 Y 坐标（世界坐标，米）
   */
  void addExtraBounds(double mx0, double my0, double mx1, double my1);

protected:
  /**
   * @brief 使用完全覆盖策略更新主地图
   * 
   * 将本图层的所有值（包括 NO_INFORMATION）直接写入主地图，
   * 完全覆盖主地图原有值。
   * 
   * 特点：
   * - 本图层的数据完全替换主地图数据
   * - 包括 NO_INFORMATION（255）也会写入
   * 
   * 适用场景：静态层，因为静态地图是基准数据
   * 
   * @param master_grid 主地图引用
   * @param min_i 更新区域最小 X 索引
   * @param min_j 更新区域最小 Y 索引
   * @param max_i 更新区域最大 X 索引
   * @param max_j 更新区域最大 Y 索引
   */
  void updateWithTrueOverwrite(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 使用条件覆盖策略更新主地图
   * 
   * 将本图层的有效值（非 NO_INFORMATION）写入主地图，
   * NO_INFORMATION 区域保持主地图原值不变。
   * 
   * 特点：
   * - 只覆盖本图层有有效数据的区域
   * - 本图层的 NO_INFORMATION 不会覆盖主地图数据
   * 
   * 适用场景：障碍物层，只在有障碍物信息的地方更新
   * 
   * @param master_grid 主地图引用
   * @param min_i 更新区域最小 X 索引
   * @param min_j 更新区域最小 Y 索引
   * @param max_i 更新区域最大 X 索引
   * @param max_j 更新区域最大 Y 索引
   */
  void updateWithOverwrite(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 使用最大值策略更新主地图
   * 
   * 将主地图的每个栅格值设置为主地图原值和本图层值的较大者。
   * 这是障碍物层的默认合并策略。
   * 
   * 合并规则：
   * - 如果本图层值为 NO_INFORMATION：保持主地图原值
   * - 如果主地图值为 NO_INFORMATION：使用本图层值
   * - 否则：取两者中的较大值
   * 
   * 特点：
   * - 障碍物信息会被保留（取最大值）
   * - 多个障碍物源可以叠加
   * 
   * 适用场景：障碍物层，确保障碍物信息不被覆盖
   * 
   * @param master_grid 主地图引用
   * @param min_i 更新区域最小 X 索引
   * @param min_j 更新区域最小 Y 索引
   * @param max_i 更新区域最大 X 索引
   * @param max_j 更新区域最大 Y 索引
   */
  void updateWithMax(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 使用累加策略更新主地图
   * 
   * 将本图层的值累加到主地图上，用于表示风险程度的叠加。
   * 
   * 合并规则：
   * - 如果本图层值为 NO_INFORMATION：保持主地图原值
   * - 如果主地图值为 NO_INFORMATION：使用本图层值
   * - 否则：累加两值，但不超过 INSCRIBED_INFLATED_OBSTACLE - 1
   * 
   * 特点：
   * - 多个源的风险可以累加
   * - 有上限保护，防止溢出
   * 
   * 适用场景：膨胀层或风险地图，表示危险程度的叠加
   * 
   * @param master_grid 主地图引用
   * @param min_i 更新区域最小 X 索引
   * @param min_j 更新区域最小 Y 索引
   * @param max_i 更新区域最大 X 索引
   * @param max_j 更新区域最大 Y 索引
   */
  void updateWithAddition(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 扩展边界框以包含指定点
   * 
   * 辅助方法，用于更新边界框使其包含给定的坐标点。
   * 通常在 updateBounds() 中使用。
   * 
   * @param x 要包含的 X 坐标
   * @param y 要包含的 Y 坐标
   * @param min_x 边界框最小 X（输入/输出参数）
   * @param min_y 边界框最小 Y（输入/输出参数）
   * @param max_x 边界框最大 X（输入/输出参数）
   * @param max_y 边界框最大 Y（输入/输出参数）
   */
  void touch(double x, double y, double* min_x, double* min_y, double* max_x, double* max_y);

  /**
   * @brief 将额外边界合并到更新边界中
   * 
   * 如果之前调用了 addExtraBounds()，此方法会将额外边界合并到
   * 当前更新边界中。应在 updateBounds() 方法开头调用。
   * 
   * @param min_x 边界框最小 X（输入/输出参数）
   * @param min_y 边界框最小 Y（输入/输出参数）
   * @param max_x 边界框最大 X（输入/输出参数）
   * @param max_y 边界框最大 Y（输入/输出参数）
   */
  void useExtraBounds(double* min_x, double* min_y, double* max_x, double* max_y);

  bool has_extra_bounds_;  ///< 是否有额外边界待处理

private:
  double extra_min_x_;   ///< 额外边界最小 X 坐标
  double extra_max_x_;   ///< 额外边界最大 X 坐标
  double extra_min_y_;   ///< 额外边界最小 Y 坐标
  double extra_max_y_;   ///< 额外边界最大 Y 坐标
};

}  // namespace costmap_2d
#endif  // COSTMAP_2D_COSTMAP_LAYER_H_
