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
 * @file inflation_layer.h
 * @brief 膨胀图层头文件
 * 
 * 本文件定义了膨胀图层（InflationLayer）类，用于对代价地图中的障碍物进行膨胀处理。
 * 膨胀操作会在障碍物周围创建一个代价递减的区域，使路径规划器能够保持与障碍物的安全距离。
 * 
 * 关键设计特点：
 * 1. 继承自 Layer（而非 CostmapLayer）：
 *    - 膨胀层不需要维护独立的栅格数据
 *    - 直接在主地图上操作，读取障碍物位置并写入膨胀代价
 *    - 这与其他图层（StaticLayer、ObstacleLayer）不同，它们需要自己的栅格数据
 * 
 * 2. 膨胀算法：
 *    - 使用预计算的距离和代价缓存表提高效率
 *    - 采用广度优先搜索（BFS）方式从障碍物向外扩展
 *    - 代价随距离指数衰减
 * 
 * 3. 代价计算公式：
 *    - 距离为 0：LETHAL_OBSTACLE（致命障碍物）
 *    - 距离 <= inscribed_radius：INSCRIBED_INFLATED_OBSTACLE（内切膨胀障碍物）
 *    - 距离 > inscribed_radius：代价随距离指数衰减
 *      cost = (INSCRIBED_INFLATED_OBSTACLE - 1) * exp(-weight * (distance - inscribed_radius))
 */

#ifndef COSTMAP_2D_INFLATION_LAYER_H_
#define COSTMAP_2D_INFLATION_LAYER_H_

#include <ros/ros.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/InflationPluginConfig.h>
#include <dynamic_reconfigure/server.h>
#include <boost/thread.hpp>

namespace costmap_2d
{

/**
 * @class CellData
 * @brief 膨胀过程中使用的栅格数据结构
 * 
 * 用于存储待处理栅格的信息，包含：
 * - 栅格索引和在地图中的坐标
 * - 最近障碍物的坐标（用于查表计算距离和代价）
 * 
 * 这个结构是膨胀算法的核心数据单元，用于实现基于距离的优先队列处理。
 */
class CellData
{
public:
  /**
   * @brief 构造函数
   * @param i 栅格在代价地图中的线性索引
   * @param x 栅格的 X 坐标
   * @param y 栅格的 Y 坐标
   * @param sx 最近障碍物栅格的 X 坐标
   * @param sy 最近障碍物栅格的 Y 坐标
   */
  CellData(double i, unsigned int x, unsigned int y, unsigned int sx, unsigned int sy) :
      index_(i), x_(x), y_(y), src_x_(sx), src_y_(sy)
  {
  }
  
  unsigned int index_;   ///< 栅格的线性索引（用于快速访问代价数组）
  unsigned int x_, y_;   ///< 当前栅格的坐标
  unsigned int src_x_, src_y_;  ///< 源障碍物栅格的坐标（用于距离计算）
};

/**
 * @class InflationLayer
 * @brief 膨胀图层类
 * 
 * 膨胀层的工作方式是对主地图上已有的障碍物进行膨胀处理，它不需要维护自己独立的栅格数据。
 * 膨胀算法直接读取主地图的障碍物位置，然后在主地图上标记膨胀区域，因此它只需要继承 Layer 接口即可。
 * 
 * 膨胀过程：
 * 1. 扫描主地图，找到所有致命障碍物（LETHAL_OBSTACLE）
 * 2. 从每个障碍物开始，向周围扩展
 * 3. 根据距离计算并设置膨胀代价
 * 4. 使用 seen_ 数组避免重复处理
 * 
 * 关键参数：
 * - inflation_radius_：膨胀半径（米），决定膨胀影响范围
 * - inscribed_radius_：内切半径（米），机器人足迹的内切圆半径
 * - weight_：代价衰减权重，控制代价随距离下降的速度
 */
class InflationLayer : public Layer
{
public:
  /**
   * @brief 默认构造函数
   * 
   * 初始化所有成员变量为默认值，创建互斥锁。
   */
  InflationLayer();

  /**
   * @brief 析构函数
   * 
   * 清理预计算的缓存表、动态参数服务器和 seen_ 数组。
   */
  virtual ~InflationLayer()
  {
    deleteKernels();
    if (dsrv_)
        delete dsrv_;
    if (seen_)
        delete[] seen_;
  }

  /**
   * @brief 初始化图层
   * 
   * 设置动态参数服务器，调用 matchSize() 初始化缓存。
   */
  virtual void onInitialize();
  
  /**
   * @brief 更新边界
   * 
   * 计算需要更新的地图区域边界。
   * 如果需要重新膨胀（need_reinflation_ = true），则扩展到整个地图。
   * 否则，基于上次更新的边界和膨胀半径计算新边界。
   * 
   * @param robot_x 机器人X位置（未使用）
   * @param robot_y 机器人Y位置（未使用）
   * @param robot_yaw 机器人偏航角（未使用）
   * @param min_x 最小X边界（输出参数）
   * @param min_y 最小Y边界（输出参数）
   * @param max_x 最大X边界（输出参数）
   * @param max_y 最大Y边界（输出参数）
   */
  virtual void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                            double* max_x, double* max_y);
  
  /**
   * @brief 更新代价
   * 
   * 这是膨胀层的核心方法，执行实际的膨胀操作：
   * 1. 扩展更新区域（考虑膨胀半径）
   * 2. 找到所有致命障碍物
   * 3. 按距离顺序处理栅格（使用 map<double, vector> 模拟优先队列）
   * 4. 对每个栅格设置膨胀代价
   * 
   * @param master_grid 主代价地图
   * @param min_i 更新区域最小X索引
   * @param min_j 更新区域最小Y索引
   * @param max_i 更新区域最大X索引
   * @param max_j 更新区域最大Y索引
   */
  virtual void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);
  
  /**
   * @brief 是否离散化
   * @return true - 膨胀层是离散化的
   */
  virtual bool isDiscretized()
  {
    return true;
  }
  
  /**
   * @brief 匹配主地图尺寸
   * 
   * 获取主地图的分辨率，计算栅格化的膨胀半径，预计算缓存表。
   */
  virtual void matchSize();

  /**
   * @brief 重置图层
   * 
   * 重新初始化图层。
   */
  virtual void reset() { onInitialize(); }

  /**
   * @brief 根据距离计算代价
   * 
   * 这是膨胀代价的计算核心：
   * - 距离为 0：返回 LETHAL_OBSTACLE（254）
   * - 距离 <= inscribed_radius：返回 INSCRIBED_INFLATED_OBSTACLE（253）
   * - 距离 > inscribed_radius：计算指数衰减代价
   *   cost = (INSCRIBED_INFLATED_OBSTACLE - 1) * exp(-weight * (distance - inscribed_radius))
   * 
   * 代价曲线：
   *   LETHAL_OBSTACLE (254)
   *       |
   *   INSCRIBED_INFLATED_OBSTACLE (253) --+
   *                                        \
   *                                         \  指数衰减
   *                                          \
   *   FREE_SPACE (0)  <----------------------+
   * 
   * @param distance 到障碍物的距离（栅格数）
   * @return 该距离对应的代价值
   */
  virtual inline unsigned char computeCost(double distance) const
  {
    unsigned char cost = 0;
    if (distance == 0)
      cost = LETHAL_OBSTACLE;  // 障碍物本身
    else if (distance * resolution_ <= inscribed_radius_)
      cost = INSCRIBED_INFLATED_OBSTACLE;  // 内切区域内
    else
    {
      // 欧氏距离上的指数衰减
      double euclidean_distance = distance * resolution_;
      double factor = exp(-1.0 * weight_ * (euclidean_distance - inscribed_radius_));
      cost = (unsigned char)((INSCRIBED_INFLATED_OBSTACLE - 1) * factor);
    }
    return cost;
  }

  /**
   * @brief 设置膨胀参数
   * @param inflation_radius 膨胀半径（米）
   * @param cost_scaling_factor 代价缩放因子（权重）
   */
  void setInflationParameters(double inflation_radius, double cost_scaling_factor);

protected:
  /**
   * @brief 足迹变化回调
   * 
   * 当机器人足迹改变时调用，更新内切半径并重新计算缓存。
   */
  virtual void onFootprintChanged();
  
  boost::recursive_mutex* inflation_access_;  ///< 互斥锁，保护膨胀参数和缓存

  double resolution_;           ///< 地图分辨率（米/栅格）
  double inflation_radius_;     ///< 膨胀半径（米）
  double inscribed_radius_;     ///< 内切半径（米），机器人足迹的内切圆半径
  double weight_;               ///< 代价衰减权重
  bool inflate_unknown_;        ///< 是否膨胀未知区域

private:
  /**
   * @brief 查找预计算的距离
   * 
   * 从缓存表中查找两个栅格之间的距离。
   * 使用绝对坐标差作为索引。
   * 
   * @param mx 当前栅格 X 坐标
   * @param my 当前栅格 Y 坐标
   * @param src_x 源障碍物栅格 X 坐标
   * @param src_y 源障碍物栅格 Y 坐标
   * @return 欧氏距离（栅格数）
   */
  inline double distanceLookup(int mx, int my, int src_x, int src_y)
  {
    unsigned int dx = abs(mx - src_x);
    unsigned int dy = abs(my - src_y);
    return cached_distances_[dx][dy];
  }

  /**
   * @brief 查找预计算的代价
   * 
   * 从缓存表中查找指定距离对应的代价值。
   * 
   * @param mx 当前栅格 X 坐标
   * @param my 当前栅格 Y 坐标
   * @param src_x 源障碍物栅格 X 坐标
   * @param src_y 源障碍物栅格 Y 坐标
   * @return 代价值
   */
  inline unsigned char costLookup(int mx, int my, int src_x, int src_y)
  {
    unsigned int dx = abs(mx - src_x);
    unsigned int dy = abs(my - src_y);
    return cached_costs_[dx][dy];
  }

  /**
   * @brief 计算缓存表
   * 
   * 预计算距离和代价缓存表，避免运行时重复计算。
   * 缓存表大小为 (cell_inflation_radius_ + 2) x (cell_inflation_radius_ + 2)。
   */
  void computeCaches();
  
  /**
   * @brief 删除缓存表
   * 
   * 释放预计算缓存表的内存。
   */
  void deleteKernels();
  
  /**
   * @brief 膨胀指定区域
   * 
   * 对指定区域内的障碍物执行膨胀操作。
   * 
   * @param min_i 最小X索引
   * @param min_j 最小Y索引
   * @param max_i 最大X索引
   * @param max_j 最大Y索引
   * @param master_grid 主代价地图
   */
  void inflate_area(int min_i, int min_j, int max_i, int max_j, unsigned char* master_grid);

  /**
   * @brief 将世界距离转换为栅格距离
   * @param world_dist 世界距离（米）
   * @return 栅格距离
   */
  unsigned int cellDistance(double world_dist)
  {
    return layered_costmap_->getCostmap()->cellDistance(world_dist);
  }

  /**
   * @brief 将栅格加入膨胀队列
   * 
   * 检查栅格是否已处理，如果未处理且在膨胀半径内，则加入对应距离的队列。
   * 
   * @param index 栅格线性索引
   * @param mx 栅格 X 坐标
   * @param my 栅格 Y 坐标
   * @param src_x 源障碍物 X 坐标
   * @param src_y 源障碍物 Y 坐标
   */
  inline void enqueue(unsigned int index, unsigned int mx, unsigned int my,
                      unsigned int src_x, unsigned int src_y);

  unsigned int cell_inflation_radius_;       ///< 栅格化的膨胀半径
  unsigned int cached_cell_inflation_radius_; ///< 已缓存的栅格化膨胀半径
  
  /**
   * @brief 膨胀栅格队列
   * 
   * 使用 map<距离, 栅格列表> 存储待处理的栅格。
   * 这种结构可以按距离顺序处理栅格，模拟优先队列的功能，
   * 但比优先队列更高效（避免了频繁的堆操作）。
   */
  std::map<double, std::vector<CellData> > inflation_cells_;

  bool* seen_;      ///< 标记数组，记录栅格是否已被处理
  int seen_size_;   ///< seen_ 数组的大小

  unsigned char** cached_costs_;     ///< 预计算的代价缓存表
  double** cached_distances_;        ///< 预计算的距离缓存表
  
  double last_min_x_, last_min_y_, last_max_x_, last_max_y_;  ///< 上次更新的边界

  dynamic_reconfigure::Server<costmap_2d::InflationPluginConfig> *dsrv_;  ///< 动态参数服务器
  
  /**
   * @brief 动态参数重配置回调
   * @param config 新配置
   * @param level 配置变更级别
   */
  void reconfigureCB(costmap_2d::InflationPluginConfig &config, uint32_t level);

  bool need_reinflation_;  ///< 是否需要重新膨胀整个地图
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_INFLATION_LAYER_H_
