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
 * @file inflation_layer.cpp
 * @brief 膨胀图层实现
 * 
 * 本文件实现了膨胀图层的核心算法，主要功能：
 * 1. 对代价地图中的障碍物进行膨胀处理
 * 2. 在障碍物周围创建代价递减的区域
 * 3. 使路径规划器能够保持与障碍物的安全距离
 * 
 * 膨胀算法说明：
 * - 使用广度优先搜索（BFS）从障碍物向外扩展
 * - 使用 map<距离, 栅格列表> 模拟优先队列
 * - 预计算距离和代价缓存表提高效率
 * - 代价随距离指数衰减
 */

#include <algorithm>
#include <costmap_2d/inflation_layer.h>
#include <costmap_2d/costmap_math.h>
#include <costmap_2d/footprint.h>
#include <boost/thread.hpp>
#include <pluginlib/class_list_macros.h>

// 注册为插件，允许通过 pluginlib 动态加载
PLUGINLIB_EXPORT_CLASS(costmap_2d::InflationLayer, costmap_2d::Layer)

using costmap_2d::LETHAL_OBSTACLE;
using costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using costmap_2d::NO_INFORMATION;

namespace costmap_2d
{

/**
 * @brief 构造函数 - 初始化所有成员变量
 * 
 * 将所有数值变量初始化为 0 或极值，指针初始化为 NULL。
 * 创建递归互斥锁用于保护膨胀参数和缓存。
 */
InflationLayer::InflationLayer()
  : resolution_(0)
  , inflation_radius_(0)
  , inscribed_radius_(0)
  , weight_(0)
  , inflate_unknown_(false)
  , cell_inflation_radius_(0)
  , cached_cell_inflation_radius_(0)
  , dsrv_(NULL)
  , seen_(NULL)
  , cached_costs_(NULL)
  , cached_distances_(NULL)
  , last_min_x_(-std::numeric_limits<float>::max())
  , last_min_y_(-std::numeric_limits<float>::max())
  , last_max_x_(std::numeric_limits<float>::max())
  , last_max_y_(std::numeric_limits<float>::max())
{
  // 创建递归互斥锁
  // 递归锁允许同一线程多次获取锁，防止嵌套调用时死锁
  inflation_access_ = new boost::recursive_mutex();
}

/**
 * @brief 初始化图层
 * 
 * 设置动态参数服务器，初始化 seen_ 数组和缓存。
 * 使用互斥锁保护初始化过程。
 */
void InflationLayer::onInitialize()
{
  {
    // 获取互斥锁，使用 RAII 方式自动管理
    boost::unique_lock < boost::recursive_mutex > lock(*inflation_access_);
    
    // 创建节点句柄
    ros::NodeHandle nh("~/" + name_), g_nh;
    
    current_ = true;
    
    // 清理旧的 seen_ 数组
    if (seen_)
      delete[] seen_;
    seen_ = NULL;
    seen_size_ = 0;
    
    need_reinflation_ = false;

    // 设置动态参数回调
    dynamic_reconfigure::Server<costmap_2d::InflationPluginConfig>::CallbackType cb = boost::bind(
        &InflationLayer::reconfigureCB, this, _1, _2);

    // 创建或更新动态参数服务器
    if (dsrv_ != NULL){
      dsrv_->clearCallback();
      dsrv_->setCallback(cb);
    }
    else
    {
      dsrv_ = new dynamic_reconfigure::Server<costmap_2d::InflationPluginConfig>(ros::NodeHandle("~/" + name_));
      dsrv_->setCallback(cb);
    }
  }

  // 匹配主地图尺寸，初始化缓存
  matchSize();
}

/**
 * @brief 动态参数重配置回调
 * 
 * 处理运行时参数变更：
 * - inflation_radius：膨胀半径
 * - cost_scaling_factor：代价衰减权重
 * - enabled：是否启用
 * - inflate_unknown：是否膨胀未知区域
 * 
 * @param config 新配置
 * @param level 配置变更级别（未使用）
 */
void InflationLayer::reconfigureCB(costmap_2d::InflationPluginConfig &config, uint32_t level)
{
  // 设置膨胀参数
  setInflationParameters(config.inflation_radius, config.cost_scaling_factor);

  // 如果启用状态或膨胀未知区域设置改变，需要重新膨胀
  if (enabled_ != config.enabled || inflate_unknown_ != config.inflate_unknown) {
    enabled_ = config.enabled;
    inflate_unknown_ = config.inflate_unknown;
    need_reinflation_ = true;
  }
}

/**
 * @brief 匹配主地图尺寸
 * 
 * 获取主地图的分辨率，计算栅格化的膨胀半径，预计算缓存表。
 * 同时分配 seen_ 数组用于标记已处理的栅格。
 */
void InflationLayer::matchSize()
{
  boost::unique_lock < boost::recursive_mutex > lock(*inflation_access_);
  
  // 获取主地图
  costmap_2d::Costmap2D* costmap = layered_costmap_->getCostmap();
  
  // 获取分辨率
  resolution_ = costmap->getResolution();
  
  // 计算栅格化的膨胀半径
  cell_inflation_radius_ = cellDistance(inflation_radius_);
  
  // 预计算距离和代价缓存
  computeCaches();

  // 分配 seen_ 数组
  unsigned int size_x = costmap->getSizeInCellsX(), size_y = costmap->getSizeInCellsY();
  if (seen_)
    delete[] seen_;
  seen_size_ = size_x * size_y;
  seen_ = new bool[seen_size_];
}

/**
 * @brief 更新边界
 * 
 * 计算需要更新的地图区域边界。
 * 
 * 边界计算策略：
 * 1. 如果需要重新膨胀（need_reinflation_ = true）：
 *    - 设置边界为整个地图范围
 *    - 这确保所有区域都会被重新处理
 * 
 * 2. 正常更新：
 *    - 保存上次的边界
 *    - 扩展当前边界（考虑膨胀半径）
 *    - 确保新旧边界之间的区域被正确处理
 * 
 * @param robot_x 机器人X位置（未使用）
 * @param robot_y 机器人Y位置（未使用）
 * @param robot_yaw 机器人偏航角（未使用）
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void InflationLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x,
                                           double* min_y, double* max_x, double* max_y)
{
  if (need_reinflation_)
  {
    // 需要重新膨胀整个地图
    // 保存当前边界
    last_min_x_ = *min_x;
    last_min_y_ = *min_y;
    last_max_x_ = *max_x;
    last_max_y_ = *max_y;
    
    // 设置边界为整个地图
    // 使用 float::max 而非 double::max，因为 Costmap2D::worldToMapEnforceBounds() 有兼容性问题
    *min_x = -std::numeric_limits<float>::max();
    *min_y = -std::numeric_limits<float>::max();
    *max_x = std::numeric_limits<float>::max();
    *max_y = std::numeric_limits<float>::max();
    
    need_reinflation_ = false;
  }
  else
  {
    // 正常更新：扩展边界以包含膨胀半径
    double tmp_min_x = last_min_x_;
    double tmp_min_y = last_min_y_;
    double tmp_max_x = last_max_x_;
    double tmp_max_y = last_max_y_;
    
    last_min_x_ = *min_x;
    last_min_y_ = *min_y;
    last_max_x_ = *max_x;
    last_max_y_ = *max_y;
    
    // 扩展边界（减去/加上膨胀半径）
    *min_x = std::min(tmp_min_x, *min_x) - inflation_radius_;
    *min_y = std::min(tmp_min_y, *min_y) - inflation_radius_;
    *max_x = std::max(tmp_max_x, *max_x) + inflation_radius_;
    *max_y = std::max(tmp_max_y, *max_y) + inflation_radius_;
  }
}

/**
 * @brief 足迹变化回调
 * 
 * 当机器人足迹改变时调用：
 * 1. 更新内切半径（机器人足迹的内切圆半径）
 * 2. 重新计算栅格化的膨胀半径
 * 3. 重新计算缓存表
 * 4. 标记需要重新膨胀
 */
void InflationLayer::onFootprintChanged()
{
  // 获取内切半径
  inscribed_radius_ = layered_costmap_->getInscribedRadius();
  
  // 重新计算栅格化的膨胀半径
  cell_inflation_radius_ = cellDistance(inflation_radius_);
  
  // 重新计算缓存
  computeCaches();
  
  // 标记需要重新膨胀
  need_reinflation_ = true;

  ROS_DEBUG("InflationLayer::onFootprintChanged(): num footprint points: %lu,"
            " inscribed_radius_ = %.3f, inflation_radius_ = %.3f",
            layered_costmap_->getFootprint().size(), inscribed_radius_, inflation_radius_);
}

/**
 * @brief 更新代价 - 膨胀算法核心
 * 
 * 这是膨胀层的核心方法，执行实际的膨胀操作。
 * 
 * 算法流程：
 * 1. 扩展更新区域（考虑膨胀半径）
 * 2. 初始化 seen_ 数组（标记已处理栅格）
 * 3. 扫描更新区域，找到所有致命障碍物
 * 4. 使用 BFS 方式按距离顺序处理栅格：
 *    a. 从距离 0 开始（障碍物本身）
 *    b. 处理每个距离层的所有栅格
 *    c. 对每个栅格设置膨胀代价
 *    d. 将相邻栅格加入对应距离的队列
 * 5. 清空膨胀队列
 * 
 * 数据结构说明：
 * - inflation_cells_：map<距离, 栅格列表>
 *   使用 map 的有序性实现按距离顺序处理
 *   比优先队列更高效（避免频繁堆操作）
 * 
 * - seen_：标记数组
 *   避免重复处理同一栅格
 *   每个栅格只被处理一次，保留最高代价
 * 
 * @param master_grid 主代价地图
 * @param min_i 更新区域最小X索引
 * @param min_j 更新区域最小Y索引
 * @param max_i 更新区域最大X索引
 * @param max_j 更新区域最大Y索引
 */
void InflationLayer::updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // 获取互斥锁
  boost::unique_lock < boost::recursive_mutex > lock(*inflation_access_);
  
  // 如果图层禁用或膨胀半径为 0，直接返回
  if (!enabled_ || (cell_inflation_radius_ == 0))
    return;

  // 确保膨胀队列为空（每个周期开始时应该为空）
  ROS_ASSERT_MSG(inflation_cells_.empty(), "The inflation list must be empty at the beginning of inflation");

  // 获取主地图数据
  unsigned char* master_array = master_grid.getCharMap();
  unsigned int size_x = master_grid.getSizeInCellsX(), size_y = master_grid.getSizeInCellsY();

  // 检查并初始化 seen_ 数组
  if (seen_ == NULL) {
    ROS_WARN("InflationLayer::updateCosts(): seen_ array is NULL");
    seen_size_ = size_x * size_y;
    seen_ = new bool[seen_size_];
  }
  else if (seen_size_ != size_x * size_y)
  {
    ROS_WARN("InflationLayer::updateCosts(): seen_ array size is wrong");
    delete[] seen_;
    seen_size_ = size_x * size_y;
    seen_ = new bool[seen_size_];
  }
  
  // 初始化 seen_ 数组为 false
  memset(seen_, false, size_x * size_y * sizeof(bool));

  // 扩展更新区域
  // 边界外的栅格可能影响边界内的代价，需要包含进来
  min_i -= cell_inflation_radius_;
  min_j -= cell_inflation_radius_;
  max_i += cell_inflation_radius_;
  max_j += cell_inflation_radius_;

  // 限制在地图范围内
  min_i = std::max(0, min_i);
  min_j = std::max(0, min_j);
  max_i = std::min(int(size_x), max_i);
  max_j = std::min(int(size_y), max_j);

  // 步骤1：找到所有致命障碍物
  // 距离 0.0 对应障碍物本身
  std::vector<CellData>& obs_bin = inflation_cells_[0.0];
  for (int j = min_j; j < max_j; j++)
  {
    for (int i = min_i; i < max_i; i++)
    {
      int index = master_grid.getIndex(i, j);
      unsigned char cost = master_array[index];
      if (cost == LETHAL_OBSTACLE)
      {
        // 将障碍物加入距离 0 的队列
        // src_x, src_y 设为自身坐标（障碍物是源）
        obs_bin.push_back(CellData(index, i, j, i, j));
      }
    }
  }

  // 步骤2：按距离顺序处理栅格
  // map 自动按距离排序，实现 BFS 效果
  std::map<double, std::vector<CellData> >::iterator bin;
  for (bin = inflation_cells_.begin(); bin != inflation_cells_.end(); ++bin)
  {
    for (int i = 0; i < bin->second.size(); ++i)
    {
      // 处理当前距离层的所有栅格
      const CellData& cell = bin->second[i];

      unsigned int index = cell.index_;

      // 跳过已处理的栅格
      if (seen_[index])
      {
        continue;
      }

      // 标记为已处理
      seen_[index] = true;

      unsigned int mx = cell.x_;
      unsigned int my = cell.y_;
      unsigned int sx = cell.src_x_;
      unsigned int sy = cell.src_y_;

      // 计算并设置膨胀代价
      // 从缓存表查找代价
      unsigned char cost = costLookup(mx, my, sx, sy);
      unsigned char old_cost = master_array[index];
      
      // 代价合并策略：
      // 1. 对于未知区域，根据 inflate_unknown_ 参数决定是否更新
      // 2. 对于已知区域，取新旧代价的最大值
      if (old_cost == NO_INFORMATION && (inflate_unknown_ ? (cost > FREE_SPACE) : (cost >= INSCRIBED_INFLATED_OBSTACLE)))
        master_array[index] = cost;
      else
        master_array[index] = std::max(old_cost, cost);

      // 将相邻栅格加入队列
      // 每个栅格检查四个邻居（上下左右）
      if (mx > 0)
        enqueue(index - 1, mx - 1, my, sx, sy);
      if (my > 0)
        enqueue(index - size_x, mx, my - 1, sx, sy);
      if (mx < size_x - 1)
        enqueue(index + 1, mx + 1, my, sx, sy);
      if (my < size_y - 1)
        enqueue(index + size_x, mx, my + 1, sx, sy);
    }
  }

  // 清空膨胀队列，为下一周期做准备
  inflation_cells_.clear();
}

/**
 * @brief 将栅格加入膨胀队列
 * 
 * 检查栅格是否满足加入队列的条件：
 * 1. 未被处理过（seen_[index] == false）
 * 2. 在膨胀半径内
 * 
 * 如果满足条件，将栅格加入对应距离的队列。
 * 
 * @param index 栅格线性索引
 * @param mx 栅格 X 坐标
 * @param my 栅格 Y 坐标
 * @param src_x 源障碍物 X 坐标
 * @param src_y 源障碍物 Y 坐标
 */
inline void InflationLayer::enqueue(unsigned int index, unsigned int mx, unsigned int my,
                                    unsigned int src_x, unsigned int src_y)
{
  // 跳过已处理的栅格
  if (!seen_[index])
  {
    // 从缓存表查找距离
    // 缓存表比实际需要的范围大一格，用于边界检查
    double distance = distanceLookup(mx, my, src_x, src_y);

    // 只处理膨胀半径内的栅格
    if (distance > cell_inflation_radius_)
      return;

    // 将栅格加入对应距离的队列
    inflation_cells_[distance].push_back(CellData(index, mx, my, src_x, src_y));
  }
}

/**
 * @brief 计算缓存表
 * 
 * 预计算距离和代价缓存表，避免运行时重复计算。
 * 
 * 缓存表说明：
 * - cached_distances_[dx][dy]：存储 (dx, dy) 的欧氏距离
 * - cached_costs_[dx][dy]：存储对应距离的代价值
 * 
 * 表大小为 (cell_inflation_radius_ + 2) x (cell_inflation_radius_ + 2)：
 * - +1 是因为需要包含膨胀半径边界
 * - +1 是用于边界检查（enqueue 函数中）
 */
void InflationLayer::computeCaches()
{
  // 如果膨胀半径为 0，不需要缓存
  if (cell_inflation_radius_ == 0)
    return;

  // 如果膨胀半径改变，重新分配缓存表
  if (cell_inflation_radius_ != cached_cell_inflation_radius_)
  {
    // 删除旧缓存
    deleteKernels();

    // 分配新缓存
    cached_costs_ = new unsigned char*[cell_inflation_radius_ + 2];
    cached_distances_ = new double*[cell_inflation_radius_ + 2];

    // 计算距离缓存
    // cached_distances_[dx][dy] = sqrt(dx^2 + dy^2)
    for (unsigned int i = 0; i <= cell_inflation_radius_ + 1; ++i)
    {
      cached_costs_[i] = new unsigned char[cell_inflation_radius_ + 2];
      cached_distances_[i] = new double[cell_inflation_radius_ + 2];
      for (unsigned int j = 0; j <= cell_inflation_radius_ + 1; ++j)
      {
        // hypot(i, j) = sqrt(i^2 + j^2)
        cached_distances_[i][j] = hypot(i, j);
      }
    }

    cached_cell_inflation_radius_ = cell_inflation_radius_;
  }

  // 计算代价缓存
  // cached_costs_[dx][dy] = computeCost(cached_distances_[dx][dy])
  for (unsigned int i = 0; i <= cell_inflation_radius_ + 1; ++i)
  {
    for (unsigned int j = 0; j <= cell_inflation_radius_ + 1; ++j)
    {
      cached_costs_[i][j] = computeCost(cached_distances_[i][j]);
    }
  }
}

/**
 * @brief 删除缓存表
 * 
 * 释放预计算缓存表的内存。
 * 按照分配的逆序释放：先释放每行，再释放行指针数组。
 */
void InflationLayer::deleteKernels()
{
  // 释放距离缓存
  if (cached_distances_ != NULL)
  {
    for (unsigned int i = 0; i <= cached_cell_inflation_radius_ + 1; ++i)
    {
      if (cached_distances_[i])
        delete[] cached_distances_[i];
    }
    if (cached_distances_)
      delete[] cached_distances_;
    cached_distances_ = NULL;
  }

  // 释放代价缓存
  if (cached_costs_ != NULL)
  {
    for (unsigned int i = 0; i <= cached_cell_inflation_radius_ + 1; ++i)
    {
      if (cached_costs_[i])
        delete[] cached_costs_[i];
    }
    delete[] cached_costs_;
    cached_costs_ = NULL;
  }
}

/**
 * @brief 设置膨胀参数
 * 
 * 更新膨胀半径和代价缩放因子。
 * 如果参数改变，重新计算缓存并标记需要重新膨胀。
 * 
 * @param inflation_radius 膨胀半径（米）
 * @param cost_scaling_factor 代价缩放因子（权重）
 */
void InflationLayer::setInflationParameters(double inflation_radius, double cost_scaling_factor)
{
  // 只有参数改变时才更新
  if (weight_ != cost_scaling_factor || inflation_radius_ != inflation_radius)
  {
    // 获取互斥锁，保护缓存访问
    boost::unique_lock < boost::recursive_mutex > lock(*inflation_access_);

    // 更新参数
    inflation_radius_ = inflation_radius;
    cell_inflation_radius_ = cellDistance(inflation_radius_);
    weight_ = cost_scaling_factor;
    
    // 标记需要重新膨胀
    need_reinflation_ = true;
    
    // 重新计算缓存
    computeCaches();
  }
}

}  // namespace costmap_2d
