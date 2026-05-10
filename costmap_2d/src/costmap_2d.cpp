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
 *         David V. Lu!!
 *********************************************************************/
/**
 * @file costmap_2d.cpp
 * @brief Costmap2D类的实现文件
 * 
 * 本文件实现了二维代价地图的核心功能，包括：
 * - 地图初始化、调整大小、重置
 * - 坐标系转换（世界坐标↔栅格坐标）
 * - 代价值的读写操作
 * - 多边形操作（填充、轮廓、光栅化）
 * - 地图复制和移动
 * - 射线追踪（Bresenham算法）
 */

#include <costmap_2d/costmap_2d.h>
#include <cstdio>

using namespace std;

namespace costmap_2d
{
/**
 * @brief Costmap2D的参数化构造函数
 * 
 * 根据指定的尺寸和参数创建一个新的代价地图。初始化过程包括：
 * 1. 设置地图的基本参数（尺寸、分辨率、原点）
 * 2. 创建互斥锁用于线程安全
 * 3. 分配内存并初始化地图数据为默认值
 * 
 * @param cells_size_x 地图在X方向的栅格数
 * @param cells_size_y 地图在Y方向的栅格数
 * @param resolution 栅格分辨率（米/栅格）
 * @param origin_x 地图原点的世界坐标X值（米）
 * @param origin_y 地图原点的世界坐标Y值（米）
 * @param default_value 初始化时的默认代价值（0=自由，255=障碍物）
 */
Costmap2D::Costmap2D(unsigned int cells_size_x, unsigned int cells_size_y, double resolution,
                     double origin_x, double origin_y, unsigned char default_value) :
    size_x_(cells_size_x), size_y_(cells_size_y), resolution_(resolution), origin_x_(origin_x),
    origin_y_(origin_y), costmap_(NULL), default_value_(default_value)
{
  access_ = new mutex_t();

  // 创建地图数据结构
  initMaps(size_x_, size_y_);
  // 用默认值重置地图
  resetMaps();
}

/**
 * @brief 删除地图数据
 * 
 * 释放地图数据占用的内存。此函数是线程安全的，使用互斥锁保护对costmap_的访问。
 */
void Costmap2D::deleteMaps()
{
  // 使用互斥锁确保线程安全的内存释放
  boost::unique_lock<mutex_t> lock(*access_);
  delete[] costmap_;
  costmap_ = NULL;
}

/**
 * @brief 初始化地图数据结构
 * 
 * 分配指定大小的内存来存储地图数据。如果地图已存在，先删除旧的地图数据。
 * 此函数是线程安全的。
 * 
 * @param size_x 新地图的X方向栅格数
 * @param size_y 新地图的Y方向栅格数
 */
void Costmap2D::initMaps(unsigned int size_x, unsigned int size_y)
{
  // 使用互斥锁保护内存分配操作
  boost::unique_lock<mutex_t> lock(*access_);
  delete[] costmap_;
  // 分配连续内存用于存储一维地图数据（行主序）
  costmap_ = new unsigned char[size_x * size_y];
}

/**
 * @brief 调整地图大小和参数
 * 
 * 重新设置地图的尺寸、分辨率和原点位置。会释放旧数据并分配新的内存。
 * 新的地图会被初始化为默认值（即不包含任何障碍信息）。
 * 
 * @param size_x 新的X方向栅格数
 * @param size_y 新的Y方向栅格数  
 * @param resolution 新的栅格分辨率（米/栅格）
 * @param origin_x 新的原点世界坐标X值
 * @param origin_y 新的原点世界坐标Y值
 */
void Costmap2D::resizeMap(unsigned int size_x, unsigned int size_y, double resolution,
                          double origin_x, double origin_y)
{
  // 更新地图的基本参数
  size_x_ = size_x;
  size_y_ = size_y;
  resolution_ = resolution;
  origin_x_ = origin_x;
  origin_y_ = origin_y;

  // 重新分配内存
  initMaps(size_x, size_y);

  // 用默认值重置地图（清除所有信息）
  resetMaps();
}

/**
 * @brief 重置整个地图为默认值
 * 
 * 将地图的所有栅格都设置为默认值。此操作通常在需要清空地图信息时使用。
 * 该函数是线程安全的。
 */
void Costmap2D::resetMaps()
{
  // 使用互斥锁保护内存修改操作
  boost::unique_lock<mutex_t> lock(*access_);
  // 快速内存填充：将整个地图数据设置为默认值
  memset(costmap_, default_value_, size_x_ * size_y_ * sizeof(unsigned char));
}

/**
 * @brief 重置地图的指定矩形区域
 * 
 * 将地图中由(x0, y0)到(xn, yn)定义的矩形区域重置为默认值。这是一个高效的
 * 部分地图重置操作，避免重置不必要的区域。
 * 
 * @param x0 矩形左下角的X坐标
 * @param y0 矩形左下角的Y坐标
 * @param xn 矩形右上角的X坐标（不含此点）
 * @param yn 矩形右上角的Y坐标（不含此点）
 */
void Costmap2D::resetMap(unsigned int x0, unsigned int y0, unsigned int xn, unsigned int yn)
{
  // 使用互斥锁保护操作
  boost::unique_lock<mutex_t> lock(*(access_));
  unsigned int len = xn - x0;  // 每行要重置的栅格数
  // 逐行重置目标区域（按行主序遍历）
  for (unsigned int y = y0 * size_x_ + x0; y < yn * size_x_ + x0; y += size_x_)
    memset(costmap_ + y, default_value_, len * sizeof(unsigned char));
}

/**
 * @brief 复制另一个地图的一个矩形窗口
 * 
 * 从另一个地图中提取一个指定的矩形窗口区域，将其作为当前地图的内容。
 * 这个操作在需要从全局地图中提取局部地图进行本地规划时很有用。
 * 
 * @param map 源地图对象
 * @param win_origin_x 窗口的左下角世界坐标X值
 * @param win_origin_y 窗口的左下角世界坐标Y值
 * @param win_size_x 窗口的宽度（米）
 * @param win_size_y 窗口的高度（米）
 * @return true 如果复制成功，false 如果窗口边界超出源地图或为自身
 */
bool Costmap2D::copyCostmapWindow(const Costmap2D& map, double win_origin_x, double win_origin_y, double win_size_x,
                                  double win_size_y)//这几个参数都是源地图的数据
{
  // 检查是否为自身复制（不允许）
  if (this == &map)
  {
    // ROS_ERROR("Cannot convert this costmap into a window of itself");
    return false;
  }

  // 释放旧的地图数据
  deleteMaps();

  // 计算窗口边界在源地图中的栅格坐标
  unsigned int lower_left_x, lower_left_y, upper_right_x, upper_right_y;
  // 将窗口的世界坐标转换为源地图的栅格坐标
  if (!map.worldToMap(win_origin_x, win_origin_y, lower_left_x, lower_left_y)
      || !map.worldToMap(win_origin_x + win_size_x, win_origin_y + win_size_y, upper_right_x, upper_right_y))
  {
    // ROS_ERROR("Cannot window a map that the window bounds don't fit inside of");
    return false;
  }

  // 设置新地图的参数（窗口大小和位置）
  size_x_ = upper_right_x - lower_left_x;
  size_y_ = upper_right_y - lower_left_y;
  resolution_ = map.resolution_;  // 保持与源地图相同的分辨率
  origin_x_ = win_origin_x;//新地图的原点设置为窗口的左下角世界坐标
  origin_y_ = win_origin_y;

  // 初始化新地图的内存结构
  initMaps(size_x_, size_y_);

  // 从源地图的窗口区域复制数据到新地图
  copyMapRegion(map.costmap_, lower_left_x, lower_left_y, map.size_x_, costmap_, 0, 0, size_x_, size_x_, size_y_);
  return true;
}

/**
 * @brief 赋值操作符
 * 
 * 将另一个地图的所有数据复制到当前地图。支持深拷贝操作，包括地图参数和数据。
 * 该操作会释放旧的地图数据并分配新的内存。
 * 
 * @param map 源地图对象
 * @return 当前地图对象的引用
 */
Costmap2D& Costmap2D::operator=(const Costmap2D& map)
{
  // 检查自赋值情况
  if (this == &map)
    return *this;

  // 释放当前地图的旧数据
  deleteMaps();

  // 复制地图的所有参数
  size_x_ = map.size_x_;
  size_y_ = map.size_y_;
  resolution_ = map.resolution_;
  origin_x_ = map.origin_x_;
  origin_y_ = map.origin_y_;

  // 分配新的内存空间
  initMaps(size_x_, size_y_);

  // 复制地图数据（深拷贝）
  memcpy(costmap_, map.costmap_, size_x_ * size_y_ * sizeof(unsigned char));

  return *this;
}

/**
 * @brief 拷贝构造函数
 * 
 * 创建一个新的地图对象作为源地图的深拷贝。新对象会复制源地图的所有数据和参数。
 * 
 * @param map 源地图对象
 */
Costmap2D::Costmap2D(const Costmap2D& map) :
    costmap_(NULL)
{
  access_ = new mutex_t();
  *this = map;  // 使用赋值操作符进行深拷贝，这里调用赋值运算符重用代码逻辑
}

/**
 * @brief 默认构造函数
 * 
 * 创建一个空的地图对象，所有参数初始化为0或NULL。通常需要在后续调用
 * resizeMap()或copyCostmapWindow()来初始化实际的地图数据。
 */
Costmap2D::Costmap2D() :
    size_x_(0), size_y_(0), resolution_(0.0), origin_x_(0.0), origin_y_(0.0), costmap_(NULL)
{
  access_ = new mutex_t();//递归互斥锁，表示一个线程可以多次获取锁，适用于地图数据可能被同一线程多次访问的情况，可以看看拷贝地图那块
}

/**
 * @brief 析构函数
 * 
 * 清理地图对象占用的资源，包括释放地图数据内存和互斥锁。
 */
Costmap2D::~Costmap2D()
{
  deleteMaps();
  delete access_;
}

/**
 * @brief 将世界距离转换为栅格距离
 * 
 * 根据地图的分辨率将世界坐标中的距离转换为栅格单位的距离。
 * 使用向上取整确保距离覆盖足够的栅格。
 * 
 * @param world_dist 世界坐标中的距离（米）
 * @return 对应的栅格距离（向上取整）
 */
unsigned int Costmap2D::cellDistance(double world_dist)
{
  double cells_dist = max(0.0, ceil(world_dist / resolution_));
  return (unsigned int)cells_dist;
}

/**
 * @brief 获取原始地图数据指针
 * 
 * 返回指向地图数据一维数组的指针。数据按行主序存储。
 * 
 * @return 指向地图数据的指针
 */
unsigned char* Costmap2D::getCharMap() const
{
  return costmap_;
}

/**
 * @brief 获取指定栅格位置的代价值
 * 
 * 根据栅格坐标获取该位置的代价值。
 * 
 * @param mx 栅格X坐标
 * @param my 栅格Y坐标
 * @return 该位置的代价值（0=自由，255=障碍物，1-254=不同程度的障碍接近度）
 */
unsigned char Costmap2D::getCost(unsigned int mx, unsigned int my) const
{
  return costmap_[getIndex(mx, my)];
}

/**
 * @brief 设置指定栅格位置的代价值
 * 
 * 将地图中指定位置的代价值更新为新值。
 * 
 * @param mx 栅格X坐标
 * @param my 栅格Y坐标
 * @param cost 新的代价值
 */
void Costmap2D::setCost(unsigned int mx, unsigned int my, unsigned char cost)
{
  costmap_[getIndex(mx, my)] = cost;
}

/**
 * @brief 地图坐标转世界坐标
 * 
 * 将栅格坐标（对应栅格中心）转换为世界坐标。转换使用栅格中心点(mx+0.5, my+0.5)
 * 来计算对应的世界坐标。
 * 
 * @param mx 栅格X坐标
 * @param my 栅格Y坐标
 * @param wx 输出参数，转换后的世界坐标X值
 * @param wy 输出参数，转换后的世界坐标Y值
 */
void Costmap2D::mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy) const
{
  // 使用栅格中心点进行转换
  wx = origin_x_ + (mx + 0.5) * resolution_;
  wy = origin_y_ + (my + 0.5) * resolution_;
}

/**
 * @brief 世界坐标转地图坐标（带边界检查）
 * 
 * 将世界坐标转换为栅格坐标，并检查结果是否在地图范围内。
 * 如果坐标超出地图边界返回false。
 * 
 * @param wx 世界坐标X值
 * @param wy 世界坐标Y值
 * @param mx 输出参数，转换后的栅格X坐标
 * @param my 输出参数，转换后的栅格Y坐标
 * @return true 如果坐标在地图范围内，false 如果超出范围
 */
bool Costmap2D::worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) const
{
  // 检查坐标是否在原点的负方向（快速检查）
  if (wx < origin_x_ || wy < origin_y_)
    return false;

  // 计算栅格坐标
  mx = (int)((wx - origin_x_) / resolution_);
  my = (int)((wy - origin_y_) / resolution_);

  // 检查栅格坐标是否在地图范围内
  if (mx < size_x_ && my < size_y_)
    return true;

  return false;
}

/**
 * @brief 世界坐标转地图坐标（不检查边界）
 * 
 * 将世界坐标直接转换为栅格坐标，不进行任何边界检查。结果可能为负数或
 * 超出地图范围。此函数用于需要最大性能的场景。
 * 
 * @param wx 世界坐标X值
 * @param wy 世界坐标Y值
 * @param mx 输出参数，转换后的栅格X坐标（可能超出范围）
 * @param my 输出参数，转换后的栅格Y坐标（可能超出范围）
 */
void Costmap2D::worldToMapNoBounds(double wx, double wy, int& mx, int& my) const
{
  // 直接计算栅格坐标，不进行边界检查
  mx = (int)((wx - origin_x_) / resolution_);
  my = (int)((wy - origin_y_) / resolution_);
}

/**
 * @brief 世界坐标转地图坐标（强制约束到地图范围内）
 * 
 * 将世界坐标转换为栅格坐标，并将结果强制限制在地图范围内。
 * 超出地图边界的坐标会被约束到边界处，保证返回的坐标始终有效。
 * 
 * @param wx 世界坐标X值
 * @param wy 世界坐标Y值  
 * @param mx 输出参数，转换后的栅格X坐标（在[0, size_x_-1]范围内）
 * @param my 输出参数，转换后的栅格Y坐标（在[0, size_y_-1]范围内）
 */
void Costmap2D::worldToMapEnforceBounds(double wx, double wy, int& mx, int& my) const
{
  // 为了处理可能超出double范围的坐标，先比较再计算（避免精度丢失）
  if (wx < origin_x_)
  {
    mx = 0;  // 约束到最左边
  }
  else if (wx >= resolution_ * size_x_ + origin_x_)
  {
    mx = size_x_ - 1;  // 约束到最右边
  }
  else
  {
    mx = (int)((wx - origin_x_) / resolution_);
  }

  // 对Y坐标进行相同的约束处理
  if (wy < origin_y_)
  {
    my = 0;  // 约束到最下边
  }
  else if (wy >= resolution_ * size_y_ + origin_y_)
  {
    my = size_y_ - 1;  // 约束到最上边
  }
  else
  {
    my = (int)((wy - origin_y_) / resolution_);
  }
}

/**
 * @brief 更新地图原点位置
 * 
 * 移动地图的原点到新位置，同时保留地图中与新原点重叠的数据。这是一个
 * 高效的滑动窗口操作，用于跟随机器人移动时动态更新局部地图。
 * 不在新窗口内的数据会被清除并用默认值填充。
 * 
 * @param new_origin_x 新原点的世界坐标X值
 * @param new_origin_y 新原点的世界坐标Y值
 */
void Costmap2D::updateOrigin(double new_origin_x, double new_origin_y)
{
  // 计算原点移动的栅格数
  int cell_ox, cell_oy;
  cell_ox = int((new_origin_x - origin_x_) / resolution_);
  cell_oy = int((new_origin_y - origin_y_) / resolution_);

  // 如果原点没有移动，直接返回
  if (cell_ox == 0 && cell_oy == 0)
    return;

  // 计算新原点对应的栅格对齐的世界坐标
  // 这样可以保证地图始终与栅格对齐，避免精度问题
  double new_grid_ox, new_grid_oy;
  new_grid_ox = origin_x_ + cell_ox * resolution_;
  new_grid_oy = origin_y_ + cell_oy * resolution_;

  // 将unsigned int转为int以便后续计算
  int size_x = size_x_;
  int size_y = size_y_;

  // 计算新旧地图窗口的重叠区域
  // 这个区域内的数据可以保留并复制到新位置
  int lower_left_x, lower_left_y, upper_right_x, upper_right_y;
  lower_left_x = min(max(cell_ox, 0), size_x);       // 重叠区域左下角X
  lower_left_y = min(max(cell_oy, 0), size_y);       // 重叠区域左下角Y
  upper_right_x = min(max(cell_ox + size_x, 0), size_x);  // 重叠区域右上角X
  upper_right_y = min(max(cell_oy + size_y, 0), size_y);  // 重叠区域右上角Y

  // 重叠区域的尺寸
  unsigned int cell_size_x = upper_right_x - lower_left_x;
  unsigned int cell_size_y = upper_right_y - lower_left_y;

  // 临时缓冲区，用于暂存重叠区域的数据
  unsigned char* local_map = new unsigned char[cell_size_x * cell_size_y];

  // 将重叠区域的数据从旧位置复制到临时缓冲区
  copyMapRegion(costmap_, lower_left_x, lower_left_y, size_x_, local_map, 0, 0, cell_size_x, cell_size_x, cell_size_y);

  // 重置整个地图为默认值（清空旧数据）
  resetMaps();

  // 更新地图原点到新位置
  origin_x_ = new_grid_ox;
  origin_y_ = new_grid_oy;

  // 计算重叠数据在新地图中的起始位置
  int start_x = lower_left_x - cell_ox;
  int start_y = lower_left_y - cell_oy;

  // 将保留的重叠数据复制回地图的新位置
  copyMapRegion(local_map, 0, 0, cell_size_x, costmap_, start_x, start_y, size_x_, cell_size_x, cell_size_y);

  // 释放临时缓冲区内存
  delete[] local_map;
}

/**
 * @brief 设置凸多边形区域内的代价值
 * 
 * 给定一个世界坐标中的凸多边形，将其内部的所有栅格代价值设置为指定值。
 * 这个函数常用于在代价地图上标记障碍物或禁区。
 * 
 * @param polygon 世界坐标中的凸多边形顶点向量
 * @param cost_value 要设置的代价值
 * @return true 如果多边形被成功填充，false 如果多边形超出地图边界
 */
bool Costmap2D::setConvexPolygonCost(const std::vector<geometry_msgs::Point>& polygon, unsigned char cost_value)
{
  // 将世界坐标中的多边形顶点转换为地图坐标
  std::vector<MapLocation> map_polygon;
  for (unsigned int i = 0; i < polygon.size(); ++i)
  {
    MapLocation loc;
    if (!worldToMap(polygon[i].x, polygon[i].y, loc.x, loc.y))
    {
      // 多边形某个顶点超出地图边界，无法填充
      return false;
    }
    map_polygon.push_back(loc);
  }

  // 获取多边形内部的所有栅格
  std::vector<MapLocation> polygon_cells;
  convexFillCells(map_polygon, polygon_cells);//map_polygon是边界顶点，polygon_cells是内部所有栅格

  // 将多边形内部的所有栅格代价值设置为指定值
  for (unsigned int i = 0; i < polygon_cells.size(); ++i)
  {
    unsigned int index = getIndex(polygon_cells[i].x, polygon_cells[i].y);
    costmap_[index] = cost_value;
  }
  return true;
}

/**
 * @brief 获取多边形轮廓上的栅格单元
 * 
 * 使用Bresenham射线追踪算法，获取多边形边界上经过的所有栅格。
 * 这个函数用于获取多边形的轮廓栅格集合。
 * 
 * @param polygon 地图坐标中的多边形顶点向量
 * @param polygon_cells 输出参数，存储多边形轮廓上的栅格位置
 */
void Costmap2D::polygonOutlineCells(const std::vector<MapLocation>& polygon, std::vector<MapLocation>& polygon_cells)
{
  // 创建一个栅格收集器对象，用于在射线追踪过程中收集经过的栅格
  PolygonOutlineCells cell_gatherer(*this, costmap_, polygon_cells);
  
  // 对多边形的每条边进行射线追踪
  for (unsigned int i = 0; i < polygon.size() - 1; ++i)
  {
    raytraceLine(cell_gatherer, polygon[i].x, polygon[i].y, polygon[i + 1].x, polygon[i + 1].y);
  }
  
  // 闭合多边形：从最后一个顶点回到第一个顶点
  if (!polygon.empty())
  {
    unsigned int last_index = polygon.size() - 1;
    raytraceLine(cell_gatherer, polygon[last_index].x, polygon[last_index].y, polygon[0].x, polygon[0].y);
  }
}

/**
 * @brief 获取填充凸多边形的所有栅格单元
 * 
 * 计算凸多边形内部的所有栅格。该函数首先获取多边形轮廓，然后使用
 * 扫描线算法填充多边形内部。实现步骤：
 * 1. 获取多边形轮廓的栅格
 * 2. 按X坐标排序轮廓栅格
 * 3. 对每列进行扫描，填充X相同的最小和最大Y之间的栅格
 * 
 * @param polygon 地图坐标中的凸多边形顶点向量（至少3个顶点）
 * @param polygon_cells 输出参数，存储多边形内部所有栅格位置（包括轮廓）
 */
void Costmap2D::convexFillCells(const std::vector<MapLocation>& polygon, std::vector<MapLocation>& polygon_cells)
{
  // 多边形需要至少3个顶点
  if (polygon.size() < 3)
    return;

  // 第一步：获取多边形轮廓上的所有栅格
  polygonOutlineCells(polygon, polygon_cells);

  // 第二步：按X坐标对轮廓栅格进行冒泡排序
  // 这是为后续的扫描线填充算法准备数据
  MapLocation swap;
  unsigned int i = 0;
  while (i < polygon_cells.size() - 1)
  {
    if (polygon_cells[i].x > polygon_cells[i + 1].x)
    {
      // 交换相邻元素
      swap = polygon_cells[i];
      polygon_cells[i] = polygon_cells[i + 1];
      polygon_cells[i + 1] = swap;

      // 向前继续比较以优化冒泡排序
      if (i > 0)
        --i;
    }
    else
      ++i;
  }

  // 第三步：使用扫描线算法填充多边形内部
  i = 0;
  MapLocation min_pt;  // 当前列的最小Y值点
  MapLocation max_pt;  // 当前列的最大Y值点
  unsigned int min_x = polygon_cells[0].x;  // 多边形的最左X坐标
  unsigned int max_x = polygon_cells[polygon_cells.size() - 1].x;  // 多边形的最右X坐标

  // 对每一列进行扫描填充
  for (unsigned int x = min_x; x <= max_x; ++x)
  {
    if (i >= polygon_cells.size() - 1)
      break;

    // 找到当前列的起始两个点（最小和最大Y）
    if (polygon_cells[i].y < polygon_cells[i + 1].y)
    {
      min_pt = polygon_cells[i];
      max_pt = polygon_cells[i + 1];
    }
    else
    {
      min_pt = polygon_cells[i + 1];
      max_pt = polygon_cells[i];
    }

    i += 2;
    // 查找当前列的所有轮廓点，更新最小和最大Y值
    while (i < polygon_cells.size() && polygon_cells[i].x == x)//还是在当前列内
    {
      if (polygon_cells[i].y < min_pt.y)
        min_pt = polygon_cells[i];
      else if (polygon_cells[i].y > max_pt.y)
        max_pt = polygon_cells[i];
      ++i;
    }

    // 填充当前列中从min_y到max_y之间的所有栅格
    MapLocation pt;
    for (unsigned int y = min_pt.y; y < max_pt.y; ++y)
    {
      pt.x = x;
      pt.y = y;
      polygon_cells.push_back(pt);
    }
  }
}

/**
 * @brief 获取地图X方向的栅格数量
 * @return 地图宽度（栅格数）
 */
unsigned int Costmap2D::getSizeInCellsX() const
{
  return size_x_;
}

/**
 * @brief 获取地图Y方向的栅格数量
 * @return 地图高度（栅格数）
 */
unsigned int Costmap2D::getSizeInCellsY() const
{
  return size_y_;
}

/**
 * @brief 获取地图X方向的实际大小（米）
 * @return 地图在X方向的大小，从原点到最后一个栅格中心的距离
 */
double Costmap2D::getSizeInMetersX() const
{
  return (size_x_ - 1 + 0.5) * resolution_;
}

/**
 * @brief 获取地图Y方向的实际大小（米）
 * @return 地图在Y方向的大小，从原点到最后一个栅格中心的距离
 */
double Costmap2D::getSizeInMetersY() const
{
  return (size_y_ - 1 + 0.5) * resolution_;
}

/**
 * @brief 获取地图原点的X世界坐标
 * @return 原点的X坐标（米）
 */
double Costmap2D::getOriginX() const
{
  return origin_x_;
}

/**
 * @brief 获取地图原点的Y世界坐标
 * @return 原点的Y坐标（米）
 */
double Costmap2D::getOriginY() const
{
  return origin_y_;
}

/**
 * @brief 获取地图的栅格分辨率
 * @return 分辨率（米/栅格）
 */
double Costmap2D::getResolution() const
{
  return resolution_;
}

/**
 * @brief 将地图保存为PGM格式文件
 * 
 * 将代价地图以PGM（Portable GrayMap）格式保存到文件。PGM是一种简单的
 * 灰度图像格式，可以用标准图像查看器打开。每个像素的灰度值对应栅格的代价值。
 * 
 * @param file_name 要保存的文件路径
 * @return true 如果保存成功，false 如果文件打开失败
 */
bool Costmap2D::saveMap(std::string file_name)
{
  // 尝试打开文件进行写入
  FILE *fp = fopen(file_name.c_str(), "w");

  if (!fp)
  {
    return false;  // 文件打开失败
  }

  // 写入PGM文件头
  // P2表示ASCII格式的PGM文件
  // 后面是宽度、高度和最大灰度值（255）
  fprintf(fp, "P2\n%u\n%u\n%u\n", size_x_, size_y_, 0xff);
  
  // 逐行逐列写入代价值
  for (unsigned int iy = 0; iy < size_y_; iy++)
  {
    for (unsigned int ix = 0; ix < size_x_; ix++)
    {
      unsigned char cost = getCost(ix, iy);
      fprintf(fp, "%d ", cost);
    }
    fprintf(fp, "\n");
  }
  
  fclose(fp);
  return true;
}

}  // namespace costmap_2d
