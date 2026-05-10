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
 * @file layered_costmap.cpp
 * @brief 分层代价地图的实现文件
 * 
 * 本文件实现了 LayeredCostmap 类，它是 ROS 导航栈中代价地图的核心组件。
 * 分层代价地图采用插件架构，允许多个图层（如静态层、障碍物层、膨胀层）
 * 按顺序叠加形成最终的代价地图。
 * 
 * 主要功能：
 * - 管理多个图层插件的生命周期
 * - 协调各图层的更新流程（updateBounds -> updateCosts）
 * - 支持滚动窗口模式（机器人移动时地图跟随）
 * - 线程安全的地图访问
 */

#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/footprint.h>
#include <cstdio>
#include <string>
#include <algorithm>
#include <vector>

using std::vector;

namespace costmap_2d
{

/**
 * @brief 构造函数 - 初始化分层代价地图
 * 
 * 创建一个空的分层代价地图，初始化所有内部状态。
 * 
 * @param global_frame 全局坐标系名称（通常是 "map" 或 "odom"）
 * @param rolling_window 是否使用滚动窗口模式
 *        - true: 局部代价地图，地图跟随机器人移动
 *        - false: 全局代价地图，地图固定不动
 * @param track_unknown 是否跟踪未知区域
 *        - true: 未知区域设置为 255（NO_INFORMATION）
 *        - false: 未知区域设置为 0（FREE_SPACE）
 */
LayeredCostmap::LayeredCostmap(std::string global_frame, bool rolling_window, bool track_unknown) :
    costmap_(),                    // 初始化底层代价地图
    global_frame_(global_frame),   // 存储全局坐标系名称
    rolling_window_(rolling_window), // 存储滚动窗口标志
    current_(false),               // 初始化为非当前状态
    minx_(0.0),                    // 初始化边界坐标
    miny_(0.0),
    maxx_(0.0),
    maxy_(0.0),
    bx0_(0),                       // 初始化栅格边界索引
    bxn_(0),
    by0_(0),
    byn_(0),
    initialized_(false),           // 初始化为未初始化状态
    size_locked_(false),           // 初始化为尺寸未锁定状态
    circumscribed_radius_(1.0),    // 外接圆半径默认值
    inscribed_radius_(0.1)         // 内切圆半径默认值
{
  // 根据是否跟踪未知区域设置默认代价值
  if (track_unknown)
    costmap_.setDefaultValue(255);  // NO_INFORMATION - 未知区域
  else
    costmap_.setDefaultValue(0);    // FREE_SPACE - 自由区域
}

/**
 * @brief 析构函数 - 清理分层代价地图资源
 * 
 * 释放所有图层插件。由于使用 boost::shared_ptr 智能指针管理图层，
 * 当插件从列表中移除时会自动释放内存。
 */
LayeredCostmap::~LayeredCostmap()
{
  // 逐个移除所有图层插件，智能指针会自动释放内存
  while (plugins_.size() > 0)
  {
    plugins_.pop_back();
  }
}

/**
 * @brief 调整地图尺寸
 * 
 * 调整底层代价地图和所有图层的大小。这是一个线程安全的操作，
 * 会获取互斥锁以防止并发修改。
 * 
 * @param size_x X方向的栅格数量
 * @param size_y Y方向的栅格数量
 * @param resolution 地图分辨率（米/栅格）
 * @param origin_x 地图原点X坐标（米）
 * @param origin_y 地图原点Y坐标（米）
 * @param size_locked 是否锁定尺寸
 *        - true: 防止外部修改地图尺寸
 *        - false: 允许修改地图尺寸
 */
void LayeredCostmap::resizeMap(unsigned int size_x, unsigned int size_y, double resolution, double origin_x,
                               double origin_y, bool size_locked)
{
  // 获取互斥锁，确保线程安全的地图修改
  // 使用 RAII 模式，函数结束时自动释放锁
  boost::unique_lock<Costmap2D::mutex_t> lock(*(costmap_.getMutex()));
  
  // 记录尺寸锁定状态
  size_locked_ = size_locked;
  
  // 调整底层代价地图的尺寸
  costmap_.resizeMap(size_x, size_y, resolution, origin_x, origin_y);
  
  // 遍历所有图层插件，调整每个图层的尺寸以匹配底层地图
  for (vector<boost::shared_ptr<Layer> >::iterator plugin = plugins_.begin(); plugin != plugins_.end();
      ++plugin)
  {
    (*plugin)->matchSize();  // 使图层尺寸与底层地图匹配
  }
}

/**
 * @brief 更新地图 - 分层代价地图的核心方法
 * 
 * 这是分层代价地图最重要的方法，执行完整的地图更新流程：
 * 1. 如果是滚动窗口模式，更新地图原点跟随机器人
 * 2. 调用每个图层的 updateBounds() 确定需要更新的区域
 * 3. 重置该区域的代价值
 * 4. 调用每个图层的 updateCosts() 更新代价值
 * 
 * 整个过程在互斥锁保护下进行，确保线程安全。
 * 
 * @param robot_x 机器人在世界坐标系中的X位置
 * @param robot_y 机器人在世界坐标系中的Y位置
 * @param robot_yaw 机器人的偏航角（弧度）
 */
void LayeredCostmap::updateMap(double robot_x, double robot_y, double robot_yaw)
{
  // 获取互斥锁，保护整个更新过程
  // 某些图层（如 VoxelLayer）的 updateBounds() 不是线程安全的
  // 锁会在函数结束时自动释放（RAII）
  boost::unique_lock<Costmap2D::mutex_t> lock(*(costmap_.getMutex()));

  // 滚动窗口模式：根据机器人位置更新地图原点
  // 使地图中心始终跟随机器人
  if (rolling_window_)
  {
    // 计算新的原点位置，使机器人位于地图中心
    double new_origin_x = robot_x - costmap_.getSizeInMetersX() / 2;
    double new_origin_y = robot_y - costmap_.getSizeInMetersY() / 2;
    costmap_.updateOrigin(new_origin_x, new_origin_y);
  }

  // 如果没有图层插件，直接返回
  if (plugins_.size() == 0)
    return;

  // 初始化边界为极值，便于后续计算实际的更新区域
  // 使用极大值和极小值确保第一次更新时边界会被正确设置
  minx_ = miny_ = 1e30;   // 初始化为极大值
  maxx_ = maxy_ = -1e30;  // 初始化为极小值

  // 第一阶段：遍历所有图层，收集更新边界
  // 每个图层会根据其数据（如传感器观测）确定需要更新的区域
  for (vector<boost::shared_ptr<Layer> >::iterator plugin = plugins_.begin(); plugin != plugins_.end();
       ++plugin)
  {
    // 保存更新前的边界值，用于检测非法的边界变化
    double prev_minx = minx_;
    double prev_miny = miny_;
    double prev_maxx = maxx_;
    double prev_maxy = maxy_;
    
    // 调用图层的 updateBounds 方法
    // 图层会扩展 minx_, miny_, maxx_, maxy_ 以包含其需要更新的区域
    (*plugin)->updateBounds(robot_x, robot_y, robot_yaw, &minx_, &miny_, &maxx_, &maxy_);
    
    // 检测非法的边界变化（边界缩小通常表示逻辑错误）
    // 正常情况下，每次 updateBounds 应该扩展或保持边界，而不是缩小
    if (minx_ > prev_minx || miny_ > prev_miny || maxx_ < prev_maxx || maxy_ < prev_maxy)
    {
      ROS_WARN_THROTTLE(1.0, "Illegal bounds change, was [tl: (%f, %f), br: (%f, %f)], but "
                        "is now [tl: (%f, %f), br: (%f, %f)]. The offending layer is %s",
                        prev_minx, prev_miny, prev_maxx , prev_maxy,
                        minx_, miny_, maxx_ , maxy_,
                        (*plugin)->getName().c_str());
    }
  }

  // 第二阶段：将世界坐标边界转换为栅格坐标
  // 使用 worldToMapEnforceBounds 确保坐标在地图范围内
  int x0, xn, y0, yn;
  costmap_.worldToMapEnforceBounds(minx_, miny_, x0, y0);  // 左下角
  costmap_.worldToMapEnforceBounds(maxx_, maxy_, xn, yn);  // 右上角

  // 确保栅格索引在有效范围内
  // x0, y0 不能小于 0
  // xn, yn 不能超过地图尺寸，且 +1 以确保覆盖边界
  x0 = std::max(0, x0);
  xn = std::min(int(costmap_.getSizeInCellsX()), xn + 1);
  y0 = std::max(0, y0);
  yn = std::min(int(costmap_.getSizeInCellsY()), yn + 1);

  ROS_DEBUG("Updating area x: [%d, %d] y: [%d, %d]", x0, xn, y0, yn);

  // 如果更新区域无效（结束索引小于起始索引），直接返回
  if (xn < x0 || yn < y0)
    return;

  // 第三阶段：重置更新区域的代价值
  // 将指定区域的所有栅格重置为默认值
  costmap_.resetMap(x0, y0, xn, yn);
  
  // 第四阶段：遍历所有图层，更新代价值
  // 每个图层按顺序将其代价信息写入底层地图
  // 典型的图层顺序：静态层 -> 障碍物层 -> 膨胀层
  for (vector<boost::shared_ptr<Layer> >::iterator plugin = plugins_.begin(); plugin != plugins_.end();
       ++plugin)
  {
    (*plugin)->updateCosts(costmap_, x0, y0, xn, yn);
  }

  // 保存本次更新的边界，供外部查询使用
  bx0_ = x0;
  bxn_ = xn;
  by0_ = y0;
  byn_ = yn;

  // 标记地图已初始化
  initialized_ = true;
}

/**
 * @brief 检查地图数据是否为最新
 * 
 * 检查所有图层的数据是否都是最新的。只有当所有图层都报告为当前状态时，
 * 整个分层代价地图才被认为是当前的。
 * 
 * @return true 如果所有图层都是最新的
 * @return false 如果有任何图层不是最新的
 */
bool LayeredCostmap::isCurrent()
{
  current_ = true;  // 假设初始为当前状态
  
  // 遍历所有图层，检查每个图层的当前状态
  // 使用逻辑与操作，只有所有图层都是当前的，结果才为 true
  for (vector<boost::shared_ptr<Layer> >::iterator plugin = plugins_.begin(); plugin != plugins_.end();
      ++plugin)
  {
    current_ = current_ && (*plugin)->isCurrent();
  }
  
  return current_;
}

/**
 * @brief 设置机器人足迹
 * 
 * 配置机器人的足迹形状，并计算相关的几何参数（内切圆半径、外接圆半径）。
 * 足迹用于膨胀层计算机器人与障碍物的安全距离。
 * 
 * @param footprint_spec 足迹顶点列表，定义机器人的轮廓形状
 *        顶点按顺序连接形成闭合多边形
 */
void LayeredCostmap::setFootprint(const std::vector<geometry_msgs::Point>& footprint_spec)
{
  // 存储足迹规格
  footprint_ = footprint_spec;
  
  // 计算足迹的几何参数
  // inscribed_radius_: 内切圆半径，机器人能够通过的最小通道宽度的一半
  // circumscribed_radius_: 外接圆半径，机器人旋转时扫过的最大范围
  costmap_2d::calculateMinAndMaxDistances(footprint_spec, inscribed_radius_, circumscribed_radius_);

  // 通知所有图层足迹已更改
  // 图层可以根据新的足迹调整其行为（如重新计算膨胀区域）
  for (vector<boost::shared_ptr<Layer> >::iterator plugin = plugins_.begin(); plugin != plugins_.end();
      ++plugin)
  {
    (*plugin)->onFootprintChanged();
  }
}

}  // namespace costmap_2d
