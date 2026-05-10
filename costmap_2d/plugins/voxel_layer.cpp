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
 * @file voxel_layer.cpp
 * @brief 三维体素障碍物图层的实现
 * 
 * 本文件实现了 VoxelLayer 类，它是 ObstacleLayer 的 3D 扩展版本。
 * 使用三维体素网格存储障碍物信息，支持：
 * - 3D 点云数据处理
 * - 基于体素计数的障碍物判定
 * - 3D 光线追踪清除自由空间
 * - 滚动窗口模式下的地图移动
 */

#include <costmap_2d/voxel_layer.h>
#include <pluginlib/class_list_macros.h>
#include <sensor_msgs/point_cloud2_iterator.h>

// 每个体素列使用的位数（最多支持 16 层 Z）
#define VOXEL_BITS 16

// 注册为插件，允许通过 pluginlib 动态加载
PLUGINLIB_EXPORT_CLASS(costmap_2d::VoxelLayer, costmap_2d::Layer)

using costmap_2d::NO_INFORMATION;
using costmap_2d::LETHAL_OBSTACLE;
using costmap_2d::FREE_SPACE;

using costmap_2d::ObservationBuffer;
using costmap_2d::Observation;

namespace costmap_2d
{

/**
 * @brief 初始化图层
 * 
 * 调用父类 ObstacleLayer 的初始化方法，然后设置体素相关的参数和发布者。
 */
void VoxelLayer::onInitialize()
{
  // 调用父类初始化
  ObstacleLayer::onInitialize();
  
  // 创建私有节点句柄
  ros::NodeHandle private_nh("~/" + name_);

  // 读取是否发布体素网格数据的参数
  private_nh.param("publish_voxel_map", publish_voxel_, false);
  if (publish_voxel_)
    voxel_pub_ = private_nh.advertise<costmap_2d::VoxelGrid>("voxel_grid", 1);

  // 创建清除端点发布者（用于调试可视化）
  clearing_endpoints_pub_ = private_nh.advertise<sensor_msgs::PointCloud>("clearing_endpoints", 1);
}

/**
 * @brief 设置动态参数重配置
 * 
 * 创建动态参数服务器，用于运行时调整体素图层参数。
 * 
 * @param nh ROS 节点句柄
 */
void VoxelLayer::setupDynamicReconfigure(ros::NodeHandle& nh)
{
  voxel_dsrv_ = new dynamic_reconfigure::Server<costmap_2d::VoxelPluginConfig>(nh);
  dynamic_reconfigure::Server<costmap_2d::VoxelPluginConfig>::CallbackType cb = boost::bind(
      &VoxelLayer::reconfigureCB, this, _1, _2);
  voxel_dsrv_->setCallback(cb);
}

/**
 * @brief 析构函数 - 清理动态参数服务器
 */
VoxelLayer::~VoxelLayer()
{
  if (voxel_dsrv_)
    delete voxel_dsrv_;
}

/**
 * @brief 动态参数重配置回调
 * 
 * 处理运行时参数变更，包括：
 * - 图层启用状态
 * - Z 方向体素数量和分辨率
 * - 障碍物判定阈值
 * 
 * @param config 新的配置
 * @param level 配置变更级别（未使用）
 */
void VoxelLayer::reconfigureCB(costmap_2d::VoxelPluginConfig &config, uint32_t level)
{
  enabled_ = config.enabled;
  footprint_clearing_enabled_ = config.footprint_clearing_enabled;
  max_obstacle_height_ = config.max_obstacle_height;
  size_z_ = config.z_voxels;           // Z 方向体素数量
  origin_z_ = config.origin_z;         // Z 方向原点
  z_resolution_ = config.z_resolution; // Z 方向分辨率
  // 计算未知状态阈值（考虑位数限制）
  unknown_threshold_ = config.unknown_threshold + (VOXEL_BITS - size_z_);
  mark_threshold_ = config.mark_threshold;  // 标记为障碍物的阈值
  combination_method_ = config.combination_method;
  matchSize();  // 应用新的尺寸
}

/**
 * @brief 匹配主地图尺寸
 * 
 * 调用父类的 matchSize() 调整 2D 地图尺寸，
 * 然后调整体素网格的尺寸。
 */
void VoxelLayer::matchSize()
{
  // 调用父类方法调整 2D 地图尺寸
  ObstacleLayer::matchSize();
  
  // 调整体素网格尺寸
  voxel_grid_.resize(size_x_, size_y_, size_z_);
  
  // 断言确保尺寸匹配
  ROS_ASSERT(voxel_grid_.sizeX() == size_x_ && voxel_grid_.sizeY() == size_y_);
}

/**
 * @brief 重置图层
 * 
 * 清除所有数据并重新激活图层。
 */
void VoxelLayer::reset()
{
  deactivate();      // 停用图层
  resetMaps();       // 重置地图数据
  voxel_grid_.reset(); // 重置体素网格
  activate();        // 重新激活图层
}

/**
 * @brief 重置地图数据
 * 
 * 重置 2D 代价地图和体素网格的所有数据。
 */
void VoxelLayer::resetMaps()
{
  Costmap2D::resetMaps();  // 重置 2D 代价地图
  voxel_grid_.reset();     // 重置体素网格
}

/**
 * @brief 更新边界
 * 
 * 这是 VoxelLayer 的核心方法，处理传感器数据并更新障碍物信息：
 * 1. 获取标记观测（障碍物点云）
 * 2. 获取清除观测（自由空间光线追踪）
 * 3. 执行光线追踪清除自由空间
 * 4. 标记新的障碍物体素
 * 5. 发布体素网格数据（如果启用）
 * 
 * @param robot_x 机器人X位置
 * @param robot_y 机器人Y位置
 * @param robot_yaw 机器人偏航角
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void VoxelLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x,
                                        double* min_y, double* max_x, double* max_y)
{
  // 滚动窗口模式：更新地图原点跟随机器人
  if (rolling_window_)
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  
  // 如果图层被禁用，直接返回
  if (!enabled_)
    return;
  
  // 合并额外边界
  useExtraBounds(min_x, min_y, max_x, max_y);

  bool current = true;
  std::vector<Observation> observations, clearing_observations;

  // 获取标记观测（障碍物点云）
  current = getMarkingObservations(observations) && current;

  // 获取清除观测（用于光线追踪）
  current = getClearingObservations(clearing_observations) && current;

  // 更新全局当前状态
  current_ = current;

  // 执行光线追踪清除自由空间
  for (unsigned int i = 0; i < clearing_observations.size(); ++i)
  {
    raytraceFreespace(clearing_observations[i], min_x, min_y, max_x, max_y);
  }

  // 处理障碍物标记观测
  for (std::vector<Observation>::const_iterator it = observations.begin(); it != observations.end(); ++it)
  {
    const Observation& obs = *it;

    const sensor_msgs::PointCloud2& cloud = *(obs.cloud_);

    // 计算障碍物范围的平方（避免开方运算）
    double sq_obstacle_range = obs.obstacle_range_ * obs.obstacle_range_;

    // 创建点云迭代器
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

    for (unsigned int i = 0; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      // 过滤过高的障碍物点
      if (*iter_z > max_obstacle_height_)
        continue;

      // 计算点到传感器原点的平方距离
      double sq_dist = (*iter_x - obs.origin_.x) * (*iter_x - obs.origin_.x)
                       + (*iter_y - obs.origin_.y) * (*iter_y - obs.origin_.y)
                       + (*iter_z - obs.origin_.z) * (*iter_z - obs.origin_.z);

      // 过滤超出障碍物范围的点
      if (sq_dist >= sq_obstacle_range)
        continue;

      // 将世界坐标转换为体素坐标
      unsigned int mx, my, mz;
      if (*iter_z < origin_z_)
      {
        // 点在 Z 原点以下，使用 Z 原点
        if (!worldToMap3D(*iter_x, *iter_y, origin_z_, mx, my, mz))
          continue;
      }
      else if (!worldToMap3D(*iter_x, *iter_y, *iter_z, mx, my, mz))
      {
        continue;
      }

      // 在体素网格中标记该体素
      // 如果该体素列的标记数达到 mark_threshold_，则标记为障碍物
      if (voxel_grid_.markVoxelInMap(mx, my, mz, mark_threshold_))
      {
        unsigned int index = getIndex(mx, my);

        costmap_[index] = LETHAL_OBSTACLE;  // 标记为致命障碍物
        
        // 更新边界框
        touch(double(*iter_x), double(*iter_y), min_x, min_y, max_x, max_y);
      }
    }
  }

  // 如果启用了体素网格发布，发布体素数据
  if (publish_voxel_)
  {
    costmap_2d::VoxelGrid grid_msg;
    unsigned int size = voxel_grid_.sizeX() * voxel_grid_.sizeY();
    grid_msg.size_x = voxel_grid_.sizeX();
    grid_msg.size_y = voxel_grid_.sizeY();
    grid_msg.size_z = voxel_grid_.sizeZ();
    grid_msg.data.resize(size);
    
    // 复制体素数据到消息
    memcpy(&grid_msg.data[0], voxel_grid_.getData(), size * sizeof(unsigned int));

    grid_msg.origin.x = origin_x_;
    grid_msg.origin.y = origin_y_;
    grid_msg.origin.z = origin_z_;

    grid_msg.resolutions.x = resolution_;
    grid_msg.resolutions.y = resolution_;
    grid_msg.resolutions.z = z_resolution_;
    grid_msg.header.frame_id = global_frame_;
    grid_msg.header.stamp = ros::Time::now();
    voxel_pub_.publish(grid_msg);
  }

  // 更新机器人足迹边界
  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

/**
 * @brief 清除非致命障碍物
 * 
 * 清除指定区域内的非致命障碍物，为膨胀层做准备。
 * 同时清除体素网格中对应的列。
 * 
 * @param wx 世界坐标X
 * @param wy 世界坐标Y
 * @param w_size_x 窗口宽度（米）
 * @param w_size_y 窗口高度（米）
 * @param clear_no_info 是否清除未知区域
 */
void VoxelLayer::clearNonLethal(double wx, double wy, double w_size_x, double w_size_y, bool clear_no_info)
{
  // 获取中心点的栅格坐标
  unsigned int mx, my;
  if (!worldToMap(wx, wy, mx, my))
    return;

  // 计算窗口边界
  double start_x = wx - w_size_x / 2;
  double start_y = wy - w_size_y / 2;
  double end_x = start_x + w_size_x;
  double end_y = start_y + w_size_y;

  // 限制窗口在地图范围内
  start_x = std::max(origin_x_, start_x);
  start_y = std::max(origin_y_, start_y);

  end_x = std::min(origin_x_ + getSizeInMetersX(), end_x);
  end_y = std::min(origin_y_ + getSizeInMetersY(), end_y);

  // 获取窗口边界的栅格坐标
  unsigned int map_sx, map_sy, map_ex, map_ey;

  if (!worldToMap(start_x, start_y, map_sx, map_sy) || !worldToMap(end_x, end_y, map_ex, map_ey))
    return;

  // 遍历窗口内的所有栅格
  unsigned int index = getIndex(map_sx, map_sy);
  unsigned char* current = &costmap_[index];
  for (unsigned int j = map_sy; j <= map_ey; ++j)
  {
    for (unsigned int i = map_sx; i <= map_ex; ++i)
    {
      // 如果不是致命障碍物，清除它
      if (*current != LETHAL_OBSTACLE)
      {
        if (clear_no_info || *current != NO_INFORMATION)
        {
          *current = FREE_SPACE;
          voxel_grid_.clearVoxelColumn(index);  // 清除体素列
        }
      }
      current++;
      index++;
    }
    // 移动到下一行
    current += size_x_ - (map_ex - map_sx) - 1;
    index += size_x_ - (map_ex - map_sx) - 1;
  }
}

/**
 * @brief 光线追踪清除自由空间
 * 
 * 这是 VoxelLayer 最重要的方法之一，实现了 3D 光线追踪算法：
 * 从传感器原点发射光线到每个观测点，清除路径上的体素。
 * 
 * 算法流程：
 * 1. 获取传感器原点位置
 * 2. 对点云中的每个点：
 *    a. 计算从原点到该点的光线
 *    b. 处理超出地图边界的情况
 *    c. 调用体素网格的 clearVoxelLineInMap 清除路径
 * 
 * @param clearing_observation 清除观测数据（包含传感器原点和点云）
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void VoxelLayer::raytraceFreespace(const Observation& clearing_observation, double* min_x, double* min_y,
                                           double* max_x, double* max_y)
{
  // 检查点云是否为空
  size_t clearing_observation_cloud_size = clearing_observation.cloud_->height * clearing_observation.cloud_->width;
  if (clearing_observation_cloud_size == 0)
    return;

  double sensor_x, sensor_y, sensor_z;
  // 传感器原点坐标
  double ox = clearing_observation.origin_.x;
  double oy = clearing_observation.origin_.y;
  double oz = clearing_observation.origin_.z;

  // 检查传感器原点是否在地图范围内
  if (!worldToMap3DFloat(ox, oy, oz, sensor_x, sensor_y, sensor_z))
  {
    ROS_WARN_THROTTLE(
        1.0,
        "The origin for the sensor at (%.2f, %.2f, %.2f) is out of map bounds. So, the costmap cannot raytrace for it.",
        ox, oy, oz);
    return;
  }

  // 检查是否需要发布清除端点（用于调试可视化）
  bool publish_clearing_points = (clearing_endpoints_pub_.getNumSubscribers() > 0);
  if (publish_clearing_points)
  {
    clearing_endpoints_.points.clear();
    clearing_endpoints_.points.reserve(clearing_observation_cloud_size);
  }

  // 预计算地图边界
  double map_end_x = origin_x_ + getSizeInMetersX();
  double map_end_y = origin_y_ + getSizeInMetersY();

  // 创建点云迭代器
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*(clearing_observation.cloud_), "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*(clearing_observation.cloud_), "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*(clearing_observation.cloud_), "z");

  // 遍历点云中的每个点
  for (;iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    double wpx = *iter_x;  // 观测点 X
    double wpy = *iter_y;  // 观测点 Y
    double wpz = *iter_z;  // 观测点 Z

    // 计算从传感器到观测点的距离
    double distance = dist(ox, oy, oz, wpx, wpy, wpz);
    double scaling_fact = 1.0;
    
    // 缩放因子：避免光线追踪到观测点本身
    scaling_fact = std::max(std::min(scaling_fact, (distance - 2 * resolution_) / distance), 0.0);
    wpx = scaling_fact * (wpx - ox) + ox;
    wpy = scaling_fact * (wpy - oy) + oy;
    wpz = scaling_fact * (wpz - oz) + oz;

    // 计算光线方向向量
    double a = wpx - ox;
    double b = wpy - oy;
    double c = wpz - oz;
    double t = 1.0;

    // 处理超出最大障碍物高度的情况
    if (wpz > max_obstacle_height_)
    {
      t = std::max(0.0, std::min(t, (max_obstacle_height_ - 0.01 - oz) / c));
    }
    // 处理低于 Z 原点的情况
    else if (wpz < origin_z_)
    {
      t = std::min(t, (origin_z_ - oz) / c);
    }

    // 处理超出 X 边界的情况
    if (wpx < origin_x_)
    {
      t = std::min(t, (origin_x_ - ox) / a);
    }
    if (wpy < origin_y_)
    {
      t = std::min(t, (origin_y_ - oy) / b);
    }

    // 处理超出地图上边界的情况
    if (wpx > map_end_x)
    {
      t = std::min(t, (map_end_x - ox) / a);
    }
    if (wpy > map_end_y)
    {
      t = std::min(t, (map_end_y - oy) / b);
    }

    // 计算实际光线追踪的终点
    wpx = ox + a * t;
    wpy = oy + b * t;
    wpz = oz + c * t;

    double point_x, point_y, point_z;
    if (worldToMap3DFloat(wpx, wpy, wpz, point_x, point_y, point_z))
    {
      // 计算光线追踪范围（栅格单位）
      unsigned int cell_raytrace_range = cellDistance(clearing_observation.raytrace_range_);

      // 执行 3D 光线追踪，清除路径上的体素
      // 这是核心操作：从传感器原点到观测点，清除所有路径上的体素
      voxel_grid_.clearVoxelLineInMap(sensor_x, sensor_y, sensor_z, point_x, point_y, point_z, costmap_,
                                      unknown_threshold_, mark_threshold_, FREE_SPACE, NO_INFORMATION,
                                      cell_raytrace_range);

      // 更新边界框
      updateRaytraceBounds(ox, oy, wpx, wpy, clearing_observation.raytrace_range_, min_x, min_y, max_x, max_y);

      // 如果需要，记录清除端点
      if (publish_clearing_points)
      {
        geometry_msgs::Point32 point;
        point.x = wpx;
        point.y = wpy;
        point.z = wpz;
        clearing_endpoints_.points.push_back(point);
      }
    }
  }

  // 发布清除端点点云（用于调试可视化）
  if (publish_clearing_points)
  {
    clearing_endpoints_.header.frame_id = global_frame_;
    clearing_endpoints_.header.stamp = clearing_observation.cloud_->header.stamp;
    clearing_endpoints_.header.seq = clearing_observation.cloud_->header.seq;

    clearing_endpoints_pub_.publish(clearing_endpoints_);
  }
}

/**
 * @brief 更新地图原点
 * 
 * 在滚动窗口模式下，移动地图原点并保留重叠区域的数据。
 * 这比重新创建地图更高效，同时保留了历史障碍物信息。
 * 
 * 算法流程：
 * 1. 计算新旧原点的偏移量
 * 2. 计算重叠区域
 * 3. 将重叠区域的数据复制到临时缓冲区
 * 4. 重置地图
 * 5. 将数据复制回新位置
 * 
 * @param new_origin_x 新原点X坐标
 * @param new_origin_y 新原点Y坐标
 */
void VoxelLayer::updateOrigin(double new_origin_x, double new_origin_y)
{
  // 计算新旧原点的栅格偏移量
  int cell_ox, cell_oy;
  cell_ox = int((new_origin_x - origin_x_) / resolution_);
  cell_oy = int((new_origin_y - origin_y_) / resolution_);

  // 计算对齐到栅格的新原点世界坐标
  double new_grid_ox, new_grid_oy;
  new_grid_ox = origin_x_ + cell_ox * resolution_;
  new_grid_oy = origin_y_ + cell_oy * resolution_;

  // 地图尺寸（转为有符号整数便于计算）
  int size_x = size_x_;
  int size_y = size_y_;

  // 计算新旧地图的重叠区域
  int lower_left_x, lower_left_y, upper_right_x, upper_right_y;
  lower_left_x = std::min(std::max(cell_ox, 0), size_x);
  lower_left_y = std::min(std::max(cell_oy, 0), size_y);
  upper_right_x = std::min(std::max(cell_ox + size_x, 0), size_x);
  upper_right_y = std::min(std::max(cell_oy + size_y, 0), size_y);

  // 计算重叠区域的尺寸
  unsigned int cell_size_x = upper_right_x - lower_left_x;
  unsigned int cell_size_y = upper_right_y - lower_left_y;

  // 创建临时缓冲区存储重叠区域数据
  unsigned char* local_map = new unsigned char[cell_size_x * cell_size_y];
  unsigned int* local_voxel_map = new unsigned int[cell_size_x * cell_size_y];
  unsigned int* voxel_map = voxel_grid_.getData();

  // 复制重叠区域的代价地图数据
  copyMapRegion(costmap_, lower_left_x, lower_left_y, size_x_, local_map, 0, 0, cell_size_x, cell_size_x, cell_size_y);
  
  // 复制重叠区域的体素网格数据
  copyMapRegion(voxel_map, lower_left_x, lower_left_y, size_x_, local_voxel_map, 0, 0, cell_size_x, cell_size_x,
                cell_size_y);

  // 重置所有地图数据
  resetMaps();

  // 更新原点坐标
  origin_x_ = new_grid_ox;
  origin_y_ = new_grid_oy;

  // 计算数据复制回新地图的起始位置
  int start_x = lower_left_x - cell_ox;
  int start_y = lower_left_y - cell_oy;

  // 将重叠数据复制回新位置
  copyMapRegion(local_map, 0, 0, cell_size_x, costmap_, start_x, start_y, size_x_, cell_size_x, cell_size_y);
  copyMapRegion(local_voxel_map, 0, 0, cell_size_x, voxel_map, start_x, start_y, size_x_, cell_size_x, cell_size_y);

  // 清理临时缓冲区
  delete[] local_map;
  delete[] local_voxel_map;
}

}  // namespace costmap_2d
