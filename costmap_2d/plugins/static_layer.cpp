/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  Copyright (c) 2015, Fetch Robotics, Inc.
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
 * @file static_layer.cpp
 * @brief 静态地图图层的实现
 * 
 * 本文件实现了 StaticLayer 类，负责将静态地图数据集成到分层代价地图中。
 * 主要功能包括：
 * - 订阅并处理 map_server 发布的 OccupancyGrid 地图
 * - 将占用栅格值转换为代价地图代价值
 * - 支持地图增量更新
 * - 支持滚动窗口模式下的坐标变换
 */

#include <costmap_2d/static_layer.h>
#include <costmap_2d/costmap_math.h>
#include <pluginlib/class_list_macros.h>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// 注册为插件，允许通过 pluginlib 动态加载
PLUGINLIB_EXPORT_CLASS(costmap_2d::StaticLayer, costmap_2d::Layer)

using costmap_2d::NO_INFORMATION;
using costmap_2d::LETHAL_OBSTACLE;
using costmap_2d::FREE_SPACE;

namespace costmap_2d
{

/**
 * @brief 默认构造函数
 */
StaticLayer::StaticLayer() : dsrv_(NULL) {}

/**
 * @brief 析构函数 - 清理动态参数服务器
 */
StaticLayer::~StaticLayer()
{
  if (dsrv_)
    delete dsrv_;
}

/**
 * @brief 初始化图层
 * 
 * 这是图层的主要初始化方法，在 Layer::initialize() 之后被调用。
 * 完成以下工作：
 * 1. 读取 ROS 参数
 * 2. 订阅地图话题
 * 3. 阻塞等待地图到达
 * 4. 设置动态参数重配置
 */
void StaticLayer::onInitialize()
{
  // 创建私有节点句柄，命名空间为 "~/<layer_name>"
  ros::NodeHandle nh("~/" + name_), g_nh;
  current_ = true;  // 标记图层数据为当前有效

  // 获取全局坐标系名称
  global_frame_ = layered_costmap_->getGlobalFrameID();

  // 读取参数配置
  std::string map_topic;
  nh.param("map_topic", map_topic, std::string("map"));           // 地图话题名称
  nh.param("first_map_only", first_map_only_, false);             // 是否只使用第一张地图
  nh.param("subscribe_to_updates", subscribe_to_updates_, false); // 是否订阅增量更新

  nh.param("track_unknown_space", track_unknown_space_, true);    // 是否跟踪未知区域
  nh.param("use_maximum", use_maximum_, false);                   // 是否使用最大值策略

  // 读取代价转换参数
  int temp_lethal_threshold, temp_unknown_cost_value;
  nh.param("lethal_cost_threshold", temp_lethal_threshold, int(100));  // 致命障碍物阈值
  nh.param("unknown_cost_value", temp_unknown_cost_value, int(-1));    // 未知区域值
  nh.param("trinary_costmap", trinary_costmap_, true);                 // 是否使用三值地图

  // 限制阈值在有效范围内 [0, 100]
  lethal_threshold_ = std::max(std::min(temp_lethal_threshold, 100), 0);
  unknown_cost_value_ = temp_unknown_cost_value;

  // 仅当话题改变时重新订阅
  if (map_sub_.getTopic() != ros::names::resolve(map_topic))
  {
    // 订阅 map_server 的地图话题（latched 话题）
    ROS_INFO("Requesting the map...");
    map_sub_ = g_nh.subscribe(map_topic, 1, &StaticLayer::incomingMap, this);
    map_received_ = false;
    has_updated_data_ = false;

    // 阻塞等待地图到达，以 10Hz 的频率检查
    ros::Rate r(10);
    while (!map_received_ && g_nh.ok())
    {
      ros::spinOnce();
      r.sleep();
    }

    ROS_INFO("Received a %d X %d map at %f m/pix", getSizeInCellsX(), getSizeInCellsY(), getResolution());

    // 如果启用了增量更新订阅
    if (subscribe_to_updates_)
    {
      ROS_INFO("Subscribing to updates");
      map_update_sub_ = g_nh.subscribe(map_topic + "_updates", 10, &StaticLayer::incomingUpdate, this);
    }
  }
  else
  {
    // 话题未改变，标记有数据需要更新
    has_updated_data_ = true;
  }

  // 设置动态参数重配置
  if (dsrv_)
  {
    delete dsrv_;
  }

  dsrv_ = new dynamic_reconfigure::Server<costmap_2d::GenericPluginConfig>(nh);
  dynamic_reconfigure::Server<costmap_2d::GenericPluginConfig>::CallbackType cb = boost::bind(
      &StaticLayer::reconfigureCB, this, _1, _2);
  dsrv_->setCallback(cb);
}

/**
 * @brief 动态参数重配置回调
 * 
 * 当用户通过 dynamic_reconfigure 调整参数时调用。
 * 主要处理图层的启用/禁用状态变化。
 * 
 * @param config 新的配置
 * @param level 配置变更级别（未使用）
 */
void StaticLayer::reconfigureCB(costmap_2d::GenericPluginConfig &config, uint32_t level)
{
  // 如果启用状态发生变化
  if (config.enabled != enabled_)
  {
    enabled_ = config.enabled;
    has_updated_data_ = true;
    // 标记整个地图需要更新
    x_ = y_ = 0;
    width_ = size_x_;
    height_ = size_y_;
  }
}

/**
 * @brief 匹配主地图尺寸
 * 
 * 对于非滚动窗口模式，调整本图层尺寸以匹配主地图。
 * 对于滚动窗口模式（局部代价地图），静态地图尺寸与主地图无关，
 * 因为静态地图可能覆盖更大的区域。
 */
void StaticLayer::matchSize()
{
  // 滚动窗口模式下，静态地图尺寸与分层代价地图无关
  if (!layered_costmap_->isRolling())
  {
    Costmap2D* master = layered_costmap_->getCostmap();
    // 调整本图层尺寸以匹配主地图
    resizeMap(master->getSizeInCellsX(), master->getSizeInCellsY(), master->getResolution(),
              master->getOriginX(), master->getOriginY());
  }
}

/**
 * @brief 解释占用栅格值
 * 
 * 将 OccupancyGrid 的占用值转换为代价地图的代价值。
 * 
 * 转换规则：
 * - value == unknown_cost_value 且 track_unknown_space_ 为 true：NO_INFORMATION
 * - value == unknown_cost_value 且 track_unknown_space_ 为 false：FREE_SPACE
 * - value >= lethal_threshold_：LETHAL_OBSTACLE
 * - trinary_costmap_ 为 true：FREE_SPACE
 * - 否则：按比例缩放到 [0, LETHAL_OBSTACLE]
 * 
 * @param value 占用栅格值（0=自由，100=占用，-1=未知）
 * @return 对应的代价值
 */
unsigned char StaticLayer::interpretValue(unsigned char value)
{
  // 检查是否为未知区域
  if (track_unknown_space_ && value == unknown_cost_value_)
    return NO_INFORMATION;
  else if (!track_unknown_space_ && value == unknown_cost_value_)
    return FREE_SPACE;
  // 检查是否为致命障碍物
  else if (value >= lethal_threshold_)
    return LETHAL_OBSTACLE;
  // 三值地图模式：其他情况都为自由空间
  else if (trinary_costmap_)
    return FREE_SPACE;

  // 非三值模式：按比例缩放代价值
  double scale = (double) value / lethal_threshold_;
  return scale * LETHAL_OBSTACLE;
}

/**
 * @brief 接收新地图的回调函数
 * 
 * 处理从 map_server 接收到的完整地图。
 * 如果地图尺寸/分辨率/原点与当前不同，会调整整个分层代价地图的尺寸。
 * 
 * @param new_map 新的占用栅格地图消息
 */
void StaticLayer::incomingMap(const nav_msgs::OccupancyGridConstPtr& new_map)
{
  unsigned int size_x = new_map->info.width, size_y = new_map->info.height;

  ROS_DEBUG("Received a %d X %d map at %f m/pix", size_x, size_y, new_map->info.resolution);

  // 检查是否需要调整地图尺寸
  Costmap2D* master = layered_costmap_->getCostmap();
  
  // 非滚动窗口模式：检查主地图参数是否与新地图匹配
  if (!layered_costmap_->isRolling() &&
      (master->getSizeInCellsX() != size_x ||
       master->getSizeInCellsY() != size_y ||
       master->getResolution() != new_map->info.resolution ||
       master->getOriginX() != new_map->info.origin.position.x ||
       master->getOriginY() != new_map->info.origin.position.y))
  {
    // 调整整个分层代价地图的尺寸（包括所有图层）
    ROS_INFO("Resizing costmap to %d X %d at %f m/pix", size_x, size_y, new_map->info.resolution);
    layered_costmap_->resizeMap(size_x, size_y, new_map->info.resolution, new_map->info.origin.position.x,
                                new_map->info.origin.position.y,
                                true /* 锁定尺寸，防止 reconfigureCb 覆盖 */);
  }
  // 仅本图层尺寸不匹配
  else if (size_x_ != size_x || size_y_ != size_y ||
           resolution_ != new_map->info.resolution ||
           origin_x_ != new_map->info.origin.position.x ||
           origin_y_ != new_map->info.origin.position.y)
  {
    // 只调整本图层的尺寸
    ROS_INFO("Resizing static layer to %d X %d at %f m/pix", size_x, size_y, new_map->info.resolution);
    resizeMap(size_x, size_y, new_map->info.resolution,
              new_map->info.origin.position.x, new_map->info.origin.position.y);
  }

  // 将占用栅格数据转换为代价值
  unsigned int index = 0;
  for (unsigned int i = 0; i < size_y; ++i)
  {
    for (unsigned int j = 0; j < size_x; ++j)
    {
      unsigned char value = new_map->data[index];
      costmap_[index] = interpretValue(value);  // 转换并存储
      ++index;
    }
  }
  
  // 记录地图坐标系
  map_frame_ = new_map->header.frame_id;

  // 标记整个地图需要更新
  x_ = y_ = 0;
  width_ = size_x_;
  height_ = size_y_;
  map_received_ = true;
  has_updated_data_ = true;

  // 如果设置了只使用第一张地图，关闭订阅者
  if (first_map_only_)
  {
    ROS_INFO("Shutting down the map subscriber. first_map_only flag is on");
    map_sub_.shutdown();
  }
}

/**
 * @brief 接收地图增量更新的回调函数
 * 
 * 处理地图的部分更新，只更新指定区域的数据。
 * 这比接收完整地图更高效。
 * 
 * @param update 地图增量更新消息
 */
void StaticLayer::incomingUpdate(const map_msgs::OccupancyGridUpdateConstPtr& update)
{
  unsigned int di = 0;
  // 遍历更新区域
  for (unsigned int y = 0; y < update->height ; y++)
  {
    unsigned int index_base = (update->y + y) * size_x_;
    for (unsigned int x = 0; x < update->width ; x++)
    {
      // 计算在地图中的实际索引
      unsigned int index = index_base + x + update->x;
      costmap_[index] = interpretValue(update->data[di++]);
    }
  }
  
  // 记录更新区域
  x_ = update->x;
  y_ = update->y;
  width_ = update->width;
  height_ = update->height;
  has_updated_data_ = true;
}

/**
 * @brief 激活图层
 * 
 * 重新初始化图层，恢复地图订阅。
 */
void StaticLayer::activate()
{
  onInitialize();
}

/**
 * @brief 停用图层
 * 
 * 关闭地图订阅者，停止接收地图更新。
 */
void StaticLayer::deactivate()
{
  map_sub_.shutdown();
  if (subscribe_to_updates_)
    map_update_sub_.shutdown();
}

/**
 * @brief 重置图层
 * 
 * 根据 first_map_only_ 参数决定行为：
 * - 如果为 true：标记数据已更新（使用已存储的地图）
 * - 如果为 false：重新初始化（重新订阅地图）
 */
void StaticLayer::reset()
{
  if (first_map_only_)
  {
    has_updated_data_ = true;
  }
  else
  {
    onInitialize();
  }
}

/**
 * @brief 更新边界
 * 
 * 计算需要更新到主地图的区域边界。
 * 对于静态地图，更新区域是收到新地图或增量更新时记录的区域。
 * 
 * @param robot_x 机器人X位置（静态地图不使用）
 * @param robot_y 机器人Y位置（静态地图不使用）
 * @param robot_yaw 机器人偏航角（静态地图不使用）
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void StaticLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                               double* max_x, double* max_y)
{
  // 非滚动窗口模式的处理
  if( !layered_costmap_->isRolling() ){
    // 如果没有收到地图或没有更新数据，直接返回
    if (!map_received_ || !(has_updated_data_ || has_extra_bounds_))
      return;
  }

  // 合并额外边界（如果有）
  useExtraBounds(min_x, min_y, max_x, max_y);

  double wx, wy;

  // 将栅格坐标转换为世界坐标，更新边界框
  mapToWorld(x_, y_, wx, wy);
  *min_x = std::min(wx, *min_x);
  *min_y = std::min(wy, *min_y);

  mapToWorld(x_ + width_, y_ + height_, wx, wy);
  *max_x = std::max(wx, *max_x);
  *max_y = std::max(wy, *max_y);

  has_updated_data_ = false;
}

/**
 * @brief 更新代价
 * 
 * 将本图层的静态地图数据合并到主地图中。
 * 
 * 对于非滚动窗口模式：
 * - 使用 updateWithTrueOverwrite（完全覆盖）或 updateWithMax（最大值）
 * 
 * 对于滚动窗口模式：
 * - 需要进行坐标变换，因为静态地图和主地图可能使用不同坐标系
 * 
 * @param master_grid 主地图引用
 * @param min_i 更新区域最小X索引
 * @param min_j 更新区域最小Y索引
 * @param max_i 更新区域最大X索引
 * @param max_j 更新区域最大Y索引
 */
void StaticLayer::updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // 如果没有收到地图，直接返回
  if (!map_received_)
    return;

  // 如果图层被禁用，直接返回
  if (!enabled_)
    return;

  // 非滚动窗口模式：本图层与主地图坐标一致
  if (!layered_costmap_->isRolling())
  {
    // 根据配置选择更新策略
    if (!use_maximum_)
      updateWithTrueOverwrite(master_grid, min_i, min_j, max_i, max_j);  // 完全覆盖
    else
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);            // 最大值
  }
  else
  {
    // 滚动窗口模式：主地图与静态地图可能使用不同坐标系
    unsigned int mx, my;
    double wx, wy;
    
    // 获取从全局坐标系到地图坐标系的变换
    geometry_msgs::TransformStamped transform;
    try
    {
      transform = tf_->lookupTransform(map_frame_, global_frame_, ros::Time(0));
    }
    catch (tf2::TransformException ex)
    {
      ROS_ERROR("%s", ex.what());
      return;
    }
    
    // 将变换转换为 tf2 格式
    tf2::Transform tf2_transform;
    tf2::convert(transform.transform, tf2_transform);
    
    // 遍历更新区域的每个栅格
    for (unsigned int i = min_i; i < max_i; ++i)
    {
      for (unsigned int j = min_j; j < max_j; ++j)
      {
        // 1. 将主地图坐标 (i, j) 转换为世界坐标 (wx, wy)
        layered_costmap_->getCostmap()->mapToWorld(i, j, wx, wy);
        
        // 2. 将世界坐标从全局坐标系变换到地图坐标系
        tf2::Vector3 p(wx, wy, 0);
        p = tf2_transform * p;
        
        // 3. 将变换后的世界坐标转换为静态地图的栅格坐标
        if (worldToMap(p.x(), p.y(), mx, my))
        {
          // 根据配置选择更新策略
          if (!use_maximum_)
            master_grid.setCost(i, j, getCost(mx, my));
          else
            master_grid.setCost(i, j, std::max(getCost(mx, my), master_grid.getCost(i, j)));
        }
      }
    }
  }
}

}  // namespace costmap_2d
