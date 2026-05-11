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
 * @file obstacle_layer.cpp
 * @brief 障碍物图层实现
 * 
 * 本文件实现了障碍物图层的核心功能：
 * 1. 传感器数据订阅和处理（LaserScan、PointCloud、PointCloud2）
 * 2. 观测缓冲区管理
 * 3. 光线追踪清除自由空间
 * 4. 障碍物标记和代价更新
 */

#include <costmap_2d/obstacle_layer.h>
#include <costmap_2d/costmap_math.h>
#include <tf2_ros/message_filter.h>

#include <pluginlib/class_list_macros.h>
#include <sensor_msgs/point_cloud2_iterator.h>

// 注册为插件，允许通过 pluginlib 动态加载
PLUGINLIB_EXPORT_CLASS(costmap_2d::ObstacleLayer, costmap_2d::Layer)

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
 * 这是障碍物图层的主要初始化方法，完成以下工作：
 * 1. 读取基本参数（滚动窗口模式、跟踪未知空间等）
 * 2. 匹配主地图尺寸
 * 3. 读取传感器配置并订阅话题
 * 4. 设置动态参数服务器
 */
void ObstacleLayer::onInitialize()
{
  // 创建节点句柄
  ros::NodeHandle nh("~/" + name_), g_nh;
  
  // 检查是否使用滚动窗口模式
  rolling_window_ = layered_costmap_->isRolling();

  // 读取是否跟踪未知空间
  bool track_unknown_space;
  nh.param("track_unknown_space", track_unknown_space, layered_costmap_->isTrackingUnknown());
  
  // 设置默认值
  if (track_unknown_space)
    default_value_ = NO_INFORMATION;
  else
    default_value_ = FREE_SPACE;

  // 匹配主地图尺寸，分配本层的栅格数据
  ObstacleLayer::matchSize();
  current_ = true;

  // 获取全局坐标系
  global_frame_ = layered_costmap_->getGlobalFrameID();
  
  // 读取变换容忍度
  double transform_tolerance;
  nh.param("transform_tolerance", transform_tolerance, 0.2);

  // 读取观测源配置
  // observation_sources 参数是一个空格分隔的话题名称列表
  std::string topics_string;
  nh.param("observation_sources", topics_string, std::string(""));
  ROS_INFO("    Subscribed to Topics: %s", topics_string.c_str());

  // 使用字符串流分割话题名称
  std::stringstream ss(topics_string);

  std::string source;
  while (ss >> source)
  {
    // 为每个传感器创建独立的节点句柄
    ros::NodeHandle source_node(nh, source);

    // 读取传感器特定参数
    double observation_keep_time, expected_update_rate, min_obstacle_height, max_obstacle_height;
    std::string topic, sensor_frame, data_type;
    bool inf_is_valid, clearing, marking;

    source_node.param("topic", topic, source);
    source_node.param("sensor_frame", sensor_frame, std::string(""));
    source_node.param("observation_persistence", observation_keep_time, 0.0);
    source_node.param("expected_update_rate", expected_update_rate, 0.0);
    source_node.param("data_type", data_type, std::string("PointCloud"));
    source_node.param("min_obstacle_height", min_obstacle_height, 0.0);
    source_node.param("max_obstacle_height", max_obstacle_height, 2.0);
    source_node.param("inf_is_valid", inf_is_valid, false);
    source_node.param("clearing", clearing, false);
    source_node.param("marking", marking, true);

    // 创建观测缓冲区
    // 缓冲区存储传感器观测数据，支持过期数据自动清除
    boost::shared_ptr<ObservationBuffer> buffer(new ObservationBuffer(topic, observation_keep_time,
        expected_update_rate, min_obstacle_height, max_obstacle_height, obstacle_range_, raytrace_range_, *tf_,
        global_frame_, sensor_frame, transform_tolerance));

    // 将缓冲区添加到列表
    observation_buffers_.push_back(buffer);//可能有多个传感器的情况

    // 根据配置将缓冲区添加到标记或清除列表
    if (marking)
      marking_buffers_.push_back(buffer);
    if (clearing)
      clearing_buffers_.push_back(buffer);

    // 根据数据类型创建相应的订阅者
    if (data_type == "LaserScan")
    {
      boost::shared_ptr<message_filters::Subscriber<sensor_msgs::LaserScan>> sub(
          new message_filters::Subscriber<sensor_msgs::LaserScan>(g_nh, topic, 50));

      // 创建 TF 消息过滤器，确保消息有有效的变换
      boost::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::LaserScan>> filter(
          new tf2_ros::MessageFilter<sensor_msgs::LaserScan>(*sub, *tf_, global_frame_, 50, g_nh));

      // 根据是否处理无穷大值选择回调函数
      if (inf_is_valid)
      {
        filter->registerCallback(boost::bind(&ObstacleLayer::laserScanValidInfCallback, this, _1, buffer));
      }
      else
      {
        filter->registerCallback(boost::bind(&ObstacleLayer::laserScanCallback, this, _1, buffer));
      }

      observation_subscribers_.push_back(sub);
      observation_notifiers_.push_back(filter);
    }
    else if (data_type == "PointCloud")
    {
      boost::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud>> sub(
          new message_filters::Subscriber<sensor_msgs::PointCloud>(g_nh, topic, 50));

      boost::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::PointCloud>> filter(
          new tf2_ros::MessageFilter<sensor_msgs::PointCloud>(*sub, *tf_, global_frame_, 50, g_nh));
      filter->registerCallback(boost::bind(&ObstacleLayer::pointCloudCallback, this, _1, buffer));

      observation_subscribers_.push_back(sub);
      observation_notifiers_.push_back(filter);

      if (inf_is_valid)
      {
        ROS_WARN("obstacle_layer: inf_is_valid option is not applicable to PointCloud observations.");
      }
    }
    else
    {
      boost::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> sub(
          new message_filters::Subscriber<sensor_msgs::PointCloud2>(g_nh, topic, 50));

      boost::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::PointCloud2>> filter(
          new tf2_ros::MessageFilter<sensor_msgs::PointCloud2>(*sub, *tf_, global_frame_, 50, g_nh));
      filter->registerCallback(boost::bind(&ObstacleLayer::pointCloud2Callback, this, _1, buffer));

      observation_subscribers_.push_back(sub);
      observation_notifiers_.push_back(filter);

      if (inf_is_valid)
      {
        ROS_WARN("obstacle_layer: inf_is_valid option is not applicable to PointCloud observations.");
      }
    }
  }

  // 设置动态参数重配置
  setupDynamicReconfigure(nh);
}

/**
 * @brief 设置动态参数重配置
 * 
 * 创建动态参数服务器，用于运行时调整障碍物图层参数。
 * 
 * @param nh ROS 节点句柄
 */
void ObstacleLayer::setupDynamicReconfigure(ros::NodeHandle& nh)
{
  dsrv_ = new dynamic_reconfigure::Server<costmap_2d::ObstaclePluginConfig>(nh);
  dynamic_reconfigure::Server<costmap_2d::ObstaclePluginConfig>::CallbackType cb = boost::bind(
      &ObstacleLayer::reconfigureCB, this, _1, _2);
  dsrv_->setCallback(cb);
}

/**
 * @brief 析构函数 - 清理动态参数服务器
 */
ObstacleLayer::~ObstacleLayer()
{
    if (dsrv_)
        delete dsrv_;
}

/**
 * @brief 动态参数重配置回调
 * 
 * 处理运行时参数变更：
 * - enabled：是否启用图层
 * - footprint_clearing_enabled：是否启用足迹清除
 * - max_obstacle_height：最大障碍物高度
 * - combination_method：代价合并方法
 * 
 * @param config 新配置
 * @param level 配置变更级别（未使用）
 */
void ObstacleLayer::reconfigureCB(costmap_2d::ObstaclePluginConfig &config, uint32_t level)
{
  enabled_ = config.enabled;
  footprint_clearing_enabled_ = config.footprint_clearing_enabled;
  max_obstacle_height_ = config.max_obstacle_height;
  combination_method_ = config.combination_method;
}

/**
 * @brief 激光扫描回调函数
 * 
 * 处理 LaserScan 消息：
 * 1. 将激光扫描投影为点云
 * 2. 尝试使用高精度变换（transformLaserScanToPointCloud）
 * 3. 如果变换失败，使用简单投影（projectLaser）
 * 4. 将点云存储到观测缓冲区
 * 
 * @param message 激光扫描消息
 * @param buffer 观测缓冲区
 */
void ObstacleLayer::laserScanCallback(const sensor_msgs::LaserScanConstPtr& message,
                                      const boost::shared_ptr<ObservationBuffer>& buffer)
{
  // 将激光扫描投影为点云
  sensor_msgs::PointCloud2 cloud;
  cloud.header = message->header;

  // 尝试使用高精度变换
  try
  {
    projector_.transformLaserScanToPointCloud(message->header.frame_id, *message, cloud, *tf_);
  }
  catch (tf2::TransformException &ex)
  {
    ROS_WARN("High fidelity enabled, but TF returned a transform exception to frame %s: %s", global_frame_.c_str(),
             ex.what());
    // 变换失败时使用简单投影
    projector_.projectLaser(*message, cloud);
  }

  // 将点云存储到缓冲区
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

/**
 * @brief 激光扫描回调函数（处理无穷大值）
 * 
 * 与 laserScanCallback 类似，但会先处理无穷大值：
 * - 正无穷大值被替换为 range_max - epsilon
 * - 这对于某些返回无穷大值表示"无障碍"的激光雷达很有用
 * 
 * @param raw_message 原始激光扫描消息
 * @param buffer 观测缓冲区
 */
void ObstacleLayer::laserScanValidInfCallback(const sensor_msgs::LaserScanConstPtr& raw_message,
                                              const boost::shared_ptr<ObservationBuffer>& buffer)
{
  // 过滤正无穷大值，替换为 range_max
  float epsilon = 0.0001;  // 十分之一毫米
  sensor_msgs::LaserScan message = *raw_message;
  for (size_t i = 0; i < message.ranges.size(); i++)
  {
    float range = message.ranges[ i ];
    if (!std::isfinite(range) && range > 0)
    {
      message.ranges[ i ] = message.range_max - epsilon;
    }
  }

  // 将处理后的激光扫描投影为点云
  sensor_msgs::PointCloud2 cloud;
  cloud.header = message.header;

  try
  {
    projector_.transformLaserScanToPointCloud(message.header.frame_id, message, cloud, *tf_);
  }
  catch (tf2::TransformException &ex)
  {
    ROS_WARN("High fidelity enabled, but TF returned a transform exception to frame %s: %s",
             global_frame_.c_str(), ex.what());
    projector_.projectLaser(message, cloud);
  }

  // 将点云存储到缓冲区
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

/**
 * @brief 点云回调函数（PointCloud 消息）
 * 
 * 处理 PointCloud 消息，转换为 PointCloud2 格式后存储。
 * 
 * @param message 点云消息
 * @param buffer 观测缓冲区
 */
void ObstacleLayer::pointCloudCallback(const sensor_msgs::PointCloudConstPtr& message,
                                               const boost::shared_ptr<ObservationBuffer>& buffer)
{
  // 转换为 PointCloud2 格式
  sensor_msgs::PointCloud2 cloud2;

  if (!sensor_msgs::convertPointCloudToPointCloud2(*message, cloud2))
  {
    ROS_ERROR("Failed to convert a PointCloud to a PointCloud2, dropping message");
    return;
  }

  // 将点云存储到缓冲区
  buffer->lock();
  buffer->bufferCloud(cloud2);
  buffer->unlock();
}

/**
 * @brief 点云回调函数（PointCloud2 消息）
 * 
 * 直接处理 PointCloud2 消息，存储到观测缓冲区。
 * 
 * @param message 点云消息
 * @param buffer 观测缓冲区
 */
void ObstacleLayer::pointCloud2Callback(const sensor_msgs::PointCloud2ConstPtr& message,
                                                const boost::shared_ptr<ObservationBuffer>& buffer)
{
  // 将点云存储到缓冲区
  buffer->lock();
  buffer->bufferCloud(*message);
  buffer->unlock();
}

/**
 * @brief 更新边界
 * 
 * 这是障碍物图层的核心方法之一，处理传感器数据并更新边界：
 * 1. 滚动窗口模式下更新地图原点
 * 2. 获取标记观测和清除观测
 * 3. 执行光线追踪清除自由空间
 * 4. 标记新的障碍物
 * 5. 更新机器人足迹区域
 * 
 * @param robot_x 机器人X位置
 * @param robot_y 机器人Y位置
 * @param robot_yaw 机器人偏航角
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void ObstacleLayer::updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x,
                                          double* min_y, double* max_x, double* max_y)
{
  // 滚动窗口模式：更新地图原点跟随机器人
  if (rolling_window_)
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  
  // 如果图层禁用，直接返回
  if (!enabled_)
    return;
  
  // 使用额外边界
  useExtraBounds(min_x, min_y, max_x, max_y);

  bool current = true;
  std::vector<Observation> observations, clearing_observations;

  // 获取标记观测
  current = current && getMarkingObservations(observations);

  // 获取清除观测
  current = current && getClearingObservations(clearing_observations);

  // 更新全局当前状态
  current_ = current;

  // 执行光线追踪清除自由空间
  for (unsigned int i = 0; i < clearing_observations.size(); ++i)
  {
    raytraceFreespace(clearing_observations[i], min_x, min_y, max_x, max_y);//激光扫过的区域被清除为 FREE_SPACE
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

    for (; iter_x !=iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      double px = *iter_x, py = *iter_y, pz = *iter_z;

      // 过滤过高的障碍物点
      if (pz > max_obstacle_height_)
      {
        ROS_DEBUG("The point is too high");
        continue;
      }

      // 计算点到传感器原点的平方距离
      double sq_dist = (px - obs.origin_.x) * (px - obs.origin_.x) + (py - obs.origin_.y) * (py - obs.origin_.y)
          + (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // 过滤超出障碍物范围的点
      if (sq_dist >= sq_obstacle_range)
      {
        ROS_DEBUG("The point is too far away");
        continue;
      }

      // 将世界坐标转换为栅格坐标
      unsigned int mx, my;
      if (!worldToMap(px, py, mx, my))
      {
        ROS_DEBUG("Computing map coords failed");
        continue;
      }

      // 标记为致命障碍物
      unsigned int index = getIndex(mx, my);
      costmap_[index] = LETHAL_OBSTACLE;
      
      // 更新边界框
      touch(px, py, min_x, min_y, max_x, max_y);
    }
  }

  // 更新机器人足迹区域
  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

/**
 * @brief 更新机器人足迹
 * 
 * 将机器人足迹变换到世界坐标，并更新边界框。
 * 足迹区域内的障碍物会被清除（在 updateCosts 中执行）。
 * 
 * @param robot_x 机器人X位置
 * @param robot_y 机器人Y位置
 * @param robot_yaw 机器人偏航角
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void ObstacleLayer::updateFootprint(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                                    double* max_x, double* max_y)
{
    if (!footprint_clearing_enabled_) return;
    
    // 变换足迹到世界坐标
    transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

    // 更新边界框
    for (unsigned int i = 0; i < transformed_footprint_.size(); i++)
    {
      touch(transformed_footprint_[i].x, transformed_footprint_[i].y, min_x, min_y, max_x, max_y);
    }
}

/**
 * @brief 更新代价
 * 
 * 将本层的障碍物数据合并到主地图：
 * 1. 清除机器人足迹区域内的障碍物
 * 2. 根据合并方法将本层数据合并到主地图
 * 
 * 合并方法：
 * - 0 (Overwrite)：直接覆盖主地图数据
 * - 1 (Maximum)：取主地图和本层的最大值
 * 
 * @param master_grid 主代价地图
 * @param min_i 更新区域最小X索引
 * @param min_j 更新区域最小Y索引
 * @param max_i 更新区域最大X索引
 * @param max_j 更新区域最大Y索引
 */
void ObstacleLayer::updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_)
    return;

  // 清除机器人足迹区域内的障碍物
  if (footprint_clearing_enabled_)
  {
    setConvexPolygonCost(transformed_footprint_, costmap_2d::FREE_SPACE);
  }

  // 根据合并方法将本层数据合并到主地图
  switch (combination_method_)
  {
    case 0:  // Overwrite - 直接覆盖
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 1:  // Maximum - 取最大值
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
      break;
    default:  // 不做任何操作
      break;
  }
}

/**
 * @brief 添加静态观测（测试用）
 * 
 * @param obs 观测数据
 * @param marking 是否添加到标记观测
 * @param clearing 是否添加到清除观测
 */
void ObstacleLayer::addStaticObservation(costmap_2d::Observation& obs, bool marking, bool clearing)
{
  if (marking)
    static_marking_observations_.push_back(obs);
  if (clearing)
    static_clearing_observations_.push_back(obs);
}

/**
 * @brief 清除静态观测（测试用）
 * 
 * @param marking 是否清除标记观测
 * @param clearing 是否清除清除观测
 */
void ObstacleLayer::clearStaticObservations(bool marking, bool clearing)
{
  if (marking)
    static_marking_observations_.clear();
  if (clearing)
    static_clearing_observations_.clear();
}

/**
 * @brief 获取标记观测
 * 
 * 从所有标记缓冲区获取观测数据，用于障碍物标记。
 * 
 * @param marking_observations 存储标记观测的向量
 * @return 如果所有缓冲区都是最新的则返回 true
 */
bool ObstacleLayer::getMarkingObservations(std::vector<Observation>& marking_observations) const
{
  bool current = true;
  
  // 从所有标记缓冲区获取观测
  for (unsigned int i = 0; i < marking_buffers_.size(); ++i)
  {
    marking_buffers_[i]->lock();
    marking_buffers_[i]->getObservations(marking_observations);
    current = marking_buffers_[i]->isCurrent() && current;
    marking_buffers_[i]->unlock();
  }
  
  // 添加静态标记观测
  marking_observations.insert(marking_observations.end(),
                              static_marking_observations_.begin(), static_marking_observations_.end());
  return current;
}

/**
 * @brief 获取清除观测
 * 
 * 从所有清除缓冲区获取观测数据，用于光线追踪清除自由空间。
 * 
 * @param clearing_observations 存储清除观测的向量
 * @return 如果所有缓冲区都是最新的则返回 true
 */
bool ObstacleLayer::getClearingObservations(std::vector<Observation>& clearing_observations) const
{
  bool current = true;
  
  // 从所有清除缓冲区获取观测
  for (unsigned int i = 0; i < clearing_buffers_.size(); ++i)
  {
    clearing_buffers_[i]->lock();
    clearing_buffers_[i]->getObservations(clearing_observations);
    current = clearing_buffers_[i]->isCurrent() && current;
    clearing_buffers_[i]->unlock();
  }
  
  // 添加静态清除观测
  clearing_observations.insert(clearing_observations.end(),
                              static_clearing_observations_.begin(), static_clearing_observations_.end());
  return current;
}

/**
 * @brief 光线追踪清除自由空间
 * 
 * 这是障碍物检测的核心算法之一：
 * 从传感器原点到每个观测点发射光线，清除路径上的障碍物。
 * 
 * 算法流程：
 * 1. 获取传感器原点的地图坐标
 * 2. 对点云中的每个点：
 *    a. 计算从原点到该点的光线
 *    b. 处理超出地图边界的情况（缩放光线）
 *    c. 执行光线追踪，清除路径上的障碍物
 *    d. 更新边界框
 * 
 * @param clearing_observation 清除观测数据
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void ObstacleLayer::raytraceFreespace(const Observation& clearing_observation, double* min_x, double* min_y,
                                              double* max_x, double* max_y)
{
  // 获取传感器原点坐标
  double ox = clearing_observation.origin_.x;
  double oy = clearing_observation.origin_.y;
  const sensor_msgs::PointCloud2 &cloud = *(clearing_observation.cloud_);

  // 获取传感器原点的地图坐标
  unsigned int x0, y0;
  if (!worldToMap(ox, oy, x0, y0))
  {
    ROS_WARN_THROTTLE(
        1.0, "The origin for the sensor at (%.2f, %.2f) is out of map bounds. So, the costmap cannot raytrace for it.",
        ox, oy);
    return;
  }

  // 预计算地图边界
  double origin_x = origin_x_, origin_y = origin_y_;
  double map_end_x = origin_x + size_x_ * resolution_;
  double map_end_y = origin_y + size_y_ * resolution_;

  // 更新边界框包含传感器原点
  touch(ox, oy, min_x, min_y, max_x, max_y);

  // 创建点云迭代器
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");

  // 遍历点云中的每个点
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y)
  {
    double wx = *iter_x;
    double wy = *iter_y;

    // 计算光线方向向量
    double a = wx - ox;
    double b = wy - oy;

    // 处理超出地图下边界的情况
    // 使用参数方程缩放光线终点
    if (wx < origin_x)
    {
      double t = (origin_x - ox) / a;
      wx = origin_x;
      wy = oy + b * t;
    }
    if (wy < origin_y)
    {
      double t = (origin_y - oy) / b;
      wx = ox + a * t;
      wy = origin_y;
    }

    // 处理超出地图上边界的情况
    if (wx > map_end_x)
    {
      double t = (map_end_x - ox) / a;
      wx = map_end_x - .001;
      wy = oy + b * t;
    }
    if (wy > map_end_y)
    {
      double t = (map_end_y - oy) / b;
      wx = ox + a * t;
      wy = map_end_y - .001;
    }

    // 获取光线终点的地图坐标
    unsigned int x1, y1;

    if (!worldToMap(wx, wy, x1, y1))
      continue;

    // 计算光线追踪范围（栅格数）
    unsigned int cell_raytrace_range = cellDistance(clearing_observation.raytrace_range_);
    
    // 创建标记器，将栅格标记为自由空间
    MarkCell marker(costmap_, FREE_SPACE);
    
    // 执行光线追踪，清除路径上的障碍物
    raytraceLine(marker, x0, y0, x1, y1, cell_raytrace_range);

    // 更新边界框
    updateRaytraceBounds(ox, oy, wx, wy, clearing_observation.raytrace_range_, min_x, min_y, max_x, max_y);
  }
}

/**
 * @brief 激活图层
 * 
 * 重新订阅传感器话题，重置观测缓冲区的最后更新时间。
 */
void ObstacleLayer::activate()
{
  // 重新订阅所有传感器话题
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i)
  {
    if (observation_subscribers_[i] != NULL)
      observation_subscribers_[i]->subscribe();
  }

  // 重置观测缓冲区的最后更新时间
  for (unsigned int i = 0; i < observation_buffers_.size(); ++i)
  {
    if (observation_buffers_[i])
      observation_buffers_[i]->resetLastUpdated();
  }
}

/**
 * @brief 停用图层
 * 
 * 取消订阅所有传感器话题。
 */
void ObstacleLayer::deactivate()
{
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i)
  {
    if (observation_subscribers_[i] != NULL)
      observation_subscribers_[i]->unsubscribe();
  }
}

/**
 * @brief 更新光线追踪边界
 * 
 * 根据光线追踪的范围更新边界框。
 * 如果光线长度超过范围，则按比例缩放。
 * 
 * @param ox 原点X坐标
 * @param oy 原点Y坐标
 * @param wx 终点X坐标
 * @param wy 终点Y坐标
 * @param range 光线追踪范围
 * @param min_x 最小X边界（输出参数）
 * @param min_y 最小Y边界（输出参数）
 * @param max_x 最大X边界（输出参数）
 * @param max_y 最大Y边界（输出参数）
 */
void ObstacleLayer::updateRaytraceBounds(double ox, double oy, double wx, double wy, double range,
                                         double* min_x, double* min_y, double* max_x, double* max_y)
{
  // 计算光线向量
  double dx = wx-ox, dy = wy-oy;
  
  // 计算光线长度
  double full_distance = hypot(dx, dy);
  
  // 如果光线长度超过范围，按比例缩放
  double scale = std::min(1.0, range / full_distance);
  
  // 计算实际终点
  double ex = ox + dx * scale, ey = oy + dy * scale;
  
  // 更新边界框
  touch(ex, ey, min_x, min_y, max_x, max_y);
}

/**
 * @brief 重置图层
 * 
 * 停用图层，重置地图数据，重新激活。
 */
void ObstacleLayer::reset()
{
    deactivate();
    resetMaps();
    current_ = true;
    activate();
}

}  // namespace costmap_2d
