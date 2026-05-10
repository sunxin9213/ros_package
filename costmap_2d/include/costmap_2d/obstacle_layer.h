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
 * @file obstacle_layer.h
 * @brief 障碍物图层头文件
 * 
 * 本文件定义了障碍物图层（ObstacleLayer）类，用于处理传感器数据并标记障碍物。
 * 
 * 关键设计特点：
 * 1. 继承自 CostmapLayer（而非 Layer）：
 *    - CostmapLayer = Layer + Costmap2D
 *    - 障碍物层需要维护自己独立的栅格数据（costmap_）
 *    - 因为障碍物数据是动态的，需要独立存储和管理
 * 
 * 2. 传感器数据处理：
 *    - 支持多种传感器类型：LaserScan、PointCloud、PointCloud2
 *    - 使用 ObservationBuffer 存储和管理观测数据
 *    - 支持标记（marking）和清除（clearing）两种观测
 * 
 * 3. 光线追踪算法：
 *    - 从传感器原点到观测点发射光线
 *    - 清除光线上的障碍物（标记为自由空间）
 *    - 实现基于距离的自由空间检测
 * 
 * 4. 与 VoxelLayer 的关系：
 *    - ObstacleLayer 是 2D 版本
 *    - VoxelLayer 继承 ObstacleLayer，扩展为 3D 版本
 */

#ifndef COSTMAP_2D_OBSTACLE_LAYER_H_
#define COSTMAP_2D_OBSTACLE_LAYER_H_

#include <ros/ros.h>
#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/observation_buffer.h>

#include <nav_msgs/OccupancyGrid.h>

#include <sensor_msgs/LaserScan.h>
#include <laser_geometry/laser_geometry.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <tf2_ros/message_filter.h>
#include <message_filters/subscriber.h>
#include <dynamic_reconfigure/server.h>
#include <costmap_2d/ObstaclePluginConfig.h>
#include <costmap_2d/footprint.h>

namespace costmap_2d
{

/**
 * @class ObstacleLayer
 * @brief 障碍物图层类
 * 
 * 障碍物层继承自 CostmapLayer，处理传感器数据并标记障碍物。
 * 它维护自己独立的栅格数据，通过 updateCosts() 方法将数据合并到主地图。
 * 
 * 数据流程：
 * 1. 传感器回调 → 点云数据 → ObservationBuffer
 * 2. updateBounds() → 获取观测 → 光线追踪 → 标记障碍物
 * 3. updateCosts() → 将本层栅格数据合并到主地图
 * 
 * 关键概念：
 * - 标记观测（Marking）：用于检测障碍物的传感器数据
 * - 清除观测（Clearing）：用于清除自由空间的传感器数据
 * - 光线追踪：从传感器原点发射光线，清除路径上的障碍物
 */
class ObstacleLayer : public CostmapLayer
{
public:
  /**
   * @brief 默认构造函数
   * 
   * 初始化 costmap_ 为 NULL。
   * 注意：costmap_ 是从父类 Costmap2D 继承的成员变量，
   * 它会在 matchSize() 中被正确分配。
   */
  ObstacleLayer()
  {
    costmap_ = NULL;  // this is the unsigned char* member of parent class Costmap2D.
  }

  /**
   * @brief 析构函数
   */
  virtual ~ObstacleLayer();
  
  /**
   * @brief 初始化图层
   * 
   * 读取参数、订阅传感器话题、设置动态参数服务器。
   */
  virtual void onInitialize();
  
  /**
   * @brief 更新边界
   * 
   * 处理传感器数据，执行光线追踪，标记障碍物，计算更新边界。
   * 
   * @param robot_x 机器人X位置
   * @param robot_y 机器人Y位置
   * @param robot_yaw 机器人偏航角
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
   * 将本层的障碍物数据合并到主地图。
   * 支持 Overwrite 和 Maximum 两种合并方式。
   * 
   * @param master_grid 主代价地图
   * @param min_i 更新区域最小X索引
   * @param min_j 更新区域最小Y索引
   * @param max_i 更新区域最大X索引
   * @param max_j 更新区域最大Y索引
   */
  virtual void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 激活图层
   * 
   * 重新订阅传感器话题，重置观测缓冲区。
   */
  virtual void activate();
  
  /**
   * @brief 停用图层
   * 
   * 取消订阅传感器话题。
   */
  virtual void deactivate();
  
  /**
   * @brief 重置图层
   * 
   * 停用图层，重置地图数据，重新激活。
   */
  virtual void reset();

  /**
   * @brief 激光扫描回调函数
   * 
   * 处理 LaserScan 消息，将其转换为点云并存储到观测缓冲区。
   * 
   * @param message 激光扫描消息
   * @param buffer 观测缓冲区
   */
  void laserScanCallback(const sensor_msgs::LaserScanConstPtr& message,
                         const boost::shared_ptr<costmap_2d::ObservationBuffer>& buffer);

  /**
   * @brief 激光扫描回调函数（处理无穷大值）
   * 
   * 处理 LaserScan 消息，将正无穷大值转换为 range_max。
   * 某些激光雷达会返回无穷大值表示未检测到障碍物。
   * 
   * @param message 激光扫描消息
   * @param buffer 观测缓冲区
   */
  void laserScanValidInfCallback(const sensor_msgs::LaserScanConstPtr& message,
                                 const boost::shared_ptr<ObservationBuffer>& buffer);

  /**
   * @brief 点云回调函数
   * 
   * 处理 PointCloud 消息，转换为 PointCloud2 并存储到观测缓冲区。
   * 
   * @param message 点云消息
   * @param buffer 观测缓冲区
   */
  void pointCloudCallback(const sensor_msgs::PointCloudConstPtr& message,
                          const boost::shared_ptr<costmap_2d::ObservationBuffer>& buffer);

  /**
   * @brief PointCloud2 回调函数
   * 
   * 处理 PointCloud2 消息，直接存储到观测缓冲区。
   * 
   * @param message 点云消息
   * @param buffer 观测缓冲区
   */
  void pointCloud2Callback(const sensor_msgs::PointCloud2ConstPtr& message,
                           const boost::shared_ptr<costmap_2d::ObservationBuffer>& buffer);

  // 测试用方法
  void addStaticObservation(costmap_2d::Observation& obs, bool marking, bool clearing);
  void clearStaticObservations(bool marking, bool clearing);

protected:
  /**
   * @brief 设置动态参数重配置
   * @param nh ROS 节点句柄
   */
  virtual void setupDynamicReconfigure(ros::NodeHandle& nh);

  /**
   * @brief 获取标记观测
   * 
   * 从所有标记缓冲区获取观测数据。
   * 
   * @param marking_observations 存储标记观测的向量
   * @return 如果所有缓冲区都是最新的则返回 true
   */
  bool getMarkingObservations(std::vector<costmap_2d::Observation>& marking_observations) const;

  /**
   * @brief 获取清除观测
   * 
   * 从所有清除缓冲区获取观测数据。
   * 
   * @param clearing_observations 存储清除观测的向量
   * @return 如果所有缓冲区都是最新的则返回 true
   */
  bool getClearingObservations(std::vector<costmap_2d::Observation>& clearing_observations) const;

  /**
   * @brief 光线追踪清除自由空间
   * 
   * 从传感器原点到每个观测点发射光线，清除路径上的障碍物。
   * 这是障碍物检测的核心算法之一。
   * 
   * 算法流程：
   * 1. 获取传感器原点的地图坐标
   * 2. 对点云中的每个点：
   *    a. 计算从原点到该点的光线
   *    b. 处理超出地图边界的情况
   *    c. 执行光线追踪，清除路径上的障碍物
   * 
   * @param clearing_observation 清除观测数据
   * @param min_x 最小X边界（输出参数）
   * @param min_y 最小Y边界（输出参数）
   * @param max_x 最大X边界（输出参数）
   * @param max_y 最大Y边界（输出参数）
   */
  virtual void raytraceFreespace(const costmap_2d::Observation& clearing_observation, double* min_x, double* min_y,
                                 double* max_x, double* max_y);

  /**
   * @brief 更新光线追踪边界
   * 
   * 根据光线追踪的范围更新边界框。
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
  void updateRaytraceBounds(double ox, double oy, double wx, double wy, double range, double* min_x, double* min_y,
                            double* max_x, double* max_y);

  std::vector<geometry_msgs::Point> transformed_footprint_;  ///< 变换后的机器人足迹
  bool footprint_clearing_enabled_;  ///< 是否启用足迹清除
  
  /**
   * @brief 更新机器人足迹
   * 
   * 将机器人足迹变换到世界坐标，并更新边界框。
   * 足迹区域内的障碍物会被清除。
   * 
   * @param robot_x 机器人X位置
   * @param robot_y 机器人Y位置
   * @param robot_yaw 机器人偏航角
   * @param min_x 最小X边界（输出参数）
   * @param min_y 最小Y边界（输出参数）
   * @param max_x 最大X边界（输出参数）
   * @param max_y 最大Y边界（输出参数）
   */
  void updateFootprint(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y, 
                       double* max_x, double* max_y);

  std::string global_frame_;       ///< 代价地图的全局坐标系
  double max_obstacle_height_;     ///< 最大障碍物高度

  laser_geometry::LaserProjection projector_;  ///< 激光扫描到点云的投影器

  std::vector<boost::shared_ptr<message_filters::SubscriberBase> > observation_subscribers_;  ///< 观测消息订阅者
  std::vector<boost::shared_ptr<tf2_ros::MessageFilterBase> > observation_notifiers_;  ///< TF 消息过滤器
  std::vector<boost::shared_ptr<costmap_2d::ObservationBuffer> > observation_buffers_;  ///< 所有观测缓冲区
  std::vector<boost::shared_ptr<costmap_2d::ObservationBuffer> > marking_buffers_;  ///< 标记观测缓冲区
  std::vector<boost::shared_ptr<costmap_2d::ObservationBuffer> > clearing_buffers_;  ///< 清除观测缓冲区

  // 测试用静态观测
  std::vector<costmap_2d::Observation> static_clearing_observations_, static_marking_observations_;

  bool rolling_window_;  ///< 是否使用滚动窗口模式
  dynamic_reconfigure::Server<costmap_2d::ObstaclePluginConfig> *dsrv_;  ///< 动态参数服务器

  int combination_method_;  ///< 代价合并方法（0=Overwrite, 1=Maximum）

private:
  /**
   * @brief 动态参数重配置回调
   * @param config 新配置
   * @param level 配置变更级别
   */
  void reconfigureCB(costmap_2d::ObstaclePluginConfig &config, uint32_t level);
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_OBSTACLE_LAYER_H_
