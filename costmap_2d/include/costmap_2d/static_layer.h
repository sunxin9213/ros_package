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
 * @file static_layer.h
 * @brief 静态地图图层定义
 * 
 * 本文件定义了 StaticLayer 类，用于将静态地图数据（通常来自 map_server）
 * 融入分层代价地图。静态地图提供了环境的基准障碍物信息，通常来自 SLAM
 * 构建的地图或预先加载的地图文件。
 * 
 * 主要功能：
 * - 订阅 map_server 发布的 OccupancyGrid 地图
 * - 将占用栅格数据转换为代价地图格式
 * - 支持地图增量更新（OccupancyGridUpdate）
 * - 支持滚动窗口模式和固定地图模式
 * 
 * 继承关系：
 *   Layer → CostmapLayer → StaticLayer
 * 
 * 使用场景：
 * - 全局代价地图：提供静态障碍物信息
 * - 局部代价地图：在滚动窗口模式下提供静态背景
 */

#ifndef COSTMAP_2D_STATIC_LAYER_H_
#define COSTMAP_2D_STATIC_LAYER_H_

#include <ros/ros.h>
#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/GenericPluginConfig.h>
#include <dynamic_reconfigure/server.h>
#include <nav_msgs/OccupancyGrid.h>
#include <map_msgs/OccupancyGridUpdate.h>
#include <message_filters/subscriber.h>

namespace costmap_2d
{

/**
 * @class StaticLayer
 * @brief 静态地图图层
 * 
 * StaticLayer 负责将静态地图数据集成到分层代价地图中。
 * 它订阅 map_server 发布的地图话题，将 OccupancyGrid 消息转换为
 * 代价值并存储在本图层的栅格数据中。
 * 
 * 地图数据转换规则：
 * - 占用值 >= lethal_threshold：LETHAL_OBSTACLE (254)
 * - 占用值 == unknown_cost_value：NO_INFORMATION (255) 或 FREE_SPACE (0)
 * - 其他值：根据 trinary_costmap 参数决定是 FREE_SPACE 还是按比例缩放
 */
class StaticLayer : public CostmapLayer
{
public:
  /**
   * @brief 默认构造函数
   */
  StaticLayer();
  
  /**
   * @brief 析构函数
   */
  virtual ~StaticLayer();
  
  /**
   * @brief 初始化图层
   * 
   * 在 Layer::initialize() 调用后被自动调用。
   * 执行以下操作：
   * - 读取参数配置
   * - 订阅地图话题
   * - 等待地图数据到达
   * - 设置动态参数重配置回调
   */
  virtual void onInitialize();
  
  /**
   * @brief 激活图层
   * 
   * 重新初始化图层，恢复订阅。
   */
  virtual void activate();
  
  /**
   * @brief 停用图层
   * 
   * 关闭订阅者，停止接收地图更新。
   */
  virtual void deactivate();
  
  /**
   * @brief 重置图层
   * 
   * 根据 first_map_only_ 参数决定是重新初始化还是仅标记数据已更新。
   */
  virtual void reset();

  /**
   * @brief 更新边界
   * 
   * 计算需要更新的区域边界。对于静态地图，通常是整个地图范围
   * 或收到更新的区域。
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
   * 将本图层的静态地图数据合并到主地图中。
   * 对于非滚动窗口模式，使用 updateWithTrueOverwrite 或 updateWithMax。
   * 对于滚动窗口模式，需要进行坐标变换。
   * 
   * @param master_grid 主地图引用
   * @param min_i 更新区域最小X索引
   * @param min_j 更新区域最小Y索引
   * @param max_i 更新区域最大X索引
   * @param max_j 更新区域最大Y索引
   */
  virtual void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);

  /**
   * @brief 匹配主地图尺寸
   * 
   * 对于非滚动窗口模式，调整本图层尺寸以匹配主地图。
   * 对于滚动窗口模式，静态地图尺寸与主地图无关。
   */
  virtual void matchSize();

private:
  /**
   * @brief 接收新地图的回调函数
   * 
   * 当收到 map_server 发布的完整地图时调用。
   * 会根据地图尺寸决定是否调整整个分层代价地图的尺寸。
   * 
   * @param new_map 新的占用栅格地图
   */
  void incomingMap(const nav_msgs::OccupancyGridConstPtr& new_map);
  
  /**
   * @brief 接收地图增量更新的回调函数
   * 
   * 当收到地图的部分更新时调用，只更新指定区域的数据。
   * 
   * @param update 地图增量更新消息
   */
  void incomingUpdate(const map_msgs::OccupancyGridUpdateConstPtr& update);
  
  /**
   * @brief 动态参数重配置回调
   * 
   * 当用户通过动态参数调整配置时调用。
   * 
   * @param config 新的配置
   * @param level 配置变更级别
   */
  void reconfigureCB(costmap_2d::GenericPluginConfig &config, uint32_t level);

  /**
   * @brief 解释占用栅格值
   * 
   * 将 OccupancyGrid 的占用值（0-100 或 -1）转换为代价地图的代价值。
   * 
   * @param value 占用栅格值（0=自由，100=占用，-1=未知）
   * @return 对应的代价值
   */
  unsigned char interpretValue(unsigned char value);

  std::string global_frame_;      ///< 代价地图的全局坐标系
  std::string map_frame_;         ///< 地图所在的坐标系
  bool subscribe_to_updates_;     ///< 是否订阅地图增量更新
  bool map_received_;             ///< 是否已收到地图
  bool has_updated_data_;         ///< 是否有更新的数据待处理
  unsigned int x_, y_;            ///< 更新区域起始坐标
  unsigned int width_, height_;   ///< 更新区域尺寸
  bool track_unknown_space_;      ///< 是否跟踪未知区域
  bool use_maximum_;              ///< 是否使用最大值策略更新
  bool first_map_only_;           ///< 是否只使用第一张地图
  bool trinary_costmap_;          ///< 是否使用三值代价地图
  ros::Subscriber map_sub_;       ///< 地图订阅者
  ros::Subscriber map_update_sub_;///< 地图更新订阅者

  unsigned char lethal_threshold_;   ///< 致命障碍物阈值
  unsigned char unknown_cost_value_; ///< 未知区域的占用值

  dynamic_reconfigure::Server<costmap_2d::GenericPluginConfig> *dsrv_; ///< 动态参数服务器
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_STATIC_LAYER_H_
