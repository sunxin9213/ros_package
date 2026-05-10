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
 * @file voxel_layer.h
 * @brief 三维体素障碍物图层定义
 * 
 * 本文件定义了 VoxelLayer 类，它是一种特殊的障碍物图层，使用三维体素网格
 * 来存储障碍物信息。与普通的 ObstacleLayer（二维）不同，VoxelLayer 可以
 * 跟踪障碍物的高度信息，这对于处理 3D 传感器数据（如 RGB-D 相机、3D 激光雷达）
 * 非常有用。
 * 
 * 核心概念：
 * - 体素（Voxel）：三维空间中的像素，类似于 3D 栅格单元
 * - 每个 XY 位置有多个 Z 层，形成一个体素列
 * - 使用位掩码高效存储每个体素列的占用状态
 * 
 * 主要功能：
 * - 将 3D 点云数据映射到体素网格
 * - 基于体素计数判断障碍物（需要足够的点才能确认为障碍物）
 * - 支持 3D 光线追踪清除自由空间
 * - 可视化体素网格数据
 * 
 * 继承关系：
 *   Layer → CostmapLayer → ObstacleLayer → VoxelLayer
 * 
 * 与 ObstacleLayer 的区别：
 * - ObstacleLayer：2D 障碍物检测，忽略高度信息
 * - VoxelLayer：3D 体素网格，保留高度信息，更精确的障碍物检测
 */

#ifndef COSTMAP_2D_VOXEL_LAYER_H_
#define COSTMAP_2D_VOXEL_LAYER_H_

#include <ros/ros.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/observation_buffer.h>
#include <costmap_2d/VoxelGrid.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <laser_geometry/laser_geometry.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include <message_filters/subscriber.h>
#include <dynamic_reconfigure/server.h>
#include <costmap_2d/VoxelPluginConfig.h>
#include <costmap_2d/obstacle_layer.h>
#include <voxel_grid/voxel_grid.h>

namespace costmap_2d
{

/**
 * @class VoxelLayer
 * @brief 三维体素障碍物图层
 * 
 * VoxelLayer 继承自 ObstacleLayer，使用三维体素网格来跟踪障碍物。
 * 
 * 体素网格原理：
 * - 每个 XY 位置对应一个体素列（多个 Z 层）
 * - 每个 Z 层用一个 bit 表示是否被占用
 * - 使用 16 位无符号整数存储，最多支持 16 层 Z
 * - 当某个体素列中被标记的体素数达到 mark_threshold_ 时，认为该位置是障碍物
 * 
 * 优势：
 * - 可以区分真正的障碍物和噪声（需要足够的点才能确认为障碍物）
 * - 可以处理悬空障碍物（如桌子下方可以通过）
 * - 支持高度过滤，忽略过高或过低的点
 */
class VoxelLayer : public ObstacleLayer
{
public:
  /**
   * @brief 默认构造函数
   * 
   * 初始化体素网格，并将父类的 costmap_ 指针设为 NULL。
   * 注意：VoxelLayer 不使用父类 Costmap2D 的 costmap_ 数组，
   * 而是使用自己的 voxel_grid_ 来存储数据。
   */
  VoxelLayer() :
      voxel_grid_(0, 0, 0)
  {
    costmap_ = NULL;  // 父类 Costmap2D 的成员，VoxelLayer 不使用
  }

  /**
   * @brief 析构函数
   */
  virtual ~VoxelLayer();

  /**
   * @brief 初始化图层
   * 
   * 调用父类的初始化方法，然后设置体素相关的参数和发布者。
   */
  virtual void onInitialize();
  
  /**
   * @brief 更新边界
   * 
   * 处理传感器观测数据，更新体素网格和代价地图边界。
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
   * @brief 更新地图原点
   * 
   * 在滚动窗口模式下，移动地图原点并保留重叠区域的数据。
   * 同时移动代价地图和体素网格的数据。
   * 
   * @param new_origin_x 新原点X坐标
   * @param new_origin_y 新原点Y坐标
   */
  void updateOrigin(double new_origin_x, double new_origin_y);
  
  /**
   * @brief 检查是否为离散化地图
   * @return 始终返回 true
   */
  bool isDiscretized()
  {
    return true;
  }
  
  /**
   * @brief 匹配主地图尺寸
   * 
   * 调整体素网格尺寸以匹配主地图。
   */
  virtual void matchSize();
  
  /**
   * @brief 重置图层
   * 
   * 清除所有数据，重新激活图层。
   */
  virtual void reset();


protected:
  /**
   * @brief 设置动态参数重配置
   * 
   * 创建动态参数服务器，用于运行时调整参数。
   * 
   * @param nh ROS 节点句柄
   */
  virtual void setupDynamicReconfigure(ros::NodeHandle& nh);

  /**
   * @brief 重置地图数据
   * 
   * 重置代价地图和体素网格的所有数据。
   */
  virtual void resetMaps();

private:
  /**
   * @brief 动态参数重配置回调
   * 
   * 处理运行时参数变更。
   * 
   * @param config 新的配置
   * @param level 配置变更级别
   */
  void reconfigureCB(costmap_2d::VoxelPluginConfig &config, uint32_t level);
  
  /**
   * @brief 清除非致命障碍物
   * 
   * 清除指定区域内的非致命障碍物，为膨胀做准备。
   * 
   * @param wx 世界坐标X
   * @param wy 世界坐标Y
   * @param w_size_x 窗口宽度
   * @param w_size_y 窗口高度
   * @param clear_no_info 是否清除未知区域
   */
  void clearNonLethal(double wx, double wy, double w_size_x, double w_size_y, bool clear_no_info);
  
  /**
   * @brief 光线追踪清除自由空间
   * 
   * 从传感器原点到观测点进行 3D 光线追踪，清除路径上的体素。
   * 这是 VoxelLayer 的核心方法，用于处理清除观测。
   * 
   * @param clearing_observation 清除观测数据
   * @param min_x 最小X边界（输出参数）
   * @param min_y 最小Y边界（输出参数）
   * @param max_x 最大X边界（输出参数）
   * @param max_y 最大Y边界（输出参数）
   */
  virtual void raytraceFreespace(const costmap_2d::Observation& clearing_observation, double* min_x, double* min_y,
                                 double* max_x, double* max_y);

  dynamic_reconfigure::Server<costmap_2d::VoxelPluginConfig> *voxel_dsrv_;  ///< 动态参数服务器

  bool publish_voxel_;              ///< 是否发布体素网格数据
  ros::Publisher voxel_pub_;        ///< 体素网格发布者
  voxel_grid::VoxelGrid voxel_grid_; ///< 三维体素网格数据结构
  double z_resolution_;             ///< Z方向分辨率
  double origin_z_;                 ///< Z方向原点
  unsigned int unknown_threshold_;  ///< 未知状态阈值
  unsigned int mark_threshold_;     ///< 标记为障碍物的阈值
  unsigned int size_z_;             ///< Z方向体素数量
  ros::Publisher clearing_endpoints_pub_;      ///< 清除端点发布者
  sensor_msgs::PointCloud clearing_endpoints_; ///< 清除端点点云

  /**
   * @brief 世界坐标转体素坐标（浮点版本）
   * 
   * 将世界坐标转换为体素坐标，结果为浮点数。
   * 
   * @param wx 世界坐标X
   * @param wy 世界坐标Y
   * @param wz 世界坐标Z
   * @param mx 体素坐标X（输出）
   * @param my 体素坐标Y（输出）
   * @param mz 体素坐标Z（输出）
   * @return 是否在有效范围内
   */
  inline bool worldToMap3DFloat(double wx, double wy, double wz, double& mx, double& my, double& mz)
  {
    if (wx < origin_x_ || wy < origin_y_ || wz < origin_z_)
      return false;
    mx = ((wx - origin_x_) / resolution_);
    my = ((wy - origin_y_) / resolution_);
    mz = ((wz - origin_z_) / z_resolution_);
    if (mx < size_x_ && my < size_y_ && mz < size_z_)
      return true;

    return false;
  }

  /**
   * @brief 世界坐标转体素坐标（整数版本）
   * 
   * 将世界坐标转换为体素坐标，结果为无符号整数。
   * 
   * @param wx 世界坐标X
   * @param wy 世界坐标Y
   * @param wz 世界坐标Z
   * @param mx 体素坐标X（输出）
   * @param my 体素坐标Y（输出）
   * @param mz 体素坐标Z（输出）
   * @return 是否在有效范围内
   */
  inline bool worldToMap3D(double wx, double wy, double wz, unsigned int& mx, unsigned int& my, unsigned int& mz)
  {
    if (wx < origin_x_ || wy < origin_y_ || wz < origin_z_)
      return false;

    mx = (int)((wx - origin_x_) / resolution_);
    my = (int)((wy - origin_y_) / resolution_);
    mz = (int)((wz - origin_z_) / z_resolution_);

    if (mx < size_x_ && my < size_y_ && mz < size_z_)
      return true;

    return false;
  }

  /**
   * @brief 体素坐标转世界坐标
   * 
   * 将体素坐标转换为世界坐标，返回体素单元的中心点。
   * 
   * @param mx 体素坐标X
   * @param my 体素坐标Y
   * @param mz 体素坐标Z
   * @param wx 世界坐标X（输出）
   * @param wy 世界坐标Y（输出）
   * @param wz 世界坐标Z（输出）
   */
  inline void mapToWorld3D(unsigned int mx, unsigned int my, unsigned int mz, double& wx, double& wy, double& wz)
  {
    // 返回体素单元的中心点
    wx = origin_x_ + (mx + 0.5) * resolution_;
    wy = origin_y_ + (my + 0.5) * resolution_;
    wz = origin_z_ + (mz + 0.5) * z_resolution_;
  }

  /**
   * @brief 计算两点之间的欧氏距离
   * 
   * @param x0 起点X
   * @param y0 起点Y
   * @param z0 起点Z
   * @param x1 终点X
   * @param y1 终点Y
   * @param z1 终点Z
   * @return 欧氏距离
   */
  inline double dist(double x0, double y0, double z0, double x1, double y1, double z1)
  {
    return sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
  }
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_VOXEL_LAYER_H_
