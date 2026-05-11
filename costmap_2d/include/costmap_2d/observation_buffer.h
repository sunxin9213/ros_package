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
 *********************************************************************/
/**
 * @file observation_buffer.h
 * @brief 观测缓冲区头文件 - 用于管理传感器点云数据的缓冲区
 *
 * 该类负责:
 * 1. 接收传感器发布的点云数据
 * 2. 将点云数据变换到目标坐标系
 * 3. 存储和管理历史观测数据
 * 4. 处理过期的观测数据
 */

#ifndef COSTMAP_2D_OBSERVATION_BUFFER_H_
#define COSTMAP_2D_OBSERVATION_BUFFER_H_

#include <vector>
#include <list>
#include <string>
#include <ros/time.h>
#include <costmap_2d/observation.h>
#include <tf2_ros/buffer.h>

#include <sensor_msgs/PointCloud2.h>

// Thread support - 线程支持，用于在回调中安全访问数据
#include <boost/thread.hpp>

namespace costmap_2d
{

/**
 * @class ObservationBuffer
 * @brief 观测缓冲区类 - 接收传感器点云、变换坐标系并存储
 *
 * 主要功能:
 * - 接收来自传感器的点云数据
 * - 使用tf2将点云变换到全局坐标系
 * - 维护一个观测列表，可设置观测保留时间
 * - 线程安全，可在ROS回调中安全使用
 *
 * 使用场景:
 * - 在costmap_2d中存储障碍物观测数据
 * - 用于障碍物层和体素层获取传感器数据
 */
class ObservationBuffer
{
public:
  /**
   * @brief 构造观测缓冲区
   * @param topic_name 观测数据的话题名称，用于错误和警告信息的标识
   * @param observation_keep_time 观测数据保留时间(秒)，0表示只保留最新的一条
   * @param expected_update_rate 期望的更新频率(秒)，0表示无限制
   * @param min_obstacle_height 障碍物的最小高度，低于此高度的點将被忽略
   * @param max_obstacle_height 障碍物的最大高度，高于此高度的點将被忽略
   * @param obstacle_range 传感器插入障碍物的信任范围
   * @param raytrace_range 传感器用于射线追踪(清除空间)的信任范围
   * @param tf2_buffer tf2缓冲区的引用，用于坐标变换
   * @param global_frame 点云要变换到的目标全局坐标系
   * @param sensor_frame 传感器的坐标系，可以为空(将从消息中读取)
   * @param tf_tolerance 设置新全局坐标系时等待变换可用的超时时间
   */
  ObservationBuffer(std::string topic_name, double observation_keep_time, double expected_update_rate,
                    double min_obstacle_height, double max_obstacle_height, double obstacle_range,
                    double raytrace_range, tf2_ros::Buffer& tf2_buffer, std::string global_frame,
                    std::string sensor_frame, double tf_tolerance);

  /**
   * @brief 析构函数 - 清理资源
   */
  ~ObservationBuffer();

  /**
   * @brief 设置观测缓冲区的全局坐标系
   *
   * 将所有当前缓存的观测数据变换到新的全局坐标系
   * 注意: 这个操作会遍历所有已存储的观测并进行坐标变换
   *
   * @param new_global_frame 新的全局坐标系名称
   * @return true 变换成功, false 变换失败(通常是tf变换不可用)
   */
  bool setGlobalFrame(const std::string new_global_frame);

  /**
   * @brief 将点云变换到全局坐标系并加入缓冲区
   *
   * 执行以下操作:
   * 1. 创建一个新的Observation对象
   * 2. 获取传感器原点位置并变换到全局坐标系
   * 3. 将整个点云变换到全局坐标系
   * 4. 根据高度阈值过滤点云(只保留min_obstacle_height到max_obstacle_height之间的点)
   * 5. 将处理后的点云添加到观测列表前端
   * 6. 清除过期的观测数据
   *
   * @param cloud 要缓冲的点云数据
   * @note 注意: 调用者需要确保tf变换可用
   */
  void bufferCloud(const sensor_msgs::PointCloud2& cloud);

  /**
   * @brief 获取所有当前观测数据的副本
   *
   * 将当前缓冲区中的所有观测数据复制到传入的vector中
   * 同时会清除过期的观测数据
   *
   * @param observations 用于存储观测数据的vector引用
   */
  void getObservations(std::vector<Observation>& observations);

  /**
   * @brief 检查观测缓冲区是否按预期频率更新
   *
   * @return true 如果正在按预期频率更新, false 如果超过预期更新时间未更新
   */
  bool isCurrent() const;

  /**
   * @brief 锁定观测缓冲区
   *
   * 用于在多线程环境中保护共享数据的访问
   * 调用此函数后必须调用unlock()解锁
   */
  inline void lock()
  {
    lock_.lock();
  }

  /**
   * @brief 解锁观测缓冲区
   *
   * 与lock()配合使用，释放锁以便其他线程访问
   */
  inline void unlock()
  {
    lock_.unlock();
  }

  /**
   * @brief 重置最后更新时间戳
   *
   * 将last_updated_设置为当前时间
   * 通常用于手动标记缓冲区为最新状态
   */
  void resetLastUpdated();

 private:
  /**
   * @brief 清除缓冲区中的过期观测数据
   *
   * 根据observation_keep_time_判断观测是否过期:
   * - 如果observation_keep_time_为0，只保留最新的一条观测
   * - 否则删除所有超过保留时间的观测及其之后的所有观测
   */
  void purgeStaleObservations();

  tf2_ros::Buffer& tf2_buffer_;        ///< @brief tf2缓冲区引用，用于坐标变换
  const ros::Duration observation_keep_time_;  ///< @brief 观测数据保留时间
  const ros::Duration expected_update_rate_;    ///< @brief 期望的更新频率
  ros::Time last_updated_;              ///< @brief 最后更新时间戳
  std::string global_frame_;            ///< @brief 全局坐标系名称
  std::string sensor_frame_;            ///< @brief 传感器坐标系名称
  std::list<Observation> observation_list_;  ///< @brief 观测数据列表(按时间排序)
  std::string topic_name_;              ///< @brief 话题名称，用于日志标识
  double min_obstacle_height_, max_obstacle_height_;  ///< @brief 障碍物高度过滤范围
  boost::recursive_mutex lock_;         ///< @brief 递归互斥锁，用于线程安全访问
  double obstacle_range_, raytrace_range_;  ///< @brief 障碍物范围和射线追踪范围
  double tf_tolerance_;                 ///< @brief tf变换容差时间
};
}  // namespace costmap_2d
#endif  // COSTMAP_2D_OBSERVATION_BUFFER_H_
