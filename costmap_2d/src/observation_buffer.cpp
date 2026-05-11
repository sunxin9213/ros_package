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
#include <costmap_2d/observation_buffer.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <sensor_msgs/point_cloud2_iterator.h>

using namespace std;
using namespace tf2;

namespace costmap_2d
{

/**
 * @brief 观测缓冲区构造函数
 *
 * 初始化观测缓冲区的所有参数，并将最后更新时间设置为当前时间
 *
 * @param topic_name 观测数据的话题名称
 * @param observation_keep_time 观测数据保留时间
 * @param expected_update_rate 期望的更新频率
 * @param min_obstacle_height 障碍物最小高度
 * @param max_obstacle_height 障碍物最大高度
 * @param obstacle_range 障碍物插入范围
 * @param raytrace_range 射线追踪范围
 * @param tf2_buffer tf2缓冲区引用
 * @param global_frame 全局坐标系
 * @param sensor_frame 传感器坐标系
 * @param tf_tolerance tf变换容差
 */
ObservationBuffer::ObservationBuffer(string topic_name, double observation_keep_time, double expected_update_rate,
                                     double min_obstacle_height, double max_obstacle_height, double obstacle_range,
                                     double raytrace_range, tf2_ros::Buffer& tf2_buffer, string global_frame,
                                     string sensor_frame, double tf_tolerance) :
    tf2_buffer_(tf2_buffer), observation_keep_time_(observation_keep_time), expected_update_rate_(expected_update_rate),
    last_updated_(ros::Time::now()), global_frame_(global_frame), sensor_frame_(sensor_frame), topic_name_(topic_name),
    min_obstacle_height_(min_obstacle_height), max_obstacle_height_(max_obstacle_height),
    obstacle_range_(obstacle_range), raytrace_range_(raytrace_range), tf_tolerance_(tf_tolerance)
{
}

/**
 * @brief 析构函数
 *
 * 由于使用标准容器管理资源，无需额外清理
 */
ObservationBuffer::~ObservationBuffer()
{
}

/**
 * @brief 设置新的全局坐标系
 *
 * 将所有已缓存的观测数据从当前全局坐标系变换到新的全局坐标系
 *
 * @param new_global_frame 新的全局坐标系名称
 * @return true 变换成功, false 变换失败
 *
 * 实现步骤:
 * 1. 检查从旧全局坐标系到新坐标系的tf变换是否可用
 * 2. 遍历所有观测数据:
 *    - 变换观测原点到新坐标系
 *    - 变换点云数据到新坐标系
 * 3. 更新全局坐标系成员变量
 */
bool ObservationBuffer::setGlobalFrame(const std::string new_global_frame)
{
  // 获取当前时间作为变换时间
  ros::Time transform_time = ros::Time::now();
  std::string tf_error;

  // 检查变换是否可用
  geometry_msgs::TransformStamped transformStamped;
  if (!tf2_buffer_.canTransform(new_global_frame, global_frame_, transform_time, ros::Duration(tf_tolerance_), &tf_error))
  {
    ROS_ERROR("Transform between %s and %s with tolerance %.2f failed: %s.", new_global_frame.c_str(),
              global_frame_.c_str(), tf_tolerance_, tf_error.c_str());
    return false;
  }

  // 遍历所有观测数据进行坐标变换
  list<Observation>::iterator obs_it;
  for (obs_it = observation_list_.begin(); obs_it != observation_list_.end(); ++obs_it)
  {
    try
    {
      Observation& obs = *obs_it;

      // 构建观测原点消息
      geometry_msgs::PointStamped origin;
      origin.header.frame_id = global_frame_;
      origin.header.stamp = transform_time;
      origin.point = obs.origin_;

      // 将观测原点变换到新全局坐标系
      tf2_buffer_.transform(origin, origin, new_global_frame);
      obs.origin_ = origin.point;

      // 将点云数据变换到新全局坐标系
      tf2_buffer_.transform(*(obs.cloud_), *(obs.cloud_), new_global_frame);
    }
    catch (TransformException& ex)
    {
      ROS_ERROR("TF Error attempting to transform an observation from %s to %s: %s", global_frame_.c_str(),
                new_global_frame.c_str(), ex.what());
      return false;
    }
  }

  // 更新全局坐标系成员变量
  global_frame_ = new_global_frame;
  return true;
}

/**
 * @brief 将点云添加到观测缓冲区
 *
 * 处理接收到的点云数据:
 * 1. 创建一个新的Observation对象
 * 2. 获取并变换传感器原点位置
 * 3. 将点云变换到全局坐标系
 * 4. 根据高度阈值过滤点
 * 5. 存储处理后的观测数据
 *
 * @param cloud 要缓冲的点云数据(传感器坐标系)
 *
 * 处理流程:
 * - 如果未设置传感器坐标系，则从点云头部获取
 * - 使用tf2将点云从传感器坐标系变换到全局坐标系
 * - 过滤掉高度小于min_obstacle_height或大于max_obstacle_height的點
 * - 设置观测的raytrace_range和obstacle_range参数
 */
void ObservationBuffer::bufferCloud(const sensor_msgs::PointCloud2& cloud)
{
  geometry_msgs::PointStamped global_origin;

  // 在列表前端创建一个新的观测对象
  observation_list_.push_front(Observation());

  // 确定原点坐标系:如果未设置则从点云头部获取
  string origin_frame = sensor_frame_ == "" ? cloud.header.frame_id : sensor_frame_;

  try
  {
    // 获取传感器原点位置(传感器坐标系原点)
    geometry_msgs::PointStamped local_origin;
    local_origin.header.stamp = cloud.header.stamp;
    local_origin.header.frame_id = origin_frame;
    local_origin.point.x = 0;
    local_origin.point.y = 0;
    local_origin.point.z = 0;
    
    // 变换到全局坐标系
    tf2_buffer_.transform(local_origin, global_origin, global_frame_);
    tf2::convert(global_origin.point, observation_list_.front().origin_);

    // 将raytrace范围和障碍物范围传递给观测对象
    observation_list_.front().raytrace_range_ = raytrace_range_;
    observation_list_.front().obstacle_range_ = obstacle_range_;

    sensor_msgs::PointCloud2 global_frame_cloud;

    // 将点云变换到全局坐标系
    tf2_buffer_.transform(cloud, global_frame_cloud, global_frame_);
    global_frame_cloud.header.stamp = cloud.header.stamp;

    // 根据高度阈值过滤点云
    sensor_msgs::PointCloud2& observation_cloud = *(observation_list_.front().cloud_);
    observation_cloud.height = global_frame_cloud.height;
    observation_cloud.width = global_frame_cloud.width;
    observation_cloud.fields = global_frame_cloud.fields;
    observation_cloud.is_bigendian = global_frame_cloud.is_bigendian;
    observation_cloud.point_step = global_frame_cloud.point_step;
    observation_cloud.row_step = global_frame_cloud.row_step;
    observation_cloud.is_dense = global_frame_cloud.is_dense;

    // 预先分配与原始点云相同大小的空间
    unsigned int cloud_size = global_frame_cloud.height*global_frame_cloud.width;
    sensor_msgs::PointCloud2Modifier modifier(observation_cloud);
    modifier.resize(cloud_size);
    unsigned int point_count = 0;

    // 复制符合高度条件的点到观测点云中
    sensor_msgs::PointCloud2Iterator<float> iter_z(global_frame_cloud, "z");
    std::vector<unsigned char>::const_iterator iter_global = global_frame_cloud.data.begin(), iter_global_end = global_frame_cloud.data.end();
    std::vector<unsigned char>::iterator iter_obs = observation_cloud.data.begin();
    for (; iter_global != iter_global_end; ++iter_z, iter_global += global_frame_cloud.point_step)
    {
      // 只保留高度在范围内的点
      if ((*iter_z) <= max_obstacle_height_
          && (*iter_z) >= min_obstacle_height_)
      {
        std::copy(iter_global, iter_global + global_frame_cloud.point_step, iter_obs);
        iter_obs += global_frame_cloud.point_step;
        ++point_count;
      }
    }

    // 调整点云大小为实际保留的点数
    modifier.resize(point_count);
    observation_cloud.header.stamp = cloud.header.stamp;
    observation_cloud.header.frame_id = global_frame_cloud.header.frame_id;
  }
  catch (TransformException& ex)
  {
    // 如果发生异常，移除空观测
    observation_list_.pop_front();
    ROS_ERROR("TF Exception that should never happen for sensor frame: %s, cloud frame: %s, %s", sensor_frame_.c_str(),
              cloud.header.frame_id.c_str(), ex.what());
    return;
  }

  // 更新最后更新时间
  last_updated_ = ros::Time::now();

  // 清除过期观测
  purgeStaleObservations();
}

/**
 * @brief 获取所有观测数据的副本
 *
 * 将当前缓冲区中的所有观测复制到传入的vector中
 * 同时会先清除过期的观测数据
 *
 * @param observations 用于存储观测数据的vector引用(输出参数)
 *
 * @note 返回的是观测数据的副本，而不是引用
 */
void ObservationBuffer::getObservations(vector<Observation>& observations)
{
  // 先清除过期观测
  purgeStaleObservations();

  // 复制所有观测到调用者提供的vector中
  list<Observation>::iterator obs_it;
  for (obs_it = observation_list_.begin(); obs_it != observation_list_.end(); ++obs_it)
  {
    observations.push_back(*obs_it);
  }
}

/**
 * @brief 清除过期的观测数据
 *
 * 根据观测保留时间(observation_keep_time_)判断观测是否过期:
 * - 如果observation_keep_time_为0:只保留最新的一条观测
 * - 否则:删除所有超过保留时间的观测及其之后的所有观测
 *
 * 注意:观测列表是按时间排序的(最新的在前)，所以一旦找到过期的观测，
 * 其后的所有观测也都是过期的
 */
void ObservationBuffer::purgeStaleObservations()
{
  if (!observation_list_.empty())
  {
    list<Observation>::iterator obs_it = observation_list_.begin();
    
    // 如果保留时间为0，只保留最新的一条观测
    if (observation_keep_time_ == ros::Duration(0.0))
    {
      observation_list_.erase(++obs_it, observation_list_.end());
      return;
    }

    // 遍历观测列表，删除过期的观测
    for (obs_it = observation_list_.begin(); obs_it != observation_list_.end(); ++obs_it)
    {
      Observation& obs = *obs_it;
      // 检查观测是否过期，如果是则删除该观测及其后的所有观测
      if ((last_updated_ - obs.cloud_->header.stamp) > observation_keep_time_)
      {
        observation_list_.erase(obs_it, observation_list_.end());
        return;
      }
    }
  }
}

/**
 * @brief 检查观测缓冲区是否按预期频率更新
 *
 * @return true 如果正在按预期频率更新, false 如果超过预期更新时间未更新
 *
 * @note 如果expected_update_rate_为0，始终返回true
 * @note 如果未更新会打印警告日志
 */
bool ObservationBuffer::isCurrent() const
{
  // 如果未设置期望更新频率，认为始终是最新
  if (expected_update_rate_ == ros::Duration(0.0))
    return true;

  // 检查自上次更新经过的时间是否超过期望更新频率
  bool current = (ros::Time::now() - last_updated_).toSec() <= expected_update_rate_.toSec();
  if (!current)
  {
    ROS_WARN(
        "The %s observation buffer has not been updated for %.2f seconds, and it should be updated every %.2f seconds.",
        topic_name_.c_str(), (ros::Time::now() - last_updated_).toSec(), expected_update_rate_.toSec());
  }
  return current;
}

/**
 * @brief 重置最后更新时间戳为当前时间
 *
 * 通常用于手动标记缓冲区为最新状态
 * 例如在初始化完成后或重新启动传感器后调用
 */
void ObservationBuffer::resetLastUpdated()
{
  last_updated_ = ros::Time::now();
}

}  // namespace costmap_2d

