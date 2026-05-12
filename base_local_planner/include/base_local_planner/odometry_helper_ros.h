/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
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
 * Author: TKruse
 *********************************************************************/

#ifndef ODOMETRY_HELPER_ROS2_H_
#define ODOMETRY_HELPER_ROS2_H_

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <boost/thread.hpp>
#include <geometry_msgs/PoseStamped.h>

namespace base_local_planner {

/**
 * @class OdometryHelperRos
 * @brief 里程计辅助工具类
 *
 * 用于获取机器人的里程计数据
 * 订阅odometry话题并提供当前速度和位置信息
 */
class OdometryHelperRos {
public:

  /**
   * @brief 构造函数
   *
   * @param odom_topic 里程计话题名称
   *        如果为空字符串(默认),则不订阅任何话题
   */
  OdometryHelperRos(std::string odom_topic = "");
  
  /**
   * @brief 析构函数
   */
  ~OdometryHelperRos() {}

  /**
   * @brief 里程计数据回调函数
   *
   * @param msg 里程计消息
   */
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);

  /**
   * @brief 获取当前里程计数据
   *
   * @param base_odom 输出:里程计数据
   */
  void getOdom(nav_msgs::Odometry& base_odom);

  /**
   * @brief 获取机器人当前速度
   *
   * @param robot_vel 输出:机器人速度(位姿形式)
   */
  void getRobotVel(geometry_msgs::PoseStamped& robot_vel);

  /**
   * @brief 设置里程计话题
   *
   * 覆盖构造函数中设置的话题
   * 如果提供空字符串,则取消订阅
   *
   * @param odom_topic 新的里程计话题名称
   */
  void setOdomTopic(std::string odom_topic);

  /**
   * @brief 获取当前里程计话题名称
   * @return 话题名称
   */
  std::string getOdomTopic() const { return odom_topic_; }

private:
  std::string odom_topic_; ///< 里程计话题名称

  ros::Subscriber odom_sub_; ///< 里程计订阅者
  nav_msgs::Odometry base_odom_; ///< 里程计数据缓存
  boost::mutex odom_mutex_; ///< 里程计数据互斥锁
  std::string frame_id_; ///< 关联的TF坐标系ID
};

} /* namespace base_local_planner */
#define CHUNKY 1
#endif /* ODOMETRY_HELPER_ROS2_H_ */
