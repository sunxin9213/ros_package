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
 *         David V. Lu!!
 *********************************************************************/
#ifndef COSTMAP_2D_COSTMAP_2D_ROS_H_
#define COSTMAP_2D_COSTMAP_2D_ROS_H_

#include <costmap_2d/layered_costmap.h>
#include <costmap_2d/layer.h>
#include <costmap_2d/costmap_2d_publisher.h>
#include <costmap_2d/Costmap2DConfig.h>
#include <costmap_2d/footprint.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/PolygonStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <dynamic_reconfigure/server.h>
#include <pluginlib/class_loader.hpp>
#include <tf2/LinearMath/Transform.h>

class SuperValue : public XmlRpc::XmlRpcValue
{
public:
  void setStruct(XmlRpc::XmlRpcValue::ValueStruct* a)
  {
    _type = TypeStruct;
    _value.asStruct = new XmlRpc::XmlRpcValue::ValueStruct(*a);
  }
  void setArray(XmlRpc::XmlRpcValue::ValueArray* a)
  {
    _type = TypeArray;
    _value.asArray = new std::vector<XmlRpc::XmlRpcValue>(*a);
  }
};

namespace costmap_2d
{

/**
 * @class Costmap2DROS
 * @brief 代价地图ROS封装类 - 代价地图的ROS接口
 *
 * 这是代价地图的ROS包装器,提供了完整的ROS接口:
 * - 订阅传感器话题(PointCloud/LaserScan)
 * - 处理动态重配置
 * - 发布代价地图可视化
 * - 管理TF变换
 *
 * 使用方式:
 * 1. 创建Costmap2DROS对象,传入名称和TF缓冲
 * 2. 调用start()开始接收传感器数据
 * 3. 通过getCostmap()获取代价地图数据
 * 4. 通过getRobotPose()获取机器人位置
 *
 * 典型工作流程:
 * - 构造函数: 初始化LayeredCostmap,加载参数
 * - start(): 订阅传感器话题,开始更新
 * - updateMap(): 周期性更新各层,合并到主地图
 * - getCostmap(): 获取合并后的代价地图
 */
class Costmap2DROS
{
public:
  /**
   * @brief 构造函数
   *
   * 初始化代价地图ROS封装,包括:
   * - 创建LayeredCostmap
   * - 加载参数
   * - 准备传感器订阅(但不立即订阅)
   *
   * @param name 代价地图的名称(用于参数命名空间)
   * @param tf TF2变换缓冲引用,用于查询坐标系变换
   */
  Costmap2DROS(const std::string &name, tf2_ros::Buffer& tf);
  
  /**
   * @brief 析构函数
   */
  ~Costmap2DROS();

  /**
   * @brief 启动代价地图
   *
   * 开始:
   * - 订阅传感器话题
   * - 启动更新定时器
   * - 激活所有层
   *
   * 可以在stop()或pause()之后调用以重新启动
   */
  void start();

  /**
   * @brief 停止代价地图
   *
   * 停止:
   * - 取消订阅传感器话题
   * - 停止更新定时器
   * - 停用所有层
   */
  void stop();

  /**
   * @brief 暂停代价地图更新
   *
   * 暂停与stop的区别:
   * - 传感器数据仍然会接收
   * - 但不执行updateMap()
   * - 节省CPU但保持数据接收
   */
  void pause();

  /**
   * @brief 恢复代价地图更新
   *
   * 在pause()之后调用,恢复正常的更新循环
   */
  void resume();

  /**
   * @brief 手动触发地图更新
   *
   * 立即调用layered_costmap_->updateMap(),
   * 通常由定时器周期性调用
   */
  void updateMap();

  /**
   * @brief 重置所有层
   *
   * 调用每个层的reset()方法,
   * 清空各层数据并重新初始化
   */
  void resetLayers();

  /**
   * @brief 检查代价地图是否为最新
   * @return true表示地图是最新的
   *
   * 等价于getLayeredCostmap()->isCurrent()
   */
  bool isCurrent()
    {
      return layered_costmap_->isCurrent();
    }

  /**
   * @brief 获取机器人在代价地图全局坐标系下的位姿
   *
   * 通过TF查询,获取机器人当前的位置和朝向。
   * 使用transform_tolerance_容忍TF延迟。
   *
   * @param global_pose 输出参数,机器人在全局坐标系下的位姿
   * @return true表示成功获取,false表示获取失败(如TF超时)
   */
  bool getRobotPose(geometry_msgs::PoseStamped& global_pose) const;

  /**
   * @brief 获取代价地图名称
   * @return 代价地图的名称字符串
   */
  std::string getName() const
    {
      return name_;
    }

  /**
   * @brief 获取TF变换容差
   * @return 容差时间(秒)
   *
   * 允许的TF数据延迟时间。
   * 如果TF数据比这个时间新,则认为数据有效。
   */
  double getTransformTolerance() const
    {
      return transform_tolerance_;
    }

  /**
   * @brief 获取主代价地图指针
   * @return 指向合并后代价地图的指针
   *
   * 返回的是所有层合并后的主代价地图。
   * 等价于getLayeredCostmap()->getCostmap()
   */
  Costmap2D* getCostmap()
    {
      return layered_costmap_->getCostmap();
    }

  /**
   * @brief 获取全局参考坐标系
   * @return 全局坐标系名称(如"map")
   */
  std::string getGlobalFrameID()
    {
      return global_frame_;
    }

  /**
   * @brief 获取机器人基坐标系
   * @return 机器人基坐标系名称(如"base_link")
     */
  std::string getBaseFrameID()
    {
      return robot_base_frame_;
    }
    
  /**
   * @brief 获取分层代价地图
   * @return 指向LayeredCostmap的指针
   */
  LayeredCostmap* getLayeredCostmap()
    {
      return layered_costmap_;
    }

  /**
   * @brief 获取机器人足迹(Polygon格式)
   * @return 足迹多边形
   *
   * 返回包含padding的足迹,用于可视化
   */
  geometry_msgs::Polygon getRobotFootprintPolygon()
  {
    return costmap_2d::toPolygon(padded_footprint_);
  }

  /**
   * @brief 获取机器人足迹(带padding)
   * @return 足迹顶点向量
   *
   * 这是经过padding处理的足迹,
   * 用于碰撞检测和代价计算。
   *
   * padding大小由footprint_padding参数设置
   */
  std::vector<geometry_msgs::Point> getRobotFootprint()
  {
    return padded_footprint_;
  }

  /**
   * @brief 获取原始足迹(不带padding)
   * @return 原始足迹顶点向量
   *
   * 这是从参数服务器加载的原始足迹,
   * 未经过任何padding处理
   */
  std::vector<geometry_msgs::Point> getUnpaddedRobotFootprint()
  {
    return unpadded_footprint_;
  }

  /**
   * @brief  Build the oriented footprint of the robot at the robot's current pose
   * @param  oriented_footprint Will be filled with the points in the oriented footprint of the robot
   */
  void getOrientedFootprint(std::vector<geometry_msgs::Point>& oriented_footprint) const;

  /** @brief Set the footprint of the robot to be the given set of
   * points, padded by footprint_padding.
   *
   * Should be a convex polygon, though this is not enforced.
   *
   * First expands the given polygon by footprint_padding_ and then
   * sets padded_footprint_ and calls
   * layered_costmap_->setFootprint().  Also saves the unpadded
   * footprint, which is available from
   * getUnpaddedRobotFootprint(). */
  void setUnpaddedRobotFootprint(const std::vector<geometry_msgs::Point>& points);

  /** @brief Set the footprint of the robot to be the given polygon,
   * padded by footprint_padding.
   *
   * Should be a convex polygon, though this is not enforced.
   *
   * First expands the given polygon by footprint_padding_ and then
   * sets padded_footprint_ and calls
   * layered_costmap_->setFootprint().  Also saves the unpadded
   * footprint, which is available from
   * getUnpaddedRobotFootprint(). */
  void setUnpaddedRobotFootprintPolygon(const geometry_msgs::Polygon& footprint);

protected:
  LayeredCostmap* layered_costmap_;
  std::string name_;
  tf2_ros::Buffer& tf_;  ///< @brief Used for transforming point clouds
  std::string global_frame_;  ///< @brief The global frame for the costmap
  std::string robot_base_frame_;  ///< @brief The frame_id of the robot base
  double transform_tolerance_;  ///< timeout before transform errors

private:
  /** @brief Set the footprint from the new_config object.
   *
   * If the values of footprint and robot_radius are the same in
   * new_config and old_config, nothing is changed. */
  void readFootprintFromConfig(const costmap_2d::Costmap2DConfig &new_config,
                               const costmap_2d::Costmap2DConfig &old_config);

  void loadOldParameters(ros::NodeHandle& nh);
  void warnForOldParameters(ros::NodeHandle& nh);
  void checkOldParam(ros::NodeHandle& nh, const std::string &param_name);
  void copyParentParameters(const std::string& plugin_name, const std::string& plugin_type, ros::NodeHandle& nh);
  void reconfigureCB(costmap_2d::Costmap2DConfig &config, uint32_t level);
  void movementCB(const ros::TimerEvent &event);
  void mapUpdateLoop(double frequency);
  bool map_update_thread_shutdown_;
  bool stop_updates_, initialized_, stopped_, robot_stopped_;
  boost::thread* map_update_thread_;  ///< @brief A thread for updating the map
  ros::Timer timer_;
  ros::Time last_publish_;
  ros::Duration publish_cycle;
  pluginlib::ClassLoader<Layer> plugin_loader_;
  geometry_msgs::PoseStamped old_pose_;
  Costmap2DPublisher* publisher_;
  dynamic_reconfigure::Server<costmap_2d::Costmap2DConfig> *dsrv_;

  boost::recursive_mutex configuration_mutex_;

  ros::Subscriber footprint_sub_;
  ros::Publisher footprint_pub_;
  std::vector<geometry_msgs::Point> unpadded_footprint_;
  std::vector<geometry_msgs::Point> padded_footprint_;
  float footprint_padding_;
  costmap_2d::Costmap2DConfig old_config_;
};
// class Costmap2DROS
}  // namespace costmap_2d

#endif  // COSTMAP_2D_COSTMAP_2D_ROS_H
