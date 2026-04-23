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
 * Author: David V. Lu!!
 *********************************************************************/
#ifndef COSTMAP_2D_LAYER_H_
#define COSTMAP_2D_LAYER_H_

#include <costmap_2d/costmap_2d.h>      // 二维代价地图
#include <costmap_2d/layered_costmap.h> // 分层代价地图
#include <string>                        // 字符串
#include <tf2_ros/buffer.h>             // TF2变换缓冲

namespace costmap_2d
{
class LayeredCostmap;

/**
 * @class Layer
 * @brief 代价地图层基类 - 所有代价地图层的抽象基类
 *
 * Layer类是代价地图插件系统的基础,定义了层的接口。
 * 具体的层(如StaticLayer、ObstacleLayer、InflationLayer)都继承自此类。
 *
 * 设计理念(来自IROS 2014论文"Layered Costmaps for Context-Sensitive Navigation"):
 * - 每个层独立维护自己的数据
 * - 层可以扩展更新边界(bounds)
 * - 层只在边界区域内更新代价
 * - 最终合并到主代价地图
 *
 * 典型的层更新流程:
 * 1. LayeredCostmap调用各层的updateBounds(),让层报告需要更新的区域
 * 2. LayeredCostmap合并所有层的边界
 * 3. LayeredCostmap调用各层的updateCosts(),在边界内更新代价
 */
class Layer
{
public:
  /**
   * @brief 构造函数
   */
  Layer();

  /**
   * @brief 初始化图层
   *
   * 每个具体的层实现需要重写此方法,在其中:
   * - 保存父代价地图指针
   * - 加载配置参数
   * - 订阅传感器话题
   * - 创建发布者
   *
   * @param parent 指向LayeredCostmap的指针
   * @param name 层的名称(用于参数命名空间)
   * @param tf TF2变换缓冲指针
   */
  void initialize(LayeredCostmap* parent, std::string name, tf2_ros::Buffer *tf);

  /**
   * @brief 更新边界 - 告诉主地图需要更新哪些区域
   *
   * 这是插件模式的核心方法之一。
   * 每个层可以根据自己的数据,扩展需要更新的区域。
   *
   * 例如:
   * - ObstacleLayer: 根据传感器检测范围扩展边界
   * - InflationLayer: 根据膨胀距离扩展边界
   *
   * @param robot_x 机器人X位置(全局坐标系)
   * @param robot_y 机器人Y位置(全局坐标系)
   * @param robot_yaw 机器人偏航角
   * @param min_x 最小X边界(输入/输出,层可以扩展此值)
   * @param min_y 最小Y边界(输入/输出)
   * @param max_x 最大X边界(输入/输出)
   * @param max_y 最大Y边界(输入/输出)
   *
   * @note 这是一个虚函数,具体层需要重写实现
   * @note 论文参考: "Layered Costmaps for Context-Sensitive Navigation", Lu et al., IROS 2014
   */
  virtual void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y,
                            double* max_x, double* max_y) {}

  /**
   * @brief 更新代价 - 在边界区域内更新代价地图
   *
   * 在updateBounds()确定的边界内,执行实际的代价更新操作。
   *
   * 例如:
   * - ObstacleLayer: 将传感器数据转换为障碍物代价
   * - InflationLayer: 对障碍物进行膨胀处理
   *
   * @param master_grid 主代价地图的引用
   * @param min_i 最小X索引(边界内)
   * @param min_j 最小Y索引(边界内)
   * @param max_i 最大X索引(边界内)
   * @param max_j 最大Y索引(边界内)
   *
   * @note 这是一个虚函数,具体层需要重写实现
   */
  virtual void updateCosts(Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j) {}

  /**
   * @brief 停用图层
   *
   * 停止发布者,节省计算资源。
   * 可以在不需要更新时调用。
   */
  virtual void deactivate() {}

  /**
   * @brief 激活图层
   *
   * 重新启动发布者。
   * 在deactivate()之后调用以恢复功能。
   */
  virtual void activate() {}

  /**
   * @brief 重置图层
   *
   * 清空图层数据,恢复到初始状态。
   */
  virtual void reset() {}

  virtual ~Layer() {}

  /**
   * @brief Check to make sure all the data in the layer is up to date.
   *        If the layer is not up to date, then it may be unsafe to
   *        plan using the data from this layer, and the planner may
   *        need to know.
   *
   *        A layer's current state should be managed by the protected
   *        variable current_.
   * @return Whether the data in the layer is up to date.
   */
  bool isCurrent() const
  {
    return current_;
  }

  /** @brief Implement this to make this layer match the size of the parent costmap. */
  virtual void matchSize() {}

  std::string getName() const
  {
    return name_;
  }

  /** @brief Convenience function for layered_costmap_->getFootprint(). */
  const std::vector<geometry_msgs::Point>& getFootprint() const;

  /** @brief LayeredCostmap calls this whenever the footprint there
   * changes (via LayeredCostmap::setFootprint()).  Override to be
   * notified of changes to the robot's footprint. */
  virtual void onFootprintChanged() {}

protected:
  /** @brief This is called at the end of initialize().  Override to
   * implement subclass-specific initialization.
   *
   * tf_, name_, and layered_costmap_ will all be set already when this is called. */
  virtual void onInitialize() {}

  LayeredCostmap* layered_costmap_;
  bool current_;
  bool enabled_;  ///< Currently this var is managed by subclasses. TODO: make this managed by this class and/or container class.
  std::string name_;
  tf2_ros::Buffer *tf_;

private:
  std::vector<geometry_msgs::Point> footprint_spec_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_LAYER_H_
