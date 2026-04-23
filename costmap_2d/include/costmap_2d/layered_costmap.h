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
#ifndef COSTMAP_2D_LAYERED_COSTMAP_H_
#define COSTMAP_2D_LAYERED_COSTMAP_H_

#include <costmap_2d/cost_values.h>    // 代价值常量定义
#include <costmap_2d/layer.h>         // 层基类定义
#include <costmap_2d/costmap_2d.h>    // 二维代价地图
#include <vector>                     // 向量容器
#include <string>                    // 字符串

namespace costmap_2d
{
class Layer;

/**
 * @class LayeredCostmap
 * @brief 分层代价地图 - 管理多个代价地图层的核心类
 *
 * 分层代价地图是costmap_2d的核心设计模式,采用插件式架构:
 * - 主地图(Master Grid): 最终合并后的代价地图
 * - 多个图层(Plugins): 静态层、障碍物层、膨胀层等
 *
 * 每层可以独立更新,最终通过某种规则合并成一个主代价地图。
 * 这种设计允许:
 * - 灵活组合不同功能层
 * - 独立配置每层参数
 * - 便于扩展新的功能层
 *
 * 典型层次结构:
 * 1. StaticLayer: 静态地图(如SLAM构建的地图)
 * 2. ObstacleLayer: 动态障碍物层(激光雷达检测)
 * 3. InflationLayer: 膨胀层(为障碍物增加安全边界)
 */
class LayeredCostmap
{
public:
  /**
   * @brief 构造函数
   *
   * @param global_frame 代价地图的全局参考坐标系(通常为map或odom)
   * @param rolling_window 是否使用滚动窗口模式(跟随机器人移动)
   * @param track_unknown 是否跟踪未知区域(使用NO_INFORMATION作为默认值)
   */
  LayeredCostmap(std::string global_frame, bool rolling_window, bool track_unknown);

  /**
   * @brief 析构函数
   */
  ~LayeredCostmap();

  /**
   * @brief 更新代价地图
   *
   * 调用所有已添加图层的updateBounds和updateCosts方法,
   * 将各层数据合并到主代价地图中。
   *
   * @param robot_x 机器人在全局坐标系下的X位置
   * @param robot_y 机器人在全局坐标系下的Y位置
   * @param robot_yaw 机器人在全局坐标系下的偏航角
   *
   * 更新流程:
   * 1. 清空更新区域边界
   * 2. 依次调用各层的updateBounds,让各层报告需要更新的区域
   * 3. 合并所有层的更新区域
   * 4. 依次调用各层的updateCosts,在边界区域内更新代价
   * 5. 发布更新后的代价地图
   */
  void updateMap(double robot_x, double robot_y, double robot_yaw);

  /**
   * @brief 获取全局参考坐标系ID
   * @return 全局坐标系名称(如"map")
   */
  std::string getGlobalFrameID() const
  {
    return global_frame_;
  }

  /**
   * @brief 调整代价地图大小
   *
   * @param size_x X方向栅格数量
   * @param size_y Y方向栅格数量
   * @param resolution 每个栅格的尺寸(米/栅格)
   * @param origin_x 原点X坐标(地图左下角)
   * @param origin_y 原点Y坐标(地图左下角)
   * @param size_locked 是否锁定地图大小(锁定后不可改变)
   */
  void resizeMap(unsigned int size_x, unsigned int size_y, double resolution, double origin_x, double origin_y,
                 bool size_locked = false);

  /**
   * @brief 获取上次更新操作的边界范围
   *
   * 返回上次updateMap调用中被修改的区域边界,
   * 用于优化发布和可视化。
   *
   * @param minx 最小X坐标(输出)
   * @param miny 最小Y坐标(输出)
   * @param maxx 最大X坐标(输出)
   * @param maxy 最大Y坐标(输出)
   */
  void getUpdatedBounds(double& minx, double& miny, double& maxx, double& maxy)
  {
    minx = minx_;
    miny = miny_;
    maxx = maxx_;
    maxy = maxy_;
  }

  /**
   * @brief 检查代价地图是否为最新
   * @return true表示地图是最新的,false表示需要更新
   */
  bool isCurrent();

  /**
   * @brief 获取主代价地图指针
   * @return 指向主Costmap2D对象的指针
   *
   * 注意: 返回的是内部主地图的引用,不要delete
   */
  Costmap2D* getCostmap()
  {
    return &costmap_;
  }

  /**
   * @brief 检查是否为滚动窗口模式
   * @return true表示滚动窗口模式
   *
   * 滚动窗口模式下,地图会跟随机器人移动,
   * 机器人始终保持在地图中心附近。
   */
  bool isRolling()
  {
    return rolling_window_;
  }

  /**
   * @brief 检查是否跟踪未知区域
   * @return true表示跟踪未知区域
   *
   * 当默认值为NO_INFORMATION(255)时表示跟踪未知区域
   */
  bool isTrackingUnknown()
  {
    return costmap_.getDefaultValue() == costmap_2d::NO_INFORMATION;
  }

  /**
   * @brief 获取所有图层插件的列表
   * @return 指向图层指针向量的指针
   */
  std::vector<boost::shared_ptr<Layer> >* getPlugins()
  {
    return &plugins_;
  }

  /**
   * @brief 添加图层插件
   *
   * @param plugin 指向Layer对象的智能指针
   *
   * 典型用法:
   * - addPlugin(boost::make_shared<StaticLayer>());
   * - addPlugin(boost::make_shared<ObstacleLayer>());
   * - addPlugin(boost::make_shared<InflationLayer>());
   */
  void addPlugin(boost::shared_ptr<Layer> plugin)
  {
    plugins_.push_back(plugin);
  }

  /**
   * @brief 检查地图大小是否被锁定
   * @return true表示大小已锁定
   */
  bool isSizeLocked()
  {
    return size_locked_;
  }

  /**
   * @brief 获取更新边界(以栅格为单位)
   *
   * 返回上次更新区域的边界索引,
   * 用于确定需要处理的栅格范围。
   *
   * @param x0 最小X索引
   * @param xn 最大X索引
   * @param y0 最小Y索引
   * @param yn 最大Y索引
   */
  void getBounds(unsigned int* x0, unsigned int* xn, unsigned int* y0, unsigned int* yn)
  {
    *x0 = bx0_;
    *xn = bxn_;
    *y0 = by0_;
    *yn = byn_;
  }

  /**
   * @brief 检查是否已初始化
   * @return true表示已初始化
   */
  bool isInitialized()
  {
      return initialized_;
  }

  /**
   * @brief 设置机器人足迹
   *
   * 更新机器人足迹多边形,并计算机器人的:
   * - 外接圆半径(circumscribed_radius): 完全包围足迹的最小圆
   * - 内切圆半径(inscribed_radius): 完全在足迹内的最大圆
   *
   * 这些半径用于:
   * - 膨胀层计算膨胀距离
   * - 碰撞检测
   *
   * @param footprint_spec 机器人足迹顶点列表(相对于机器人中心)
   */
  void setFootprint(const std::vector<geometry_msgs::Point>& footprint_spec);

  /**
   * @brief 获取当前机器人足迹
   * @return 机器人足迹顶点列表
   */
  const std::vector<geometry_msgs::Point>& getFootprint() { return footprint_; }

  /**
   * @brief 获取外接圆半径
   *
   * 外接圆: 能完全包围机器人足迹的最小圆。
   * 用于膨胀层计算膨胀距离,确保机器人不会碰到膨胀后的障碍。
   *
   * @return 外接圆半径(米)
   *
   * @see setFootprint()
   */
  double getCircumscribedRadius() { return circumscribed_radius_; }

  /**
   * @brief 获取内切圆半径
   *
   * 内切圆: 完全在机器人足迹内的最大圆。
   * 用于判断机器人是否在狭窄通道中。
   *
   * @return 内切圆半径(米)
   *
   * @see setFootprint()
   */
  double getInscribedRadius() { return inscribed_radius_; }

private:
  Costmap2D costmap_;                    //!< 主代价地图(合并各层后的结果)
  std::string global_frame_;             //!< 全局参考坐标系ID

  bool rolling_window_;                   //!< 是否使用滚动窗口模式

  bool current_;                          //!< 标记代价地图是否为最新
  double minx_, miny_, maxx_, maxy_;     //!< 上次更新的边界(世界坐标)
  unsigned int bx0_, bxn_, by0_, byn_;    //!< 上次更新的边界(栅格坐标)

  std::vector<boost::shared_ptr<Layer> > plugins_;  //!< 图层插件列表

  bool initialized_;                     //!< 是否已初始化
  bool size_locked_;                     //!< 是否锁定地图大小
  double circumscribed_radius_;          //!< 机器人外接圆半径
  double inscribed_radius_;              //!< 机器人内切圆半径
  std::vector<geometry_msgs::Point> footprint_;  //!< 机器人足迹顶点
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D_LAYERED_COSTMAP_H_
