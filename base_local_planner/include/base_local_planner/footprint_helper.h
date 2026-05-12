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

#ifndef FOOTPRINT_HELPER_H_
#define FOOTPRINT_HELPER_H_

#include <vector>

#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/Point.h>
#include <Eigen/Core>
#include <base_local_planner/Position2DInt.h>

namespace base_local_planner {

/**
 * @class FootprintHelper
 * @brief 机器人足迹辅助工具类
 *
 * 提供足迹相关的计算功能:
 * - 获取足迹覆盖的栅格单元
 * - 使用Bresenham算法计算直线经过的栅格
 * - 填充多边形内部区域
 *
 * 主要用于局部路径规划器中的碰撞检测
 */
class FootprintHelper {
public:
  /**
   * @brief 默认构造函数
   */
  FootprintHelper();
  
  /**
   * @brief 析构函数
   */
  virtual ~FootprintHelper();

  /**
   * @brief 获取机器人足迹覆盖的栅格单元
   *
   * 将机器人的足迹(凸多边形)转换为代价地图的栅格坐标
   * 可以选择只获取轮廓边或同时填充内部区域
   *
   * @param pos 机器人位置 [x, y, theta]
   * @param footprint_spec 机器人足迹规格(世界坐标系,未旋转的基准坐标)
   * @param costmap 代价地图引用
   * @param fill true:返回足迹内部所有栅格; false:只返回轮廓边上的栅格
   * @return 足迹覆盖的栅格单元列表
   */
  std::vector<base_local_planner::Position2DInt> getFootprintCells(
      Eigen::Vector3f pos,
      std::vector<geometry_msgs::Point> footprint_spec,
      const costmap_2d::Costmap2D&,
      bool fill);

  /**
   * @brief 使用Bresenham算法获取两点之间的栅格单元
   *
   * Bresenham直线算法是一种高效的栅格化算法
   * 用于计算从(x0,y0)到(x1,y1)直线经过的所有栅格单元
   *
   * @param x0 起点x坐标(栅格)
   * @param x1 终点x坐标(栅格)
   * @param y0 起点y坐标(栅格)
   * @param y1 终点y坐标(栅格)
   * @param pts 输出: 直线经过的栅格单元列表
   */
  void getLineCells(int x0, int x1, int y0, int y1, std::vector<base_local_planner::Position2DInt>& pts);

  /**
   * @brief 填充足迹内部区域
   *
   * 使用扫描线算法填充多边形内部的栅格单元
   * 将轮廓边上的栅格单元列表扩展为包含所有内部单元
   *
   * @param footprint 输入/输出: 轮廓点列表,填充后包含轮廓+内部点
   */
  void getFillCells(std::vector<base_local_planner::Position2DInt>& footprint);
};

} /* namespace base_local_planner */
#endif /* FOOTPRINT_HELPER_H_ */
