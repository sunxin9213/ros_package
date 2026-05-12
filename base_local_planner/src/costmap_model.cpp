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
*   * Neither the name of the Willow Garage nor the names of its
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
 * @file costmap_model.cpp
 * @brief 代价地图模型实现文件
 *
 * 基于代价地图的碰撞检测实现
 * 用于评估机器人在给定位置和姿态下是否与障碍物碰撞
 */

#include <base_local_planner/line_iterator.h>
#include <base_local_planner/costmap_model.h>
#include <costmap_2d/cost_values.h>

using namespace std;
using namespace costmap_2d;

namespace base_local_planner {

/**
 * @brief 构造函数
 * @param ma 代价地图的引用
 */
CostmapModel::CostmapModel(const Costmap2D& ma) : costmap_(ma) {}

/**
 * @brief 计算机器人足迹的代价
 *
 * 检查机器人在给定位置和姿态下，其足迹是否与障碍物冲突
 *
 * @param position 机器人在世界坐标系中的位置
 * @param footprint 机器人的足迹轮廓点序列
 * @param inscribed_radius 机器人内切圆半径
 * @param circumscribed_radius 机器人外接圆半径
 * @return 返回值说明:
 *   - -1.0: 足迹覆盖了至少一个 lethal obstacle (致命障碍物) 单元格
 *   - -2.0: 足迹覆盖了至少一个 no-information (无信息) 单元格
 *   - -3.0: 足迹部分或完全在地图外
 *   - 正值: 可通行空间的代价值 (0-255)
 */
double CostmapModel::footprintCost(const geometry_msgs::Point& position, const std::vector<geometry_msgs::Point>& footprint,
    double inscribed_radius, double circumscribed_radius){
    
    // 用于存储网格坐标
    unsigned int cell_x, cell_y;

    // 获取机器人中心点在代价地图中的网格坐标
    if(!costmap_.worldToMap(position.x, position.y, cell_x, cell_y))
      return -3.0;  // 位置在地图外

    // 如果足迹点少于3个，假设机器人为圆形
    if(footprint.size() < 3){
      unsigned char cost = costmap_.getCost(cell_x, cell_y);
      if(cost == NO_INFORMATION)
        return -2.0;
      if(cost == LETHAL_OBSTACLE || cost == INSCRIBED_INFLATED_OBSTACLE)
        return -1.0;
      return cost;
    }

    // 将足迹栅格化到代价地图网格中
    unsigned int x0, x1, y0, y1;
    double line_cost = 0.0;      // 单条边的代价
    double footprint_cost = 0.0; // 整个足迹的代价

    // 遍历足迹的每条边
    for(unsigned int i = 0; i < footprint.size() - 1; ++i){
      // 获取第一个点的网格坐标
      if(!costmap_.worldToMap(footprint[i].x, footprint[i].y, x0, y0))
        return -3.0;

      // 获取第二个点的网格坐标
      if(!costmap_.worldToMap(footprint[i + 1].x, footprint[i + 1].y, x1, y1))
        return -3.0;

      // 计算这条边的代价
      line_cost = lineCost(x0, x1, y0, y1);
      // 取所有边中的最大代价
      footprint_cost = std::max(line_cost, footprint_cost);

      // 如果这条边碰到障碍物，直接返回（可以立即判定不可通行）
      if(line_cost < 0)
        return line_cost;
    }

    // 还需要连接足迹的第一个点和最后一个点（封闭多边形）
    // 获取最后一个点的网格坐标
    if(!costmap_.worldToMap(footprint.back().x, footprint.back().y, x0, y0))
      return -3.0;

    // 获取第一个点的网格坐标
    if(!costmap_.worldToMap(footprint.front().x, footprint.front().y, x1, y1))
      return -3.0;

    // 计算最后一条边的代价
    line_cost = lineCost(x0, x1, y0, y1);
    footprint_cost = std::max(line_cost, footprint_cost);

    if(line_cost < 0)
      return line_cost;

    // 如果所有边的代价都合法，返回足迹的代价值
    return footprint_cost;
  }

/**
 * @brief 计算射线追踪直线的代价值
 *
 * 从点(x0,y0)到点(x1,y1)画一条直线，
 * 检查直线上的所有点，返回其中最大的代价值
 *
 * @param x0 起点x坐标(网格)
 * @param x1 终点x坐标(网格)
 * @param y0 起点y坐标(网格)
 * @param y1 终点y坐标(网格)
 * @return 直线上所有点的最大代价值，负值表示不可通行
 */
double CostmapModel::lineCost(int x0, int x1, int y0, int y1) const {
    double line_cost = 0.0;
    double point_cost = -1.0;

    // 使用线段迭代器遍历直线上的所有点
    for( LineIterator line( x0, y0, x1, y1 ); line.isValid(); line.advance() )
    {
      // 获取当前点的代价值
      point_cost = pointCost( line.getX(), line.getY() );

      // 如果当前点不可通行，直接返回
      if(point_cost < 0)
        return point_cost;

      // 记录直线上的最大代价值
      if(line_cost < point_cost)
        line_cost = point_cost;
    }

    return line_cost;
  }

/**
 * @brief 计算单个点的代价值
 *
 * 查询代价地图中指定网格单元的代价值
 *
 * @param x 网格x坐标
 * @param y 网格y坐标
 * @return 返回值:
 *   - -2: 该单元格为 NO_INFORMATION (无信息/未知区域)
 *   - -1: 该单元格为 LETHAL_OBSTACLE (致命障碍物)
 *   - 0-255: 该单元格的代价值
 */
double CostmapModel::pointCost(int x, int y) const {
    unsigned char cost = costmap_.getCost(x, y);
    
    // 如果单元格是障碍物，路径无效
    if(cost == NO_INFORMATION)
      return -2;
    if(cost == LETHAL_OBSTACLE)
      return -1;

    return cost;
  }

};
