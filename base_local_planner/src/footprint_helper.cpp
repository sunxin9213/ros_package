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

/**
 * @file footprint_helper.cpp
 * @brief 机器人足迹辅助工具实现文件
 *
 * 提供足迹相关的计算功能:
 * - Bresenham算法: 计算两点之间的栅格单元
 * - 填充算法: 计算足迹覆盖的内部栅格单元
 * - 坐标变换: 将世界坐标系的足迹转换为栅格坐标
 */

#include <base_local_planner/footprint_helper.h>

namespace base_local_planner {

/**
 * @brief 默认构造函数
 */
FootprintHelper::FootprintHelper() {
}

/**
 * @brief 析构函数
 */
FootprintHelper::~FootprintHelper() {
}

/**
 * @brief 使用Bresenham算法获取两点之间的栅格单元
 *
 * Bresenham直线算法是一种高效的栅格化算法
 * 用于计算从(x0,y0)到(x1,y1)直线经过的所有栅格单元
 *
 * @param x0 起点x坐标(网格)
 * @param x1 终点x坐标(网格)
 * @param y0 起点y坐标(网格)
 * @param y1 终点y坐标(网格)
 * @param pts 输出: 经过的栅格单元列表
 */
void FootprintHelper::getLineCells(int x0, int x1, int y0, int y1, std::vector<base_local_planner::Position2DInt>& pts) {
  // Bresenham直线算法
  int deltax = abs(x1 - x0);        // x方向差值
  int deltay = abs(y1 - y0);        // y方向差值
  int x = x0;                       // 起点x
  int y = y0;                       // 起点y

  int xinc1, xinc2, yinc1, yinc2;
  int den, num, numadd, numpixels;

  base_local_planner::Position2DInt pt;

  // 确定x方向增量
  if (x1 >= x0)                 // x值递增
  {
    xinc1 = 1;
    xinc2 = 1;
  }
  else                          // x值递减
  {
    xinc1 = -1;
    xinc2 = -1;
  }

  // 确定y方向增量
  if (y1 >= y0)                 // y值递增
  {
    yinc1 = 1;
    yinc2 = 1;
  }
  else                          // y值递减
  {
    yinc1 = -1;
    yinc2 = -1;
  }

  // 选择主方向
  if (deltax >= deltay)         // x方向为主方向
  {
    xinc1 = 0;                  // 分子小于分母时x不变
    yinc2 = 0;                  // 每次迭代y不变
    den = deltax;
    num = deltax / 2;
    numadd = deltay;
    numpixels = deltax;         // x方向像素数多于y方向
  }
  else                          // y方向为主方向
  {
    xinc2 = 0;                  // 每次迭代x不变
    yinc1 = 0;                  // 分子小于分母时y不变
    den = deltay;
    num = deltay / 2;
    numadd = deltax;
    numpixels = deltay;         // y方向像素数多于x方向
  }

  // 绘制直线上的所有像素点
  for (int curpixel = 0; curpixel <= numpixels; curpixel++)
  {
    pt.x = x;
    pt.y = y;
    pts.push_back(pt);

    num += numadd;
    if (num >= den)
    {
      num -= den;
      x += xinc1;
      y += yinc1;
    }
    x += xinc2;
    y += yinc2;
  }
}


/**
 * @brief 填充足迹内部区域
 *
 * 使用扫描线算法填充多边形内部的栅格单元
 *
 * @param footprint 输入/输出: 足迹轮廓点，填充后包含轮廓+内部点
 */
void FootprintHelper::getFillCells(std::vector<base_local_planner::Position2DInt>& footprint){
  //quick bubble sort to sort pts by x
  base_local_planner::Position2DInt swap, pt;
  unsigned int i = 0;
  while (i < footprint.size() - 1) {
    if (footprint[i].x > footprint[i + 1].x) {
      swap = footprint[i];
      footprint[i] = footprint[i + 1];
      footprint[i + 1] = swap;
      if(i > 0) {
        --i;
      }
    } else {
      ++i;
    }
  }

  i = 0;
  base_local_planner::Position2DInt min_pt;
  base_local_planner::Position2DInt max_pt;
  unsigned int min_x = footprint[0].x;
  unsigned int max_x = footprint[footprint.size() -1].x;
  //walk through each column and mark cells inside the footprint
  for (unsigned int x = min_x; x <= max_x; ++x) {
    if (i >= footprint.size() - 1) {
      break;
    }
    if (footprint[i].y < footprint[i + 1].y) {
      min_pt = footprint[i];
      max_pt = footprint[i + 1];
    } else {
      min_pt = footprint[i + 1];
      max_pt = footprint[i];
    }

    i += 2;
    while (i < footprint.size() && footprint[i].x == x) {
      if(footprint[i].y < min_pt.y) {
        min_pt = footprint[i];
      } else if(footprint[i].y > max_pt.y) {
        max_pt = footprint[i];
      }
      ++i;
    }

    //loop though cells in the column
    for (unsigned int y = min_pt.y; y < max_pt.y; ++y) {
      pt.x = x;
      pt.y = y;
      footprint.push_back(pt);
    }
  }
}

/**
 * @brief 获取指定位置处的足迹覆盖的栅格单元
 *
 * 将机器人的足迹(世界坐标)转换为代价地图的栅格坐标
 * 可以选择只获取轮廓边或同时填充内部区域
 *
 * @param pos 机器人位置 [x, y, theta]
 * @param footprint_spec 机器人足迹规格(世界坐标系)
 * @param costmap 代价地图引用
 * @param fill 是否填充内部区域
 * @return 足迹覆盖的栅格单元列表
 */
std::vector<base_local_planner::Position2DInt> FootprintHelper::getFootprintCells(
    Eigen::Vector3f pos,
    std::vector<geometry_msgs::Point> footprint_spec,
    const costmap_2d::Costmap2D& costmap,
    bool fill){
  double x_i = pos[0];
  double y_i = pos[1];
  double theta_i = pos[2];
  std::vector<base_local_planner::Position2DInt> footprint_cells;

  //if we have no footprint... do nothing
  if (footprint_spec.size() <= 1) {
    unsigned int mx, my;
    if (costmap.worldToMap(x_i, y_i, mx, my)) {
      Position2DInt center;
      center.x = mx;
      center.y = my;
      footprint_cells.push_back(center);
    }
    return footprint_cells;
  }

  //pre-compute cos and sin values
  double cos_th = cos(theta_i);
  double sin_th = sin(theta_i);
  double new_x, new_y;
  unsigned int x0, y0, x1, y1;
  unsigned int last_index = footprint_spec.size() - 1;

  for (unsigned int i = 0; i < last_index; ++i) {
    //find the cell coordinates of the first segment point
    new_x = x_i + (footprint_spec[i].x * cos_th - footprint_spec[i].y * sin_th);
    new_y = y_i + (footprint_spec[i].x * sin_th + footprint_spec[i].y * cos_th);
    if(!costmap.worldToMap(new_x, new_y, x0, y0)) {
      return footprint_cells;
    }

    //find the cell coordinates of the second segment point
    new_x = x_i + (footprint_spec[i + 1].x * cos_th - footprint_spec[i + 1].y * sin_th);
    new_y = y_i + (footprint_spec[i + 1].x * sin_th + footprint_spec[i + 1].y * cos_th);
    if (!costmap.worldToMap(new_x, new_y, x1, y1)) {
      return footprint_cells;
    }

    getLineCells(x0, x1, y0, y1, footprint_cells);
  }

  //we need to close the loop, so we also have to raytrace from the last pt to first pt
  new_x = x_i + (footprint_spec[last_index].x * cos_th - footprint_spec[last_index].y * sin_th);
  new_y = y_i + (footprint_spec[last_index].x * sin_th + footprint_spec[last_index].y * cos_th);
  if (!costmap.worldToMap(new_x, new_y, x0, y0)) {
    return footprint_cells;
  }
  new_x = x_i + (footprint_spec[0].x * cos_th - footprint_spec[0].y * sin_th);
  new_y = y_i + (footprint_spec[0].x * sin_th + footprint_spec[0].y * cos_th);
  if(!costmap.worldToMap(new_x, new_y, x1, y1)) {
    return footprint_cells;
  }

  getLineCells(x0, x1, y0, y1, footprint_cells);

  // 如果需要填充内部区域
  if(fill) {
    getFillCells(footprint_cells);
  }

  return footprint_cells;
}

} /* namespace base_local_planner */
