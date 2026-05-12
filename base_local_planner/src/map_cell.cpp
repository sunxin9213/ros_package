/*********************************************************************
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
 *********************************************************************/

/**
 * @file map_cell.cpp
 * @brief 地图单元实现文件
 *
 * MapCell表示代价地图中的一个单元格
 * 用于存储路径距离、目标距离等信息
 */

#include <base_local_planner/map_cell.h>

namespace base_local_planner{

/**
 * @brief 默认构造函数
 *
 * 初始化地图单元:
 * - cx, cy: 网格坐标为(0,0)
 * - target_dist: 到目标点的距离设为最大(DBL_MAX，表示未计算)
 * - target_mark: 未标记为目标点
 * - within_robot: 不在机器人足迹内
 */
MapCell::MapCell()
  : cx(0), cy(0),
    target_dist(DBL_MAX),
    target_mark(false),
    within_robot(false)
{}

/**
 * @brief 拷贝构造函数
 *
 * 从另一个MapCell拷贝所有属性
 *
 * @param mc 要拷贝的源MapCell
 */
MapCell::MapCell(const MapCell& mc)
  : cx(mc.cx), cy(mc.cy),
    target_dist(mc.target_dist),
    target_mark(mc.target_mark),
    within_robot(mc.within_robot)
{}

};
