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
#ifndef TRAJECTORY_ROLLOUT_MAP_CELL_H_
#define TRAJECTORY_ROLLOUT_MAP_CELL_H_

#include <base_local_planner/trajectory_inc.h>

namespace base_local_planner {

  /**
   * @class MapCell
   * @brief 地图单元格类
   *
   * 表示代价地图/局部代价地图中的一个单元格
   * 存储用于轨迹评分的路径距离和目标距离信息
   *
   * 成员变量说明:
   * - cx, cy: 单元格在网格地图中的坐标
   * - target_dist: 到规划路径的距离
   * - target_mark: 标记是否为目标点(用于计算路径/目标距离)
   * - within_robot: 标记是否在机器人足迹范围内
   */
  class MapCell{
    public:
      /**
       * @brief 默认构造函数
       *
       * 初始化:
       * - cx, cy = 0 (网格坐标)
       * - target_dist = DBL_MAX (到目标的距离,初始为最大值表示未计算)
       * - target_mark = false (未标记为目标点)
       * - within_robot = false (不在机器人足迹内)
       */
      MapCell();

      /**
       * @brief 拷贝构造函数
       * @param mc 要拷贝的MapCell
       */
      MapCell(const MapCell& mc);

      unsigned int cx, cy; ///< @brief 单元格在网格地图中的坐标

      double target_dist; ///< @brief 到规划路径的距离

      bool target_mark; ///< @brief 标记(用于计算路径/目标距离)

      bool within_robot; ///< @brief 标记是否在机器人足迹范围内
  };
};

#endif
