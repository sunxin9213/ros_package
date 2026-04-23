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
#ifndef TRAJECTORY_ROLLOUT_COSTMAP_MODEL_
#define TRAJECTORY_ROLLOUT_COSTMAP_MODEL_

#include <base_local_planner/world_model.h>  // 世界模型基类
// For obstacle data access
#include <costmap_2d/costmap_2d.h>       // 代价地图

namespace base_local_planner {

/**
 * @class CostmapModel
 * @brief 代价地图模型 - 基于栅格的碰撞检测实现
 *
 * CostmapModel继承自WorldModel接口,提供基于代价地图的碰撞检测功能。
 * 它将机器人的足迹多边形光栅化到代价地图网格上,检查是否有障碍物。
 *
 * 碰撞检测原理:
 * - 将机器人足迹(凸多边形)映射到代价地图栅格
 * - 检查足迹覆盖的所有栅格是否有障碍物
 * - 返回碰撞代价(正值表示安全,负值表示有碰撞)
 *
 * 返回值说明:
 * - 正值: 安全,数值表示距离障碍物的远近
 * - -1: 足迹覆盖了致命障碍物(LETHAL_OBSTACLE)
 * - -2: 足迹覆盖了未知区域(NO_INFORMATION)
 * - -3: 足迹部分或全部在地图外
 */
class CostmapModel : public WorldModel {
    public:
      /**
       * @brief 构造函数
       * @param costmap 用于碰撞检测的代价地图引用
       */
      CostmapModel(const costmap_2d::Costmap2D& costmap);

      /**
       * @brief 析构函数
       */
      virtual ~CostmapModel(){}
      
      // 使用基类的footprintCost声明
      using WorldModel::footprintCost;

      /**
       * @brief 检查机器人足迹是否有碰撞
       *
       * 将机器人的凸多边形足迹光栅化到代价地图,
       * 检查足迹覆盖的区域是否有障碍物。
       *
       * @param position 机器人位置(世界坐标)
       * @param footprint 机器人足迹(凸多边形顶点列表,世界坐标)
       * @param inscribed_radius 机器人内切圆半径
       * @param circumscribed_radius 机器人外接圆半径
       * @return 正值表示安全,负值表示碰撞
       */
      virtual double footprintCost(const geometry_msgs::Point& position, const std::vector<geometry_msgs::Point>& footprint,
          double inscribed_radius, double circumscribed_radius);

      /**
       * @brief 检查线段是否有碰撞
       *
       * 使用Bresenham算法将线段光栅化,
       * 检查线段经过的每个栅格是否有障碍物。
       *
       * @param x0 起点X坐标(栅格)
       * @param y0 起点Y坐标(栅格)
       * @param x1 终点X坐标(栅格)
       * @param y1 终点Y坐标(栅格)
       * @return 正值表示安全,负值表示碰撞
       */
      double lineCost(int x0, int x1, int y0, int y1) const;

      /**
       * @brief 检查单个点的代价
       *
       * @param x 点X坐标(栅格)
       * @param y 点Y坐标(栅格)
       * @return 该点的代价值(正值安全,负值碰撞)
       */
      double pointCost(int x, int y) const;

    private:
      const costmap_2d::Costmap2D& costmap_;  //!< 代价地图引用,用于访问障碍物信息

  };
};
#endif
