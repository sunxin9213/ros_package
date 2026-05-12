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
 * @file world_model.h
 * @brief 世界模型抽象基类头文件
 *
 * 定义了轨迹控制器与世界模型交互的抽象接口
 * 具体的碰撞检测实现由子类(如CostmapModel, PointGrid, VoxelGrid)完成
 */

#ifndef TRAJECTORY_ROLLOUT_WORLD_MODEL_H_
#define TRAJECTORY_ROLLOUT_WORLD_MODEL_H_

#include <vector>
#include <costmap_2d/observation.h>
#include <costmap_2d/footprint.h>
#include <geometry_msgs/Point.h>
#include <base_local_planner/planar_laser_scan.h>

namespace base_local_planner {

/**
 * @class WorldModel
 * @brief 世界模型抽象基类
 *
 * 这是一个抽象接口类，定义了轨迹控制器与世界模型交互的方法
 * 具体的实现由子类完成，常见的实现包括:
 * - CostmapModel: 基于代价地图的碰撞检测
 * - PointGrid: 基于点云栅格的碰撞检测
 * - VoxelGrid: 基于体素栅格的碰撞检测
 *
 * 主要功能:
 * - 检查机器人在指定位置时，其足迹是否与障碍物冲突
 * - 计算机器人通过某位置的安全性代价
 */
class WorldModel{
  public:
    /**
     * @brief 纯虚函数 - 检查足迹代价
     *
     * 子类需要实现此方法，检查机器人在给定位置和姿态下
     * 其足迹是否与障碍物冲突
     *
     * @param position 机器人在世界坐标系中的位置
     * @param footprint 机器人的足迹规格(世界坐标系中的点序列)
     * @param inscribed_radius 机器人内切圆半径
     * @param circumscribed_radius 机器人外接圆半径
     * @return 返回值说明:
     *   - 正值: 足迹完全在自由空间中的代价值
     *   - -1: 足迹覆盖了至少一个 lethal obstacle (致命障碍物) 单元格
     *   - -2: 足迹覆盖了至少一个 no-information (无信息) 单元格
     *   - -3: 足迹部分或完全在地图外
     */
    virtual double footprintCost(const geometry_msgs::Point& position, const std::vector<geometry_msgs::Point>& footprint,
        double inscribed_radius, double circumscribed_radius) = 0;

    /**
     * @brief 带姿态参数的足迹代价检查
     *
     * 这是一个便捷函数，内部会:
     * 1. 根据theta角度旋转足迹点
     * 2. 如果未提供inscribed_radius和circumscribed_radius，自动计算
     * 3. 调用纯虚函数footprintCost进行实际检查
     *
     * @param x 机器人x坐标(世界坐标系)
     * @param y 机器人y坐标(世界坐标系)
     * @param theta 机器人航向角(弧度)
     * @param footprint_spec 机器人足迹规格(未旋转的基准坐标)
     * @param inscribed_radius 内切圆半径(默认0则自动计算)
     * @param circumscribed_radius 外接圆半径(默认0则自动计算)
     * @return 足迹代价(正值表示可通行，负值表示不可通行)
     */
    double footprintCost(double x, double y, double theta, const std::vector<geometry_msgs::Point>& footprint_spec, double inscribed_radius = 0.0, double circumscribed_radius=0.0){

      // 计算旋转矩阵
      double cos_th = cos(theta);
      double sin_th = sin(theta);
      
      // 旋转后的足迹点
      std::vector<geometry_msgs::Point> oriented_footprint;
      for(unsigned int i = 0; i < footprint_spec.size(); ++i){
        geometry_msgs::Point new_pt;
        // 2D旋转公式
        new_pt.x = x + (footprint_spec[i].x * cos_th - footprint_spec[i].y * sin_th);
        new_pt.y = y + (footprint_spec[i].x * sin_th + footprint_spec[i].y * cos_th);
        oriented_footprint.push_back(new_pt);
      }

      // 机器人中心位置
      geometry_msgs::Point robot_position;
      robot_position.x = x;
      robot_position.y = y;

      // 如果未提供半径，则自动计算
      if(inscribed_radius==0.0){
        costmap_2d::calculateMinAndMaxDistances(footprint_spec, inscribed_radius, circumscribed_radius);
      }

      // 调用纯虚函数进行检查
      return footprintCost(robot_position, oriented_footprint, inscribed_radius, circumscribed_radius);
    }

    /**
     * @brief 重载版本 - 添加extra参数的足迹代价检查
     *
     * 这是一个便捷重载，内部直接调用主版本的footprintCost
     * extra参数保留用于未来扩展(如额外安全距离)
     *
     * @param position 机器人位置
     * @param footprint 足迹点序列
     * @param inscribed_radius 内切圆半径
     * @param circumscribed_radius 外接圆半径
     * @param extra 额外参数(当前未使用)
     * @return 足迹代价
     */
    double footprintCost(const geometry_msgs::Point& position, const std::vector<geometry_msgs::Point>& footprint,
        double inscribed_radius, double circumscribed_radius, double extra) {
      return footprintCost(position, footprint, inscribed_radius, circumscribed_radius);
    }

    /**
     * @brief 虚析构函数
     */
    virtual ~WorldModel(){}

  protected:
    /**
     * @brief 保护构造函数
     *
     * 防止直接实例化WorldModel，必须通过子类使用
     */
    WorldModel(){}
};

};
#endif
