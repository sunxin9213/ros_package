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
 *********************************************************************/
#ifndef COSTMAP_2D_COST_VALUES_H_
#define COSTMAP_2D_COST_VALUES_H_

/**
 * @file cost_values.h
 * @brief 定义代价地图中常用的代价值常量
 *
 * 代价地图使用unsigned char(0-255)来表示每个栅格的代价:
 * - 0表示完全自由的空间
 * - 255表示未知区域或致命障碍物
 * - 之间的值表示不同程度的危险程度
 *
 * 这些常量用于代价地图层之间的运算和判断:
 * - NO_INFORMATION: 未知区域,没有传感器数据覆盖
 * - LETHAL_OBSTACLE: 致命障碍物,机器人绝对不能进入
 * - INSCRIBED_INFLATED_OBSTACLE: 膨胀后的障碍物边界
 * - FREE_SPACE: 自由空间,可以安全通行
 */

namespace costmap_2d
{

/**
 * @brief 未知区域/无信息
 *
 * 表示该区域没有传感器覆盖或数据不可用。
 * 代价值为255,最高代价值。
 * 当代价地图设置为跟踪未知区域时会使用此值。
 */
static const unsigned char NO_INFORMATION = 255;

/**
 * @brief 致命障碍物
 *
 * 表示实际检测到的障碍物,机器人绝对不能进入的区域。
 * 代价值为254,仅次于最高值。
 * 通常由激光雷达等传感器直接检测到的障碍物设置为此值。
 */
static const unsigned char LETHAL_OBSTACLE = 254;

/**
 * @brief 膨胀障碍物(内切)
 *
 * 表示障碍物经过膨胀处理后的边界。
 * 代价值为253。
 * 在inflation_layer中,机器人足迹内切的圆半径范围内的区域
 * 会被设置为这个值,表示机器人虽然可以经过但很危险。
 */
static const unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;

/**
 * @brief 自由空间
 *
 * 表示完全自由的区域,机器人可以安全通行。
 * 代价值为0,是最低的代价值。
 * 通常表示已知的、无障碍的区域。
 */
static const unsigned char FREE_SPACE = 0;

}
#endif  // COSTMAP_2D_COST_VALUES_H_
