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
 * @file trajectory.cpp
 * @brief 轨迹类实现文件
 *
 * Trajectory类用于存储机器人的一条运动轨迹
 * 包含轨迹的速度信息、时间间隔、以及轨迹上各点的位姿
 */

#include <base_local_planner/trajectory.h>

namespace base_local_planner {

/**
 * @brief 默认构造函数
 *
 * 初始化轨迹为:
 * - 线速度 xv_ = 0
 * - 角速度 yv_ = 0
 * - 角速度 thetav_ = 0
 * - 代价值 cost_ = -1 (表示未评估)
 */
Trajectory::Trajectory()
  : xv_(0.0), yv_(0.0), thetav_(0.0), cost_(-1.0)
{
}

/**
 * @brief 带参构造函数
 *
 * @param xv 线速度 x方向分量 (m/s)
 * @param yv 线速度 y方向分量 (m/s) - 对于差分驱动机器人通常为0
 * @param thetav 角速度 (rad/s)
 * @param time_delta 时间间隔 (s) - 模拟的时间步长
 * @param num_pts 轨迹点的数量
 */
Trajectory::Trajectory(double xv, double yv, double thetav, double time_delta, unsigned int num_pts)
  : xv_(xv), yv_(yv), thetav_(thetav), cost_(-1.0), time_delta_(time_delta), x_pts_(num_pts), y_pts_(num_pts), th_pts_(num_pts)
{
}

/**
 * @brief 获取指定索引处的轨迹点
 *
 * @param index 轨迹点索引
 * @param x 输出: x坐标 (世界坐标系)
 * @param y 输出: y坐标 (世界坐标系)
 * @param th 输出: 航向角 (弧度)
 */
void Trajectory::getPoint(unsigned int index, double& x, double& y, double& th) const {
  x = x_pts_[index];
  y = y_pts_[index];
  th = th_pts_[index];
}

/**
 * @brief 设置指定索引处的轨迹点
 *
 * @param index 轨迹点索引
 * @param x x坐标
 * @param y y坐标
 * @param th 航向角
 */
void Trajectory::setPoint(unsigned int index, double x, double y, double th){
  x_pts_[index] = x;
  y_pts_[index] = y;
  th_pts_[index] = th;
}

/**
 * @brief 在轨迹末尾添加一个轨迹点
 *
 * @param x x坐标
 * @param y y坐标
 * @param th 航向角
 *
 * @note 与setPoint不同，addPoint会动态增长轨迹长度
 */
void Trajectory::addPoint(double x, double y, double th){
  x_pts_.push_back(x);
  y_pts_.push_back(y);
  th_pts_.push_back(th);
}

/**
 * @brief 清空所有轨迹点
 *
 * 重置轨迹长度为零，准备生成新的轨迹
 */
void Trajectory::resetPoints(){
  x_pts_.clear();
  y_pts_.clear();
  th_pts_.clear();
}

/**
 * @brief 获取轨迹的终点
 *
 * @param x 输出: 终点x坐标
 * @param y 输出: 终点y坐标
 * @param th 输出: 终点航向角
 */
void Trajectory::getEndpoint(double& x, double& y, double& th) const {
  x = x_pts_.back();
  y = y_pts_.back();
  th = th_pts_.back();
}

/**
 * @brief 获取轨迹点的数量
 *
 * @return 轨迹中包含的点数
 */
unsigned int Trajectory::getPointsSize() const {
  return x_pts_.size();
}

};
