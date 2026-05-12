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
#ifndef TRAJECTORY_ROLLOUT_TRAJECTORY_H_
#define TRAJECTORY_ROLLOUT_TRAJECTORY_H_

#include <vector>

namespace base_local_planner {

  /**
   * @class Trajectory
   * @brief 机器人运动轨迹类
   *
   * 存储由给定的x、y、theta速度生成的轨迹
   * 用于局部路径规划器中评估候选轨迹
   *
   * 轨迹包含:
   * - 速度信息: xv_(x方向线速度), yv_(y方向线速度), thetav_(角速度)
   * - 轨迹代价: cost_ (轨迹评分,越高越好)
   * - 时间间隔: time_delta_ (相邻轨迹点的时间差)
   * - 轨迹点序列: x_pts_, y_pts_, th_pts_
   */
  class Trajectory {
    public:
      /**
       * @brief 默认构造函数
       *
       * 初始化轨迹为:
       * - 线速度 xv_ = 0, yv_ = 0
       * - 角速度 thetav_ = 0
       * - 代价值 cost_ = -1 (表示未评估)
       */
      Trajectory();

      /**
       * @brief 带参构造函数
       *
       * @param xv x方向线速度 (m/s)
       * @param yv y方向线速度 (m/s) - 对于差分驱动机器人通常为0
       * @param thetav 角速度 (rad/s)
       * @param time_delta 时间间隔 (s) - 模拟的时间步长
       * @param num_pts 轨迹点的预期数量
       */
      Trajectory(double xv, double yv, double thetav, double time_delta, unsigned int num_pts);

      double xv_, yv_, thetav_; ///< @brief 轨迹的x、y方向线速度和角速度

      double cost_; ///< @brief 轨迹的代价值/评分

      double time_delta_; ///< @brief 相邻轨迹点之间的时间间隔

      /**
       * @brief 获取指定索引处的轨迹点
       *
       * @param index 轨迹点索引
       * @param x 输出: x坐标
       * @param y 输出: y坐标
       * @param th 输出: 航向角
       */
      void getPoint(unsigned int index, double& x, double& y, double& th) const;

      /**
       * @brief 设置指定索引处的轨迹点
       *
       * @param index 轨迹点索引
       * @param x x坐标
       * @param y y坐标
       * @param th 航向角
       */
      void setPoint(unsigned int index, double x, double y, double th);

      /**
       * @brief 在轨迹末尾添加一个轨迹点
       *
       * @param x x坐标
       * @param y y坐标
       * @param th 航向角
       *
       * @note 与setPoint不同，addPoint会动态增长轨迹长度
       */
      void addPoint(double x, double y, double th);

      /**
       * @brief 获取轨迹的终点
       *
       * @param x 输出: 终点x坐标
       * @param y 输出: 终点y坐标
       * @param th 输出: 终点航向角
       */
      void getEndpoint(double& x, double& y, double& th) const;

      /**
       * @brief 清空所有轨迹点
       */
      void resetPoints();

      /**
       * @brief 获取轨迹点的数量
       * @return 轨迹中包含的点数
       */
      unsigned int getPointsSize() const;

    private:
      std::vector<double> x_pts_; ///< @brief 轨迹的x坐标序列
      std::vector<double> y_pts_; ///< @brief 轨迹的y坐标序列
      std::vector<double> th_pts_; ///< @brief 轨迹的航向角序列

  };
};
#endif
