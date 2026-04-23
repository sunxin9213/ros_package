/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2009, Willow Garage, Inc.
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
#ifndef DWA_LOCAL_PLANNER_DWA_PLANNER_H_
#define DWA_LOCAL_PLANNER_DWA_PLANNER_H_

/**
 * @file dwa_planner.h
 * @brief DWA局部规划器的核心头文件
 *
 * 本文件定义了DWAPlanner类，实现了基于动态窗口法(Dynamic Window Approach)的局部路径规划
 * DWA算法的核心思想是在机器人当前状态(位置和速度)下，根据运动学约束采样多组速度，
 * 对每组速度模拟出相应的轨迹，并使用代价函数评估这些轨迹，选择代价最低的轨迹执行。
 */

#include <vector>
#include <Eigen/Core>


#include <dwa_local_planner/DWAPlannerConfig.h>

//for creating a local cost grid
#include <base_local_planner/map_grid_visualizer.h>

//for obstacle data access
#include <costmap_2d/costmap_2d.h>

#include <base_local_planner/trajectory.h>
#include <base_local_planner/local_planner_limits.h>
#include <base_local_planner/local_planner_util.h>
#include <base_local_planner/simple_trajectory_generator.h>

#include <base_local_planner/oscillation_cost_function.h>
#include <base_local_planner/map_grid_cost_function.h>
#include <base_local_planner/obstacle_cost_function.h>
#include <base_local_planner/twirling_cost_function.h>
#include <base_local_planner/simple_scored_sampling_planner.h>

#include <nav_msgs/Path.h>

namespace dwa_local_planner {
  /**
   * @class DWAPlanner
   * @brief 使用动态窗口法(DWA)的局部路径规划器类
   *
   * DWAPlanner是DWA局部规划器的核心实现类，负责：
   * - 生成速度采样并模拟轨迹
   * - 使用多个代价函数评估轨迹
   * - 选择最优轨迹并输出速度命令
   *
   * DWA算法的主要步骤：
   * 1. 根据机器人的最大速度、加速度等约束，计算可用的速度空间(动态窗口)
   * 2. 在速度空间中采样多组线速度和角速度
   * 3. 对每组速度模拟出机器人在未来一段时间内的运动轨迹
   * 4. 使用代价函数评估每条轨迹的优劣(考虑障碍物、路径跟随、目标朝向等因素)
   * 5. 选择代价最低的轨迹，将其对应的速度作为输出命令发送给机器人
   */
  class DWAPlanner {
    public:
      /**
       * @brief 构造函数 - 初始化DWA规划器
       * @param name 规划器的名称，用于获取参数
       * @param planner_util 本地规划工具类，提供costmap和全局规划等接口
       *
       * 构造函数主要完成以下工作：
       * - 初始化代价函数(障碍物代价、路径代价、目标代价等)
       * - 设置轨迹生成器
       * - 配置评分规划器
       * - 从参数服务器加载配置参数
       */
      DWAPlanner(std::string name, base_local_planner::LocalPlannerUtil *planner_util);

      /**
       * @brief 重新配置规划器参数
       * @param cfg 动态配置对象，包含所有可调参数
       *
       * 当通过dynamic_reconfigure修改参数时调用此函数，
       * 可以在线调整DWA规划器的各种参数，如采样数量、仿真时间、代价权重等
       */
      void reconfigure(DWAPlannerConfig &cfg);

      /**
       * @brief 检查给定位置/速度对对应的轨迹是否合法
       * @param pos 机器人的当前位置 (x, y, theta)
       * @param vel 机器人的当前速度 (v_x, v_y, v_theta)
       * @param vel_samples 要检查的速度样本
       * @return 轨迹合法返回true，否则返回false
       *
       * 此函数用于验证特定速度是否能产生合法的运动轨迹，
       * 主要检查轨迹是否会与障碍物碰撞
       */
      bool checkTrajectory(
          const Eigen::Vector3f pos,
          const Eigen::Vector3f vel,
          const Eigen::Vector3f vel_samples);

      /**
       * @brief 给定机器人当前的位置和速度，找到最佳执行轨迹
       * @param global_pose 机器人的当前位置和姿态
       * @param global_vel 机器人的当前速度
       * @param drive_velocities 将要发送给机器人底盘的速度命令
       * @return 返回得分最高的轨迹。cost >= 0 表示轨迹合法可执行
       *
       * 这是DWA规划器的核心函数，执行以下步骤：
       * 1. 初始化轨迹生成器，传入当前位置、速度、目标等信息
       * 2. 使用评分采样规划器生成并评估所有候选轨迹
       * 3. 返回得分最高的轨迹及其对应的速度命令
       */
      base_local_planner::Trajectory findBestPath(
          const geometry_msgs::PoseStamped& global_pose,
          const geometry_msgs::PoseStamped& global_vel,
          geometry_msgs::PoseStamped& drive_velocities);

      /**
       * @brief 在规划前更新代价函数
       * @param global_pose 机器人当前的位姿
       * @param new_plan 新的全局规划路径
       * @param footprint_spec 机器人的足迹形状
       *
       * 此函数更新各个代价函数的输入：
       * - 障碍物代价函数：更新机器人的足迹形状
       * - 路径代价函数：更新全局规划路径用于计算路径跟随代价
       * - 目标代价函数：更新目标点用于计算朝向目标代价
       * - 对齐代价函数：根据机器人位置调整全局规划用于计算对齐代价
       */
      void updatePlanAndLocalCosts(const geometry_msgs::PoseStamped& global_pose,
          const std::vector<geometry_msgs::PoseStamped>& new_plan,
          const std::vector<geometry_msgs::Point>& footprint_spec);

      /**
       * @brief 获取局部规划器的运行周期
       * @return 仿真时间周期(秒)
       *
       * 该周期用于计算DWA中的动态窗口，即在当前速度下
       * 机器人能在该周期内达到的最大和最小速度
       */
      double getSimPeriod() { return sim_period_; }

      /**
       * @brief 计算地图网格单元的各分量代价和总代价
       * @param cx 地图网格的x坐标
       * @param cy 地图网格的y坐标
       * @param path_cost 输出：路径距离分量代价
       * @param goal_cost 输出：目标距离分量代价
       * @param occ_cost 输出：地图的栅格值(障碍物代价)
       * @param total_cost 输出：综合考虑缩放参数后的总代价
       * @return 如果该单元格可通行(机器人可以移动到该位置)返回true，否则返回false
       *
       * 总代价计算公式：
       * total_cost = path_distance_bias_ * path_cost + goal_distance_bias_ * goal_cost + occdist_scale_ * occ_cost
       */
      bool getCellCosts(int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost);

      /**
       * @brief 设置新的全局规划路径并重置状态
       * @param orig_global_plan 全局规划路径
       * @return 设置成功返回true
       *
       * 当move_base发送新的全局规划时调用此函数，
       * 同时会重置振荡标志
       */
      bool setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan);

    private:

      /** @brief 本地规划工具类指针，提供costmap和规划接口 */
      base_local_planner::LocalPlannerUtil *planner_util_;

      /** @brief 停止时间缓冲 - 机器人提前多长时间开始准备停止(秒) */
      double stop_time_buffer_;
      
      /** @brief 路径跟随代价权重系数 */
      double path_distance_bias_;
      /** @brief 目标朝向代价权重系数 */
      double goal_distance_bias_;
      /** @brief 障碍物距离代价权重系数 */
      double occdist_scale_;
      
      /** @brief 速度采样数量 [vx_samples, vy_samples, vtheta_samples] */
      Eigen::Vector3f vsamples_;

      /** @brief 仿真时间周期 - 用于计算DWA动态窗口的秒数 */
      double sim_period_;
      
      /** @brief 存储最终计算出的最优轨迹 */
      base_local_planner::Trajectory result_traj_;

      /** @brief 前向点距离 - 用于计算目标前方某点的距离 */
      double forward_point_distance_;

      /** @brief 全局规划路径的副本 */
      std::vector<geometry_msgs::PoseStamped> global_plan_;

      /** @brief 配置互斥锁 - 防止配置在运行过程中被修改 */
      boost::mutex configuration_mutex_;
      
      /** @brief 坐标系ID */
      std::string frame_id_;
      
      /** @brief 轨迹点云发布者 - 用于可视化所有采样的轨迹 */
      ros::Publisher traj_cloud_pub_;
      
      /** @brief 是否发布代价网格点云 */
      bool publish_cost_grid_pc_;
      /** @brief 是否发布轨迹点云 */
      bool publish_traj_pc_;

      /** @brief 作弊因子 - 用于调整对齐代价的灵敏度 */
      double cheat_factor_;

      /** @brief 地图网格可视化器 - 用于输出代价函数产生的势场 */
      base_local_planner::MapGridVisualizer map_viz_;

      // 代价函数和生成器的详细说明请参见构造函数
      /** @brief 轨迹生成器 - 根据速度采样生成候选轨迹 */
      base_local_planner::SimpleTrajectoryGenerator generator_;
      /** @brief 振荡代价函数 - 惩罚来回摆动的运动 */
      base_local_planner::OscillationCostFunction oscillation_costs_;
      /** @brief 障碍物代价函数 - 惩罚与障碍物碰撞的轨迹 */
      base_local_planner::ObstacleCostFunction obstacle_costs_;
      /** @brief 路径代价函数 - 惩罚偏离全局路径的轨迹 */
      base_local_planner::MapGridCostFunction path_costs_;
      /** @brief 目标代价函数 - 惩罚远离目标的轨迹 */
      base_local_planner::MapGridCostFunction goal_costs_;
      /** @brief 前向目标代价函数 - 考虑机器人前方目标点的代价 */
      base_local_planner::MapGridCostFunction goal_front_costs_;
      /** @brief 对齐代价函数 - 惩罚机器人朝向与路径不对齐的情况 */
      base_local_planner::MapGridCostFunction alignment_costs_;
      /** @brief 旋转代价函数 - 惩罚不必要的旋转/扭转运动 */
      base_local_planner::TwirlingCostFunction twirling_costs_;

      /** @brief 评分采样规划器 - 负责生成和评估所有候选轨迹 */
      base_local_planner::SimpleScoredSamplingPlanner scored_sampling_planner_;
  };
};
#endif
