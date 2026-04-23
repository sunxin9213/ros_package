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

/**
 * @file dwa_planner.cpp
 * @brief DWA局部规划器的核心实现文件
 * 
 * 本文件实现了DWAPlanner类的所有成员函数
 * 包含DWA算法的核心逻辑：速度采样、轨迹生成、代价评估、最优选择
 * 
 * DWA (Dynamic Window Approach) 算法概述:
 * 1. 根据机器人运动学约束计算动态窗口(可达速度空间)
 * 2. 在动态窗口内采样多组速度(vx, vy, vtheta)
 * 3. 对每组速度模拟未来一段时间的轨迹
 * 4. 使用代价函数评估每条轨迹
 * 5. 选择代价最低的轨迹输出速度命令
 */

#include <dwa_local_planner/dwa_planner.h>
#include <base_local_planner/goal_functions.h>
#include <cmath>

//for computing path distance
#include <queue>

#include <angles/angles.h>

#include <ros/ros.h>
#include <tf2/utils.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace dwa_local_planner {

  /**
   * @brief 重新配置规划器参数
   * @param config 动态配置对象，包含所有可调参数
   * 
   * 当通过rqt_reconfigure或dynamic_reconfigure修改参数时调用
   * 更新所有代价函数和轨迹生成器的参数
   */
  void DWAPlanner::reconfigure(DWAPlannerConfig &config)
  {
    // 加锁确保配置在运行过程中不会被修改
    boost::mutex::scoped_lock l(configuration_mutex_);

    // 配置轨迹生成器参数
    // sim_time: 仿真时间，模拟未来多长时间的运动
    // sim_granularity: 仿真粒度，轨迹采样点之间的间隔
    // angular_sim_granularity: 角度仿真粒度
    // use_dwa: 是否使用DWA方法
    // sim_period: 仿真周期，与控制器频率相关
    generator_.setParameters(
        config.sim_time,
        config.sim_granularity,
        config.angular_sim_granularity,
        config.use_dwa,
        sim_period_);

    // 获取代价地图分辨率，用于将参数从网格单位转换为米
    double resolution = planner_util_->getCostmap()->getResolution();
    
    // 路径距离代价权重 = 分辨率 × 配置值
    // 将网格数转换为实际距离(米)
    path_distance_bias_ = resolution * config.path_distance_bias;
    // 路径代价和对齐代价使用相同的缩放因子(可以理解为相同权重)
    path_costs_.setScale(path_distance_bias_);
    alignment_costs_.setScale(path_distance_bias_);

    // 目标距离代价权重
    goal_distance_bias_ = resolution * config.goal_distance_bias;
    goal_costs_.setScale(goal_distance_bias_);
    goal_front_costs_.setScale(goal_distance_bias_);

    // 障碍物距离代价权重(距离障碍物越近代价越高)
    occdist_scale_ = config.occdist_scale;
    obstacle_costs_.setScale(occdist_scale_);

    // 停止时间缓冲 - 机器人提前多长时间开始准备停止
    stop_time_buffer_ = config.stop_time_buffer;
    
    // 配置振荡重置距离和角度 - 用于检测和防止机器人来回摆动
    oscillation_costs_.setOscillationResetDist(config.oscillation_reset_dist, config.oscillation_reset_angle);
    
    // 前向点距离 - 用于计算目标前方某点的距离(让机器人朝向目标前方)
    forward_point_distance_ = config.forward_point_distance;
    goal_front_costs_.setXShift(forward_point_distance_);
    alignment_costs_.setXShift(forward_point_distance_);
 
    // 障碍物代价参数 - 由于足迹缩放功能可能变化
    // max_vel_trans: 最大平移速度
    // max_scaling_factor: 最大缩放因子
    // scaling_speed: 开始缩放的速度阈值
    obstacle_costs_.setParams(config.max_vel_trans, config.max_scaling_factor, config.scaling_speed);

    // 旋转/扭转代价权重 - 惩罚不必要的旋转
    twirling_costs_.setScale(config.twirling_scale);

    // 速度采样数量 - 决定搜索空间的密度
    int vx_samp, vy_samp, vth_samp;
    vx_samp = config.vx_samples;    // X方向速度(前进速度)采样数
    vy_samp = config.vy_samples;    // Y方向速度(侧向速度)采样数
    vth_samp = config.vth_samples;  // 角速度采样数
 
    // 确保每个维度至少有一个采样值
    if (vx_samp <= 0) {
      ROS_WARN("X方向没有设置采样数，设置vx_samples为1");
      vx_samp = 1;
      config.vx_samples = vx_samp;
    }
 
    if (vy_samp <= 0) {
      ROS_WARN("Y方向没有设置采样数，设置vy_samples为1");
      vy_samp = 1;
      config.vy_samples = vy_samp;
    }
 
    if (vth_samp <= 0) {
      ROS_WARN("角度方向没有设置采样数，设置vth_samples为1");
      vth_samp = 1;
      config.vth_samples = vth_samp;
    }
 
    // 保存速度采样数量到成员变量
    vsamples_[0] = vx_samp;
    vsamples_[1] = vy_samp;
    vsamples_[2] = vth_samp;
  }

  /**
   * @brief 构造函数 - 初始化DWA规划器
   * @param name 规划器名称，用于获取参数
   * @param planner_util 本地规划工具类
   * 
   * 主要初始化内容：
   * - 初始化所有代价函数
   * - 配置仿真周期
   * - 设置代价函数列表及其顺序
   * - 创建评分规划器
   */
  DWAPlanner::DWAPlanner(std::string name, base_local_planner::LocalPlannerUtil *planner_util) :
      planner_util_(planner_util),
      // 初始化障碍物代价函数，传入代价地图用于碰撞检测
      obstacle_costs_(planner_util->getCostmap()),
      // 初始化路径代价函数，用于评估轨迹与全局路径的偏离程度
      path_costs_(planner_util->getCostmap()),
      // 初始化目标代价函数，最后一个true表示使用wave propagation算法
      goal_costs_(planner_util->getCostmap(), 0.0, 0.0, true),
      // 初始化前向目标代价函数
      goal_front_costs_(planner_util->getCostmap(), 0.0, 0.0, true),
      // 初始化对齐代价函数，用于评估机器人朝向与路径的对齐程度
      alignment_costs_(planner_util->getCostmap())
  {
    ros::NodeHandle private_nh("~/" + name);

    // 前向目标代价和对齐代价不在少数点失败时停止(继续评分)
    goal_front_costs_.setStopOnFailure( false );
    alignment_costs_.setStopOnFailure( false );

    // 尝试从参数服务器获取controller_frequency参数
    // searchParam会向上搜索参数，允许在不同的命名空间设置
    // 如果没有找到则使用默认值
    std::string controller_frequency_param_name;
    if(!private_nh.searchParam("controller_frequency", controller_frequency_param_name)) {
      sim_period_ = 0.05;  // 默认20Hz对应0.05秒
    } else {
      double controller_frequency = 0;
      private_nh.param(controller_frequency_param_name, controller_frequency, 20.0);
      if(controller_frequency > 0) {
        sim_period_ = 1.0 / controller_frequency;
      } else {
        ROS_WARN("controller_frequency小于0，假设为20Hz");
        sim_period_ = 0.05;
      }
    }
    ROS_INFO("仿真周期设置为 %.2f", sim_period_);

    // 重置振荡标志
    oscillation_costs_.resetOscillationFlags();

    // 是否对代价进行求和(否则取最大)
    // true: 将所有代价函数的值相加
    // false: 取所有代价函数中的最大值
    bool sum_scores;
    private_nh.param("sum_scores", sum_scores, false);
    obstacle_costs_.setSumScores(sum_scores);

    // 是否发布代价网格点云用于可视化(RViz中显示)
    private_nh.param("publish_cost_grid_pc", publish_cost_grid_pc_, false);
    // 初始化地图网格可视化器
    map_viz_.initialize(name, planner_util->getGlobalFrame(), 
                       boost::bind(&DWAPlanner::getCellCosts, this, _1, _2, _3, _4, _5, _6));

    // 全局坐标系ID
    private_nh.param("global_frame_id", frame_id_, std::string("odom"));

    // 发布所有采样轨迹的点云用于可视化
    traj_cloud_pub_ = private_nh.advertise<sensor_msgs::PointCloud2>("trajectory_cloud", 1);
    private_nh.param("publish_traj_pc", publish_traj_pc_, false);

    // 设置所有代价函数，按顺序应用
    // 注意：任何返回负值的函数都会中止评分，因此顺序很重要
    // 顺序优化：先排除明显不合法的轨迹，提高效率
    std::vector<base_local_planner::TrajectoryCostFunction*> critics;
    
    // 1. 振荡代价 - 排除来回摆动的运动(返回-1)
    //    如果检测到机器人来回摆动，给予惩罚
    critics.push_back(&oscillation_costs_);
    
    // 2. 障碍物代价 - 排除会撞障碍物的轨迹
    //    碰撞检测：如果轨迹与障碍物相交，返回负值(非法)
    critics.push_back(&obstacle_costs_);
    
    // 3. 前向目标代价 - 偏好让机器人朝向(局部)目标的轨迹
    //    考虑机器人前方一点到目标的距离
    critics.push_back(&goal_front_costs_);
    
    // 4. 对齐代价 - 偏好让机器人鼻子保持在路径上的轨迹
    //    评估机器人朝向与路径切线的对齐程度
    critics.push_back(&alignment_costs_);
    
    // 5. 路径代价 - 偏好沿全局路径的轨迹
    //    基于wave propagation计算到路径的距离
    critics.push_back(&path_costs_);
    
    // 6. 目标代价 - 偏好朝向(局部)目标的轨迹
    //    基于wave propagation计算到目标的距离
    critics.push_back(&goal_costs_);
    
    // 7. 旋转代价 - 可选，偏好不旋转的轨迹
    //    惩罚不必要的旋转/扭转运动
    critics.push_back(&twirling_costs_);

    // 轨迹生成器列表 - 本算法只使用一个生成器
    std::vector<base_local_planner::TrajectorySampleGenerator*> generator_list;
    generator_list.push_back(&generator_);

    // 创建评分采样规划器
    // 该规划器会使用生成器生成候选轨迹，然后用代价函数评分
    scored_sampling_planner_ = base_local_planner::SimpleScoredSamplingPlanner(generator_list, critics);

    // 作弊因子 - 用于调整对齐代价的灵敏度
    // 距离目标较远时使用路径对齐，距离近时忽略对齐
    private_nh.param("cheat_factor", cheat_factor_, 1.0);
  }

  /**
   * @brief 获取地图网格单元的代价(仅用于可视化)
   * @param cx 地图网格x坐标
   * @param cy 地图网格y坐标
   * @param path_cost 输出：路径距离代价(到全局路径的距离)
   * @param goal_cost 输出：目标距离代价(到目标点的距离)
   * @param occ_cost 输出：障碍物代价(代价地图的栅格值)
   * @param total_cost 输出：总代价
   * @return 如果单元格可通行返回true，否则返回false
   */
  bool DWAPlanner::getCellCosts(int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost) {

    // 获取路径代价(到全局路径的距离)
    path_cost = path_costs_.getCellCosts(cx, cy);
    // 获取目标代价(到目标的距离)
    goal_cost = goal_costs_.getCellCosts(cx, cy);
    // 获取障碍物代价(代价地图栅格值)
    occ_cost = planner_util_->getCostmap()->getCost(cx, cy);
    
    // 如果该位置是障碍物或不可达，则不可通行
    // INSCRIBED_INFLATED_OBSTACLE是膨胀障碍物的代价值
    if (path_cost == path_costs_.obstacleCosts() ||
        path_cost == path_costs_.unreachableCellCosts() ||
        occ_cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      return false;
    }

    // 计算总代价 = 各分量代价加权和
    // 路径跟随代价 + 目标朝向代价 + 障碍物避让代价
    total_cost =
        path_distance_bias_ * path_cost +   // 路径权重 × 路径距离
        goal_distance_bias_ * goal_cost +   // 目标权重 × 目标距离
        occdist_scale_ * occ_cost;          // 障碍物权重 × 障碍物代价
    return true;
  }

  /**
   * @brief 设置新的全局规划路径
   * @param orig_global_plan 全局规划路径
   * @return 设置成功返回true
   */
  bool DWAPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped>& orig_global_plan) {
    // 重置振荡标志，因为规划变了需要重新检测摆动
    oscillation_costs_.resetOscillationFlags();
    return planner_util_->setPlan(orig_global_plan);
  }

  /**
   * @brief 检查给定速度样本产生的轨迹是否合法
   * @param pos 机器人位置 (x, y, theta)
   * @param vel 机器人速度 (vx, vy, vtheta)
   * @param vel_samples 要检查的速度样本
   * @return 轨迹合法返回true，否则返回false
   * 
   * 此函数用于其他策略(如LatchedStopRotate)复用障碍物代价函数
   * 生成一条轨迹并评估其代价，如果代价>=0则合法
   */
  bool DWAPlanner::checkTrajectory(
      Eigen::Vector3f pos,
      Eigen::Vector3f vel,
      Eigen::Vector3f vel_samples){
    // 重置振荡标志
    oscillation_costs_.resetOscillationFlags();
    base_local_planner::Trajectory traj;
    
    // 获取目标点
    geometry_msgs::PoseStamped goal_pose = global_plan_.back();
    Eigen::Vector3f goal(goal_pose.pose.position.x, goal_pose.pose.position.y, tf2::getYaw(goal_pose.pose.orientation));
    
    // 获取当前速度/加速度限制
    base_local_planner::LocalPlannerLimits limits = planner_util_->getCurrentLimits();
    
    // 初始化轨迹生成器
    generator_.initialise(pos, vel, goal, &limits, vsamples_);
    
    // 生成给定速度对应的轨迹
    generator_.generateTrajectory(pos, vel, vel_samples, traj);
    
    // 评估轨迹代价，使用-1作为默认代价(低于合法阈值)
    double cost = scored_sampling_planner_.scoreTrajectory(traj, -1);
    
    // 如果代价>=0，轨迹是合法的
    if(cost >= 0) {
      return true;
    }
    ROS_WARN("无效轨迹 %f, %f, %f, 代价: %f", vel_samples[0], vel_samples[1], vel_samples[2], cost);

    return false;
  }


  /**
   * @brief 更新规划路径和局部代价函数
   * @param global_pose 机器人当前位姿
   * @param new_plan 新的全局规划路径
   * @param footprint_spec 机器人足迹(用于碰撞检测)
   * 
   * 更新各个代价函数的输入数据
   */
  void DWAPlanner::updatePlanAndLocalCosts(
      const geometry_msgs::PoseStamped& global_pose,
      const std::vector<geometry_msgs::PoseStamped>& new_plan,
      const std::vector<geometry_msgs::Point>& footprint_spec) {
    // 保存全局规划副本
    global_plan_.resize(new_plan.size());
    for (unsigned int i = 0; i < new_plan.size(); ++i) {
      global_plan_[i] = new_plan[i];
    }

    // 更新障碍物代价函数的足迹
    obstacle_costs_.setFootprint(footprint_spec);

    // 设置路径代价函数的目标姿态(全局规划)
    // 代价函数会计算轨迹到路径的距离
    path_costs_.setTargetPoses(global_plan_);

    // 设置目标代价函数的目标姿态
    goal_costs_.setTargetPoses(global_plan_);

    // 计算到目标的距离平方
    geometry_msgs::PoseStamped goal_pose = global_plan_.back();

    // 提取位置
    Eigen::Vector3f pos(global_pose.pose.position.x, global_pose.pose.position.y, tf2::getYaw(global_pose.pose.orientation));
    double sq_dist =
        (pos[0] - goal_pose.pose.position.x) * (pos[0] - goal_pose.pose.position.x) +
        (pos[1] - goal_pose.pose.position.y) * (pos[1] - goal_pose.pose.position.y);

    // 计算前向目标点
    // 我们希望机器人鼻子被吸引到最终位置(机器人转向目标方向之前)
    // 而不是机器人中心的路径终点
    // 选择机器人转向目标方向后的位置会导致不稳定，特别是机器人需要在终点180度转弯时
    std::vector<geometry_msgs::PoseStamped> front_global_plan = global_plan_;
    double angle_to_goal = atan2(goal_pose.pose.position.y - pos[1], goal_pose.pose.position.x - pos[0]);
    front_global_plan.back().pose.position.x = front_global_plan.back().pose.position.x +
      forward_point_distance_ * cos(angle_to_goal);
    front_global_plan.back().pose.position.y = front_global_plan.back().pose.position.y + forward_point_distance_ *
      sin(angle_to_goal);

    // 设置前向目标代价函数
    goal_front_costs_.setTargetPoses(front_global_plan);
    
    // 保持鼻子在路径上
    // 只有当距离目标较远时才启用对齐代价
    // 接近目标时，保持鼻子靠近任何东西都会导致行为不稳定
    if (sq_dist > forward_point_distance_ * forward_point_distance_ * cheat_factor_) {
      alignment_costs_.setScale(path_distance_bias_);
      alignment_costs_.setTargetPoses(global_plan_);
    } else {
      alignment_costs_.setScale(0.0);
    }
  }


  /**
   * @brief 给定机器人当前状态，找到最佳轨迹
   * @param global_pose 机器人当前位姿
   * @param global_vel 机器人当前速度(来自odometry)
   * @param drive_velocities 输出：速度命令
   * @return 最优轨迹
   * 
   * 这是DWA规划器的核心函数，执行以下步骤：
   * 1. 加锁确保配置不变
   * 2. 提取位置和速度信息
   * 3. 初始化轨迹生成器
   * 4. 生成并评估所有候选轨迹
   * 5. 发布可视化数据(可选)
   * 6. 更新振荡标志
   * 7. 返回最优轨迹和速度命令
   */
  base_local_planner::Trajectory DWAPlanner::findBestPath(
      const geometry_msgs::PoseStamped& global_pose,
      const geometry_msgs::PoseStamped& global_vel,
      geometry_msgs::PoseStamped& drive_velocities) {

    // 确保配置在运行过程中不会被修改(防止重配置冲突)
    boost::mutex::scoped_lock l(configuration_mutex_);

    // 提取位置和速度的Eigen向量
    Eigen::Vector3f pos(global_pose.pose.position.x, global_pose.pose.position.y, tf2::getYaw(global_pose.pose.orientation));
    Eigen::Vector3f vel(global_vel.pose.position.x, global_vel.pose.position.y, tf2::getYaw(global_vel.pose.orientation));
    
    // 获取目标点
    geometry_msgs::PoseStamped goal_pose = global_plan_.back();
    Eigen::Vector3f goal(goal_pose.pose.position.x, goal_pose.pose.position.y, tf2::getYaw(goal_pose.pose.orientation));
    
    // 获取当前速度/加速度限制
    base_local_planner::LocalPlannerLimits limits = planner_util_->getCurrentLimits();

    // 为本次运行准备代价函数和生成器
    generator_.initialise(pos, vel, goal, &limits, vsamples_);

    // 初始化轨迹代价为负值(表示无效)
    result_traj_.cost_ = -7;
    
    // 通过采样和评分找到最佳轨迹
    // all_explored存储所有被评估过的轨迹(用于可视化)
    std::vector<base_local_planner::Trajectory> all_explored;
    scored_sampling_planner_.findBestTrajectory(result_traj_, &all_explored);

    // 如果启用，发布所有采样轨迹的点云用于可视化
    if(publish_traj_pc_)
    {
        sensor_msgs::PointCloud2 traj_cloud;
        traj_cloud.header.frame_id = frame_id_;
        traj_cloud.header.stamp = ros::Time::now();

        sensor_msgs::PointCloud2Modifier cloud_mod(traj_cloud);
        // 设置点云字段：x, y, z, theta, cost
        cloud_mod.setPointCloud2Fields(5, "x", 1, sensor_msgs::PointField::FLOAT32,
                                          "y", 1, sensor_msgs::PointField::FLOAT32,
                                          "z", 1, sensor_msgs::PointField::FLOAT32,
                                          "theta", 1, sensor_msgs::PointField::FLOAT32,
                                          "cost", 1, sensor_msgs::PointField::FLOAT32);

        // 统计有效轨迹的总点数
        unsigned int num_points = 0;
        for(std::vector<base_local_planner::Trajectory>::iterator t=all_explored.begin(); t != all_explored.end(); ++t)
        {
            if (t->cost_<0)
              continue;
            num_points += t->getPointsSize();
        }

        cloud_mod.resize(num_points);
        
        // 填充点云数据
        sensor_msgs::PointCloud2Iterator<float> iter_x(traj_cloud, "x");
        for(std::vector<base_local_planner::Trajectory>::iterator t=all_explored.begin(); t != all_explored.end(); ++t)
        {
            if(t->cost_<0)
                continue;
            // 填充轨迹的每个点
            for(unsigned int i = 0; i < t->getPointsSize(); ++i) {
                double p_x, p_y, p_th;
                t->getPoint(i, p_x, p_y, p_th);
                iter_x[0] = p_x;
                iter_x[1] = p_y;
                iter_x[2] = 0.0;
                iter_x[3] = p_th;
                iter_x[4] = t->cost_;
                ++iter_x;
            }
        }
        // 发布点云到RViz
        traj_cloud_pub_.publish(traj_cloud);
    }

    // 如果启用，发布代价网格可视化(RViz中显示代价场)
    if (publish_cost_grid_pc_) {
      map_viz_.publishCostCloud(planner_util_->getCostmap());
    }

    // 更新有状态的代价函数
    // 振荡代价函数需要根据本次结果更新状态
    oscillation_costs_.updateOscillationFlags(pos, &result_traj_, 
                                              planner_util_->getCurrentLimits().min_vel_trans);

    // 如果没有合法的轨迹，发送零速度命令
    if (result_traj_.cost_ < 0) {
      drive_velocities.pose.position.x = 0;
      drive_velocities.pose.position.y = 0;
      drive_velocities.pose.position.z = 0;
      // 设置四元数为单位四元数(无旋转)
      drive_velocities.pose.orientation.w = 1;
      drive_velocities.pose.orientation.x = 0;
      drive_velocities.pose.orientation.y = 0;
      drive_velocities.pose.orientation.z = 0;
    } else {
      // 将最优轨迹的速度命令输出
      drive_velocities.pose.position.x = result_traj_.xv_;   // 线速度x
      drive_velocities.pose.position.y = result_traj_.yv_;   // 线速度y
      drive_velocities.pose.position.z = 0;
      // 将角速度转换为四元数
      tf2::Quaternion q;
      q.setRPY(0, 0, result_traj_.thetav_);
      tf2::convert(q, drive_velocities.pose.orientation);
    }

    return result_traj_;
  }
};
