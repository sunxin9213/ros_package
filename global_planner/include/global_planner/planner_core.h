#ifndef _PLANNERCORE_H
#define _PLANNERCORE_H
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
 *         David V. Lu!!
 *********************************************************************/
#define POT_HIGH 1.0e10        // 未分配单元的势能值(极大值,表示不可达)

// ROS相关头文件
#include <ros/ros.h>                             // ROS节点句柄
#include <costmap_2d/costmap_2d.h>             // 代价地图
#include <geometry_msgs/PoseStamped.h>         // 位姿消息(带时间戳)
#include <geometry_msgs/Point.h>               // 点消息
#include <nav_msgs/Path.h>                     // 路径消息
#include <vector>                              // 向量容器
#include <nav_core/base_global_planner.h>     // 全局规划器基类
#include <nav_msgs/GetPlan.h>                 // 获取规划服务
#include <dynamic_reconfigure/server.h>       // 动态重配置服务器
#include <global_planner/potential_calculator.h>  // 势能计算器
#include <global_planner/expander.h>          // 扩展器基类
#include <global_planner/traceback.h>         // 路径回溯
#include <global_planner/orientation_filter.h> // 方向过滤器
#include <global_planner/GlobalPlannerConfig.h> // 动态配置参数

namespace global_planner {

class Expander;
class GridPath;

/**
 * @class GlobalPlanner
 * @brief 全局规划器ROS封装类
 *
 * GlobalPlanner是ROS导航栈中的全局规划器,实现了BaseGlobalPlanner接口。
 * 它在代价地图上运行快速插值导航函数,计算从起点到终点的全局路径。
 *
 * 工作原理:
 * 1. 使用Dijkstra或A*算法计算代价地图上每个单元的势能值
 * 2. 势能值表示从该位置到目标的"代价"(越低越好)
 * 3. 从起点开始,沿势能下降的方向构建路径
 * 4. 支持梯度平滑,使路径更自然
 *
 * 核心组件:
 * - PotentialCalculator: 计算每个单元的势能值
 * - Expander: 扩展搜索(Dijkstra/A*)
 * - GridPath/GradientPath: 路径回溯
 * - OrientationFilter: 路径方向处理
 */
class GlobalPlanner : public nav_core::BaseGlobalPlanner {
    public:
        /**
         * @brief 默认构造函数
         *
         * 创建空的规划器对象,需要后续调用initialize()进行初始化
         */
        GlobalPlanner();

        /**
         * @brief 参数化构造函数
         *
         * @param name 规划器名称(用于参数命名空间)
         * @param costmap 代价地图指针
         * @param frame_id 代价地图的坐标系ID
         */
        GlobalPlanner(std::string name, costmap_2d::Costmap2D* costmap, std::string frame_id);

        /**
         * @brief 析构函数
         */
        ~GlobalPlanner();

        /**
         * @brief 初始化函数(ROS版本)
         *
         * 使用Costmap2DROS初始化,这是推荐的方式。
         * 会加载参数、创建各组件(势能计算器、扩展器、路径生成器等)。
         *
         * @param name 规划器名称
         * @param costmap_ros 代价地图ROS封装指针
         */
        void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros);

        /**
         * @brief 初始化函数(直接使用Costmap2D)
         *
         * @param name 规划器名称
         * @param costmap 代价地图指针
         * @param frame_id 坐标系ID
         */
        void initialize(std::string name, costmap_2d::Costmap2D* costmap, std::string frame_id);

        /**
         * @brief 计算全局路径
         *
         * 给定起点和终点位姿,计算一条无碰撞的全局路径。
         * 这是规划器的核心方法,由move_base调用。
         *
         * 工作流程:
         * 1. 将起点和终点从世界坐标转换为栅格坐标
         * 2. 调用expander计算势能场
         * 3. 使用traceback从起点沿势能梯度回溯到终点
         * 4. 应用orientation_filter添加方向信息
         *
         * @param start 起点位姿(世界坐标系)
         * @param goal 终点位姿(世界坐标系)
         * @param plan 输出参数,规划出的路径
         * @return true表示成功规划,false表示失败
         */
        virtual bool makePlan(const geometry_msgs::PoseStamped& start,
                            const geometry_msgs::PoseStamped& goal,
                            std::vector<geometry_msgs::PoseStamped>& plan);
         */
        bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                      std::vector<geometry_msgs::PoseStamped>& plan);

        /**
         * @brief Given a goal pose in the world, compute a plan
         * @param start The start pose
         * @param goal The goal pose
         * @param tolerance The tolerance on the goal point for the planner
         * @param plan The plan... filled by the planner
         * @return True if a valid plan was found, false otherwise
         */
        bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal, double tolerance,
                      std::vector<geometry_msgs::PoseStamped>& plan);

        /**
         * @brief  Computes the full navigation function for the map given a point in the world to start from
         * @param world_point The point to use for seeding the navigation function
         * @return True if the navigation function was computed successfully, false otherwise
         */
        bool computePotential(const geometry_msgs::Point& world_point);

        /**
         * @brief Compute a plan to a goal after the potential for a start point has already been computed (Note: You should call computePotential first)
         * @param start_x
         * @param start_y
         * @param end_x
         * @param end_y
         * @param goal The goal pose to create a plan to
         * @param plan The plan... filled by the planner
         * @return True if a valid plan was found, false otherwise
         */
        bool getPlanFromPotential(double start_x, double start_y, double end_x, double end_y,
                                  const geometry_msgs::PoseStamped& goal,
                                  std::vector<geometry_msgs::PoseStamped>& plan);

        /**
         * @brief Get the potential, or naviagation cost, at a given point in the world (Note: You should call computePotential first)
         * @param world_point The point to get the potential for
         * @return The navigation function's value at that point in the world
         */
        double getPointPotential(const geometry_msgs::Point& world_point);

        /**
         * @brief Check for a valid potential value at a given point in the world (Note: You should call computePotential first)
         * @param world_point The point to get the potential for
         * @return True if the navigation function is valid at that point in the world, false otherwise
         */
        bool validPointPotential(const geometry_msgs::Point& world_point);

        /**
         * @brief Check for a valid potential value at a given point in the world (Note: You should call computePotential first)
         * @param world_point The point to get the potential for
         * @param tolerance The tolerance on searching around the world_point specified
         * @return True if the navigation function is valid at that point in the world, false otherwise
         */
        bool validPointPotential(const geometry_msgs::Point& world_point, double tolerance);

        /**
         * @brief  Publish a path for visualization purposes
         */
        void publishPlan(const std::vector<geometry_msgs::PoseStamped>& path);

        bool makePlanService(nav_msgs::GetPlan::Request& req, nav_msgs::GetPlan::Response& resp);

    protected:

        /**
         * @brief Store a copy of the current costmap in \a costmap.  Called by makePlan.
         */
        costmap_2d::Costmap2D* costmap_;
        std::string frame_id_;
        ros::Publisher plan_pub_;
        bool initialized_, allow_unknown_;

    private:
        void mapToWorld(double mx, double my, double& wx, double& wy);
        bool worldToMap(double wx, double wy, double& mx, double& my);
        void clearRobotCell(const geometry_msgs::PoseStamped& global_pose, unsigned int mx, unsigned int my);
        void publishPotential(float* potential);

        double planner_window_x_, planner_window_y_, default_tolerance_;
        boost::mutex mutex_;
        ros::ServiceServer make_plan_srv_;

        PotentialCalculator* p_calc_;
        Expander* planner_;
        Traceback* path_maker_;
        OrientationFilter* orientation_filter_;

        bool publish_potential_;
        ros::Publisher potential_pub_;
        int publish_scale_;

        void outlineMap(unsigned char* costarr, int nx, int ny, unsigned char value);

        float* potential_array_;
        unsigned int start_x_, start_y_, end_x_, end_y_;

        bool old_navfn_behavior_;
        float convert_offset_;

        bool outline_map_;

        dynamic_reconfigure::Server<global_planner::GlobalPlannerConfig> *dsrv_;
        void reconfigureCB(global_planner::GlobalPlannerConfig &config, uint32_t level);

};

} //end namespace global_planner

#endif
