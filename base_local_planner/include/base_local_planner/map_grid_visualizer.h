/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Eric Perko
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
 *   * Neither the name of Eric Perko nor the names of its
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
#ifndef MAP_GRID_VISUALIZER_H_
#define MAP_GRID_VISUALIZER_H_

#include <ros/ros.h>
#include <base_local_planner/map_grid.h>
#include <costmap_2d/costmap_2d.h>

namespace base_local_planner {

    /**
     * @class MapGridVisualizer
     * @brief 地图网格可视化工具类
     *
     * 用于将地图网格的代价信息发布为点云,便于可视化调试
     * 可以显示路径代价、目标代价、障碍物代价等信息
     */
    class MapGridVisualizer {
        public:
            /**
              * @brief 默认构造函数
              */
            MapGridVisualizer();

            /**
              * @brief 初始化可视化工具
              *
              * @param name 参数命名空间名称
              * @param frame 坐标系ID
              * @param cost_function 代价计算函数,用于计算每个点的代价
              *        参数: (cx, cy, path_cost, goal_cost, occ_cost, total_cost)
              *        返回: true表示包含该点,false表示不包含
              */
            void initialize(const std::string& name, std::string frame, boost::function<bool (int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost)> cost_function);

            /**
              * @brief 发布代价点云
              *
              * 构建并发布点云,仅包含cost_function返回true的点
              * 用于在RViz中可视化局部代价地图
              *
              * @param costmap_p 代价地图指针
              */
            void publishCostCloud(const costmap_2d::Costmap2D* costmap_p_);

        private:
            std::string name_; ///< 参数命名空间名称
            boost::function<bool (int cx, int cy, float &path_cost, float &goal_cost, float &occ_cost, float &total_cost)> cost_function_; ///< 代价计算函数
            ros::NodeHandle ns_nh_; ///< 节点句柄
            std::string frame_id_; ///< 坐标系ID
            ros::Publisher pub_; ///< 点云发布者
    };
};

#endif
