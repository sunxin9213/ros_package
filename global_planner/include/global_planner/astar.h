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
#ifndef _ASTAR_H
#define _ASTAR_H

#include <global_planner/planner_core.h>   // 规划器核心
#include <global_planner/expander.h>      // 扩展器基类
#include <vector>                         // 向量容器
#include <algorithm>                     // 算法库

namespace global_planner {

/**
 * @class Index
 * @brief 索引结构体 - 用于A*算法的优先级队列
 *
 * A*算法使用优先队列(最小堆)来选择下一个要扩展的节点。
 * 这个结构体将栅格索引和代价绑定在一起,
 * 便于按代价排序。
 */
class Index {
    public:
        /**
         * @brief 构造函数
         * @param a 栅格索引
         * @param b 累计代价
         */
        Index(int a, float b) {
            i = a;      // 栅格索引(对应costmap的一维数组下标)
            cost = b;    // 累计代价(f = g + h)
        }
        int i;          // 栅格索引
        float cost;     // 代价值
};

/**
 * @struct greater1
 * @brief 比较器 - 用于创建最小堆
 *
 * std::priority_queue默认创建最大堆,
 * 这个比较器用于创建最小堆,使代价最小的节点优先出队。
 *
 * 使用方式: std::priority_queue<Index, std::vector<Index>, greater1>
 */
struct greater1 {
        /**
         * @brief 比较操作符
         * @return true表示a的代价大于b的代价(用于最小堆)
         */
        bool operator()(const Index& a, const Index& b) const {
            return a.cost > b.cost;
        }
};

/**
 * @class AStarExpansion
 * @brief A*算法扩展器 - 实现A*路径规划算法
 *
 * AStarExpansion继承自Expander,实现了A*算法。
 * A*算法是一种启发式搜索算法,在Dijkstra的基础上增加了启发函数。
 *
 * A*算法核心:
 * - f(n) = g(n) + h(n)
 * - g(n): 从起点到节点n的实际代价
 * - h(n): 从节点n到终点的估计代价(启发函数)
 *
 * 特点:
 * - 使用欧几里得距离作为启发函数
 * - 比Dijkstra更快(因为有方向性)
 * - 保证找到最优路径(如果启发函数是 admissible 的)
 */
class AStarExpansion : public Expander {
    public:
        /**
         * @brief 构造函数
         * @param p_calc 势能计算器指针
         * @param nx 代价地图X方向栅格数
         * @param ny 代价地图Y方向栅格数
         */
        AStarExpansion(PotentialCalculator* p_calc, int nx, int ny);
        
        /**
         * @brief 计算势能场
         *
         * 使用A*算法从终点向外扩展,计算每个单元的势能值。
         * 势能值代表从该位置到终点的最小代价。
         *
         * @param costs 代价地图数据
         * @param start_x 起点X坐标(栅格)
         * @param start_y 起点Y坐标(栅格)
         * @param end_x 终点X坐标(栅格)
         * @param end_y 终点Y坐标(栅格)
         * @param cycles 最大迭代次数(防止无限循环)
         * @param potential 势能数组(输出)
         * @return true表示成功计算
         */
        bool calculatePotentials(unsigned char* costs, double start_x, double start_y, double end_x, double end_y, int cycles,
                                float* potential);
    private:
        /**
         * @brief 添加节点到搜索队列
         *
         * 将邻居节点加入优先级队列,
         * 并更新其势能值(如果新的路径更优)。
         *
         * @param costs 代价地图
         * @param potential 势能数组
         * @param prev_potential 当前节点的势能
         * @param next_i 邻居节点的索引
         * @param end_x 终点X坐标
         * @param end_y 终点Y坐标
         */
        void add(unsigned char* costs, float* potential, float prev_potential, int next_i, int end_x, int end_y);
        
        std::vector<Index> queue_;  //!< 优先级队列,存储待扩展的节点
};

} //end namespace global_planner
#endif

