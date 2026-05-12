/**
 * @file twirling_cost_function.cpp
 * @brief 旋转代价函数实现文件
 *
 * 用于DWA算法中惩罚机器人过度旋转
 * 旋转代价 = 角速度的绝对值
 */

#include <base_local_planner/twirling_cost_function.h>

#include <math.h>

namespace base_local_planner {

/**
 * @brief 评估轨迹的旋转代价
 *
 * 直接返回角速度的绝对值作为代价
 * 旋转越快，代价越高
 *
 * @param traj 要评估的轨迹
 * @return 角速度的绝对值 (代价)
 */
double TwirlingCostFunction::scoreTrajectory(Trajectory &traj) {
  return fabs(traj.thetav_);  // 添加旋转代价
}

} /* namespace base_local_planner */
