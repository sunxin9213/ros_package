/**
 * @file prefer_forward_cost_function.cpp
 * @brief 前进偏好代价函数实现文件
 *
 * 用于DWA算法中评估轨迹是否偏好向前运动
 * 对于没有后向传感器的机器人，惩罚后退和侧向移动
 */

#include <base_local_planner/prefer_forward_cost_function.h>

#include <math.h>

namespace base_local_planner {

/**
 * @brief 评估轨迹的前进偏好程度
 *
 * 评分规则:
 * - 如果线速度 < 0 (后退): 返回penalty_ (惩罚值)
 * - 如果线速度很小且角速度也很小 (原地旋转/侧向移动): 返回penalty_
 * - 否则: 返回角速度的绝对值 * 10 (旋转越多，代价越高)
 *
 * @param traj 要评估的轨迹
 * @return 代价分数 (越低越好)
 *
 * @note 该函数鼓励机器人向前运动，惩罚后退和无效旋转
 */
double PreferForwardCostFunction::scoreTrajectory(Trajectory &traj) {
  // 后退运动对于没有后向传感器的机器人是不好的
  if (traj.xv_ < 0.0) {
    return penalty_;
  }
  
  // 侧向移动对于差分驱动机器人也是不好的
  if (traj.xv_ < 0.1 && fabs(traj.thetav_) < 0.2) {
    return penalty_;
  }
  
  // 旋转越多，向前进步越少
  return fabs(traj.thetav_) * 10;
}

} /* namespace base_local_planner */
