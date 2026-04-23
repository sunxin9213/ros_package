/*********************************************************************
*
* Software License Agreement (BSD License)
*
*  Copyright (c) 2018, Open Source Robotics Foundation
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
*   * Neither the name of OSRF nor the names of its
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
* Author: David Lu
*********************************************************************/

#ifndef NAV_CORE_PARAMETER_MAGIC_H
#define NAV_CORE_PARAMETER_MAGIC_H

/**
 * @file parameter_magic.h
 * @brief 参数管理工具头文件
 *
 * 本文件提供了一些用于处理参数名称变更的工具函数。
 * 在ROS导航栈的演进过程中，一些参数名称会发生变化，
 * 这些工具帮助用户平滑过渡到新的参数名称。
 */

namespace nav_core
{

/**
 * @brief 从两个参数名称中选择一个加载，并警告旧名称已废弃
 * @tparam param_t 参数类型
 * @param nh NodeHandle，用于查找参数
 * @param current_name 当前使用的参数名称(推荐使用)
 * @param old_name 已废弃的参数名称(兼容使用)
 * @param default_value 如果两个参数都不存在，返回此默认值
 * @return 参数值或默认值
 *
 * 使用示例：
 * // 优先使用新名称max_trans_vel，如果不存在则尝试旧名称max_vel_trans
 * double max_vel = loadParameterWithDeprecation(nh, "max_trans_vel", "max_vel_trans", 1.0);
 *
 * 函数逻辑：
 * 1. 首先检查current_name是否存在，存在则使用
 * 2. 如果不存在，检查old_name是否存在，存在则警告并使用
 * 3. 如果都不存在，返回默认值
 */
template<class param_t>
param_t loadParameterWithDeprecation(const ros::NodeHandle& nh, const std::string current_name,
                                     const std::string old_name, const param_t& default_value)
{
  param_t value;
  // 优先使用当前名称
  if (nh.hasParam(current_name))
  {
    nh.getParam(current_name, value);
    return value;
  }
  // 尝试旧名称并警告
  if (nh.hasParam(old_name))
  {
    ROS_WARN("参数 %s 已废弃，请使用名称 %s 代替", old_name.c_str(), current_name.c_str());
    nh.getParam(old_name, value);
    return value;
  }
  // 都找不到则返回默认值
  return default_value;
}

/**
 * @brief 如果参数使用了已废弃的名称，发出警告
 * @param nh NodeHandle，用于查找参数
 * @param current_name 当前使用的参数名称
 * @param old_name 已废弃的参数名称
 *
 * 此函数用于那些只能通过dynamic_reconfigure加载的参数，
 * 这些参数无法使用loadParameterWithDeprecation模板函数
 */
void warnRenamedParameter(const ros::NodeHandle& nh, const std::string current_name, const std::string old_name)
{
  if (nh.hasParam(old_name))
  {
    ROS_WARN("参数 %s 已废弃(将无法正常加载)，请使用 %s 代替", old_name.c_str(), current_name.c_str());
  }
}

}  // namespace nav_core

#endif  // NAV_CORE_PARAMETER_MAGIC_H
