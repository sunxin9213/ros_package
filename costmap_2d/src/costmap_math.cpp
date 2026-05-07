/*
 * Copyright (c) 2013, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <costmap_2d/costmap_math.h>

double distanceToLine(double pX, double pY, double x0, double y0, double x1, double y1)
{
  double A = pX - x0;
  double B = pY - y0;
  double C = x1 - x0;
  double D = y1 - y0;

  double dot = A * C + B * D;
  double len_sq = C * C + D * D;
  double param = dot / len_sq;

  double xx, yy;

  if (param < 0)
  {
    xx = x0;
    yy = y0;
  }
  else if (param > 1)
  {
    xx = x1;
    yy = y1;
  }
  else
  {
    xx = x0 + param * C;
    yy = y0 + param * D;
  }

  return distance(pX, pY, xx, yy);
}
//判断一个点是否在多边形内，奇偶规则算法，true表示在多边形内部，false表示在多边形外部
//算法原理
// 从测试点向右发射一条水平射线，统计与多边形边界的交点数量：

// 奇数个交点 → 点在内部
// 偶数个交点 → 点在外部
bool intersects(std::vector<geometry_msgs::Point>& polygon, float testx, float testy)
{
  bool c = false;
  int i, j, nvert = polygon.size();
  //遍历每一条边
  for (i = 0, j = nvert - 1; i < nvert; j = i++)
  {
    float yi = polygon[i].y, yj = polygon[j].y, xi = polygon[i].x, xj = polygon[j].x;
    //首先，线段两个点的y值，应该一个在上，一个在下，这样才有可能相交
    //其次，测试点的x值应该小于与直线交点的x值（将test_y代入i点和j点的直线方程即可），这样才在射线的右侧
    if (((yi > testy) != (yj > testy)) && (testx < (xj - xi) * (testy - yi) / (yj - yi) + xi))//判断射线是否与边的交点在射线的右侧
      c = !c;//偶次不变，奇次取反，说明该点在几何内部
  }
  return c;
}
//判断两个多边形是否相交，true表示相交，false表示不相交
bool intersects_helper(std::vector<geometry_msgs::Point>& polygon1, std::vector<geometry_msgs::Point>& polygon2)
{
  for (unsigned int i = 0; i < polygon1.size(); i++)
    if (intersects(polygon2, polygon1[i].x, polygon1[i].y))
      return true;
  return false;
}
// 注意：此算法的局限性
// 这个实现只能检测顶点在对方内部的情况，对于纯边相交但顶点都在外部的情况会漏检，有重合边的情况会误检
bool intersects(std::vector<geometry_msgs::Point>& polygon1, std::vector<geometry_msgs::Point>& polygon2)
{
  return intersects_helper(polygon1, polygon2) || intersects_helper(polygon2, polygon1);//这里一定需要正反检测
//   情况1：polygon2 包含 polygon1（能检测到）
// ┌─────────────┐
// │  polygon2   │
// │   ┌───┐     │
// │   │ p1│     │  ← polygon1的顶点在polygon2内 ✓
// │   └───┘     │
// └─────────────┘

// 情况2：polygon1 包含 polygon2（检测不到！）
// ┌─────────────┐
// │  polygon1   │
// │   ┌───┐     │
// │   │ p2│     │  ← polygon2的顶点在polygon1内，但polygon1顶点不在polygon2内 ✗
// │   └───┘     │
// └─────────────┘
//     ┌───┐
//     │ A │
// ────┼───┼────
//     │ B │
//     └───┘
// 情况3：polygon1 和 polygon2 纯边相交（检测不到！）
}
