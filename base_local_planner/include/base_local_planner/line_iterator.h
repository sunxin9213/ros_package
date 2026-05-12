/*
 * Copyright (c) 2012, Willow Garage, Inc.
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
#ifndef LINE_ITERATOR_H
#define LINE_ITERATOR_H

#include <stdlib.h>

namespace base_local_planner
{

/**
 * @class LineIterator
 * @brief Bresenham直线迭代器
 *
 * 使用Bresenham射线追踪算法实现的直线迭代器
 * 用于在栅格地图中遍历两点之间直线经过的所有栅格单元
 *
 * Bresenham算法是一种高效的栅格化算法
 * 可以快速计算从(x0,y0)到(x1,y1)直线经过的所有栅格点
 */
class LineIterator
{
public:
  /**
   * @brief 构造函数
   *
   * 初始化Bresenham直线算法所需的参数
   * 根据起点和终点坐标计算直线方向和步长
   *
   * @param x0 起点x坐标(栅格)
   * @param y0 起点y坐标(栅格)
   * @param x1 终点x坐标(栅格)
   * @param y1 终点y坐标(栅格)
   */
  LineIterator( int x0, int y0, int x1, int y1 )
    : x0_( x0 )
    , y0_( y0 )
    , x1_( x1 )
    , y1_( y1 )
    , x_( x0 ) // X and Y start of at first endpoint.
    , y_( y0 )
    , deltax_( abs( x1 - x0 ))
    , deltay_( abs( y1 - y0 ))
    , curpixel_( 0 )
  {
    if( x1_ >= x0_ )                 // The x-values are increasing
    {
      xinc1_ = 1;
      xinc2_ = 1;
    }
    else                          // The x-values are decreasing
    {
      xinc1_ = -1;
      xinc2_ = -1;
    }

    if( y1_ >= y0_)                 // The y-values are increasing
    {
      yinc1_ = 1;
      yinc2_ = 1;
    }
    else                          // The y-values are decreasing
    {
      yinc1_ = -1;
      yinc2_ = -1;
    }

    if( deltax_ >= deltay_ )         // There is at least one x-value for every y-value
    {
      xinc1_ = 0;                  // Don't change the x when numerator >= denominator
      yinc2_ = 0;                  // Don't change the y for every iteration
      den_ = deltax_;
      num_ = deltax_ / 2;
      numadd_ = deltay_;
      numpixels_ = deltax_;         // There are more x-values than y-values
    }
    else                          // There is at least one y-value for every x-value
    {
      xinc2_ = 0;                  // Don't change the x for every iteration
      yinc1_ = 0;                  // Don't change the y when numerator >= denominator
      den_ = deltay_;
      num_ = deltay_ / 2;
      numadd_ = deltax_;
      numpixels_ = deltay_;         // There are more y-values than x-values
    }
  }
    
  /**
   * @brief 检查迭代器是否有效
   * @return true:还有未遍历的点; false:所有点已遍历完毕
   */
  bool isValid() const
  {
    return curpixel_ <= numpixels_;
  }

  /**
   * @brief 推进到下一个栅格点
   *
   * 根据Bresenham算法计算下一个栅格点坐标
   * 并将当前像素索引加1
   */
  void advance()
  {
    num_ += numadd_;              // Increase the numerator by the top of the fraction
    if( num_ >= den_ )            // Check if numerator >= denominator
    {
      num_ -= den_;               // Calculate the new numerator value
      x_ += xinc1_;               // Change the x as appropriate
      y_ += yinc1_;               // Change the y as appropriate
    }
    x_ += xinc2_;                 // Change the x as appropriate
    y_ += yinc2_;                 // Change the y as appropriate

    curpixel_++;
  }
  
  int getX() const { return x_; }
  int getY() const { return y_; }

  int getX0() const { return x0_; }
  int getY0() const { return y0_; }

  int getX1() const { return x1_; }
  int getY1() const { return y1_; }

private:
  int x0_; ///< 起点x坐标
  int y0_; ///< 起点y坐标
  int x1_; ///< 终点x坐标
  int y1_; ///< 终点y坐标

  int x_; ///< 当前点x坐标
  int y_; ///< 当前点y坐标

  int deltax_; ///< x方向差值
  int deltay_; ///< y方向差值

  int curpixel_; ///< 当前点在直线上的索引

  int xinc1_, xinc2_, yinc1_, yinc2_; ///< Bresenham算法增量参数
  int den_, num_, numadd_, numpixels_; ///< Bresenham算法内部参数
};

} // end namespace base_local_planner

#endif // LINE_ITERATOR_H
