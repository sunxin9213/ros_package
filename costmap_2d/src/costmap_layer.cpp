/**
 * @file costmap_layer.cpp
 * @brief 代价地图图层基类的实现
 * 
 * 本文件实现了 CostmapLayer 类的核心方法，包括：
 * - 边界管理方法（touch、addExtraBounds、useExtraBounds）
 * - 尺寸匹配方法（matchSize）
 * - 区域清除方法（clearArea）
 * - 四种代价合并策略（updateWithMax、updateWithTrueOverwrite、
 *   updateWithOverwrite、updateWithAddition）
 */

#include<costmap_2d/costmap_layer.h>

namespace costmap_2d
{

/**
 * @brief 扩展边界框以包含指定点
 * 
 * 使用 std::min/std::max 更新边界框，使其包含给定的坐标点。
 * 这是 updateBounds() 中常用的辅助方法。
 * 
 * @param x 要包含的 X 坐标
 * @param y 要包含的 Y 坐标
 * @param min_x 边界框最小 X（会被更新为更小值）
 * @param min_y 边界框最小 Y（会被更新为更小值）
 * @param max_x 边界框最大 X（会被更新为更大值）
 * @param max_y 边界框最大 Y（会被更新为更大值）
 */
void CostmapLayer::touch(double x, double y, double* min_x, double* min_y, double* max_x, double* max_y)
{
    *min_x = std::min(x, *min_x);
    *min_y = std::min(y, *min_y);
    *max_x = std::max(x, *max_x);
    *max_y = std::max(y, *max_y);
}

/**
 * @brief 调整图层尺寸以匹配主地图
 * 
 * 从 LayeredCostmap 获取主地图的尺寸参数，然后调整本图层的尺寸
 * 使其与主地图完全一致。这确保了各图层之间的栅格坐标可以一一对应。
 * 
 * 调用时机：
 * - 主地图初始化时
 * - 主地图尺寸改变时
 */
void CostmapLayer::matchSize()
{
    // 获取主地图指针
    Costmap2D* master = layered_costmap_->getCostmap();
    
    // 调整本图层尺寸以匹配主地图
    // 参数包括：栅格数量、分辨率、原点坐标
    //costmap_layer本身就是一个costmap，因为它继承了，
    //所以执行的是自己的resizeMap(master->getSizeInCellsX(), ...);
    resizeMap(master->getSizeInCellsX(), master->getSizeInCellsY(), master->getResolution(),
            master->getOriginX(), master->getOriginY());
}

/**
 * @brief 清除指定区域以外的所有栅格
 * 
 * 将指定矩形区域以外的所有栅格设置为 NO_INFORMATION（未知状态）。
 * 这个方法用于保留特定区域的数据，同时清除其他区域。
 * 
 * 使用场景：
 * - 机器人移动后，清除旧的传感器数据
 * - 保留特定区域的障碍物信息
 * 
 * @param start_x 保留区域起始 X 坐标（栅格索引）
 * @param start_y 保留区域起始 Y 坐标（栅格索引）
 * @param end_x 保留区域结束 X 坐标（栅格索引）
 * @param end_y 保留区域结束 Y 坐标（栅格索引）
 */
void CostmapLayer::clearArea(int start_x, int start_y, int end_x, int end_y)
{
  // 获取本图层的栅格数据数组
  unsigned char* grid = getCharMap();
  
  // 遍历整个地图
  for(int x=0; x<(int)getSizeInCellsX(); x++){
    // 检查当前列是否在保留区域内
    bool xrange = x>start_x && x<end_x;

    for(int y=0; y<(int)getSizeInCellsY(); y++){
      // 如果当前位置在保留区域内，跳过不清除
      if(xrange && y>start_y && y<end_y)
        continue;
      
      // 计算一维数组索引
      int index = getIndex(x,y);
      
      // 如果不是未知状态，设置为未知状态
      if(grid[index]!=NO_INFORMATION){
        grid[index] = NO_INFORMATION;
      }
    }
  }
}

/**
 * @brief 添加额外边界区域
 * 
 * 当外部数据源修改了地图数据时，调用此方法记录修改的区域。
 * 这些额外边界会在 updateBounds() 时被合并到更新区域中。
 * 
 * 支持多次调用，会自动合并所有额外边界形成包围盒。
 * 
 * @param mx0 边界框最小 X 坐标（世界坐标，米）
 * @param my0 边界框最小 Y 坐标（世界坐标，米）
 * @param mx1 边界框最大 X 坐标（世界坐标，米）
 * @param my1 边界框最大 Y 坐标（世界坐标，米）
 */
void CostmapLayer::addExtraBounds(double mx0, double my0, double mx1, double my1)
{
    // 合并新的边界到现有额外边界中
    extra_min_x_ = std::min(mx0, extra_min_x_);
    extra_max_x_ = std::max(mx1, extra_max_x_);
    extra_min_y_ = std::min(my0, extra_min_y_);
    extra_max_y_ = std::max(my1, extra_max_y_);
    
    // 标记有额外边界待处理
    has_extra_bounds_ = true;
}

/**
 * @brief 将额外边界合并到更新边界中
 * 
 * 如果存在额外边界（通过 addExtraBounds 添加），将其合并到
 * 当前的更新边界中，然后重置额外边界状态。
 * 
 * 应该在 updateBounds() 方法的开头调用此方法。
 * 
 * @param min_x 当前边界框最小 X（输入/输出参数）
 * @param min_y 当前边界框最小 Y（输入/输出参数）
 * @param max_x 当前边界框最大 X（输入/输出参数）
 * @param max_y 当前边界框最大 Y（输入/输出参数）
 */
void CostmapLayer::useExtraBounds(double* min_x, double* min_y, double* max_x, double* max_y)
{
    // 如果没有额外边界，直接返回
    if (!has_extra_bounds_)
        return;

    // 将额外边界合并到当前边界中
    *min_x = std::min(extra_min_x_, *min_x);
    *min_y = std::min(extra_min_y_, *min_y);
    *max_x = std::max(extra_max_x_, *max_x);
    *max_y = std::max(extra_max_y_, *max_y);
    
    // 重置额外边界到初始状态
    extra_min_x_ = 1e6;
    extra_min_y_ = 1e6;
    extra_max_x_ = -1e6;
    extra_max_y_ = -1e6;
    
    // 清除额外边界标志
    has_extra_bounds_ = false;
}

/**
 * @brief 使用最大值策略更新主地图
 * 
 * 遍历指定区域，将主地图每个栅格的值设置为主地图原值和本图层值的较大者。
 * 这是最常用的障碍物合并策略。
 * 
 * 合并规则：
 * - 本图层值为 NO_INFORMATION（255）时：跳过，保持主地图原值
 * - 主地图值为 NO_INFORMATION 或小于本图层值：使用本图层值
 * - 否则：保持主地图原值
 * 
 * @param master_grid 主地图引用
 * @param min_i 更新区域最小 X 索引
 * @param min_j 更新区域最小 Y 索引
 * @param max_i 更新区域最大 X 索引
 * @param max_j 更新区域最大 Y 索引
 */
void CostmapLayer::updateWithMax(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // 如果图层未启用，直接返回
  if (!enabled_)//表示当前图层是否在使用中
    return;

  // 获取主地图的栅格数据数组
  unsigned char* master_array = master_grid.getCharMap();
  
  // 获取地图宽度（用于计算索引）
  unsigned int span = master_grid.getSizeInCellsX();

  // 遍历更新区域的每一行
  for (int j = min_j; j < max_j; j++)
  {
    // 计算当前行起始索引
    unsigned int it = j * span + min_i;
    
    // 遍历当前行的每一列
    for (int i = min_i; i < max_i; i++)
    {
      // 如果本图层此位置是未知状态，跳过
      // 保留主地图的原值
      if (costmap_[it] == NO_INFORMATION){
        it++;
        continue;
      }

      // 获取主地图当前位置的值
      unsigned char old_cost = master_array[it];
      
      // 如果主地图是未知状态，或者主地图值小于本图层值
      // 使用本图层的值更新主地图
      if (old_cost == NO_INFORMATION || old_cost < costmap_[it])
        master_array[it] = costmap_[it];
      
      it++;
    }
  }
}

/**
 * @brief 使用完全覆盖策略更新主地图
 * 
 * 将本图层的所有值直接复制到主地图，包括 NO_INFORMATION。
 * 这是最直接的覆盖方式，用于静态地图等基准数据。
 * 
 * 特点：
 * - 不进行任何比较或条件判断
 * - 本图层完全替换主地图对应区域
 * 
 * @param master_grid 主地图引用
 * @param min_i 更新区域最小 X 索引
 * @param min_j 更新区域最小 Y 索引
 * @param max_i 更新区域最大 X 索引
 * @param max_j 更新区域最大 Y 索引
 */
void CostmapLayer::updateWithTrueOverwrite(costmap_2d::Costmap2D& master_grid, int min_i, int min_j,
                                           int max_i, int max_j)
{
  // 如果图层未启用，直接返回
  if (!enabled_)
    return;
    
  // 获取主地图的栅格数据数组
  unsigned char* master = master_grid.getCharMap();
  
  // 获取地图宽度（用于计算索引）
  unsigned int span = master_grid.getSizeInCellsX();

  // 遍历更新区域的每一行
  for (int j = min_j; j < max_j; j++)
  {
    // 计算当前行起始索引
    unsigned int it = span*j+min_i;
    
    // 遍历当前行的每一列，直接复制值
    for (int i = min_i; i < max_i; i++)
    {
      master[it] = costmap_[it];  // 直接覆盖
      it++;
    }
  }
}

/**
 * @brief 使用条件覆盖策略更新主地图
 * 
 * 只将本图层的有效值（非 NO_INFORMATION）写入主地图。
 * NO_INFORMATION 区域保持主地图原值不变。
 * 
 * 与 updateWithTrueOverwrite 的区别：
 * - TrueOverwrite：所有值都覆盖，包括 NO_INFORMATION
 * - Overwrite：只覆盖有效值，NO_INFORMATION 区域不改变主地图
 * 
 * @param master_grid 主地图引用
 * @param min_i 更新区域最小 X 索引
 * @param min_j 更新区域最小 Y 索引
 * @param max_i 更新区域最大 X 索引
 * @param max_j 更新区域最大 Y 索引
 */
void CostmapLayer::updateWithOverwrite(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // 如果图层未启用，直接返回
  if (!enabled_)
    return;
    
  // 获取主地图的栅格数据数组
  unsigned char* master = master_grid.getCharMap();
  
  // 获取地图宽度（用于计算索引）
  unsigned int span = master_grid.getSizeInCellsX();

  // 遍历更新区域的每一行
  for (int j = min_j; j < max_j; j++)
  {
    // 计算当前行起始索引
    unsigned int it = span*j+min_i;
    
    // 遍历当前行的每一列
    for (int i = min_i; i < max_i; i++)
    {
      // 只有本图层此位置有有效数据时才覆盖主地图
      if (costmap_[it] != NO_INFORMATION)
        master[it] = costmap_[it];
      it++;
    }
  }
}

/**
 * @brief 使用累加策略更新主地图
 * 
 * 将本图层的值累加到主地图上，用于表示风险程度的叠加。
 * 累加结果有上限保护，不会超过 INSCRIBED_INFLATED_OBSTACLE - 1。
 * 
 * 合并规则：
 * - 本图层值为 NO_INFORMATION：跳过，保持主地图原值
 * - 主地图值为 NO_INFORMATION：使用本图层值
 * - 否则：累加两值，但不超过上限
 * 
 * 上限说明：
 * - INSCRIBED_INFLATED_OBSTACLE（254）是内切障碍物阈值
 * - 累加结果限制在 253 以下，避免误判为确定障碍物
 * 
 * @param master_grid 主地图引用
 * @param min_i 更新区域最小 X 索引
 * @param min_j 更新区域最小 Y 索引
 * @param max_i 更新区域最大 X 索引
 * @param max_j 更新区域最大 Y 索引
 */
void CostmapLayer::updateWithAddition(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  // 如果图层未启用，直接返回
  if (!enabled_)
    return;
    
  // 获取主地图的栅格数据数组
  unsigned char* master_array = master_grid.getCharMap();
  
  // 获取地图宽度（用于计算索引）
  unsigned int span = master_grid.getSizeInCellsX();

  // 遍历更新区域的每一行
  for (int j = min_j; j < max_j; j++)
  {
    // 计算当前行起始索引
    unsigned int it = j * span + min_i;
    
    // 遍历当前行的每一列
    for (int i = min_i; i < max_i; i++)
    {
      // 如果本图层此位置是未知状态，跳过
      if (costmap_[it] == NO_INFORMATION){
        it++;
        continue;
      }

      // 获取主地图当前位置的值
      unsigned char old_cost = master_array[it];
      
      // 如果主地图是未知状态，直接使用本图层值
      if (old_cost == NO_INFORMATION)
        master_array[it] = costmap_[it];
      else
      {
        // 累加两值
        int sum = old_cost + costmap_[it];
        
        // 上限保护：确保不超过内切障碍物阈值
        if (sum >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
            master_array[it] = costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1;
        else
            master_array[it] = sum;
      }
      it++;
    }
  }
}

}  // namespace costmap_2d
