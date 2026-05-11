
# PX4 飞控核心算法代码分析注释

> 本文档对 PX4 飞控固件的核心算法模块进行详细分析注释，按照初学飞机的知识背景编写，包含必要的空气动力学和飞行力学基础知识。

---

## 第一部分：传感器校准模块 (sensor_calibration)

### 1.1 概述

传感器校准模块位于 `src/lib/sensor_calibration/`，负责校准飞行器上的关键传感器：
- **Accelerometer (加速度计)** - 测量飞行器的加速度
- **Gyroscope (陀螺仪)** - 测量飞行器的角速度
- **Magnetometer (磁力计)** - 测量地球磁场方向，用于航向参考
- **Barometer (气压计)** - 测量大气压力，用于高度估计

### 1.2 基础知识：传感器误差模型

#### 1.2.1 加速度计误差模型

```
实际测量值 = 旋转矩阵 × (原始测量值 - 热偏移 - 校准偏移) × 校准比例
```

**误差来源：**
- **零偏 (Bias)**: 传感器在静止时也有非零输出
- **比例因子误差 (Scale Factor)**: 传感器的灵敏度不是理想的
- **轴间对齐误差 (Axis Misalignment)**: 传感器轴之间不完全正交
- **热漂移 (Thermal Offset)**: 随温度变化的误差

#### 1.2.2 陀螺仪误差模型

```
校正后角速度 = 旋转矩阵 × (原始角速度 - 热偏移 - 校准偏移)
```

**陀螺仪特性：**
- 陀螺仪测量的是角速度，不是角度
- 积分角速度得到角度（会有漂移）
- 短期精度高，长期会有漂移

#### 1.2.3 磁力计误差模型

```
校正后磁场 = 旋转矩阵 × 校准矩阵 × (原始测量值 + 功率补偿) - 校准偏移)
```

**磁力计校准难点：**
- 硬铁干扰 (Hard Iron): 固定磁场干扰（如永磁体）
- 软铁干扰 (Soft Iron): 软磁性材料造成的磁场畸变
- 需要进行"8字校准"动作来充分激励所有轴

### 1.3 核心代码注释

#### 加速度计类 (Accelerometer)

```cpp
// src/lib/sensor_calibration/Accelerometer.hpp

namespace calibration
{
class Accelerometer
{
public:
    // 最大支持4个加速度计传感器
    static constexpr int MAX_SENSOR_COUNT = 4;

    // 默认优先级：内部传感器50，外部传感器75（外部传感器优先）
    static constexpr uint8_t DEFAULT_PRIORITY = 50;
    static constexpr uint8_t DEFAULT_EXTERNAL_PRIORITY = 75;

    // 应用偏移和比例因子，并将测量值从传感器坐标系旋转到机体坐标系
    // 输入: data - 原始传感器数据
    // 输出: 校正后的三维向量（机体坐标系）
    inline matrix::Vector3f Correct(const matrix::Vector3f &data) const
    {
        // 公式: 旋转 × (原始数据 - 热偏移 - 零偏) × 比例因子
        return _rotation * matrix::Vector3f{(data - _thermal_offset - _offset).emult(_scale)};
    }

    // 计算传感器零偏（从机体坐标系零偏转换到传感器坐标系）
    matrix::Vector3f BiasCorrectedSensorOffset(const matrix::Vector3f &bias) const
    {
        // 更新后的校准偏移 = 现有偏移 + 零偏旋转到传感器坐标系并除以比例因子
        return _offset + (_rotation.T() * bias).edivide(_scale);
    }

private:
    Rotation _rotation_enum{ROTATION_NONE};           // 旋转枚举（定义传感器相对于机体的安装方向）
    matrix::Dcmf _rotation;                             // 方向余弦矩阵（DCM），将传感器坐标转换为机体坐标
    matrix::Vector3f _offset;                           // 校准零偏向量
    matrix::Vector3f _scale;                            // 校准比例因子向量
    matrix::Vector3f _thermal_offset;                  // 热漂移补偿
};
}
```

#### 陀螺仪类 (Gyroscope)

```cpp
// src/lib/sensor_calibration/Gyroscope.hpp

namespace calibration
{
class Gyroscope
{
public:
    // 陀螺仪校正函数
    // 输入: data - 原始角速度测量值
    // 输出: 校正后的角速度（机体坐标系）
    inline matrix::Vector3f Correct(const matrix::Vector3f &data) const
    {
        return _rotation * matrix::Vector3f{data - _thermal_offset - _offset};
    }

    // 反向校正：从机体坐标系转换回传感器坐标系
    inline matrix::Vector3f Uncorrect(const matrix::Vector3f &corrected_data) const
    {
        return (_rotation.T() * corrected_data) + _thermal_offset + _offset;
    }

private:
    matrix::Vector3f _offset;           // 陀螺仪零偏（deg/s 或 rad/s）
    matrix::Vector3f _thermal_offset;    // 热漂移补偿
    // 注意：陀螺仪通常不需要比例因子校正
};
}
```

### 1.4 空气动力学补充知识

#### 1.4.1 加速度计在飞行中的作用

1. **姿态估计**: 通过测量重力加速度方向来估计飞行器姿态
2. **运动检测**: 检测飞行器的运动状态（加速、减速、转弯）
3. **高度估计**: 结合气压计进行高度融合

**重要概念**：
- 静止时，加速度计只测量到重力加速度（指向下方）
- 飞行时，加速度计测量的是**比力**（排除重力后的合力）
- 公式: a_measured = a_body - g（其中g是重力矢量在机体坐标系的投影）

#### 1.4.2 陀螺仪在飞行中的作用

1. **角速度测量**: 测量飞行器绕各轴的旋转速度
2. **姿态积分**: 对角速度积分得到姿态角（欧拉角或四元数）
3. **控制反馈**: 提供角速度反馈给姿态控制器

**重要概念**：
- Roll（滚转）: 绕机体X轴的旋转
- Pitch（俯仰）: 绕机体Y轴的旋转
- Yaw（偏航）: 绕机体Z轴的旋转

---

## 第二部分：传感器零偏估计器 (FieldSensorBiasEstimator)

### 2.1 概述

位于 `src/lib/field_sensor_bias_estimator/`，这是一个**在线校准算法**，利用陀螺仪数据辅助估计加速度计或磁力计的零偏。

### 2.2 算法原理

该算法基于以下物理原理：
- **磁场/重力场是恒定的**: 地球磁场和重力场在短时间内可视为不变
- **角运动可以补偿**: 当飞行器旋转时，传感器测量值会相应变化
- **零偏会导致测量误差**: 通过分析旋转前后的测量差异可以估计零偏

### 2.3 核心代码注释

```cpp
// src/lib/field_sensor_bias_estimator/FieldSensorBiasEstimator.hpp

/**
 * 磁场/加速度计零偏在线估计器
 *
 * 算法原理（基于论文 "Adaptive Estimation of Measurement Bias
 * in Three-Dimensional Field Sensors with Angular-Rate Sensors"）：
 *
 * 1. 预测步骤：根据陀螺仪积分预测下一时刻的场值
 *    field_pred = field_prev + (-gyro × (field_prev - bias)) × dt
 *
 * 2. 创新步骤：计算实际测量与预测的差值
 *    field_innov = field_measured - field_pred
 *
 * 3. 更新步骤：根据创新值更新零偏估计
 *    bias = bias + learning_gain × (-gyro × field_innov) × dt
 *
 * 其中：
 * - × 表示叉乘（cross product）
 * - learning_gain 是学习率，决定收敛速度
 * - dt 是采样时间间隔
 */
class FieldSensorBiasEstimator
{
public:
    // 设置初始场值（如当地重力或磁场）
    void setField(const matrix::Vector3f &field) { _field_prev = field; }
    
    // 设置初始零偏
    void setBias(const matrix::Vector3f &bias) { _state_bias = bias; }
    
    // 设置学习率（默认20，太大可能导致震荡，太小收敛慢）
    void setLearningGain(float learning_gain) { _learning_gain = learning_gain; }

    // 更新估计器并提取更新后的零偏
    // 输入：
    //   gyro - 陀螺仪数据（已校正零偏后的）
    //   field - 传感器测量值（包含未知的零偏）
    //   dt - 采样时间间隔（秒）
    void updateEstimate(const matrix::Vector3f &gyro, const matrix::Vector3f &field, const float dt)
    {
        // 步骤1：预测下一时刻的场值
        // 物理含义：考虑旋转后场矢量在空间中的变化
        const matrix::Vector3f field_pred = _field_prev + (-gyro % (_field_prev - _state_bias)) * dt;
        
        // 步骤2：计算创新（测量与预测的差异）
        const matrix::Vector3f field_innov = field - field_pred;
        
        // 步骤3：根据创新更新零偏估计
        // 关键：利用叉乘特性，旋转轴与误差方向垂直时更新最大
        _state_bias += _learning_gain * (-gyro % field_innov) * dt;
        
        // 更新历史场值
        _field_prev = field;
    }

private:
    matrix::Vector3f _field_prev{};      // 上一时刻的场值
    matrix::Vector3f _state_bias{};      // 估计的零偏
    float _learning_gain{20.f};           // 学习率
};
```

### 2.4 飞行力学补充知识

#### 2.4.1 零偏对飞行的影响

- **加速度计零偏**: 会导致姿态估计错误，尤其在低动态飞行时
- **磁力计零偏**: 会导致航向角估计错误，表现为"8字"校准后航向仍然偏离

#### 2.4.2 在线校准的优势

1. **适应环境变化**: 磁场环境可能因载具装载物品而改变
2. **无需额外校准操作**: 飞行中自动完成
3. **补偿温漂**: 自动跟踪传感器零偏的缓慢变化

---

## 第三部分：地形估计器 (TerrainEstimator)

### 3.1 概述

位于 `src/lib/terrain_estimation/`，使用**扩展卡尔曼滤波(EKF)** 估计飞行器下方的地形高度/离地距离。

### 3.2 基础知识：卡尔曼滤波

卡尔曼滤波是一种**最优估计**算法，用于从带有噪声的测量中估计系统状态。

**核心思想**：
- **预测步骤**: 基于系统模型预测状态和不确定性
- **更新步骤**: 融合新的测量值来修正预测

**状态向量**（3维）：
```
x = [距离地面高度, 垂直速度, 加速度零偏]
```

### 3.3 核心代码注释

```cpp
// src/lib/terrain_estimation/terrain_estimator.h

/**
 * 地形估计器 - 使用卡尔曼滤波融合激光测距仪和GPS数据
 *
 * 状态向量: x = [h, v, b]
 *   h: 离地距离（负值，假设向下为负）
 *   v: 垂直速度
 *   b: 垂直加速度零偏
 *
 * 测量来源：
 *   1. 激光测距仪（直接测量距离）
 *   2. GPS垂直速度（用于修正速度估计）
 */
class TerrainEstimator
{
public:
    // 检查估计是否有效
    bool is_valid() {return _terrain_valid;}
    
    // 获取离地距离
    float get_distance_to_ground() {return -_x(0);}
    
    // 获取垂直速度
    float get_velocity() {return _x(1);}

    // 预测步骤：基于加速度计数据预测状态
    // 输入：
    //   dt - 时间步长
    //   attitude - 飞行器姿态（四元数）
    //   sensor - 传感器数据（加速度）
    //   distance - 距离传感器数据
    void predict(float dt, const struct vehicle_attitude_s *attitude,
                 const struct sensor_combined_s *sensor,
                 const struct distance_sensor_s *distance);

    // 更新步骤：融合测量数据
    // 输入：
    //   time_ref - 参考时间戳
    //   gps - GPS数据
    //   distance - 距离传感器数据
    //   attitude - 姿态数据
    void measurement_update(uint64_t time_ref, const struct sensor_gps_s *gps,
                            const struct distance_sensor_s *distance,
                            const struct vehicle_attitude_s *attitude);

private:
    // 状态向量: [离地距离, 垂直速度, 加速度零偏]
    matrix::Vector<float, n_x> _x;
    
    // 垂直加速度输入（地球坐标系）
    float _u_z;
    
    // 协方差矩阵（状态不确定性）
    matrix::Matrix<float, 3, 3> _P;
};
```

```cpp
// src/lib/terrain_estimation/terrain_estimator.cpp

void TerrainEstimator::predict(float dt, const struct vehicle_attitude_s *attitude,
                               const struct sensor_combined_s *sensor,
                               const struct distance_sensor_s *distance)
{
    // 1. 将机体加速度转换到地球坐标系
    matrix::Dcmf R_att = matrix::Quatf(attitude->q);  // 姿态四元数转DCM
    matrix::Vector3f a{sensor->accelerometer_m_s2[0],
                       sensor->accelerometer_m_s2[1],
                       sensor->accelerometer_m_s2[2]};
    matrix::Vector<float, 3> u;
    u = R_att * a;
    
    // 2. 补偿重力（因为加速度计测量的是比力，不是绝对加速度）
    // 公式: 垂直加速度 = 机体Z轴加速度 + 重力加速度
    _u_z = u(2) + CONSTANTS_ONE_G;  // CONSTANTS_ONE_G ≈ 9.81 m/s²

    // 3. 系统动力学矩阵 A
    // 状态方程: dx/dt = A*x + B*u
    //   d(距离)/dt = 速度
    //   d(速度)/dt = 加速度零偏 + 输入加速度
    //   d(零偏)/dt = 0（零偏是缓慢变化的）
    matrix::Matrix<float, n_x, n_x> A;
    A.setZero();
    A(0, 1) = 1;   // d(距离)/dt = 速度
    A(1, 2) = 1;   // d(速度)/dt = 加速度零偏

    // 4. 输入矩阵 B
    matrix::Matrix<float, n_x, 1> B;
    B.setZero();
    B(1, 0) = 1;   // 速度受加速度影响

    // 5. 预测状态
    matrix::Vector<float, n_x> dx = (A * _x) * dt;
    dx(1) += B(1, 0) * _u_z * dt;

    // 6. 预测状态和协方差（连续到离散的转换）
    _x += dx;
    _P += (A * _P + _P * A.transpose() + B * R * B.transpose() + Q) * dt;
}

void TerrainEstimator::measurement_update(uint64_t time_ref, const struct sensor_gps_s *gps,
                                          const struct distance_sensor_s *distance,
                                          const struct vehicle_attitude_s *attitude)
{
    // === 激光测距仪更新 ===
    if (distance->timestamp > _time_last_distance) {
        // 测量矩阵 C: 只观测距离
        matrix::Matrix<float, 1, n_x> C;
        C(0, 0) = -1;  // 观测距离（注意符号）

        // 考虑姿态影响的距离校正
        // 当飞行器倾斜时，激光测量的距离需要投影到正下方
        matrix::Quatf q(attitude->q);
        matrix::Eulerf euler(q);
        float d = distance->current_distance;
        
        // 投影公式：实际高度 = 测量距离 × cos(roll) × cos(pitch)
        matrix::Vector<float, 1> y;
        y(0) = d * cosf(euler.phi()) * cosf(euler.theta());

        // 卡尔曼增益计算
        matrix::Matrix<float, 1, 1> S_I = (C * _P * C.transpose());
        S_I(0, 0) += R;  // 加入测量噪声
        
        // 残差（新息）
        matrix::Vector<float, 1> r = y - C * _x;

        // 卡尔曼增益
        matrix::Matrix<float, n_x, 1> K = _P * C.transpose() * S_I;

        // 异常值剔除：检查与上次测量的差异
        if (fabsf(distance->current_distance - _distance_last) < 1.0f) {
            // 更新状态
            _x += K * r;
            // 更新协方差
            _P -= K * C * _P;
        }
    }

    // === GPS垂直速度更新 ===
    if (gps->timestamp > _time_last_gps && gps->fix_type >= 3) {
        // 测量矩阵 C: 观测垂直速度
        matrix::Matrix<float, 1, n_x> C;
        C(0, 1) = 1;  // 观测速度

        matrix::Vector<float, 1> y;
        y(0) = gps->vel_d_m_s;  // GPS报告的垂直速度

        // 类似的卡尔曼更新...
    }
}
```

### 3.4 飞行力学补充知识

#### 3.4.1 激光测距仪在飞行中的作用

- **低空高度测量**: 在30m以下提供精确的高度信息
- **地形跟随**: 支持无人机在复杂地形上低空飞行
- **降落辅助**: 精确测量离地距离，支持自动降落

#### 3.4.2 融合GPS的原因

单一传感器都有局限性：
- 激光测距仪：受天气、能见度、地面反射率影响
- 气压计：受天气变化影响
- GPS：精度有限，尤其是垂直方向

通过EKF融合多个传感器可以获得更可靠的估计。

---

## 第四部分：PID控制器 (PID)

### 4.1 概述

位于 `src/lib/pid/`，实现经典的**比例-积分-微分(PID)控制器**。PID控制器是控制理论中最基础也是应用最广泛的控制器。

### 4.2 基础知识：PID控制原理

**PID控制公式**：
```
output = Kp × e + Ki × ∫e dt + Kd × de/dt
```

- **P (比例项)**: 与误差成正比，响应快，但有稳态误差
- **I (积分项)**: 累积历史误差，消除稳态误差，但可能引起超调
- **D (微分项)**: 预测误差趋势，增加阻尼，减少超调

### 4.3 核心代码注释

```cpp
// src/lib/pid/PID.hpp

/**
 * PID控制器类
 *
 * 控制原理：
 *   u(t) = Kp × e(t) + Ki × ∫e(τ)dτ + Kd × de(t)/dt
 *
 * 其中：
 *   e(t) = setpoint - feedback（设定值与反馈值的差）
 *
 * 主要功能：
 *   1. 输出限幅：防止执行器饱和
 *   2. 积分限幅：防止积分项过大（积分饱和）
 *   3. 微分滤波：平滑微分计算
 */
class PID
{
public:
    // 设置PID参数
    // P: 比例增益 - 决定对当前误差的响应强度
    // I: 积分增益 - 决定对历史误差的累积响应
    // D: 微分增益 - 决定对误差变化率的响应
    void setGains(const float P, const float I, const float D);

    // 设置输出限幅（执行器物理限制）
    void setOutputLimit(const float limit) { _limit_output = limit; }
    
    // 设置积分项限幅（防止积分饱和）
    void setIntegralLimit(const float limit) { _limit_integral = limit; }
    
    // 设置设定点
    void setSetpoint(const float setpoint) { _setpoint = setpoint; }

    // 更新控制器
    // 输入：
    //   feedback - 实际测量值（来自传感器）
    //   dt - 控制周期
    //   update_integral - 是否更新积分项
    // 返回：控制输出
    float update(const float feedback, const float dt, const bool update_integral = true);

private:
    // 更新积分项
    void updateIntegral(float error, const float dt);
    
    // 更新微分项
    float updateDerivative(float feedback, const float dt);

    // === 状态变量 ===
    float _setpoint{0.f};        // 当前设定点
    float _integral{0.f};        // 积分累积值
    float _last_feedback{NAN};    // 上一次反馈值（用于计算微分）

    // === 参数 ===
    float _gain_proportional{0.f};   // 比例增益 Kp
    float _gain_integral{0.f};       // 积分增益 Ki
    float _gain_derivative{0.f};     // 微分增益 Kd
    float _limit_integral{0.f};     // 积分限幅
    float _limit_output{0.f};        // 输出限幅
};
```

```cpp
// src/lib/pid/PID.cpp

void PID::setGains(const float P, const float I, const float D)
{
    _gain_proportional = P;
    _gain_integral = I;
    _gain_derivative = D;
}

float PID::update(const float feedback, const float dt, const bool update_integral)
{
    // 1. 计算误差
    const float error = _setpoint - feedback;
    
    // 2. 计算微分项
    const float derivative = updateDerivative(feedback, dt);
    
    // 3. 计算PID输出
    // output = Kp × error + Integral + Kd × derivative
    const float output = (_gain_proportional * error) +
                         _integral +
                         (_gain_derivative * derivative);

    // 4. 更新积分项（可选）
    if (update_integral) {
        updateIntegral(error, dt);
    }

    // 5. 保存当前反馈值供下次计算微分使用
    _last_feedback = feedback;
    
    // 6. 输出限幅
    return math::constrain(output, -_limit_output, _limit_output);
}

void PID::updateIntegral(float error, const float dt)
{
    // 积分公式: ∫e(t)dt ≈ ∑e(t)×dt（欧拉法）
    const float integral_new = _integral + _gain_integral * error * dt;

    // 检查数值有效性并限幅
    if (std::isfinite(integral_new)) {
        _integral = math::constrain(integral_new, -_limit_integral, _limit_integral);
    }
}

float PID::updateDerivative(float feedback, const float dt)
{
    float feedback_change = 0.f;

    // 微分公式: de/dt ≈ Δe/Δt
    if ((dt > FLT_EPSILON) && std::isfinite(_last_feedback)) {
        feedback_change = (feedback - _last_feedback) / dt;
    }

    // 注意：这里直接使用反馈值的变化率，而非误差的变化率
    // 这相当于对反馈信号进行微分，有助于平滑控制响应
    return feedback_change;
}
```

### 4.4 PID参数调试指南（初学者版）

#### 4.4.1 调试步骤

1. **先调P**: 从小到大增加P，直到系统出现持续振荡
2. **再调D**: 增加D消除振荡，超调减少
3. **最后调I**: 增加I消除稳态误差（如位置偏差）

#### 4.4.2 典型问题与解决

| 现象 | 原因 | 解决 |
|------|------|------|
| 响应太慢 | P太小 | 增加P |
| 剧烈振荡 | P太大 | 减小P |
| 超调过大 | D太小 | 增加D |
| 稳态误差 | I太小 | 增加I |
| 积分饱和 | I太大或输出限幅 | 减小I或增加积分限幅 |

---

## 第五部分：角速率控制器 (RateControl)

### 5.1 概述

位于 `src/lib/rate_control/`，实现**三维角速率PID控制器**，是PX4飞行控制的核心。

### 5.2 基础知识：串级控制

PX4采用**串级控制架构**：

```
外环（姿态控制器） → 内环（角速率控制器） → 执行器
```

**为什么用串级？**
1. 角速率响应更快
2. 更好的扰动抑制
3. 便于处理执行器饱和

### 5.3 核心代码注释

```cpp
// src/lib/rate_control/rate_control.hpp

/**
 * 三轴角速率控制器（PID）
 *
 * 控制目标：使飞行器的实际角速率跟随期望角速率
 *
 * 控制输出：力矩（Torque）
 *
 * 轴定义（右手坐标系，X轴指向前）：
 *   Roll（滚转）: 绕X轴
 *   Pitch（俯仰）: 绕Y轴
 *   Yaw（偏航）: 绕Z轴
 */
class RateControl
{
public:
    // 设置PID增益
    // P, I, D: 三维向量，分别对应Roll, Pitch, Yaw轴
    void setPidGains(const matrix::Vector3f &P,
                     const matrix::Vector3f &I,
                     const matrix::Vector3f &D);

    // 设置积分限幅
    void setIntegratorLimit(const matrix::Vector3f &integrator_limit)
    { _lim_int = integrator_limit; };

    // 设置前馈增益（主要用于直升机等复杂机型）
    void setFeedForwardGain(const matrix::Vector3f &FF)
    { _gain_ff = FF; };

    // 设置饱和状态（来自控制分配器）
    void setSaturationStatus(const matrix::Vector3<bool> &saturation_positive,
                             const matrix::Vector3<bool> &saturation_negative);

    // 控制器更新
    // 输入：
    //   rate - 实际角速率（来自陀螺仪）
    //   rate_sp - 期望角速率（来自姿态控制器）
    //   angular_accel - 角加速度（用于D项和前馈）
    //   dt - 控制周期
    //   landed - 是否着陆
    // 返回：归一化力矩向量 [-1, 1]
    matrix::Vector3f update(const matrix::Vector3f &rate,
                            const matrix::Vector3f &rate_sp,
                            const matrix::Vector3f &angular_accel,
                            const float dt,
                            const bool landed);

    // 重置积分项（紧急情况或切换模式时使用）
    void resetIntegral() { _rate_int.zero(); }

private:
    // 更新积分项（考虑饱和状态）
    void updateIntegral(matrix::Vector3f &rate_error, const float dt);

    // === PID增益 ===
    matrix::Vector3f _gain_p;     // 比例增益
    matrix::Vector3f _gain_i;     // 积分增益
    matrix::Vector3f _gain_d;     // 微分增益
    matrix::Vector3f _lim_int;    // 积分限幅
    matrix::Vector3f _gain_ff;    // 前馈增益

    // === 状态 ===
    matrix::Vector3f _rate_int;   // 积分项

    // === 饱和状态 ===
    matrix::Vector<bool, 3> _control_allocator_saturation_negative;
    matrix::Vector<bool, 3> _control_allocator_saturation_positive;
};
```

```cpp
// src/lib/rate_control/rate_control.cpp

Vector3f RateControl::update(const Vector3f &rate, const Vector3f &rate_sp,
                             const Vector3f &angular_accel,
                             const float dt, const bool landed)
{
    // 1. 计算角速率误差
    Vector3f rate_error = rate_sp - rate;

    // 2. PID控制 + 前馈
    // 控制公式: torque = P×error + I + D×(-angular_accel) + FF×rate_sp
    //
    // 说明：
    // - P×error: 比例项，纠正当前误差
    // - I: 积分项，消除稳态误差
    // - D×(-angular_accel): 微分项，阻尼响应
    //   注意：使用角加速度而非角速率变化率，这是简化处理
    // - FF×rate_sp: 前馈项，预测需要的控制力矩
    const Vector3f torque = _gain_p.emult(rate_error) +
                           _rate_int -
                           _gain_d.emult(angular_accel) +
                           _gain_ff.emult(rate_sp);

    // 3. 未着陆时更新积分项
    if (!landed) {
        updateIntegral(rate_error, dt);
    }

    return torque;
}

void RateControl::updateIntegral(Vector3f &rate_error, const float dt)
{
    for (int i = 0; i < 3; i++) {
        // 1. 防止积分 windup（积分饱和）
        // 当执行器饱和时，停止在该方向上增加积分
        
        // 正向饱和：停止正向积分
        if (_control_allocator_saturation_positive(i)) {
            rate_error(i) = math::min(rate_error(i), 0.f);
        }
        
        // 负向饱和：停止负向积分
        if (_control_allocator_saturation_negative(i)) {
            rate_error(i) = math::max(rate_error(i), 0.f);
        }

        // 2. 自适应积分增益
        // 目的：减少大幅设定点变化时的超调（"反弹"效应）
        //
        // 原理：当误差很大时，减少积分作用
        // 公式：i_factor = 1 - (error/400°)²
        // 当误差<100°时，i_factor≈1（无影响）
        // 当误差=200°时，i_factor<0.25（减少75%）
        float i_factor = rate_error(i) / math::radians(400.f);
        i_factor = math::max(0.0f, 1.f - i_factor * i_factor);

        // 3. 计算积分
        float rate_i = _rate_int(i) + i_factor * _gain_i(i) * rate_error(i) * dt;

        // 4. 限幅并保存
        if (PX4_ISFINITE(rate_i)) {
            _rate_int(i) = math::constrain(rate_i, -_lim_int(i), _lim_int(i));
        }
    }
}
```

### 5.4 飞行力学补充知识

#### 5.4.1 飞机运动方程

**力矩与角加速度的关系**：
```
τ = I × α
```
其中：
- τ: 力矩
- I: 转动惯量（3×3矩阵）
- α: 角加速度

**简化模型（轴解耦）**：
```
τ_x = I_xx × α_roll
τ_y = I_yy × α_pitch
τ_z = I_zz × α_yaw
```

#### 5.4.2 旋翼机 vs 固定翼

| 特性 | 旋翼机（多旋翼） | 固定翼 |
|------|-----------------|--------|
| Roll控制 | 改变电机转速差 | 副翼 |
| Pitch控制 | 改变前后电机转速 | 升降舵 |
| Yaw控制 | 电机转向差 | 方向舵 |
| 响应速度 | 快 | 较慢 |
| 动力学 | 简单（直接力矩） | 复杂（气动耦合） |

---

## 第六部分：总能量控制系统 (TECS)

### 6.1 概述

位于 `src/lib/tecs/`，**总能量控制(Throttle- Elevator Control System)** 是固定翼飞行的核心控制算法。

### 6.2 基础知识：飞机能量管理

**飞机的能量**：
- **动能 (Kinetic Energy)**: E_k = ½ × m × V² （与速度相关）
- **势能 (Potential Energy)**: E_p = m × g × h （与高度相关）

**能量率**（单位质量的功率）：
- **比动能率 (SKE)**: d(V²)/dt = 2 × V × a
- **比势能率 (SPE)**: d(h)/dt = V × sin(γ) ≈ V × γ（当γ小时）

**总能量变化**：
```
dE_total/dt = dE_k/dt + dE_p/dt
```

### 6.3 TECS核心思想

**核心原理**：
1. **油门控制总能量**: 增加/减少油门 → 增加/减少总能量
2. **俯仰角控制能量分配**:
   - 抬头 → 将能量转化为势能（爬升）
   - 低头 → 将能量转化为动能（加速）

### 6.4 核心代码注释

```cpp
// src/lib/tecs/TECS.hpp

/**
 * 总能量控制系统 (TECS)
 *
 * 设计目标：
 * 1. 独立控制高度和速度
 * 2. 优化能量使用效率
 * 3. 保持飞行包线安全
 *
 * 控制原理：
 * - 油门 → 控制总能量变化率
 * - 俯仰角 → 控制动能/势能分配
 *
 * 状态变量：
 * - 高度 (Altitude)
 * - 空速 (Airspeed)
 *
 * 控制输出：
 * - 油门 (Throttle) [0, 1]
 * - 俯仰角 (Pitch) [rad]
 */
class TECS
{
public:
    /**
     * 比能率结构体
     *
     * 比能 = 单位质量的能量 (m²/s²)
     * 比能率 = 比能的时间导数 (m²/s³)
     */
    struct SpecificEnergyRates {
        ControlValues ske_rate;  // 比动能变化率
        ControlValues spe_rate;  // 比势能变化率
    };

    /**
     * 高度-俯仰控制结构体
     */
    struct AltitudePitchControl {
        float altitude_rate_setpoint;   // 期望高度变化率 (m/s)
        float tas_rate_setpoint;         // 期望空速变化率 (m/s²)
        float tas_setpoint;              // 期望空速 (m/s)
    };
};
```

### 6.5 TECS控制流程

```
1. 设定点输入
   ├── 高度设定点
   └── 空速设定点

2. 参考模型（生成平滑的设定点轨迹）
   ├── 高度参考模型
   └── 空速参考模型

3. 能量计算
   ├── 计算当前总能量
   ├── 计算能量误差
   └── 分配能量权重

4. 控制计算
   ├── 油门控制：纠正总能量误差
   └── 俯仰控制：纠正能量分配

5. 执行器输出
   ├── 油门指令
   └── 俯仰角指令
```

### 6.6 飞行力学补充知识

#### 6.6.1 固定翼飞行包线

```
        失速速度Vs
           |
           |    正常飞行
           |   区域
           |
-----------+------------------ 飞行速度V
           |
           |    超过最大
           |    速度区域
           |
```

**关键速度**：
- **失速速度 (Vs)**: 最小安全飞行速度
- **最大操作速度 (Vne)**: 绝对最大速度
- **巡航速度 (Vc)**: 经济巡航速度
- **最佳爬升速度 (Vx)**: 最佳爬升角速度
- **最佳爬升率速度 (Vy)**: 最大爬升率速度

### 1.1 概述

传感器校准模块位于 `src/lib/sensor_calibration/`，负责校准飞行器上的关键传感器：
- **Accelerometer (加速度计)** - 测量飞行器的加速度
- **Gyroscope (陀螺仪)** - 测量飞行器的角速度
- **Magnetometer (磁力计)** - 测量地球磁场方向，用于航向参考
- **Barometer (气压计)** - 测量大气压力，用于高度估计

### 1.2 基础知识：传感器误差模型

#### 1.2.1 加速度计误差模型

```
实际测量值 = 旋转矩阵 × (原始测量值 - 热偏移 - 校准偏移) × 校准比例
```

**误差来源：**
- **零偏 (Bias)**: 传感器在静止时也有非零输出
- **比例因子误差 (Scale Factor)**: 传感器的灵敏度不是理想的
- **轴间对齐误差 (Axis Misalignment)**: 传感器轴之间不完全正交
- **热漂移 (Thermal Offset)**: 随温度变化的误差

#### 1.2.2 陀螺仪误差模型

```
校正后角速度 = 旋转矩阵 × (原始角速度 - 热偏移 - 校准偏移)
```

**陀螺仪特性：**
- 陀螺仪测量的是角速度，不是角度
- 积分角速度得到角度（会有漂移）
- 短期精度高，长期会有漂移

#### 1.2.3 磁力计误差模型

```
校正后磁场 = 旋转矩阵 × 校准矩阵 × (原始测量值 + 功率补偿) - 校准偏移)
```

**磁力计校准难点：**
- 硬铁干扰 (Hard Iron): 固定磁场干扰（如永磁体）
- 软铁干扰 (Soft Iron): 软磁性材料造成的磁场畸变
- 需要进行"8字校准"动作来充分激励所有轴

### 1.3 核心代码注释

#### 加速度计类 (Accelerometer)

```cpp
// src/lib/sensor_calibration/Accelerometer.hpp

namespace calibration
{
class Accelerometer
{
public:
    // 最大支持4个加速度计传感器
    static constexpr int MAX_SENSOR_COUNT = 4;

    // 默认优先级：内部传感器50，外部传感器75（外部传感器优先）
    static constexpr uint8_t DEFAULT_PRIORITY = 50;
    static constexpr uint8_t DEFAULT_EXTERNAL_PRIORITY = 75;

    // 应用偏移和比例因子，并将测量值从传感器坐标系旋转到机体坐标系
    // 输入: data - 原始传感器数据
    // 输出: 校正后的三维向量（机体坐标系）
    inline matrix::Vector3f Correct(const matrix::Vector3f &data) const
    {
        // 公式: 旋转 × (原始数据 - 热偏移 - 零偏) × 比例因子
        return _rotation * matrix::Vector3f{(data - _thermal_offset - _offset).emult(_scale)};
    }

    // 计算传感器零偏（从机体坐标系零偏转换到传感器坐标系）
    matrix::Vector3f BiasCorrectedSensorOffset(const matrix::Vector3f &bias) const
    {
        // 更新后的校准偏移 = 现有偏移 + 零偏旋转到传感器坐标系并除以比例因子
        return _offset + (_rotation.T() * bias).edivide(_scale);
    }

private:
    Rotation _rotation_enum{ROTATION_NONE};           // 旋转枚举（定义传感器相对于机体的安装方向）
    matrix::Dcmf _rotation;                             // 方向余弦矩阵（DCM），将传感器坐标转换为机体坐标
    matrix::Vector3f _offset;                           // 校准零偏向量
    matrix::Vector3f _scale;                            // 校准比例因子向量
    matrix::Vector3f _thermal_offset;                  // 热漂移补偿
};
}
```

#### 陀螺仪类 (Gyroscope)

```cpp
// src/lib/sensor_calibration/Gyroscope.hpp

namespace calibration
{
class Gyroscope
{
public:
    // 陀螺仪校正函数
    // 输入: data - 原始角速度测量值
    // 输出: 校正后的角速度（机体坐标系）
    inline matrix::Vector3f Correct(const matrix::Vector3f &data) const
    {
        return _rotation * matrix::Vector3f{data - _thermal_offset - _offset};
    }

    // 反向校正：从机体坐标系转换回传感器坐标系
    inline matrix::Vector3f Uncorrect(const matrix::Vector3f &corrected_data) const
    {
        return (_rotation.T() * corrected_data) + _thermal_offset + _offset;
    }

private:
    matrix::Vector3f _offset;           // 陀螺仪零偏（deg/s 或 rad/s）
    matrix::Vector3f _thermal_offset;    // 热漂移补偿
    // 注意：陀螺仪通常不需要比例因子校正
};
}
```

### 1.4 空气动力学补充知识

#### 1.4.1 加速度计在飞行中的作用

1. **姿态估计**: 通过测量重力加速度方向来估计飞行器姿态
2. **运动检测**: 检测飞行器的运动状态（加速、减速、转弯）
3. **高度估计**: 结合气压计进行高度融合

**重要概念**：
- 静止时，加速度计只测量到重力加速度（指向下方）
- 飞行时，加速度计测量的是**比力**（排除重力后的合力）
- 公式: a_measured = a_body - g（其中g是重力矢量在机体坐标系的投影）

#### 1.4.2 陀螺仪在飞行中的作用

1. **角速度测量**: 测量飞行器绕各轴的旋转速度
2. **姿态积分**: 对角速度积分得到姿态角（欧拉角或四元数）
3. **控制反馈**: 提供角速度反馈给姿态控制器

**重要概念**：
- Roll（滚转）: 绕机体X轴的旋转
- Pitch（俯仰）: 绕机体Y轴的旋转  
- Yaw（偏航）: 绕机体Z轴的旋转

---

## 第二部分：传感器零偏估计器 (FieldSensorBiasEstimator)

### 2.1 概述

位于 `src/lib/field_sensor_bias_estimator/`，这是一个**在线校准算法**，利用陀螺仪数据辅助估计加速度计或磁力计的零偏。

### 2.2 算法原理

该算法基于以下物理原理：
- **磁场/重力场是恒定的**：地球磁场和重力场在短时间内可视为不变
- **角运动可以补偿**：当飞行器旋转时，传感器测量值会相应变化
- **零偏会导致测量误差**：通过分析旋转前后的测量差异可以估计零偏

### 2.3 核心代码注释

```cpp
// src/lib/field_sensor_bias_estimator/FieldSensorBiasEstimator.hpp

/**
 * 磁场/加速度计零偏在线估计器
 * 
 * 算法原理（基于论文 "Adaptive Estimation of Measurement Bias 
 * in Three-Dimensional Field Sensors with Angular-Rate Sensors"）：
 * 
 * 1. 预测步骤：根据陀螺仪积分预测下一时刻的场值
 *    field_pred = field_prev + (-gyro × (field_prev - bias)) × dt
 * 
 * 2. 创新步骤：计算实际测量与预测的差值
 *    field_innov = field_measured - field_pred
 * 
 * 3. 更新步骤：根据创新值更新零偏估计
 *    bias = bias + learning_gain × (-gyro × field_innov) × dt
 * 
 * 其中：
 * - × 表示叉乘（cross product）
 * - learning_gain 是学习率，决定收敛速度
 * - dt 是采样时间间隔
 */
class FieldSensorBiasEstimator
{
public:
    // 设置初始场值（如当地重力或磁场）
    void setField(const matrix::Vector3f &field) { _field_prev = field; }
    
    // 设置初始零偏
    void setBias(const matrix::Vector3f &bias) { _state_bias = bias; }
    
    // 设置学习率（默认20，太大可能导致震荡，太小收敛慢）
    void setLearningGain(float learning_gain) { _learning_gain = learning_gain; }

    // 更新估计器并提取更新后的零偏
    // 输入：
    //   gyro - 陀螺仪数据（已校正零偏后的）
    //   field - 传感器测量值（包含未知的零偏）
    //   dt - 采样时间间隔（秒）
    void updateEstimate(const matrix::Vector3f &gyro, const matrix::Vector3f &field, const float dt)
    {
        // 步骤1：预测下一时刻的场值
        // 物理含义：考虑旋转后场矢量在空间中的变化
        const matrix::Vector3f field_pred = _field_prev + (-gyro % (_field_prev - _state_bias)) * dt;
        
        // 步骤2：计算创新（测量与预测的差异）
        const matrix::Vector3f field_innov = field - field_pred;
        
        // 步骤3：根据创新更新零偏估计
        // 关键：利用叉乘特性，旋转轴与误差方向垂直时更新最大
        _state_bias += _learning_gain * (-gyro % field_innov) * dt;
        
        // 更新历史场值
        _field_prev = field;
    }

private:
    matrix::Vector3f _field_prev{};      // 上一时刻的场值
    matrix::Vector3f _state_bias{};      // 估计的零偏
    float _learning_gain{20.f};           // 学习率
};
```

### 2.4 飞行力学补充知识

#### 2.4.1 零偏对飞行的影响

- **加速度计零偏**: 会导致姿态估计错误，尤其在低动态飞行时
- **磁力计零偏**: 会导致航向角估计错误，表现为"8字"校准后航向仍然偏离

#### 2.4.2 在线校准的优势

1. **适应环境变化**: 磁场环境可能因载具装载物品而改变
2. **无需额外校准操作**: 飞行中自动完成
3. **补偿温漂**: 自动跟踪传感器零偏的缓慢变化

---

## 第三部分：地形估计器 (TerrainEstimator)

### 3.1 概述

位于 `src/lib/terrain_estimation/`，使用**扩展卡尔曼滤波(EKF)** 估计飞行器下方的地形高度/离地距离。

### 3.2 基础知识：卡尔曼滤波

卡尔曼滤波是一种**最优估计**算法，用于从带有噪声的测量中估计系统状态。

**核心思想**：
- **预测步骤**: 基于系统模型预测状态和不确定性
- **更新步骤**: 融合新的测量值来修正预测

**状态向量**（3维）：
```
x = [距离地面高度, 垂直速度, 加速度零偏]
```

### 3.3 核心代码注释

```cpp
// src/lib/terrain_estimation/terrain_estimator.h

/**
 * 地形估计器 - 使用卡尔曼滤波融合激光测距仪和GPS数据
 * 
 * 状态向量: x = [h, v, b]
 *   h: 离地距离（负值，假设向下为负）
 *   v: 垂直速度
 *   b: 垂直加速度零偏
 * 
 * 测量来源：
 *   1. 激光测距仪（直接测量距离）
 *   2. GPS垂直速度（用于修正速度估计）
 */
class TerrainEstimator
{
public:
    // 检查估计是否有效
    bool is_valid() {return _terrain_valid;}
    
    // 获取离地距离
    float get_distance_to_ground() {return -_x(0);}
    
    // 获取垂直速度
    float get_velocity() {return _x(1);}

    // 预测步骤：基于加速度计数据预测状态
    // 输入：
    //   dt - 时间步长
    //   attitude - 飞行器姿态（四元数）
    //   sensor - 传感器数据（加速度）
    //   distance - 距离传感器数据
    void predict(float dt, const struct vehicle_attitude_s *attitude, 
                 const struct sensor_combined_s *sensor,
                 const struct distance_sensor_s *distance);

    // 更新步骤：融合测量数据
    // 输入：
    //   time_ref - 参考时间戳
    //   gps - GPS数据
    //   distance - 距离传感器数据
    //   attitude - 姿态数据
    void measurement_update(uint64_t time_ref, const struct sensor_gps_s *gps,
                            const struct distance_sensor_s *distance,
                            const struct vehicle_attitude_s *attitude);

private:
    // 状态向量: [离地距离, 垂直速度, 加速度零偏]
    matrix::Vector<float, n_x> _x;
    
    // 垂直加速度输入（地球坐标系）
    float _u_z;
    
    // 协方差矩阵（状态不确定性）
    matrix::Matrix<float, 3, 3> _P;
};
```

```cpp
// src/lib/terrain_estimation/terrain_estimator.cpp

void TerrainEstimator::predict(float dt, const struct vehicle_attitude_s *attitude,
                               const struct sensor_combined_s *sensor,
                               const struct distance_sensor_s *distance)
{
    // 1. 将机体加速度转换到地球坐标系
    matrix::Dcmf R_att = matrix::Quatf(attitude->q);  // 姿态四元数转DCM
    matrix::Vector3f a{sensor->accelerometer_m_s2[0], 
                       sensor->accelerometer_m_s2[1], 
                       sensor->accelerometer_m_s2[2]};
    matrix::Vector<float, 3> u;
    u = R_att * a;
    
    // 2. 补偿重力（因为加速度计测量的是比力，不是绝对加速度）
    // 公式: 垂直加速度 = 机体Z轴加速度 + 重力加速度
    _u_z = u(2) + CONSTANTS_ONE_G;  // CONSTANTS_ONE_G ≈ 9.81 m/s²

    // 3. 系统动力学矩阵 A
    // 状态方程: dx/dt = A*x + B*u
    //   d(距离)/dt = 速度
    //   d(速度)/dt = 加速度零偏 + 输入加速度
    //   d(零偏)/dt = 0（零偏是缓慢变化的）
    matrix::Matrix<float, n_x, n_x> A;
    A.setZero();
    A(0, 1) = 1;   // d(距离)/dt = 速度
    A(1, 2) = 1;   // d(速度)/dt = 加速度零偏

    // 4. 输入矩阵 B
    matrix::Matrix<float, n_x, 1> B;
    B.setZero();
    B(1, 0) = 1;   // 速度受加速度影响

    // 5. 预测状态
    matrix::Vector<float, n_x> dx = (A * _x) * dt;
    dx(1) += B(1, 0) * _u_z * dt;

    // 6. 预测状态和协方差（连续到离散的转换）
    _x += dx;
    _P += (A * _P + _P * A.transpose() + B * R * B.transpose() + Q) * dt;
}

void TerrainEstimator::measurement_update(uint64_t time_ref, const struct sensor_gps_s *gps,
                                          const struct distance_sensor_s *distance,
                                          const struct vehicle_attitude_s *attitude)
{
    // === 激光测距仪更新 ===
    if (distance->timestamp > _time_last_distance) {
        // 测量矩阵 C: 只观测距离
        matrix::Matrix<float, 1, n_x> C;
        C(0, 0) = -1;  // 观测距离（注意符号）

        // 考虑姿态影响的距离校正
        // 当飞行器倾斜时，激光测量的距离需要投影到正下方
        matrix::Quatf q(attitude->q);
        matrix::Eulerf euler(q);
        float d = distance->current_distance;
        
        // 投影公式：实际高度 = 测量距离 × cos(roll) × cos(pitch)
        matrix::Vector<float, 1> y;
        y(0) = d * cosf(euler.phi()) * cosf(euler.theta());

        // 卡尔曼增益计算
        matrix::Matrix<float, 1, 1> S_I = (C * _P * C.transpose());
        S_I(0, 0) += R;  // 加入测量噪声
        S_I = matrix::inv<float, 1>(S_I);
        
        // 残差（新息）
        matrix::Vector<float, 1> r = y - C * _x;

        // 卡尔曼增益
        matrix::Matrix<float, n_x, 1> K = _P * C.transpose() * S_I;

        // 异常值剔除：检查与上次测量的差异
        if (fabsf(distance->current_distance - _distance_last) < 1.0f) {
            // 更新状态
            _x += K * r;
            // 更新协方差
            _P -= K * C * _P;
        }
    }

    // === GPS垂直速度更新 ===
    if (gps->timestamp > _time_last_gps && gps->fix_type >= 3) {
        // 测量矩阵 C: 观测垂直速度
        matrix::Matrix<float, 1, n_x> C;
        C(0, 1) = 1;  // 观测速度

        matrix::Vector<float, 1> y;
        y(0) = gps->vel_d_m_s;  // GPS报告的垂直速度

        // 类似的卡尔曼更新...
    }
}
```

### 3.4 飞行力学补充知识

#### 3.4.1 激光测距仪在飞行中的作用

- **低空高度测量**: 在30m以下提供精确的高度信息
- **地形跟随**: 支持无人机在复杂地形上低空飞行
- **降落辅助**: 精确测量离地距离，支持自动降落

#### 3.4.2 融合GPS的原因

单一传感器都有局限性：
- 激光测距仪：受天气、能见度、地面反射率影响
- 气压计：受天气变化影响
- GPS：精度有限，尤其是垂直方向

通过EKF融合多个传感器可以获得更可靠的估计。

---

## 第四部分：PID控制器 (PID)

### 4.1 概述

位于 `src/lib/pid/`，实现经典的**比例-积分-微分(PID)控制器**。PID控制器是控制理论中最基础也是应用最广泛的控制器。

### 4.2 基础知识：PID控制原理

**PID控制公式**：
```
output = Kp × e + Ki × ∫e dt + Kd × de/dt
```

- **P (比例项)**: 与误差成正比，响应快，但有稳态误差
- **I (积分项)**: 累积历史误差，消除稳态误差，但可能引起超调
- **D (微分项)**: 预测误差趋势，增加阻尼，减少超调

### 4.3 核心代码注释

```cpp
// src/lib/pid/PID.hpp

/**
 * PID控制器类
 * 
 * 控制原理：
 *   u(t) = Kp × e(t) + Ki × ∫e(τ)dτ + Kd × de(t)/dt
 * 
 * 其中：
 *   e(t) = setpoint - feedback（设定值与反馈值的差）
 * 
 * 主要功能：
 *   1. 输出限幅：防止执行器饱和
 *   2. 积分限幅：防止积分项过大（积分饱和）
 *   3. 微分滤波：平滑微分计算
 */
class PID
{
public:
    // 设置PID参数
    // P: 比例增益 - 决定对当前误差的响应强度
    // I: 积分增益 - 决定对历史误差的累积响应
    // D: 微分增益 - 决定对误差变化率的响应
    void setGains(const float P, const float I, const float D);

    // 设置输出限幅（执行器物理限制）
    void setOutputLimit(const float limit) { _limit_output = limit; }
    
    // 设置积分项限幅（防止积分饱和）
    void setIntegralLimit(const float limit) { _limit_integral = limit; }
    
    // 设置设定点
    void setSetpoint(const float setpoint) { _setpoint = setpoint; }

    // 更新控制器
    // 输入：
    //   feedback - 实际测量值（来自传感器）
    //   dt - 控制周期
    //   update_integral - 是否更新积分项
    // 返回：控制输出
    float update(const float feedback, const float dt, const bool update_integral = true);

private:
    // 更新积分项
    void updateIntegral(float error, const float dt);
    
    // 更新微分项
    float updateDerivative(float feedback, const float dt);

    // === 状态变量 ===
    float _setpoint{0.f};        // 当前设定点
    float _integral{0.f};        // 积分累积值
    float _last_feedback{NAN};    // 上一次反馈值（用于计算微分）

    // === 参数 ===
    float _gain_proportional{0.f};   // 比例增益 Kp
    float _gain_integral{0.f};       // 积分增益 Ki
    float _gain_derivative{0.f};     // 微分增益 Kd
    float _limit_integral{0.f};     // 积分限幅
    float _limit_output{0.f};        // 输出限幅
};
```

```cpp
// src/lib/pid/PID.cpp

void PID::setGains(const float P, const float I, const float D)
{
    _gain_proportional = P;
    _gain_integral = I;
    _gain_derivative = D;
}

float PID::update(const float feedback, const float dt, const bool update_integral)
{
    // 1. 计算误差
    const float error = _setpoint - feedback;
    
    // 2. 计算微分项
    const float derivative = updateDerivative(feedback, dt);
    
    // 3. 计算PID输出
    // output = Kp × error + Integral + Kd × derivative
    const float output = (_gain_proportional * error) + 
                         _integral + 
                         (_gain_derivative * derivative);

    // 4. 更新积分项（可选）
    if (update_integral) {
        updateIntegral(error, dt);
    }

    // 5. 保存当前反馈值供下次计算微分使用
    _last_feedback = feedback;
    
    // 6. 输出限幅
    return math::constrain(output, -_limit_output, _limit_output);
}

void PID::updateIntegral(float error, const float dt)
{
    // 积分公式: ∫e(t)dt ≈ ∑e(t)×dt（欧拉法）
    const float integral_new = _integral + _gain_integral * error * dt;

    // 检查数值有效性并限幅
    if (std::isfinite(integral_new)) {
        _integral = math::constrain(integral_new, -_limit_integral, _limit_integral);
    }
}

float PID::updateDerivative(float feedback, const float dt)
{
    float feedback_change = 0.f;

    // 微分公式: de/dt ≈ Δe/Δt
    if ((dt > FLT_EPSILON) && std::isfinite(_last_feedback)) {
        feedback_change = (feedback - _last_feedback) / dt;
    }

    // 注意：这里直接使用反馈值的变化率，而非误差的变化率
    // 这相当于对反馈信号进行微分，有助于平滑控制响应
    return feedback_change;
}
```

### 4.4 PID参数调试指南（初学者版）

#### 4.4.1 调试步骤

1. **先调P**: 从小到大增加P，直到系统出现持续振荡
2. **再调D**: 增加D消除振荡，超调减少
3. **最后调I**: 增加I消除稳态误差（如位置偏差）

#### 4.4.2 典型问题与解决

| 现象 | 原因 | 解决 |
|------|------|------|
| 响应太慢 | P太小 | 增加P |
| 剧烈振荡 | P太大 | 减小P |
| 超调过大 | D太小 | 增加D |
| 稳态误差 | I太小 | 增加I |
| 积分饱和 | I太大或输出限幅 | 减小I或增加积分限幅 |

---

## 第五部分：角速率控制器 (RateControl)

### 5.1 概述

位于 `src/lib/rate_control/`，实现**三维角速率PID控制器**，是PX4飞行控制的核心。

### 5.2 基础知识：串级控制

PX4采用**串级控制架构**：

```
外环（姿态控制器） → 内环（角速率控制器） → 执行器
```

**为什么用串级？**
1. 角速率响应更快
2. 更好的扰动抑制
3. 便于处理执行器饱和

### 5.3 核心代码注释

```cpp
// src/lib/rate_control/rate_control.hpp

/**
 * 三轴角速率控制器（PID）
 * 
 * 控制目标：使飞行器的实际角速率跟随期望角速率
 * 
 * 控制输出：力矩（Torque）
 * 
 * 轴定义（右手坐标系，X轴指向前）：
 *   Roll（滚转）: 绕X轴
 *   Pitch（俯仰）: 绕Y轴
 *   Yaw（偏航）: 绕Z轴
 */
class RateControl
{
public:
    // 设置PID增益
    // P, I, D: 三维向量，分别对应Roll, Pitch, Yaw轴
    void setPidGains(const matrix::Vector3f &P, 
                     const matrix::Vector3f &I, 
                     const matrix::Vector3f &D);

    // 设置积分限幅
    void setIntegratorLimit(const matrix::Vector3f &integrator_limit) 
    { _lim_int = integrator_limit; };

    // 设置前馈增益（主要用于直升机等复杂机型）
    void setFeedForwardGain(const matrix::Vector3f &FF) 
    { _gain_ff = FF; };

    // 设置饱和状态（来自控制分配器）
    void setSaturationStatus(const matrix::Vector3<bool> &saturation_positive,
                             const matrix::Vector3<bool> &saturation_negative);

    // 控制器更新
    // 输入：
    //   rate - 实际角速率（来自陀螺仪）
    //   rate_sp - 期望角速率（来自姿态控制器）
    //   angular_accel - 角加速度（用于D项和前馈）
    //   dt - 控制周期
    //   landed - 是否着陆
    // 返回：归一化力矩向量 [-1, 1]
    matrix::Vector3f update(const matrix::Vector3f &rate, 
                            const matrix::Vector3f &rate_sp,
                            const matrix::Vector3f &angular_accel, 
                            const float dt, 
                            const bool landed);

    // 重置积分项（紧急情况或切换模式时使用）
    void resetIntegral() { _rate_int.zero(); }

private:
    // 更新积分项（考虑饱和状态）
    void updateIntegral(matrix::Vector3f &rate_error, const float dt);

    // === PID增益 ===
    matrix::Vector3f _gain_p;     // 比例增益
    matrix::Vector3f _gain_i;     // 积分增益
    matrix::Vector3f _gain_d;     // 微分增益
    matrix::Vector3f _lim_int;    // 积分限幅
    matrix::Vector3f _gain_ff;    // 前馈增益

    // === 状态 ===
    matrix::Vector3f _rate_int;   // 积分项

    // === 饱和状态 ===
    matrix::Vector<bool, 3> _control_allocator_saturation_negative;
    matrix::Vector<bool, 3> _control_allocator_saturation_positive;
};
```

```cpp
// src/lib/rate_control/rate_control.cpp

Vector3f RateControl::update(const Vector3f &rate, const Vector3f &rate_sp, 
                             const Vector3f &angular_accel,
                             const float dt, const bool landed)
{
    // 1. 计算角速率误差
    Vector3f rate_error = rate_sp - rate;

    // 2. PID控制 + 前馈
    // 控制公式: torque = P×error + I + D×(-angular_accel) + FF×rate_sp
    //
    // 说明：
    // - P×error: 比例项，纠正当前误差
    // - I: 积分项，消除稳态误差
    // - D×(-angular_accel): 微分项，阻尼响应
    //   注意：使用角加速度而非角速率变化率，这是简化处理
    // - FF×rate_sp: 前馈项，预测需要的控制力矩
    const Vector3f torque = _gain_p.emult(rate_error) + 
                           _rate_int - 
                           _gain_d.emult(angular_accel) + 
                           _gain_ff.emult(rate_sp);

    // 3. 未着陆时更新积分项
    if (!landed) {
        updateIntegral(rate_error, dt);
    }

    return torque;
}

void RateControl::updateIntegral(Vector3f &rate_error, const float dt)
{
    for (int i = 0; i < 3; i++) {
        // 1. 防止积分 windup（积分饱和）
        // 当执行器饱和时，停止在该方向上增加积分
        
        // 正向饱和：停止正向积分
        if (_control_allocator_saturation_positive(i)) {
            rate_error(i) = math::min(rate_error(i), 0.f);
        }
        
        // 负向饱和：停止负向积分
        if (_control_allocator_saturation_negative(i)) {
            rate_error(i) = math::max(rate_error(i), 0.f);
        }

        // 2. 自适应积分增益
        // 目的：减少大幅设定点变化时的超调（"反弹"效应）
        // 
        // 原理：当误差很大时，减少积分作用
        // 公式：i_factor = 1 - (error/400°)²
        // 当误差<100°时，i_factor≈1（无影响）
        // 当误差=200°时，i_factor<0.25（减少75%）
        float i_factor = rate_error(i) / math::radians(400.f);
        i_factor = math::max(0.0f, 1.f - i_factor * i_factor);

        // 3. 计算积分
        float rate_i = _rate_int(i) + i_factor * _gain_i(i) * rate_error(i) * dt;

        // 4. 限幅并保存
        if (PX4_ISFINITE(rate_i)) {
            _rate_int(i) = math::constrain(rate_i, -_lim_int(i), _lim_int(i));
        }
    }
}
```

### 5.4 飞行力学补充知识

#### 5.4.1 飞机运动方程

**力矩与角加速度的关系**：
```
τ = I × α
```
其中：
- τ: 力矩
- I: 转动惯量（3×3矩阵）
- α: 角加速度

**简化模型（轴解耦）**：
```
τ_x = I_xx × α_roll
τ_y = I_yy × α_pitch  
τ_z = I_zz × α_yaw
```

#### 5.4.2 旋翼机 vs 固定翼

| 特性 | 旋翼机（多旋翼） | 固定翼 |
|------|-----------------|--------|
| Roll控制 | 改变电机转速差 | 副翼 |
| Pitch控制 | 改变前后电机转速 | 升降舵 |
| Yaw控制 | 电机转向差 | 方向舵 |
| 响应速度 | 快 | 较慢 |
| 动力学 | 简单（直接力矩） | 复杂（气动耦合） |

---

## 第六部分：总能量控制系统 (TECS)

### 6.1 概述

位于 `src/lib/tecs/`，**总能量控制(Throttle- Elevator Control System)** 是固定翼飞行的核心控制算法。

### 6.2 基础知识：飞机能量管理

**飞机的能量**：
- **动能 (Kinetic Energy)**: E_k = ½ × m × V² （与速度相关）
- **势能 (Potential Energy)**: E_p = m × g × h （与高度相关）

**能量率**（单位面积的功率）：
- **比动能率 (SKE)**: d(V²)/dt = 2 × V × a
- **比势能率 (SPE)**: d(h)/dt = V × sin(γ) ≈ V × γ（当γ小时）

**总能量变化**：
```
dE_total/dt = dE_k/dt + dE_p/dt
```

### 6.3 TECS核心思想

**核心原理**：
1. **油门控制总能量**: 增加/减少油门 → 增加/减少总能量
2. **俯仰角控制能量分配**: 
   - 抬头 → 将能量转化为势能（爬升）
   - 低头 → 将能量转化为动能（加速）

### 6.4 核心代码注释

```cpp
// src/lib/tecs/TECS.hpp

/**
 * 总能量控制系统 (TECS)
 * 
 * 设计目标：
 * 1. 独立控制高度和速度
 * 2. 优化能量使用效率
 * 3. 保持飞行包线安全
 * 
 * 控制原理：
 * - 油门 → 控制总能量变化率
 * - 俯仰角 → 控制动能/势能分配
 * 
 * 状态变量：
 * - 高度 (Altitude)
 * - 空速 (Airspeed)
 * 
 * 控制输出：
 * - 油门 (Throttle) [0, 1]
 * - 俯仰角 (Pitch) [rad]
 */
class TECS
{
public:
    /**
     * 比能率结构体
     * 
     * 比能 = 单位质量的能量 (m²/s²)
     * 比能率 = 比能的时间导数 (m²/s³)
     */
    struct SpecificEnergyRates {
        ControlValues ske_rate;  // 比动能变化率
        ControlValues spe_rate;  // 比势能变化率
    };

    /**
     * 高度-俯仰控制结构体
     */
    struct AltitudePitchControl {
        float altitude_rate_setpoint;   // 期望高度变化率 (m/s)
        float tas_rate_setpoint;         // 期望空速变化率 (m/s²)
        float tas_setpoint;              // 期望空速 (m/s)
    };
};
```

### 6.5 TECS控制流程

```
1. 设定点输入
   ├── 高度设定点
   └── 空速设定点

2. 参考模型（生成平滑的设定点轨迹）
   ├── 高度参考模型
   └── 空速参考模型

3. 能量计算
   ├── 计算当前总能量
   ├── 计算能量误差
   └── 分配能量权重

4. 控制计算
   ├── 油门控制：纠正总能量误差
   └── 俯仰控制：纠正能量分配

5. 执行器输出
   ├── 油门指令
   └── 俯仰角指令
```

### 6.6 飞行力学补充知识

#### 6.6.1 固定翼飞行包线

```
        失速速度Vs
           |
           |    正常飞行
           |   区域
           |
-----------+------------------ 飞行速度V
           |
           |    超过最大
           |    速度区域
           |
```

**关键速度**：
- **失速速度 (Vs)**: 最小安全飞行速度
