#ifndef __PID_H
#define __PID_H

#include <stdbool.h>
#include "math.h"
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./SYSTEM/usart/usart.h"

// ==================== 简化版PID结构（兼容原有代码） ====================
typedef struct {
    float Kp;               // 比例系数
    float Ki;               // 积分系数
    float Kd;               // 微分系数
    float error;            // 当前误差
    float last_error;       // 上次误差
    float integral;         // 积分量
    float derivative;       // 微分量
    float output;           // 输出值
    float output_max;       // 输出上限
    float output_min;       // 输出下限
    float setpoint;         // 设定值
} PID_Controller;

// ==================== 工业级PID控制器定义 ====================

// PID控制器运行模式
typedef enum {
    PID_MODE_MANUAL = 0,    // 手动模式
    PID_MODE_AUTO = 1       // 自动模式
} PID_Mode;

// PID控制器方向
typedef enum {
    PID_DIRECT = 0,         // 正向控制（输出增加，被控量增加）
    PID_REVERSE = 1         // 反向控制（输出增加，被控量减少）
} PID_Direction;

// 工业级PID控制器结构体
typedef struct {
    // ========== 基本参数 ==========
    float Kp;                   // 比例系数
    float Ki;                   // 积分系数
    float Kd;                   // 微分系数
    
    // ========== 运行参数 ==========
    float setpoint;             // 设定值
    float feedback;             // 当前反馈值
    float last_feedback;        // 上次反馈值（用于微分计算）
    float error;                // 当前误差
    float last_error;           // 上次误差
    
    // ========== PID项 ==========
    float proportional;         // 比例项输出
    float integral_sum;         // 积分累积值
    float integral;             // 积分项输出
    float derivative;           // 微分项输出
    float output;               // PID总输出
    
    // ========== 限幅参数 ==========
    float output_max;           // 输出上限
    float output_min;           // 输出下限
    float integral_max;         // 积分项上限
    float integral_min;         // 积分项下限
    
    // ========== 微分滤波 ==========
    float derivative_filtered;  // 滤波后的微分值
    float filter_coefficient;   // 低通滤波系数 (0-1, 越小滤波越强)
    
    // ========== 死区设置 ==========
    float deadband;             // 死区范围（误差小于此值时不动作）
    
    // ========== 抗积分饱和 ==========
    bool anti_windup_enabled;   // 是否启用抗积分饱和
    float back_calculation_gain;// 反计算增益系数
    
    // ========== 变速积分 ==========
    bool variable_integral;     // 是否启用变速积分
    float integral_separation;  // 积分分离阈值
    
    // ========== 运行状态 ==========
    PID_Mode mode;              // 控制模式
    PID_Direction direction;   // 控制方向
    bool first_run;             // 首次运行标志
    float manual_output;        // 手动模式输出值
    
    // ========== 性能监控 ==========
    float max_error_recorded;  // 记录的最大误差
    float total_error_sum;      // 总误差累积（用于性能评估）
    unsigned long run_count;    // 运行次数计数
    
} Enhanced_PID_Controller;

extern PID_Controller temp_pid;  			 /* 温度PID控制结构体（原版兼容） */
extern Enhanced_PID_Controller enhanced_temp_pid;  /* 增强版温度PID控制器 */

// ==================== 原版PID函数（保持兼容） ====================
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float max, float min);
float PID_Calculate(PID_Controller *pid, float feedback, float dt);

// ==================== 增强版PID函数声明 ====================

// 初始化增强版PID控制器
void Enhanced_PID_Init(Enhanced_PID_Controller *pid, float Kp, float Ki, float Kd, 
                      float output_min, float output_max);

// 设置PID参数
void Enhanced_PID_SetTunings(Enhanced_PID_Controller *pid, float Kp, float Ki, float Kd);

// 设置输出限幅
void Enhanced_PID_SetOutputLimits(Enhanced_PID_Controller *pid, float min, float max);

// 设置积分限幅
void Enhanced_PID_SetIntegralLimits(Enhanced_PID_Controller *pid, float min, float max);

// 设置工作模式
void Enhanced_PID_SetMode(Enhanced_PID_Controller *pid, PID_Mode mode);

// 设置控制方向
void Enhanced_PID_SetDirection(Enhanced_PID_Controller *pid, PID_Direction direction);

// 设置死区
void Enhanced_PID_SetDeadband(Enhanced_PID_Controller *pid, float deadband);

// 设置微分滤波系数
void Enhanced_PID_SetFilterCoefficient(Enhanced_PID_Controller *pid, float coefficient);

// 启用/禁用抗积分饱和
void Enhanced_PID_SetAntiWindup(Enhanced_PID_Controller *pid, bool enabled, float gain);

// 启用/禁用变速积分
void Enhanced_PID_SetVariableIntegral(Enhanced_PID_Controller *pid, bool enabled, float threshold);

// 重置PID控制器
void Enhanced_PID_Reset(Enhanced_PID_Controller *pid);

// 主计算函数
float Enhanced_PID_Calculate(Enhanced_PID_Controller *pid, float setpoint, float feedback, float dt);

// 获取性能指标
void Enhanced_PID_GetPerformance(Enhanced_PID_Controller *pid, float *max_error, float *avg_error);

// ==================== 兼容性包装函数 ====================
// 这些函数允许无缝替换原有PID，只需改变一个标志即可
void Smart_PID_Init(float Kp, float Ki, float Kd, float max, float min, float target_temp);
float Smart_PID_Calculate(float feedback, float dt);
void Smart_PID_SetTunings(float Kp, float Ki, float Kd);
void Smart_PID_SetTarget(float target);
void Smart_PID_EnableAdvanced(bool enable); // 开启/关闭高级功能

// ==================== 系统配置 ====================
#define USE_ENHANCED_PID 1  // 设置为1使用增强版PID，设置为0使用原版PID

#endif 

