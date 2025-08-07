#include "./BSP/PID/PID.h"

// ==================== 全局变量定义 ====================
PID_Controller temp_pid;               // 原版PID控制器（兼容性）
Enhanced_PID_Controller enhanced_temp_pid;  // 增强版PID控制器

// 智能PID全局配置
static bool use_advanced_features = true;  // 是否使用高级功能

// ==================== 原版PID实现（保持兼容性） ====================

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float max, float min) 
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->output_max = max;
    pid->output_min = min;
    pid->integral = 0;
    pid->last_error = 0;
    pid->setpoint = 0;
}

float PID_Calculate(PID_Controller *pid, float feedback, float dt) 
{
    // 计算误差
    pid->error = pid->setpoint - feedback;
    
    // 比例项
    float proportional = pid->Kp * pid->error;
    
    // 积分项(带积分限幅)
    pid->integral += pid->error * dt;
    
    if(pid->integral > pid->output_max) pid->integral = pid->output_max;
    if(pid->integral < pid->output_min) pid->integral = pid->output_min;
    float integral = pid->Ki * pid->integral;
    
    // 微分项
    pid->derivative = (pid->error - pid->last_error) / dt;
    float derivative = pid->Kd * pid->derivative;
    
    // PID输出计算
    pid->output = proportional + integral + derivative;
    
    // 输出限幅
    if(pid->output > pid->output_max) pid->output = pid->output_max;
    if(pid->output < pid->output_min) pid->output = pid->output_min;
    
    // 保存当前误差
    pid->last_error = pid->error;
    
    return pid->output;
}

// ==================== 增强版PID实现 ====================

void Enhanced_PID_Init(Enhanced_PID_Controller *pid, float Kp, float Ki, float Kd, 
                      float output_min, float output_max) 
{
    if (pid == NULL) return;
    
    // 基本参数
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    
    // 输出限幅
    pid->output_min = output_min;
    pid->output_max = output_max;
    
    // 积分限幅默认设置为更合理的值
    pid->integral_min = -5000.0f;  // 独立的积分限幅
    pid->integral_max = 5000.0f;
    
    // 滤波系数默认值
    pid->filter_coefficient = 0.8f;  // 轻度滤波
    
    // 死区默认关闭
    pid->deadband = 0.5f;  // 0.5度死区，减少小幅振荡
    
    // 抗积分饱和默认开启
    pid->anti_windup_enabled = true;
    pid->back_calculation_gain = 0.5f;
    
    // 变速积分默认开启
    pid->variable_integral = true;
    pid->integral_separation = 5.0f;  // 5度以上误差时分离积分
    
    // 默认自动模式和正向控制
    pid->mode = PID_MODE_AUTO;
    pid->direction = PID_DIRECT;
    
    // 标记为首次运行
    pid->first_run = true;
    
    // 重置所有状态
    Enhanced_PID_Reset(pid);
}

void Enhanced_PID_SetTunings(Enhanced_PID_Controller *pid, float Kp, float Ki, float Kd) 
{
    if (pid == NULL) return;
    if (Kp < 0 || Ki < 0 || Kd < 0) return;
    
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    
    if (pid->direction == PID_REVERSE) {
        pid->Kp = -Kp;
        pid->Ki = -Ki;
        pid->Kd = -Kd;
    }
}

void Enhanced_PID_SetOutputLimits(Enhanced_PID_Controller *pid, float min, float max) 
{
    if (pid == NULL) return;
    if (min >= max) return;
    
    pid->output_min = min;
    pid->output_max = max;
    
    if (pid->output > max) pid->output = max;
    if (pid->output < min) pid->output = min;
}

void Enhanced_PID_SetIntegralLimits(Enhanced_PID_Controller *pid, float min, float max) 
{
    if (pid == NULL) return;
    if (min >= max) return;
    
    pid->integral_min = min;
    pid->integral_max = max;
    
    if (pid->integral_sum > max) pid->integral_sum = max;
    if (pid->integral_sum < min) pid->integral_sum = min;
}

void Enhanced_PID_SetMode(Enhanced_PID_Controller *pid, PID_Mode mode) 
{
    if (pid == NULL) return;
    
    bool new_auto = (mode == PID_MODE_AUTO);
    if (new_auto && pid->mode == PID_MODE_MANUAL) {
        pid->integral_sum = pid->manual_output;
        pid->last_feedback = pid->feedback;
        pid->first_run = true;
    }
    pid->mode = mode;
}

void Enhanced_PID_SetDirection(Enhanced_PID_Controller *pid, PID_Direction direction) 
{
    if (pid == NULL) return;
    
    if (pid->direction != direction) {
        pid->Kp = -pid->Kp;
        pid->Ki = -pid->Ki;
        pid->Kd = -pid->Kd;
        pid->direction = direction;
    }
}

void Enhanced_PID_SetDeadband(Enhanced_PID_Controller *pid, float deadband) 
{
    if (pid == NULL) return;
    if (deadband < 0) return;
    
    pid->deadband = deadband;
}

void Enhanced_PID_SetFilterCoefficient(Enhanced_PID_Controller *pid, float coefficient) 
{
    if (pid == NULL) return;
    if (coefficient < 0 || coefficient > 1) return;
    
    pid->filter_coefficient = coefficient;
}

void Enhanced_PID_SetAntiWindup(Enhanced_PID_Controller *pid, bool enabled, float gain) 
{
    if (pid == NULL) return;
    
    pid->anti_windup_enabled = enabled;
    if (gain > 0 && gain <= 1) {
        pid->back_calculation_gain = gain;
    }
}

void Enhanced_PID_SetVariableIntegral(Enhanced_PID_Controller *pid, bool enabled, float threshold) 
{
    if (pid == NULL) return;
    
    pid->variable_integral = enabled;
    pid->integral_separation = fabs(threshold);
}

void Enhanced_PID_Reset(Enhanced_PID_Controller *pid) 
{
    if (pid == NULL) return;
    
    pid->error = 0;
    pid->last_error = 0;
    pid->proportional = 0;
    pid->integral_sum = 0;
    pid->integral = 0;
    pid->derivative = 0;
    pid->derivative_filtered = 0;
    pid->output = 0;
    pid->feedback = 0;
    pid->last_feedback = 0;
    pid->first_run = true;
    pid->max_error_recorded = 0;
    pid->total_error_sum = 0;
    pid->run_count = 0;
}

float Enhanced_PID_Calculate(Enhanced_PID_Controller *pid, float setpoint, float feedback, float dt) 
{
    // 参数合法性检查
    if (pid == NULL) return 0;
    if (dt <= 0) return pid->output;
    
    // 手动模式处理
    if (pid->mode == PID_MODE_MANUAL) {
        pid->output = pid->manual_output;
        return pid->output;
    }
    
    // 更新设定值和反馈值
    pid->setpoint = setpoint;
    pid->feedback = feedback;
    
    // 首次运行初始化
    if (pid->first_run) {
        pid->last_feedback = feedback;
        pid->last_error = pid->setpoint - feedback;
        pid->derivative_filtered = 0;
        pid->first_run = false;
    }
    
    // 计算误差
    pid->error = pid->setpoint - pid->feedback;
    
    // 死区处理
    float error_for_calc = pid->error;
    if (fabs(pid->error) < pid->deadband) {
        error_for_calc = 0;
    }
    
    // 比例项计算
    pid->proportional = pid->Kp * error_for_calc;
    
    // 积分项计算（带变速积分和抗饱和）
    float integral_rate = 1.0f;
    
    // 变速积分：误差大时减小积分作用
    if (pid->variable_integral && pid->integral_separation > 0) {
        if (fabs(error_for_calc) > pid->integral_separation) {
            integral_rate = 0;  // 积分分离
        } else {
            integral_rate = 1.0f - fabs(error_for_calc) / pid->integral_separation;
        }
    }
    
    // 积分累积
    pid->integral_sum += error_for_calc * dt * integral_rate;
    
    // 积分限幅
    if (pid->integral_sum > pid->integral_max) {
        pid->integral_sum = pid->integral_max;
    } else if (pid->integral_sum < pid->integral_min) {
        pid->integral_sum = pid->integral_min;
    }
    
    pid->integral = pid->Ki * pid->integral_sum;
    
    // 微分项计算（使用反馈值微分，避免设定值突变）
    float derivative_raw = 0;
    derivative_raw = -(pid->feedback - pid->last_feedback) / dt;
    
    // 微分项低通滤波（减少噪声影响）
    pid->derivative_filtered = pid->filter_coefficient * derivative_raw + 
                               (1 - pid->filter_coefficient) * pid->derivative_filtered;
    
    pid->derivative = pid->Kd * pid->derivative_filtered;
    
    // 计算PID总输出
    float output_before_limit = pid->proportional + pid->integral + pid->derivative;
    
    // 输出限幅
    pid->output = output_before_limit;
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }
    
    // 抗积分饱和（反计算法）
    if (pid->anti_windup_enabled && output_before_limit != pid->output) {
        float excess = output_before_limit - pid->output;
        pid->integral_sum -= excess * pid->back_calculation_gain / pid->Ki;
        
        if (pid->integral_sum > pid->integral_max) {
            pid->integral_sum = pid->integral_max;
        } else if (pid->integral_sum < pid->integral_min) {
            pid->integral_sum = pid->integral_min;
        }
    }
    
    // 更新历史值
    pid->last_error = pid->error;
    pid->last_feedback = pid->feedback;
    
    // 性能监控
    pid->run_count++;
    pid->total_error_sum += fabs(pid->error);
    if (fabs(pid->error) > pid->max_error_recorded) {
        pid->max_error_recorded = fabs(pid->error);
    }
    
    return pid->output;
}

void Enhanced_PID_GetPerformance(Enhanced_PID_Controller *pid, float *max_error, float *avg_error) 
{
    if (pid == NULL) return;
    
    if (max_error != NULL) {
        *max_error = pid->max_error_recorded;
    }
    
    if (avg_error != NULL && pid->run_count > 0) {
        *avg_error = pid->total_error_sum / pid->run_count;
    }
}

// ==================== 智能兼容性包装函数 ====================
// 这些函数提供无缝升级路径，不需要修改现有调用代码

void Smart_PID_Init(float Kp, float Ki, float Kd, float max, float min, float target_temp) 
{
#if USE_ENHANCED_PID
    // 使用增强版PID
    Enhanced_PID_Init(&enhanced_temp_pid, Kp, Ki, Kd, min, max);
    enhanced_temp_pid.setpoint = target_temp;
    
    // 针对温度控制系统的优化设置
    Enhanced_PID_SetDeadband(&enhanced_temp_pid, 0.3f);           // 0.3度死区
    Enhanced_PID_SetFilterCoefficient(&enhanced_temp_pid, 0.85f); // 适度滤波
    Enhanced_PID_SetAntiWindup(&enhanced_temp_pid, true, 0.6f);  // 启用抗积分饱和
    Enhanced_PID_SetVariableIntegral(&enhanced_temp_pid, true, 3.0f); // 3度分离积分
    Enhanced_PID_SetIntegralLimits(&enhanced_temp_pid, -8000.0f, 8000.0f); // 合理积分限幅
#else
    // 使用原版PID
    PID_Init(&temp_pid, Kp, Ki, Kd, max, min);
    temp_pid.setpoint = target_temp;
#endif
}

float Smart_PID_Calculate(float feedback, float dt) 
{
#if USE_ENHANCED_PID
    // 使用增强版PID，时间单位转换为秒
    return Enhanced_PID_Calculate(&enhanced_temp_pid, 
                                enhanced_temp_pid.setpoint, 
                                feedback, 
                                dt / 1000.0f);  // 转换ms到s
#else
    // 使用原版PID
    return PID_Calculate(&temp_pid, feedback, dt);
#endif
}

void Smart_PID_SetTunings(float Kp, float Ki, float Kd) 
{
#if USE_ENHANCED_PID
    Enhanced_PID_SetTunings(&enhanced_temp_pid, Kp, Ki, Kd);
#else
    temp_pid.Kp = Kp;
    temp_pid.Ki = Ki;
    temp_pid.Kd = Kd;
#endif
}

void Smart_PID_SetTarget(float target) 
{
#if USE_ENHANCED_PID
    enhanced_temp_pid.setpoint = target;
#else
    temp_pid.setpoint = target;
#endif
}

void Smart_PID_EnableAdvanced(bool enable) 
{
    use_advanced_features = enable;
    
#if USE_ENHANCED_PID
    if (enable) {
        // 启用所有高级功能
        Enhanced_PID_SetDeadband(&enhanced_temp_pid, 0.3f);
        Enhanced_PID_SetAntiWindup(&enhanced_temp_pid, true, 0.6f);
        Enhanced_PID_SetVariableIntegral(&enhanced_temp_pid, true, 3.0f);
        Enhanced_PID_SetFilterCoefficient(&enhanced_temp_pid, 0.85f);
    } else {
        // 禁用高级功能，回退到基本PID模式
        Enhanced_PID_SetDeadband(&enhanced_temp_pid, 0.0f);
        Enhanced_PID_SetAntiWindup(&enhanced_temp_pid, false, 0.0f);
        Enhanced_PID_SetVariableIntegral(&enhanced_temp_pid, false, 0.0f);
        Enhanced_PID_SetFilterCoefficient(&enhanced_temp_pid, 1.0f);
    }
#endif
}