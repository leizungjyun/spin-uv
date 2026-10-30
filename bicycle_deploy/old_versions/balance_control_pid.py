import time
import numpy as np

class BicyclePIDController:
    def __init__(self, kp=-0.8, ki=-0.001, kd=-0.2, sample_time=0.01):
        """
        PID控制器初始化
        :param kp: 比例增益 (默认0.8)
        :param ki: 积分增益 (默认0.001)
        :param kd: 微分增益 (默认0.2)
        :param sample_time: 采样时间 (秒)
        """
        # PID参数
        self.kp = kp
        self.ki = ki
        self.kd = kd
        
        # 控制器状态
        self._last_time = time.time()
        self._last_angle = 0.0
        self._integral = 0.0
        self._sample_time = sample_time
        
        # 安全限制
        self.max_steer = np.radians(30)  # 最大转向角度±30度
        self.integral_limit = 5.0        # 抗积分饱和阈值

    def compute_steering(self, current_angle, target_angle=0):
        """
        计算转向角度控制量
        :param current_angle: 当前倾角（弧度），正值表示向右倾斜
        :return: 转向角度（弧度），正值表示向右转
        """
        # 计算时间差
        now = time.time()
        dt = now - self._last_time
        
        if dt < self._sample_time:
            return 0.0  # 未达到采样时间不更新
        
        # 计算误差项
        error = target_angle - current_angle  # 目标倾角为0
        
        # 计算积分项（带抗饱和）
        self._integral += error * dt
        self._integral = np.clip(self._integral, -self.integral_limit, self.integral_limit)
        
        # 计算微分项（使用实际微分）
        derivative = (current_angle - self._last_angle) / dt
        
        # PID计算
        steer = (self.kp * error) + (self.ki * self._integral) - (self.kd * derivative)
        
        # 更新状态
        self._last_angle = current_angle
        self._last_time = now
        
        # 限制输出范围
        return np.clip(steer, -self.max_steer, self.max_steer)

    def reset(self):
        """重置控制器状态"""
        self._integral = 0.0
        self._last_angle = 0.0
        self._last_time = time.time()

# 使用示例
if __name__ == "__main__":
    pid = BicyclePIDController(kp=-0.8, ki=-0.001, kd=-0.2)
    
    # 模拟传感器输入（单位：弧度）
    test_angles = [
        np.radians(5),   # 初始向右倾斜5度
        np.radians(3),   # 控制器开始作用
        np.radians(1),   # 接近平衡状态
        np.radians(-0.5) # 轻微过冲
    ]
    
    print("平衡控制过程:")
    for angle in test_angles:
        steer = pid.compute_steering(angle)
        print(f"倾角: {np.degrees(angle):.2f}° → 转向: {np.degrees(steer):.2f}°")