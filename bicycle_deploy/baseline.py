import numpy as np
import scipy.linalg

class LQRController:
    def __init__(self):
        """
        实时LQR控制器
        h: 重心高度 (m)
        L: 前后轮距 (m)
        """
        self.g = 9.81
        self.h = 0.6
        self.L = 1.1
        
        # LQR权重矩阵
        self.Q = np.diag([20.0, 6.0, 3.5])
        self.R = np.array([[1.5]])
        
    def compute_gains(self, v):
        """
        根据当前速度实时计算LQR增益
        v: 当前速度 (m/s)
        返回: K矩阵 (1x3)
        """
        # 构建线性化后的系统矩阵 (与速度相关)
        A = np.array([
            [0, 1, 0],
            [self.g/self.h, 0, -v**2/(self.h*self.L)],  # v^2项！
            [0, 0, 0]
        ])
        
        B = np.array([
            [0],
            [-v/self.L],  # v项！
            [1]
        ])
        
        # 求解连续时间代数Riccati方程
        try:
            P = scipy.linalg.solve_continuous_are(A, B, self.Q, self.R)
            # 计算最优增益矩阵
            K = np.linalg.inv(self.R) @ B.T @ P
            return K[0]  # 返回1x3的行向量
        except Exception as e:
            print(f"求解ARE失败 (v={v:.2f}): {e}")
            # 返回一个保守的增益作为后备
            return np.array([2.0, 0.5, 0.1])
    
    def get_action(self, current_state, current_v, target_steering_angle, dt):
        """
        带转向跟踪的控制接口
        
        参数:
        current_state: [phi, phi_dot, delta] 当前状态
        current_v: 当前速度 (m/s)
        target_steering_angle: 期望的转向角 (rad)
        dt: 控制周期 (s)
        
        返回:
        steering_cmd: 下一个时刻的转向角
        """
        # tensor转numpy
        current_state = current_state.cpu().numpy()
        current_v = current_v.cpu().numpy()
        target_steering_angle = target_steering_angle.cpu().numpy()

        # 1. 根据当前速度实时计算增益
        K = self.compute_gains(current_v)
        
        # 2. 计算平衡侧倾角 (关键步骤！)
        # 根据公式 phi_eq = (v^2 / (gL)) * delta
        phi_ref = (current_v**2 / (self.g * self.L)) * target_steering_angle
        
        # 3. 构建参考状态向量
        # x_ref = [phi_ref, 0, delta_ref]
        x_ref = np.array([phi_ref, 0.0, target_steering_angle])
        
        # 4. 计算误差状态
        error_state = current_state - x_ref
        
        # 5. 计算控制量 (转向角速度)
        # u = -K * (x - x_ref)
        steering_rate = -np.dot(K, error_state)
        
        # 6. 积分得到目标转向角
        current_delta = current_state[2]
        steering_cmd = current_delta + steering_rate * dt
        
        return steering_cmd

class PIDController:  
    def __init__(self):  
        """
        实时PID控制器
        h: 重心高度 (m)
        L: 前后轮距 (m)
        """ 
        self.g = 9.81  
        self.h = 0.6 
        self.L = 1.1

        self.kp_base = 4
        self.kd_base = 0.4
        
        # 参考速度，用于缩放增益  
        self.v_ref = 2.0   

    def get_action(self, current_state, current_v, target_steering_angle):  
        """  
        current_state: [phi, phi_dot, current_delta] (弧度)  
        current_v: 当前速度 (m/s)  
        target_steering_angle: 期望转向角 (弧度)  
        """  
        # tensor转numpy
        current_state = current_state.cpu().numpy()
        current_v = current_v.cpu().numpy()
        target_steering_angle = target_steering_angle.cpu().numpy()

        phi = current_state[0]  
        phi_dot = current_state[1]  
        
        # --- 1. 外环：计算期望侧倾角 (Physics-based Reference) ---  
        # 公式: phi_ref = (v^2 / gL) * delta_target  
        # 物理含义：要想转弯 delta，必须倾斜 phi  
        phi_ref = (current_v**2 / (self.g * self.L)) * target_steering_angle   

        # --- 2. 增益调度 (Gain Scheduling) ---  
        # 简单的缩放策略：速度越快，增益越小  
        # 这里假设 base 参数是在 v_ref 调好的  
        # scale_factor = (v_ref / v_current)^2  
        scale = (self.v_ref / current_v)**2          
        # 设置上下限，防止低速时增益无穷大，高速时增益为0  
        scale = np.clip(scale, 0.2, 5.0)          
        kp = self.kp_base * scale  
        kd = self.kd_base * scale  

        # --- 3. 内环：PD平衡控制 ---  
        error = phi - phi_ref          
        # 控制律: delta = Kp * error + Kd * error_rate  
        # 注意符号：如果向右倾(error>0)，需要向右转向(delta>0)来产生向左的离心力  
        steering_cmd = kp * error + kd * phi_dot   
        
        return steering_cmd