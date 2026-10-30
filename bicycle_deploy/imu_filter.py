import time
import numpy as np
import math

# region Complementary
class ComplementaryFilter:  
    """  
    A simple complementary filter for fusing accelerometer and gyroscope data  
    to get a stable angle estimate.  
    """  
    def __init__(self, alpha=0.98):  
        """  
        Initializes the filter.  

        Args:  
            alpha (float): The filter coefficient. A higher value gives more weight  
                           to the gyroscope and results in a faster response,  
                           while a lower value gives more weight to the accelerometer  
                           and provides better drift correction.  
        """  
        if not (0 < alpha <= 1.0):  
            raise ValueError("Alpha must be between 0 and 1.")  
            
        self.alpha = alpha  
        self.angle = 0.0  
        self.last_timestamp = None

    def reset(self, initial_angle=0.0):  
        """Resets the filter to an initial state."""  
        self.angle = initial_angle  
        self.last_timestamp = None  
        print("Complementary filter has been reset.")  
    
    def calculate_tilt_angles_from_accel(acc_x, acc_y, acc_z):  
        """  
        Calculates the roll and pitch angles from 3-axis accelerometer data.  

        This calculation is only accurate when the IMU is in a static or  
        low-speed, constant-velocity condition.  

        Args:  
            acc_x (float): Acceleration along the X-axis (forward).  
            acc_y (float): Acceleration along the Y-axis (right).  
            acc_z (float): Acceleration along the Z-axis (down).  

        Returns:  
            tuple: A tuple containing (roll, pitch) in degrees.  
                - roll: Rotation around the X-axis. Positive for tilt to the right.  
                - pitch: Rotation around the Y-axis. Positive for nose up.  
        """  
        # --- Calculate Roll (φ) ---  
        # Using atan2 for robustness. atan2(y, x)  
        # The arguments are atan2(AccY, AccZ)  
        roll = math.atan2(acc_y, acc_z)  
        
        # --- Calculate Pitch (θ) ---  
        # The arguments are atan2(-AccX, sqrt(AccY^2 + AccZ^2))  
        # pitch = math.atan2(-acc_x, math.sqrt(acc_y**2 + acc_z**2))  

        # --- Convert radians to degrees ---  
        roll_deg = math.degrees(roll)  
        # pitch_deg = math.degrees(pitch)  
        
        # return (roll_deg, pitch_deg) 
        return roll_deg

    def update(self, accel_angle, gyro_rate, timestamp):  
        """  
        Updates the filter with new sensor data.  

        Args:  
            accel_angle (float): The angle calculated from the accelerometer (in degrees).  
            gyro_rate (float): The angular velocity from the gyroscope (in degrees/sec).  

        Returns:  
            float: The fused, stable angle estimate (in degrees).  
        """  
        current_timestamp = timestamp  

        if self.last_timestamp is None:  
            # This is the first update, initialize the angle and timestamp  
            self.angle = accel_angle  
            self.last_timestamp = current_timestamp  
            return self.angle  

        dt = current_timestamp - self.last_timestamp  
        
        # Gyroscope integration  
        gyro_angle = self.angle + gyro_rate * dt    # 或许也可以直接取current_lean
        
        # Complementary filter equation  
        self.angle = self.alpha * gyro_angle + (1.0 - self.alpha) * accel_angle  
        
        self.last_timestamp = current_timestamp  
        
        return self.angle


# region Kalman
class KalmanFilterIMU:  
    """  
    A Kalman filter implementation for fusing accelerometer and gyroscope data.  
    
    This filter estimates the angle and the gyroscope bias.  
    """  
    def __init__(self, q_angle=0.001, q_bias=0.003, r_measure=0.03):  
        """  
        Initializes the Kalman filter.  

        Args:  
            q_angle (float): Process noise covariance for the angle.  
            q_bias (float): Process noise covariance for the gyroscope bias.  
            r_measure (float): Measurement noise covariance.  
        """  
        # State vector: [angle, bias]  
        self.x = np.array([0.0, 0.0])  
        
        # State covariance matrix P  
        self.P = np.eye(2)  
        
        # Process noise covariance matrix Q  
        self.Q = np.array([[q_angle, 0.0], [0.0, q_bias]])  
        
        # Measurement noise covariance R  
        self.R = np.array([[r_measure]])  
        
        # Observation matrix H  
        self.H = np.array([[1.0, 0.0]])  
        
        self.last_timestamp = None  

    def reset(self, initial_angle=0.0):  
        """Resets the filter to an initial state."""  
        self.x = np.array([initial_angle, 0.0])  
        self.P = np.eye(2)  
        self.last_timestamp = None  
        print("Kalman filter has been reset.")  

    def update(self, accel_angle, gyro_rate):  
        """  
        Updates the filter with new sensor data using the predict-update cycle.  

        Args:  
            accel_angle (float): The angle calculated from the accelerometer (in degrees).  
            gyro_rate (float): The angular velocity from the gyroscope (in degrees/sec).  

        Returns:  
            float: The filtered angle estimate (in degrees).  
        """  
        current_timestamp = time.time()  
        
        if self.last_timestamp is None:  
            self.x[0] = accel_angle  
            self.last_timestamp = current_timestamp  
            return self.x[0]  

        dt = current_timestamp - self.last_timestamp  

        # --- PREDICT ---  
        # State transition matrix F  
        F = np.array([[1.0, -dt], [0.0, 1.0]])  
        
        # Predict the state  
        # x_k|k-1 = F * x_k-1|k-1 + B * u_k  
        # Here, B*u_k is incorporated directly in the state update  
        self.x[0] += dt * (gyro_rate - self.x[1])  
        
        # Predict the state covariance  
        # P_k|k-1 = F * P_k-1|k-1 * F^T + Q  
        self.P = F @ self.P @ F.T + self.Q  

        # --- UPDATE ---  
        # Measurement residual (innovation)  
        # y_k = z_k - H * x_k|k-1  
        y = accel_angle - self.x[0]  
        
        # Innovation covariance  
        # S_k = H * P_k|k-1 * H^T + R  
        S = self.P[0, 0] + self.R[0, 0]  
        
        # Kalman gain K  
        # K_k = P_k|k-1 * H^T * S_k^-1  
        K = self.P[:, 0] / S  
        
        # Update the state estimate  
        # x_k|k = x_k|k-1 + K_k * y_k  
        self.x += K * y  
        
        # Update the state covariance  
        # P_k|k = (I - K_k * H) * P_k|k-1  
        # Using the numerically more stable Joseph form:  
        I_KH = np.eye(2) - np.outer(K, self.H)  
        self.P = I_KH @ self.P @ I_KH.T + np.outer(K, self.R) @ np.outer(K, self.H).T  
        
        self.last_timestamp = current_timestamp  
        
        return self.x[0]  