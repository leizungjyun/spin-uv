import yaml
import torch
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
import numpy as np
import argparse
from nomad_utils import load_model, transform_images, to_numpy
from vint_train.training.train_utils import get_action
import os
import time
import cv2
import matplotlib.pyplot as plt  
from matplotlib.animation import FuncAnimation  
import threading

# CONSTANTS
MODEL_WEIGHTS_PATH = "/model_weights"
ROBOT_CONFIG_PATH ="/home/nvidia/code/bike_deploy/python/standalized/config/robot.yaml"
MODEL_CONFIG_PATH = "/home/nvidia/code/bike_deploy/python/standalized/config/models.yaml"
with open(ROBOT_CONFIG_PATH, "r") as f:
    robot_config = yaml.safe_load(f)
MAX_V = robot_config["max_v"]
MAX_W = robot_config["max_w"]
RATE = robot_config["frame_rate"] 
RATE = 15

# GLOBALS
context_queue = []
context_size = None  
trajectory = np.random.randn(8, 2) * 0.5  
trajectory_lock = threading.Lock()  
current_trajectory = None 
chosen_waypoint_plot = None
chosen_waypoint = None
# global q_to_send
cal_q_interval = 0.1
last_steering_angle = 0

# Load the model 
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
print("Using device:", device)

def context_push_Thread(stop_flag, streamer):
    global context_queue
    global context_size
    while not stop_flag.is_set():
        obs = streamer.get_frame()
        if obs is not None:
            obs_img, _ = obs
            # center_crop
            height, width, _ = obs_img.shape
            square_size = height
            start_x = (width - square_size) // 2
            start_y = 0
            square_img = obs_img[start_y:start_y+square_size,   
                        start_x:start_x+square_size, :] 
            # resize
            final_img = cv2.resize(square_img, (96, 96))
            if context_size is not None:
                if len(context_queue) < context_size + 1:
                    context_queue.append(final_img)
                else:
                    context_queue.pop(0)
                    context_queue.append(final_img)
                # cv2.namedWindow('context', cv2.WINDOW_NORMAL)
                # cv2.resizeWindow('context', 360, 360)
                # cv2.imshow('context', cv2.resize(final_img, (360, 360)))
                # cv2.waitKey(1)
            time.sleep(1/RATE)

def nomad_args():
    parser = argparse.ArgumentParser(
        description="Code to run GNM DIFFUSION EXPLORATION on the locobot")
    parser.add_argument(
        "--model",
        "-m",
        default="nomad",
        type=str,
        help="model name (hint: check ../config/models.yaml) (default: nomad)",
    )
    parser.add_argument(
        "--waypoint",
        "-w",
        default=2, # close waypoints exihibit straight line motion (the middle waypoint is a good default)
        type=int,
        help=f"""index of the waypoint used for navigation (between 0 and 4 or 
        how many waypoints your model predicts) (default: 2)""",
    )
    parser.add_argument(
        "--num-samples",
        "-n",
        default=8,
        type=int,
        help=f"Number of actions sampled from the exploration model (default: 8)",
    )
    args = parser.parse_args()
    return args

def cal_steer_angle():
    global chosen_waypoint
    global current_trajectory
    global last_steering_angle
    # 取current_trajectory的第一个点
    if current_trajectory is not None:
        current_waypoint = current_trajectory[0]
        # 计算current_waypoint到chosen_waypoint的夹角，范围为[-pi, pi]
        angle = np.arctan2(chosen_waypoint[1] - current_waypoint[1], chosen_waypoint[0] - current_waypoint[0])/np.pi*180
        # clamp
        delta = angle - last_steering_angle
        clamped_angle = last_steering_angle + max(min(delta, 10), -10)
        final_angle = max(min(clamped_angle, 25), -25)
        return final_angle
    else:
        return 0

def visualize_Thread():  
    """可视化线程函数"""  
    plt.ion()  
    fig, ax = plt.subplots()  
    line, = ax.plot([], [], 'ro-', markersize=8)  
    chosen_waypoint_marker = ax.scatter([], [], color='green', marker='o', s=200)
    ax.set_xlim(-5, 15)  # 初始范围根据实际情况调整  
    ax.set_ylim(-10, 10)  
    ax.grid(True)  
    
    while True:  
        with trajectory_lock:  
            if current_trajectory is not None:  
                # 更新轨迹数据  
                x = current_trajectory[:, 0]  
                y = current_trajectory[:, 1]  
                line.set_data(x, y)  

                # 更新选择的waypoint位置
                if chosen_waypoint is not None:
                    chosen_waypoint_marker.set_offsets(chosen_waypoint)
                
                # 自动调整坐标范围  
                ax.relim()  
                ax.autoscale_view()  
                
                # 重绘图形  
                fig.canvas.draw_idle()  
                fig.canvas.flush_events()  
        
        plt.pause(0.05)  # 控制刷新频率  

def display_trajectories(trajectories, background_image):  
    """  
    将轨迹叠加显示在背景图像上，并将所有轨迹起点锚定在图像下边缘  
    
    参数:  
    trajectories: 形状为(8, 8, 2)的numpy数组，表示8条轨迹，每条轨迹有8个点，每个点是(x,y)坐标  
    background_image: 360×360的背景图像  
    
    返回:  
    result_image: 添加了轨迹的图像  
    """  
    # 检查输入  
    assert trajectories.shape == (8, 8, 2), f"轨迹应为8×8×2的形状，当前为{trajectories.shape}"  
    assert background_image.shape[:2] == (360, 360), f"背景图像应为360×360，当前为{background_image.shape[:2]}"  
    
    # 复制背景图像，避免修改原图  
    result_image = background_image.copy()  
    
    # 获取图像的高度和宽度  
    height, width = result_image.shape[:2]  
    
    # 对所有轨迹点执行旋转变换  
    rotated_trajectories = np.zeros_like(trajectories)  
    for i in range(trajectories.shape[0]):  
        for j in range(trajectories.shape[1]):  
            # 逆时针旋转90度: (x, y) -> (-y, x) 但使用提供的公式  
            rotated_trajectories[i, j, 0] = -trajectories[i, j, 1]  
            rotated_trajectories[i, j, 1] = -trajectories[i, j, 0]  
    
    # 找出所有轨迹起点的最小和最大X坐标  
    start_x_min = min([rotated_trajectories[i, 0, 0] for i in range(8)])  
    start_x_max = max([rotated_trajectories[i, 0, 0] for i in range(8)])  
    
    # 找出所有轨迹点的最小和最大Y坐标  
    y_min_all = np.min(rotated_trajectories[:, :, 1])  
    y_max_all = np.max(rotated_trajectories[:, :, 1])  
    
    # 找出每条轨迹的Y范围  
    y_ranges = []  
    for i in range(8):  
        y_min = min([rotated_trajectories[i, j, 1] for j in range(8)])  
        y_max = max([rotated_trajectories[i, j, 1] for j in range(8)])  
        y_ranges.append(y_max - y_min)  
    
    # 计算最大Y范围，用于缩放  
    max_y_range = max(y_ranges)  
    
    # 计算X轴的缩放因子，使轨迹水平方向适应图像宽度，留出一定边距  
    x_range = start_x_max - start_x_min  
    horizontal_margin = 30  
    scale_x = (width - 2 * horizontal_margin) / x_range if x_range > 0 else 1  
    
    # 计算Y轴的缩放因子，确保最长的轨迹不会超出图像上方  
    bottom_margin = 20  # 距离底部的边距  
    top_margin = 20     # 距离顶部的边距  
    
    # 计算所有轨迹中的最大Y范围  
    all_y_range = y_max_all - y_min_all  
    scale_y = (height - bottom_margin - top_margin) / all_y_range if all_y_range > 0 else 1  
    
    # 选择较小的缩放因子，确保轨迹不会超出图像  
    scale_factor = min(scale_x, scale_y)*0.65
    scale_factor_y = 0.6
    
    # 遍历所有轨迹  
    for i in range(trajectories.shape[0]-1, -1, -1):  
        # 确定轨迹颜色：第一条黄色，其余蓝色 (BGR格式)  
        color = (0, 255, 255) if i == 0 else (255, 0, 0)  
        
        # 计算该轨迹起点在X轴的位置  
        # 所有轨迹的起点都应该位于图像下边缘中心  
        bottom_center_x = width // 2  
        bottom_center_y = height - bottom_margin  
        
        # 计算X方向的偏移量，使轨迹起点位于图像下边缘中心  
        x_offset = bottom_center_x - rotated_trajectories[i, 0, 0] * scale_factor  
        
        # 计算Y方向的偏移量，使轨迹起点位于图像下边缘  
        y_offset = bottom_center_y - rotated_trajectories[i, 0, 1] * scale_factor - 15 
        
        # 绘制轨迹  
        for j in range(trajectories.shape[1] - 1):  
            # 获取当前点和下一个点  
            x1 = int(rotated_trajectories[i, j, 0] * scale_factor + x_offset)  
            y1 = int(rotated_trajectories[i, j, 1] * scale_factor * scale_factor_y + y_offset)  
            x2 = int(rotated_trajectories[i, j+1, 0] * scale_factor + x_offset)  
            y2 = int(rotated_trajectories[i, j+1, 1] * scale_factor * scale_factor_y + y_offset)  
            
            # 绘制线段  
            cv2.line(result_image, (x1, y1), (x2, y2), color, 2)  
        
        # 在每条轨迹的起点和终点绘制圆点  
        start_x = int(rotated_trajectories[i, 0, 0] * scale_factor + x_offset)  
        start_y = int(rotated_trajectories[i, 0, 1] * scale_factor * scale_factor_y + y_offset)  
        end_x = int(rotated_trajectories[i, -1, 0] * scale_factor + x_offset)  
        end_y = int(rotated_trajectories[i, -1, 1] * scale_factor * scale_factor_y + y_offset)  
        
        cv2.circle(result_image, (start_x, start_y), 5, color, -1)  # 起点  
        cv2.circle(result_image, (end_x, end_y), 5, color, -1)     # 终点  
    
    # 显示结果图像  
    cv2.namedWindow('context', cv2.WINDOW_NORMAL)  
    cv2.resizeWindow('context', 360, 360)  
    cv2.imshow('context', result_image)  
    cv2.waitKey(1)  
    # cv2.destroyAllWindows()  

def nomad_Thread(stop_event, shared_human_or_algo, steering_angle):
    args = nomad_args()
    global context_queue
    global context_size
    global trajectory
    global current_trajectory
    global chosen_waypoint_plot
    global chosen_waypoint
    global last_steering_angle

    # load model parameters
    with open(MODEL_CONFIG_PATH, "r") as f:
        model_paths = yaml.safe_load(f)

    model_config_path = model_paths[args.model]["config_path"]
    with open(model_config_path, "r") as f:
        model_params = yaml.safe_load(f)

    context_size = model_params["context_size"]

    # load model weights
    ckpth_path = model_paths[args.model]["ckpt_path"]
    if os.path.exists(ckpth_path):
        print(f"Loading model from {ckpth_path}")
    else:
        raise FileNotFoundError(f"Model weights not found at {ckpth_path}")
    model = load_model(
        ckpth_path,
        model_params,
        device,
    )
    model = model.to(device)
    print("Model to:", device)
    model.eval()

    num_diffusion_iters = model_params["num_diffusion_iters"]
    noise_scheduler = DDPMScheduler(
        num_train_timesteps=model_params["num_diffusion_iters"],
        beta_schedule='squaredcos_cap_v2',
        clip_sample=True,
        prediction_type='epsilon'
    )

    waypoint = None
    sampled_actions = None
    start_time_steer = time.time()
    
    while not stop_event.is_set():
        if shared_human_or_algo.value == 1: # temporarily disable for balancing test
        # if False:
            # get observation: through context thread
            # EXPLORATION MODE
            if (
                    len(context_queue) > model_params["context_size"]
                ):

                obs_images = transform_images(context_queue, model_params["image_size"], center_crop=False)
                obs_images = obs_images.to(device)
                fake_goal = torch.randn((1, 3, *model_params["image_size"])).to(device)
                mask = torch.ones(1).long().to(device) # ignore the goal

                # infer action
                with torch.no_grad():
                    # encoder vision features
                    obs_cond = model('vision_encoder', obs_img=obs_images, goal_img=fake_goal, input_goal_mask=mask)
                    
                    # (B, obs_horizon * obs_dim)
                    if len(obs_cond.shape) == 2:
                        obs_cond = obs_cond.repeat(args.num_samples, 1)
                    else:
                        obs_cond = obs_cond.repeat(args.num_samples, 1, 1)
                    
                    # initialize action from Gaussian noise
                    noisy_action = torch.randn(
                        (args.num_samples, model_params["len_traj_pred"], 2), device=device)
                    naction = noisy_action

                    # init scheduler
                    noise_scheduler.set_timesteps(num_diffusion_iters)

                    start_time = time.time()
                    for k in noise_scheduler.timesteps[:]:
                        # print('k:', k.item(), end='\r')
                        # predict noise
                        noise_pred = model(
                            'noise_pred_net',
                            sample=naction,
                            timestep=k,
                            global_cond=obs_cond
                        )

                        # inverse diffusion step (remove noise)
                        naction = noise_scheduler.step(
                            model_output=noise_pred,
                            timestep=k,
                            sample=naction
                        ).prev_sample
                    # print("time elapsed:", time.time() - start_time)

                naction = to_numpy(get_action(naction))
                
                sampled_actions = np.concatenate((np.array([0]), naction.flatten()))

                naction_selected = naction[0] # change this based on heuristic

                # display obs img and trajectories
                display_trajectories(naction, cv2.resize(context_queue[-1], (360, 360)))

                with trajectory_lock:  
                    current_trajectory = naction_selected.copy()  # 确保使用副本

                chosen_waypoint = naction_selected[args.waypoint]
                # chosen_waypoint_plot = chosen_waypoint.copy()
                # if time.time() - start_time_steer > cal_q_interval:
                
                # q_to_send = cal_steer_angle()
                steering_angle.value = cal_steer_angle()
                # print('last angle: ', last_steering_angle)
                last_steering_angle = steering_angle.value
                # print("转向 in nomad: ", steering_angle.value)
                # print('time: ', time.time() - start_time_steer)
                start_time_steer = time.time()

                # if model_params["normalize"]:
                #     chosen_waypoint *= (MAX_V / RATE)
                waypoint = chosen_waypoint
                # print("Waypoint: ", chosen_waypoint)

# unit test
# if __name__ == "__main__":
#     from utils import RealsenseStreamer

#     # d435i thread
#     stop_flag = threading.Event()  
#     streamer = RealsenseStreamer()  
#     streamer.start()

#     context_thread = threading.Thread(target=context_push_Thread, args=(stop_flag, streamer,))
#     context_thread.start()

#     nomad_thread = threading.Thread(target=nomad_Thread, args=(stop_flag, streamer,))
#     nomad_thread.start()

#     # 启动可视化线程（在主线程运行）  
#     visualize_Thread()  
    
#     nomad_thread.join()  
