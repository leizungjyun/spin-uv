"""
2021.08.16
author:alian
function: 测试自己的数据集，并保存成检测结果图
"""
import torch, os, cv2
from model.model import parsingNet
from utils.common import merge_config
from utils.dist_utils import dist_print
import torch
import time
import scipy.special, tqdm
import numpy as np
import torchvision.transforms as transforms
from data.dataset import LaneTestDataset
from data.constant import culane_row_anchor, tusimple_row_anchor
from sklearn.linear_model import Ridge
from sklearn.preprocessing import PolynomialFeatures

# 指定测试的配置信息
backbone = '18'  # 骨干网络
dataset = 'mine'  # 数据集类型
griding_num = 100  # 网格数
cls_num_per_lane = 56
row_anchor = tusimple_row_anchor
test_model = 'tusimple_18.pth'  # 预训练模型路径 tusimple_18.pth
data_save = 'output/2'  # 保存检测结果图路径
data_root = 'lane_img'  # 自定义测试路径

# griding_num = 200  # 网格数
# cls_num_per_lane = 18
# row_anchor = culane_row_anchor
# test_model = 'culane_18.pth'  # 预训练模型路径 culane_18.pth
# data_save = 'output_culane'  # 保存检测结果图路径


import torch
from PIL import Image
import os
import numpy as np
import cv2
import glob


def loader_func(path):
    return Image.open(path)


class TestDataset(torch.utils.data.Dataset):
    def __init__(self, path, img_transform=None):
        super(TestDataset, self).__init__()
        self.path = path
        self.img_transform = img_transform

    def __getitem__(self, index):
        name = glob.glob('%s/*.jpg'%self.path)[index]
        img = loader_func(name)

        if self.img_transform is not None:
            img = self.img_transform(img)

        return img, name

    def __len__(self):
        return len(glob.glob('%s/*.jpg'%self.path))

if __name__ == "__main__":
    torch.backends.cudnn.benchmark = True  # 加速

    dist_print('start testing...')
    assert backbone in ['18', '34', '50', '101', '152', '50next', '101next', '50wide', '101wide']

    net = parsingNet(pretrained=False, backbone=backbone, cls_dim=(griding_num + 1, cls_num_per_lane, 4),
                                    use_aux=False).cuda() # we dont need auxiliary segmentation in testing

    cam = cv2.VideoCapture('./video/2.mp4')
    currentframe = 0
    while True:
        ret, frame = cam.read()
        if not ret:
            break

        if currentframe % 20 == 0:
            filename = './lane_img/frame' + str(currentframe).zfill(4) + '.jpg'
            cv2.imwrite(filename, frame)
        
        currentframe += 1
    cam.release()

    state_dict = torch.load(test_model, map_location='cpu')['model']
    compatible_state_dict = {}
    for k, v in state_dict.items():
        if 'module.' in k:
            compatible_state_dict[k[7:]] = v
        else:
            compatible_state_dict[k] = v

    net.load_state_dict(compatible_state_dict, strict=False)
    net.eval()
    # 图像格式统一：(288, 800)，图像张量，归一化
    img_transforms = transforms.Compose([
        transforms.Resize((288, 800)),
        transforms.ToTensor(),
        transforms.Normalize((0.485, 0.456, 0.406), (0.229, 0.224, 0.225)),
    ])

    datasets = TestDataset(data_root, img_transform=img_transforms)

    timesum = 0
    sum = 0
    loader = torch.utils.data.DataLoader(datasets, batch_size=1, shuffle = False, num_workers=1)  # 加载数据集
    for data_i, data in enumerate(tqdm.tqdm(loader)):  # 进度条显示进度
        if data_i > 5:
            start = time.time()

        imgs, names = data  # imgs:图像张量，图像相对路径：
        imgs = imgs.cuda()  # 使用GPU

        with torch.no_grad():  # 测试代码不计算梯度
            out = net(imgs)  # 模型预测 输出张量：[1,101,56,4]

        col_sample = np.linspace(0, 800 - 1, griding_num)
        col_sample_w = col_sample[1] - col_sample[0]


        out_j = out[0].data.cpu().numpy()  # 数据类型转换成numpy [101,56,4]
        out_j = out_j[:, ::-1, :]  # 将第二维度倒着取[101,56,4]
        prob = scipy.special.softmax(out_j[:-1, :, :], axis=0)  # [100,56,4]softmax 计算（概率映射到0-1之间且沿着维度0概率总和=1）
        idx = np.arange(griding_num) + 1  # 产生 1-100
        idx = idx.reshape(-1, 1, 1)  # [100,1,1]
        loc = np.sum(prob * idx, axis=0)  # [56,4]
        out_j = np.argmax(out_j, axis=0)  # 返回最大值的索引
        loc[out_j == griding_num] = 0  # 若最大值的索引=griding_num，归零
        out_j = loc  # [56,4]

        lane_colors = [
            (0, 0, 255),    # 红色
            (0, 255, 0),    # 绿色
            (255, 0, 0),    # 蓝色
            (0, 255, 255)   # 青色
        ]
        vis = cv2.imread(os.path.join(names[0]))  # 读取图像 [720,1280,3]
        img_h, img_w = vis.shape[:2]

        valid_points_l = [] # 左车道
        valid_points_r = [] # 右车道
        for i in range(out_j.shape[1] - 1):  # 遍历列
            # 筛选出点数大于阈值的两条车道线
            if np.sum(out_j[:, i] != 0) >= 20 and np.sum(out_j[:, i+1] != 0) >= 20:
                for k in range(out_j.shape[0]):  # 遍历行
                    # 左车道
                    if out_j[k, i] > 0:
                        # 计算实际图像坐标
                        x = int(out_j[k, i] * col_sample_w * img_w / 800) - 1
                        y = int(img_h * (row_anchor[cls_num_per_lane - 1 - k] / 288)) - 1
                        valid_points_l.append((x, y))
                        cv2.circle(vis,(x, y),5,(0, 255, 255),-1)
                    # 右车道
                    if out_j[k, i+1] > 0:
                            # 计算实际图像坐标
                            x = int(out_j[k, i+1] * col_sample_w * img_w / 800) - 1
                            y = int(img_h * (row_anchor[cls_num_per_lane - 1 - k] / 288)) - 1
                            valid_points_r.append((x, y))
                            cv2.circle(vis,(x, y),5,(0, 255, 255),-1)

                # 提取x和y坐标
                y_coords_l = np.array([p[1] for p in valid_points_l], dtype=np.float32)
                x_coords_l = np.array([p[0] for p in valid_points_l], dtype=np.float32)
                y_coords_r = np.array([p[1] for p in valid_points_r], dtype=np.float32)
                x_coords_r = np.array([p[0] for p in valid_points_r], dtype=np.float32)

                # 带L2正则化的最小二乘拟合
                X_1 = np.vstack([y_coords_l**2, y_coords_l, np.ones_like(y_coords_l), np.zeros_like(y_coords_l), np.zeros_like(y_coords_l)]).T
                X_2 = np.vstack([y_coords_r**2, np.zeros_like(y_coords_r), np.zeros_like(y_coords_r), y_coords_r, np.ones_like(y_coords_r)]).T
                X = np.vstack([X_1, X_2])
                XTX = X.T @ X
                lambda_list = [10**-2.5, 10**-3.5, 0, 10**-3.5, 0]  # 正则化系数
                XTX_reg = XTX + np.diag(lambda_list)
                coeffs = np.linalg.inv(XTX_reg) @ X.T @ np.hstack([x_coords_l, x_coords_r])

                # 生成拟合曲线
                y_fit_l = np.arange(y_coords_l[-1], img_h)
                x_fit_l = coeffs[0] * y_fit_l**2 + coeffs[1] * y_fit_l + coeffs[2]
                y_fit_r = np.arange(y_coords_r[-1], img_h)
                x_fit_r = coeffs[0] * y_fit_r**2 + coeffs[3] * y_fit_r + coeffs[4]

                # 如果是主车道就绘制车道曲线
                if x_fit_l[-1] <= img_w/2 and x_fit_r[-1] >= img_w/2:
                    # 绘制拟合曲线
                    for j in range(len(y_fit_l) - 1):
                        x1, y1 = int(x_fit_l[j]), int(y_fit_l[j])
                        x2, y2 = int(x_fit_l[j+1]), int(y_fit_l[j+1])
                        # 确保点在图像范围内
                        if 0 <= x1 < img_w and 0 <= y1 < img_h and 0 <= x2 < img_w and 0 <= y2 < img_h:
                            cv2.line(vis, (x1, y1), (x2, y2), (0, 255, 0), 3)  # 线宽为3
                    for j in range(len(y_fit_r) - 1):
                        x1, y1 = int(x_fit_r[j]), int(y_fit_r[j])
                        x2, y2 = int(x_fit_r[j+1]), int(y_fit_r[j+1])
                        # 确保点在图像范围内
                        if 0 <= x1 < img_w and 0 <= y1 < img_h and 0 <= x2 < img_w and 0 <= y2 < img_h:
                            cv2.line(vis, (x1, y1), (x2, y2), (0, 255, 0), 3)  # 线宽为3

                    ROI_up = int(img_h*0.5)
                    ROI_down = int(img_h - img_h*0.25)
                    y_fit = np.arange(ROI_up , ROI_down)
                    center = (np.sum(coeffs[0] * y_fit**2 + coeffs[1] * y_fit + coeffs[2]) + np.sum(coeffs[0] * y_fit**2 + coeffs[3] * y_fit + coeffs[4]))/(2*len(y_fit))
                    bias = center - img_w/2

                    # 绘制ROI
                    # 创建一个全新的透明层（全黑背景）用于绘制梯形
                    overlay = np.zeros_like(vis, dtype=np.uint8)                    
                    # 逐行绘制梯形
                    for y in range(ROI_up, ROI_down):
                        # 计算当前行的左右边界
                        left_x = coeffs[0] * y**2 + coeffs[1] * y + coeffs[2]
                        right_x = coeffs[0] * y**2 + coeffs[3] * y + coeffs[4]                        
                        # 将x坐标转换为整数并截断到图像范围内
                        left = max(0, min(int(round(left_x)), img_w - 1))
                        right = max(0, min(int(round(right_x)), img_w - 1))                        
                        # 确保左边界小于右边界
                        if left > right:
                            left, right = right, left                            
                        # 在当前行绘制白色线段（梯形的一行）
                        if left <= right:  # 只有当左右边界有效时才绘制
                            overlay[y, left:right+1] = [255, 255, 255]  # 白色                        
                    # 将透明层与原图融合，alpha控制梯形的透明度
                    # 原图保持100%不透明，只调整梯形层的透明度
                    alpha = 0.3  # 梯形透明度（0-1之间）
                    vis = cv2.addWeighted(overlay, alpha, vis, 1 - 0, 0, vis)  # 注意这里是1-0，保持原图完全不透明                    
                    # 在左上角添加文本信息
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    font_scale = 0.7
                    thickness = 2
                    text_color = (255, 255, 255)  # 白色文本                    
                    # 显示center值
                    center_text = f"Center: {center:.2f}"
                    cv2.putText(vis, center_text, (10, 30), font, font_scale, text_color, thickness)                    
                    # 显示bias值
                    bias_text = f"Bias: {bias:.2f}"
                    cv2.putText(vis, bias_text, (10, 60), font, font_scale, text_color, thickness)
                    # 计算平行线所在的高度（ROI区域的中间）
                    line_y = int((ROI_down + ROI_up) / 2)
                    start_x, end_x = (int(round(center)), int(img_w / 2)) if int(img_w / 2) > int(round(center)) else (int(img_w / 2), int(round(center)))
                    # 绘制平行线，线宽设为3
                    cv2.line(vis, (start_x, line_y), (end_x, line_y), (140, 13, 212), 3)
                    # 绘制中心十字
                    cv2.line(vis, (int(img_w / 2)-8, line_y), (int(img_w / 2)+8, line_y), (0, 255, 0), 3)
                    cv2.line(vis, (int(img_w / 2), line_y-8), (int(img_w / 2), line_y+8), (0, 255, 0), 3)
                    break   

        # for i in range(out_j.shape[1]):  # 遍历列
        #     valid_points = []
        #     # 只拟合有效点数量大于20的车道线（过滤噪声）
        #     if np.sum(out_j[:, i] != 0) >= 20:
        #         for k in range(out_j.shape[0]):  # 遍历行
        #             if out_j[k, i] > 0:
        #                 # 计算实际图像坐标
        #                 x = int(out_j[k, i] * col_sample_w * img_w / 800) - 1
        #                 y = int(img_h * (row_anchor[cls_num_per_lane - 1 - k] / 288)) - 1
        #                 valid_points.append((x, y))
        #                 cv2.circle(vis,(x, y),5,(0,255,0),-1)

        #         # 提取x和y坐标
        #         y_coords = np.array([p[1] for p in valid_points], dtype=np.float32)
        #         x_coords = np.array([p[0] for p in valid_points], dtype=np.float32)

        #         # 带L2正则化的最小二乘拟合
        #         X = np.vstack([y_coords**2, y_coords, np.ones_like(y_coords)]).T
        #         XTX = X.T @ X
        #         # lambda_list = [0, 10**-3.5, 10**-2.5]  # 正则化系数
        #         lambda_list = [10**-2.5, 10**-3.5, 0]  # 正则化系数
        #         XTX_reg = XTX + np.diag(lambda_list)
        #         coeffs = np.linalg.inv(XTX_reg) @ X.T @ x_coords

        #         # 生成拟合曲线
        #         y_fit = np.arange(y_coords[-1], img_h)
        #         x_fit = coeffs[0] * y_fit**2 + coeffs[1] * y_fit + coeffs[2]

        #         # 绘制拟合曲线
        #         for j in range(len(y_fit) - 1):
        #             x1, y1 = int(x_fit[j]), int(y_fit[j])
        #             x2, y2 = int(x_fit[j+1]), int(y_fit[j+1])
        #             # 确保点在图像范围内
        #             if 0 <= x1 < img_w and 0 <= y1 < img_h and 0 <= x2 < img_w and 0 <= y2 < img_h:
        #                 cv2.line(vis, (x1, y1), (x2, y2), lane_colors[i], 3)  # 线宽为3

        if data_i > 5:
            end = time.time()
            timesum += (end - start)*1000
            sum += 1
        # 保存检测结果图
        cv2.imwrite(os.path.join(data_save,os.path.basename(names[0])),vis)

    timeavg = timesum/sum
    print("average runtime : %s ms" % timeavg)
