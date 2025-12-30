"""
对原始点云进行固定采样和工作区裁剪
"""

import numpy as np

def workspace_mask(points, bounds):
    """
    工作区裁剪函数
    
    Args:
        points: (N, 3) numpy array, 点云
        bounds: (6,) numpy array, 加载自 .npy 的边界 [x_min, x_max, y_min, y_max, z_min, z_max]
        
    Returns:
        mask: (N,) boolean array, 符合要求的点为 True
    """
    mask = (points[:, 0] > bounds[0]) & (points[:, 0] < bounds[1]) & \
           (points[:, 1] > bounds[2]) & (points[:, 1] < bounds[3]) & \
           (points[:, 2] > bounds[4]) & (points[:, 2] < bounds[5])
           
    return mask

def pointcloud_sample(points, num_points):
    """
    对点云进行固定采样，多就随机选取，少就重复采样

    Args:
        points: (N, 3) numpy array, 点云
        bounds: int, 目标固定采样点数
        
    Returns:
        indices: 采样后的点云的索引列表
    """
    N = points.shape[0]

    if N >= num_points:
        # 随机不重复采样
        indices = np.random.choice(N, num_points, replace=False)
    else:
        # 随机重复采样
        indices = np.random.choice(N, num_points, replace=True)

    return indices

def invalid_points_filter(points):
    """
    过滤掉点云中的 Inf, NaN 以及 Z=0 的无效点
    
    Args:
        points: (N, 3) numpy array
        
    Returns:
        valid_points: (M, 3) numpy array
        mask: (N,) boolean array
    """
    # 过滤Inf和NaN
    mask_finite = np.all(np.isfinite(points), axis=1)

    # 过滤0
    mask_nonzero = np.abs(points[:, 2]) > 1e-6

    # 合并掩码
    mask = mask_finite & mask_nonzero

    return mask
