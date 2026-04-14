import sensor, image

# 定义三个 ROI: (x, y, w, h)
ROIS = [
    (0,  20, 160, 20), # 0: Top ROI (远处预判，提取角度/弯道趋势)
    (0,  60, 160, 20), # 1: Middle ROI (中部过渡)
    (0, 100, 160, 20)  # 2: Bottom ROI (近处保命，提取距离)
]

# 墙面与地面的交界色块阈值 (LAB)


def get_unified_tracking_error(img,WALL_BLOB_THRESHOLD):
    """
    统一的绕墙特征提取函数 (兼容直线与弯道)
    返回值: (rho_err, theta_err) 或 None
    """
    centers = [] # 用于存放三个 ROI 中墙角线的 X 坐标

    for i in range(3):
        # 寻找色块
        blobs = img.find_blobs([WALL_BLOB_THRESHOLD], roi=ROIS[i], pixels_threshold=30, merge=True)
        if blobs:
            # 找到当前区域最大的色块
            largest_blob = max(blobs, key=lambda b: b.pixels())
            centers.append(largest_blob.cx())

            # 画框和十字准星，用于调试
            img.draw_rectangle(largest_blob.rect(), color=(255, 0, 0))
            img.draw_cross(largest_blob.cx(), largest_blob.cy(), color=(0, 255, 0))
        else:
            centers.append(None) # 该区域视野丢失

    # --- 误差融合计算计算 ---
    bot_x = centers[2] # 底部 X 坐标
    top_x = centers[0] # 顶部 X 坐标
    mid_x = centers[1] # 中部 X 坐标

    # 只要近处(Bot)能看到线，车就能继续开
    if bot_x is not None:

        # 1. 计算距离误差 (Rho)
        # 假设画面中心 X=80 是我们期望小车保持的距离
        rho_err = bot_x - 80

        # 2. 计算角度/前瞻误差 (Theta)
        theta_err = 0
        if top_x is not None:
            # 远近偏差：如果线是垂直的，Top 和 Bot 的 X 应该相等。
            # 如果 Top 偏左 (前方左转或车身向右偏)，这个差值就是负的。
            theta_err = top_x - bot_x
        elif mid_x is not None:
            # 如果远方视野丢失，退而求其次用中部数据计算趋势
            # 乘以 1.5 是为了补偿中部的物理距离比较近，角度权重需放大
            theta_err = int((mid_x - bot_x) * 1.5)

        return (rho_err, theta_err)

    # 如果最底下都看不到线了，说明彻底丢失目标（比如遇到了 90 度死角）
    return None
