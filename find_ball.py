import sensor, image



def get_ball_coords(img,BALL_THRESHOLD):
    """
    视觉识别封装函数
    参数: img - 传入 sensor.snapshot() 捕获到的图像对象
    返回值: 如果识别到球，返回坐标元组 (cx, cy)；否则返回 None
    """
    # 1. 寻找色块 (使用面积过滤与合并逻辑)
    blobs = img.find_blobs([BALL_THRESHOLD], pixels_threshold=100, area_threshold=100, merge=True)

    if not blobs:
        return None

    # 2. 内部辅助逻辑：身材审核（筛选最像球的色块）
    max_size = 0
    target_blob = None

    for blob in blobs:
        # 计算长宽比
        ratio = blob.w() / blob.h()
        # 过滤掉长条形干扰物 (0.6 - 1.5 之间接近圆形/正方形)
        if 0.6 < ratio < 1.5:
            if blob.pixels() > max_size:
                target_blob = blob
                max_size = blob.pixels()

    # 3. 返回识别结果
    if target_blob:
        # 在图像上画框，即便在封装函数内，这也有利于在 IDE 中通过预览图实时调试
        img.draw_rectangle(target_blob.rect(), color=(255, 0, 0))
        img.draw_cross(target_blob.cx(), target_blob.cy(), color=(0, 255, 0))

        return (target_blob.cx(), target_blob.cy())

    return None

# ================= 使用示例 =================
# while True:
#     img = sensor.snapshot()
#     coords = get_ball_coords(img)
#     if coords:
#         print("球的位置:", coords[0], coords[1])
#     else:
#         print("未发现目标")
