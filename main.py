import sensor, image, time
from pyb import UART
import ustruct

# ==========================================
# 1. 传感器与串口初始化
# ==========================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565) # 全局统一使用彩色模式
sensor.set_framesize(sensor.QQVGA)  # 160x120 分辨率
sensor.skip_frames(time = 2000)

# 关闭自动曝光和白平衡，防止帧率掉帧和颜色阈值漂移
sensor.set_auto_exposure(False, exposure_us=20000)
sensor.set_auto_whitebal(False)

# 初始化串口3 (P4=TX, P5=RX)，波特率 115200
uart = UART(3, 115200)

clock = time.clock()

# ==========================================
# 2. 全局常量与阈值定义
# ==========================================
# 状态机常量
STATE_WALL_TRACKING = 0x01  # 模式1：绕墙巡线
STATE_BALL_SEARCH   = 0x02  # 模式2：找乒乓球

# 【重要】请根据你的场地实际光线重新调整这两个 LAB 阈值！
WALL_BLOB_THRESHOLD = (0, 30, -20, 20, -20, 20)  # 墙线/地面的阈值
BALL_THRESHOLD      = (30, 80, 15, 60, 5, 60)    # 乒乓球的阈值

# 墙线识别的 3 个 ROI (x, y, w, h)
ROIS = [
    (0,  20, 160, 20), # Top ROI (远处)
    (0,  60, 160, 20), # Middle ROI (中部)
    (0, 100, 160, 20)  # Bottom ROI (近处)
]
Y_TOP = 30  # 20 + 20/2
Y_MID = 70  # 60 + 20/2
Y_BOT = 110 # 100 + 20/2

# 当前系统状态，默认开机进入绕墙模式
current_state = STATE_WALL_TRACKING

# 需要在实车上动态标定的变量 (留作全局变量，等待赋值)
TARGET_BOT  = 80  # 理想的底部色块中心 X 坐标 (决定离墙距离的锚点)
TARGET_VP_X = 80  # 平行于墙面时，真实灭点的 X 坐标 (消除摄像头偏角)
Y_HORIZON   = 10  # 摄像头的真实地平线 Y 坐标 (由摄像头俯仰角决定)

# ==========================================
# 3. 视觉处理函数封装
# ==========================================

def get_vanishing_point_error(img):
    """
    基于底层位移(测距)与灭点追踪(测角)的终极寻墙函数
    返回: (rho_err, theta_err) 或 None
    """
    centers = []

    # 1. 遍历三个切片区域，寻找墙角色块
    for i in range(3):
        blobs = img.find_blobs([WALL_BLOB_THRESHOLD], roi=ROIS[i], pixels_threshold=30, merge=True)
        if blobs:
            # 找出当前区域内最大的色块作为墙角特征
            largest_blob = max(blobs, key=lambda b: b.pixels())
            centers.append(largest_blob.cx())

            # 画出特征框和十字，方便在 IDE 中实时观察
            img.draw_rectangle(largest_blob.rect(), color=(255, 0, 0))
            img.draw_cross(largest_blob.cx(), largest_blob.cy(), color=(0, 255, 0))
        else:
            centers.append(None)

    # 提取各层的横向坐标
    top_x = centers[0]
    mid_x = centers[1]
    bot_x = centers[2]

    # 只要近处的特征存在，即可维持底盘运算
    if bot_x is not None:

        # 【计算距离误差 (Rho)】
        # 利用同等深度下像素偏移与物理横移成正比的原理
        rho_err = bot_x - TARGET_BOT

        # 【计算角度误差 (Theta)】
        # 利用透视投影直线延长求截距原理
        if top_x is not None:
            # 计算横纵坐标的差值 (dx, dy)
            dx = bot_x - top_x
            dy = Y_BOT - Y_TOP

            # 根据相似三角形计算延长线在地平线高度 (Y_HORIZON) 时的 X 坐标
            vp_x = top_x - (dx / dy) * (Y_TOP - Y_HORIZON)

            # 角度误差即为动态灭点距离校准灭点的差值
            theta_err = int(vp_x - TARGET_VP_X)

            # 绘制虚拟延长线和动态灭点 (仅用于视觉调试验证)
            img.draw_line(bot_x, Y_BOT, int(vp_x), Y_HORIZON, color=(0,0,255), thickness=2)
            img.draw_circle(int(vp_x), Y_HORIZON, 5, color=(255,255,0), fill=True)

        elif mid_x is not None:
            # 降级处理：若丢失顶部视野，降级使用中部视野推算灭点
            dx = bot_x - mid_x
            dy = Y_BOT - Y_MID

            vp_x = mid_x - (dx / dy) * (Y_MID - Y_HORIZON)
            theta_err = int(vp_x - TARGET_VP_X)

            img.draw_line(bot_x, Y_BOT, int(vp_x), Y_HORIZON, color=(0,0,255), thickness=2)
            img.draw_circle(int(vp_x), Y_HORIZON, 5, color=(255,255,0), fill=True)

        else:
            # 特殊路况触发：丢失中上层视野 (例如遇到 90 度直角外弯)
            # 返回极其异常的 9999 让 STM32 触发硬编排的过弯动作
            theta_err = 9999

        return (rho_err, theta_err)

    # 近处特征彻底丢失
    return None


def get_ball_coords(img):
    """
    返回: (cx, cy) 或 None
    """
    blobs = img.find_blobs([BALL_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)
    if not blobs:
        return None

    max_size = 0
    target_blob = None

    for blob in blobs:
        ratio = blob.w() / blob.h()
        if 0.6 < ratio < 1.5: # 身材审核，过滤长条形
            if blob.pixels() > max_size:
                target_blob = blob
                max_size = blob.pixels()

    if target_blob:
        img.draw_rectangle(target_blob.rect(), color=(255, 255, 0))
        img.draw_cross(target_blob.cx(), target_blob.cy(), color=(255, 255, 0))
        return (target_blob.cx(), target_blob.cy())
    return None

# ==========================================
# 4. 串口通信打包函数
# ==========================================
def send_data_packet(cmd_type, val1, val2):
    """
    按照 9 字节协议打包发送数据
    当丢失目标时，发送特殊标记 9999 (0x270F) 让 STM32 知道
    """
    if val1 is None or val2 is None:
        val1, val2 = 9999, 9999

    frame_len = 0x09

    # '<BBhh' 意为: 小端模式, 无符号1字节, 无符号1字节, 有符号2字节, 有符号2字节
    payload = ustruct.pack('<BBhh', frame_len, cmd_type, val1, val2)
    checksum = sum(payload) & 0xFF
    frame = ustruct.pack('<B', 0x2C) + payload + ustruct.pack('<BB', checksum, 0x5B)

    uart.write(frame)

print("=== OpenMV Vision System Ready ===")

# ==========================================
# 5. 主循环状态机
# ==========================================
while(True):
    clock.tick()

    # 1. 监听 STM32 发来的模式切换指令 (假设指令为单字节 0x01 或 0x02)
    if uart.any():
        recv_data = uart.read(1)
        if recv_data[0] == STATE_WALL_TRACKING:
            current_state = STATE_WALL_TRACKING
            print("Switched to: Wall Tracking")
        elif recv_data[0] == STATE_BALL_SEARCH:
            current_state = STATE_BALL_SEARCH
            print("Switched to: Ball Search")

    # 2. 捕获图像
    img = sensor.snapshot()

    # 3. 状态机执行分支
    if current_state == STATE_WALL_TRACKING:
        # 执行找墙逻辑
        result = get_vanishing_point_error(img)
        if result:
            send_data_packet(STATE_WALL_TRACKING, result[0], result[1])
        else:
            send_data_packet(STATE_WALL_TRACKING, None, None) # 告诉 STM32 墙丢了

    elif current_state == STATE_BALL_SEARCH:
        # 执行找球逻辑
        result = get_ball_coords(img)
        if result:
            send_data_packet(STATE_BALL_SEARCH, result[0], result[1])
        else:
            send_data_packet(STATE_BALL_SEARCH, None, None) # 告诉 STM32 球丢了

    # 显示帧率 (测试用，比赛时可注释掉)
    # print("FPS: ", clock.fps())
