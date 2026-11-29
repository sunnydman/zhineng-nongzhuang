"""右侧 OpenMV 毛毯识别脚本（接 Mega 2560 Serial3: P4(TX)->R15, P5(RX)->T14, GND->GND）

输出协议（115200 8N1，与 Mega 端 openmv_serial.cpp 完全对齐）：
  $CP1,<seq>,<carpet:0|1>,<ratio_pct>*<XX>\n
  - carpet: 1=识别到毛毯（Mega 自动切毛毯档：130/105 PWM + 卡毯增扭 + 755mm）
            0=平地无毛毯（Mega 保持平地档：120->75 PWM + 690mm 精准落 70cm）
  - ratio_pct: ROI 内命中毛毯阈值的像素占比 (0..100)

【现场 10 秒标定步骤】
1. 把右侧 OpenMV 斜向下装在车身右侧，使 ROI 框正好覆盖右侧车轮即将压上的地面区域；
2. 用 OpenMV IDE 打开本文件点运行，先后对准【平地】和【毛毯】；
3. 看串口终端打印的 `ROI LAB mean=(L, A, B)`，把下面 CARPET_LAB 改成毛毯的 LAB 范围（留 ±15 余量），
   确认平地 ratio < 10%、毛毯 ratio > 35%，保存为 OpenMV 盘根目录 main.py 即可！
"""

import sensor
import time
from pyb import LED, UART

# ==================== 1. 现场标定区（只需改这里） ====================
# 检测区域 ROI = (x, y, w, h)，分辨率 QQVGA (160x120) 帧率高、抗噪稳
# 水平居中对称 (x=32..128, y=52..108)，同时适配右端头(P2/P6/P10)与左端头(P4/P8/P12)镜像视角，
# 避开左右两侧围栏/田垄和上方隔垄远景，精准覆盖前方 0~55cm 即将压上的毛毯区
ROI = (32, 52, 96, 56)

# 实拍标定：卡其黄毛毯 vs 灰蓝地面 LAB 阈值 (L_min, L_max, A_min, A_max, B_min, B_max)
# 实测数据：毛毯 L=41..67 A=-11..0 B=7..26(中位17)；灰地/白垄/黑墙 B 均 <=6
# 用 B_min=11 在实拍灰地/白垄/黑墙均实现 0% 误触发，在毛毯区(含阴影)稳定命中 ~80%
CARPET_LAB = (30, 82, -14, 15, 11, 55)

# 判定毛毯的像素占比门槛（带回差防闪烁：>= ENTER_PCT 判进毛毯，<= EXIT_PCT 判回平地）
CARPET_ENTER_PCT = 20
CARPET_EXIT_PCT = 10
CONFIRM_FRAMES = 2  # 连续确认帧数

# 串口与调试开关（H7 / H7 Plus 均用 UART3: P4=TX, P5=RX）
UART_ENABLED = True
UART_ID = 3
UART_BAUD = 115200
SEND_PERIOD_MS = 60
DRAW_OVERLAY = True      # 脱机跑车可改 False 略微提速
PRINT_PERIOD_MS = 400    # IDE 标定打印间隔 (ms)
# ====================================================================


def encode_cp1(seq, is_carpet, ratio_pct):
    payload = "CP1,%d,%d,%d" % (seq & 0xFFFF, 1 if is_carpet else 0, ratio_pct)
    xor_val = 0
    for b in payload.encode("ascii"):
        xor_val ^= b
    return ("$%s*%02X\n" % (payload, xor_val)).encode("ascii")


sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)  # 160x120
# 必须关闭自动白平衡！否则满屏黄色毛毯会被 AWB 强行漂成灰色导致漏检
sensor.set_auto_whitebal(False)
sensor.set_auto_gain(True)
sensor.skip_frames(time=1000)

uart = UART(UART_ID, UART_BAUD, timeout_char=50) if UART_ENABLED else None
led_red = LED(1)    # 红灯亮 = 识别到黄色毛毯
led_green = LED(2)  # 绿灯亮 = 灰色平地
roi_area = float(ROI[2] * ROI[3])

seq = 0
carpet_state = False
on_streak = 0
off_streak = 0
last_send_ms = 0
last_print_ms = 0

while True:
    img = sensor.snapshot()
    blobs = img.find_blobs([CARPET_LAB], roi=ROI, pixels_threshold=40, area_threshold=40, merge=False)
    hit_pixels = 0
    for b in blobs:
        hit_pixels += b.pixels()

    ratio_pct = int(min(100, (hit_pixels * 100.0) / roi_area))

    if not carpet_state:
        if ratio_pct >= CARPET_ENTER_PCT:
            on_streak += 1
            if on_streak >= CONFIRM_FRAMES:
                carpet_state = True
                on_streak = 0
                off_streak = 0
        else:
            on_streak = 0
    else:
        if ratio_pct <= CARPET_EXIT_PCT:
            off_streak += 1
            if off_streak >= CONFIRM_FRAMES:
                carpet_state = False
                off_streak = 0
                on_streak = 0
        else:
            off_streak = 0

    if carpet_state:
        led_red.on()
        led_green.off()
    else:
        led_red.off()
        led_green.on()

    now_ms = time.ticks_ms()
    if uart is not None and time.ticks_diff(now_ms, last_send_ms) >= SEND_PERIOD_MS:
        last_send_ms = now_ms
        seq = (seq + 1) & 0xFFFF
        uart.write(encode_cp1(seq, carpet_state, ratio_pct))

    if time.ticks_diff(now_ms, last_print_ms) >= PRINT_PERIOD_MS:
        last_print_ms = now_ms
        st = img.get_statistics(roi=ROI)
        print("CP1 carpet=%d ratio=%d%% | ROI LAB mean=(%d,%d,%d) min=(%d,%d,%d) max=(%d,%d,%d)" % (
            1 if carpet_state else 0, ratio_pct,
            st.l_mean(), st.a_mean(), st.b_mean(),
            st.l_min(), st.a_min(), st.b_min(),
            st.l_max(), st.a_max(), st.b_max()))

    if DRAW_OVERLAY:
        color = (255, 40, 40) if carpet_state else (40, 220, 40)
        img.draw_rectangle(ROI, color=color, thickness=2)
        img.draw_string(4, 4, "%s %d%%" % ("CARPET" if carpet_state else "FLAT", ratio_pct), color=color, scale=1)
