"""H7 Plus 近距离台架测试初值（2026-11-23），不是已完成的实物标定。

依据规则：青绿/奶黄泡沫果，正常果至少55×35mm，绿色树体高410mm。
先按相机离地约300mm、朝向果实、距离约400mm、室内白光补光试拍。
像素尺度估计假定画面横向覆盖约500mm；这不是镜头实测视场。
颜色/曝光/像素参数 origin=assumed，roles=calibration/behavior，maturity=candidate。
权威入口为本文件；改参数后停止并重新运行main.py。
"""

# 图像固定为 QVGA 320×240、RGB565；更改分辨率后重调所有像素参数。
HMIRROR = False
VFLIP = False
WARMUP_MS = 2000
AUTO_CAMERA = True  # 台架预览使用自动曝光、增益及白平衡。
# 以下三项仅在 AUTO_CAMERA=False 时生效，需按实际传感器和光照标定。
# 暗：先增加补光，再把曝光调至15000/20000us；亮：降至8000/5000us。
# 曝光越长运动拖影越大；增益建议先在0~12dB内试，过高会放大噪点。
# RGB初值为中性通道增益，设备实际色偏需用白/灰卡重新调，不能视为标准白平衡。
EXPOSURE_US = 10000
GAIN_DB = 6.0
RGB_GAIN_DB = (0.0, 0.0, 0.0)

# LAB: (L_min,L_max,A_min,A_max,B_min,B_max)，L范围0~100，A/B范围-128~127。
# 实拍标定分离青绿芒果与绿色树枝（B 通道天然分开 15+ 单位）：
#   - 青绿芒果实测：L=56~83, A=-50~-24, B=-2~+11 (中位 +8)
#   - 绿色树枝实测：L=52~84, A=-69~-41, B=+25~+39 (中位 +32)
GREEN_LAB = (30, 95, -55, -16, -12, 20)
YELLOW_LAB = (45, 100, -15, 20, 20, 85)
# 独立树干/枝条阈值：仅匹配偏黄翠绿的树枝 (B>=20)，与青绿果彻底分离，不再粘连成整棵树大块
TREE_LAB = (25, 95, -75, -18, 20, 65)
ROI = (0, 0, 320, 240)  # 全图搜索；贴真实画面边缘的候选仍按下方余量过滤。
GREEN_ROI_MARGIN_PX = 0  # 近距离高果顶端易贴顶边 y=0；水平方向已有 HARVEST_TRACK_HALF_WIDTH_PX 约束。
# 树枝已通过 B 通道与青果分离，开运算半径由 5 降为 2：既去噪又保留青果完整面积并显著提升帧率。
GREEN_OPEN_RADIUS_PX = 2
# 黄果始终检测全图，避免ROI边缘外的黄果漏掉邻近避让。
# 假定横向视场500mm，55×35mm约35×22px；兼顾旋转、遮挡及距离变化，
# 使用较宽的尺寸范围，不把规则的±5%公差直接套成像素阈值。
MIN_PIXELS = 100  # 有效色块像素数；提高可减少噪点，也会漏掉小果/远果。
MIN_AREA = 180  # 外接矩形面积(px²)下限，约13×14px。
MIN_GREEN_SHORT_SIDE_PX = 15  # 剔除台架录像中的微小枝尖；减小可找更远的果。
MIN_GREEN_LONG_SIDE_PX = 19  # QVGA 下略高于空树截图里约16px的枝尖长边。
MAX_AREA = 18000  # 实车近距青果实测约 77x115=8855px²，放宽上限避免近果被判 BIG。
MIN_FILL = 0.48  # 实测青果填充度约 0.74，提高至 0.48 可滤掉上方弧形绿枝。
MIN_ASPECT = 0.40  # min(w,h)/max(w,h)，允许长短轴比到2.5。
YELLOW_MIN_PIXELS = 120  # 滤除枝边约 100px 细碎黄杂点，保留真实黄果禁区。
YELLOW_MIN_AREA = 180  # px²；真实近距黄果通常 >800px²。
YELLOW_STRIP_MAX_HEIGHT_PX = 6  # 只过滤高度不超过6px且宽至少为高3倍的水平条；设0关闭。
YELLOW_MARGIN_PX = 18  # 两色块外框最近距离(px)；约28mm的视场估计值。
STABLE_FRAMES = 2  # 行进中快速锁定（Mega 刹停后还会静止复核 2 帧，不降安全性）。
TRACK_DISTANCE_PX = 65  # 实测近距尺度 ~1.4px/mm，充分覆盖行进单帧位移不丢跟踪。
TRACK_MISSED_FRAMES = 1  # 已确认的果可跨一次漏检重新匹配；漏检帧不输出坐标。

# 台架击打资格初值，单位为 QVGA 像素。果框须完全在判断区内。
STRIKE_REGION = (48, 48, 224, 166)
STRIKE_MIN_SHORT_SIDE_PX = 18  # 增大可拦截更多枝块，也可能错过远处小果。
STRIKE_MIN_LONG_SIDE_PX = 26
# 近排台架初值。按既有工作距估计 22×35px，已放行截图的果框从 1107px² 起。
# 像素数指开运算后绿块的像素。装车固定镜头后，用近远两排实测重调。
STRIKE_MIN_PROJECTED_AREA_PX2 = 750
STRIKE_MIN_VISIBLE_PIXELS = 500
STRIKE_CONFIRM_FRAMES = 2  # 配合 STABLE_FRAMES=2 只需 3 帧(~0.3s)锁定，刹停后再静止复核 2 帧。
STRIKE_MAX_STEP_PX = 55  # 实测 1.4px/mm + 5.5~10Hz 下单帧可达 25~30px，放宽至 55px 杜绝过中线前误清零。
STRIKE_YELLOW_MARGIN_PX = 24  # 击打判断使用更大的图像平面间距。

# 校准脚本无需关闭此项，它不会发送。UART3 对应 H7 Plus 的 P4(TX)、P5(RX)。
UART_ENABLED = True
UART_ID = 3
UART_BAUD = 115200  # 8N1，后续须与Mega端一致。
SEND_PERIOD_MS = 60  # 缩短串口发帧间隔，提升有效更新率。
DRAW = False  # 脱机行进测试关闭画框以提速帧率（需要看图时可临时改回 True）。
DRAW_REJECTED_GREEN = True  # 紫框标出通过最小色块门槛、但未通过形状筛选的绿色块。
PRINT_PERIOD_MS = 1000  # IDE日志限频，避免逐帧打印影响帧率。

# QVGA 首轮初值，不是装车标定。左右相机可各用自己的坐标，先核对高低位。
HARVEST_HIGH_NEAR = (20, 35, 280, 85)
HARVEST_LOW_NEAR = (20, 120, 280, 80)  # 消除 y=120~121 盲缝，并截掉底部 y>200 的绿色树座防误停
# 停车版发送 HV2。旧双边版使用 HV1，需装回旧方向或重新标定。
HARVEST_STOP_MODE = True
HARVEST_CENTER_X_PX = 185  # 覆盖实测对准区 cx=176~205。
HARVEST_CENTER_TOLERANCE_PX = 18  # 闭环微调对中容差 ±18px (~±1.3cm @1.4px/mm)，稳准停在青果正中。
HARVEST_TRACK_HALF_WIDTH_PX = 140  # 全幅提前发现青果（x=45..325），一出现即刻触发刹停微调。
HARVEST_FRUIT_MIN_ASPECT = 0.50  # 停车版短边/长边，过滤细长树干。
# (短边、长边、外框面积、有效绿像素数的下限)：近排实测 ~43x49/1530px，后排隔垄远果 ~14x16/170px；
# 放宽到 (24,30,900,680) 仍高于后排 4 倍以上，同时避免高位/微斜近果被误判 FAR 漏停
HARVEST_HIGH_CLOSE_MIN = (24, 30, 900, 680)
HARVEST_LOW_CLOSE_MIN = (24, 30, 900, 680)
HARVEST_OCCLUSION_FRAMES = 3  # 并入树体时保留上一独立果框，仅作诊断。
# 按两段补光录像试调。强光处近中性的白斑需配合绿色果皮，修复框只作观察。
HARVEST_GLARE_LAB = (94, 100, -16, 16, -12, 18)
HARVEST_GLARE_SKIN_LAB = (68, 97, -67, -17, -20, 23)
HARVEST_GLARE_MIN_PIXELS = 150
HARVEST_WHITE_BLOCK_PIXELS = 850
HARVEST_GLARE_MIN_SHORT_PX = 24
HARVEST_YELLOW_RIM_PAD_PX = 4  # 在白块周边找残留黄皮，避免把隔壁物体算进来。
HARVEST_YELLOW_RIM_MIN_PIXELS = 100
HARVEST_YELLOW_RIM_MIN_RATIO = 0.12  # 残留黄皮像素至少占白块像素的比例。
# 旧双边版的移动触发区。
HARVEST_HIGH_FIRE = (130, 35, 60, 72)
HARVEST_LOW_FIRE = (130, 135, 60, 75)
HARVEST_ENTRY_AREA = 750  # 绿、黄果作为减速信号的外框面积初值 px²
HARVEST_TREE_REGION = (20, 15, 280, 215)
HARVEST_TREE_MIN_AREA = 1200  # 大枝干外框面积 px²（兼容近/远树干稳定触发 tree_visible）
HARVEST_TREE_MIN_PIXELS = 240
HARVEST_TREE_MIN_LONG = 55
HARVEST_TREE_MAX_ASPECT = 0.50
HARVEST_TREE_VERY_LARGE = 10000  # 恢复 10000：开运算前的整棵近树约 12000~20000px²，开运算后的单果仅 ~4300px²
