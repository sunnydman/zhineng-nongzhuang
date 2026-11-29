# 智能农装 · 芒果疏果机器人

三块处理器统一在同一个仓库管理（纯 PlatformIO + MicroPython，不再使用 Arduino IDE）：

```text
左 OpenMV (openmv/)        ── Serial2 ($HV3 芒果/果树) ──┐
                                                         ├──▶ Mega 2560 (chassis/)
右 OpenMV (openmv_carpet/) ── Serial3 ($CP1 地面毛毯) ───┘     ├─ 4 路麦轮电机 + 4 路编码器
                                                               ├─ 4 路超声 (F/B/L/R) + HWT101CT 陀螺仪
                                                               └─ D35 单工作舵机 (高果25° / 低果55° / 收回150°)
```

## 一、平时只需要关注这 4 个位置

| 目的 | 打开哪个文件 / 环境 | 说明 |
| :--- | :--- | :--- |
| **底盘与击打调参** | [`chassis/include/tune_params.h`](chassis/include/tune_params.h) | 所有速度、停距、平移距离、舵机角度全集中在这 ~90 行 |
| **左相机视觉调参** | [`openmv/config.py`](openmv/config.py) | 青果/树枝/黄果 LAB 阈值、中线 `185`、近果尺寸门槛 |
| **右相机毛毯调参** | [`openmv_carpet/main.py`](openmv_carpet/main.py) | 毛毯 LAB 阈值与触发占比 |
| **硬件接线/引脚查询** | [`chassis/include/board_pins.h`](chassis/include/board_pins.h) | 引脚映射与物理常数（接好线基本不用动） |

## 二、PlatformIO 双环境一键切换（零互相干扰）

在 VS Code 左侧 PlatformIO 面板（或在 `chassis/` 目录执行命令）直接二选一，**再也不用手工改宏开关**：

- **正式比赛版（`match`，默认）**：仅编译 `drivers/` + `control/` + `apps/match/`，极简快烧（~44 KB，约 13 秒），不包含任何测试代码。
  ```powershell
  cd chassis
  pio run -e match -t upload --upload-port COM9
  ```
- **硬件体检版（`diag`）**：仅编译 `drivers/` + `control/` + `apps/diag/`，**永远上电安全待机不自启**，内置 `W` 测单轮、`E`/`DIAG` 查编码器、`U` 实时遥测、`MV`/`MVRAW` 查双相机、`SV` 测舵机等全套命令。
  ```powershell
  cd chassis
  pio run -e diag -t upload --upload-port COM9
  ```

每次编译会自动把当前 Git 版本号与编译时间写入固件，开机串口第一行会打印：
`[BOOT] FW=v1-4bb25c3 env=match built=11-29 19:08` —— 一眼确认板子里烧的是哪一版。

## 三、烧录与 Git 防踩坑 3 条铁律

1. **烧 `match` 前关 12V，发车前拔 USB**：烧完 `match` 后必须**彻底拔掉 USB 线**放到启动区再开 12V（防止 Mega 靠 USB 5V 在桌上提前跑完 3 秒倒计时）。
2. **OpenMV 同步后按 `RST`**：拷贝 `openmv/` 到左相机 `E:\` 盘并拔掉 USB 后，小车上电按一下 OpenMV 实体 `RST` 键。
3. **版本切换与回退**：
   - 看当前改了哪几行：点 VS Code 左侧 **源代码管理** 面板直接看红绿对比；
   - 切回历史稳定版（如 `v1`、`v2`）：`git checkout v1`（或开新分支 `git switch -c try-v1 v1` 绝不覆盖旧版）。
