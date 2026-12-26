# Dart_Stand_2027 飞镖架电控架构说明文档

> **适用版本**：2027 赛季 RoboMaster 飞镖架电控固件（截至 2026-12-15 代码基线）  
> **主控平台**：STM32F427IIH6（RoboMaster Type-A 开发板，180 MHz Cortex-M4F，192 KB RAM + 64 KB CCMRAM，2048 KB Flash）  
> **操作系统**：FreeRTOS V10.3.1（CMSIS-RTOS V2，`heap_4` 15 KB，1 kHz Tick）  
> **构建工具**：CMake + Ninja + `arm-none-eabi-gcc`（C11，硬浮点 `fpv4-sp-d16`）

---

## 1. 系统总体架构

整个固件采用 **中断采集 + 高优先级闭环控制 + 次高优先级安全限位 + 低优先级业务状态机** 的四层结构：

```mermaid
flowchart LR
    subgraph ISR["硬件中断层 (NVIC Priority = 5)"]
        CAN1_RX["CAN1 FIFO0 中断 - 0x201/202/203 + DM 0x41"]
        CAN2_RX["CAN2 FIFO1 中断 - 0x201/203 + F103 0x11~0x14"]
        UART1_RX["USART1 DMA 空闲中断 - WBUS 遥控器 25B 帧"]
    end

    subgraph CTRL["高优先级实时控制层"]
        PID["Task_PID_calcul (Normal2, 1ms) - 多圈解算/串级PID/CAN发送"]
        SW["Micro_Switch (Normal1, 1ms) - 8路开关25ms消抖/归零/急停"]
    end

    subgraph BIZ["业务状态机层 (Normal, 1ms)"]
        BELT["Task_Timing_bel - 手动自动挡/同步带/扳机舵机/F103映射"]
        WIND["Task_4310 - 大风车装弹状态机/总线舵机/DM4310保活"]
    end

    subgraph ACT["执行器与外设"]
        DJI1["CAN1: 扳机2006 / 风车2006 / Yaw3508"]
        DJI2["CAN2: 同步带3508 ×2"]
        DM["CAN1: 达妙 DM4310 (ID 0x0A)"]
        SERVO["TIM4 扳机舵机 & USART6 总线舵机 ×3"]
        DBG["UART7 VOFA+ 波形调试"]
    end

    CAN1_RX -->|原始角/转速/DM_ERR| PID
    CAN2_RX -->|原始角/转速| PID
    CAN2_RX -->|D1~D4 Force/Yaw| BELT
    UART1_RX -->|g_rc / flag_RC| BELT

    SW -->|zero_position / to_position / Motor_Stop| PID
    SW -->|归零完成门控| BELT
    SW -->|归零完成门控| WIND

    BELT <-->|Windmill_flag / flag_3508_back / back_zero_begin| WIND
    BELT -->|target_position| PID
    WIND -->|target_position| PID

    PID -->|0x200 电流帧 / 全0卸力| DJI1
    PID -->|0x200 电流帧 / 全0卸力| DJI2
    BELT -->|位置指令 0x10A| DM
    WIND -->|位置指令/10ms保活 0x10A| DM
    BELT -->|PWM| SERVO
    WIND -->|USART6 DMA| SERVO
    WIND -.->|JustFloat| DBG
```

---

## 2. 硬件资源与接线拓扑

### 2.1 CAN 总线分配

| 总线 | 引脚 | 滤波器 Bank / FIFO | 设备 | 控制帧 ID / 槽位 | 反馈 ID | 减速比 | 代码变量前缀 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **CAN1** | PD0 RX / PD1 TX | Bank 1 (`0x200/0x7F0`) → FIFO0 | 扳机 M2006 (ID1) | `0x200` `[0..1]` | `0x201` | 36:1 | `DJI_2006_*_0` |
| **CAN1** | PD0 RX / PD1 TX | Bank 1 (`0x200/0x7F0`) → FIFO0 | 大风车 M2006 (ID2) | `0x200` `[2..3]` | `0x202` | 36:1 | `DJI_2006_*` |
| **CAN1** | PD0 RX / PD1 TX | Bank 1 (`0x200/0x7F0`) → FIFO0 | Yaw 轴 M3508 (ID3) | `0x200` `[4..5]` | `0x203` | 19:1 (实为 19.203) | `DJI_3508_*_1` |
| **CAN1** | PD0 RX / PD1 TX | Bank 2 (`0x041/0x7FF`) → FIFO0 | 达妙 DM4310 (风车转位) | `0x10A` (位置模式) | `0x41` | 10:1 (电机内置) | `DM_WINDMILL_ID (0x0A)` |
| **CAN2** | PB12 RX / PB13 TX | Bank 16 (`0x200/0x7F0`) → FIFO1 | 同步带 M3508-1 (ID1) | `0x200` `[0..1]` | `0x201` | 19:1 | `DJI_3508_*` |
| **CAN2** | PB12 RX / PB13 TX | Bank 16 (`0x200/0x7F0`) → FIFO1 | 同步带 M3508-2 (ID3) | `0x200` `[4..5]` | `0x203` | 19:1 | `DJI_3508_*_0` |
| **CAN2** | PB12 RX / PB13 TX | Bank 15 (`0x010/0x7F0`) → FIFO1 | STM32F103C8T6 飞镖参数 | 只接收 | `0x11`~`0x14` | — | `D1~D4_Data_*` |

> **硬件实测规范（重要）**：
> - **大疆电调 CAN 口线序**：靠内侧 = **CAN_H（高）**，靠外侧 = **CAN_L（低）**。
> - **大疆电机转向定义**：面向输出轴端，**正值（速度/位置）= 顺时针（CW）**，**负值 = 逆时针（CCW）**。
> - **同步带安装**：`0x201` 与 `0x203` 两台 3508 输出轴相对安装，运动方向互为相反数。
> - **达妙 CAN ID 选型**：`0x0A < 0x10`，避免低 8 位污染反馈字节 `D[0]` 的高 4 位错误码，同时避开大疆 `0x00~0x08` 与 C620 异常帧 `0x01`/`0xC1`。

### 2.2 串口、定时器与 GPIO 映射

| 外设 | 引脚 | 配置参数 | 功能 |
| :--- | :--- | :--- | :--- |
| **USART1** | PB6 TX / PB7 RX | 100000 bps, 9B (8E2), DMA2_Stream2 RX | 天地飞 WBUS (25B) / 大疆 DBUS (18B) 遥控器接收 |
| **USART6** | PG14 TX / PG9 RX | 115200 8N1, DMA2_Stream6 TX | 众灵总线舵机 ×3（放镖，ID 0/1/2，ASCII `#00xP1000T0650!`） |
| **UART7** | PE8 TX / PE7 RX | 115200 8N1, DMA1_Stream1 TX / Stream3 RX | VOFA+ JustFloat 调试波形输出 |
| **TIM4 CH1** | PD12 | PSC=179, ARR=19999 (25Hz / 40ms, 2μs/tick) | 扳机舵机 PWM（`780`=上膛，`620`=发镖） |
| **TIM5 CH1~3** | PH10~PH12 | PSC=179, ARR=19999（未启动） | 历史风车舵机预留（已改总线舵机） |
| **GPIOG 1~8** | PG1~PG8 | 推挽输出，默认 `SET`（灭） | A 板 8 颗调试 LED（低电平点亮） |
| **TIM14** | 内部定时器 | 1 kHz 中断 | HAL 时基 `uwTick`（避免与 FreeRTOS SysTick 冲突） |

### 2.3 三脚微动开关（SPDT）引脚映射

接线方式：`COM` → GND，`NO` → MCU 引脚（配置 `GPIO_PULLUP`，按下为低电平 `GPIO_PIN_RESET`，连续 25ms 消抖触发）。

| 引脚 | 对应机构与电机 | 作用 | 第 1 次触发动作 | 第 2 次触发动作 |
| :--- | :--- | :--- | :--- | :--- |
| **PF0** | 大风车 M2006 (`0x202`) | 上限位 + 零点标定 | 标定 `zero_position_2006`，退至 `zero - 124°`，切位置环 | 置 `Motor_Stop = 1` 全机急停 |
| **PF1** | 大风车 M2006 (`0x202`) | 下限位 | 直接置 `Motor_Stop = 1` 全机急停 | — |
| **PE4** | 扳机 M2006_0 (`0x201`) | 上限位 + 零点标定 | 标定 `zero_position_2006_0`，退至 `zero - 124°`，切位置环 | 置 `Motor_Stop = 1` 全机急停 |
| **PE5** | 扳机 M2006_0 (`0x201`) | 下限位 | 直接置 `Motor_Stop = 1` 全机急停 | — |
| **PE12** | 同步带 M3508 (`0x201`) | 上限位 + 零点标定 | 标定 `zero_position_3508`，退至 `zero + 124°`，切位置环 | 置 `Motor_Stop = 1` 全机急停 |
| **PE6** | 同步带 M3508_0 (`0x203`) | 上限位 + 零点标定 | 标定 `zero_position_3508_0`，退至 `zero - 124°`，切位置环 | 置 `Motor_Stop = 1` 全机急停 |
| **PB0** | Yaw M3508_1 (`0x203`) | 左限位 + 零点标定 | 标定 `zero_position_3508_1`，退至 `zero - 124°`，切位置环 | 置 `Motor_Stop = 1` 全机急停 |
| **PC2** | Yaw M3508_1 (`0x203`) | 右限位 | 直接置 `Motor_Stop = 1` 全机急停 | — |

---

## 3. 代码目录与模块职责

```text
Dart_Stand_2027/
├── Core/                      # CubeMX 生成的芯片初始化与 RTOS 入口
│   ├── Inc/FreeRTOSConfig.h   # RTOS 内核配置（1kHz、15KB Heap、MaxSyscall=5）
│   └── Src/
│       ├── main.c             # 外设/CAN滤波器/WBUS/DM4310/PID 初始化与启动调度
│       ├── freertos.c         # 5 个 FreeRTOS 任务创建与属性定义
│       ├── can.c / usart.c / tim.c / gpio.c / dma.c / stm32f4xx_it.c
├── FR_Task/                   # FreeRTOS 业务任务层
│   ├── Src/PID_calculate.c    # [Normal2] 5 电机多圈解算、串级 PID、0x200 发送与急停卸力
│   ├── Src/Micro_Switch.c     # [Normal1] 8 路限位消抖、零点标定、Motor_Stop 急停判定
│   ├── Src/Timing_belt.c      # [Normal]  遥控器手动/自动挡、同步带、扳机舵机、F103 映射
│   └── Src/Windmill_4310.c    # [Normal]  大风车 3 工位装弹状态机、总线舵机、4310 保活、VOFA
├── My_Can/                    # CAN 驱动与中断接收分发
│   └── Src/drv_can.c          # CAN_Init、滤波器配置、CAN_Send_Data、FIFO0/FIFO1 回调
├── DM_Motor/                  # 达妙 DM4310 协议封装
│   └── Src/DM_Motor.c         # 模式设置(0x7FF)、使能/失能、位置速度帧(0x100+ID)
├── PID/                       # 通用位置式 PID 算法库
│   └── Src/PID.c              # PID_SET_Speed / PID_SET_Position（带积分限幅与输出限幅）
├── Wfly/                      # 天地飞 W.BUS (兼容 S.BUS) 接收机协议栈
│   └── Src/RC.c               # 64B 滑动窗解析 16 通道、丢帧/失控检测、flag_RC 更新
├── Others/                    # 辅助模块与全局宏
│   ├── Inc/define_files.h     # PI 与 5 电机 Start_Position_* 初始位宏
│   ├── Src/darts.c            # F103 4 发飞镖 Force/Yaw 联合体存储与 Dart_ID_state
│   └── Src/RC_remoto_control.c# 备用大疆 DBUS 解析（通过 RC_USE_WBUS 宏切换）
└── VOFA/                      # VOFA+ 上位机 JustFloat 协议发送封装
    └── Src/vofa.c             # 可变参 float 打包 + DMA 发送
```

---

## 4. 任务调度与并发模型

### 4.1 FreeRTOS 任务清单

| 任务名 | 入口函数 | 优先级 (CMSIS) | 栈大小 | 调度周期 | 备注 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `Task_PID_calcul` | `Task_PID_calculate_task` | `osPriorityNormal2` (最高) | 512 B | `osDelay(1)` | 1 kHz 闭环与 CAN 发送 |
| `Micro_Switch` | `Micro_Switch_begin` | `osPriorityNormal1` (次高) | 512 B | `osDelay(1)` | 限位扫描与急停 |
| `Task_Timing_bel` | `Task_Timing_belt_start` | `osPriorityNormal` | 512 B | `osDelay(1)` | 主模式控制与自动发射序列 |
| `Task_4310` | `Task_4310_start` | `osPriorityNormal` | 512 B | `osDelay(1)` | 风车状态机 + 10ms DM 保活 + 50ms VOFA |
| `defaultTask` | `StartDefaultTask` | `osPriorityNormal` | 512 B | `osDelay(1)` | 空任务（可降频或移除） |

### 4.2 关键跨任务 / 跨中断共享数据

| 变量组 | 写方 | 读方 | `volatile` 状态 |
| :--- | :--- | :--- | :--- |
| `flag_FIF0`, `flag_2006*`, `flag_3508*`, `actuall_*_raw` | CAN1/CAN2 中断 | `Task_PID_calcul` | 已加 |
| `DM_ERR` | CAN1 FIFO0 中断 | `Task_4310` (VOFA) | 已加 |
| `D1~D4_Data_Force/Yaw`, `Dart_ID_state` | CAN2 FIFO1 中断 | `Task_Timing_bel` | 已加 |
| `g_rc`, `flag_RC` | USART1 空闲中断 | `Task_Timing_bel` | `flag_RC` 已加，`g_rc` 未加 |
| `to_position_*`, `zero_position_*`, `Motor_Stop` | `Micro_Switch` | `Task_PID_calcul` / `Timing_belt` / `Windmill_4310` | 已加 |
| `Windmill_flag`, `Windmill_Target`, `flag_3508_back`, `back_zero_begin` | `Timing_belt` ↔ `Windmill_4310` | 双向交互 | 已加 |

---

## 5. 核心业务流程

### 5.1 上电初始化与自动归零时序

```mermaid
sequenceDiagram
    participant Main as main.c
    participant SW as Micro_Switch
    participant PID as Task_PID_calcul
    participant BIZ as Timing_belt & Windmill_4310

    Main->>Main: 外设/CAN滤波器/WBUS/TIM4 初始化
    Main->>Main: DM4310 使能位置模式并归零 (0.0 rad)
    Main->>PID: 初始化 5 组 PID + 设置归零初速度 (to_position_* = 0)
    Main->>Main: osKernelStart()

    loop 归零阶段 (任一 to_position_* == 0)
        PID->>PID: 仅运行内环速度环，驱动各轴向限位开关移动
        BIZ->>BIZ: 门控阻塞，不响应遥控器（DM 10ms 保活照常）
        SW->>SW: 1ms 轮询 8 路 GPIO（25ms 消抖）
    end

    SW->>PID: 某轴第1次触发上限位：记 zero_position_*，设目标 Start_Position_*，清积分，置 to_position_* = 1
    PID->>PID: 切入位置+速度串级 PID，退离限位 124° 待命
    Note over SW,BIZ: 5 个电机全部完成标定后，门控打开进入正常遥控模式
    SW-->>PID: 任一下限位触发或上限位第2次触发 → Motor_Stop = 1 → 发全0电流卸力
```

### 5.2 自动挡单发与风车协同状态机（`SA > 1500`）

```mermaid
stateDiagram-v2
    [*] --> Case0_Idle: 归零完成 / 发镖结束
    Case0_Idle --> Case1_BeltForward: SD下拨上升沿\n4310 +60° & Windmill_flag++
    Case1_BeltForward --> Case2_WaitLoad: 双同步带到达 Start±240° (±50°)
    state Case2_WaitLoad {
        [*] --> Drop2006: 风车2006下压 -400°
        Drop2006 --> ReleaseDart: 到位(<10°)后 1.3s\nUSART6 发总线舵机放镖
        ReleaseDart --> Lift2006: 2.7s 后风车2006回 Start位
        Lift2006 --> BeltRetract: 4.3s 后置 flag_3508_back=1\n同步带退至 Start±460°\n2006回位后 4310再转+60°
        BeltRetract --> ReadyReturn: 同步带到位(±50°) 置 back_zero_begin=1
    }
    Case2_WaitLoad --> Case3_Fire: 同步带回 Start位 (±50°)
    Case3_Fire --> Case0_Idle: 扳机舵机 620 发镖保持 500ms\n→ 回 780 上膛
```

---

## 6. 通信协议速查

### 6.1 遥控器 W.BUS（天地飞 ET08A + RF206S）
- **帧结构**：25 字节，`0x0F` 帧头 + 16×11bit 通道数据 + 标志字节（bit2 丢帧 / bit3 失控）+ `0x00` 帧尾。
- **通道范围**：最小 `353` / 中位 `1024` / 最大 `1694`（未开遥控器初始为 `0`）。
- **核心通道**：`ch[2]` 左杆上下（更新 `flag_RC`）、`ch[4]` 左两档 **SA**（`<600` 手动 / `>1500` 自动）、`ch[7]` 右两档 **SD**（手动扳机 / 自动触发）。

### 6.2 F103C8T6 飞镖参数帧（CAN2）
- **ID**：`0x11` / `0x12` / `0x13` / `0x14`（对应 1~4 号镖）。
- **负载（8 字节小端）**：`D[0..3]` = `float Force`（目标发力位置），`D[4..7]` = `float Yaw`（目标偏航位置）。

### 6.3 达妙 DM4310（CAN1）
- **控制帧**：位置速度模式 StdID = `0x100 + DM_WINDMILL_ID` = `0x10A`，`D[0..3]` = 位置 `float` (rad)，`D[4..7]` = 限速 `float` (rad/s)。
- **反馈帧**：StdID = `0x41`，`D[0] = (CAN_ID & 0x0F) | (ERR << 4)`；ERR：`0` 失能、`1` 使能、`8` 超压、`9` 欠压、`A` 过流、`B` MOS 过温、`C` 线圈过温、`D` 通讯丢失、`E` 过载。
