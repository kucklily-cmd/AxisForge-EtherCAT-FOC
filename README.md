# AxisForge · EtherCAT 单轴伺服驱动器

基于 STM32G474 和 LAN9252 的裸机 PMSM 伺服固件。每块板负责一个关节的采样、换相和闭环控制，主站负责轨迹规划与多轴协调。支持 D2208、D4006 两套电机参数。

## 硬件与开发环境

| 模块 | 配置 |
| --- | --- |
| 主控 | STM32G474RETx，Cortex-M4F，STM32 HAL |
| 功率控制 | TIM1 三相互补 PWM，CH4 触发 ADC 注入转换 |
| 采样 | ADC1 三相电流，ADC2 母线电压及双路 NTC，温度通过 DMA 采集 |
| 位置反馈 | SPI1 读取 MT6701 的 14 位单圈位置 |
| 从站 | SPI3 连接 LAN9252，PDI 与 SYNC0 外部中断，EtherCAT SSC |
| 工具 | Keil MDK、ARM Compiler 6、TwinCAT |

## 系统架构

```mermaid
flowchart LR
    M[TwinCAT 主站] <-->|EtherCAT| E[LAN9252]
    subgraph MCU[STM32G474]
        N[SSC 与 CiA 402] -->|目标与限幅| F[FOC 闭环]
        F -->|反馈快照| N
        A[同步 ADC] --> F
        G[保护与降额] --> F
        F --> P[TIM1 PWM]
    end
    E <-->|SPI3| N
    P --> B[功率级] --> R[PMSM]
    B -->|电流与母线电压| A
    R --> H[MT6701] -->|SPI1| F
```

## 控制与实时性

上电保持三相输出关闭，利用 256 帧采样检查零偏和噪声。编码器反馈通过跨圈计数和滑窗测速获得机械位置与转速，可选 PLL 跟踪和角度预测。关节位置由电机端编码器及减速比推算，失去多圈基准后需重新回零。

[控制器](FOC/servo/axis_control.c)通过 Clarke、Park 变换得到 d/q 轴电流。位置环产生速度目标，速度环产生转矩电流目标，电流调节器结合反变换及 SVPWM 生成三相输出。PI/PID 调节考虑限幅与积分饱和，速度和转矩偏置可作前馈，可选扰动观测器（DOB）补偿负载扰动。

ADC 中断以 20 kHz 推进控制计算，速度环和位置环默认均为 100 Hz，按整数分频运行。DWT 记录采样、编码器读取、控制计算和 PWM 写入的峰值周期数。从中断入口到写入比较值的设计预算为半个载波周期（25 μs）。主循环处理温度、邮箱通信、参数预计算和 Flash 存储。停机应用参数时切换配置指针，避免中断读取到部分更新的参数。

## EtherCAT 与保护

- [通信管理](FOC/servo/axis_network.c)通过双缓冲向 ADC 中断发布 RxPDO，TxPDO 使用完整的反馈快照。支持 SM 事件和 DC SYNC0 同步，电流环仍由本地定时器触发。
- [CiA 402](FOC/servo/axis_link.c)支持 CSP 位置、CSV 速度、CST 转矩。位置可按总线周期插值，速度和转矩按变化率限制。进入 OP 后仍需满足驱动使能条件，运行中直接更改主站模式会触发故障。
- 主循环通过 SDO 访问[对象字典](docs/objects.md)。参数写入草稿，整组校验通过后才能应用，显式保存时将生效值写入双页 Flash。
- [保护系统](FOC/servo/axis_supervisor.c)检查过流、母线过欠压、反馈丢失、超速和温度。电机与板端温度分别计算降额比例。TIM6 每毫秒检查任务心跳，通信层检查指令过期和同步丢失。按故障类型执行限流、停机或关断并记录原因。

## 工程入口

```text
Core/          启动流程、外设初始化和中断
Bsp/           采样、编码器、PWM 和 LAN9252 驱动
FOC/servo/     控制、标定、保护、通信和存储
Middlewares/   EtherCAT SSC 及硬件适配
tests/         主机回归及 ARM 构建检查
```

1. 用 Keil 打开 [Template.uvprojx](MDK-ARM/Template.uvprojx)，核对 [main.h](Core/Inc/main.h) 的 USER_MOTOR 和采样配置后编译。默认型号为 D2208。
2. 在仓库根目录运行 `python tests/run.py`（Python 3、GCC），用 `python tests/check_arm.py` 检查目标编译和链接。可用 ARMCLANG_BIN 指定编译器目录。
3. TwinCAT 导入 [ESI](iRDT-CIA402.xml)，核对站点标识、PDO 长度与同步周期。默认 RxPDO 24 字节、TxPDO 22 字节。先在 SAFE-OP 核对反馈。

**验证边界**　默认 AXIS_PROTECTION_CONFIRMED=0，禁止功率输出。软件心跳监测与可选的硬件 IWDG 独立。控制周期为设计值，实板换相、闭环性能、同步精度及独立关断尚待验证。上电驱动前须按实物核验采样极性、温度及电气阈值、死区、限流与急停。

第三方组件保留各自授权条款。
