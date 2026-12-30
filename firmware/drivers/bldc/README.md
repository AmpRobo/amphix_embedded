# bldc

STM32H743 上的无刷电机 FOC 控制模块，基于 Zephyr，目前由 `firmware/app/asr_sdm_screw_controller` 使用。

> **状态**：尚未在真实硬件上运行过。首次上电前请先看「上电调试步骤」。

## 来源与许可证

本模块由 [VESC 固件](https://github.com/vedderb/bldc)（提交 `87253a99`，FW 8.00 test 1，作者 Benjamin Vedder 等）修改而来，2026 年 12 月起移植到 STM32H743 + Zephyr 并独立维护，不再跟随上游更新，也不兼容 VESC Tool。

许可证为 **GPL-3.0-or-later**（见 [LICENSE](LICENSE)）：

- 链接了本模块的固件，对外分发时整体要按 GPLv3 提供源码。
- 源文件开头的版权和许可证声明必须保留，不能删除或改名。

## 目录

```text
bldc/
├── CAN_PROTOCOL.md      # CAN 协议
├── CMakeLists.txt  Kconfig
├── ram4.ld  text2.ld    # 链接脚本片段
└── src/
    ├── bldc_main.c      # 启动流程、LED、故障处理、amphix/bldc.h 接口
    ├── terminal.c       # 调试命令
    ├── terminal_shell.c # 把调试命令接到 Zephyr shell
    ├── motor_hold.c     # bldc hold：用固定电流锁住转子
    ├── timeout.c        # 指令超时和 IWDG1 看门狗（40 ms）
    ├── motor/           # FOC、观测器、电流/速度/位置环、虚拟电机
    ├── hw/              # PWM、ADC 采样、门驱动、硬件上限和默认值（hw_asr_h7.*）
    ├── comm/            # CAN 协议、BMS
    ├── config/          # 默认参数、参数存储（外部 Flash）、参数辨识
    ├── platform/        # 线程、事件、CAN 到 Zephyr 的适配层
    └── app/ driver/ util/
```

应用使用的接口在 `firmware/include/amphix/bldc.h`，devicetree binding 在 `firmware/dts/bindings/motor/bldc-motor.yaml`。

## 功能

支持：FOC 控制、无感观测器、HFI、电机参数辨识、电流/速度/位置环、各项保护、CAN 控制、shell 命令、参数存储、虚拟电机。

不支持：六步换相和直流电机、编码器和霍尔传感器、PPM / ADC / 手柄 / PAS / UART 输入、在线升级固件（用 SWD 烧录）。

## 硬件资源

占用 TIM1、TIM2、TIM5、TIM8、IWDG1、ADC1/2/3，因此不能同时启用 `CONFIG_ADC`。需要 **rev V** 或更新的 STM32H743，旧版本上 `bldc_init()` 返回 `-ENOTSUP`。

电机中断使用优先级 0，其他外设的优先级要在 devicetree 里设得更低（数值更大）。

| 信号 | 引脚 |
| --- | --- |
| PWM 高边 / 低边 | PE9、PE11、PE13 / PE8、PE10、PE12（TIM1） |
| EN_GATE / nFAULT | PE14 / PE15（TIM1_BKIN，低电平直接关断输出） |
| 相电流 SO1 / SO2 / SO3 | PC0（ADC2）/ PC1（ADC3）/ PC4（ADC1） |
| 相电压 PHASE_1 / PHASE_2 / PHASE_3 | PC5（SENS3）/ PA3（SENS2）/ PA2（SENS1） |
| 母线电压 / MOSFET 温度 | PB1 / PA0 |

注意驱动板上 SENS1 接 PHASE_3、SENS3 接 PHASE_1，与 PWM 和电流通道的编号相反，代码里已按相对应。

ADC 通道写在 `src/hw/hw_asr_h7.c` 里，改引脚时要同时改这个文件和 devicetree 的 pinctrl。

## 功率级参数

写在 `bldc-motor` 节点中，说明见 `firmware/dts/bindings/motor/bldc-motor.yaml`。**采样电阻、放大倍数、分压电阻或极性填错，会使所有电流和电压保护失准。**

`max-current-milliamps` 是电机电流上限，目前为 2 A。它既是默认值，也是 CAN 和 Flash 中的参数不能超过的硬上限；瞬时电流超过它的 1.5 倍（3 A）时报过流故障。

`CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE` 默认关闭：EN_GATE 保持低电平，电机不会被驱动，`bldc enable` 也会被拒绝，但 shell、CAN、ADC 采样都可用。此时放大器没有输出，可能报电流零偏或驱动器故障，属于正常现象。

## 使用

```c
#include <amphix/bldc.h>
#include <amphix/storage.h>

amphix_storage_start();     /* 参数存在外部 Flash 中 */
bldc_init();                /* 阻塞，最长约 20 s（等待外部 Flash、电压稳定并测零偏） */
bldc_enable();              /* 允许驱动电机，上电后默认是禁用的 */
bldc_set_erpm(3000.0f);     /* 要周期性调用，默认 1 s 没有新指令就释放电机 */
bldc_disable();             /* 停止电机控制，直到再次 bldc_enable() */
```

`prj.conf` 需要的选项见 `firmware/app/asr_sdm_screw_controller/prj.conf`。

参数保存在外部 Flash 的 `/config` 中，要先调用 `amphix_storage_start()`，再调用 `bldc_init()`。文件说明见 [应用 README](../../app/asr_sdm_screw_controller/README.md#外部-flash配置文件和日志)。

### shell 命令

启用 `CONFIG_SHELL` 后，电机命令是 `bldc <命令>`，用 `bldc help` 列出；CAN 相关的命令是 `amphix <命令>`，用 `amphix` 列出。常用的有：

| 命令 | 作用 |
| --- | --- |
| `bldc enable` | 允许电机控制。只是允许，不会让电机转动 |
| `bldc disable` | 停止电机控制：立即关断输出，并忽略所有驱动指令，直到 `bldc enable` |
| `bldc hold [A]` | 刹停并抱死电机，直到 `bldc stop`。默认 0.2 A |
| `bldc stop` | 释放电机，并中止正在运行的命令。电机控制仍是启用状态 |
| `bldc status` | 是否启用、是否因配置出错而锁定、电压、电流、转速、温度、当前故障 |
| `bldc faults` | 上电以来的故障记录 |
| `bldc hw_status` | 固件版本、电流零偏、量程、死区 |
| `bldc foc_detect_apply_all <W>` | 辨识电机参数并保存。参数是允许的电机发热功率，**电机会转动** |
| `bldc foc_openloop <A> <erpm>` | 开环转动，1 s 后因指令超时停止 |
| `bldc motor_conf_reset` | 电机参数恢复默认值 |
| `amphix can_id [id]` | 查看或设置 CAN ID（0–254） |
| `amphix can_status [数值]` | 查看或设置周期发送的状态报文，默认 0（不发送）。一般不需要，用 CAN 命令 71 查询即可 |
| `amphix foc_detect_apply_all_can <W>` | 辨识本机和 CAN 总线上所有控制器的电机参数并保存，**所有电机都会转动**。用 `bldc stop` 中止本机的辨识 |

`bldc enable` / `bldc disable` 的行为：

- **上电或复位后是禁用状态**，要先启用才能驱动电机：执行 `bldc enable`、发送 CAN 命令 69，或在应用代码里调用 `bldc_enable()`。三种方式控制的是同一个状态，禁用也一样。
- 禁用时，CAN 指令和参数辨识不起作用，`bldc_set_*()` 返回 `-EPERM`，会驱动电机的 shell 命令会提示先启用。读取状态、修改 CAN ID 等不受影响。
- 如果 CAN 上一直有驱动指令，执行 `bldc enable` 后电机会马上按指令转动。
- `bldc disable` 会中止正在运行的命令和抱死。电机是自由滑行停下的，不会刹车。
- 禁用只关断 PWM 输出，EN_GATE 保持不变，**不能代替断电或急停**。

`bldc hold` 的行为：

- 向电机通一个方向固定的电流，把转子吸在最近的磁极位置。启动时转子可能转动，最多半个电周期。
- 电机在转时先刹车，刹车电流是电流上限的一半（1 A），3 s 内停不下来就放弃并释放电机。
- 抱死期间忽略 CAN 和应用代码的驱动指令（`bldc_set_*()` 返回 `-EBUSY`），只有禁用命令仍然有效，也不受 1 s 指令超时限制，拔掉 USB 后仍然保持。
- 发生故障、保存参数或执行参数辨识时会释放电机，之后不会自动重新抱死，日志里有提示。`bldc_release()` 也会释放。
- 电流范围是 0.1 A 到电机电流上限（2 A）。抱死期间再次执行 `bldc hold <A>` 可以改变电流。
- 0.2 A 只相当于约 10 个 ADC 计数，实际电流会有明显误差，保持力矩也很小。
- **不能代替机械抱闸**：负载超过保持力矩时转子会滑动，断电或故障时力矩消失。
- **电机会持续发热，而且没有电机温度保护**，请从小电流开始，并留意电机温度。

中止参数辨识时，命令可能要几秒才结束，这期间电机输出一直关闭。

没有命令在运行时，`bldc stop` 只屏蔽新指令 1 s，之后 CAN 或应用代码仍可驱动电机。要一直停止，请用 `bldc disable`。

PID、限温等其他参数不能在线修改，要改 `src/hw/hw_asr_h7.h` 中的默认值（可用的名称见 `src/motor/mcconf_default.h` 和 `src/app/appconf_default.h`）。Flash 中已有参数时，默认值要执行 `bldc motor_conf_reset` 后才生效。

### 配置读取出错

外部 Flash 不工作，或参数文件损坏、版本不符时，控制器用默认参数启动，**并拒绝使能电机**，`bldc enable`、CAN 命令 69 和 `bldc_enable()` 都一样。CAN 和 shell 仍可使用，但 **CAN ID 和波特率也可能退回默认值**（ID 由芯片 UUID 算出，500 kbit/s）。`bldc status` 的 `Locked` 一行显示原因。

| 原因 | 处理 |
| --- | --- |
| 外部 Flash 不工作 | 用 `storage status` 检查，修复后重启 |
| 电机参数读不出 | 先重启再试。仍然出错时执行 `bldc motor_conf_reset`，然后重新辨识电机参数 |
| CAN 和应用配置读不出 | 先重启再试。仍然出错时执行 `amphix can_id <ID>`，波特率等其他设置要重新设定 |

在此之前，其他保存命令（例如 CAN 上修改电流上限或波特率）不会写入读不出的文件，以免用默认值覆盖它并解除锁定。

### CAN 协议

完整协议见 [CAN_PROTOCOL.md](CAN_PROTOCOL.md)，包括所有命令、数据格式、示例报文和主机端 C 代码。要点：

- 默认 500 kbit/s，29 位扩展帧，帧 ID = 命令号 × 256 + 控制器 ID，数据高字节在前。
- 上电后是禁用状态，先发命令 69 启用，驱动命令才有效；命令 70 禁用。
- 驱动命令要周期性发送，1 s 没有新命令就释放电机。
- 状态报文采用请求应答式：发命令 71 查询，控制器才回应。

## 上电调试步骤

1. 对照功率板原理图核对 `bldc-motor` 节点的每个属性。
2. 保持 `CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=n` 烧录，执行 `bldc status`，确认母线电压与万用表一致。
3. 不接电机，确认 EN_GATE 为低，拉低 nFAULT 后报 `FAULT_CODE_DRV`。接着驱动板但没给它供电时，nFAULT 可能被没电的上拉电阻 R10 拉低，此时报故障不说明问题。
4. 设 `CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=y`，**用限流电源、不接电机**，执行 `bldc enable`，再用 `bldc foc_openloop_duty 0.1 500` 输出 PWM（1 s 后自动停止），用示波器确认同一相高低边互补、死区足够、拉低 nFAULT 时输出立即关断。
5. 执行 `bldc hw_status`，确认三相电流零偏在 2048 附近。
6. 接电机，保持限流，执行 `bldc enable`（每次复位后都要执行），再执行 `bldc foc_openloop 1 300`，电机应平稳转动。DRV8323H 不需要 `current-sense-inverted`，如果电流失控或方向相反，先查接线。
7. 执行 `bldc foc_detect_apply_all <W>` 辨识参数，功率从小到大。随时可用 `bldc stop` 或 `bldc disable` 中止。
8. 小电流闭环运行，用 `bldc status` 和 `bldc faults` 检查。
