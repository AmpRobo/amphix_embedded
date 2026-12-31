# asr_sdm_screw_controller

ASR SDM 螺杆控制器固件，基于 Zephyr（v4.5），MCU 为 **STM32H743VIT6**（Cortex-M7，LQFP100，2 MB Flash，1 MB RAM）。

Zephyr 上游没有这颗芯片对应的板子，所以仓库里自带一个自定义板 `asr_sdm_screw_controller`，放在 `firmware/boards/amphix/asr_sdm_screw_controller/`。`firmware/zephyr/module.yml` 已经声明了 `board_root`，编译时直接用 `-b asr_sdm_screw_controller`。

## 硬件配置

| 项目 | 配置 |
| --- | --- |
| 时钟源 | HSE 25 MHz 外部无源晶振 |
| 系统时钟 | PLL1：25 MHz / 5 × 192 = 960 MHz VCO，P/2 → **SYSCLK 480 MHz** |
| 总线时钟 | AHB 240 MHz，APB1/2/3/4 各 120 MHz |
| PLL1_Q | 120 MHz（SPI / FDCAN 内核时钟） |
| 内核电源 | LDO 供电，Zephyr 时钟驱动自动进入 VOS0 |
| 控制台 / shell | USB CDC ACM 虚拟串口（`cdc_acm_uart0`），在 `boards/asr_sdm_screw_controller.overlay` 中指定 |
| USART3 | J3，TX = PB10，RX = PB11，115200 8N1，已启用但不再作为控制台 |
| 调试接口 | SWD，PA13（SWDIO）/ PA14（SWCLK） |
| USB | OTG_FS 全速 device（`zephyr_udc0`），DM = PA11，DP = PA12，时钟来自 HSI48（48 MHz），不使用 VBUS 检测，枚举为一个 CDC ACM 串口（控制台） |
| CAN | FDCAN1，RX = PD0，TX = PD1，收发器 TCAN334G（STB = PD3），默认 500 kbit/s |
| RS-485 | J7，USART2：TX = PD5，RX = PD6，DE = PD4（硬件 DE，同时控制 `/RE`），收发器 MAX3485，接 Dynamixel 舵机，57600 8N1 |
| SPI3 | SCK = PC10，MISO = PC11，MOSI = PC12，传感器板（J5）的气压计、磁力计（3.75 MHz）和板载 Flash（15 MHz）共用 |
| 气压计 BMP581 | 传感器板 U2，CS = PD11，SPI 模式 0（INT = PD13，未使用） |
| 磁力计 MMC5983MA | 传感器板 U3，CS = PD12，SPI 模式 3（INT = PD14，未使用） |
| 外部 Flash | 主控板 U4，W25Q128JVSIQ，16 MB，CS = PA15，SPI 模式 0。WP、HOLD 上拉，未接 MCU，不能用 Quad 模式 |
| 电机功率级 | J8 外接 DRV8323H 驱动板（`hardware/boards/asr_sdm_screw_driver`），引脚见 [bldc 模块 README](../../drivers/bldc/README.md) |
| IMU | ICM-45686，在 J5 外接的传感器板上，SPI2：SCK = PB13，MISO = PB14，MOSI = PB15，CS = PB12，时钟 15 MHz |
| IMU2 | 第二颗 ICM-45686，同在传感器板上，SPI1：SCK = PB3，MISO = PB4，MOSI = PB5，CS = PD7，时钟 15 MHz |
| 参数存储 | 电机参数、CAN ID 和波特率都在外部 Flash 的 `/config`。片内末尾 256 KB（`bldc_storage_partition`）是旧固件存电机参数的位置，只用于导入；固件只能放在 bank 1 的 1 MB 内 |
| LED0（`led0`） | PE0，高电平点亮，待机时暗，驱动电机时亮 |
| LED1（`led1`） | PE3，高电平点亮，有故障时按 BLDC 故障码闪烁对应次数 |
| 其他已启用 | IWDG 看门狗（BLDC 使用）、RNG |

板级设备树（`firmware/boards/amphix/...`）里的默认控制台是 USART3（J3）；应用层 overlay `boards/asr_sdm_screw_controller.overlay` 把 console 和 shell 改到 USB CDC ACM。想换回 USART3，删掉 overlay 里的 `chosen` 即可。

USB 设备信息（`prj.conf`）：厂商字符串 `AmpRobo`，产品字符串 `ASR SDM Screw Controller`，VID/PID 用的是 Zephyr 默认的 `0x2fe3:0x0004`，只能用于开发测试，量产前需要换成自己的 VID/PID。

### 注意事项

- **必须使用 rev V 芯片**（芯片丝印上的版本代码为 `V`）。rev Y 最高只能跑 400 MHz，ADC 时钟也不同，电机控制会拒绝启动。
- 板上如果用的是有源晶振而不是无源晶振，需要在 `&clk_hse` 里加上 `hse-bypass;`。
- PC 上识别不到 USB 设备时，先检查晶振频率和设备树里的配置是否一致（时钟错了 USB 也起不来）。
- 启动时等待 1 秒（`CONFIG_BOOT_DELAY=1000`）让 USB 先完成枚举。串口终端打开得比这晚的话，会看不到最前面的启动日志。
- USB 没有使用 VBUS 检测，PA9 在板上悬空。如果 DP（PA12）上没有 1.5 kΩ 外部上拉也没关系，OTG_FS 内部自带上拉。
- LED 如果是低电平点亮（阴极接 MCU 引脚），把设备树里的 `GPIO_ACTIVE_HIGH` 改成 `GPIO_ACTIVE_LOW`。

## 应用功能

### CAN

所有功能（电机、舵机、IMU、气压计和磁力计）都通过独立的 [can_protocol 模块](../../lib/can_protocol/README.md)控制和读取（FDCAN1，默认 500 kbit/s），报文格式见 [CAN_PROTOCOL.md](../../lib/can_protocol/CAN_PROTOCOL.md)。

CAN 在电机控制模块之前启动，所以读取传感器和控制舵机不用等电机控制模块启动（最长约 20 s），它启动失败时也不受影响。

ID 和波特率用控制台命令 `canbus` 查看和修改，保存在外部 Flash 的 `/config/can-id` 和 `/config/can-bitrate`。**读取出错时使用默认值**：ID 由芯片的唯一编号算出，波特率 500 kbit/s，控制台有 `using the default` 错误。这时按原来的 ID 可能联系不上控制器，也可能和别的控制器 ID 相同。

### 电机

`src/main.c` 启动 [BLDC 电机控制模块](../../drivers/bldc/README.md)，并在控制台打印故障变化。电机可以用 CAN 控制，也可以在代码中调用 `amphix/bldc.h` 中的函数。

参数辨识、状态查看等调试操作在 USB 控制台的 shell 中进行，输入 `bldc help` 查看命令。

### IMU

[icm45686 驱动](../../drivers/icm45686) 用一个独立线程每 20 ms 依次读取两颗 ICM-45686，分别做姿态解算，并每秒在控制台打印一次。结果写入 `unit_status` 的 `imu_float_data[]`、`ahrs[]` 和 `ahrs_flags[]`，下标 0 是 IMU，1 是 IMU2。两颗的数据没有融合，姿态各自以传感器自身的坐标系为准。

某一颗初始化失败时只打印错误，另一颗照常工作；两颗都不可用时线程退出。两种情况都不影响电机控制。

量程、采样率和低通在 `boards/asr_sdm_screw_controller.overlay` 的 `icm45686`（IMU）和 `icm45686_2`（IMU2）节点里设置，**尚未在实物上验证**：

- INT1（PD8、PD2）和 CLKIN（PA8）没有使用。
- PB3 已用作 IMU2 的 SCK，不能再输出 SWO。
- `prj.conf` 里的 `CONFIG_STM32_TEMP=n` 不能去掉，否则会启用 ADC 驱动，BLDC 模块随之被关闭。

### 气压计和磁力计

传感器板 `hardware/boards/asr_sdm_screw_sensor` 插在 J5 上，两个传感器各有一个后台线程，在 `bldc_init()` 之前启动，不依赖电机。**尚未在实物上验证**，目前只在仿真器上测试过。

| | BMP581 | MMC5983MA |
| --- | --- | --- |
| 寄存器驱动 | Zephyr 自带 | `firmware/drivers/mmc5983ma/mmc5983ma_sensor.c` |
| 封装和线程 | `firmware/drivers/bmp581` | `firmware/drivers/mmc5983ma` |
| 读取最新数据 | `amphix_bmp581_get_latest()`：Pa、°C | `amphix_mmc5983ma_get_latest()`：高斯 |
| 默认周期 | 50 ms（传感器内部 50 Hz，16 倍过采样） | 50 ms |

```c
#include <amphix/bmp581.h>
#include <amphix/mmc5983ma.h>

struct amphix_bmp581_sample baro;
struct amphix_mmc5983ma_sample mag;

if (amphix_bmp581_get_latest(&baro) == 0) {
	/* baro.pressure_pa, baro.temperature_c, baro.timestamp_ms */
}
if (amphix_mmc5983ma_get_latest(&mag) == 0) {
	/* mag.field_gauss[0..2], mag.timestamp_ms */
}
```

- 周期、启动延时和日志间隔用 `CONFIG_AMPHIX_BMP581_*`、`CONFIG_AMPHIX_MMC5983MA_*` 设置。默认每秒各打印一行数据，`CONFIG_AMPHIX_BMP581_LOG_INTERVAL_MS=0` 和 `CONFIG_AMPHIX_MMC5983MA_LOG_INTERVAL_MS=0` 关闭打印。
- 读取失败时保留上一次的数据，要用 `timestamp_ms` 判断数据是否过期。初始化连续失败 3 次后线程退出，复位后才会重试。
- 磁力计每个数据由 SET 和 RESET 后的两次测量相减得到，用来消除桥偏置，耗时约 20 ms，所以周期不能小于 25 ms。
- **磁力计输出的是芯片手册定义的轴，是左手坐标系**。用于姿态融合前，要先将其中一个轴取反，再按 PCB 上的安装方向旋转到 IMU 坐标系，并做硬磁、软磁校准。
- 在设备树里设置 `press-iir` / `temp-iir` 不会影响线程读到的数据：Zephyr 4.5 的 BMP581 驱动没有把滤波后的值切换到数据寄存器。
- 误开 `CONFIG_STM32_TEMP`（见上一节）时，配置阶段只有一条 `AMPHIX_BLDC ... got the value 'n'` 警告，随后编译失败，报错是片内温度驱动的 ADC 断言，或找不到 `bldc_init`，不会直接指出原因。

### Dynamixel 舵机

[dynamixel 驱动](../../drivers/dynamixel) 通过 J7 上的 RS-485 控制最多 8 个 XM430 舵机（协议 2.0，默认 ID 1–8，57600），接线和舵机的设置见 [驱动 README](../../drivers/dynamixel/README.md)。程序、控制台和 CAN 都用编号 0–7 区分舵机，编号是 `servo-ids` 列表中的位置，默认编号 0 是 ID 1。**尚未在实物上验证**。

启动时由一个后台线程依次对每个舵机完成 PING，把 Status Return Level 设为 2、工作模式设为位置控制（3），再读取位置限位和当前位置。这个过程不会打开扭矩，舵机不会转动。

上板调试时在 USB 控制台的 shell 里操作：

| 命令 | 作用 |
| --- | --- |
| `dxl status` | 显示所有舵机的 ID、位置、扭矩和错误，没有应答的也会列出 |
| `dxl ping <编号>` | 显示型号和固件版本，用来检查接线、ID 和波特率 |
| `dxl init [编号]` | 重新初始化一个或所有舵机，舵机比主控板晚上电时使用 |
| `dxl torque <编号> on` | 先把目标位置设为当前位置，再打开扭矩，避免舵机转到以前的目标位置 |
| `dxl torque <编号> off` | 关闭扭矩，未初始化时也可以用 |
| `dxl position <编号>` | 显示当前位置 |
| `dxl position <编号> <0..4095>` | 转到目标位置，4096 为一圈；要先打开扭矩，超出舵机位置限位的目标会被拒绝 |

`dxl torque <编号> on` 在当前位置超出限位时会拒绝打开扭矩，需要先用手把输出轴转到限位以内。

CAN 命令 `50`、`51`、`52`（十六进制）分别对应 `dxl torque`、`dxl position <编号> <位置>` 和 `dxl init`。区别是扭矩已经打开时，重复发送命令 `50` 没有影响，而 `dxl torque <编号> on` 会让舵机停在当前位置。

程序里用下面的函数控制：

```c
#include <amphix/dynamixel.h>

/* 数组的下标是舵机编号，掩码的第 n 位对应舵机 n */
struct amphix_dynamixel_state states[AMPHIX_DYNAMIXEL_MAX_SERVOS];
int32_t goals[AMPHIX_DYNAMIXEL_MAX_SERVOS] = {2048, 1024};
int results[AMPHIX_DYNAMIXEL_MAX_SERVOS];

/* 打开舵机 0 的扭矩并保持当前位置，舵机没有初始化时返回 -EAGAIN */
if (amphix_dynamixel_app_hold(0) == 0) {
	/* 超出舵机位置限位时返回 -ERANGE */
	amphix_dynamixel_app_move(0, 2048);
}
/* 舵机 0 和 1 同时开始转动 */
amphix_dynamixel_app_move_together(BIT(0) | BIT(1), goals, results);

amphix_dynamixel_get_states(BIT(0) | BIT(1), states, results);
if (results[1] == 0) {
	/* states[1].position, states[1].torque, states[1].hardware_error */
}
/* 同时关闭 */
amphix_dynamixel_torque_off(BIT(0) | BIT(1), results);
```

- 初始化只做一次。舵机没接或没上电时只打印警告，不影响其他舵机和电机控制；舵机上电后要执行 `dxl init`，或再次调用 `amphix_dynamixel_app_init()`。
- `amphix_dynamixel_app_handle_*()` 是给 `asr_sdm_screw_unit` 的串口协议用的，其中 `amphix_dynamixel_app_handle_torque()` 不会先把目标位置设为当前位置。
- 这些函数会等待舵机应答，一次读写在 57600 下约 5 ms，每个无应答的舵机要等 20 ms 以上，不要在中断或高优先级线程里调用。
- 舵机 ID 和波特率在 `boards/asr_sdm_screw_controller.overlay` 的 `&usart2` 节点里设置，要和舵机里的设置一致。

### 外部 Flash：配置文件和日志

[storage 库](../../lib/storage) 在 U4 上建立两个 LittleFS 文件系统，首次启动时自动格式化。**尚未在实物上验证**，目前只在仿真器上测试过。

| 目录 | 分区 | 用途 |
| --- | --- | --- |
| `/config` | 1 MB | 各模块的配置文件 |
| `/log` | 15 MB | 日志，最多 200 个文件，每个 64 KB |

两者分开，日志写满不会占用配置文件的空间。Flash 的初始化和日志写入都在一个最低优先级的线程里进行，Flash 损坏或未焊接时，控制台日志和 shell 照常，CAN 使用默认的 ID 和波特率，不能使能电机（见下）。

模块用下面的函数读写自己的配置，每个模块一个文件，带版本号和 CRC：

```c
#include <amphix/storage.h>

#define IMU_CONFIG_VERSION 1 /* 结构体改动后加 1 */

struct imu_config config = {.gyro_offset = {0}}; /* 默认值 */

/* 在模块自己的线程里等待，不要在中断或高优先级线程里调用 */
if (amphix_storage_wait_ready(K_SECONDS(5)) == 0) {
	/* 没有文件、版本不符或文件损坏时返回错误，config 保持默认值 */
	(void)amphix_storage_config_load("imu", IMU_CONFIG_VERSION, &config, sizeof(config));
}

amphix_storage_config_save("imu", IMU_CONFIG_VERSION, &config, sizeof(config));
```

- 保存中途断电或出错时，文件保留原来的内容。
- 这些函数约需 1.8 KB 栈，现有传感器线程的栈只有 2 KB，在里面调用前要先加大。
- 目前的文件：`bldc-motor`（电机参数），`can-id` 和 `can-bitrate`（CAN ID 和波特率）。
- 文本等其他格式的文件可以直接用 Zephyr 的 `fs_open("/config/...")` 读写。

电机参数：

- 旧固件存在片内 Flash 里的电机参数，在新固件首次启动时自动复制到 `/config`，之后不再读取。片内的原数据保留，刷回旧固件时仍可使用。
- 更早的固件（CAN 协议还在 BLDC 模块中时）的参数布局不同，不会复制，控制台有 `another layout` 警告，需要重新辨识电机参数。
- **电机参数读取出错时不能使能电机**，`bldc_enable()` 返回 `-EIO`，处理方法见 [bldc 模块 README](../../drivers/bldc/README.md#电机参数读取出错)。从未保存过参数的新板子不算出错，使用默认参数，可以使能。
- `bldc-imported` 文件表示已经导入过。删除它或执行 `storage format` 后，下次启动会再次导入片内的旧参数，但不覆盖已有的 `bldc-motor`。

日志：

- 控制台上的所有日志都会写入，每次启动新建一个文件（`/log/00000001.log`、`00000002.log` ……），超过 200 个时删除最旧的。板上没有实时时钟，时间戳从启动时算起。
- 最多每 5 秒存盘一次，断电会丢失最后几秒；出现错误级别的日志时约 1 秒内存盘。程序崩溃时的最后几条日志无法保存。
- 文件大小、数量、存盘间隔和缓冲区用 `CONFIG_AMPHIX_STORAGE_LOG_*` 设置。

在 USB 控制台的 shell 里操作：

| 命令 | 作用 |
| --- | --- |
| `storage status` | 显示两个文件系统的剩余空间、当前日志文件，以及缓冲区满时丢失的字节数 |
| `storage format` | 格式化 `/config`，只在它无法挂载时可用，会删除全部配置，包括电机参数、CAN ID 和波特率 |
| `fs ls /log` | 列出日志文件 |
| `fs cat /log/00000001.log` | 显示日志文件 |
| `fs rm /config/imu` | 删除配置文件，下次启动使用默认值 |

### 驱动电机之前

门驱动默认锁定（`CONFIG_AMPHIX_BLDC_GATE_DRIVER_ENABLE=n`），电机不会转。解锁前按 [上电调试步骤](../../drivers/bldc/README.md#上电调试步骤) 操作。

功率级参数在 `boards/asr_sdm_screw_controller.overlay` 的 `bldc_motor` 节点里，已按驱动板原理图 Rev A 填写，**尚未在实物上验证**：

| 参数 | 值 | 依据 |
| --- | --- | --- |
| 采样电阻 / 放大倍数 | 2 mΩ / 20 V/V | R20–R22；GAIN 悬空。线性量程 ±35 A |
| 母线、相电压分压 | 82 kΩ / 10 kΩ | R26–R33。ADC 满量程 30.4 V |
| MOSFET 温度 | NTC 10 kΩ，B 3450，接 3.3 V | R34、R35。80 °C 开始限流，100 °C 停机 |
| 电机电流上限 | 2 A（3 A 报过流故障） | 按电机设定。功率级本身可到 20 A：采样电阻 1 W；MOSFET 高温时 VDS 过流保护约 26 A 触发，**未做温升测试** |
| 电压范围 | 10–28 V | 按 24 V 供电选取，必须低于 ADC 满量程 |
| 死区 | 500 ns | 门驱动关断电流 240 mA，MOSFET 栅极电荷约 27 nC |

**驱动板母线（J2）不能超过 28 V。** 驱动板降压芯片最高 36 V、MOSFET 耐压 40 V，而主控板 J6 的 VIN 允许 9–48 V，两者不能直接共用 28 V 以上的电源。

### 许可证

BLDC 模块是 GPL-3.0-or-later，本工程编译出的固件对外分发时要遵守 GPLv3。

## 目录结构

```sh
firmware/
├── app/asr_sdm_screw_controller/
│   ├── boards/asr_sdm_screw_controller.overlay    # 应用层 overlay：USB 串口、功率级参数、舵机、IMU、气压计和磁力计、文件系统
│   ├── src/main.c
│   ├── CMakeLists.txt
│   ├── Kconfig
│   ├── prj.conf
│   └── README.md
└── boards/amphix/asr_sdm_screw_controller/        # 自定义板级定义
    ├── asr_sdm_screw_controller.dts               # 设备树：时钟、串口、LED、USB、SPI 等
    ├── asr_sdm_screw_controller_defconfig         # 板级默认 Kconfig
    ├── asr_sdm_screw_controller.yaml              # twister 元数据
    ├── board.yml                                  # 板名与 SoC
    ├── board.cmake                                # 烧录 runner 配置
    ├── Kconfig.asr_sdm_screw_controller
    └── support/openocd.cfg
```

## 编译与烧录

以下命令在仓库根目录 `amphix_embedded/` 下执行，环境准备见根目录 [README](../../../README.md)。

```sh
# 编译：
west build -p always -b asr_sdm_screw_controller -s firmware/app/asr_sdm_screw_controller -d build/asr_sdm_screw_controller

# 通过 SWD 烧录（默认 runner 为 stm32cubeprogrammer）：
west flash --build-dir build/asr_sdm_screw_controller

# 也可以换成 OpenOCD 或 J-Link：
west flash --build-dir build/asr_sdm_screw_controller -r openocd
west flash --build-dir build/asr_sdm_screw_controller -r jlink
```

查看串口输出：用 USB 线连接板子的 USB 口（PA11/PA12），PC 上会出现一个 CDC ACM 串口（Linux 下一般是 `/dev/ttyACM0`，设备名按实际情况修改）。CDC ACM 不依赖波特率，终端里填任意值都可以：

```sh
picocom /dev/ttyACM0
```

## 待完成

- 在真实硬件上验证电机控制和功率级参数
- 在真实硬件上验证两颗 IMU，确认各自的安装方向
- 在真实硬件上验证气压计和磁力计，确认磁力计的安装方向
- 在真实硬件上验证 RS-485 和 Dynamixel 舵机
- 在真实 CAN 总线上验证整机 CAN 协议
- 在真实硬件上验证外部 Flash
- 补充其余外设（J4 的 I2C 等）的引脚配置
- 根据需要启用 `firmware/drivers/`、`firmware/lib/` 下的复用模块
