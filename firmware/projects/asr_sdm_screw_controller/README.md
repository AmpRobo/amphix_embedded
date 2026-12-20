# asr_sdm_screw_controller

ASR SDM 螺杆控制器固件，基于 Zephyr（v4.5），MCU 为 **STM32H743VIT6**（Cortex-M7，LQFP100，2 MB Flash，1 MB RAM）。

Zephyr 上游没有这颗芯片对应的板子，所以工程里自带一个自定义板 `asr_sdm_screw_controller`，放在 `boards/amprobo/asr_sdm_screw_controller/`。`CMakeLists.txt` 已经把工程目录加进 `BOARD_ROOT`，编译时直接用 `-b asr_sdm_screw_controller`。

## 硬件配置

| 项目 | 配置 |
| --- | --- |
| 时钟源 | HSE 25 MHz 外部无源晶振 |
| 系统时钟 | PLL1：25 MHz / 5 × 192 = 960 MHz VCO，P/2 → **SYSCLK 480 MHz** |
| 总线时钟 | AHB 240 MHz，APB1/2/3/4 各 120 MHz |
| PLL1_Q | 120 MHz（SPI / FDCAN 内核时钟） |
| 内核电源 | LDO 供电，Zephyr 时钟驱动自动进入 VOS0 |
| 控制台 / shell | USB CDC ACM 虚拟串口（`cdc_acm_uart0`），在 `boards/asr_sdm_screw_controller.overlay` 中指定 |
| USART1 | TX = PA9，RX = PA10，115200 8N1，已启用但不再作为控制台 |
| 调试接口 | SWD，PA13（SWDIO）/ PA14（SWCLK） |
| USB | OTG_FS 全速 device（`zephyr_udc0`），DM = PA11，DP = PA12，时钟来自 HSI48（48 MHz），不使用 VBUS 检测，枚举为 CDC ACM 串口 |
| LED0（`led0`） | PE0，高电平点亮，心跳指示 |
| LED1（`led1`） | PE3，高电平点亮，运行指示 |
| 其他已启用 | IWDG 看门狗、RNG、片内温度传感器（ADC12） |

板级设备树（`boards/amprobo/...`）里的默认控制台仍是 USART1；应用层 overlay `boards/asr_sdm_screw_controller.overlay` 把 console 和 shell 改到 USB CDC ACM。想换回 USART1，删掉 overlay 里的 `chosen` 即可。

USB 设备信息（`prj.conf`）：厂商字符串 `AmpRobo`，产品字符串 `ASR SDM Screw Controller`，VID/PID 用的是 Zephyr 默认的 `0x2fe3:0x0004`，只能用于开发测试，量产前需要换成自己的 VID/PID。

### 注意事项

- **480 MHz 只能跑在 rev V 芯片上**。rev Y 最高 400 MHz，芯片丝印上的版本代码为 `V` 或 `Y`。如果用的是 rev Y，把设备树里 `&pll` 的 `mul-n` 改成 `160`，`&rcc` 的 `clock-frequency` 改成 `DT_FREQ_M(400)`。
- 板上如果用的是有源晶振而不是无源晶振，需要在 `&clk_hse` 里加上 `hse-bypass;`。
- PC 上识别不到 USB 设备时，先检查晶振频率和设备树里的配置是否一致（时钟错了 USB 也起不来）。
- 启动时等待 1 秒（`CONFIG_BOOT_DELAY=1000`）让 USB 先完成枚举。串口终端打开得比这晚的话，会看不到最前面的启动日志。
- USB 没有使用 VBUS 检测，PA9 仍然作为 USART1 TX。如果 DP（PA12）上没有 1.5 kΩ 外部上拉也没关系，OTG_FS 内部自带上拉。
- LED 如果是低电平点亮（阴极接 MCU 引脚），把设备树里的 `GPIO_ACTIVE_HIGH` 改成 `GPIO_ACTIVE_LOW`。

## 应用功能

`src/main.c` 目前只做最基本的启动验证：

1. 在 USB CDC ACM 串口上打印启动信息（板名、CPU 频率）
2. LED1（PE3）上电后常亮，表示应用已经在运行
3. LED0（PE0）每 500 ms 翻转一次，作为心跳

## 目录结构

```sh
asr_sdm_screw_controller/
├── boards/amprobo/asr_sdm_screw_controller/   # 自定义板级定义
│   ├── asr_sdm_screw_controller.dts           # 设备树：时钟、串口、LED、USB 等
│   ├── asr_sdm_screw_controller_defconfig     # 板级默认 Kconfig
│   ├── asr_sdm_screw_controller.yaml          # twister 元数据
│   ├── board.yml                              # 板名与 SoC
│   ├── board.cmake                            # 烧录 runner 配置
│   ├── Kconfig.asr_sdm_screw_controller
│   └── support/openocd.cfg
├── boards/asr_sdm_screw_controller.overlay    # 应用层 overlay：console 改到 USB CDC ACM
├── src/main.c
├── CMakeLists.txt
├── Kconfig
├── prj.conf
└── README.md
```

## 编译与烧录

以下命令在仓库根目录 `amphix_embedded/` 下执行，环境准备见根目录 [README](../../../README.md)。

```sh
# 编译：
west build -p always -b asr_sdm_screw_controller -s firmware/projects/asr_sdm_screw_controller -d build/asr_sdm_screw_controller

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

- 补充其余外设（RS-485、IMU、CAN 等）的引脚配置
- 根据需要接入 `firmware/modules/` 下的复用模块
