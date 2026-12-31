# can_protocol

控制板的 CAN 协议模块。它独占 CAN 控制器（`zephyr,canbus`），把主机的命令分发给各功能模块，发送每条命令的应答，并收集主机查询的报告。报文格式见 [CAN_PROTOCOL.md](CAN_PROTOCOL.md)。

协议是请求应答形式：每条命令都有应答，控制器只在主机查询时发送报告，新增模块也要遵守。唯一的例外是电机参数辨识：它需要十几秒或更长时间，结束时用 `can_module_request_reports()` 主动发送一次结果。

各个驱动（`bldc`、`icm45686`、`bmp581`、`mmc5983ma`、`dynamixel`）不知道 CAN 的存在，由这里的模块文件调用它们的公共接口。

| 文件 | 内容 |
| --- | --- |
| `include/amphix/can_protocol.h` | 模块号、命令号、标志，以及 `amphix_can_protocol_init()`。主机程序也可以使用 |
| `can_protocol.c` | 核心：收发、分发、ID 和波特率、系统模块 |
| `can_module.h` | 核心和各模块之间的接口 |
| `can_motor.c` | 电机，启用 `CONFIG_AMPHIX_BLDC` 时编译 |
| `can_imu.c` | IMU 和 IMU2，启用 `CONFIG_AMPHIX_ICM45686` 时编译 |
| `can_env.c` | 气压计和磁力计，启用 `CONFIG_AMPHIX_BMP581` 和 `CONFIG_AMPHIX_MMC5983MA` 时编译 |
| `can_servo.c` | 最多 8 个舵机，启用 `CONFIG_AMPHIX_DYNAMIXEL` 时编译 |
| `can_shell.c` | 控制台命令 `canbus`，启用 `CONFIG_SHELL` 时编译 |

## 使用

`prj.conf` 中需要 `CONFIG_CAN=y`、`CONFIG_AMPHIX_STORAGE=y` 和 `CONFIG_AMPHIX_CAN_PROTOCOL=y`。ID 和波特率用 [storage 库](../storage)保存在外部 Flash 的 `/config/can-id` 和 `/config/can-bitrate`，读取出错时使用默认值。

在应用中先调用 `amphix_storage_start()`，再调用一次 `amphix_can_protocol_init()`，它最多等待外部 Flash 5 s。可以在驱动启动之前调用，驱动没有就绪时命令不执行，应答“没有就绪”。

## 线程

| 线程 | 优先级 | 作用 |
| --- | --- | --- |
| `can_rx` | 6 | 接收并执行命令。不能阻塞，否则电机的禁用命令会延迟 |
| `can_motor` | 7 | 电机参数、保存和参数辨识，执行完再应答，会阻塞几秒到几十秒 |
| `can_report` | 8 | 发送应答和报告，总线忙时会等待 |
| `can_servo` | 9 | 舵机读写，执行完再应答，每次几到几十毫秒 |
| `can_store` | 10 | 保存用 CAN 命令修改的波特率，不让 `can_rx` 等待 Flash |

## 增加模块

1. 在 `include/amphix/can_protocol.h` 中分配模块号（0–7，目前 6 和 7 空闲），用 `CAN_CMD()` 和 `CAN_REPORT()` 定义命令和报告。
2. 新建 `can_xxx.c`，用 `CAN_MODULE_DEFINE()` 定义模块，并加到 `CMakeLists.txt`。不需要改核心代码。
3. 在 `CAN_PROTOCOL.md` 中说明。

```c
#include "can_module.h"

static int xxx_command(uint8_t n, const uint8_t *data, uint8_t len)
{
	/* 命令 0x10 x 模块号 + n，在 can_rx 线程中执行，不能阻塞 */
	switch (n) {
	case 0:
		/* 0 或负的错误码，由核心换算成 CAN_RESULT_... 并应答 */
		return (len >= 1U) ? xxx_set(data[0]) : -EINVAL;
	case 1:
		/* 耗时的命令交给模块自己的线程，执行完再调用 can_module_answer() */
		k_sem_give(&xxx_sem);
		return CAN_ANSWER_LATER;
	default:
		return -ENOSYS;
	}
}

static void xxx_report(uint8_t reports)
{
	if ((reports & BIT(0)) != 0U) {
		/* can_module_send(CAN_REPORT(CAN_MODULE_XXX, 0), buf, len); */
	}
}

CAN_MODULE_DEFINE(xxx_module) = {
	.name = "xxx",
	.number = CAN_MODULE_XXX,
	.command = xxx_command,
	.report = xxx_report,
};
```
