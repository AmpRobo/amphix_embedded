# Dynamixel 硬件连接

收发器的方向（`DE` 和 `/RE`）有两种控制方式，由设备树决定：

- 节点里有 `dir-gpios`：驱动用 GPIO 切换方向（`asr_sdm_screw_unit`）
- 节点里没有 `dir-gpios`：由 UART 的硬件 DE 输出切换方向（`asr_sdm_screw_controller`），DE 引脚和时序在 UART 节点里设置

## asr_sdm_screw_controller（STM32H743 USART2 -> 板载 MAX3485 -> J7 -> 舵机）

依据 `hardware/boards/asr_sdm_screw_controller/controller_schematic.pdf`（Rev A）第 5 页：

- `PD5 / USART2 TX` -> U6 `DI`
- `PD6 / USART2 RX` -> U6 `RO`
- `PD4 / USART2 DE` -> U6 `DE` 和 `/RE`（两脚并在一起）
- J7 引脚 2 `A` -> 舵机 `DATA+`，引脚 3 `B` -> 舵机 `DATA-`，引脚 4 `GND` -> 舵机 `GND`
- J7 引脚 1 是 `+5V`，**不要接舵机**：XM430 需要 10–14.8 V，由外部电源供电，并与主控板共地
- J7 和舵机插头的线序不同，不能用直连线
- JP2 焊上后接入 120 Ω 终端电阻

## asr_sdm_screw_unit（RP2350 -> RS-485 收发器 -> 舵机）

- `D12 / GP20 / UART1 TX` -> 收发器 `DI`
- `D11 / GP21 / UART1 RX` -> 收发器 `RO`
- `D2 / GP28` -> 收发器 `DE` 和 `/RE`（两脚并在一起）
- 收发器 `VCC` -> `3.3V` 兼容供电
- 收发器 `A / B` -> 舵机 `A / B`
- `GND` -> 收发器 `GND`
- 舵机 `V+` 只接外部舵机电源，不接 XIAO 或收发器 `VCC`

## 多个舵机

一条总线最多接 8 个舵机，设备树的 `servo-ids` 列出它们的 Dynamixel ID：

```dts
&usart2 {
	current-speed = <57600>;

	dynamixel0: dynamixel0 {
		compatible = "dynamixel-rs485";
		/* 编号 0 是 ID 1，编号 1 是 ID 2，编号 2 是 ID 5 */
		servo-ids = <1 2 5>;
	};
};
```

- 程序中用**编号**区分舵机，编号是列表中的位置，从 0 开始。
- **舵机出厂 ID 都是 1**，要先逐个接到电脑上，用 DYNAMIXEL Wizard 改成不同的 ID，再一起接到总线上。
- 所有舵机的波特率必须相同，并且等于 UART 的 `current-speed`。舵机较多时建议都改成 1 Mbit/s：57600 下读 8 个舵机的状态约 66 ms，1 Mbit/s 下约 15 ms（仿真结果）。
- 没有接的舵机从 `servo-ids` 中删掉。
- 舵机用菊花链连接。终端电阻只在总线两端接入。

## 舵机默认参数

- `ID = 1`
- `Baud Rate = 57600`
- `Operating Mode = 3`
- `Status Return Level = 2`
