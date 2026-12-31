# amphix_embedded

嵌入式工程仓库，分为两部分：

- `firmware/`：Zephyr 固件（应用工程、自定义板、驱动、库、bootloader、OTA）
- `hardware/`：硬件资料（原理图、PCB、BOM、机械图、器件手册）

根目录提供开发环境安装脚本 `setup-dev-env.sh`（仅支持 Linux + apt）。

## Install script
```sh
git clone git@github.com:AmpRobo/amphix_embedded.git
cd amphix_embedded
./setup-dev-env.sh zephyr-setup
```

如果系统依赖已经准备完成，可以跳过 `apt` 安装（不需要 sudo）：

```sh
./setup-dev-env.sh zephyr-setup --skip-apt
```

常用选项：

| 选项 | 说明 | 默认值 |
| --- | --- | --- |
| `--zephyr-ref REF` | Zephyr 的分支或 tag，如 `main`、`v4.5.0` | `REPOS` 中的版本（`latest`，即最新正式版） |
| `--sdk-version VER` | 固定 Zephyr SDK 版本，如 `1.0.1` | GitHub 上最新的 sdk-ng 版本 |
| `--workspace-dir DIR` | west 工作区目录 | `zephyr_sdk` |
| `--venv-dir DIR` | Python 虚拟环境目录 | `.venv` |
| `--skip-apt` | 跳过 apt 安装 | 关 |

相对路径都以仓库根目录为基准。完整说明见：

```sh
./setup-dev-env.sh zephyr-setup --help
```

也可以在 AmphiX Forge 的 Provision 页面选中 `setup-dev-env.sh`，选择 `zephyr-setup` 命令运行。

脚本按以下顺序工作，可以重复运行：

1. 安装 apt 依赖（`--skip-apt` 时跳过）
2. 创建 Python 虚拟环境 `.venv` 并安装 `west`
3. 拉取 `setup-dev-env.sh` 中 `REPOS` 声明的 Zephyr 仓库
4. 在工作区下执行 `west init` / `west update`，拉取 west 模块
5. 安装 Zephyr 的 Python 依赖（`zephyr/scripts/requirements.txt`）
6. 执行 `west zephyr-export`（依赖上一步的 Python 包，必须放在它之后）
7. 下载 Zephyr SDK，校验 sha256，解压后**自动删除压缩包**（约 2 GB），并安装 `arm-zephyr-eabi` 工具链和 host tools
8. 生成环境脚本 `<workspace>/env.sh`

### 更新 Zephyr

把已安装的 Zephyr 切换到最新的正式版（最大的 `vX.Y.Z` tag，不含 rc）：

```sh
./setup-dev-env.sh zephyr-update --check   # 只查看当前版本和最新版本，不做修改
./setup-dev-env.sh zephyr-update
```

它会同时更新 west 模块和 Python 依赖。只有新版本需要更高版本的 SDK 时才会下载 SDK。如果安装时改过 `--workspace-dir` 或 `--venv-dir`，这里要传同样的值。

- Zephyr 仓库里有未提交的本地修改时，脚本会停止，不会覆盖它们。
- 中途失败（例如网络中断）时，重新运行即可继续。
- 更新后要重新 `source` 环境脚本，并用 `west build -p always` 完整编译。
- `zephyr-setup` 默认也安装最新正式版，但它会丢弃 Zephyr 仓库里的本地修改，所以已经装好的环境请用 `zephyr-update`。
- 要让所有电脑固定使用同一个版本，请把 `REPOS` 中的 `latest` 改成具体的 tag 并提交。

### 注意事项

- **没有安装 `gcc-multilib` / `g++-multilib`。** 在 Ubuntu 上它们和交叉编译器（如 `gcc-aarch64-linux-gnu`）冲突，apt 会把交叉编译器卸掉。只有编译 32 位 `native_sim` 才需要它们，可以改用 `native_sim/native/64`。

## Directory structure
```sh
amphix_embedded/
├── setup-dev-env.sh              # 开发环境安装脚本（含外部仓库版本 REPOS）
├── firmware/                     # 软件部分
│   ├── .clang-format
│   ├── zephyr/module.yml         # 把 firmware/ 声明为一个 Zephyr module
│   ├── CMakeLists.txt  Kconfig   # module 入口
│   ├── app/                      # 各板子的应用工程
│   │   ├── asr_sdm_screw_unit/           # XIAO RP2350
│   │   │   ├── boards/xiao_rp2350_rp2350a_m33_0.overlay
│   │   │   ├── src/main.c
│   │   │   ├── CMakeLists.txt
│   │   │   ├── Kconfig
│   │   │   └── prj.conf
│   │   └── asr_sdm_screw_controller/     # STM32H743VIT6，文件同上
│   ├── boards/amphix/            # 自定义板级定义
│   │   └── asr_sdm_screw_controller/
│   ├── drivers/                  # 依赖具体外设的驱动
│   │   └── bldc/  bmp581/  dynamixel/  icm45686/  led/  mmc5983ma/
│   ├── lib/                      # 协议、算法、后台服务
│   │   └── can_protocol/  comm/  fusion/  interface/  monitor/  storage/
│   ├── include/amphix/           # 公共头文件，用 #include <amphix/xxx.h> 引用
│   ├── dts/bindings/             # 自定义 devicetree binding
│   ├── bootloader/               # MCUboot 配置与签名公钥
│   │   ├── mcuboot/
│   │   └── keys/
│   └── ota/                      # OTA/DFU 脚本与升级清单
│       ├── scripts/
│       └── manifests/
├── hardware/                     # 硬件部分
│   ├── boards/
│   │   └── screw_unit/
│   │       ├── schematic/        # 原理图
│   │       ├── pcb/              # PCB / Gerber
│   │       ├── bom/              # 物料清单
│   │       └── docs/             # 系统框图、pin map
│   ├── mechanical/               # 机械/外壳图纸
│   └── datasheets/               # 外购器件手册
│       ├── sensors/
│       └── comm/
├── .venv/                        # Python 虚拟环境
├── zephyr_sdk/                   # west 工作区（--workspace-dir 可改）
│   ├── zephyr/                   # Zephyr 源码
│   ├── modules/  bootloader/  tools/   # west 模块
│   ├── zephyr-sdk-<version>/     # Zephyr SDK（工具链）
│   └── env.sh                    # 环境脚本
└── build/
```

其中 `.venv/`、`zephyr_sdk/` 和 `build/` 是本地安装或构建时生成的目录，已加入 `.gitignore`。

### 固件目录约定

`firmware/` 参考 Zephyr 官方的 [example-application](https://github.com/zephyrproject-rtos/example-application)，整体是一个 Zephyr module，应用在 `CMakeLists.txt` 里通过 `ZEPHYR_EXTRA_MODULES` 引入它，自定义板、binding、驱动和库就都可用了。

新增驱动或库：

1. 源文件、`CMakeLists.txt`、`Kconfig` 放在 `drivers/<name>/` 或 `lib/<name>/`，公共头文件放在 `include/amphix/`，有 binding 的放在 `dts/bindings/`。
2. 在 `drivers/`（或 `lib/`）的 `CMakeLists.txt` 和 `Kconfig` 里各加一行。
3. Kconfig 选项默认关闭（所有应用都能看到这些选项），由需要它的应用在 `prj.conf` 中启用。

## Development and Compilation
以下命令都在仓库根目录 `amphix_embedded/` 下执行。如果安装时用 `--workspace-dir` 改了工作区位置，请把 `zephyr_sdk/env.sh` 换成对应的路径（例如 `firmware/zephyr_sdk/env.sh`）。

```sh
# 每次打开新终端都要重新加载环境：
source .venv/bin/activate
source zephyr_sdk/env.sh

# 编译：
west build -p always -b xiao_rp2350/rp2350a/m33_0 -s firmware/app/asr_sdm_screw_unit -d build/asr_sdm_screw_unit

# 让板子进入烧录模式（按住 BOOT 键，再按 RESET 键），然后烧录：
west flash --build-dir build/asr_sdm_screw_unit
```

`asr_sdm_screw_controller`（STM32H743VIT6）用的是自定义板 `firmware/boards/amphix/asr_sdm_screw_controller`，由 `firmware/zephyr/module.yml` 里的 `board_root` 声明：

```sh
# 编译：
west build -p always -b asr_sdm_screw_controller -s firmware/app/asr_sdm_screw_controller -d build/asr_sdm_screw_controller

# 通过 SWD（ST-Link / J-Link）烧录，默认 runner 为 stm32cubeprogrammer，可用 -r openocd / -r jlink 切换：
west flash --build-dir build/asr_sdm_screw_controller
```
