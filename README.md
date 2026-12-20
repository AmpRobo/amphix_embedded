# amphix_embedded

嵌入式工程仓库，分为两部分：

- `firmware/`：Zephyr 固件（驱动模块、应用工程、bootloader、OTA）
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
| `--zephyr-ref REF` | Zephyr 的分支或 tag，如 `v4.5.0` | `REPOS` 中的版本（`main`） |
| `--sdk-version VER` | 固定 Zephyr SDK 版本，如 `1.0.1` | GitHub 上最新的 sdk-ng 版本 |
| `--workspace-dir DIR` | west 工作区目录 | `zephyr_sdk` |
| `--venv-dir DIR` | Python 虚拟环境目录 | `.venv` |
| `--skip-apt` | 跳过 apt 安装 | 关 |
| `--no-bashrc` | 不修改 `~/.bashrc` | 关 |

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
9. 在 `~/.bashrc` 末尾写入一段加载 `env.sh` 的区块（`--no-bashrc` 时跳过），之后新开的终端会自动加载环境

写入 `~/.bashrc` 的区块如下（路径为实际工作区的绝对路径）。重复运行脚本只会替换这一段，不会重复追加；想撤销的话直接删除这一段即可：

```sh
# >>> amphix_embedded zephyr env >>>
# Added by setup-dev-env.sh zephyr-setup; delete this block to undo.
[ -f /path/to/amphix_embedded/zephyr_sdk/env.sh ] && source /path/to/amphix_embedded/zephyr_sdk/env.sh
# <<< amphix_embedded zephyr env <<<
```

### 注意事项

- **没有安装 `gcc-multilib` / `g++-multilib`。** 在 Ubuntu 上它们和交叉编译器（如 `gcc-aarch64-linux-gnu`）冲突，apt 会把交叉编译器卸掉。只有编译 32 位 `native_sim` 才需要它们，可以改用 `native_sim/native/64`。

## Directory structure
```sh
amphix_embedded/
├── setup-dev-env.sh              # 开发环境安装脚本（含外部仓库版本 REPOS）
├── firmware/                     # 软件部分
│   ├── .clang-format
│   ├── modules/                  # 可复用驱动/组件（Zephyr module）
│   │   ├── common/  comm/  dynamixel/  imu/
│   │   └── interface/  led/  monitor/
│   ├── projects/                 # 各板子的应用工程
│   │   ├── asr_sdm_screw_unit/
│   │   │   ├── boards/xiao_rp2350_rp2350a_m33.overlay
│   │   │   ├── src/main.c
│   │   │   ├── CMakeLists.txt
│   │   │   ├── Kconfig
│   │   │   └── prj.conf
│   │   └── asr_sdm_screw_controller/     # STM32H743VIT6
│   │       ├── boards/amprobo/asr_sdm_screw_controller/  # 自定义板级定义
│   │       ├── src/main.c
│   │       ├── CMakeLists.txt
│   │       ├── Kconfig
│   │       └── prj.conf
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

## Development and Compilation
以下命令都在仓库根目录 `amphix_embedded/` 下执行。

安装脚本已经在 `~/.bashrc` 中加载 `env.sh`，新开的终端可以直接编译（`env.sh` 会把 `.venv/bin` 加进 `PATH`，不需要再 `source .venv/bin/activate`）。只有运行安装脚本的那个终端，或者用了 `--no-bashrc` 时，才需要手动加载：

```sh
source zephyr_sdk/env.sh   # 用 --workspace-dir 改过位置时换成对应路径，如 firmware/zephyr_sdk/env.sh
```

```sh
# 编译：
west build -p always -b xiao_rp2350/rp2350a/m33 -s firmware/projects/asr_sdm_screw_unit -d build/asr_sdm_screw_unit

# 让板子进入烧录模式（按住 BOOT 键，再按 RESET 键），然后烧录：
west flash --build-dir build/asr_sdm_screw_unit
```

`asr_sdm_screw_controller`（STM32H743VIT6）用的是工程内的自定义板 `boards/amprobo/asr_sdm_screw_controller`，CMakeLists 里已经把工程目录加进了 `BOARD_ROOT`：

```sh
# 编译：
west build -p always -b asr_sdm_screw_controller -s firmware/projects/asr_sdm_screw_controller -d build/asr_sdm_screw_controller

# 通过 SWD（ST-Link / J-Link）烧录，默认 runner 为 stm32cubeprogrammer，可用 -r openocd / -r jlink 切换：
west flash --build-dir build/asr_sdm_screw_controller
```
