# bootloader

Bootloader 相关配置（计划使用 MCUboot，通过 Zephyr sysbuild 构建）。

```
bootloader/
├── mcuboot/   # MCUboot 配置：mcuboot.conf、overlay、分区表等
└── keys/      # 镜像签名公钥（私钥不要提交到仓库）
```
