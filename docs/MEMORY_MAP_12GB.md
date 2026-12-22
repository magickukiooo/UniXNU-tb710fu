# TB710FU 12 GiB 初始内存配置

这份配置适用于 12 GiB 样机的首次边界修正。默认 8 GiB 配置不变。物理容量由使用者在构建时指定，固件没有自动识别功能。尚无本配置的实机启动或压力测试结果。

| 条目 | 起点 | 8 GiB 长度 | 12 GiB 长度 | 12 GiB 结束地址，不含 |
| --- | --- | --- | --- | --- |
| RAM_Mid0 | `0x880000000` | 763 MiB | 761 MiB | `0x8AF900000` |
| RAM_Mid1 | `0x8B0000000` | 159 MiB | 127 MiB | `0x8B7F00000` |
| RAM_High | `0x8C0000000` | 5 GiB | 5 GiB | `0xA00000000` |

在 OriginOS 7 的 A 槽，启动时 FDT、sysfs 与 Linux System RAM 对中间两段的结束地址一致。此前的配置分别越过这两个边界 2 MiB 和 32 MiB。样机的高地址 DDR 分成相邻的 4 GiB 和 6 GiB 两条。跨条目核对时可以合并相邻范围，重叠或缺页均应拒绝。不能据此判断所有 12 GiB 设备的保留区都相同。

## 检查与构建

在设备仓库根目录运行以下检查。第二条命令用环境变量 `TB710FU_CAPTURE` 指定本机采集的内存范围 JSON。

```sh
python -B firmware/overlay/Platforms/Lenovo/tb710fuPkg/Tools/check-board.py --ram-gib 12
python -B scripts/check-tb710fu-memory-map.py --ram-gib 12 --capture "$TB710FU_CAPTURE"
```

`--capture` 只验证源表中的常规内存条目。若要做更严格的窗口检查，使用 `--live-dts`、`--twrp-dts` 和 `--adt` 指定独立采集的两份 DTS 和实际生成的 ADT。当前 `board.toml` 请求 6 GiB 窗口，单个 `RAM_High` 只有 5 GiB。不能用范围检查的 PASS 代替排除区、窗口外内存或实际 XNU 管理量验证。

已有锁定版本的构建工作区可用 `python3 tools/ci_firmware.py build --ram-gib 12`。默认仍为 8 GiB。12 GiB 的构建和 `collect --ram-gib 12` 使用 `.work/firmware-artifacts/12gb/`。构建脚本会在部署副本中选择内存配置，检查 DSC 的允许改动，并核对实际链接出的 FD 表。原有 UFS 和 LZMA 选项独立生效。两种构建不要共用已应用过补丁的工作树。
