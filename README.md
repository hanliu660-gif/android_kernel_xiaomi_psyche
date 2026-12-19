# Xiaomi 12X (psyche) · Linux 6.18.32

这是 Xiaomi 12X（psyche，SM8250/骁龙 870）从厂商 Linux 4.19 内核移植到 Linux 6.18 的公开源码。英文检索关键词：`Linux 4.19 to 6.18`、`Android 17 kernel port`、`Xiaomi 12X kernel`、`SM8250 psyche`、`ColorOS 17`。

面向 ColorOS 17 移植的社区内核源码仓库，基于 [Android Common Kernel](https://android.googlesource.com/kernel/common/+/b1e96f99cc54fce82ed2e4f3ddc909e5e25fa5a3)。小米 12X 设备适配已同步至 `v1.0.6-6.18.32`。此仓库为纯净 GPL-2.0 内核源码，不含提权扩展、厂商固件、系统镜像或签名密钥。

## 内核更新（`v1.0.6-6.18.32`）

- QCA6390 支持连接态 WoW，完善 P2P 接口、双 PCIe 控制器休眠和 SDX55M 快速唤醒。Wi-Fi 与蓝牙地址按设备派生。
- L3A 无缝切换刷新率时保持 RD_PTR 中断引用，分三组发送 LP DCS 命令，更新行计数后等待一次 RD_PTR。移除切换实验参数。
- 修复 Venus 解码器运行时电源管理、采集缓冲区缓存提示与丢帧时间戳处理，调整 AW8697 触觉反馈。

## 已发布特性（`v1.0.5-6.18.32`）

- **深度休眠与 5G 基带即时唤醒**：打通 `CXSD` / `DDR` 深度低功耗休眠（清理 USB/GCC/RPMh 启动持票、双 PCIe L1.1/L1.2、Wi-Fi PCIe0 L2 挂起与 `pcie_0_gdsc` 保留态塌陷）；针对 SDX55M 基带实现原厂级 `MHI_STATE_M3_FAST` 快速挂起/恢复、PCIe2 Gen1 ADSP `pcie_drv` 移交、基于 `IRQ_DISABLE_UNLAZY` 的 GICv3 链式 MSI-parent 安全硬唤醒拦截与 L0 门铃/EFS/Mission PHY 切换加固，解决深睡短信/VoNR 来电唤醒延迟与偶发掉基带问题。
- **Wi-Fi 休眠稳定性修复**：修复 `ath11k` 在 `s2idle` 固件重启后 LMAC 环一致性 `rdp/wrp` 指针未清零与 shadow 定时器 `started` 状态未复位导致的永久断联（`4WAY_HANDSHAKE_TIMEOUT`）问题，修复中止休眠后的重启竞争与空闲 `mon_reap_timer` 退避。
- **双向高清通话（Q6Voice & MHI-Sat）**：新增 `mhi_sat.ko`（GLINK ADSP 卫星代理）与 `snd-q6voice.ko`（Q6Voice MVM/CVS/CVP + Voice-MHI 邮箱与 `psyche-audio.dtsi` 语音 DAI），修复 `Q6AFE TX_CODEC_DMA_TX_3` 单声道掩码及 LPASS 硬件投票释放。
- **显示、触控与多媒体**：补齐 DPU VIG `true_inline_rot_rev` 能力与息屏期 DSPP 时钟保护；更新 `fts_touch_spi` 息屏双击/AOD 状态同步与超分坐标换算；完善 QCA6390 蓝牙 `vddasd` 供电、Venus 编解码、Type-C sink DR 兼容与 LN8000 状态缓存。

## 历史发布特性（`v1.0.4-6.18.32`）

- **显示与首屏**：支持 ABL 首屏连续接管（保留活态 DSI0 PHY/PLL、Trion PLL 与 MDP 时钟），启用 SM8250 DPU DSPP 色彩管理链路（色彩模式、色温调节、环境色自适应）。
- **快充与温控**：支持小米 PD 3.0 67W PPS 握手、双 LN8000 电荷泵均衡快充与壳温上报。
- **无线网络**：修复 QCA6390 `ath11k` 空载速率回落（HE radiotap 解析与 Native-WiFi 噪声帧过滤）及多处随机断流问题（OOM 补队列重试、高 MCS、PCIe L0s ASPM、唤醒保活）。
- **震动触感**：修复 `aw8697_haptic` 寄存器偏移、过流保护、启动校准与波形播放。
- **网络共享与安全**：启用 `CONFIG_NETFILTER_XT_TARGET_CT` 热点转发支持及 `CONFIG_BPF_UNPRIV_DEFAULT_OFF=y`。

## 编译

在 Ubuntu 24.04 / 26.04 的 Linux 文件系统中使用 LLVM 18，预留足够的磁盘空间。源码目录需可写，路径请避免空格。

```sh
sudo apt install build-essential clang llvm lld flex bison libssl-dev libelf-dev bc python3 device-tree-compiler dwarves cpio kmod rsync zstd lz4
JOBS=8 ./build-psyche.sh
```

脚本从 `psyche/defconfig` 生成配置，将设备树嵌入内核，再编译 `psyche/external/` 下的九组外部驱动：

* `out/Image` 为 ARM64 内核。
* `out/sm8250-xiaomi-psyche-6.18.dtb` 为处理后的设备树。
* `out/modules/` 包含全部 93 个内核模块。

这些文件不能直接作为 `boot.img` 或 OTA 刷入。实际启动还需要匹配的 ramdisk、模块布局及设备固件。此源码仓库不代表对所有 ROM 的兼容性保证。

## 许可

Linux 内核整体采用 GPL-2.0-only，详见 [COPYING](COPYING) 和 [LICENSES](LICENSES)。各文件保留原作者声明及适用许可。
