<p align="center">
  <img src="assets/lockup/nijin-lockup-transparent.svg" alt="NijiN" width="420">
</p>

# NijiN.converters

**[English](#english) · [简体中文](#简体中文)**

> **作者、交流群与支持 / Author, Community & Support**
> - **作者 / Author**：A2Sumie · B站 [`@共星`](https://space.bilibili.com/3546931909364051) · [`@格子A2Si_苏和郡`](https://space.bilibili.com/2127237409) · X [`@kA2Sumie`](https://x.com/kA2Sumie) · 小红书 `kA2Sumie`
> - **交流群（QQ Groups）**：`161717573` · `1108781835`
> - **支持本项目 / Support**：关注 [`@227_Official`](https://space.bilibili.com/3546378326248411) · [`@sally_amaki`](https://x.com/sally_amaki) · [`@sallyamakiofficial`](https://www.youtube.com/@sallyamakiofficial) · [`@227SMEJ`](https://x.com/227SMEJ) 并 [★ Star on GitHub](https://github.com/A2Sumie/NijiN.converters) —— *您的一点心意就是最好的支持 / Your goodwill is the greatest support.*

**Download / 下载：[`BORYOZA V2.25R2` (Firmware `.PUB` · Android `ConvMan` APK)](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2)**

Firmware releases and Android companion app for electronic lens mount converters (**BORYOZA Sony E → Nikon Z**, HW `V2.04`).

> **Notice / 使用与安全声明**
> - Flashing custom firmware to lens mount adapters carries hardware risk and is performed at your own risk.
> - **Always power off the camera before mounting or unmounting lenses**, and discharge static electricity before touching exposed bayonet contacts.
> - Only prebuilt release binaries (`.PUB` firmware and Android `NijiN-ConvMan` APK) are published under [GitHub Releases](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2).

---

## English

### Current Release (`V2.25R2`)

| Target | Firmware Package | Companion App |
|---|---|---|
| **BORYOZA Sony E → Nikon Z** (`HW V2.04`, MK1 / MK2) | [`BORYOZA_V225R2.PUB`](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2) (`290,304 B`) | [`NijiN-ConvMan-2.25R2-debug.apk`](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2) (`1.3 / 2.25R2`) |

### Highlights

- **Closed-Loop AF & Dynamic VSync (`60 / 90 / 100 / 120 / 200 / 240 Hz`)**: Seamless `120 ↔ 60 Hz` live rate switching, `1.5 Mbps / 3 Mbps` negotiation, Sony `{0x40, 0x30}` `90 Hz` upgrade support (`SEL24105G`, `SEL100400GM`), and unlocked `FE 50-150mm F2 GM`.
- **Stability & Protocol Hardening**: Fixed Z-mount `SPI3` handshake stalls, eliminated live-session Flash write stalls, added optical correction support for **Sigma 17-40mm F1.8 DC | Art**, and improved live breathing focal (`cFoss`) & aperture telemetry.
- **BB8S Blackbox & Android `NijiN-ConvMan`**: Supports USB-OTG `.PUB` flashing, full BB8S field report decoding, and zero-oscilloscope hardware self-diagnostics.
- **Field Validation**: Verified on **Nikon Z8 + BORYOZA MK2 + Sigma 150-600mm F5-6.3 DG DN OS** (6/6 cold boots @ `120 Hz`, `5,126` periodic frames with `0` loss, `470` AF commands with `0` stalls / `0` errors).

### Flashing Guide

1. Download **`BORYOZA_V225R2.PUB`** (and optionally **`NijiN-ConvMan-2.25R2-debug.apk`**) from [Releases](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2).
2. Connect the adapter to a computer over USB (or an Android phone via USB-OTG with `NijiN-ConvMan`).
3. Copy `BORYOZA_V225R2.PUB` onto the mounted USB drive (`BOR` / `BORYOZA`) or flash inside `NijiN-ConvMan`, wait for completion, and eject cleanly.

---

## 简体中文

### 当前版本（`V2.25R2`）

| 适配硬件 | 固件升级包 | 安卓伴侣应用 |
|---|---|---|
| **BORYOZA 索尼 E → 尼康 Z**（`HW V2.04`，一代 / MK2） | [`BORYOZA_V225R2.PUB`](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2)（`290,304 B`） | [`NijiN-ConvMan-2.25R2-debug.apk`](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2)（`1.3 / 2.25R2`） |

### 核心特性

- **全速闭环追焦与动态帧率调度（`60 / 90 / 100 / 120 / 200 / 240 Hz`）**：支持 `1.5 Mbps / 3 Mbps` 协商与运行期 `120 ↔ 60 Hz` 无损切频；支持 `{0x40, 0x30}` 索尼头 `90 Hz` 升级（`SEL24105G`、`SEL100400GM`），保持 `FE 50-150mm F2 GM` 解锁。
- **稳定性与光学配置升级**：消除运行期 Flash 写入停顿与 Z 口握手卡死风险，新增 **Sigma 17-40mm F1.8 DC | Art** 光学配置，完善实时呼吸焦距（`cFoss`）与光圈衰减回传。
- **BB8S 黑匣子与安卓 `NijiN-ConvMan`**：支持手机 USB-OTG 刷写 `.PUB`、完整回读解析黑匣子日志及免示波器硬件管脚自诊。
- **实机验证**：**Nikon Z8 + BORYOZA MK2 + Sigma 150-600mm F5-6.3 DG DN OS** 实测 6/6 次冷启动稳升 `120 Hz`，累计 `5,126` 组周期帧 `0` 丢帧、`470` 次 AF 指令 `0` 卡死 / `0` 误码。

### 刷机与安全提示

1. 前往 [Releases 页面](https://github.com/A2Sumie/NijiN.converters/releases/tag/v2.25R2) 下载 **`BORYOZA_V225R2.PUB`**（可选下载安卓 **`NijiN-ConvMan-2.25R2-debug.apk`**）。
2. 将转接环连接电脑 USB 或手机 OTG，把 `BORYOZA_V225R2.PUB` 拷入挂载盘（`BOR` / `BORYOZA`）或使用 `NijiN-ConvMan` 刷入，等待自动重挂载后安全弹出即可。
3. **硬件安全提醒**：装卸镜头前请务必彻底关闭机身电源，干燥环境下先触摸机身金属释放静电后再换镜。
