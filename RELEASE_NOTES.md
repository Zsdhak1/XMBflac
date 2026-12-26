# XMBflac 增强版发布说明（UTF-8 标签 + Hi-Res 多声道 + VFPU HRIR 虚拟环绕）

基于上游 [anxoCastro/XMBflac](https://github.com/anxoCastro/XMBflac) 修改（2026，GPL-3.0-or-later），在 PSP 原生 XMB 音乐播放器中补齐中文/日文 UTF-8 标签显示、超过 48 kHz 高解析度与多声道 FLAC 实时播放，以及基于 PSP 硬件 VFPU 的 80-tap HRIR 耳机虚拟环绕。

## 主要亮点

- **原生 UTF-8 中文/日文标签**：直接复用 PSP 6.60/6.61 系统自带的 UTF-8 字符串编码（`0x3084`，与 MP3 ID3v2.4 同路径），无需跳板代码即可在 XMB 列表与播放界面正常显示中文、日文等 Unicode 歌名/歌手/专辑/流派。
- **突破 48 kHz / 双声道限制**：支持 **1–8 声道** 与最高 **655350 Hz** 采样率 FLAC；标准 44.1/48 kHz 单双声道保持零开销直通。
- **VFPU 硬件加速 80-tap HRIR 耳机虚拟环绕**：多声道（3–8 ch，含 5.1 / 7.1）采用源自 OpenAL Soft `Default HRTF.mhr`（**SADIE II 数据集 subject D1**）的水平面 HRIR 卷积，通过机载 VFPU（`lv.q` / `vdot.q`）实时计算，前后定位清晰、后环绕不发闷。

## 技术细节

- **零跳板 UTF-8 补丁（`src/xmb_utf8.c`）**：校验 `content_browser:B00B60B6` 桩及原始指令后，将 `music_browser.prx` 内 4 处 WAV `LIST/INFO` 标签构造调用（`IGNR`/`IART`/`IPRD`/`INAM`）的编码从 `0x00F0` 切换为 `0x3084`；`FLAC_TAG_MAX` 提升至 `255` 字节，输出经过 RFC 3629 校验的 UTF-8。
- **抗混叠重采样与多声道先降采样后卷积（`src/flac_decoder.c`）**：
  - 偶数倍降采样（如 96 / 192 → 48 kHz）采用 11-tap 对称半带 FIR（40 kHz @ 96 kHz 实测衰减 **64.0 dB**）；奇数倍采用盒式平均；非整数倍（如 64 → 48 kHz）采用无除法 Q15 线性插值。
  - 96/192 kHz 多声道会先在堆缓冲 `raw_buf` 上降采样到输出采样率（48 kHz），再只执行一次 48 kHz HRIR 卷积，兼顾算力与耳廓频响准确性。
- **顺序解码 CRC-16 旁路（`third_party/dr_flac/dr_flac.h`）**：顺序读取跳过 CRC-16 校验以节省 CPU；二分跳转（seek）时自动恢复完整 CRC-8 + CRC-16 校验，避免损坏的 seek table 或误同步。
- **三档动态 CPU 频率（`src/cpu_clock.c`）**：按 `采样率 × 声道数` 动态设定最低频率——`133 MHz`（≤48 kHz 单/双声道）、`222 MHz`（88.2/96 kHz 双声道或 44.1/48 kHz 3–4 声道）、`333 MHz`（≥176.4 kHz 或 5.1/7.1）。
- **VFPU 安全执行架构（`src/vfpu_worker.c`、`src/hrir.c`、`tools/gen_hrir.py`）**：
  - 懒创建单个 `PSP_THREAD_ATTR_VFPU` 内核线程（优先级 `0x18`，8 KiB 栈）配合双信号量同步，避免破坏 XMB 波形特效的 VFPU 上下文；线程创建失败时自动回退纯 C 浮点实现。
  - 对称 Mid/Side 分解使 5.1 仅需 5 次卷积；Hann 窗 sinc 分数延时（`half=8`）保留 96.0%–100.0% 能量；4 相位预移位 84-float（21 个 VFPU quad）反转核确保 `lv.q` 始终 16 字节对齐。
  - `dr_flac` 栈内缓冲维持 `8192 B`（`drflac_open_with_metadata_private` 栈帧 8,712 B，远低于 16 KiB 扩展内核栈上限），16 KiB 预读窗口放于堆上；`drflac_impl.o` 使用 `-O2`，`flac_decoder.o` 与 `hrir.o` 使用 `-O3`。

## 验证情况

- **主机端测试（ASan/UBSan）**：
  - 全部单元测试、10 组真实 `ffmpeg` 编码 FLAC（含 `hires96_24`、`hires192_24`、`surround51_48/96`、`surround71_48`、`rate64k_16` 与损坏 seek table 随机跳转）及封面测试通过。
  - 96→48 kHz 抗混叠：40 kHz 衰减 **64.0 dB**。
  - HRIR 声学测试（SADIE II D1）：2.5 kHz / 6 kHz `FL` 分离度与 `BL/FL` 响度比例、前后耳廓响应低相关性以及 7.1 `SL` 脉冲 ITD 校验通过。
- **PSP 产物检查**：`release` / `debug` 均为 `-Wall -Wextra -Werror` 零警告；反汇编确认生成 40 条 `vdot.q` 指令；8 张 `k_hrir_*` 表全部 16 字节对齐；`hrir.o` 零 `libm` / 软双精度依赖。
- **实机验证（PSP 6.60 + ARK-5）**：
  - 中文/日文标签与压缩封面显示正常。
  - 实测 **192 kHz / 24-bit（约 6.3 Mbps）** 立体声 FLAC 播放流畅，播放时退回 XMB 主界面操作无明显掉帧。
  - 实测 **5.1 / 7.1** 多声道耳机虚拟环绕定位清晰、前后区分明显。

## 安装方法

1. 将发布包中的 `SEPLUGINS/xmbflac.prx` 解压到记忆棒根目录（PSP Go 内置存储为 `ef0:`）。
2. 在 `SEPLUGINS/PLUGINS.TXT`（UTF-8 无 BOM）中添加：
   ```text
   vsh, ms0:/SEPLUGINS/xmbflac.prx, on
   ```
   （PSP Go 请将 `ms0:` 改为 `ef0:`。）
3. 在 VSH 菜单执行 **`Restart VSH`**（或重启 PSP）。

> 提示：若需使用纯线性 ITU-R BS.775 混音（不启用 HRIR），可在构建时于 `Makefile` 的 `CPPFLAGS` 中添加 `-DXMBFLAC_VIRTUAL_SURROUND=0` 后重新编译。

## 已知限制

- XMB 补丁仅针对并校验了 PSP **6.60 / 6.61** 系统模块；若指令不匹配会安全跳过，不会强行修改内存。
- HRIR 虚拟环绕面向**耳机**聆听设计，使用外放扬声器时建议关闭或改用线性混音构建。
- 封面仍由 XMB 软件解码，大尺寸封面会拖慢加载；建议提前压缩为 300×300 基线 JPEG（SOF0）。

## 许可与致谢

- 本项目遵循 **GNU GPL v3 或更高版本**（见 `LICENSE` / `LICENSE.txt`）。
- 感谢上游项目 [anxoCastro/XMBflac](https://github.com/anxoCastro/XMBflac) 与 [dr_flac](third_party/dr_flac)（0.13.5，public domain / MIT-0）。
- HRIR 系数（`src/hrir_data.h`）由 `tools/gen_hrir.py` 从 [OpenAL Soft](https://github.com/kcat/openal-soft) 的 `Default HRTF.mhr`（LGPL-2.0-or-later）提取，该数据基于英国约克大学 Audio Lab 的 **SADIE II** 数据集（subject D1，Cal Armstrong、Lewis Thresh、Gavin Kearney：<https://www.york.ac.uk/sadie-project/database.html>）。

---

## English Summary

Enhanced fork of [anxoCastro/XMBflac](https://github.com/anxoCastro/XMBflac) (2026, GPL-3.0-or-later) for PSP 6.60/6.61 (ARK-4/ARK-5):

- **Native UTF-8 WAV tags (`src/xmb_utf8.c`)**: switches the four `music_browser.prx` WAV `LIST/INFO` string constructor call sites from `0x00F0` to `0x3084` (already used by MP3 ID3v2.4), enabling CJK/Unicode display with zero trampoline code.
- **Hi-Res & multi-channel FLAC**: supports 1–8 channels and sample rates up to 655350 Hz with an 11-tap half-band anti-aliased FIR (64.0 dB @ 40 kHz/96 kHz), Q15 linear resampling for non-integer ratios, sequential CRC-16 bypass (full CRC on seeks), and a 3-tier dynamic CPU floor (`133`/`222`/`333 MHz`). Standard 1/2-channel native-rate tracks stay on zero-overhead passthrough.
- **VFPU-accelerated 80-tap HRIR headphone surround**: renders 3–8 ch audio (5.1/7.1) via 4-phase 16-byte-aligned Mid/Side SADIE II D1 HRIRs (extracted from OpenAL Soft `Default HRTF.mhr` using Hann-windowed sinc shifting) on a dedicated `PSP_THREAD_ATTR_VFPU` kernel worker thread with a portable C fallback.
- **Verification**: zero-warning PSP release/debug builds (`40` `vdot.q` instructions, 16-byte-aligned tables, `drflac_open_with_metadata_private` stack 8,712 B), all host unit/decoder/acoustic tests passing under ASan/UBSan, and hardware-tested on PSP 6.60 + ARK-5 (smooth 192 kHz/24-bit ~6.3 Mbps playback even in XMB, clear 5.1/7.1 headphone localization).
- **Install**: copy `SEPLUGINS/xmbflac.prx` to `ms0:/SEPLUGINS/`, add `vsh, ms0:/SEPLUGINS/xmbflac.prx, on` to `SEPLUGINS/PLUGINS.TXT`, and restart VSH.
- **Credits**: upstream `anxoCastro/XMBflac`, `dr_flac` 0.13.5, and OpenAL Soft `Default HRTF.mhr` (SADIE II subject D1, University of York — Cal Armstrong, Lewis Thresh, Gavin Kearney).
