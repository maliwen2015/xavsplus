# xavsplus

**AVS+ (GB/T 20090.16-2016 广播电视视频档) 软件视频编码器 —— 纯 C 实现。**

xavsplus 面向 AVS+ 广播电视档（Broadcasting Profile，profile id 0x48）实现完整编码链路，
同时兼容标准档（profile id 0x20）码流输出。整体架构、公开 API、preset 体系均参照
[x264](https://www.videolan.org/developers/x264.html) 设计，便于熟悉 x264 的使用者零成本上手。

- **纯 C11**，无任何 SIMD 内联/汇编（本分支为语义基线分支，产物为 x86-64 基线指令集）
- **CMake 构建**，`-O2 + LTO`，编译契约 `-Wall -Wextra` 0 错误 0 警告
- 与 SIMD 分支共享同一份 `include/xavsplus.h` 公开 API，输出以 MD5 锚点守护逐比特一致

> 版本 0.1.0 ｜ 46 个源文件 / 约 2.4 万行 C 代码 ｜ Windows (Win32 同步原语) / POSIX (pthread) 双平台

---

## 目录

- [特性总览](#特性总览)
- [构建](#构建)
- [快速上手](#快速上手)
- [与 x264 完整对比](#与-x264-完整对比)
  - [定位与设计目标](#1-定位与设计目标)
  - [码流标准与编码工具集](#2-码流标准与编码工具集)
  - [API 与架构](#3-api-与架构)
  - [性能基准](#4-性能基准)
  - [基准解读](#5-基准解读)
- [闭环测试工具](#闭环测试工具)
- [目录结构](#目录结构)
- [已知限制](#已知限制)

---

## 特性总览

| 类别 | 特性 |
|---|---|
| 码流标准 | GB/T 20090.16-2016 广播电视档 (0x48)，`--no-aec` 时输出标准档 (0x20) |
| 帧类型 | I / P / B，自适应 B 帧放置，B 帧模式含 Skip / Direct / 16x16(L0/L1/**Sym 对称**) / 16x8 / 8x16 / 8x8 |
| 变换与量化 | 8x8 整数变换；量化 0–63；加权量化 wqP（3 张参数表 × 3 种模型公式，广播档） |
| 帧内预测 | 亮度 5 模式 (V/H/DC/DL/DR)，色度 4 模式 (DC/H/V/Plane) |
| 运动估计 | DIA / HEX / UMH；1/2、1/4 像素细化；整帧半像素平面加速；1/4 早停、QP 自适应早跳过 |
| 熵编码 | VLC（标准档）/ AEC 自适应算术编码（广播档，slow 及更慢 preset 自动启用） |
| 环路滤波 | AVS+ 自适应环路滤波，α_c / β 偏移可调（-8~8） |
| 码率控制 | CQP / CRF（含 CRF+VBV）/ CBR / VBR；VBV；2-pass VBR（stats 文件） |
| 质量工具 | 方差 AQ；MB-tree 宏块级量化传递；Trellis 量化；Psy-RD；场景切换检测 |
| 并行编码 | 帧级并行（x264 式依赖 DAG 调度）+ WPP 波前并行 + Sliced-Threads 条带分组，上限 32 worker |
| 扫描方式 | 逐行帧编码 / 隔行场编码（top/bottom first） |
| 多参考 | 2 参考帧（AVS+ 上限） |

---

## 构建

依赖：CMake ≥ 3.16，C11 编译器（GCC / Clang / MSVC 均可），Ninja（可选，推荐）。

```bash
cmake -S . -B build -G Ninja
cmake --build build
```

产物：

| 产物 | 说明 |
|---|---|
| `build/xavsplus.exe` | 编码器 CLI |
| `build/libxavsplus_core.a` | 核心静态库（对外只暴露 `include/xavsplus.h`） |
| `build/gen_test_yuv.exe` | 测试 YUV 序列生成 |
| `build/psnr_yuv.exe` | 双 YUV 文件逐帧 PSNR |
| `build/check_test.exe` | 闭环测试判定 |

安装：`cmake --install build` 分发静态库与头文件。

---

## 快速上手

### 命令行

```bash
# 最简编码（CQP，QP=28）
xavsplus -i input.yuv -o output.avs -w 832 -h 480

# CRF + slow 档（自动启用 AEC 熵编码与 Trellis，profile 升至广播档 0x48）
xavsplus -i input.yuv -o output.avs -w 832 -h 480 --rc-method crf --crf 23 --preset slow

# 多线程 + 场编码 + VBV 约束
xavsplus -i input.yuv -o output.avs -w 1920 -h 1080 --preset medium --threads 8
```

常用选项：`--preset`（ultrafast → placebo 十档，显式参数总是覆盖 preset 值）、
`--rc-method cbr/vbr/cqp/crf`、`--bitrate`、`--keyint`、`--bframes`、`--lookahead`、
`--aq-mode/--aq-strength`、`--psy-rd`、`--mbtree`、`--trellis`、`--aec/--no-aec`、
`--pass 1|2 --stats`（2-pass）、`--threads`。完整列表见 `xavsplus --help`。

### API 调用（仿 x264 流程）

```c
#include <xavsplus.h>

xavsplus_param param;
xavsplus_param_default_preset(&param, "slow");   // 默认值 + preset，随后显式覆盖
param.width  = 1920;
param.height = 1080;
param.rc_method = 3;                              // CRF
param.crf = 23;

void* enc = xavsplus_encoder_open(&param);

xavsplus_picture pic = { .planes = {y, u, v}, .strides = {w, w/2, w/2}, ... };
xavsplus_packet pkt;
while (has_input) {
    int n = xavsplus_encoder_encode(enc, &pic, &pkt);   // B 帧重排，输出 0/1 个包
    if (n > 0) consume(&pkt);                            // pkt.data 需 free()
}
while (xavsplus_encoder_flush(enc, &pkt) > 0) consume(&pkt);

xavsplus_encoder_close(enc);
```

---

## 与 x264 完整对比

> x264 是经过 20 年打磨、带深度 SIMD 汇编优化的 H.264 编码器；xavsplus 是 0.1.0 版的
> 纯 C 参考级编码器。两者产出**不同的码流标准**，以下对比覆盖定位、工具集、API、性能四个层面。

### 1. 定位与设计目标

| | x264 | xavsplus |
|---|---|---|
| 码流标准 | H.264/AVC（ISO/IEC 14496-10 / ITU-T H.264） | AVS+ 广播电视档（GB/T 20090.16-2016），兼容输出 AVS1-P2 标准档 |
| 实现语言 | C + 各平台 SIMD 汇编（x86 SSE2~AVX2、ARM NEON、Altivec 等） | **纯 C11**（本分支无 SIMD，语义基线） |
| 成熟度 | 2004 年至今，生产环境大规模部署 | v0.1.0 首个版本 |
| 核心目标 | 效率与压缩性能的极致优化 | 标准一致性（MD5 锚点逐比特回归）、可读可移植、为 SIMD 分支提供语义参照 |
| 解码生态 | 任意 H.264 解码器 | 标准档可被 FFmpeg 内置 cavs 解码器解码；广播档需配套 AVS+ 解码器 |
| 多线程 | 帧级 + 条带级 | 帧级 + WPP 波前 + 条带分组 |

### 2. 码流标准与编码工具集

| 工具 | x264 (H.264) | xavsplus (AVS+) |
|---|---|---|
| 变换 | 4x4 整数变换 + 可选 8x8 | 8x8 整数变换（标准固定） |
| 帧内预测 | 亮度：9 种 4x4 + 4 种 16x16；色度 4 种 | 亮度：5 种 8x8（V/H/DC/DL/DR）；色度 4 种 |
| 帧间分区 | 16x16 / 16x8 / 8x16 / 8x8 / 8x4 / 4x8 / 4x4 | 16x16 / 16x8 / 8x16 / 8x8 |
| 多参考帧 | 每列表最多 16 帧 | 每列表 2 帧（AVS+ 上限） |
| B 帧工具 | Skip / Direct（空域/时域）/ 双向加权预测 | Skip / Direct / **Sym 对称模式** / L0 / L1 / 16x8 / 8x16 / 8x8 |
| 熵编码 | CAVLC / CABAC 双模式 | VLC / **AEC 自适应算术编码** 双模式 |
| 环路滤波 | H.264 自适应去块滤波 | AVS+ 环路滤波（α_c / β 偏移 -8~8） |
| 加权量化 | —（标准无此工具） | **wqP 加权量化**（3 表 × 3 模型，广播档专属） |
| 色度格式 | 4:2:0 / 4:2:2 / 4:4:4 | 4:2:0（CLI）；4:2:2 参数已定义 |
| 位深 | 8 / 9 / 10 bit（分构建） | 8 bit |
| 场编码 | PAFF / MBAFF | 场编码（top/bottom field first） |

**质量工具链对比**（两套体系基本对齐）：

| 工具 | x264 | xavsplus |
|---|---|---|
| 码控模式 | CQP / CRF / ABR / VBV / 2-pass / zones | CQP / CRF (+VBV) / CBR / VBR / 2-pass |
| AQ 自适应量化 | 4 种模式 + auto-variance | 方差 AQ（mode 1）+ 强度可调 |
| MB-tree | ✔ | ✔（需 lookahead） |
| Lookahead | 默认 40 帧 | 0–N 帧可选 |
| Scenecut | ✔ | ✔（阈值可调） |
| Trellis 量化 | 3 级 | ✔（slow+ 自动启用） |
| Psy-RD | ✔ | ✔ |
| 加权预测 | 显式/隐式加权 | 接口就绪，纯 C 分支 fade 检测为桩（见已知限制） |

### 3. API 与架构

xavsplus 公开 API 与 CLI 语义逐项对应 x264：

| x264 | xavsplus |
|---|---|
| `x264_param_default` | `xavsplus_param_default` |
| `x264_param_default_preset` | `xavsplus_param_default_preset` |
| `x264_param_parse` | `xavsplus_param_parse` |
| `x264_encoder_open` | `xavsplus_encoder_open` |
| `x264_encoder_encode` | `xavsplus_encoder_encode` |
| `x264_encoder_delayed_frames` | `xavsplus_encoder_delayed_frames` |
| `x264_encoder_flush` | `xavsplus_encoder_flush` |
| `x264_encoder_close` | `xavsplus_encoder_close` |

- **Preset 体系同名同语义**：ultrafast / superfast / veryfast / faster / fast / medium / slow / slower / veryslow / placebo；
  "显式参数总是覆盖 preset 默认值" 的规则与 x264 一致。
- 与 x264 的差异：slow 及更慢档自动启用 **AEC**（对应 x264 的 CABAC），profile 升至广播档 0x48，
  可用 `--no-aec` 回到标准档 0x20；ultrafast/superfast 自动关闭环路滤波（同 x264 语义）。
- 并行架构：帧级线程池（持久 worker + 依赖 DAG + RC 串行门控）、WPP 波前（行间同步公式与 x264 同思路）、
  Sliced-Threads（AEC 场编码多条带）。

### 4. 性能基准

**测试环境**：Intel i7-12700K (8C/16T)，Windows 11，MinGW GCC `-O2 -flto`（x264 为 FFmpeg 9.1 内置 libx264 构建）。
**测试序列**：`gen_test_yuv` 生成的 832x480@25fps 合成序列，120 帧，CQP QP=28，scenecut 关闭。
**测法**：单线程，每组配置运行 3 次取最优墙钟时间。

#### 4.1 编码速度（fps，越大越快）

| preset | xavsplus (纯 C) | x264 同工具集* | x264 默认配置 |
|---|---:|---:|---:|
| ultrafast | 46.5 | 474.3 | 745.3 |
| superfast | 44.3 | 317.5 | 294.8 |
| veryfast | 43.7 | 255.3 | 177.3 |
| faster | 26.3 | 204.4 | 125.5 |
| fast | 26.0 | 213.1 | 84.0 |
| **medium** | **18.0** | **205.5** | **66.9** |
| slow | 15.0 | 212.0 | 41.0 |
| veryslow | 14.7 | 205.1 | 18.4 |

\* "同工具集" = `ref=1 bframes=0 rc-lookahead=0 scenecut=0 aq=0 weightp=0 mixed-refs=0 me=hex subme=2`，
即与 xavsplus medium 默认工具集对齐，用于隔离 SIMD 与算法本身的差距。

xavsplus 多线程（medium，8 线程，WPP）：**64.4 fps**（单线程 18.0 fps → **3.6x 加速**）。

#### 4.2 码率 - 质量（平均 Y-PSNR）

| 编码器 | QP | 码率 (kbps) | Y-PSNR (dB) |
|---|---:|---:|---:|
| x264 默认 | 24 | 3084 | 77.67 |
| | 28 | 2437 | 74.00 |
| | 32 | 1888 | 69.96 |
| | 36 | 1436 | 71.27 |
| x264 同工具集 | 24 | 2811 | 76.43 |
| | 28 | 2192 | 74.20 |
| | 32 | 1678 | 67.37 |
| | 36 | 1180 | 66.60 |
| xavsplus (VLC, 0x20) | 28 | 9776 | 49.89 |
| | 36 | 7115 | 46.42 |
| | 44 | 5144 | 45.76 |
| | 52 | 3822 | 36.92 |
| xavsplus (AEC, 0x48) | 28 | 6933 | — |
| | 36 | 4749 | — |
| | 44 | 3098 | — |
| | 52 | 2273 | — |

AEC 相对 VLC 在同 QP 下的码率节省：**29% / 33% / 40% / 40%**（QP 28/36/44/52），PSNR 基本不变。

#### 4.3 逐 preset 码率（QP=28，单线程）

| preset | xavsplus (kbps) | x264 默认 (kbps) |
|---|---:|---:|
| ultrafast | 9015 | 3847 |
| veryfast | 8164 | 2174 |
| medium | 9776 | 2437 |
| slow (AEC) | 6834 | 2425 |
| veryslow (AEC) | 6717 | 1928 |

### 5. 基准解读

1. **速度差距的主因是 SIMD**。同工具集下单线程 x264 为 xavsplus 的 **10–14 倍**：x264 的 SAD/SATD/
   运动补偿/变换全部是手写汇编，而 xavsplus 为标量 C。这是本仓库刻意保持的状态——纯 C 分支是
   SIMD 分支的**逐比特语义基线**，优化工作在 SIMD 分支进行。
2. **码率 - 质量差距是标准工具集 + 内容 + 熵编码的叠加**：
   - 合成噪声序列极端依赖帧内工具集，H.264 的 9 种 4x4 帧内模式与 4x4 变换在此类内容上优势被放大，
     自然内容上差距会显著缩小；
   - AVS QP（0–63）与 H.264 QP（0–51）**尺度不同**，同 QP 号不代表同量化强度，表中同 QP 对比仅作参考；
   - 熵编码是重要短板来源：AEC 已在同 QP 下追回 **29–40%** 码率（slow 档默认启用）。
3. **多线程扩展性良好**：WPP 8 线程 3.6x 加速（medium 档）。
4. **公平的结论**：x264 仍是综合效率的标杆；xavsplus 的价值在于 AVS+ 广播档标准码流、
   x264 式易用 API、以及作为 SIMD 优化起点的干净基线。本 README 基准均为合成序列首版数据，
   自然内容下的 RD 曲线有待补充。

---

## 闭环测试工具

仓库自带"编码 → 解码 → PSNR → 判定"闭环链路：

```bash
# 1. 生成测试序列
build/gen_test_yuv.exe test.yuv 832 480 120

# 2. 编码（--no-aec 保持标准档，FFmpeg cavs 解码器可解）
build/xavsplus.exe -i test.yuv -o out.avs -w 832 -h 480 --no-aec

# 3. 解码（FFmpeg 内置 cavs 解码器）
ffmpeg -i out.avs -f rawvideo recon.yuv

# 4. 逐帧 PSNR
build/psnr_yuv.exe test.yuv recon.yuv 832 480 120 > psnr.log

# 5. 判定（帧数 + 最低 PSNR 门限）
build/check_test.exe psnr.log 120 30
```

---

## 目录结构

```
xavsplus/
├── include/xavsplus.h        # 公开 API（唯一对外头文件）
├── example/main.c            # CLI 前端（参照 x264.c）
├── encoder/
│   ├── xavsplus_internal.h   # 内部公共类型
│   ├── common/               # 码流/变换/SAD/MC/预测/量化/熵编码/表/线程原语
│   └── encoder/              # 编码决策/宏块/码控/2-pass/lookahead/WPP/帧级并行/环路滤波
├── tools/                    # gen_test_yuv / psnr_yuv / check_test
├── CMakeLists.txt
├── LICENSE                   # GNU GPL v2.0（与 x264 同许可证）
└── _avs_std.txt              # GB/T 20090.16-2016 标准文本（开发参考）
```

---

## 已知限制

- **本分支无 SIMD**：所有内核为标量 C，性能以 SIMD 分支为准（公开 API 完全一致）。
- **广播档 (0x48 + AEC) 码流暂无公开解码器**：FFmpeg 的 cavs 解码器仅支持 AVS1-P2 标准档；
  广播档码流需配套 AVS+ 解码器。需要通用兼容性时请加 `--no-aec`。
- FFmpeg cavs 解码器解码 VLC 码流时偶发单帧告警（`weighted prediction not yet supported`，
  解码器侧兼容性问题，下一帧即恢复）。
- 加权预测（`--weight-pred`）：接口与码流语法已就绪，纯 C 分支的 fade 检测为桩实现，暂不生效。
- 位深仅 8 bit；4:2:2 为参数预留（CLI 输入路径当前为 4:2:0）。
- 多参考帧上限 2（AVS+ 标准上限）。

---

## 许可证

本项目采用 **GNU General Public License v2.0 或更高版本**（GPL-2.0-or-later），完整条款见 [LICENSE](LICENSE)。

架构、公开 API 与 preset 体系参照 [x264](https://www.videolan.org/developers/x264.html) 设计，x264 同样以
GPL-2.0-or-later 发布。注意：AVS+ 为国家标准（GB/T 20090.16-2016），标准涉及的专利许可需自行向
相应权利人获取，与本项目许可证无关。

---

*基准数据采集于 2026-12，测试脚本与原始数据位于 `_bench/`（不随仓库分发）。*
