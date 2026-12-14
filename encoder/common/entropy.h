//======================================================================================================================
// entropy.h - AVS+ 熵编码模块
//
// 支持两种熵编码模式 (GB/T 20090.16-2016 第 8 节):
//   1. VLC (aec_enable=0): 0阶/k阶指数哥伦布码, 用于 ue(v)/se(v)/me(v)/ce(v)
//   2. AEC (aec_enable=1): 二元算术编码, 用于 ae(v)
//
// AEC 上下文模型: 每个上下文包含 mps(1位), cycno(2位), lgPmps(11位)
//   初始值: mps=0, cycno=0, lgPmps=1023
//   更新规则 (与解码器 update_ctx 完全一致):
//     LPS 命中: lgPmps += S_LG_PMPS_ADD[cycno], 若 >1023 则镜像并翻转 mps, cycno++
//     MPS 命中: cycno += (cycno==0), lgPmps -= (lgPmps>>(2+cycno)) + (lgPmps>>(2+cycno)>>2)
//======================================================================================================================
#ifndef XAVSPLUS_ENTROPY_H
#define XAVSPLUS_ENTROPY_H

#include <stdint.h>
#include "bitstream.h"
#include "xavsplus_internal.h"

//======================================================================================================================
// AEC 上下文模型 (与解码器 aec_dec_ctx 一致)
typedef struct
{
    int8_t  mps;      // 最大概率符号 (0 或 1)
    int8_t  cycno;    // 循环计数 (0~3)
    int16_t lg_pmps;  // LPS 概率负对数 (1~1023)
} aec_ctx;

//======================================================================================================================
// AEC 编码器状态 (二元算术编码器)
//
// 采用 GDM4.1 参考编码器架构: 跟踪 Elow + carry propagation
//   - low          : 区间下界 (对应参考编码器 Elow, 9 位有效)
//   - s1/t1        : range 的移位计数和低 8 位 (对应参考编码器 E_s1/E_t1)
//   - bits_to_follow: carry propagation 时挂起的位数 (对应 Ebits_to_follow)
//   - bits_to_go   : 缓冲剩余位数 (初始 9, 利用 "第一位被吞掉" 的技巧)
//   - MPS 路径: 更新 range 为 (s2,t2); 当 s1==8 时输出 1 位并左移 low (归一化)
//   - LPS 路径: 计算新 low, 输出 s2 位, 恢复 9 位 low, range 重置为 (0, tRlps&0xff)
//   - 上下文更新与解码器 update_ctx 完全一致
typedef struct
{
    uint32_t low;            // 区间下界 (对应参考编码器 Elow)
    int32_t  s1;             // range 移位计数 (对应参考编码器 E_s1)
    int32_t  t1;             // range 低 8 位 (对应参考编码器 E_t1)
    int32_t  bits_to_follow; // carry propagation 挂起位数
    int32_t  bits_to_go;     // 缓冲剩余位数 (初始 9)
    bits_writer* bw;         // 输出位流
    aec_ctx   ctx_ary[324];  // 上下文数组
} aec_encoder;

//======================================================================================================================
// VLC 编码辅助函数
//======================================================================

// me(v): 写入 CBP 的 CodeNum (帧内/帧间查表后用 ue 编码)
//   cbp        : 6 位编码模板
//   is_intra   : 1=帧内, 0=帧间
void write_me(bits_writer* bw, int cbp, int is_intra);

// ce(v): 写入 k 阶指数哥伦布码
static inline void write_ce(bits_writer* bw, uint32_t value, int k)
{
    bits_writer_write_egk(bw, value, k);
}

//======================================================================================================================
// AEC 编码器初始化与释放
//======================================================================

// 初始化 AEC 编码器 (绑定输出位流)
void aenc_init(aec_encoder* enc, bits_writer* bw);

// 重置 AEC 状态 (每个条带开始时调用)
void aenc_reset(aec_encoder* enc);

// 刷新 AEC (条带结束时调用, 输出剩余位数)
void aenc_flush(aec_encoder* enc);

//======================================================================================================================
// AEC 核心编码函数
//======================================================================

// 编码一个二元符号 (带上下文)
//   ctx_idx : 上下文索引 (0~323)
//   bin     : 待编码的二元符号 (0 或 1)
void aenc_decision(aec_encoder* enc, int ctx_idx, int bin);

// 编码一个合并上下文的二元符号 (与解码器 dec_decision2 对应)
// 合并两个上下文的概率模型后进行 decision, 同时更新两个上下文
//   ctx_idx1, ctx_idx2 : 两个上下文索引
//   bin                : 待编码的二元符号
void aenc_decision2(aec_encoder* enc, int ctx_idx1, int ctx_idx2, int bin);

// 编码一个等概率二元符号 (bypass, 无上下文)
void aenc_bypass(aec_encoder* enc, int bin);

// 编码 stuffing bit (每个宏块后调用, 与解码器 dec_stuffing_bit 对应)
//   bin = 0: MPS, 解码器继续下一个宏块
//   bin = 1: LPS, 解码器结束条带 (由 aenc_flush 编码)
void aenc_stuffing_bit(aec_encoder* enc, int bin);

//======================================================================================================================
// AEC 二值化与编码高层函数
//======================================================================

// 编码截断一元码 (TU): 用于 mb_skip_run, mb_qp_delta 等
//   value : 待编码值
//   max   : 最大值 (编码为 max 个 0, 无终止 1)
void aenc_write_tu(aec_encoder* enc, int ctx_base, int value, int max);

// 编码一元码 (U)
void aenc_write_u(aec_encoder* enc, int ctx_base, int value);

// 编码定长码 (FL)
void aenc_write_fl(aec_encoder* enc, int ctx_base, uint32_t value, int n);

// 编码 0 阶指数哥伦布码 (用于 mvdAbs 的后缀部分)
void aenc_write_eg0(aec_encoder* enc, uint32_t value);

// 编码 zero_cnt (零计数): 同一上下文反复编码 0, 最后编码 1 终止
//   c_idx    : 上下文索引
//   zero_cnt : 零的个数
//   max_cnt  : 最大零计数 (达到此值时不编码终止 1)
void aenc_write_zero_cnt(aec_encoder* enc, int c_idx, int zero_cnt, int max_cnt);

// 编码 mv_diff (动态上下文 + 自定义二值化)
//   base        : 上下文基址 (36 for X, 42 for Y)
//   mvd         : 运动矢量差值
//   mvd_abs_prev: 前一块的绝对MVD (用于上下文选择, 宏块起始为0)
void aenc_write_mvd(aec_encoder* enc, int base, int mvd, int mvd_abs_prev);

// 编码 intra_luma_pred_mode
//   mode            : 实际预测模式 (0~4)
//   most_prob_mode  : 最可能模式
void aenc_write_intra_luma_mode(aec_encoder* enc, int mode, int most_prob_mode);

// 编码 intra_chroma_pred_mode
//   mode   : 色度预测模式 (0~3)
//   ctxInc : 上下文增量 (基于邻居色度预测模式)
void aenc_write_intra_chroma_mode(aec_encoder* enc, int mode, int ctxInc);

// 编码 CBP (动态上下文 + 扩展)
//   cbp     : 编码块模式
//   leftCbp : 左邻块 CBP
//   topCbp  : 上邻块 CBP
void aenc_write_cbp(aec_encoder* enc, int cbp, int leftCbp, int topCbp);

// 编码 mb_type (P/B 帧宏块类型)
//   mb_type  : 宏块类型
//   pic_type : 图像类型 (AVS_PIC_TYPE_P / AVS_PIC_TYPE_B)
//   ctxInc   : B帧上下文增量 (基于邻居mb_type, P帧忽略)
void aenc_write_mb_type(aec_encoder* enc, int mb_type, int pic_type, int ctxInc);

// 编码 mb_qp_delta
//   qp_delta       : 量化参数增量
//   prev_delta_qp  : 前一个宏块的 qp_delta (用于上下文选择)
void aenc_write_qp_delta(aec_encoder* enc, int qp_delta, int prev_delta_qp);

// 编码 mb_skip_run (TU + zero_cnt)
void aenc_write_skip_run(aec_encoder* enc, int skip_run);

//======================================================================================================================
// 系数编码 (VLC 模式)
//======================================================================

// 写入 8x8 块的变换系数 (VLC 模式)
//   level     : 量化电平 (int16[64], 已按反扫描顺序排列)
//   cbp_block : 该块是否有非零系数 (1/0)
//   is_intra  : 1=帧内, 0=帧间
//   is_chroma : 1=色度, 0=亮度
//   bw        : 输出位流
void write_coeff_vlc(bits_writer* bw, const int16_t* level, int cbp_block,
                     int is_intra, int is_chroma);

//======================================================================================================================
// 系数编码 (AEC 模式)
//======================================================================

// 写入 8x8 块的变换系数 (AEC 模式)
//   enc       : AEC 编码器
//   level     : 量化电平 (int16[64], 已按反扫描顺序排列)
//   cbp_block : 该块是否有非零系数 (1/0)
//   is_intra  : 1=帧内, 0=帧间
//   is_chroma : 1=色度, 0=亮度
//   ctx_start : trans_coefficient 起始上下文索引
void write_coeff_aec(aec_encoder* enc, const int16_t* level, int cbp_block,
                     int is_intra, int is_chroma, int ctx_start);

// 场编码扫描表切换标志 (0=帧扫描 g_inv_scan[0..63], 1=场扫描 g_inv_scan[64..127])
extern int g_use_field_scan;

// 构建 VLC 码直接索引表 (encoder 打开时调用一次, 单线程; 之后各 worker 只读)
void vlc_lut_init(void);

// trellis RDO 用: 估算 (level, run) 在给定 VLC 表中的编码位数 (精确查表 + egk 位数)
//   tab_kind: 0=帧内亮度, 1=帧间亮度, 2=色度; vlc_idx 为当前 VLC 表状态 (0~6)
int vlc_coeff_bits(int signed_level, int run, int tab_kind, int vlc_idx);

#endif // XAVSPLUS_ENTROPY_H