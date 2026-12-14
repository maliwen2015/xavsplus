//======================================================================================================================
// macroblock.c - AVS+ 宏块编码模块实现
//
// 实现宏块级别的码流写入与重建, 严格遵循 GB/T 20090.16-2016 第 7.4 节的语法顺序
// 与解码器 dec_macroblock_I8x8 / dec_macroblock_P16x16 等函数形成逆过程

//======================================================================================================================
#include "macroblock.h"
#include "common/tables.h"
#include "common/quant.h"
#include <assert.h>
#include <string.h>
#include <math.h>


//======================================================================================================================
// 前置声明

//======================================================================================================================
static int macroblock_encode_i_internal(mb_encode_ctx* ctx, mb_info* mb);
static int compute_intra_cbp_for_b_vlc(mb_encode_ctx* ctx, mb_info* mb);
static mv_t compute_mvp_b16x16(mb_encode_ctx* ctx, int dir, int cur_ref_idx);
static void mc_predict_16x16(mb_encode_ctx* ctx, int ref_idx,
                              uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr,
                              mv_t mv);
static void avg_predict_16x16(uint8_t* dst_luma, const uint8_t* pred_luma,
                               uint8_t* dst_cb, const uint8_t* pred_cb,
                               uint8_t* dst_cr, const uint8_t* pred_cr);
static void reconstruct_b_direct(mb_encode_ctx* ctx,
                                  uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr);
static void mc_predict_8x8(mb_encode_ctx* ctx, int ref_idx, int blk_idx,
                            mv_t mv, uint8_t* luma8, uint8_t* cb4, uint8_t* cr4);
static mv_t compute_mvp_b_partition(mb_encode_ctx* ctx, int mb_type, int part,
                                     int dir, int cur_ref_idx,
                                     const mv_t cur_mvs[4][2], const int cur_refs[4][2]);


//======================================================================================================================
// 内部辅助: 获取最可能帧内预测模式 (与解码器 get_intra_pred_mode 一致)

//======================================================================================================================
static int8_t get_most_prob_mode(int pred_a, int pred_b)
{
    if (pred_a < -1) pred_a = -1;
    if (pred_a > 4)  pred_a = 4;
    if (pred_b < -1) pred_b = -1;
    if (pred_b > 4)  pred_b = 4;
    return g_intra_pred_mode_tab[pred_a + 1][pred_b + 1];
}


//======================================================================================================================
// 内部辅助: 写入帧内亮度预测模式 (VLC 模式)
// 标准表 47: 1 位 pred_mode_flag, 若为 0 则跟 2 位 intra_luma_pred_mode
//   bw            : 位流写入器
//   mode          : 实际预测模式 (0~4)
//   most_prob_mode: 最可能模式 (0~4)

//======================================================================================================================
static void write_intra_luma_mode_vlc(bits_writer* bw, int mode, int most_prob_mode)
{
    if (mode == most_prob_mode)
    {
        bits_writer_write1(bw, 1);   // pred_mode_flag = 1
    }
    else
    {
        bits_writer_write1(bw, 0);   // pred_mode_flag = 0
        // 调整非最可能模式的编号: 若 mode > most_prob_mode 则减 1
        int rem = mode;
        if (mode > most_prob_mode)
            rem--;
        bits_writer_write_bits(bw, (uint32_t)rem, 2);   // intra_luma_pred_mode
    }
}


//======================================================================================================================
// 内部辅助: 写入帧内亮度预测模式 (AEC 模式)

//======================================================================================================================
static void write_intra_luma_mode_aec(aec_encoder* aenc, int mode, int most_prob_mode)
{
    aenc_write_intra_luma_mode(aenc, mode, most_prob_mode);
}


//======================================================================================================================
// 内部辅助: 写入帧内色度预测模式
// VLC: ue(v), 0~3
// AEC: aenc_write_intra_chroma_mode

//======================================================================================================================
static void write_intra_chroma_mode_vlc(bits_writer* bw, int mode)
{
    bits_writer_write_ue(bw, (uint32_t)mode);
}

static void write_intra_chroma_mode_aec(aec_encoder* aenc, int mode, int ctxInc)
{
    aenc_write_intra_chroma_mode(aenc, mode, ctxInc);
}


//======================================================================================================================
// 内部辅助: 写入 CBP
// VLC: me(v), 查 g_cbp_intra_code / g_cbp_inter_code 后用 ue 编码
// AEC: aenc_write_cbp

//======================================================================================================================
static void write_cbp_vlc(bits_writer* bw, int cbp, int is_intra)
{
    write_me(bw, cbp, is_intra);
}

static void write_cbp_aec(aec_encoder* aenc, int cbp, int leftCbp, int topCbp)
{
    aenc_write_cbp(aenc, cbp, leftCbp, topCbp);
}


//======================================================================================================================
// 内部辅助: 写入 qp_delta
// VLC: se(v)
// AEC: aenc_write_qp_delta

//======================================================================================================================
static void write_qp_delta_vlc(bits_writer* bw, int qp_delta)
{
    bits_writer_write_se(bw, qp_delta);
}

static void write_qp_delta_aec(aec_encoder* aenc, int qp_delta, int prev_qp_delta)
{
    aenc_write_qp_delta(aenc, qp_delta, prev_qp_delta);
}


//======================================================================================================================
// 内部辅助: 写入运动矢量差值 (VLC 模式)
// 标准: mvd(x) 和 mvd(y) 各一个 se(v)

//======================================================================================================================
static void write_mvd_vlc(bits_writer* bw, int mvd_x, int mvd_y)
{
    bits_writer_write_se(bw, mvd_x);
    bits_writer_write_se(bw, mvd_y);
}


//======================================================================================================================
// 内部辅助: 写入运动矢量差值 (AEC 模式)
//   mvd_abs_prev_x/y: 前一块的绝对MVD (用于上下文选择, 宏块起始为0)

//======================================================================================================================
static void write_mvd_aec(aec_encoder* aec, int mvd_x, int mvd_y,
                           int16_t* mvd_abs)
{
    aenc_write_mvd(aec, 36, mvd_x, mvd_abs[0]);
    aenc_write_mvd(aec, 42, mvd_y, mvd_abs[1]);
    mvd_abs[0] = (int16_t)(mvd_x < 0 ? -mvd_x : mvd_x);
    mvd_abs[1] = (int16_t)(mvd_y < 0 ? -mvd_y : mvd_y);
}


//======================================================================================================================
// 内部辅助: 写入参考帧索引
//   pic_ref_flag=1: 不写入 (固定单参考)
//   pic_ref_flag=0, frame_coding=1 (帧编码): 1 位
//   pic_ref_flag=0, frame_coding=0 (场编码): 2 位

//======================================================================================================================
static void write_ref_idx_vlc(bits_writer* bw, int ref_idx, int pic_ref_flag, int frame_coding)
{
    if (pic_ref_flag)
        return;
    if (frame_coding)
        bits_writer_write1(bw, (uint8_t)ref_idx);
    else
        bits_writer_write_bits(bw, (uint32_t)ref_idx, 2);
}


//======================================================================================================================
// AEC 编码: P 帧参考帧索引 (与解码器 avs_aec_parser_dec_ref_idx_P 一致)
//   ctxInc: 上下文增量 (由相邻块的 ref_idx 决定)
//   ref_idx: 0..4
//   二值化: decision(30+ctxInc)=1 → 0; 否则 decision(34)=1 → 1; 否则 decision(35)=1 → 2/3; 否则 4

//======================================================================================================================
static void aenc_write_ref_idx_p(aec_encoder* aenc, int ref_idx, int ctxInc)
{
    if (ref_idx == 0)
    {
        aenc_decision(aenc, 30 + ctxInc, 1);
    }
    else if (ref_idx == 1)
    {
        aenc_decision(aenc, 30 + ctxInc, 0);
        aenc_decision(aenc, 34, 1);
    }
    else if (ref_idx == 2)
    {
        aenc_decision(aenc, 30 + ctxInc, 0);
        aenc_decision(aenc, 34, 0);
        aenc_decision(aenc, 35, 1);
    }
    else if (ref_idx == 3)
    {
        aenc_decision(aenc, 30 + ctxInc, 0);
        aenc_decision(aenc, 34, 0);
        aenc_decision(aenc, 35, 0);
        aenc_decision(aenc, 35, 1);
    }
    else // ref_idx >= 4
    {
        aenc_decision(aenc, 30 + ctxInc, 0);
        aenc_decision(aenc, 34, 0);
        aenc_decision(aenc, 35, 0);
        aenc_decision(aenc, 35, 0);
    }
}

// INC_REFIDX: 与解码器宏定义一致 (mbc->skip_flag ? 0 : (mbc->ref_idxs[i][0] > 0))
static inline int enc_inc_refidx(const mb_context* mbc, int i)
{
    return mbc->avail ? (mbc->skip_flag ? 0 : (mbc->ref_idxs[i][0] > 0)) : 0;
}

// INC_REF_L0 / INC_REF_L1: 与解码器宏定义一致 (B 帧参考帧索引上下文)
//   INC_REF_L0(mbc, i) = mbc->not_bd8x8[i] ? (mbc->ref_idxs[i][0] > 1) : 0
//   INC_REF_L1(mbc, i) = mbc->not_bd8x8[i] ? (mbc->ref_idxs[i][0] < 0 && mbc->ref_idxs[i][1] > 1) : 0
static inline int enc_inc_ref_l0(const mb_context* mbc, int i)
{
    return mbc->not_bd8x8[i] ? (mbc->ref_idxs[i][0] > 1) : 0;
}
static inline int enc_inc_ref_l1(const mb_context* mbc, int i)
{
    return mbc->not_bd8x8[i] ? (mbc->ref_idxs[i][0] < 0 && mbc->ref_idxs[i][1] > 1) : 0;
}


//======================================================================================================================
// gen_b_block_pred_8x8: 为 B 帧的一个 8x8 子块生成预测, 并放置到 16x16/8x8 缓冲区的对应位置
//   blk_idx  : 0-3 (MB 内的 8x8 块索引)
//   predFlag : B_PRED_FWD / B_PRED_BCK / B_PRED_SYM
//   mv_fwd   : 前向 MV (FWD 和 SYM 使用)
//   mv_bwd   : 后向 MV (BCK 和 SYM 使用)
//   pred_luma: 16x16 亮度缓冲 (stride=16)
//   pred_cb  : 8x8  Cb 缓冲 (stride=8)
//   pred_cr  : 8x8  Cr 缓冲 (stride=8)

//======================================================================================================================
static void gen_b_block_pred_8x8(mb_encode_ctx* ctx, int blk_idx, int predFlag,
                                  mv_t mv_fwd, mv_t mv_bwd,
                                  uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr)
{
    uint8_t luma8[64], cb4[16], cr4[16];

    if (predFlag == B_PRED_FWD)
    {
        mc_predict_8x8(ctx, 0, blk_idx, mv_fwd, luma8, cb4, cr4);
    }
    else if (predFlag == B_PRED_BCK)
    {
        mc_predict_8x8(ctx, 1, blk_idx, mv_bwd, luma8, cb4, cr4);
    }
    else // B_PRED_SYM
    {
        uint8_t lf[64], cf[16], rf[16];
        uint8_t lb[64], cb[16], rb[16];
        int bwd_ref = (ctx->frame_coding == 0) ? 3 : 1;
        mc_predict_8x8(ctx, 0, blk_idx, mv_fwd, lf, cf, rf);
        mc_predict_8x8(ctx, bwd_ref, blk_idx, mv_bwd, lb, cb, rb);
        for (int i = 0; i < 64; i++) luma8[i] = (uint8_t)((lf[i] + lb[i] + 1) >> 1);
        for (int i = 0; i < 16; i++) { cb4[i] = (uint8_t)((cf[i] + cb[i] + 1) >> 1); cr4[i] = (uint8_t)((rf[i] + rb[i] + 1) >> 1); }
    }

    // 拷贝到完整 MB 缓冲区
    int bx = (blk_idx & 1) * 8;
    int by = (blk_idx & 2) * 4;
    int cx = (blk_idx & 1) * 4;
    int cy = (blk_idx & 2) * 2;
    for (int j = 0; j < 8; j++)
        memcpy(pred_luma + (by + j) * 16 + bx, luma8 + j * 8, 8);
    for (int j = 0; j < 4; j++)
    {
        memcpy(pred_cb + (cy + j) * 8 + cx, cb4 + j * 4, 4);
        memcpy(pred_cr + (cy + j) * 8 + cx, cr4 + j * 4, 4);
    }
}


//======================================================================================================================
// 内部辅助: 编码一个 8x8 残差块 (正变换 + 量化 + 熵写入 + 重建)
//
// 流程:
//   1. sub_block_8x8: residual = src - pred
//   2. fdct_8x8:     dct = DCT(residual)
//   3. quant_8x8:     level = quant(dct, qp, wqm)
//   4. 熵写入系数 (VLC 或 AEC)
//   5. 若 cbp_block: dequant_8x8 + idct_8x8_add 重建到 dst
//      否则: pred 直接拷贝到 dst
//
// 参数:
//   ctx       : 编码上下文
//   src       : 原始像素 (8x8)
//   src_stride: 原始图像行步长
//   pred      : 预测像素 (8x8)
//   pred_stride: 预测行步长
//   dst       : 重建像素输出 (8x8)
//   dst_stride: 重建行步长
//   qp        : 量化参数
//   cbp_block : 该块是否有非零系数
//   is_intra  : 1=帧内, 0=帧间
//   is_chroma : 1=色度, 0=亮度
//   level_out : 输出量化电平 (int16[64], 供后续使用)
//   ctx_start : AEC 上下文起始索引 (仅 AEC 模式)

//======================================================================================================================
static void encode_residual_block(mb_encode_ctx* ctx,
                                   const uint8_t* src, int src_stride,
                                   const uint8_t* pred, int pred_stride,
                                   uint8_t* dst, int dst_stride,
                                   int qp, int cbp_block,
                                   int is_intra, int is_chroma,
                                   int16_t* level_out, int ctx_start)
{
    // 残差缓冲 (8x8, 行步长为 8)
    int16_t residual[64];
    int32_t dct[64];

    // 步骤 1: 计算残差 residual = src - pred
    ctx->dsp->sub_block_8x8(residual, 8, src, src_stride, pred, pred_stride);

    if (!cbp_block)
    {
        // 无残差: 预测直接拷贝到重建
        for (int j = 0; j < 8; j++)
        {
            memcpy(dst + j * dst_stride, pred + j * pred_stride, 8);
        }
        memset(level_out, 0, sizeof(int16_t) * 64);
        return;
    }

    // 步骤 2: 正向 DCT
    ctx->dsp->fdct_8x8(dct, residual, 8);

    // 步骤 3: 量化 (Trellis 或常规)
    const uint8_t* wqm = ctx->wqm;
    uint8_t default_wqm[64];
    if (!wqm)
    {
        get_default_wqm(default_wqm);
        wqm = default_wqm;
    }
    // 量化偏置: RC 驱动 (CBR/VBR 超支时压低偏置增强置零, CQP/CRF 恒为 round)
    int qz_bias = is_intra ? ctx->qz_bias_intra : ctx->qz_bias_inter;
    if (ctx->trellis_enable)
    {
        // Trellis 量化: RDO 优化系数 (保留 vs 置零)
        double lambda = xavs_lambda(qp);
        trellis_quant_8x8(level_out, dct, qp, wqm, lambda, qz_bias, is_intra ? 0 : 1);
    }
    else
    {
        ctx->dsp->quant_8x8(level_out, dct, qp, wqm, qz_bias);
    }

    // 修复: CBP=1 但量化后系数全为 0 时:
    // - AEC 模式: write_coeff_aec 的 count==0 路径会写入幻影序列 (level=1, run=1, EOB),
    //   解码器解析为扫描位置 0 (DC) 处 level=1, 重建会叠加 dequant(1) 的 DC 残差
    //   (qp28 时约 +1/像素)。若编码器重建不含该残差, 编解码不一致且经帧间参考
    //   累积漂移 (曾导致 trellis+B帧+AEC 组合 PSNR 从 37dB 掉到 27dB)。
    //   此处将 level_out[0] 置 1: 码流比特与 count==0 幻影序列完全相同, 但编码器
    //   重建与解码器严格一致。
    // - VLC 模式: write_coeff_vlc 的 count==0 路径只写入 EOB, 解码器解析为无系数,
    //   重建使用全 0, 与编码器一致, 无需修改 level_out。

    // 步骤 4: 熵写入系数
    if (ctx->aec_enable && ctx->aenc)
    {
        // AEC 语法要求有码块至少 1 个系数: 若量化后全零, 置 DC=1 使编码器
        // 重建与解码器解析的幻影系数一致 (write_coeff_aec 的 count==0 兜底
        // 路径写入的就是 DC 处 level=1, 两者码流等价)
        int all_zero = 1;
        for (int i = 0; i < 64; i++)
        {
            if (level_out[i] != 0) { all_zero = 0; break; }
        }
        if (all_zero)
            level_out[0] = 1;

        write_coeff_aec(ctx->aenc, level_out, 1, is_intra, is_chroma, ctx_start);
    }
    else
    {
        write_coeff_vlc(ctx->bw, level_out, 1, is_intra, is_chroma);
    }

    // 步骤 5: 重建 (反量化 + 反变换 + 叠加预测)
    // 注意: dst 和 src 是同一指针, 需先将 pred 拷贝到 dst, 再叠加 IDCT 残差
    // 否则重建结果为 src + residual 而非 pred + residual
    int16_t coeff_recon[64];
    ctx->dsp->dequant_8x8(coeff_recon, level_out, qp, wqm);
    for (int j = 0; j < 8; j++)
        memcpy(dst + j * dst_stride, pred + j * pred_stride, 8);
    ctx->dsp->idct_8x8_add(dst, dst_stride, coeff_recon);
}


//======================================================================================================================
// quantize_recon_block: 量化 + 重建 (不写入码流), 供 CBP 判定后移使用
//
// 与 encode_residual_block 的区别: 语法写入与量化/重建解耦。
// CBP 判定后移的核心: 先量化得到实际非零结果再决定 cbp 位,
// 保证 cbp_bit=1 蕴含系数非零, 从根源消除 AEC count==0 幻影序列
// (CBP 判定与编码量化不同步时, 幻影开销会随 count==0 块数量暴增,
//  曾导致死区量化实验码率涨 12 倍 + PSNR 崩 16dB)。
//
// 返回: 1=有非零系数 (cbp 位应置 1), 0=全零 (cbp 位应为 0, 重建=pred 拷贝)
//======================================================================================================================
static int quantize_recon_block(mb_encode_ctx* ctx,
                                const uint8_t* src, int src_stride,
                                const uint8_t* pred, int pred_stride,
                                uint8_t* dst, int dst_stride,
                                int qp, int is_intra, int is_chroma,
                                int16_t* level_out)
{
    (void)is_chroma;   // 预留: 与 encode_residual_block 同签名时一致 (量化行为按 is_intra 下)
    int16_t residual[64];
    int32_t dct[64];

    // 残差 + 正变换 + 量化 (Trellis 或常规, 与 encode_residual_block 一致)
    ctx->dsp->sub_block_8x8(residual, 8, src, src_stride, pred, pred_stride);
    ctx->dsp->fdct_8x8(dct, residual, 8);

    const uint8_t* wqm = ctx->wqm;
    uint8_t default_wqm[64];
    if (!wqm)
    {
        get_default_wqm(default_wqm);
        wqm = default_wqm;
    }
    // 量化偏置: RC 驱动 (CBR/VBR 超支时压低偏置增强置零, CQP/CRF 恒为 round)
    int qz_bias = is_intra ? ctx->qz_bias_intra : ctx->qz_bias_inter;
    if (ctx->trellis_enable)
    {
        // Trellis 量化: RDO 优化系数 (保留 vs 置零)
        double lambda = xavs_lambda(qp);
        trellis_quant_8x8(level_out, dct, qp, wqm, lambda, qz_bias, is_intra ? 0 : 1);
    }
    else
    {
        ctx->dsp->quant_8x8(level_out, dct, qp, wqm, qz_bias);
    }

    int nnz = 0;
    for (int i = 0; i < 64; i++)
    {
        if (level_out[i] != 0) { nnz = 1; break; }
    }

    // 重建: 全零块 = pred 拷贝 (与 cbp_bit=0 的解码器行为一致);
    // 非零块 = pred + IDCT(反量化系数)
    if (!nnz)
    {
        for (int j = 0; j < 8; j++)
            memcpy(dst + j * dst_stride, pred + j * pred_stride, 8);
        return 0;
    }

    int16_t coeff_recon[64];
    ctx->dsp->dequant_8x8(coeff_recon, level_out, qp, wqm);
    for (int j = 0; j < 8; j++)
        memcpy(dst + j * dst_stride, pred + j * pred_stride, 8);
    ctx->dsp->idct_8x8_add(dst, dst_stride, coeff_recon);
    return 1;
}


//======================================================================================================================
// write_coeff_block: 仅写入系数语法 (量化+重建已由 quantize_recon_block 完成)
//
// 调用前提: 该块 cbp 位为 1 且量化后至少 1 个非零系数 (由 CBP 判定后移保证)。
// write_coeff_aec 内部的 count==0 幻影兜底在本路径下不可达, 仅作为防御保留。
//======================================================================================================================
static void write_coeff_block(mb_encode_ctx* ctx, const int16_t* level_out,
                              int is_intra, int is_chroma, int ctx_start)
{
    if (ctx->aec_enable && ctx->aenc)
        write_coeff_aec(ctx->aenc, level_out, 1, is_intra, is_chroma, ctx_start);
    else
        write_coeff_vlc(ctx->bw, level_out, 1, is_intra, is_chroma);
}


//======================================================================================================================
// 内部辅助: 仅重建 (不写入码流), 用于 Skip 宏块
//   pred -> dst (直接拷贝预测值)

//======================================================================================================================
static void reconstruct_block_copy(const uint8_t* pred, int pred_stride,
                                    uint8_t* dst, int dst_stride, int w, int h)
{
    for (int j = 0; j < h; j++)
    {
        memcpy(dst + j * dst_stride, pred + j * pred_stride, w);
    }
}


//======================================================================================================================
// macroblock_write_skip_run: 写入宏块跳过游程

//======================================================================================================================
void macroblock_write_skip_run(mb_encode_ctx* ctx, int skip_run)
{
    if (ctx->aec_enable && ctx->aenc)
    {
        aenc_write_skip_run(ctx->aenc, skip_run);
    }
    else
    {
        bits_writer_write_ue(ctx->bw, (uint32_t)skip_run);
    }
}


//======================================================================================================================
// macroblock_reset_context: 重置宏块上下文 (第一行: 重置 left + top 为不可用)

//======================================================================================================================
void macroblock_reset_context(mb_context* left_mb, mb_context* top_line, int mb_count)
{
    // 左边界: 标记为不可用
    // 与解码器 reset_mbctx 一致: cbp=0xFF, cur_qp=-127, ref_idxs=-1, ip_mode=-1
    memset(left_mb, 0, sizeof(mb_context));
    left_mb->avail = 0;
    left_mb->ip_mode[0] = -1;
    left_mb->ip_mode[1] = -1;
    left_mb->cbp = 0xFF;
    left_mb->cur_qp = -127;
    memset(left_mb->ref_idxs, -1, sizeof(left_mb->ref_idxs));

    // 上方行: 全部标记为不可用 (与解码器 reset_top_mbs_PB 一致)
    for (int i = 0; i < mb_count; i++)
    {
        mb_context* top = &top_line[i];
        memset(top, 0, sizeof(mb_context));
        top->avail = 0;
        top->ip_mode[0] = -1;
        top->ip_mode[1] = -1;
        top->cbp = 0xFF;
        top->cur_qp = -127;
        memset(top->ref_idxs, -1, sizeof(top->ref_idxs));
    }
}


//======================================================================================================================
// macroblock_reset_left_context: 重置左边界上下文 (后续行: 仅重置 left)
// 与解码器行切换时的 left_mb 重置一致: ip_mode=-1, avail=0, c_ip_flag=0, cbp=0xFF, cur_qp=-127

//======================================================================================================================
void macroblock_reset_left_context(mb_context* left_mb)
{
    memset(left_mb, 0, sizeof(mb_context));
    left_mb->avail = 0;
    left_mb->ip_mode[0] = -1;
    left_mb->ip_mode[1] = -1;
    left_mb->cbp = 0xFF;
    left_mb->cur_qp = -127;
    memset(left_mb->ref_idxs, -1, sizeof(left_mb->ref_idxs));
}


//======================================================================================================================
// 内部辅助: 三数中值

//======================================================================================================================
static inline int media3_int(int x, int y, int z)
{
    int xymax = (x > y) ? x : y;
    int xymin = (x < y) ? x : y;
    int t = (z < xymax) ? z : xymax;
    return (t > xymin) ? t : xymin;
}


//======================================================================================================================
// B 帧运动矢量缩放辅助函数 (与解码器 sym_mv_scale / BD_forward_scale 对应)

//======================================================================

// B_Sym 后向 MV 缩放: mv_back = -((mv_fwd * scale + 256) >> 9)
static inline mv_t sym_mv_scale(mv_t mv_fwd, int scale)
{
    mv_t r;
    r.x = (int16_t)(-((mv_fwd.x * scale + 256) >> 9));
    r.y = (int16_t)(-((mv_fwd.y * scale + 256) >> 9));
    return r;
}

// B_Direct 前向 MV 缩放 (与解码器 BD_forward_scale 一致)
//   mvRef : 后向参考帧中 colocated MB 的 MV
//   dist  : colRefIdx 对应的 bd_dist
//   den   : den_dist[0] (前向距离倒数)
static inline mv_t bd_forward_scale(mv_t mvRef, int dist, int den)
{
    mv_t r;
    int sign, absv;
    sign = mvRef.x >> 31;
    absv = (mvRef.x ^ sign) - sign;
    r.x = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    sign = mvRef.y >> 31;
    absv = (mvRef.y ^ sign) - sign;
    r.y = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    return r;
}

// B_Direct 后向 MV 缩放 (与解码器 BD_back_scale 一致)
static inline mv_t bd_back_scale(mv_t mvRef, int dist, int den)
{
    mv_t r;
    int sign, absv;
    sign = mvRef.x >> 31;
    absv = (mvRef.x ^ sign) - sign;
    sign = ~sign;
    r.x = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    sign = mvRef.y >> 31;
    absv = (mvRef.y ^ sign) - sign;
    sign = ~sign;
    r.y = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    return r;
}


//======================================================================================================================
// get_bd_mv: 计算 B_Direct 的前向和后向 MV (与解码器 get_BD_mv 一致, 仅帧编码)
//   ctx     : 编码上下文 (含 col_mvs, ref_dist, den_dist)
//   blk_idx : 8x8 块索引 (0-3)
//   ref_idxs : 输出 [0]=前向 ref_idx, [1]=后向 ref_idx
//   out_mvs  : 输出 [0]=前向 MV, [1]=后向 MV

//======================================================================================================================
static void get_bd_mv(mb_encode_ctx* ctx, int blk_idx,
                       int8_t ref_idxs[2], mv_t out_mvs[2])
{
    // 场编码: B_Direct MV 推导 (与解码器 avsplus.c:16795-16818 非AVS+路径一致)
    // pb_field_enhanced_flag=0, 解码器使用 dec_idx 选择 col_mvs 和 bd_dist
    if (ctx->frame_coding == 0 && ctx->col_frame)
    {
        int dec_idx = ctx->curr->topfield_first ^ ctx->col_topfield_first ^ ctx->field_idx;
        const enc_col_mvs* colMv = ctx->col_mvs_base +
            (dec_idx * ctx->mb_height_field + ctx->mb_y) * ctx->col_mb_width + ctx->mb_x;
        int colRefIdx = colMv->ref_idxs[blk_idx];

        if (colRefIdx < 0)
        {
            // I 宏块: 使用空间预测 MV
            ref_idxs[0] = 0;
            ref_idxs[1] = 1;
            out_mvs[0] = compute_mvp_b16x16(ctx, 0, 0);
            out_mvs[1] = compute_mvp_b16x16(ctx, 1, 1);
        }
        else
        {
            ref_idxs[0] = (dec_idx == colRefIdx) ? 0 : 2;
            ref_idxs[1] = (ctx->field_idx << 1) + 1;
            int distDen = ctx->col_frame->bd_dist[dec_idx][colRefIdx];
            mv_t mvRef;
            mvRef.x = colMv->mvs[blk_idx][0];
            mvRef.y = colMv->mvs[blk_idx][1];
            out_mvs[0] = bd_forward_scale(mvRef, ctx->ref_dist_field[ref_idxs[0]], distDen);
            out_mvs[1] = bd_back_scale(mvRef, ctx->ref_dist_field[ref_idxs[1]], distDen);
        }
        return;
    }

    // 帧编码: 前向 ref=0, 后向 ref=1
    ref_idxs[0] = 0;
    ref_idxs[1] = 1;

    const enc_col_mvs* colMv = ctx->col_mvs + ctx->mb_y * ctx->col_mb_width + ctx->mb_x;
    int colRefIdx = colMv->ref_idxs[blk_idx];

    if (colRefIdx < 0)
    {
        out_mvs[0] = compute_mvp_b16x16(ctx, 0, 0);
        out_mvs[1] = compute_mvp_b16x16(ctx, 1, 1);
    }
    else
    {
        mv_t mvRef;
        mvRef.x = colMv->mvs[blk_idx][0];
        mvRef.y = colMv->mvs[blk_idx][1];
        int distDen = ctx->ref[1]->bd_dist[0][colRefIdx];
        out_mvs[0] = bd_forward_scale(mvRef, ctx->ref_dist[0], distDen);
        out_mvs[1] = bd_back_scale(mvRef, ctx->ref_dist[1], distDen);
    }
}


//======================================================================================================================
// compute_mvp_b16x16: 计算 B16x16 宏块的运动矢量预测值 (MVP)
//   dir: 0=前向, 1=后向
// 与解码器 get_mb_mv_pred 逻辑完全一致

//======================================================================================================================
static mv_t compute_mvp_b16x16(mb_encode_ctx* ctx, int dir, int cur_ref_idx)
{
    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;
    int mb_x = ctx->mb_x;
    int mb_width = (ctx->curr->width + 15) / 16;

    // nbs[0] = 左 (BlockA)
    int ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][dir] : -1;
    mv_t mv_a;
    if (left_mb->avail)
        mv_a = left_mb->mvs[0][dir];
    else { mv_a.x = 0; mv_a.y = 0; }

    // nbs[1] = 上 (BlockB)
    int ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
    mv_t mv_b;
    if (top_mb->avail)
        mv_b = top_mb->mvs[0][dir];
    else { mv_b.x = 0; mv_b.y = 0; }

    // nbs[2] = 右上 (BlockC) 或 左上 (BlockD)
    int ref_idx_c;
    mv_t mv_c;
    mv_c.x = 0; mv_c.y = 0;
    if (mb_x + 1 < mb_width && top_mb[1].avail)
    {
        // 使用右上 (BlockC) 的 dir 方向参考
        ref_idx_c = top_mb[1].ref_idxs[0][dir];
        mv_c = top_mb[1].mvs[0][dir];
    }
    else if (mb_x > 0 && top_mb[-1].avail)
    {
        // 使用左上 (BlockD) 的 dir 方向参考
        ref_idx_c = top_mb[-1].ref_idxs[1][dir];
        mv_c = top_mb[-1].mvs[1][dir];
    }
    else
    {
        ref_idx_c = -1;
    }

    // get_mv_pred 逻辑 (与解码器 get_mv_pred 一致)
    static const uint8_t S_MV_REF_IDX[8] = { 7, 7, 7, 2, 7, 1, 0, 0 };
    int msk = ((ref_idx_a >> 31) & 1) | ((ref_idx_b >> 31) & 2) | ((ref_idx_c >> 31) & 4);
    int idx = S_MV_REF_IDX[msk];

    if (idx <= 2)
    {
        if (idx == 0) return mv_a;
        if (idx == 1) return mv_b;
        return mv_c;
    }

    // 2+ 个邻居可用: 根据参考帧距离进行 MV 缩放后中值预测
    // 与解码器 mv_scale 一致: mv_scaled = (mv * scale + (mv >> 31) + 256) >> 9
    // scale = den_dist[neighbor_ref_idx] * ref_dist[current_ref_idx]
    int cur_ref_dist;
    int den_a, den_b, den_c;
    if (ctx->frame_coding == 0)
    {
        // 场编码: 使用 ref_dist_field/den_dist_field, cur_ref_idx 为当前块实际 ref_idx (0/1/2/3)
        cur_ref_dist = ctx->ref_dist_field[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist_field[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist_field[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist_field[ref_idx_c] : 512;
    }
    else
    {
        // 帧编码: 使用 ref_dist/den_dist, cur_ref_idx 为 0(前向) 或 1(后向)
        cur_ref_dist = ctx->ref_dist[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist[ref_idx_c] : 512;
    }

    int scale_a = den_a * cur_ref_dist;
    int scale_b = den_b * cur_ref_dist;
    int scale_c = den_c * cur_ref_dist;

    mv_t mvs_a, mvs_b, mvs_c;
    mvs_a.x = (int16_t)((mv_a.x * scale_a + (mv_a.x >> 31) + 256) >> 9);
    mvs_a.y = (int16_t)((mv_a.y * scale_a + (mv_a.y >> 31) + 256) >> 9);
    mvs_b.x = (int16_t)((mv_b.x * scale_b + (mv_b.x >> 31) + 256) >> 9);
    mvs_b.y = (int16_t)((mv_b.y * scale_b + (mv_b.y >> 31) + 256) >> 9);
    mvs_c.x = (int16_t)((mv_c.x * scale_c + (mv_c.x >> 31) + 256) >> 9);
    mvs_c.y = (int16_t)((mv_c.y * scale_c + (mv_c.y >> 31) + 256) >> 9);

    int dist_ab = abs(mvs_a.x - mvs_b.x) + abs(mvs_a.y - mvs_b.y);
    int dist_bc = abs(mvs_c.x - mvs_b.x) + abs(mvs_c.y - mvs_b.y);
    int dist_ac = abs(mvs_a.x - mvs_c.x) + abs(mvs_a.y - mvs_c.y);
    int med = media3_int(dist_ab, dist_bc, dist_ac);

    if (med == dist_ab) return mvs_c;
    if (med == dist_bc) return mvs_a;
    return mvs_b;
}


//======================================================================================================================
// macroblock_mvp_p16x16: 计算 P 帧宏块 MVP (导出给 analyse 阶段使用)
// 与 macroblock_encode_p 步骤 3 中 P_16x16 的 MVP 计算完全一致

//======================================================================================================================
mv_t macroblock_mvp_p16x16(mb_encode_ctx* ctx, int ref_idx)
{
    return compute_mvp_b16x16(ctx, 0, ref_idx);
}


//======================================================================================================================
// compute_mvp_p16x16: 计算 P16x16 宏块的运动矢量预测值 (MVP)
// 与解码器 get_mv_pred 逻辑完全一致

//======================================================================================================================
static mv_t compute_mvp_p16x16(mb_encode_ctx* ctx)
{
    return compute_mvp_b16x16(ctx, 0, 0);
}


//======================================================================================================================
// compute_mvp_p_partition: P 帧子分区 MV 预测
//   mb_type: 2=P_16x8, 3=P_8x16, 4=P_8x8
//   part: 分区索引 (0..num_partitions-1)
//   cur_ref_idx: 当前分区参考帧索引
//   cur_mvs: 已计算的前序分区 MV 数组 (cur_mvs[0..part-1] 有效)
//   cur_refs: 已计算的前序分区 ref_idx 数组
// 严格遵循 AVS 标准 9.4.6.2 步骤 a/b/c/d 和解码器 MC_macroblock_P{16x8,8x16,8x8}

//======================================================================================================================
static mv_t compute_mvp_p_partition(mb_encode_ctx* ctx, int mb_type, int part,
                                     int cur_ref_idx,
                                     const mv_t* cur_mvs, const int* cur_refs)
{
    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;
    int mb_x = ctx->mb_x;
    int mb_width = (ctx->curr->width + 15) / 16;

    // ---- 步骤 b): PFieldSkip 快捷方式 (仅 P_16x8/P_8x16, 标准 9.4.6.2 步骤 b) ----
    if (mb_type == 3)  // P_8x16
    {
        if (part == 0)
        {
            // 左块: 如果 A(left_mb[0][0]).ref_idx == E.ref_idx, MVP = mvA
            if (left_mb->avail && left_mb->ref_idxs[0][0] == cur_ref_idx)
                return left_mb->mvs[0][0];
        }
        else  // part == 1, 右块
        {
            // 右块: 如果 C.ref_idx == E.ref_idx, MVP = mvC
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                if (top_mb[1].ref_idxs[0][0] == cur_ref_idx)
                    return top_mb[1].mvs[0][0];
            }
            else
            {
                if (top_mb->avail && top_mb->ref_idxs[0][0] == cur_ref_idx)
                    return top_mb->mvs[0][0];
            }
        }
    }
    else if (mb_type == 2)  // P_16x8
    {
        if (part == 0)
        {
            // 上块: 如果 B(top_mb[0][0]).ref_idx == E.ref_idx, MVP = mvB
            if (top_mb->avail && top_mb->ref_idxs[0][0] == cur_ref_idx)
                return top_mb->mvs[0][0];
        }
        else  // part == 1, 下块
        {
            // 下块: 如果 A(left_mb[1][0]).ref_idx == E.ref_idx, MVP = mvA
            if (left_mb->avail && left_mb->ref_idxs[1][0] == cur_ref_idx)
                return left_mb->mvs[1][0];
        }
    }
    // P_8x8 (mb_type == 4): 无步骤 b)

    // ---- 构建邻居数组 ----
    int ref_idx_a, ref_idx_b, ref_idx_c;
    mv_t mv_a, mv_b, mv_c;
    mv_a.x = mv_a.y = mv_b.x = mv_b.y = mv_c.x = mv_c.y = 0;

    if (mb_type == 3)  // P_8x16
    {
        if (part == 0)
        {
            // 左块: A=left_mb[0][0], B=top_mb[0][0], C=top_mb[1][0] (当前 top MB 的右半分区)
            // 几何: P_8x16 左块宽 8 像素, 右上邻居是同一 top MB 的右半部分, 非右邻 MB
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][0] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][0] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][0] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][0] : mv_b;
            ref_idx_c = top_mb->avail ? top_mb->ref_idxs[1][0] : -1;
            mv_c = top_mb->avail ? top_mb->mvs[1][0] : mv_c;
        }
        else  // part == 1, 右块
        {
            // A=curMvs[0], B=top_mb[1][0], C=top_mb[1][0]或top_mb[0][0]
            ref_idx_a = cur_refs[0];
            mv_a = cur_mvs[0];
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[1][0] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[1][0] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][0];
                mv_c = top_mb[1].mvs[0][0];
            }
            else
            {
                ref_idx_c = top_mb->avail ? top_mb->ref_idxs[0][0] : -1;
                mv_c = top_mb->avail ? top_mb->mvs[0][0] : mv_c;
            }
        }
    }
    else if (mb_type == 2)  // P_16x8
    {
        if (part == 0)
        {
            // 上块: A=left_mb[0][0], B=top_mb[0][0], C=top_mb[1][0]或top_mb[-1][1][0]
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][0] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][0] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][0] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][0] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][0];
                mv_c = top_mb[1].mvs[0][0];
            }
            else if (mb_x > 0 && top_mb[-1].avail)
            {
                ref_idx_c = top_mb[-1].ref_idxs[1][0];
                mv_c = top_mb[-1].mvs[1][0];
            }
            else ref_idx_c = -1;
        }
        else  // part == 1, 下块
        {
            // A=left_mb[1][0], B=curMvs[0], C=left_mb[0][0]
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[1][0] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[1][0] : mv_a;
            ref_idx_b = cur_refs[0];
            mv_b = cur_mvs[0];
            ref_idx_c = left_mb->avail ? left_mb->ref_idxs[0][0] : -1;
            mv_c = left_mb->avail ? left_mb->mvs[0][0] : mv_c;
        }
    }
    else  // P_8x8 (mb_type == 4)
    {
        if (part == 0)
        {
            // 块0: A=left_mb[0][0], B=top_mb[0][0], C=top_mb[1][0]
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][0] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][0] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][0] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][0] : mv_b;
            ref_idx_c = top_mb->avail ? top_mb->ref_idxs[1][0] : -1;
            mv_c = top_mb->avail ? top_mb->mvs[1][0] : mv_c;
        }
        else if (part == 1)
        {
            // 块1: A=curMvs[0], B=top_mb[1][0], C=top_mb[1][0]或top_mb[0][0]
            ref_idx_a = cur_refs[0];
            mv_a = cur_mvs[0];
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[1][0] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[1][0] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][0];
                mv_c = top_mb[1].mvs[0][0];
            }
            else
            {
                ref_idx_c = top_mb->avail ? top_mb->ref_idxs[0][0] : -1;
                mv_c = top_mb->avail ? top_mb->mvs[0][0] : mv_c;
            }
        }
        else if (part == 2)
        {
            // 块2: A=left_mb[1][0], B=curMvs[0], C=curMvs[1]
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[1][0] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[1][0] : mv_a;
            ref_idx_b = cur_refs[0];
            mv_b = cur_mvs[0];
            ref_idx_c = cur_refs[1];
            mv_c = cur_mvs[1];
        }
        else  // part == 3
        {
            // 块3: A=curMvs[2], B=curMvs[1], C=curMvs[0]
            ref_idx_a = cur_refs[2];
            mv_a = cur_mvs[2];
            ref_idx_b = cur_refs[1];
            mv_b = cur_mvs[1];
            ref_idx_c = cur_refs[0];
            mv_c = cur_mvs[0];
        }
    }

    // ---- 步骤 a): 仅一个邻居 ref_idx != -1 → 直接用该邻居 MV ----
    // P_8x8 块2/3 使用 get_mv_pred2 (跳过步骤 a), 因邻居均为已计算分区
    int use_step_a = !(mb_type == 4 && part >= 2);

    if (use_step_a)
    {
        static const uint8_t S_MV_REF_IDX[8] = { 7, 7, 7, 2, 7, 1, 0, 0 };
        int msk = ((ref_idx_a >> 31) & 1) | ((ref_idx_b >> 31) & 2) | ((ref_idx_c >> 31) & 4);
        int idx = S_MV_REF_IDX[msk];
        if (idx <= 2)
        {
            if (idx == 0) return mv_a;
            if (idx == 1) return mv_b;
            return mv_c;
        }
    }

    // ---- 步骤 c): 按 BlockDistance 缩放 ----
    int cur_ref_dist;
    int den_a, den_b, den_c;
    if (ctx->frame_coding == 0)
    {
        cur_ref_dist = ctx->ref_dist_field[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist_field[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist_field[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist_field[ref_idx_c] : 512;
    }
    else
    {
        cur_ref_dist = ctx->ref_dist[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist[ref_idx_c] : 512;
    }

    int scale_a = den_a * cur_ref_dist;
    int scale_b = den_b * cur_ref_dist;
    int scale_c = den_c * cur_ref_dist;

    mv_t mvs_a, mvs_b, mvs_c;
    mvs_a.x = (int16_t)((mv_a.x * scale_a + (mv_a.x >> 31) + 256) >> 9);
    mvs_a.y = (int16_t)((mv_a.y * scale_a + (mv_a.y >> 31) + 256) >> 9);
    mvs_b.x = (int16_t)((mv_b.x * scale_b + (mv_b.x >> 31) + 256) >> 9);
    mvs_b.y = (int16_t)((mv_b.y * scale_b + (mv_b.y >> 31) + 256) >> 9);
    mvs_c.x = (int16_t)((mv_c.x * scale_c + (mv_c.x >> 31) + 256) >> 9);
    mvs_c.y = (int16_t)((mv_c.y * scale_c + (mv_c.y >> 31) + 256) >> 9);

    // ---- 步骤 d): 中值预测 ----
    int dist_ab = abs(mvs_a.x - mvs_b.x) + abs(mvs_a.y - mvs_b.y);
    int dist_bc = abs(mvs_c.x - mvs_b.x) + abs(mvs_c.y - mvs_b.y);
    int dist_ac = abs(mvs_a.x - mvs_c.x) + abs(mvs_a.y - mvs_c.y);
    int med = media3_int(dist_ab, dist_bc, dist_ac);

    if (med == dist_ab) return mvs_c;
    if (med == dist_bc) return mvs_a;
    return mvs_b;
}


//======================================================================================================================
// compute_mvp_b_partition: B 帧子分区 MV 预测
//   mb_type: 2=B_16x8, 3=B_8x16, 4=B_8x8
//   part: 分区/子块索引 (0..3)
//   dir: 0=前向, 1=后向
//   cur_ref_idx: 当前分区变换后的 ref_idx ((rawIdx << 1) | dir)
//   cur_mvs: 已计算的前序分区 MV (cur_mvs[0..part-1][dir])
//   cur_refs: 已计算的前序分区 ref_idx (cur_refs[0..part-1])
// 严格遵循 AVS 标准和解码器 dec_macroblock_B{16x8,8x16,8x8} 的 MVP 逻辑

//======================================================================================================================
static mv_t compute_mvp_b_partition(mb_encode_ctx* ctx, int mb_type, int part,
                                     int dir, int cur_ref_idx,
                                     const mv_t cur_mvs[4][2], const int cur_refs[4][2])
{
    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;
    int mb_x = ctx->mb_x;
    int mb_width = (ctx->curr->width + 15) / 16;

    // ---- 步骤 b): 快捷方式 (B_16x8/B_8x16, 与解码器一致) ----
    if (mb_type == 2)  // B_16x8
    {
        if (part == 0)
        {
            if (top_mb->avail && top_mb->ref_idxs[0][dir] == cur_ref_idx)
                return top_mb->mvs[0][dir];
        }
        else  // part == 1
        {
            if (left_mb->avail && left_mb->ref_idxs[1][dir] == cur_ref_idx)
                return left_mb->mvs[1][dir];
        }
    }
    else if (mb_type == 3)  // B_8x16
    {
        if (part == 0)
        {
            if (left_mb->avail && left_mb->ref_idxs[0][dir] == cur_ref_idx)
                return left_mb->mvs[0][dir];
        }
        else  // part == 1
        {
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                if (top_mb[1].ref_idxs[0][dir] == cur_ref_idx)
                    return top_mb[1].mvs[0][dir];
            }
            else
            {
                if (top_mb->avail && top_mb->ref_idxs[0][dir] == cur_ref_idx)
                    return top_mb->mvs[0][dir];
            }
        }
    }
    // B_8x8 (mb_type == 4): 无步骤 b)

    // ---- 构建邻居数组 ----
    int ref_idx_a, ref_idx_b, ref_idx_c;
    mv_t mv_a, mv_b, mv_c;
    mv_a.x = mv_a.y = mv_b.x = mv_b.y = mv_c.x = mv_c.y = 0;

    if (mb_type == 2)  // B_16x8
    {
        if (part == 0)
        {
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][dir] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][dir] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][dir] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][dir];
                mv_c = top_mb[1].mvs[0][dir];
            }
            else if (mb_x > 0 && top_mb[-1].avail)
            {
                ref_idx_c = top_mb[-1].ref_idxs[1][dir];
                mv_c = top_mb[-1].mvs[1][dir];
            }
            else ref_idx_c = -1;
        }
        else  // part == 1
        {
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[1][dir] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[1][dir] : mv_a;
            ref_idx_b = cur_refs[0][dir];
            mv_b = cur_mvs[0][dir];
            ref_idx_c = left_mb->avail ? left_mb->ref_idxs[0][dir] : -1;
            mv_c = left_mb->avail ? left_mb->mvs[0][dir] : mv_c;
        }
    }
    else if (mb_type == 3)  // B_8x16
    {
        if (part == 0)
        {
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][dir] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][dir] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][dir] : mv_b;
            ref_idx_c = top_mb->avail ? top_mb->ref_idxs[1][dir] : -1;
            mv_c = top_mb->avail ? top_mb->mvs[1][dir] : mv_c;
        }
        else  // part == 1
        {
            ref_idx_a = cur_refs[0][dir];
            mv_a = cur_mvs[0][dir];
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[1][dir] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[1][dir] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][dir];
                mv_c = top_mb[1].mvs[0][dir];
            }
            else
            {
                ref_idx_c = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
                mv_c = top_mb->avail ? top_mb->mvs[0][dir] : mv_c;
            }
        }
    }
    else  // B_8x8 (mb_type == 4)
    {
        if (part == 0)
        {
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[0][dir] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[0][dir] : mv_a;
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[0][dir] : mv_b;
            ref_idx_c = top_mb->avail ? top_mb->ref_idxs[1][dir] : -1;
            mv_c = top_mb->avail ? top_mb->mvs[1][dir] : mv_c;
        }
        else if (part == 1)
        {
            ref_idx_a = cur_refs[0][dir];
            mv_a = cur_mvs[0][dir];
            ref_idx_b = top_mb->avail ? top_mb->ref_idxs[1][dir] : -1;
            mv_b = top_mb->avail ? top_mb->mvs[1][dir] : mv_b;
            if (mb_x + 1 < mb_width && top_mb[1].avail)
            {
                ref_idx_c = top_mb[1].ref_idxs[0][dir];
                mv_c = top_mb[1].mvs[0][dir];
            }
            else
            {
                ref_idx_c = top_mb->avail ? top_mb->ref_idxs[0][dir] : -1;
                mv_c = top_mb->avail ? top_mb->mvs[0][dir] : mv_c;
            }
        }
        else if (part == 2)
        {
            ref_idx_a = left_mb->avail ? left_mb->ref_idxs[1][dir] : -1;
            mv_a = left_mb->avail ? left_mb->mvs[1][dir] : mv_a;
            ref_idx_b = cur_refs[0][dir];
            mv_b = cur_mvs[0][dir];
            ref_idx_c = cur_refs[1][dir];
            mv_c = cur_mvs[1][dir];
        }
        else  // part == 3
        {
            ref_idx_a = cur_refs[2][dir];
            mv_a = cur_mvs[2][dir];
            ref_idx_b = cur_refs[1][dir];
            mv_b = cur_mvs[1][dir];
            ref_idx_c = cur_refs[0][dir];
            mv_c = cur_mvs[0][dir];
        }
    }

    // ---- 步骤 a): 仅一个邻居 ref_idx != -1 → 直接用该邻居 MV ----
    // 注意: B_8x8 的所有 4 个子块都适用步骤 a (与解码器 get_mv_pred 一致,
    // 该函数对 part 0-3 均执行 S_MV_REF_IDX 快捷判断)
    if (1)
    {
        static const uint8_t S_MV_REF_IDX[8] = { 7, 7, 7, 2, 7, 1, 0, 0 };
        int msk = ((ref_idx_a >> 31) & 1) | ((ref_idx_b >> 31) & 2) | ((ref_idx_c >> 31) & 4);
        int idx = S_MV_REF_IDX[msk];
        if (idx <= 2)
        {
            if (idx == 0) return mv_a;
            if (idx == 1) return mv_b;
            return mv_c;
        }
    }

    // ---- 步骤 c): 按 BlockDistance 缩放 ----
    int cur_ref_dist;
    int den_a, den_b, den_c;
    if (ctx->frame_coding == 0)
    {
        cur_ref_dist = ctx->ref_dist_field[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist_field[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist_field[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist_field[ref_idx_c] : 512;
    }
    else
    {
        cur_ref_dist = ctx->ref_dist[cur_ref_idx];
        den_a = (ref_idx_a >= 0 && ref_idx_a < 4) ? ctx->den_dist[ref_idx_a] : 512;
        den_b = (ref_idx_b >= 0 && ref_idx_b < 4) ? ctx->den_dist[ref_idx_b] : 512;
        den_c = (ref_idx_c >= 0 && ref_idx_c < 4) ? ctx->den_dist[ref_idx_c] : 512;
    }

    int scale_a = den_a * cur_ref_dist;
    int scale_b = den_b * cur_ref_dist;
    int scale_c = den_c * cur_ref_dist;

    mv_t mvs_a, mvs_b, mvs_c;
    mvs_a.x = (int16_t)((mv_a.x * scale_a + (mv_a.x >> 31) + 256) >> 9);
    mvs_a.y = (int16_t)((mv_a.y * scale_a + (mv_a.y >> 31) + 256) >> 9);
    mvs_b.x = (int16_t)((mv_b.x * scale_b + (mv_b.x >> 31) + 256) >> 9);
    mvs_b.y = (int16_t)((mv_b.y * scale_b + (mv_b.y >> 31) + 256) >> 9);
    mvs_c.x = (int16_t)((mv_c.x * scale_c + (mv_c.x >> 31) + 256) >> 9);
    mvs_c.y = (int16_t)((mv_c.y * scale_c + (mv_c.y >> 31) + 256) >> 9);

    // ---- 步骤 d): 中值预测 ----
    int dist_ab = abs(mvs_a.x - mvs_b.x) + abs(mvs_a.y - mvs_b.y);
    int dist_bc = abs(mvs_c.x - mvs_b.x) + abs(mvs_c.y - mvs_b.y);
    int dist_ac = abs(mvs_a.x - mvs_c.x) + abs(mvs_a.y - mvs_c.y);
    int med = media3_int(dist_ab, dist_bc, dist_ac);

    if (med == dist_ab) return mvs_c;
    if (med == dist_bc) return mvs_a;
    return mvs_b;
}


//======================================================================================================================
// compute_skip_mv_p16x16: 计算 P_Skip 宏块的运动矢量
// 与解码器 dec_macroblock_PSkip 的 MV 计算逻辑完全一致:
//   若左/上邻居任一不可用, 或左/上邻居 (参考帧相同且 MV=(0,0)), 则 MV=(0,0)
//   否则使用 compute_mvp_p16x16 的中值预测
// 非 static: CBR 紧急 L2 (整帧 Skip 化) 在 encoder.c/wpp.c 帧循环中调用

//======================================================================================================================
mv_t compute_skip_mv_p16x16(mb_encode_ctx* ctx)
{
    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;
    const int8_t ref_idx = 0;   // P_Skip 固定使用参考帧 0

    // 解码器条件: 左/上邻居任一不可用, 或邻居 MV=(0,0) 且参考帧相同
    if ((left_mb->avail & top_mb->avail) == 0 ||
        (left_mb->ref_idxs[0][0] == ref_idx &&
         left_mb->mvs[0][0].x == 0 && left_mb->mvs[0][0].y == 0) ||
        (top_mb->ref_idxs[0][0] == ref_idx &&
         top_mb->mvs[0][0].x == 0 && top_mb->mvs[0][0].y == 0))
    {
        mv_t zero_mv;
        zero_mv.x = 0;
        zero_mv.y = 0;
        return zero_mv;
    }

    // 否则使用中值预测 MV
    return compute_mvp_p16x16(ctx);
}


//======================================================================================================================
// macroblock_encode_i: 编码 I 帧宏块 (I_8x8)
//
// 码流写入顺序 (与解码器 dec_macroblock_I8x8 对应):
//   1. 4 个 8x8 亮度块帧内预测模式
//   2. 色度帧内预测模式
//   3. CBP
//   4. qp_delta (若 CBP != 0 且非固定 QP)
//   5. 6 个块的残差系数 (亮度 0~3, Cb, Cr)

//======================================================================================================================
int macroblock_encode_i(mb_encode_ctx* ctx, mb_info* mb)
{
    bits_writer* bw = ctx->bw;
    aec_encoder* aenc = ctx->aenc;
    int aec = ctx->aec_enable && aenc != NULL;

    enc_frame* curr = ctx->curr;
    int stride_mult = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
    const int l_stride = curr->strides[0] * stride_mult;
    const int c_stride = curr->strides[1] * stride_mult;
    int l_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
    int c_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
    uint8_t* luma = curr->planes[0] + l_off + (ctx->mb_y * l_stride + ctx->mb_x) * 16;
    uint8_t* dst_cb = curr->planes[1] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;
    uint8_t* dst_cr = curr->planes[2] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;

    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;
    mb_context* cur_mb = ctx->cur_line + ctx->mb_x;

    //==================================================================
    // 步骤 1: 写入 4 个亮度帧内预测模式
    // 参照解码器: 每个块根据左侧和上侧块的预测模式推导最可能模式
    //==================================================================
    int8_t luma_modes[4];
    int8_t most_prob[4];

    // block 0: 左 = left_mb->ip_mode[0] (左MB右上块), 上 = top_mb->ip_mode[0] (上MB左下块)
    most_prob[0] = get_most_prob_mode(left_mb->ip_mode[0], top_mb->ip_mode[0]);
    luma_modes[0] = (int8_t)mb->intra_luma_mode[0];

    // block 1: 左 = luma_modes[0], 上 = top_mb->ip_mode[1] (上MB右下块)
    most_prob[1] = get_most_prob_mode(luma_modes[0], top_mb->ip_mode[1]);
    luma_modes[1] = (int8_t)mb->intra_luma_mode[1];

    // block 2: 左 = left_mb->ip_mode[1] (左MB右下块), 上 = luma_modes[0]
    most_prob[2] = get_most_prob_mode(left_mb->ip_mode[1], luma_modes[0]);
    luma_modes[2] = (int8_t)mb->intra_luma_mode[2];

    // block 3: 左 = luma_modes[2], 上 = luma_modes[1]
    most_prob[3] = get_most_prob_mode(luma_modes[2], luma_modes[1]);
    luma_modes[3] = (int8_t)mb->intra_luma_mode[3];

    for (int i = 0; i < 4; i++)
    {
        if (aec)
            write_intra_luma_mode_aec(aenc, luma_modes[i], most_prob[i]);
        else
            write_intra_luma_mode_vlc(bw, luma_modes[i], most_prob[i]);
    }

    //==================================================================
    // 步骤 2: 写入色度帧内预测模式
    //==================================================================
    int chroma_mode = mb->intra_chroma_mode;
    if (aec)
    {
        int chroma_ctxInc = left_mb->c_ip_flag + top_mb->c_ip_flag;
        write_intra_chroma_mode_aec(aenc, chroma_mode, chroma_ctxInc);
    }
    else
        write_intra_chroma_mode_vlc(bw, chroma_mode);

    //==================================================================
    // 步骤 2.5: 量化 + 重建全部 6 块 (CBP 判定后移)
    // 先量化得到实际非零结果再决定 cbp, 保证 cbp_bit=1 蕴含系数非零,
    // 消除 CBP=1 但 count==0 时的幻影系数开销 (analyse 判定与编码量化
    // 可能因 pred 差异/trellis 置零而不同步)
    // 注意: skip_cbp_write (VLC B 帧 I_8x8) 时 cbp 已编码在 mb_type 中,
    // 保持旧路径 (步骤 5 的完整编码), 此处跳过
    //==================================================================
    if (!ctx->skip_cbp_write)
    {
        // 量化 qp: 与 qp_delta 写入后的码流 qp 一致 (cbp!=0 时 new_qp = clamp(mb->qp));
        // cbp==0 时全部块量化为全零, qp 取值不影响码流与重建
        int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
        if (quant_qp < 0) quant_qp = 0;
        if (quant_qp > 63) quant_qp = 63;
        int cb_quant_qp = g_chroma_qp[quant_qp];

        int actual_cbp = 0;

        // 亮度 4 块 (串行: 后块预测参考前块重建像素)
        for (int blk = 0; blk < 4; blk++)
        {
            uint8_t* blk_dst = luma;
            if (blk & 1) blk_dst += 8;           // 右列
            if (blk & 2) blk_dst += 8 * l_stride; // 下行

            uint8_t left[8], top[8], top_right[8], left_down[8];
            uint8_t top_left;
            int avail;
            ctx->dsp->get_intra_refs_luma(left, top, &top_left, top_right, left_down, &avail,
                                curr->planes[0] + l_off, l_stride,
                                ctx->mb_x, ctx->mb_y, blk, ctx->mb_width,
                                ctx->mb_y > 0);
            if (blk < 2 && !top_mb->avail)
                avail &= ~(AVAIL_TOP | AVAIL_TOP_RIGHT | AVAIL_TOP_LEFT);
            if ((blk & 1) == 0 && !left_mb->avail)
                avail &= ~AVAIL_LEFT;

            uint8_t pred[64];
            ctx->dsp->intra_pred_luma(pred, 8, luma_modes[blk],
                            left, top, top_left, top_right, left_down, avail);

            if (quantize_recon_block(ctx, blk_dst, l_stride, pred, 8, blk_dst, l_stride,
                                     quant_qp, 1, 0, mb->luma_coeff[blk]))
                actual_cbp |= (1 << blk);
        }

        // 色度 Cb 块
        {
            uint8_t cb_pred_buf[64];
            uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
            uint8_t c_top_left = 128;
            int c_avail = 0;
            int mb_width_c = (ctx->curr->width + 15) / 16;
            if (ctx->mb_x > 0)
            {
                for (int i = 0; i < 8; i++)
                    c_left[i] = (dst_cb - 1 + i * c_stride)[0];
                c_avail |= AVAIL_LEFT;
            }
            else
                memset(c_left, 128, 8);
            if (top_mb->avail)
            {
                memcpy(c_top, dst_cb - c_stride, 8);
                c_avail |= AVAIL_TOP;
                if (ctx->mb_x + 1 < mb_width_c)
                {
                    memcpy(c_top_right, dst_cb - c_stride + 8, 8);
                    c_avail |= AVAIL_TOP_RIGHT;
                }
                else
                    memset(c_top_right, 128, 8);
            }
            else
            {
                memset(c_top, 128, 8);
                memset(c_top_right, 128, 8);
            }
            if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
                c_top_left = (dst_cb - 1 - c_stride)[0];
            for (int i = 0; i < 8; i++) c_left_down[i] = 0;

            ctx->dsp->intra_pred_chroma(cb_pred_buf, 8, chroma_mode,
                              c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

            if (quantize_recon_block(ctx, dst_cb, c_stride, cb_pred_buf, 8, dst_cb, c_stride,
                                     cb_quant_qp, 1, 1, mb->cb_coeff))
                actual_cbp |= (1 << 4);
        }

        // 色度 Cr 块
        {
            uint8_t cr_pred_buf[64];
            uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
            uint8_t c_top_left = 128;
            int c_avail = 0;
            int mb_width_c = (ctx->curr->width + 15) / 16;
            if (ctx->mb_x > 0)
            {
                for (int i = 0; i < 8; i++)
                    c_left[i] = (dst_cr - 1 + i * c_stride)[0];
                c_avail |= AVAIL_LEFT;
            }
            else
                memset(c_left, 128, 8);
            if (top_mb->avail)
            {
                memcpy(c_top, dst_cr - c_stride, 8);
                c_avail |= AVAIL_TOP;
                if (ctx->mb_x + 1 < mb_width_c)
                {
                    memcpy(c_top_right, dst_cr - c_stride + 8, 8);
                    c_avail |= AVAIL_TOP_RIGHT;
                }
                else
                    memset(c_top_right, 128, 8);
            }
            else
            {
                memset(c_top, 128, 8);
                memset(c_top_right, 128, 8);
            }
            if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
                c_top_left = (dst_cr - 1 - c_stride)[0];
            for (int i = 0; i < 8; i++) c_left_down[i] = 0;

            ctx->dsp->intra_pred_chroma(cr_pred_buf, 8, chroma_mode,
                              c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

            if (quantize_recon_block(ctx, dst_cr, c_stride, cr_pred_buf, 8, dst_cr, c_stride,
                                     cb_quant_qp, 1, 1, mb->cr_coeff))
                actual_cbp |= (1 << 5);
        }

        mb->cbp = (uint8_t)actual_cbp;
    }

    //==================================================================
    // 步骤 3: 写入 CBP
    //==================================================================
    int cbp = mb->cbp;
    if (ctx->skip_cbp_write)
    {
        // VLC B 帧 I_8x8: cbp 已编码在 mb_type 中, 跳过
        // (cbp 已被强制为 0, mb_type = 24 + 0)
    }
    else if (aec)
        write_cbp_aec(aenc, cbp, left_mb->cbp, top_mb->cbp);
    else
        write_cbp_vlc(bw, cbp, 1 /*is_intra*/);

    //==================================================================
    // 步骤 4: 写入 qp_delta (若 CBP != 0 且非固定 QP)
    //==================================================================
    if (cbp != 0 && !ctx->fixed_qp)
    {
        int qp_delta = mb->qp - ctx->cur_qp;
        // 限制 qp_delta 范围避免 qp 越界
        int new_qp = ctx->cur_qp + qp_delta;
        if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
        if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
        mb->qp = new_qp;

        if (aec)
            write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
        else
            write_qp_delta_vlc(bw, qp_delta);

        ctx->cur_qp = new_qp;
        ctx->prev_qp_delta = qp_delta;
    }
    else
    {
        mb->qp = ctx->cur_qp;
        // 与解码器一致: CBP==0 或 fixed_qp 时重置 prev_qp_delta
        ctx->prev_qp_delta = 0;
    }

    //==================================================================
    // 步骤 5: 编码 6 个残差块 (亮度 0~3, Cb, Cr)
    // AEC 上下文起始索引 (与解码器 avsplus.c 一致):
    //   亮度帧内: 所有块共用 58 (ctx_idx_base=58)
    //   色度:     Cb/Cr 共用 124 (ctx_idx_base=124)
    //==================================================================
    int luma_qp = ctx->cur_qp;
    // 色度 QP: g_chroma_qp 表已映射 luma_qp -> chroma_qp (含 chroma_quant_delta=0 假设)
    int cb_qp = g_chroma_qp[ctx->cur_qp];

    if (ctx->skip_cbp_write)
    {
    // VLC B 帧 I_8x8: cbp 来自 compute_intra_cbp_for_b_vlc 预计算 (已编码在
    // mb_type 中), 必须按预计算 cbp 走完整路径 (量化+语法+重建一体)
    // 亮度块预测参考样本获取与残差编码
    const int aec_ctx_luma[4] = { 58, 58, 58, 58 };
    uint8_t left[8], top[8], top_right[8], left_down[8];
    uint8_t top_left;
    int avail;

    for (int blk = 0; blk < 4; blk++)
    {
        uint8_t* blk_dst = luma;
        if (blk & 1) blk_dst += 8;           // 右列
        if (blk & 2) blk_dst += 8 * l_stride; // 下行

        // 获取帧内预测参考样本 (从已重建像素)
        ctx->dsp->get_intra_refs_luma(left, top, &top_left, top_right, left_down, &avail,
                            curr->planes[0] + l_off, l_stride,
                            ctx->mb_x, ctx->mb_y, blk, ctx->mb_width,
                            ctx->mb_y > 0);

        // 与解码器一致: 每 slice (行) 开始时 top_line 被 reset, avail=0
        // 解码器 block 0/1 (上行块): flags[0]=top_mb.avail
        // 解码器 block 2/3 (下行块): flags[0]=1 (top来自同MB上行块, 已重建)
        // 解码器 block 0/2 (左列块): flags[2]=left_mb.avail
        // 解码器 block 1/3 (右列块): flags[2]=1 (left来自同MB左列块, 已重建)
        // 编码器需匹配: 仅上行块检查 top_mb.avail
        if (blk < 2 && !top_mb->avail)
            avail &= ~(AVAIL_TOP | AVAIL_TOP_RIGHT | AVAIL_TOP_LEFT);
        // 左列块 (blk 0, 2): 检查 left_mb.avail
        // 右列块 (blk 1, 3): 总是有 left (同MB左列块已重建)
        if ((blk & 1) == 0 && !left_mb->avail)
            avail &= ~AVAIL_LEFT;

        // 生成预测像素
        uint8_t pred[64];
        ctx->dsp->intra_pred_luma(pred, 8, luma_modes[blk],
                        left, top, top_left, top_right, left_down, avail);

        // 残差编码与重建
        int cbp_block = (cbp >> blk) & 1;
        encode_residual_block(ctx,
                              blk_dst, l_stride,       // src
                              pred, 8,                  // pred
                              blk_dst, l_stride,        // dst (原地重建)
                              luma_qp, cbp_block,
                              1 /*is_intra*/, 0 /*is_chroma*/,
                              mb->luma_coeff[blk],
                              aec ? aec_ctx_luma[blk] : 0);
    }

    // 色度 Cb 块
    {
        int cbp_block = (cbp >> 4) & 1;
        uint8_t cb_pred[64];
        uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
        uint8_t c_top_left = 128;
        int c_avail = 0;
        int mb_width = (ctx->curr->width + 15) / 16;
        // 左边界 (色度块8x8, 左邻居在 dst_cb - 1)
        if (ctx->mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                c_left[i] = (dst_cb - 1 + i * c_stride)[0];
            c_avail |= AVAIL_LEFT;
        }
        else
        {
            memset(c_left, 128, 8);
        }
        // 上边界 (色度块8x8, 上邻居在 dst_cb - c_stride)
        if (top_mb->avail)
        {
            memcpy(c_top, dst_cb - c_stride, 8);
            c_avail |= AVAIL_TOP;
            // 右上: 当上边界可用且非最右宏块时, 从右上宏块获取
            if (ctx->mb_x + 1 < mb_width)
            {
                memcpy(c_top_right, dst_cb - c_stride + 8, 8);
                c_avail |= AVAIL_TOP_RIGHT;
            }
            else
            {
                memset(c_top_right, 128, 8);
            }
        }
        else
        {
            memset(c_top, 128, 8);
            memset(c_top_right, 128, 8);
        }
        if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            c_top_left = (dst_cb - 1 - c_stride)[0];
        // left_down 对色度不可用 (下方宏块尚未编码)
        for (int i = 0; i < 8; i++) c_left_down[i] = 0;

        ctx->dsp->intra_pred_chroma(cb_pred, 8, chroma_mode,
                          c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

        encode_residual_block(ctx,
                              dst_cb, c_stride,
                              cb_pred, 8,
                              dst_cb, c_stride,
                              cb_qp, cbp_block,
                              1, 1,
                              mb->cb_coeff,
                              aec ? 124 : 0);
    }

    // 色度 Cr 块
    {
        int cbp_block = (cbp >> 5) & 1;
        uint8_t cr_pred[64];
        uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
        uint8_t c_top_left = 128;
        int c_avail = 0;
        int mb_width = (ctx->curr->width + 15) / 16;
        if (ctx->mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                c_left[i] = (dst_cr - 1 + i * c_stride)[0];
            c_avail |= AVAIL_LEFT;
        }
        else
        {
            memset(c_left, 128, 8);
        }
        if (top_mb->avail)
        {
            memcpy(c_top, dst_cr - c_stride, 8);
            c_avail |= AVAIL_TOP;
            if (ctx->mb_x + 1 < mb_width)
            {
                memcpy(c_top_right, dst_cr - c_stride + 8, 8);
                c_avail |= AVAIL_TOP_RIGHT;
            }
            else
            {
                memset(c_top_right, 128, 8);
            }
        }
        else
        {
            memset(c_top, 128, 8);
            memset(c_top_right, 128, 8);
        }
        if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            c_top_left = (dst_cr - 1 - c_stride)[0];
        for (int i = 0; i < 8; i++) c_left_down[i] = 0;

        ctx->dsp->intra_pred_chroma(cr_pred, 8, chroma_mode,
                          c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

        encode_residual_block(ctx,
                              dst_cr, c_stride,
                              cr_pred, 8,
                              dst_cr, c_stride,
                              cb_qp, cbp_block,
                              1, 1,
                              mb->cr_coeff,
                              aec ? 124 : 0);
    }
    }
    else
    {
        // 量化/重建已在步骤 2.5 完成, 此处仅写系数语法
        // (cbp_bit=1 蕴含量化后非零, write_coeff_aec 的 count==0 幻影兜底不可达)
        for (int blk = 0; blk < 4; blk++)
        {
            if ((cbp >> blk) & 1)
                write_coeff_block(ctx, mb->luma_coeff[blk], 1, 0, aec ? 58 : 0);
        }
        if ((cbp >> 4) & 1)
            write_coeff_block(ctx, mb->cb_coeff, 1, 1, aec ? 124 : 0);
        if ((cbp >> 5) & 1)
            write_coeff_block(ctx, mb->cr_coeff, 1, 1, aec ? 124 : 0);
    }

    //==================================================================
    // 步骤 6: 更新相邻宏块上下文
    //==================================================================
    cur_mb->avail = 1;
    cur_mb->c_ip_flag = (uint8_t)(chroma_mode != 0);
    cur_mb->skip_flag = 0;
    cur_mb->cbp = (uint8_t)cbp;
    cur_mb->not_bd8x8[0] = 0;
    cur_mb->not_bd8x8[1] = 0;
    cur_mb->cur_qp = (int8_t)ctx->cur_qp;
    cur_mb->left_qp = left_mb->cur_qp;
    cur_mb->top_qp = top_mb->cur_qp;
    cur_mb->ip_mode[0] = (int8_t)luma_modes[2]; // 左下 (供下行 block0/block2 的上邻居)
    cur_mb->ip_mode[1] = (int8_t)luma_modes[3]; // 右下 (供下行 block1/block3 的上邻居)
    cur_mb->ref_idxs[0][0] = -1;
    cur_mb->ref_idxs[0][1] = -1;
    cur_mb->ref_idxs[1][0] = -1;
    cur_mb->ref_idxs[1][1] = -1;
    cur_mb->mvs[0][0].x = 0;
    cur_mb->mvs[0][0].y = 0;
    cur_mb->mvs[1][0].x = 0;
    cur_mb->mvs[1][0].y = 0;
    // I_8x8 帧内块: 第二行 MV 也必须清零 (与解码器 slice_decoding.c 一致)
    // 否则后续 B 帧 MVP 计算会使用陈旧的邻居 MV, 导致编解码不一致
    cur_mb->mvs[0][1].x = 0;
    cur_mb->mvs[0][1].y = 0;
    cur_mb->mvs[1][1].x = 0;
    cur_mb->mvs[1][1].y = 0;

    // 左边界更新
    left_mb->avail = 1;
    left_mb->c_ip_flag = (uint8_t)(chroma_mode != 0);
    left_mb->skip_flag = 0;
    left_mb->cbp = (uint8_t)cbp;
    left_mb->not_bd8x8[0] = 0;
    left_mb->not_bd8x8[1] = 0;
    left_mb->cur_qp = (int8_t)ctx->cur_qp;
    left_mb->ip_mode[0] = (int8_t)luma_modes[1]; // 右上 (供右MB block0 的左邻居)
    left_mb->ip_mode[1] = (int8_t)luma_modes[3]; // 右下 (供右MB block2 的左邻居)
    left_mb->ref_idxs[0][0] = -1;
    left_mb->ref_idxs[0][1] = -1;
    left_mb->ref_idxs[1][0] = -1;
    left_mb->ref_idxs[1][1] = -1;
    // 与解码器 slice_decoding.c I_8x8 后 left_mb 全清零一致:
    // left_mb->mvs[0][0]/[0][1]/[1][0]/[1][1] 全部清零
    left_mb->mvs[0][0].x = 0;  left_mb->mvs[0][0].y = 0;
    left_mb->mvs[0][1].x = 0;  left_mb->mvs[0][1].y = 0;
    left_mb->mvs[1][0].x = 0;  left_mb->mvs[1][0].y = 0;
    left_mb->mvs[1][1].x = 0;  left_mb->mvs[1][1].y = 0;

    // 与解码器 decode_slice_P_AEC/B_AEC 中 I_8x8 后重置 mvd_a 一致:
    // *(uint64_as*)(ctx->mvd_a[0]) = 0 (8字节, 同时清零 [0] 和 [1])
    ctx->mvd_abs[0][0] = 0;
    ctx->mvd_abs[0][1] = 0;
    ctx->mvd_abs[1][0] = 0;
    ctx->mvd_abs[1][1] = 0;

    return 0;
}


//======================================================================================================================
// macroblock_encode_p: 编码 P 帧宏块
//
// 码流写入顺序 (与解码器 dec_macroblock_P16x16 对应):
//   1. (skip_mode: mb_type = type + 1, 否则 mb_type = type)
//   2. 参考帧索引 (若 pic_ref_flag=0)
//   3. 运动矢量差值 (mvd_x, mvd_y)
//   4. weighting_prediction (若启用)
//   5. CBP
//   6. qp_delta (若 CBP != 0 且非固定 QP)
//   7. 残差系数

//======================================================================================================================
int macroblock_encode_p(mb_encode_ctx* ctx, mb_info* mb, int is_skip)
{
    bits_writer* bw = ctx->bw;
    aec_encoder* aenc = ctx->aenc;
    int aec = ctx->aec_enable && aenc != NULL;

    ctx->skip_cbp_write = 0;  // 默认不跳过 cbp 写入 (仅 B 帧 I_8x8 VLC 路径会置 1)

    // Skip 宏块处理
    if (is_skip)
    {
        // 当 skip_mode_flag == 0 时, 每个宏块都需写入 mb_type
        // 当 skip_mode_flag == 1 时, skip 宏块由 skip_run 表示, 不写 mb_type
        if (!ctx->skip_mode_flag)
        {
            if (aec)
                aenc_write_mb_type(aenc, 1, AVS_PIC_TYPE_P, 0);  // AEC非skip: P_Skip=1
            else
                bits_writer_write_ue(bw, 0);   // VLC非skip: P_Skip=0
        }

        // Skip 宏块使用预测 MV (与解码器 dec_macroblock_PSkip 一致)
        // 解码器在左/上邻居不可用或邻居 MV=(0,0) 时返回 (0,0),
        // 否则使用中值预测 MV
        mb->mvs[0][0] = compute_skip_mv_p16x16(ctx);

        // 执行运动补偿 (使用预测 MV) 并重建
        macroblock_reconstruct(ctx, mb);

        // 更新上下文
        mb_context* cur_mb = ctx->cur_line + ctx->mb_x;
        mb_context* left_mb = ctx->left_mb;
        mb_context* top_mb = ctx->top_line + ctx->mb_x;
        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 1;
        cur_mb->cbp = 0;
        cur_mb->not_bd8x8[0] = 0;
        cur_mb->not_bd8x8[1] = 0;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;
        cur_mb->ref_idxs[0][0] = mb->ref_idx[0][0];
        cur_mb->mvs[0][0] = mb->mvs[0][0];
        // 后向 = 前向 (与解码器一致)
        cur_mb->ref_idxs[1][0] = mb->ref_idx[0][0];
        cur_mb->mvs[1][0] = mb->mvs[0][0];

        left_mb->avail = 1;
        left_mb->c_ip_flag = 0;
        left_mb->skip_flag = 1;
        left_mb->cbp = 0;
        left_mb->not_bd8x8[0] = 0;
        left_mb->not_bd8x8[1] = 0;
        left_mb->cur_qp = (int8_t)ctx->cur_qp;
        left_mb->ip_mode[0] = -1;
        left_mb->ip_mode[1] = -1;
        left_mb->ref_idxs[0][0] = mb->ref_idx[0][0];
        left_mb->mvs[0][0] = mb->mvs[0][0];
        // 后向 = 前向 (与解码器一致)
        left_mb->ref_idxs[1][0] = mb->ref_idx[0][0];
        left_mb->mvs[1][0] = mb->mvs[0][0];

        // 与解码器 dec_macroblock_PSkip 一致, 重置 AEC 上下文状态
        // 解码器: *(uint64_as*)(ctx->mvd_a[0]) = 0 (8字节, 同时清零 mvd_a[0] 和 mvd_a[1])
        ctx->prev_qp_delta = 0;
        ctx->mvd_abs[0][0] = 0;
        ctx->mvd_abs[0][1] = 0;
        ctx->mvd_abs[1][0] = 0;
        ctx->mvd_abs[1][1] = 0;
        return 0;
    }

    //==================================================================
    // 步骤 1: 写入 mb_type
    // 编码器内部 mb_type: P_Skip=0, P_16x16=1, P_16x8=2, P_8x16=3, P_8x8=4, I_8x8=5
    // 解码器 AEC 期望 (非skip): I_8x8=0, P_Skip=1, P_16x16=2, P_16x8=3, P_8x16=4, P_8x8=5
    // 解码器 AEC 期望 (skip):   I_8x8=0, P_16x16=1, P_16x8=2, P_8x16=3, P_8x8=4
    // 解码器 VLC 期望 (非skip): P_Skip=0, P_16x16=1, ..., I_8x8>=5
    //==================================================================
    int mb_type = mb->mb_type;
    int write_type;
    if (aec)
    {
        if (mb_type == 5)             // I_8x8
            write_type = 0;
        else if (ctx->skip_mode_flag)
            write_type = mb_type;     // AEC skip: P_16x16=1..P_8x8=4
        else
            write_type = mb_type + 1; // AEC 非skip: P_Skip=1..P_8x8=5
        aenc_write_mb_type(aenc, write_type, AVS_PIC_TYPE_P, 0);
    }
    else
    {
        if (mb_type >= 5)  // VLC I_8x8 in P frame
        {
            // VLC: mb_type = 5 + cbpIdx (cbp 编码在 mb_type 中, 不单独写 cbp)
            // 解码器: cbp_idx = mb_type_idx - 5 (不读 cbp)
            // 先预计算 cbp (执行帧内预测 + DCT + Quant), 再写 mb_type
            int cbp = compute_intra_cbp_for_b_vlc(ctx, mb);
            int cbp_idx = g_cbp_intra_code[cbp & 63];
            write_type = 5 + cbp_idx;
            bits_writer_write_ue(bw, (uint32_t)write_type);
            ctx->skip_cbp_write = 1;  // VLC 跳过 cbp 写入 (cbp 已在 mb_type 中)
            mb->cbp = cbp;  // 使用预计算的实际 cbp
            return macroblock_encode_i_internal(ctx, mb);
        }
        write_type = ctx->skip_mode_flag ? (mb_type + 1) : mb_type;
        bits_writer_write_ue(bw, (uint32_t)write_type);
    }

    //==================================================================
    // 步骤 2: 写入参考帧索引 (仅当 mb_type != I_8x8)
    // I_8x8 宏块在 P 帧中通过 mb_type >= 5 标识 (AEC 路径)
    //==================================================================
    if (mb_type >= 5)
    {
        // AEC I_8x8 宏块 (在 P 帧中): cbp 由 macroblock_encode_i 单独写
        // 与 VLC 路径一致, 预计算实际 cbp (analyse 阶段 cbp 可能不准确)
        if (aec)
        {
            int cbp = compute_intra_cbp_for_b_vlc(ctx, mb);
            mb->cbp = cbp;
        }
        return macroblock_encode_i_internal(ctx, mb);
    }

    // 参考帧索引 (P16x16: 1 个, P16x8/P8x16: 2 个, P8x8: 4 个)
    int num_partitions = 1;
    if (mb_type == 2 || mb_type == 3) num_partitions = 2;
    else if (mb_type == 4) num_partitions = 4;

    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;

    if (ctx->pic_ref_flag == 0)
    {
        if (aec)
        {
            // AEC 模式: 与解码器 dec_macroblock_P*_AEC 的 ref_idx 解析一致
            int ref_val[4];
            for (int p = 0; p < num_partitions; p++)
                ref_val[p] = mb->ref_idx[0][p];
            if (num_partitions == 1)
            {
                int ctxInc = enc_inc_refidx(left_mb, 0) + 2 * enc_inc_refidx(top_mb, 0);
                aenc_write_ref_idx_p(aenc, ref_val[0], ctxInc);
            }
            else if (mb_type == 2)
            {
                int ctxInc0 = enc_inc_refidx(left_mb, 0) + 2 * enc_inc_refidx(top_mb, 0);
                aenc_write_ref_idx_p(aenc, ref_val[0], ctxInc0);
                int ctxInc1 = enc_inc_refidx(left_mb, 1) + 2 * (ref_val[0] > 0);
                aenc_write_ref_idx_p(aenc, ref_val[1], ctxInc1);
            }
            else if (mb_type == 3)
            {
                int ctxInc0 = enc_inc_refidx(left_mb, 0) + 2 * enc_inc_refidx(top_mb, 0);
                aenc_write_ref_idx_p(aenc, ref_val[0], ctxInc0);
                int ctxInc1 = (ref_val[0] > 0) + 2 * enc_inc_refidx(top_mb, 1);
                aenc_write_ref_idx_p(aenc, ref_val[1], ctxInc1);
            }
            else
            {
                int ctxInc0 = enc_inc_refidx(left_mb, 0) + 2 * enc_inc_refidx(top_mb, 0);
                aenc_write_ref_idx_p(aenc, ref_val[0], ctxInc0);
                int ctxInc1 = (ref_val[0] > 0) + 2 * enc_inc_refidx(top_mb, 1);
                aenc_write_ref_idx_p(aenc, ref_val[1], ctxInc1);
                int ctxInc2 = enc_inc_refidx(left_mb, 1) + 2 * (ref_val[0] > 0);
                aenc_write_ref_idx_p(aenc, ref_val[2], ctxInc2);
                int ctxInc3 = (ref_val[2] > 0) + 2 * (ref_val[1] > 0);
                aenc_write_ref_idx_p(aenc, ref_val[3], ctxInc3);
            }
        }
        else if (ctx->frame_coding)
        {
            // VLC 帧编码: 每个分区 1 位
            for (int p = 0; p < num_partitions; p++)
                bits_writer_write1(bw, (uint8_t)mb->ref_idx[0][p]);
        }
        else
        {
            // 场编码: 每个分区 2 位
            if (num_partitions == 1)
            {
                write_ref_idx_vlc(bw, mb->ref_idx[0][0], ctx->pic_ref_flag, ctx->frame_coding);
            }
            else if (num_partitions == 2)
            {
                uint32_t tmp = ((uint32_t)mb->ref_idx[0][0] << 2) | (uint32_t)mb->ref_idx[0][1];
                bits_writer_write_bits(bw, tmp, 4);
            }
            else
            {
                for (int p = 0; p < 4; p++)
                    write_ref_idx_vlc(bw, mb->ref_idx[0][p], ctx->pic_ref_flag, ctx->frame_coding);
            }
        }
    }

    //==================================================================
    // 步骤 3: 写入运动矢量差值 (每个分区一个 MVD)
    // mvd = mv - mvp (mvp 由相邻块预测, 与解码器 get_mv_pred 一致)
    //==================================================================
    {
        mv_t cur_mvs[4];
        int cur_refs[4];
        for (int p = 0; p < num_partitions; p++)
        {
            int cur_ref_idx = mb->ref_idx[0][p];
            ctx->cur_ref_idx = cur_ref_idx;
            mv_t mvp;
            if (mb_type == 1)  // P_16x16
                mvp = compute_mvp_b16x16(ctx, 0, cur_ref_idx);
            else  // P_16x8(2) / P_8x16(3) / P_8x8(4)
                mvp = compute_mvp_p_partition(ctx, mb_type, p, cur_ref_idx, cur_mvs, cur_refs);
            int mvd_x = mb->mvs[0][p].x - mvp.x;
            int mvd_y = mb->mvs[0][p].y - mvp.y;
            cur_mvs[p] = mb->mvs[0][p];
            cur_refs[p] = cur_ref_idx;

            if (aec)
            {
                // AEC MVD 上下文选择 (与解码器 mvd_a 模式一致):
                //   P_16x16: [0], 后置复制 [0]→[1]
                //   P_16x8:  [0], [1] (无复制)
                //   P_8x16:  [0], [0] (复用), 后置复制 [0]→[1]
                //   P_8x8:   [0], [0], [1], [1] (无复制)
                int16_t* mvd_ctx;                if (mb_type == 1)       // P_16x16
                    mvd_ctx = ctx->mvd_abs[0];
                else if (mb_type == 2)  // P_16x8
                    mvd_ctx = ctx->mvd_abs[p];
                else if (mb_type == 3)  // P_8x16
                    mvd_ctx = ctx->mvd_abs[0];
                else                    // P_8x8
                    mvd_ctx = ctx->mvd_abs[p >> 1];

                write_mvd_aec(aenc, mvd_x, mvd_y, mvd_ctx);

                // 更新 mvd_abs 为当前 MVD 的绝对值 (与解码器 avs_aec_parser_dec_mvd 一致)
                int abs_mvd_x = mvd_x < 0 ? -mvd_x : mvd_x;
                int abs_mvd_y = mvd_y < 0 ? -mvd_y : mvd_y;
                mvd_ctx[0] = (int16_t)abs_mvd_x;
                mvd_ctx[1] = (int16_t)abs_mvd_y;

                // 后置复制 (与解码器一致):
                //   P_16x16: 分区0后复制 [0]→[1]
                //   P_8x16: 分区1后复制 [0]→[1]
                if ((mb_type == 1 && p == 0) ||
                    (mb_type == 3 && p == 1))
                {
                    ctx->mvd_abs[1][0] = ctx->mvd_abs[0][0];
                    ctx->mvd_abs[1][1] = ctx->mvd_abs[0][1];
                }
            }
            else
                write_mvd_vlc(bw, mvd_x, mvd_y);
        }
    }

    //==================================================================
    // 步骤 3.5: 生成运动补偿预测 + 计算色度 CBP
    // 需在写 CBP 之前完成色度 CBP 计算
    //==================================================================
    enc_frame* ref_frame = ctx->ref[0];
    if (!ref_frame)
        return -1;

    enc_frame* curr = ctx->curr;
    int stride_mult = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
    const int l_stride = curr->strides[0] * stride_mult;
    const int c_stride = curr->strides[1] * stride_mult;
    int l_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
    int c_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
    uint8_t* luma = curr->planes[0] + l_off + (ctx->mb_y * l_stride + ctx->mb_x) * 16;
    uint8_t* dst_cb = curr->planes[1] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;
    uint8_t* dst_cr = curr->planes[2] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;

    int pic_w, pic_h, cw, ch;

    if (ctx->frame_coding == 0)
    {
        // 场编码: 第一阶段固定 ref_idx=0
        pic_w = ref_frame->width;
        pic_h = ref_frame->height / 2;
    }
    else
    {
        pic_w = ref_frame->width;
        pic_h = ref_frame->height;
    }
    cw = (pic_w + 1) / 2;
    ch = (pic_h + 1) / 2;

    // 亮度运动补偿 - 支持子分区 (16x16/16x8/8x16/8x8)
    // 多参考: 每个分区按自身 ref_idx 选择 padded 参考平面
    //   (帧编码: ref_idx=0 → ref_pad, ref_idx=1 → ref_pad_bwd, 与解码器 ref_pics[ref_idx] 一致)
    uint8_t pred_luma[256] __attribute__((aligned(16)));
    memset(pred_luma, 128, 256);
    for (int p = 0; p < num_partitions; p++)
    {
        int pw = 16, ph = 16;
        int pox = 0, poy = 0;
        if (mb_type == 2) { ph = 8;  poy = (p == 1) ? 8 : 0; }
        if (mb_type == 3) { pw = 8;  pox = (p == 1) ? 8 : 0; }
        if (mb_type == 4) { pw = 8; ph = 8; pox = (p & 1) * 8; poy = (p >> 1) * 8; }

        int pri = mb->ref_idx[0][p];
        const uint8_t* part_luma_pad;
        int part_l_stride;
        if (ctx->frame_coding == 0)
        {
            part_luma_pad = ctx->ref_pad_field[0][0];
            part_l_stride = ctx->ref_pad_field_stride[0][0];
        }
        else if (pri == 1)
        {
            part_luma_pad = ctx->ref_pad_bwd[0];
            part_l_stride = ctx->ref_pad_bwd_stride[0];
        }
        else
        {
            part_luma_pad = ctx->ref_pad[0];
            part_l_stride = ctx->ref_pad_stride[0];
        }

        mv_t mv = mb->mvs[0][p];
        int mvx = mv.x;
        int mvy = mv.y;
        int int_x = (ctx->mb_x * 16) + pox + (mvx >> 2);
        int int_y = (ctx->mb_y * 16) + poy + (mvy >> 2);

        ctx->dsp->mc_luma_safe(pred_luma + poy * 16 + pox, 16, part_luma_pad, part_l_stride,
                     int_x, int_y, mvx, mvy, pic_w, pic_h, pw, ph);
    }

    // 色度运动补偿 (按 mb_type 分区, 与解码器 chroma_inter_pred_{8x8,8x4,4x8,4x4} 一致)
    uint8_t pred_cb[64], pred_cr[64];
    {
        // 色度分区块布局:
        //   P_16x16: 1 个 8x8 (mv0)
        //   P_16x8:  2 个 8x4 (上=mv0, 下=mv1)
        //   P_8x16:  2 个 4x8 (左=mv0, 右=mv1)
        //   P_8x8:   4 个 4x4 (块0=mv0, 块1=mv1, 块2=mv2, 块3=mv3)
        int chroma_parts = 1;
        if (mb_type == 2 || mb_type == 3) chroma_parts = 2;
        else if (mb_type == 4) chroma_parts = 4;

        for (int cp = 0; cp < chroma_parts; cp++)
        {
            mv_t mv = mb->mvs[0][cp];
            int cmvx = mv.x;
            int cmvy = mv.y;
            int cw_blk, ch_blk, cox, coy;
            if (mb_type == 2)  // P_16x8: 8x4
            {
                cw_blk = 8; ch_blk = 4;
                cox = 0; coy = cp * 4;
            }
            else if (mb_type == 3)  // P_8x16: 4x8
            {
                cw_blk = 4; ch_blk = 8;
                cox = cp * 4; coy = 0;
            }
            else if (mb_type == 4)  // P_8x8: 4x4
            {
                cw_blk = 4; ch_blk = 4;
                cox = (cp & 1) * 4; coy = (cp >> 1) * 4;
            }
            else  // P_16x16: 8x8
            {
                cw_blk = 8; ch_blk = 8;
                cox = 0; coy = 0;
            }
            // 多参考: 色度分区与亮度分区共用 ref_idx (色度分区数 = 亮度分区数)
            int cri = mb->ref_idx[0][cp];
            const uint8_t* part_cb_pad;
            const uint8_t* part_cr_pad;
            int part_c_stride;
            if (ctx->frame_coding == 0)
            {
                part_cb_pad = ctx->ref_pad_field[0][1];
                part_cr_pad = ctx->ref_pad_field[0][2];
                part_c_stride = ctx->ref_pad_field_stride[0][1];
            }
            else if (cri == 1)
            {
                part_cb_pad = ctx->ref_pad_bwd[1];
                part_cr_pad = ctx->ref_pad_bwd[2];
                part_c_stride = ctx->ref_pad_bwd_stride[1];
            }
            else
            {
                part_cb_pad = ctx->ref_pad[1];
                part_cr_pad = ctx->ref_pad[2];
                part_c_stride = ctx->ref_pad_stride[1];
            }
            int c_int_x = (ctx->mb_x * 8) + cox + (cmvx >> 3);
            int c_int_y = (ctx->mb_y * 8) + coy + (cmvy >> 3);
            ctx->dsp->mc_chroma_safe(pred_cb + coy * 8 + cox, 8, part_cb_pad, part_c_stride,
                           c_int_x, c_int_y, cmvx, cmvy, cw, ch, cw_blk, ch_blk);
            ctx->dsp->mc_chroma_safe(pred_cr + coy * 8 + cox, 8, part_cr_pad, part_c_stride,
                           c_int_x, c_int_y, cmvx, cmvy, cw, ch, cw_blk, ch_blk);
        }
    }

    // 设置 per-MB 加权预测标志 + 应用加权预测 (MC 预测之后, 残差计算之前)
    if (ctx->slice_wp_flag && ctx->mb_wp_flag)
    {
        // per-MB 决策 (简化: 当前总是启用)
        mb->wp_flag = 1;
    }
    else
    {
        mb->wp_flag = ctx->slice_wp_flag;
    }
    if (mb->wp_flag && ctx->slice_wp_flag)
    {
        int ref_idx = mb->ref_idx[0][0];
        int scale  = ctx->wp_luma_scale[ref_idx];
        int delta  = ctx->wp_luma_delta[ref_idx];
        int cscale = ctx->wp_chroma_scale[ref_idx];
        int cdelta = ctx->wp_chroma_delta[ref_idx];
        // 加权亮度 (16x16)
        ctx->dsp->weight_pred_16xN(pred_luma, 16, scale, delta, 16);
        // 加权色度 (8x8)
        ctx->dsp->weight_pred_8xN(pred_cb, 8, cscale, cdelta, 8);
        ctx->dsp->weight_pred_8xN(pred_cr, 8, cscale, cdelta, 8);
    }

    //==================================================================
    // CBR 紧急 L1: P 帧残差全部跳过 (RC 码率硬约束的最后手段之一)
    // mode/MV 语法照常 (时域仍有运动更新), CBP 强制 0, 重建 = pred 拷贝
    // (与 CBP=0 的解码器行为一致); 同时打破量化失真→参考变差→残差放大
    // 的恶性循环
    //==================================================================
    if (ctx->emergency_skip)
    {
        for (int j = 0; j < 16; j++)
            memcpy(luma + j * l_stride, pred_luma + j * 16, 16);
        for (int j = 0; j < 8; j++)
        {
            memcpy(dst_cb + j * c_stride, pred_cb + j * 8, 8);
            memcpy(dst_cr + j * c_stride, pred_cr + j * 8, 8);
        }
        mb->cbp = 0;
    }
    else
    {
    //==================================================================
    // 步骤 3.5: 量化 + 重建全部 6 块 (CBP 判定后移)
    // 直接用量化结果决定 cbp (置位与清零), 替代旧"只置位不清零"的色度
    // 检查, 保证 cbp_bit=1 蕴含系数非零, 消除 CBP=1 但 count==0 的
    // 幻影系数开销 (analyse 判定与编码量化可能因 pred 差异不同步)
    //==================================================================
    int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
    if (quant_qp < 0) quant_qp = 0;
    if (quant_qp > 63) quant_qp = 63;
    int cb_quant_qp = g_chroma_qp[quant_qp];

    int actual_cbp = 0;

    // 亮度 4 个 8x8 块
    for (int blk = 0; blk < 4; blk++)
    {
        uint8_t* blk_src = luma;
        const uint8_t* blk_pred = pred_luma;
        if (blk & 1) { blk_src += 8; blk_pred += 8; }
        if (blk & 2) { blk_src += 8 * l_stride; blk_pred += 8 * 16; }

        if (quantize_recon_block(ctx, blk_src, l_stride, blk_pred, 16, blk_src, l_stride,
                                 quant_qp, 0, 0, mb->luma_coeff[blk]))
            actual_cbp |= (1 << blk);
    }

    // 色度 Cb 块
    if (quantize_recon_block(ctx, dst_cb, c_stride, pred_cb, 8, dst_cb, c_stride,
                             cb_quant_qp, 0, 1, mb->cb_coeff))
        actual_cbp |= (1 << 4);

    // 色度 Cr 块
    if (quantize_recon_block(ctx, dst_cr, c_stride, pred_cr, 8, dst_cr, c_stride,
                             cb_quant_qp, 0, 1, mb->cr_coeff))
        actual_cbp |= (1 << 5);

    mb->cbp = (uint8_t)actual_cbp;
    }

    //==================================================================
    // 步骤 4: weighting_prediction (写入 per-MB wp_flag, 若 mb_wp_flag 启用)
    //==================================================================
    if (ctx->slice_wp_flag && ctx->mb_wp_flag)
    {
        if (aec)
            aenc_decision(aenc, 190, mb->wp_flag);  // 上下文 190
        else
            bits_writer_write_u(bw, mb->wp_flag, 1);
    }

    //==================================================================
    // 步骤 5: 写入 CBP (包含色度 CBP)
    //==================================================================
    int cbp = mb->cbp;
    if (aec)
        write_cbp_aec(aenc, cbp, ctx->left_mb->cbp, ctx->top_line[ctx->mb_x].cbp);
    else
        write_cbp_vlc(bw, cbp, 0 /*is_inter*/);

    //==================================================================
    // 步骤 6: 写入 qp_delta
    //==================================================================
    if (cbp != 0 && !ctx->fixed_qp)
    {
        int qp_delta = mb->qp - ctx->cur_qp;
        int new_qp = ctx->cur_qp + qp_delta;
        if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
        if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
        mb->qp = new_qp;

        if (aec)
            write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
        else
            write_qp_delta_vlc(bw, qp_delta);

        ctx->cur_qp = new_qp;
        ctx->prev_qp_delta = qp_delta;
    }
    else
    {
        mb->qp = ctx->cur_qp;
        // 与解码器一致: CBP==0 或 fixed_qp 时重置 prev_qp_delta
        ctx->prev_qp_delta = 0;
    }

    // 步骤 7: 写系数语法 (量化+重建已在步骤 3.5 完成)
    // AEC 上下文索引 (与解码器 dec_mb_residual_AEC 一致):
    //   亮度帧间: 58 (所有 4 个块相同)
    //   色度帧间: 124 (Cb 和 Cr 相同)
    //==================================================================
    for (int blk = 0; blk < 4; blk++)
    {
        if ((cbp >> blk) & 1)
            write_coeff_block(ctx, mb->luma_coeff[blk], 0, 0, aec ? 58 : 0);
    }
    if ((cbp >> 4) & 1)
        write_coeff_block(ctx, mb->cb_coeff, 0, 1, aec ? 124 : 0);
    if ((cbp >> 5) & 1)
        write_coeff_block(ctx, mb->cr_coeff, 0, 1, aec ? 124 : 0);

    //==================================================================
    // 步骤 8: 更新上下文
    //==================================================================
    mb_context* cur_mb = ctx->cur_line + ctx->mb_x;
    cur_mb->avail = 1;
    cur_mb->c_ip_flag = 0;
    cur_mb->skip_flag = 0;
    cur_mb->cbp = (uint8_t)cbp;
    cur_mb->not_bd8x8[0] = 0;
    cur_mb->not_bd8x8[1] = 0;
    cur_mb->cur_qp = (int8_t)ctx->cur_qp;
    cur_mb->left_qp = left_mb->cur_qp;
    cur_mb->top_qp = top_mb->cur_qp;
    cur_mb->ip_mode[0] = -1;
    cur_mb->ip_mode[1] = -1;
    // 按 mb_type 存储对应分区的 MV/ref_idx (与解码器 MC_macroblock_P{16x8,8x16,8x8} 一致)
    {
        int8_t r0 = (int8_t)mb->ref_idx[0][0];
        int8_t r1 = (int8_t)mb->ref_idx[0][1];
        int8_t r2 = (int8_t)mb->ref_idx[0][2];
        int8_t r3 = (int8_t)mb->ref_idx[0][3];
        mv_t m0 = mb->mvs[0][0];
        mv_t m1 = mb->mvs[0][1];
        mv_t m2 = mb->mvs[0][2];
        mv_t m3 = mb->mvs[0][3];

        if (mb_type == 2)  // P_16x8: curMb=[下,下], left=[上,下]
        {
            cur_mb->ref_idxs[0][0] = r1; cur_mb->mvs[0][0] = m1;
            cur_mb->ref_idxs[1][0] = r1; cur_mb->mvs[1][0] = m1;
            left_mb->ref_idxs[0][0] = r0; left_mb->mvs[0][0] = m0;
            left_mb->ref_idxs[1][0] = r1; left_mb->mvs[1][0] = m1;
        }
        else if (mb_type == 3)  // P_8x16: curMb=[左,右], left=[右,右]
        {
            cur_mb->ref_idxs[0][0] = r0; cur_mb->mvs[0][0] = m0;
            cur_mb->ref_idxs[1][0] = r1; cur_mb->mvs[1][0] = m1;
            left_mb->ref_idxs[0][0] = r1; left_mb->mvs[0][0] = m1;
            left_mb->ref_idxs[1][0] = r1; left_mb->mvs[1][0] = m1;
        }
        else if (mb_type == 4)  // P_8x8: curMb=[块2,块3], left=[块1,块3]
        {
            cur_mb->ref_idxs[0][0] = r2; cur_mb->mvs[0][0] = m2;
            cur_mb->ref_idxs[1][0] = r3; cur_mb->mvs[1][0] = m3;
            left_mb->ref_idxs[0][0] = r1; left_mb->mvs[0][0] = m1;
            left_mb->ref_idxs[1][0] = r3; left_mb->mvs[1][0] = m3;
        }
        else  // P_16x16 (mb_type==1): curMb=[mv0,mv0], left=[mv0,mv0]
        {
            cur_mb->ref_idxs[0][0] = r0; cur_mb->mvs[0][0] = m0;
            cur_mb->ref_idxs[1][0] = r0; cur_mb->mvs[1][0] = m0;
            left_mb->ref_idxs[0][0] = r0; left_mb->mvs[0][0] = m0;
            left_mb->ref_idxs[1][0] = r0; left_mb->mvs[1][0] = m0;
        }
    }

    left_mb->avail = 1;
    left_mb->c_ip_flag = 0;
    left_mb->skip_flag = 0;
    left_mb->cbp = (uint8_t)cbp;
    left_mb->not_bd8x8[0] = 0;
    left_mb->not_bd8x8[1] = 0;
    left_mb->cur_qp = (int8_t)ctx->cur_qp;
    left_mb->ip_mode[0] = -1;
    left_mb->ip_mode[1] = -1;

    return 0;
}


//======================================================================================================================
// macroblock_encode_i_internal: I_8x8 宏块编码 (P/B 帧内, 不写 mb_type)
// 复用 macroblock_encode_i 的逻辑, 但调用方已写入 mb_type

//======================================================================================================================
static int macroblock_encode_i_internal(mb_encode_ctx* ctx, mb_info* mb)
{
    // 直接调用 I 帧宏块编码 (mb_type 已由调用方写入)
    return macroblock_encode_i(ctx, mb);
}


//======================================================================================================================
// compute_intra_cbp_for_b_vlc: 预计算 B 帧 I_8x8 的 CBP (VLC 模式专用)
//
// VLC 模式下 B 帧 I_8x8 的 cbp 编码在 mb_type 中 (mb_type = 24 + cbpIdx),
// 因此写 mb_type 前必须先确定 cbp. 本函数执行与 macroblock_encode_i 相同的
// 帧内预测 + DCT + Quant 流程以确定 cbp, 并重建像素 (供后续块参考),
// 完成后恢复原始像素 (供 macroblock_encode_i 重新处理).
//
// 返回: 6-bit cbp (bit0~3=luma blk0~3, bit4=Cb, bit5=Cr)

//======================================================================================================================
static int compute_intra_cbp_for_b_vlc(mb_encode_ctx* ctx, mb_info* mb)
{
    enc_frame* curr = ctx->curr;
    int stride_mult = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
    const int l_stride = curr->strides[0] * stride_mult;
    const int c_stride = curr->strides[1] * stride_mult;
    int l_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
    int c_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
    uint8_t* luma = curr->planes[0] + l_off + (ctx->mb_y * l_stride + ctx->mb_x) * 16;
    uint8_t* dst_cb = curr->planes[1] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;
    uint8_t* dst_cr = curr->planes[2] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;

    // 保存原始像素 (预计算后会重建, 需恢复供 macroblock_encode_i 使用)
    uint8_t save_luma[256], save_cb[64], save_cr[64];
    for (int j = 0; j < 16; j++)
        memcpy(save_luma + j * 16, luma + j * l_stride, 16);
    for (int j = 0; j < 8; j++)
    {
        memcpy(save_cb + j * 8, dst_cb + j * c_stride, 8);
        memcpy(save_cr + j * 8, dst_cr + j * c_stride, 8);
    }

    int cbp = 0;
    int luma_qp = ctx->cur_qp;
    int cb_qp = g_chroma_qp[ctx->cur_qp];
    const uint8_t* wqm = ctx->wqm;
    uint8_t default_wqm[64];
    if (!wqm) { get_default_wqm(default_wqm); wqm = default_wqm; }

    int8_t luma_modes[4];
    for (int blk = 0; blk < 4; blk++)
        luma_modes[blk] = (int8_t)mb->intra_luma_mode[blk];
    int chroma_mode = mb->intra_chroma_mode;

    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;

    //==================================================================
    // 4 个亮度块: 预测 -> 残差 -> DCT -> Quant -> 检查 nnz -> 重建
    //==================================================================
    for (int blk = 0; blk < 4; blk++)
    {
        uint8_t* blk_dst = luma;
        if (blk & 1) blk_dst += 8;
        if (blk & 2) blk_dst += 8 * l_stride;

        uint8_t left[8], top[8], top_right[8], left_down[8];
        uint8_t top_left;
        int avail;
        ctx->dsp->get_intra_refs_luma(left, top, &top_left, top_right, left_down, &avail,
                            curr->planes[0] + l_off, l_stride,
                            ctx->mb_x, ctx->mb_y, blk, ctx->mb_width,
                            ctx->mb_y > 0);

        if (blk < 2 && !top_mb->avail)
            avail &= ~(AVAIL_TOP | AVAIL_TOP_RIGHT | AVAIL_TOP_LEFT);
        if ((blk & 1) == 0 && !left_mb->avail)
            avail &= ~AVAIL_LEFT;

        uint8_t pred[64];
        ctx->dsp->intra_pred_luma(pred, 8, luma_modes[blk],
                        left, top, top_left, top_right, left_down, avail);

        int16_t residual[64];
        ctx->dsp->sub_block_8x8(residual, 8, blk_dst, l_stride, pred, 8);

        int32_t dct[64];
        ctx->dsp->fdct_8x8(dct, residual, 8);

        int16_t level[64];
        ctx->dsp->quant_8x8(level, dct, luma_qp, wqm, QZ_BIAS_ROUND);

        int has_nnz = 0;
        for (int i = 0; i < 64; i++)
            if (level[i] != 0) { has_nnz = 1; break; }

        if (has_nnz)
        {
            cbp |= (1 << blk);
            int16_t coeff_recon[64];
            ctx->dsp->dequant_8x8(coeff_recon, level, luma_qp, wqm);
            for (int j = 0; j < 8; j++)
                memcpy(blk_dst + j * l_stride, pred + j * 8, 8);
            ctx->dsp->idct_8x8_add(blk_dst, l_stride, coeff_recon);
        }
        else
        {
            for (int j = 0; j < 8; j++)
                memcpy(blk_dst + j * l_stride, pred + j * 8, 8);
        }
    }

    //==================================================================
    // 色度 Cb 块
    //==================================================================
    {
        uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
        uint8_t c_top_left = 128;
        int c_avail = 0;
        int mb_width = (ctx->curr->width + 15) / 16;
        if (ctx->mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                c_left[i] = (dst_cb - 1 + i * c_stride)[0];
            c_avail |= AVAIL_LEFT;
        }
        else
            memset(c_left, 128, 8);
        if (top_mb->avail)
        {
            memcpy(c_top, dst_cb - c_stride, 8);
            c_avail |= AVAIL_TOP;
            if (ctx->mb_x + 1 < mb_width)
            {
                memcpy(c_top_right, dst_cb - c_stride + 8, 8);
                c_avail |= AVAIL_TOP_RIGHT;
            }
            else
                memset(c_top_right, 128, 8);
        }
        else
        {
            memset(c_top, 128, 8);
            memset(c_top_right, 128, 8);
        }
        if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            c_top_left = (dst_cb - 1 - c_stride)[0];
        for (int i = 0; i < 8; i++) c_left_down[i] = 0;

        uint8_t cb_pred[64];
        ctx->dsp->intra_pred_chroma(cb_pred, 8, chroma_mode,
                          c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

        int16_t residual[64];
        ctx->dsp->sub_block_8x8(residual, 8, dst_cb, c_stride, cb_pred, 8);
        int32_t dct[64];
        ctx->dsp->fdct_8x8(dct, residual, 8);
        int16_t level[64];
        ctx->dsp->quant_8x8(level, dct, cb_qp, wqm, QZ_BIAS_ROUND);

        int has_nnz = 0;
        for (int i = 0; i < 64; i++)
            if (level[i] != 0) { has_nnz = 1; break; }

        if (has_nnz)
        {
            cbp |= (1 << 4);
            int16_t coeff_recon[64];
            ctx->dsp->dequant_8x8(coeff_recon, level, cb_qp, wqm);
            for (int j = 0; j < 8; j++)
                memcpy(dst_cb + j * c_stride, cb_pred + j * 8, 8);
            ctx->dsp->idct_8x8_add(dst_cb, c_stride, coeff_recon);
        }
        else
        {
            for (int j = 0; j < 8; j++)
                memcpy(dst_cb + j * c_stride, cb_pred + j * 8, 8);
        }
    }

    //==================================================================
    // 色度 Cr 块
    //==================================================================
    {
        uint8_t c_left[8], c_top[8], c_top_right[8], c_left_down[8];
        uint8_t c_top_left = 128;
        int c_avail = 0;
        int mb_width = (ctx->curr->width + 15) / 16;
        if (ctx->mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                c_left[i] = (dst_cr - 1 + i * c_stride)[0];
            c_avail |= AVAIL_LEFT;
        }
        else
            memset(c_left, 128, 8);
        if (top_mb->avail)
        {
            memcpy(c_top, dst_cr - c_stride, 8);
            c_avail |= AVAIL_TOP;
            if (ctx->mb_x + 1 < mb_width)
            {
                memcpy(c_top_right, dst_cr - c_stride + 8, 8);
                c_avail |= AVAIL_TOP_RIGHT;
            }
            else
                memset(c_top_right, 128, 8);
        }
        else
        {
            memset(c_top, 128, 8);
            memset(c_top_right, 128, 8);
        }
        if ((c_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            c_top_left = (dst_cr - 1 - c_stride)[0];
        for (int i = 0; i < 8; i++) c_left_down[i] = 0;

        uint8_t cr_pred[64];
        ctx->dsp->intra_pred_chroma(cr_pred, 8, chroma_mode,
                          c_left, c_top, c_top_left, c_top_right, c_left_down, c_avail);

        int16_t residual[64];
        ctx->dsp->sub_block_8x8(residual, 8, dst_cr, c_stride, cr_pred, 8);
        int32_t dct[64];
        ctx->dsp->fdct_8x8(dct, residual, 8);
        int16_t level[64];
        ctx->dsp->quant_8x8(level, dct, cb_qp, wqm, QZ_BIAS_ROUND);

        int has_nnz = 0;
        for (int i = 0; i < 64; i++)
            if (level[i] != 0) { has_nnz = 1; break; }

        if (has_nnz)
        {
            cbp |= (1 << 5);
            int16_t coeff_recon[64];
            ctx->dsp->dequant_8x8(coeff_recon, level, cb_qp, wqm);
            for (int j = 0; j < 8; j++)
                memcpy(dst_cr + j * c_stride, cr_pred + j * 8, 8);
            ctx->dsp->idct_8x8_add(dst_cr, c_stride, coeff_recon);
        }
        else
        {
            for (int j = 0; j < 8; j++)
                memcpy(dst_cr + j * c_stride, cr_pred + j * 8, 8);
        }
    }

    //==================================================================
    // 恢复原始像素 (供 macroblock_encode_i 重新处理)
    //==================================================================
    for (int j = 0; j < 16; j++)
        memcpy(luma + j * l_stride, save_luma + j * 16, 16);
    for (int j = 0; j < 8; j++)
    {
        memcpy(dst_cb + j * c_stride, save_cb + j * 8, 8);
        memcpy(dst_cr + j * c_stride, save_cr + j * 8, 8);
    }

    return cbp;
}


//======================================================================================================================
// macroblock_encode_b: 编码 B 帧宏块
//
// 与解码器 dec_macroblock_BSkip_AEC / dec_macroblock_BDirect_AEC /
//      dec_macroblock_B16x16_AEC 等函数严格对应
//
// B 帧标准 mb_type_idx (码流编号):
//   0=B_Skip, 1=B_Direct, 2=B_16x16_L0, 3=B_16x16_L1, 4=B_16x16_Sym,
//   5-22=B_16x8/B_8x16, 23=B_8x8, 24=I_8x8
//
// 码流写入顺序 (与解码器对应):
//   skip_mode_flag=0: 每个宏块都写 mb_type
//   skip_mode_flag=1: skip 宏块由 skip_run 表示, 不写 mb_type
//                     skip_run 后第一个宏块 mb_type_idx = dec+1

//======================================================================================================================
int macroblock_encode_b(mb_encode_ctx* ctx, mb_info* mb, int is_skip)
{
    bits_writer* bw = ctx->bw;
    aec_encoder* aenc = ctx->aenc;
    int aec = ctx->aec_enable && aenc != NULL;
    mb_context* left_mb = ctx->left_mb;
    mb_context* top_mb = ctx->top_line + ctx->mb_x;

    mb_context* cur_mb = ctx->cur_line + ctx->mb_x;

    ctx->skip_cbp_write = 0;  // 默认不跳过 cbp 写入 (仅 I_8x8 VLC 路径会置 1)

    //==================================================================
    // B_Skip: 不写 mb_type, 使用 B_Direct MV (colocated 时间缩放)
    //==================================================================
    if (is_skip)
    {
        if (!ctx->skip_mode_flag)
        {
            // skip_mode_flag=0: 写入 mb_type_idx=0 (B_Skip)
            int ctxInc = (left_mb->avail & (left_mb->skip_flag ^ 1)) +
                         (top_mb->avail & (top_mb->skip_flag ^ 1));
            if (aec)
                aenc_write_mb_type(aenc, B_MB_SKIP, AVS_PIC_TYPE_B, ctxInc);
            else
                bits_writer_write_ue(bw, B_MB_SKIP);
        }

        // B_Skip 使用 B_Direct MV (4 个 8x8 块各自计算)
        // 与解码器 dec_macroblock_BSkip -> MC_BDirect_16x16 一致
        int8_t bd_refs[4][2];
        mv_t bd_mvs_all[4][2];
        for (int i = 0; i < 4; i++)
            get_bd_mv(ctx, i, bd_refs[i], bd_mvs_all[i]);

        // 存储全部 4 块的 MV/ref_idx (供环路滤波 BS 计算)
        for (int i = 0; i < 4; i++)
        {
            mb->ref_idx[0][i] = bd_refs[i][0];
            mb->ref_idx[1][i] = bd_refs[i][1];
            mb->mvs[0][i] = bd_mvs_all[i][0];
            mb->mvs[1][i] = bd_mvs_all[i][1];
        }
        mb->b_mb_type = B_MB_SKIP;
        mb->b_pred_flag = 0;  // Direct 模式

        macroblock_reconstruct(ctx, mb);

        // 上下文更新 (与解码器 MC_BDirect_16x16 一致):
        // curMb 使用块2(左下)和块3(右下)
        // left_mb 使用块1(右上)和块3(右下)
        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 1;
        cur_mb->cbp = 0;
        cur_mb->not_bd8x8[0] = 0;
        cur_mb->not_bd8x8[1] = 0;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;
        cur_mb->ref_idxs[0][0] = (int8_t)bd_refs[2][0];
        cur_mb->ref_idxs[0][1] = (int8_t)bd_refs[2][1];
        cur_mb->ref_idxs[1][0] = (int8_t)bd_refs[3][0];
        cur_mb->ref_idxs[1][1] = (int8_t)bd_refs[3][1];
        cur_mb->mvs[0][0] = bd_mvs_all[2][0];
        cur_mb->mvs[0][1] = bd_mvs_all[2][1];
        cur_mb->mvs[1][0] = bd_mvs_all[3][0];
        cur_mb->mvs[1][1] = bd_mvs_all[3][1];

        left_mb->avail = 1;
        left_mb->c_ip_flag = 0;
        left_mb->skip_flag = 1;
        left_mb->cbp = 0;
        left_mb->not_bd8x8[0] = 0;
        left_mb->not_bd8x8[1] = 0;
        left_mb->cur_qp = (int8_t)ctx->cur_qp;
        left_mb->ip_mode[0] = -1;
        left_mb->ip_mode[1] = -1;
        left_mb->ref_idxs[0][0] = (int8_t)bd_refs[1][0];
        left_mb->ref_idxs[0][1] = (int8_t)bd_refs[1][1];
        left_mb->ref_idxs[1][0] = (int8_t)bd_refs[3][0];
        left_mb->ref_idxs[1][1] = (int8_t)bd_refs[3][1];
        left_mb->mvs[0][0] = bd_mvs_all[1][0];
        left_mb->mvs[0][1] = bd_mvs_all[1][1];
        left_mb->mvs[1][0] = bd_mvs_all[3][0];
        left_mb->mvs[1][1] = bd_mvs_all[3][1];

        // 与解码器 dec_macroblock_BSkip_AEC 一致, 重置 AEC 上下文状态
        ctx->prev_qp_delta = 0;
        ctx->mvd_abs[0][0] = 0;
        ctx->mvd_abs[0][1] = 0;
        ctx->mvd_abs[1][0] = 0;
        ctx->mvd_abs[1][1] = 0;
        return 0;
    }

    //==================================================================
    // 非 Skip: 写入 mb_type, 根据 b_mb_type 分支处理
    //==================================================================
    int b_mb_type = mb->b_mb_type;

    //==================================================================
    // I_8x8 (mb_type_idx=24): 特殊处理
    // VLC: mb_type = 24 + cbpIdx (cbp 编码在 mb_type 中, 不单独写 cbp)
    // AEC: mb_type = 24 (cbp 单独编码)
    //==================================================================
    if (b_mb_type == B_MB_I_8x8)
    {
        // 预计算实际 cbp (执行帧内预测 + DCT + Quant), AEC/VLC 都需要:
        // analyse 阶段的 cbp 使用分析期预测, 与实际帧内预测 (参考当前已重建像素)
        // 可能不同, 直接使用会导致残差误判为 0, 重建质量严重下降 (曾致 B 帧 PSNR 掉到 16dB)
        int cbp = compute_intra_cbp_for_b_vlc(ctx, mb);
        mb->cbp = cbp;

        if (aec)
        {
            // AEC: mb_type = 24, cbp 由 macroblock_encode_i 单独写
            int ctxInc = (left_mb->avail & (left_mb->skip_flag ^ 1)) +
                         (top_mb->avail & (top_mb->skip_flag ^ 1));
            int write_type = ctx->skip_mode_flag ? 25 : 24;
            aenc_write_mb_type(aenc, write_type, AVS_PIC_TYPE_B, ctxInc);
            ctx->skip_cbp_write = 0;  // AEC 需要写 cbp
        }
        else
        {
            // VLC: cbp 编码在 mb_type 中 (mb_type = 24 + cbpIdx)
            int cbp_idx = g_cbp_intra_code[cbp & 63];
            int write_type = (ctx->skip_mode_flag ? 25 : 24) + cbp_idx;
            bits_writer_write_ue(bw, (uint32_t)write_type);
            ctx->skip_cbp_write = 1;  // VLC 跳过 cbp 写入 (cbp 已在 mb_type 中)
        }

        return macroblock_encode_i_internal(ctx, mb);
    }

    //==================================================================
    // 非 I_8x8: 写入 mb_type
    //==================================================================
    int write_type = ctx->skip_mode_flag ? (b_mb_type + 1) : b_mb_type;

    if (aec)
    {
        int ctxInc = (left_mb->avail & (left_mb->skip_flag ^ 1)) +
                     (top_mb->avail & (top_mb->skip_flag ^ 1));
        aenc_write_mb_type(aenc, write_type, AVS_PIC_TYPE_B, ctxInc);
    }
    else
        bits_writer_write_ue(bw, (uint32_t)write_type);

    //==================================================================
    // B_Direct (mb_type_idx=1): 编码 CBP + qp_delta + 残差, 使用 Direct MV
    // 与解码器 dec_macroblock_BDirect_AEC 一致
    //==================================================================
    if (b_mb_type == B_MB_DIRECT)
    {
        // B_Direct MV (4 个 8x8 块各自计算, 与解码器 MC_BDirect_16x16 一致)
        int8_t bd_refs[4][2];
        mv_t bd_mvs_all[4][2];
        for (int i = 0; i < 4; i++)
            get_bd_mv(ctx, i, bd_refs[i], bd_mvs_all[i]);

        // 存储全部 4 块的 MV/ref_idx (供环路滤波 BS 计算)
        for (int i = 0; i < 4; i++)
        {
            mb->ref_idx[0][i] = bd_refs[i][0];
            mb->ref_idx[1][i] = bd_refs[i][1];
            mb->mvs[0][i] = bd_mvs_all[i][0];
            mb->mvs[1][i] = bd_mvs_all[i][1];
        }
        mb->b_pred_flag = 0;

        // 生成 Direct 预测 (per-8x8-block 双向平均, 与解码器 MC_BDirect_16x16 一致)
        uint8_t pred_luma[256] __attribute__((aligned(16))), pred_cb[64], pred_cr[64];
        reconstruct_b_direct(ctx, pred_luma, pred_cb, pred_cr);

        // 设置 per-MB 加权预测标志 + 应用加权预测 (MC 预测之后, 残差计算之前)
        if (ctx->slice_wp_flag && ctx->mb_wp_flag)
            mb->wp_flag = 1;
        else
            mb->wp_flag = ctx->slice_wp_flag;
        if (mb->wp_flag && ctx->slice_wp_flag)
        {
            int ref_idx = 0;  // B_Direct: 使用前向参考权重
            int scale  = ctx->wp_luma_scale[ref_idx];
            int delta  = ctx->wp_luma_delta[ref_idx];
            int cscale = ctx->wp_chroma_scale[ref_idx];
            int cdelta = ctx->wp_chroma_delta[ref_idx];
            ctx->dsp->weight_pred_16xN(pred_luma, 16, scale, delta, 16);
            ctx->dsp->weight_pred_8xN(pred_cb, 8, cscale, cdelta, 8);
            ctx->dsp->weight_pred_8xN(pred_cr, 8, cscale, cdelta, 8);
        }

        // 计算色度 CBP (与 macroblock_encode_p 一致)
        enc_frame* curr_d = ctx->curr;
        int sm_d = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
        const int l_stride_d = curr_d->strides[0] * sm_d;
        const int c_stride_d = curr_d->strides[1] * sm_d;
        int l_off_d = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
        int c_off_d = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
        uint8_t* dst_luma_d = curr_d->planes[0] + l_off_d + (ctx->mb_y * l_stride_d + ctx->mb_x) * 16;
        uint8_t* dst_cb_d = curr_d->planes[1] + c_off_d + (ctx->mb_y * c_stride_d + ctx->mb_x) * 8;
        uint8_t* dst_cr_d = curr_d->planes[2] + c_off_d + (ctx->mb_y * c_stride_d + ctx->mb_x) * 8;

        // 量化 + 重建全部 6 块 (CBP 判定后移): 用量化结果决定 cbp (置位与
        // 清零), 替代旧"验证式重复量化", 保证 cbp_bit=1 蕴含系数非零
        int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
        if (quant_qp < 0) quant_qp = 0;
        if (quant_qp > 63) quant_qp = 63;
        int cb_quant_qp = g_chroma_qp[quant_qp];

        int actual_cbp = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            uint8_t* bd = dst_luma_d;
            const uint8_t* bp = pred_luma;
            if (blk & 1) { bd += 8; bp += 8; }
            if (blk & 2) { bd += 8 * l_stride_d; bp += 8 * 16; }
            if (quantize_recon_block(ctx, bd, l_stride_d, bp, 16, bd, l_stride_d,
                                     quant_qp, 0, 0, mb->luma_coeff[blk]))
                actual_cbp |= (1 << blk);
        }
        if (quantize_recon_block(ctx, dst_cb_d, c_stride_d, pred_cb, 8, dst_cb_d, c_stride_d,
                                 cb_quant_qp, 0, 1, mb->cb_coeff))
            actual_cbp |= (1 << 4);
        if (quantize_recon_block(ctx, dst_cr_d, c_stride_d, pred_cr, 8, dst_cr_d, c_stride_d,
                                 cb_quant_qp, 0, 1, mb->cr_coeff))
            actual_cbp |= (1 << 5);
        mb->cbp = (uint8_t)actual_cbp;

        // CBP
        int cbp = mb->cbp;
        if (aec)
            write_cbp_aec(aenc, cbp, left_mb->cbp, top_mb->cbp);
        else
            write_cbp_vlc(bw, cbp, 0);

        // qp_delta
        if (cbp != 0 && !ctx->fixed_qp)
        {
            int qp_delta = mb->qp - ctx->cur_qp;
            int new_qp = ctx->cur_qp + qp_delta;
            if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
            if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
            mb->qp = new_qp;
            if (aec)
                write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
            else
                write_qp_delta_vlc(bw, qp_delta);
            ctx->cur_qp = new_qp;
            ctx->prev_qp_delta = qp_delta;
        }
        else
        {
            mb->qp = ctx->cur_qp;
            ctx->prev_qp_delta = 0;
        }

        // 写系数语法 (量化+重建已完成)
        for (int blk = 0; blk < 4; blk++)
        {
            if ((cbp >> blk) & 1)
                write_coeff_block(ctx, mb->luma_coeff[blk], 0, 0, aec ? 58 : 0);
        }
        if ((cbp >> 4) & 1)
            write_coeff_block(ctx, mb->cb_coeff, 0, 1, aec ? 124 : 0);
        if ((cbp >> 5) & 1)
            write_coeff_block(ctx, mb->cr_coeff, 0, 1, aec ? 124 : 0);

        // 更新上下文 (与解码器 MC_BDirect_16x16 一致):
        // curMb 使用块2(左下)和块3(右下)
        // left_mb 使用块1(右上)和块3(右下)
        // 注意: 标准解码器 (mc_b_direct_16x16) 对 B_Direct 置 skip_flag=1
        // (与 B_Skip 相同的 Direct 语义), 编码器必须一致, 否则下一宏块
        // mb_type 的 ctxInc 与解码器不同, AEC 算术解码分叉
        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 1;
        cur_mb->cbp = (uint8_t)cbp;
        cur_mb->not_bd8x8[0] = 0;
        cur_mb->not_bd8x8[1] = 0;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;
        cur_mb->ref_idxs[0][0] = (int8_t)bd_refs[2][0];
        cur_mb->ref_idxs[0][1] = (int8_t)bd_refs[2][1];
        cur_mb->ref_idxs[1][0] = (int8_t)bd_refs[3][0];
        cur_mb->ref_idxs[1][1] = (int8_t)bd_refs[3][1];
        cur_mb->mvs[0][0] = bd_mvs_all[2][0];
        cur_mb->mvs[0][1] = bd_mvs_all[2][1];
        cur_mb->mvs[1][0] = bd_mvs_all[3][0];
        cur_mb->mvs[1][1] = bd_mvs_all[3][1];

        left_mb->avail = 1;
        left_mb->c_ip_flag = 0;
        left_mb->skip_flag = 1;
        left_mb->cbp = (uint8_t)cbp;
        left_mb->not_bd8x8[0] = 0;
        left_mb->not_bd8x8[1] = 0;
        left_mb->cur_qp = (int8_t)ctx->cur_qp;
        left_mb->ip_mode[0] = -1;
        left_mb->ip_mode[1] = -1;
        left_mb->ref_idxs[0][0] = (int8_t)bd_refs[1][0];
        left_mb->ref_idxs[0][1] = (int8_t)bd_refs[1][1];
        left_mb->ref_idxs[1][0] = (int8_t)bd_refs[3][0];
        left_mb->ref_idxs[1][1] = (int8_t)bd_refs[3][1];
        left_mb->mvs[0][0] = bd_mvs_all[1][0];
        left_mb->mvs[0][1] = bd_mvs_all[1][1];
        left_mb->mvs[1][0] = bd_mvs_all[3][0];
        left_mb->mvs[1][1] = bd_mvs_all[3][1];

        // 与解码器 dec_macroblock_BDirect_AEC 一致: 重置 mvd_abs
        ctx->mvd_abs[0][0] = 0;
        ctx->mvd_abs[0][1] = 0;
        ctx->mvd_abs[1][0] = 0;
        ctx->mvd_abs[1][1] = 0;
        return 0;
    }

    //==================================================================
    // B_16x16 (mb_type_idx=2,3,4): L0/L1/Sym
    // 与解码器 dec_macroblock_B16x16_AEC 一致
    //==================================================================
    if (b_mb_type >= B_MB_16x16_L0 && b_mb_type <= B_MB_16x16_SYM)
    {
        int predFlag = g_b_pred_flags[b_mb_type][0];
        mb->b_pred_flag = predFlag;

        // dir: PRED_FWD(1)->dir=0(前向), PRED_BCK(2)->dir=1(后向), PRED_SYM(3)->dir=0
        int dir = (predFlag & 1) ^ 1;

        // 参考帧索引 (与解码器 dec_ref_idx_B 一致)
        // rawIdx 是 0/1, 解码器转换: ref_idxs[dir] = (rawIdx << 1) | dir
        // 帧编码单参考时 rawIdx=0, ref_idxs[dir] = dir
        int rawIdx = mb->ref_idx[dir][0];
        if (ctx->pic_ref_flag == 0)
        {
            int ctxInc = 0;
            if (aec)
            {
                // 与解码器 INC_REF_L0/INC_REF_L1 一致
                // mb_context.ref_idxs 维度: [分区][方向] (0=前向, 1=后向)
                if (predFlag & B_PRED_FWD)
                {
                    ctxInc = (left_mb->avail && left_mb->not_bd8x8[0] && left_mb->ref_idxs[0][0] > 1) ? 1 : 0;
                    ctxInc += (top_mb->avail && top_mb->not_bd8x8[0] && top_mb->ref_idxs[0][0] > 1) ? 2 : 0;
                }
                else
                {
                    ctxInc = (left_mb->avail && left_mb->not_bd8x8[0] && left_mb->ref_idxs[0][0] < 0 && left_mb->ref_idxs[0][1] > 1) ? 1 : 0;
                    ctxInc += (top_mb->avail && top_mb->not_bd8x8[0] && top_mb->ref_idxs[0][0] < 0 && top_mb->ref_idxs[0][1] > 1) ? 2 : 0;
                }
                // dec_ref_idx_B: decision(30+ctxInc) ^ 1
                aenc_decision(aenc, 30 + ctxInc, rawIdx ^ 1);
            }
            else
            {
                // VLC: 始终 1 位 (解码器 dec_macroblock_B16x16 使用 bits_reader_read1)
                bits_writer_write1(bw, (uint8_t)rawIdx);
            }
        }

        // 运动矢量差值 (只编码一个方向的 MV)
        // 与解码器 dec_mvd 一致; ref_idx = (rawIdx << 1) | dir (与解码器 MC_macroblock_B16x16 一致)
        int cur_ref_idx_b = (rawIdx << 1) | dir;
        mv_t mv_pred = compute_mvp_b16x16(ctx, dir, cur_ref_idx_b);
        int mvd_x = mb->mvs[dir][0].x - mv_pred.x;
        int mvd_y = mb->mvs[dir][0].y - mv_pred.y;

        // 重置 mvd_abs (与解码器一致: 左侧不是同方向预测时重置为 0)
        int same_dir_left;
        if (predFlag & B_PRED_FWD)
            same_dir_left = left_mb->avail && left_mb->ref_idxs[0][0] >= 0;
        else
            same_dir_left = left_mb->avail && left_mb->ref_idxs[0][0] < 0 && left_mb->ref_idxs[0][1] >= 0;
        if (!same_dir_left)
        {
            ctx->mvd_abs[0][0] = 0;
            ctx->mvd_abs[0][1] = 0;
        }

        if (aec)
        {
            write_mvd_aec(aenc, mvd_x, mvd_y, ctx->mvd_abs[0]);
            // 更新 mvd_abs 为当前 MVD 的绝对值 (与解码器 avs_aec_parser_dec_mvd 一致)
            int abs_x = mvd_x < 0 ? -mvd_x : mvd_x;
            int abs_y = mvd_y < 0 ? -mvd_y : mvd_y;
            ctx->mvd_abs[0][0] = (int16_t)abs_x;
            ctx->mvd_abs[0][1] = (int16_t)abs_y;
        }
        else
        {
            write_mvd_vlc(bw, mvd_x, mvd_y);
        }

        // 后置复制 mvd_abs[0] -> mvd_abs[1] (与解码器 dec_macroblock_B16x16_AEC L18796 一致)
        ctx->mvd_abs[1][0] = ctx->mvd_abs[0][0];
        ctx->mvd_abs[1][1] = ctx->mvd_abs[0][1];

        // 设置 per-MB 加权预测标志 (在 mvd 之后, cbp 之前写入 wp_flag 位)
        if (ctx->slice_wp_flag && ctx->mb_wp_flag)
        {
            mb->wp_flag = 1;
            if (aec)
                aenc_decision(aenc, 190, mb->wp_flag);  // 上下文 190
            else
                bits_writer_write_u(bw, mb->wp_flag, 1);
        }
        else
        {
            mb->wp_flag = ctx->slice_wp_flag;
        }

        // 生成预测 (luma 16x16 + chroma 8x8, 根据 predFlag 选择方向)
        uint8_t pred_luma[256] __attribute__((aligned(16))), pred_cb[64], pred_cr[64];
        if (predFlag == B_PRED_FWD)
        {
            mc_predict_16x16(ctx, 0, pred_luma, pred_cb, pred_cr, mb->mvs[0][0]);
        }
        else if (predFlag == B_PRED_BCK)
        {
            mc_predict_16x16(ctx, 1, pred_luma, pred_cb, pred_cr, mb->mvs[1][0]);
        }
        else // B_PRED_SYM
        {
            mc_predict_16x16(ctx, 0, pred_luma, pred_cb, pred_cr, mb->mvs[0][0]);
            mv_t bwd_mv_sym = sym_mv_scale(mb->mvs[0][0], ctx->back_mv_scale[0]);
            uint8_t bwd_luma[256], bwd_cb[64], bwd_cr[64];
            // 场编码: B_Sym 后向 ref_idx = 前向 ref_idx ^ back_idx_xor = 0 ^ 3 = 3 (后向异极性)
            // 帧编码: B_Sym 后向 ref_idx = 0 ^ 1 = 1
            int bwd_ref_sym = (ctx->frame_coding == 0) ? 3 : 1;
            mc_predict_16x16(ctx, bwd_ref_sym, bwd_luma, bwd_cb, bwd_cr, bwd_mv_sym);
            avg_predict_16x16(pred_luma, bwd_luma, pred_cb, bwd_cb, pred_cr, bwd_cr);
        }
        
        // 应用加权预测 (MC 预测之后, 残差计算之前)
        if (mb->wp_flag && ctx->slice_wp_flag)
        {
            int ref_idx = (predFlag == B_PRED_BCK) ? 1 : 0;
            int scale  = ctx->wp_luma_scale[ref_idx];
            int delta  = ctx->wp_luma_delta[ref_idx];
            int cscale = ctx->wp_chroma_scale[ref_idx];
            int cdelta = ctx->wp_chroma_delta[ref_idx];
            ctx->dsp->weight_pred_16xN(pred_luma, 16, scale, delta, 16);
            ctx->dsp->weight_pred_8xN(pred_cb, 8, cscale, cdelta, 8);
            ctx->dsp->weight_pred_8xN(pred_cr, 8, cscale, cdelta, 8);
        }

        // 计算色度 CBP (与 macroblock_encode_p 一致)
        enc_frame* curr_b = ctx->curr;
        int sm_b = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
        const int l_stride_b = curr_b->strides[0] * sm_b;
        const int c_stride_b = curr_b->strides[1] * sm_b;
        int l_off_b = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
        int c_off_b = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
        uint8_t* dst_luma_b = curr_b->planes[0] + l_off_b + (ctx->mb_y * l_stride_b + ctx->mb_x) * 16;
        uint8_t* dst_cb_b = curr_b->planes[1] + c_off_b + (ctx->mb_y * c_stride_b + ctx->mb_x) * 8;
        uint8_t* dst_cr_b = curr_b->planes[2] + c_off_b + (ctx->mb_y * c_stride_b + ctx->mb_x) * 8;

        // 量化 + 重建全部 6 块 (CBP 判定后移): 用量化结果决定 cbp (置位与清零)。
        // 根因: analyse.c 使用 b_gen_pred_luma 生成预测, macroblock.c 使用 mc_luma_safe,
        // 边界 MV 的预测可能不同, 导致残差和量化结果不同; CBP=1 但量化后全为 0 时
        // AEC 会写入"虚假" DC 系数 (幻影开销)
        int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
        if (quant_qp < 0) quant_qp = 0;
        if (quant_qp > 63) quant_qp = 63;
        int cb_quant_qp = g_chroma_qp[quant_qp];

        int actual_cbp = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            uint8_t* bd = dst_luma_b;
            const uint8_t* bp = pred_luma;
            if (blk & 1) { bd += 8; bp += 8; }
            if (blk & 2) { bd += 8 * l_stride_b; bp += 8 * 16; }
            if (quantize_recon_block(ctx, bd, l_stride_b, bp, 16, bd, l_stride_b,
                                     quant_qp, 0, 0, mb->luma_coeff[blk]))
                actual_cbp |= (1 << blk);
        }
        if (quantize_recon_block(ctx, dst_cb_b, c_stride_b, pred_cb, 8, dst_cb_b, c_stride_b,
                                 cb_quant_qp, 0, 1, mb->cb_coeff))
            actual_cbp |= (1 << 4);
        if (quantize_recon_block(ctx, dst_cr_b, c_stride_b, pred_cr, 8, dst_cr_b, c_stride_b,
                                 cb_quant_qp, 0, 1, mb->cr_coeff))
            actual_cbp |= (1 << 5);
        mb->cbp = (uint8_t)actual_cbp;

        // CBP
        int cbp = mb->cbp;
        if (aec)
            write_cbp_aec(aenc, cbp, left_mb->cbp, top_mb->cbp);
        else
        {
            write_cbp_vlc(bw, cbp, 0);
        }

        // qp_delta
        if (cbp != 0 && !ctx->fixed_qp)
        {
            int qp_delta = mb->qp - ctx->cur_qp;
            int new_qp = ctx->cur_qp + qp_delta;
            if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
            if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
            mb->qp = new_qp;
            if (aec)
                write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
            else
                write_qp_delta_vlc(bw, qp_delta);
            ctx->cur_qp = new_qp;
            ctx->prev_qp_delta = qp_delta;
        }
        else
        {
            mb->qp = ctx->cur_qp;
            ctx->prev_qp_delta = 0;
        }

        // 写系数语法 (量化+重建已完成)
        for (int blk = 0; blk < 4; blk++)
        {
            if ((cbp >> blk) & 1)
                write_coeff_block(ctx, mb->luma_coeff[blk], 0, 0, aec ? 58 : 0);
        }
        if ((cbp >> 4) & 1)
            write_coeff_block(ctx, mb->cb_coeff, 0, 1, aec ? 124 : 0);
        if ((cbp >> 5) & 1)
            write_coeff_block(ctx, mb->cr_coeff, 0, 1, aec ? 124 : 0);

        // 更新上下文 (与解码器 MC_macroblock_B16x16 一致)
        // ref_idxs[dir] = (rawIdx << 1) | dir
        int8_t enc_ref[2];
        enc_ref[dir] = (int8_t)((rawIdx << 1) | dir);
        mv_t enc_mvs[2];
        enc_mvs[dir] = mb->mvs[dir][0];
        if (predFlag == B_PRED_SYM)
        {
            // B_Sym: 后向 ref_idx = 前向 ref_idx ^ back_idx_xor (帧编码时 back_idx_xor=1)
            // 后向 MV = sym_mv_scale(前向 MV, back_mv_scale)
            enc_ref[dir ^ 1] = (int8_t)(enc_ref[dir] ^ ctx->back_idx_xor);
            enc_mvs[dir ^ 1] = sym_mv_scale(mb->mvs[dir][0], ctx->back_mv_scale[0]);
        }
        else
        {
            enc_ref[dir ^ 1] = -1;
            enc_mvs[dir ^ 1].x = 0;
            enc_mvs[dir ^ 1].y = 0;
        }

        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 0;
        cur_mb->cbp = (uint8_t)cbp;
        cur_mb->not_bd8x8[0] = 1;
        cur_mb->not_bd8x8[1] = 1;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;
        cur_mb->ref_idxs[0][0] = enc_ref[0];
        cur_mb->ref_idxs[0][1] = enc_ref[1];
        cur_mb->mvs[0][0] = enc_mvs[0];
        cur_mb->mvs[0][1] = enc_mvs[1];
        cur_mb->ref_idxs[1][0] = enc_ref[0];
        cur_mb->ref_idxs[1][1] = enc_ref[1];
        cur_mb->mvs[1][0] = enc_mvs[0];
        cur_mb->mvs[1][1] = enc_mvs[1];

        *left_mb = *cur_mb;
        left_mb->avail = 1;

        // 更新 mb_info 的 ref_idx/mvs 为变换后的值 (供环路滤波 BS 计算)
        // 分析阶段存储的是 rawIdx (0/1), 编码后需转换为 enc_ref ((rawIdx<<1)|dir 或 -1)
        // 否则环路滤波会使用错误的参考帧索引, 导致 BS 计算不一致
        mb->ref_idx[0][0] = enc_ref[0];
        mb->ref_idx[1][0] = enc_ref[1];
        mb->mvs[0][0] = enc_mvs[0];
        mb->mvs[1][0] = enc_mvs[1];

        return 0;
    }

    //==================================================================
    // B_16x8 / B_8x16 (mb_type_idx=5-22)
    // 与解码器 dec_macroblock_B16x8_AEC / dec_macroblock_B8x16_AEC 一致
    //==================================================================
    if (b_mb_type >= B_MB_16x8_BASE && b_mb_type <= 22)
    {
        int predFlag0 = g_b_pred_flags[b_mb_type][0];
        int predFlag1 = g_b_pred_flags[b_mb_type][1];
        int is_16x8 = (b_mb_type & 1);          // 奇数=16x8, 偶数=8x16
        int part_type = is_16x8 ? 2 : 3;        // 2=B_16x8, 3=B_8x16 (MVP计算用)
        mb->b_pred_flag = predFlag0;

        int dir0 = (predFlag0 & 1) ^ 1;         // 0=前向, 1=后向
        int dir1 = (predFlag1 & 1) ^ 1;

        // 获取每个分区的 MV (分析阶段: FWD/SYM 存 mvs[0][part], BCK 存 mvs[1][part])
        mv_t part_mv[2][2];
        memset(part_mv, 0, sizeof(part_mv));
        part_mv[0][dir0] = mb->mvs[dir0][0];
        part_mv[1][dir1] = mb->mvs[dir1][1];

        // 参考帧索引 (分析阶段使用单参考, rawIdx=0)
        int rawIdx0 = 0, rawIdx1 = 0;
        int ref_idx0 = (rawIdx0 << 1) | dir0;   // 变换后的 ref_idx
        int ref_idx1 = (rawIdx1 << 1) | dir1;

        //==== 编码参考帧索引 ====
        if (ctx->pic_ref_flag == 0)
        {
            if (aec)
            {
                // AEC: 分区0 上下文 B_16x8/B_8x16 一致, 分区1 上下文不同
                // B_16x8: 与解码器 dec_macroblock_b16x8_aec 一致 (用 left_mb)
                // B_8x16: 与解码器 dec_macroblock_b8x16_aec 一致 (用 top_mb, 2* 移到 top_mb 项)
                if (predFlag0 & B_PRED_FWD)
                {
                    int ctxInc = enc_inc_ref_l0(left_mb, 0);
                    ctxInc += 2 * enc_inc_ref_l0(top_mb, 0);
                    aenc_decision(aenc, 30 + ctxInc, rawIdx0 ^ 1);

                    if (predFlag1 & B_PRED_FWD)
                    {
                        if (is_16x8)
                            ctxInc = enc_inc_ref_l0(left_mb, 1) + 2 * rawIdx0;
                        else
                            ctxInc = 2 * enc_inc_ref_l0(top_mb, 1) + rawIdx0;
                        aenc_decision(aenc, 30 + ctxInc, rawIdx1 ^ 1);
                    }
                    else
                    {
                        if (is_16x8)
                            ctxInc = enc_inc_ref_l1(left_mb, 1);
                        else
                            ctxInc = 2 * enc_inc_ref_l1(top_mb, 1);
                        aenc_decision(aenc, 30 + ctxInc, rawIdx1 ^ 1);
                    }
                }
                else
                {
                    if (predFlag1 == B_PRED_BCK)
                    {
                        int ctxInc = enc_inc_ref_l1(left_mb, 0);
                        ctxInc += 2 * enc_inc_ref_l1(top_mb, 0);
                        aenc_decision(aenc, 30 + ctxInc, rawIdx0 ^ 1);

                        if (is_16x8)
                            ctxInc = enc_inc_ref_l1(left_mb, 1) + 2 * rawIdx0;
                        else
                            ctxInc = 2 * enc_inc_ref_l1(top_mb, 1) + rawIdx0;
                        aenc_decision(aenc, 30 + ctxInc, rawIdx1 ^ 1);
                    }
                    else
                    {
                        // 根据标准应先解析前向参考索引 (分区1前向)
                        int ctxInc;
                        if (is_16x8)
                            ctxInc = enc_inc_ref_l0(left_mb, 1);
                        else
                            ctxInc = 2 * enc_inc_ref_l0(top_mb, 1);
                        aenc_decision(aenc, 30 + ctxInc, rawIdx1 ^ 1);

                        ctxInc = enc_inc_ref_l1(left_mb, 0);
                        ctxInc += 2 * enc_inc_ref_l1(top_mb, 0);
                        aenc_decision(aenc, 30 + ctxInc, rawIdx0 ^ 1);
                    }
                }
            }
            else
            {
                // VLC: 每个rawIdx写1位, 顺序: idx0(前向优先), idx1
                // 与解码器 dec_macroblock_B16x8/B8x16 的 idx 公式一致:
                //   idx = (predFlag0&1) < (predFlag1&1)  (比较表达式, 0/1)
                int idx0_v = ((predFlag0 & 1) < (predFlag1 & 1));
                int idx1_v = idx0_v ^ 1;
                bits_writer_write1(bw, (uint8_t)(idx0_v == 0 ? rawIdx0 : rawIdx1));
                bits_writer_write1(bw, (uint8_t)(idx1_v == 0 ? rawIdx0 : rawIdx1));
            }
        }

        //==== 编码 MVD ====
        // idx0 = 前向优先 (前向预测的分区先编码)
        // 与解码器 dec_macroblock_B16x8/B8x16 的 idx 公式一致:
        //   idx = (predFlag0&1) < (predFlag1&1)  (比较表达式, 0/1)
        int idx0 = ((predFlag0 & 1) < (predFlag1 & 1));
        int idx1 = idx0 ^ 1;

        // MVD 上下文重置 (与解码器一致: 左侧不是同方向预测时重置)
        // B_16x8: 两个分区用 mvd_abs[idx0]/mvd_abs[idx1] 独立槽, 重置检查用 left ref_idxs[idx0]/[idx1]
        // B_8x16: 两次 mvd 共用 mvd_abs[0] 槽 (解码器 mvd_a[0]), 中间按方向组合重置
        if (aec)
        {
            if (is_16x8)
            {
                // B_16x8: 与解码器 dec_macroblock_B16x8_AEC 一致
                int pf0 = (idx0 == 0) ? predFlag0 : predFlag1;
                int pf1 = (idx1 == 0) ? predFlag0 : predFlag1;
                if (pf0 & B_PRED_FWD)
                {
                    if (left_mb->ref_idxs[idx0][0] < 0)
                    {
                        ctx->mvd_abs[idx0][0] = 0;
                        ctx->mvd_abs[idx0][1] = 0;
                    }
                }
                else
                {
                    if (left_mb->ref_idxs[idx0][0] >= 0 || left_mb->ref_idxs[idx0][1] < 0)
                    {
                        ctx->mvd_abs[idx0][0] = 0;
                        ctx->mvd_abs[idx0][1] = 0;
                    }
                }
                if (pf1 & B_PRED_FWD)
                {
                    if (left_mb->ref_idxs[idx1][0] < 0)
                    {
                        ctx->mvd_abs[idx1][0] = 0;
                        ctx->mvd_abs[idx1][1] = 0;
                    }
                }
                else
                {
                    if (left_mb->ref_idxs[idx1][0] >= 0 || left_mb->ref_idxs[idx1][1] < 0)
                    {
                        ctx->mvd_abs[idx1][0] = 0;
                        ctx->mvd_abs[idx1][1] = 0;
                    }
                }
            }
            else if (predFlag0 & B_PRED_FWD)
            {
                // B_8x16 情况A: 分区0 前向 (或 SYM), 两次 mvd 共用 mvd_abs[0]
                // 与解码器一致: if (left ref_idxs[0][0] < 0) mvd_a[0] = 0
                if (left_mb->ref_idxs[0][0] < 0)
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
            }
            else if (predFlag1 == B_PRED_BCK)
            {
                // B_8x16 情况B: 两个分区都后向
                if (left_mb->ref_idxs[0][0] >= 0 || left_mb->ref_idxs[0][1] < 0)
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
            }
            // 情况C (分区0 后向、分区1 前向): tmpMvdA 在写入时处理
        }
        else
        {
            // VLC: 分区 idx0 的重置不影响 VLC 编码 (mvd 无上下文), 无需处理
        }

        // 计算 MVP 和 MVD
        mv_t cur_mvs_arr[4][2];
        int cur_refs_arr[4][2];
        memset(cur_mvs_arr, 0, sizeof(cur_mvs_arr));
        for (int d = 0; d < 2; d++)
        {
            cur_refs_arr[0][d] = -1;
            cur_refs_arr[1][d] = -1;
        }
        cur_refs_arr[0][dir0] = ref_idx0;
        cur_refs_arr[1][dir1] = ref_idx1;

        // 分区0 MVP
        mv_t mvp0 = compute_mvp_b_partition(ctx, part_type, 0, dir0, ref_idx0, cur_mvs_arr, cur_refs_arr);
        int mvd0_x = part_mv[0][dir0].x - mvp0.x;
        int mvd0_y = part_mv[0][dir0].y - mvp0.y;
        cur_mvs_arr[0][dir0] = part_mv[0][dir0];

        // 分区0 为 SYM: 若分区1 使用后向方向, 填充其 dir1 方向的后向 MV/ref_idx,
        // 供分区1 的 MVP 计算使用 (与解码器 mc_block_b_16x8 一致:
        //   ref_idxs[1] = ref_idxs[0] ^ back_idx_xor, mv = sym_mv_scale)
        // 注意: dir1 == dir0 时 (双 SYM/FWD) 分区1 使用前向 MV, 无需填充
        if (predFlag0 == B_PRED_SYM && dir1 != dir0)
        {
            cur_mvs_arr[0][dir1] = sym_mv_scale(part_mv[0][dir0], ctx->back_mv_scale[ref_idx0]);
            cur_refs_arr[0][dir1] = ref_idx0 ^ ctx->back_idx_xor;
        }

        // 分区1 MVP
        mv_t mvp1 = compute_mvp_b_partition(ctx, part_type, 1, dir1, ref_idx1, cur_mvs_arr, cur_refs_arr);
        int mvd1_x = part_mv[1][dir1].x - mvp1.x;
        int mvd1_y = part_mv[1][dir1].y - mvp1.y;
        cur_mvs_arr[1][dir1] = part_mv[1][dir1];

        // 按 idx0, idx1 顺序编码 MVD (FWD 优先, 与解码器一致)
        int mvd_x0 = (idx0 == 0) ? mvd0_x : mvd1_x;
        int mvd_y0 = (idx0 == 0) ? mvd0_y : mvd1_y;
        int mvd_x1 = (idx1 == 0) ? mvd0_x : mvd1_x;
        int mvd_y1 = (idx1 == 0) ? mvd0_y : mvd1_y;

        if (aec)
        {
            if (is_16x8)
            {
                // B_16x8: 与解码器 dec_macroblock_B16x8_AEC 一致:
                //   dec_mvd(mv_diff[idx0], mvd_a[idx0]); dec_mvd(mv_diff[idx1], mvd_a[idx1]);
                write_mvd_aec(aenc, mvd_x0, mvd_y0, ctx->mvd_abs[idx0]);
                write_mvd_aec(aenc, mvd_x1, mvd_y1, ctx->mvd_abs[idx1]);
            }
            else if (predFlag0 & B_PRED_FWD)
            {
                // B_8x16 情况A: 与解码器 dec_macroblock_B8x16_AEC 一致:
                //   dec_mvd(mv_diff[0], mvd_a[0]);
                //   if (predFlags[1] == PRED_BCK) mvd_a[0] = 0;
                //   dec_mvd(mv_diff[1], mvd_a[0]);
                write_mvd_aec(aenc, mvd_x0, mvd_y0, ctx->mvd_abs[0]);
                if (predFlag1 == B_PRED_BCK)
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x1, mvd_y1, ctx->mvd_abs[0]);
            }
            else if (predFlag1 == B_PRED_BCK)
            {
                // B_8x16 情况B (双后向): 两次 mvd 共用 mvd_abs[0]
                write_mvd_aec(aenc, mvd_x0, mvd_y0, ctx->mvd_abs[0]);
                write_mvd_aec(aenc, mvd_x1, mvd_y1, ctx->mvd_abs[0]);
            }
            else
            {
                // B_8x16 情况C (分区0 后向、分区1 前向): 与解码器一致:
                //   tmpMvdA = (左是后向预测) ? mvd_a[0] : 0;
                //   mvd_a[0] = 0;
                //   dec_mvd(mv_diff[1](前向), mvd_a[0]);   // 前向先解析
                //   dec_mvd(mv_diff[0](后向), tmpMvdA);
                int16_t tmpMvdA[2] = { 0, 0 };
                if (left_mb->ref_idxs[0][0] < 0 && left_mb->ref_idxs[0][1] >= 0)
                {
                    tmpMvdA[0] = ctx->mvd_abs[0][0];
                    tmpMvdA[1] = ctx->mvd_abs[0][1];
                }
                ctx->mvd_abs[0][0] = 0;
                ctx->mvd_abs[0][1] = 0;
                write_mvd_aec(aenc, mvd_x0, mvd_y0, ctx->mvd_abs[0]);   // 前向 (分区1)
                write_mvd_aec(aenc, mvd_x1, mvd_y1, tmpMvdA);            // 后向 (分区0)
            }
            // 后置复制: 仅 B_8x16 需要 (与解码器 dec_macroblock_b8x16_aec L1092 一致)
            // B_16x8 使用 mvd_abs[idx0]/mvd_abs[idx1] 独立槽, 不做后置复制
            if (!is_16x8)
            {
                ctx->mvd_abs[1][0] = ctx->mvd_abs[0][0];
                ctx->mvd_abs[1][1] = ctx->mvd_abs[0][1];
            }
        }
        else
        {
            write_mvd_vlc(bw, mvd_x0, mvd_y0);
            write_mvd_vlc(bw, mvd_x1, mvd_y1);
        }

        //==== 写入 wp_flag ====
        if (ctx->slice_wp_flag && ctx->mb_wp_flag)
        {
            mb->wp_flag = 1;
            if (aec)
                aenc_decision(aenc, 190, mb->wp_flag);
            else
                bits_writer_write_u(bw, mb->wp_flag, 1);
        }
        else
        {
            mb->wp_flag = ctx->slice_wp_flag;
        }

        //==== 生成预测 (luma 16x16 + chroma 8x8) ====
        uint8_t pred_luma[256] __attribute__((aligned(16))), pred_cb[64], pred_cr[64];
        memset(pred_luma, 0, sizeof(pred_luma));
        memset(pred_cb, 0, sizeof(pred_cb));
        memset(pred_cr, 0, sizeof(pred_cr));

        // 为每个分区生成预测 (每分区含2个8x8子块)
        for (int part = 0; part < 2; part++)
        {
            int pf = (part == 0) ? predFlag0 : predFlag1;
            mv_t fwd_mv, bwd_mv;
            fwd_mv.x = fwd_mv.y = bwd_mv.x = bwd_mv.y = 0;

            if (pf == B_PRED_FWD || pf == B_PRED_SYM)
                fwd_mv = part_mv[part][0];   // 前向 MV
            if (pf == B_PRED_BCK)
                bwd_mv = part_mv[part][1];   // 后向 MV
            if (pf == B_PRED_SYM)
                bwd_mv = sym_mv_scale(fwd_mv, ctx->back_mv_scale[0]);

            // 分区包含的两个8x8子块索引
            int blks[2];
            if (is_16x8) { blks[0] = part * 2; blks[1] = part * 2 + 1; }
            else         { blks[0] = part;     blks[1] = part + 2; }

            for (int bi = 0; bi < 2; bi++)
            {
                int blk = blks[bi];
                uint8_t luma8[64], cb4[16], cr4[16];

                if (pf == B_PRED_FWD)
                {
                    mc_predict_8x8(ctx, 0, blk, fwd_mv, luma8, cb4, cr4);
                }
                else if (pf == B_PRED_BCK)
                {
                    mc_predict_8x8(ctx, 1, blk, bwd_mv, luma8, cb4, cr4);
                }
                else // B_PRED_SYM
                {
                    int bwd_ref_sym = (ctx->frame_coding == 0) ? 3 : 1;
                    uint8_t lf[64], cf[16], rf[16];
                    uint8_t lb[64], cb_b[16], rb[16];
                    mc_predict_8x8(ctx, 0, blk, fwd_mv, lf, cf, rf);
                    mc_predict_8x8(ctx, bwd_ref_sym, blk, bwd_mv, lb, cb_b, rb);
                    for (int i = 0; i < 64; i++) luma8[i] = (uint8_t)((lf[i] + lb[i] + 1) >> 1);
                    for (int i = 0; i < 16; i++) { cb4[i] = (uint8_t)((cf[i] + cb_b[i] + 1) >> 1); cr4[i] = (uint8_t)((rf[i] + rb[i] + 1) >> 1); }
                }

                // 拷贝到完整 MB 缓冲区
                int bx = (blk & 1) * 8;
                int by = (blk & 2) * 4;
                int cx = (blk & 1) * 4;
                int cy = (blk & 2) * 2;
                for (int j = 0; j < 8; j++)
                    memcpy(pred_luma + (by + j) * 16 + bx, luma8 + j * 8, 8);
                for (int j = 0; j < 4; j++)
                {
                    memcpy(pred_cb + (cy + j) * 8 + cx, cb4 + j * 4, 4);
                    memcpy(pred_cr + (cy + j) * 8 + cx, cr4 + j * 4, 4);
                }
            }
        }

        // 应用加权预测
        if (mb->wp_flag && ctx->slice_wp_flag)
        {
            int ref_idx = (predFlag0 == B_PRED_BCK) ? 1 : 0;
            int scale  = ctx->wp_luma_scale[ref_idx];
            int delta  = ctx->wp_luma_delta[ref_idx];
            int cscale = ctx->wp_chroma_scale[ref_idx];
            int cdelta = ctx->wp_chroma_delta[ref_idx];
            ctx->dsp->weight_pred_16xN(pred_luma, 16, scale, delta, 16);
            ctx->dsp->weight_pred_8xN(pred_cb, 8, cscale, cdelta, 8);
            ctx->dsp->weight_pred_8xN(pred_cr, 8, cscale, cdelta, 8);
        }

        //==== 计算色度 CBP ====
        enc_frame* curr_bs = ctx->curr;
        int sm_bs = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
        const int l_stride_bs = curr_bs->strides[0] * sm_bs;
        const int c_stride_bs = curr_bs->strides[1] * sm_bs;
        int l_off_bs = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
        int c_off_bs = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
        uint8_t* dst_luma_bs = curr_bs->planes[0] + l_off_bs + (ctx->mb_y * l_stride_bs + ctx->mb_x) * 16;
        uint8_t* dst_cb_bs = curr_bs->planes[1] + c_off_bs + (ctx->mb_y * c_stride_bs + ctx->mb_x) * 8;
        uint8_t* dst_cr_bs = curr_bs->planes[2] + c_off_bs + (ctx->mb_y * c_stride_bs + ctx->mb_x) * 8;

        //==== 量化 + 重建全部 6 块 (CBP 判定后移) ====
        int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
        if (quant_qp < 0) quant_qp = 0;
        if (quant_qp > 63) quant_qp = 63;
        int cb_quant_qp = g_chroma_qp[quant_qp];

        int actual_cbp = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            uint8_t* bd = dst_luma_bs;
            const uint8_t* bp = pred_luma;
            if (blk & 1) { bd += 8; bp += 8; }
            if (blk & 2) { bd += 8 * l_stride_bs; bp += 8 * 16; }
            if (quantize_recon_block(ctx, bd, l_stride_bs, bp, 16, bd, l_stride_bs,
                                     quant_qp, 0, 0, mb->luma_coeff[blk]))
                actual_cbp |= (1 << blk);
        }
        if (quantize_recon_block(ctx, dst_cb_bs, c_stride_bs, pred_cb, 8, dst_cb_bs, c_stride_bs,
                                 cb_quant_qp, 0, 1, mb->cb_coeff))
            actual_cbp |= (1 << 4);
        if (quantize_recon_block(ctx, dst_cr_bs, c_stride_bs, pred_cr, 8, dst_cr_bs, c_stride_bs,
                                 cb_quant_qp, 0, 1, mb->cr_coeff))
            actual_cbp |= (1 << 5);
        mb->cbp = (uint8_t)actual_cbp;

        //==== CBP ====
        int cbp = mb->cbp;
        if (aec)
            write_cbp_aec(aenc, cbp, left_mb->cbp, top_mb->cbp);
        else
            write_cbp_vlc(bw, cbp, 0);

        //==== qp_delta ====
        if (cbp != 0 && !ctx->fixed_qp)
        {
            int qp_delta = mb->qp - ctx->cur_qp;
            int new_qp = ctx->cur_qp + qp_delta;
            if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
            if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
            mb->qp = new_qp;
            if (aec)
                write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
            else
                write_qp_delta_vlc(bw, qp_delta);
            ctx->cur_qp = new_qp;
            ctx->prev_qp_delta = qp_delta;
        }
        else
        {
            mb->qp = ctx->cur_qp;
            ctx->prev_qp_delta = 0;
        }

        //==== 写系数语法 (量化+重建已完成) ====
        for (int blk = 0; blk < 4; blk++)
        {
            if ((cbp >> blk) & 1)
                write_coeff_block(ctx, mb->luma_coeff[blk], 0, 0, aec ? 58 : 0);
        }
        if ((cbp >> 4) & 1)
            write_coeff_block(ctx, mb->cb_coeff, 0, 1, aec ? 124 : 0);
        if ((cbp >> 5) & 1)
            write_coeff_block(ctx, mb->cr_coeff, 0, 1, aec ? 124 : 0);

        //==== 上下文更新 (与解码器 dec_macroblock_B16x8/B8x16_AEC 一致) ====
        // 构建完整 ref_idxs[2][2] 和 curMvs[2][2]
        int8_t enc_refs[2][2];
        mv_t enc_mvs_arr[2][2];
        memset(enc_refs, -1, sizeof(enc_refs));
        memset(enc_mvs_arr, 0, sizeof(enc_mvs_arr));

        enc_refs[0][dir0] = (int8_t)ref_idx0;
        enc_mvs_arr[0][dir0] = part_mv[0][dir0];
        enc_refs[1][dir1] = (int8_t)ref_idx1;
        enc_mvs_arr[1][dir1] = part_mv[1][dir1];

        // SYM 模式: 后向 ref_idx = 前向 ref_idx ^ back_idx_xor, 后向 MV = sym_mv_scale
        if (predFlag0 == B_PRED_SYM)
        {
            enc_refs[0][dir0 ^ 1] = (int8_t)(ref_idx0 ^ ctx->back_idx_xor);
            enc_mvs_arr[0][dir0 ^ 1] = sym_mv_scale(part_mv[0][dir0], ctx->back_mv_scale[0]);
        }
        if (predFlag1 == B_PRED_SYM)
        {
            enc_refs[1][dir1 ^ 1] = (int8_t)(ref_idx1 ^ ctx->back_idx_xor);
            enc_mvs_arr[1][dir1 ^ 1] = sym_mv_scale(part_mv[1][dir1], ctx->back_mv_scale[0]);
        }

        // 存储分区级 ref_idx/MV 供环路滤波 BS 计算
        // (与解码器 dec_macroblock_B16x8/B8x16 存储到 cur_mb->ref_idxs/mvs 一致)
        for (int p = 0; p < 2; p++)
        {
            mb->ref_idx[0][p] = enc_refs[p][0];
            mb->ref_idx[1][p] = enc_refs[p][1];
            mb->mvs[0][p] = enc_mvs_arr[p][0];
            mb->mvs[1][p] = enc_mvs_arr[p][1];
        }

        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 0;
        cur_mb->cbp = (uint8_t)cbp;
        cur_mb->not_bd8x8[0] = 1;
        cur_mb->not_bd8x8[1] = 1;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;

        if (is_16x8)
        {
            // B_16x8: cur_mb 使用 block1 (分区1)
            cur_mb->ref_idxs[0][0] = enc_refs[1][0];
            cur_mb->ref_idxs[0][1] = enc_refs[1][1];
            cur_mb->ref_idxs[1][0] = enc_refs[1][0];
            cur_mb->ref_idxs[1][1] = enc_refs[1][1];
            cur_mb->mvs[0][0] = enc_mvs_arr[1][0];
            cur_mb->mvs[0][1] = enc_mvs_arr[1][1];
            cur_mb->mvs[1][0] = enc_mvs_arr[1][0];
            cur_mb->mvs[1][1] = enc_mvs_arr[1][1];

            // left_mb 使用 block0 和 block1
            left_mb->ref_idxs[0][0] = enc_refs[0][0];
            left_mb->ref_idxs[0][1] = enc_refs[0][1];
            left_mb->ref_idxs[1][0] = enc_refs[1][0];
            left_mb->ref_idxs[1][1] = enc_refs[1][1];
            left_mb->mvs[0][0] = enc_mvs_arr[0][0];
            left_mb->mvs[0][1] = enc_mvs_arr[0][1];
            left_mb->mvs[1][0] = enc_mvs_arr[1][0];
            left_mb->mvs[1][1] = enc_mvs_arr[1][1];
        }
        else
        {
            // B_8x16: cur_mb 使用 block0 和 block1 (左右)
            cur_mb->ref_idxs[0][0] = enc_refs[0][0];
            cur_mb->ref_idxs[0][1] = enc_refs[0][1];
            cur_mb->ref_idxs[1][0] = enc_refs[1][0];
            cur_mb->ref_idxs[1][1] = enc_refs[1][1];
            cur_mb->mvs[0][0] = enc_mvs_arr[0][0];
            cur_mb->mvs[0][1] = enc_mvs_arr[0][1];
            cur_mb->mvs[1][0] = enc_mvs_arr[1][0];
            cur_mb->mvs[1][1] = enc_mvs_arr[1][1];

            // left_mb 使用 block1 (右侧分区)
            left_mb->ref_idxs[0][0] = enc_refs[1][0];
            left_mb->ref_idxs[0][1] = enc_refs[1][1];
            left_mb->ref_idxs[1][0] = enc_refs[1][0];
            left_mb->ref_idxs[1][1] = enc_refs[1][1];
            left_mb->mvs[0][0] = enc_mvs_arr[1][0];
            left_mb->mvs[0][1] = enc_mvs_arr[1][1];
            left_mb->mvs[1][0] = enc_mvs_arr[1][0];
            left_mb->mvs[1][1] = enc_mvs_arr[1][1];
        }

        left_mb->avail = 1;
        left_mb->c_ip_flag = 0;
        left_mb->skip_flag = 0;
        left_mb->cbp = (uint8_t)cbp;
        left_mb->not_bd8x8[0] = 1;
        left_mb->not_bd8x8[1] = 1;
        left_mb->cur_qp = (int8_t)ctx->cur_qp;
        left_mb->ip_mode[0] = -1;
        left_mb->ip_mode[1] = -1;

        return 0;
    }

    //==================================================================
    // B_8x8 (mb_type_idx=23)
    // 与解码器 dec_macroblock_B8x8_AEC 一致
    //==================================================================
    if (b_mb_type == B_MB_8x8)
    {
        // 从 b_pred_flags 获取4个子块预测方向
        int predFlags[4];
        predFlags[0] = mb->b_pred_flags[0];
        predFlags[1] = mb->b_pred_flags[1];
        predFlags[2] = mb->b_pred_flags[2];
        predFlags[3] = mb->b_pred_flags[3];
        mb->b_pred_flag = predFlags[0];

        // 获取每个子块的 MV
        int dirs[4];
        mv_t blk_mv[4][2];
        memset(blk_mv, 0, sizeof(blk_mv));
        for (int i = 0; i < 4; i++)
        {
            dirs[i] = (predFlags[i] & 1) ^ 1;  // 0=前向, 1=后向
            if (predFlags[i] == B_PRED_FWD || predFlags[i] == B_PRED_SYM)
                blk_mv[i][0] = mb->mvs[0][i];   // 前向 MV
            if (predFlags[i] == B_PRED_BCK)
                blk_mv[i][1] = mb->mvs[1][i];   // 后向 MV
        }

        // 参考帧索引 (单参考, rawIdx=0)
        int rawIdxs[4] = { 0, 0, 0, 0 };
        int ref_idxs_enc[4][2];
        memset(ref_idxs_enc, -1, sizeof(ref_idxs_enc));
        for (int i = 0; i < 4; i++)
            ref_idxs_enc[i][dirs[i]] = (rawIdxs[i] << 1) | dirs[i];

        // DIRECT 子块: 填充 colocated 时间缩放的 ref_idx/MV (与解码器 mc_b_direct_8x8 一致)
        for (int i = 0; i < 4; i++)
        {
            if (predFlags[i] == 0)
            {
                int8_t bd_refs[2];
                mv_t bd_mvs[2];
                get_bd_mv(ctx, i, bd_refs, bd_mvs);
                ref_idxs_enc[i][0] = bd_refs[0];
                ref_idxs_enc[i][1] = bd_refs[1];
                blk_mv[i][0] = bd_mvs[0];
                blk_mv[i][1] = bd_mvs[1];
            }
        }

        // SYM 子块: 补填后向 ref_idx/MV (与解码器 mc_block_b_8x8 一致)
        for (int i = 0; i < 4; i++)
        {
            if (predFlags[i] == B_PRED_SYM)
            {
                ref_idxs_enc[i][dirs[i] ^ 1] = ref_idxs_enc[i][dirs[i]] ^ ctx->back_idx_xor;
                blk_mv[i][dirs[i] ^ 1] = sym_mv_scale(blk_mv[i][dirs[i]], ctx->back_mv_scale[0]);
            }
        }

        // 存储子块级 ref_idx/MV 供环路滤波 BS 计算
        // (与解码器 dec_macroblock_B8x8 存储到 cur_mb->ref_idxs/mvs 一致)
        for (int i = 0; i < 4; i++)
        {
            mb->ref_idx[0][i] = ref_idxs_enc[i][0];
            mb->ref_idx[1][i] = ref_idxs_enc[i][1];
            mb->mvs[0][i] = blk_mv[i][0];
            mb->mvs[1][i] = blk_mv[i][1];
        }

        //==== 编码 mb_part_type (仅 B_8x8) ====
        // AEC: decision(19) + decision(20+x), x=decision(19)
        // VLC: 8位打包, 每子块2位
        if (aec)
        {
            for (int i = 0; i < 4; i++)
            {
                int pt = predFlags[i];  // 0=Direct, 1=FWD, 2=BCK, 3=SYM
                int x = pt >> 1;        // 0 or 1
                aenc_decision(aenc, 19, x);
                aenc_decision(aenc, 20 + x, pt & 1);
            }
        }
        else
        {
            // VLC: 8位打包 (partType[0]<<6 | partType[1]<<4 | partType[2]<<2 | partType[3])
            uint8_t tmp = 0;
            for (int i = 0; i < 4; i++)
                tmp |= (uint8_t)(predFlags[i] << (6 - i * 2));
            bits_writer_write_u(bw, tmp, 8);
        }

        //==== 编码参考帧索引 ====
        if (ctx->pic_ref_flag == 0)
        {
            // 先编码所有前向参考, 再编码所有后向参考 (与解码器一致)
            if (aec)
            {
                // 前向参考
                if (predFlags[0] & B_PRED_FWD)
                {
                    int ctxInc = enc_inc_ref_l0(left_mb, 0);
                    ctxInc += 2 * enc_inc_ref_l0(top_mb, 0);
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[0] ^ 1);
                }
                if (predFlags[1] & B_PRED_FWD)
                {
                    int ctxInc = rawIdxs[0] + 2 * enc_inc_ref_l0(top_mb, 1);
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[1] ^ 1);
                }
                if (predFlags[2] & B_PRED_FWD)
                {
                    int ctxInc = enc_inc_ref_l0(left_mb, 1) + 2 * rawIdxs[0];
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[2] ^ 1);
                }
                if (predFlags[3] & B_PRED_FWD)
                {
                    int ctxInc = rawIdxs[2] + 2 * rawIdxs[1];
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[3] ^ 1);
                }
                // 后向参考
                if (predFlags[0] == B_PRED_BCK)
                {
                    int ctxInc = enc_inc_ref_l1(left_mb, 0);
                    ctxInc += 2 * enc_inc_ref_l1(top_mb, 0);
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[0] ^ 1);
                }
                if (predFlags[1] == B_PRED_BCK)
                {
                    int ctxInc = (predFlags[0] == B_PRED_BCK) ? rawIdxs[0] : 0;
                    ctxInc += 2 * enc_inc_ref_l1(top_mb, 1);
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[1] ^ 1);
                }
                if (predFlags[2] == B_PRED_BCK)
                {
                    int ctxInc = enc_inc_ref_l1(left_mb, 1);
                    if (predFlags[0] == B_PRED_BCK)
                        ctxInc += 2 * rawIdxs[0];
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[2] ^ 1);
                }
                if (predFlags[3] == B_PRED_BCK)
                {
                    int ctxInc = (predFlags[2] == B_PRED_BCK) ? rawIdxs[2] : 0;
                    if (predFlags[1] == B_PRED_BCK)
                        ctxInc += 2 * rawIdxs[1];
                    aenc_decision(aenc, 30 + ctxInc, rawIdxs[3] ^ 1);
                }
            }
            else
            {
                // VLC: 先所有前向, 再所有后向, 每个1位
                for (int i = 0; i < 4; i++)
                    if (predFlags[i] & B_PRED_FWD)
                        bits_writer_write1(bw, (uint8_t)rawIdxs[i]);
                for (int i = 0; i < 4; i++)
                    if (predFlags[i] == B_PRED_BCK)
                        bits_writer_write1(bw, (uint8_t)rawIdxs[i]);
            }
        }

        //==== 编码 MVD ====
        // 保存 mvd_a 副本 (用于后向MVD的上下文)
        int16_t tmp_mvd_a[2][2];
        tmp_mvd_a[0][0] = ctx->mvd_abs[0][0];
        tmp_mvd_a[0][1] = ctx->mvd_abs[0][1];
        tmp_mvd_a[1][0] = ctx->mvd_abs[1][0];
        tmp_mvd_a[1][1] = ctx->mvd_abs[1][1];

        // 计算所有子块的 MVP 和 MVD
        mv_t cur_mvs_8x8[4][2];
        memset(cur_mvs_8x8, 0, sizeof(cur_mvs_8x8));
        int cur_refs_8x8[4][2];
        for (int i = 0; i < 4; i++)
        {
            cur_refs_8x8[i][0] = -1;
            cur_refs_8x8[i][1] = -1;
            cur_refs_8x8[i][dirs[i]] = ref_idxs_enc[i][dirs[i]];
        }

        int mvd_x[4], mvd_y[4];
        for (int i = 0; i < 4; i++)
        {
            if (predFlags[i] != 0)  // 非 Direct
            {
                mv_t mvp = compute_mvp_b_partition(ctx, 4, i, dirs[i], cur_refs_8x8[i][dirs[i]], cur_mvs_8x8, cur_refs_8x8);
                mvd_x[i] = blk_mv[i][dirs[i]].x - mvp.x;
                mvd_y[i] = blk_mv[i][dirs[i]].y - mvp.y;
                cur_mvs_8x8[i][dirs[i]] = blk_mv[i][dirs[i]];
                // SYM 块: 填充其 dir^1 方向的后向 MV/ref_idx, 供后续子块 MVP 计算
                // (与解码器 mc_block_b_8x8 一致: ref_idxs[1] = ref_idxs[0] ^ back_idx_xor)
                if (predFlags[i] == B_PRED_SYM)
                {
                    cur_mvs_8x8[i][dirs[i] ^ 1] =
                        sym_mv_scale(blk_mv[i][dirs[i]], ctx->back_mv_scale[cur_refs_8x8[i][dirs[i]]]);
                    cur_refs_8x8[i][dirs[i] ^ 1] = cur_refs_8x8[i][dirs[i]] ^ ctx->back_idx_xor;
                }
            }
            else
            {
                mvd_x[i] = 0;
                mvd_y[i] = 0;
            }
        }

        // 前向 MVD
        if (aec)
        {
            // block 0 前向
            if (predFlags[0] & B_PRED_FWD)
            {
                if (left_mb->ref_idxs[0][0] < 0)
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[0], mvd_y[0], ctx->mvd_abs[0]);
            }
            // block 1 前向
            if (predFlags[1] & B_PRED_FWD)
            {
                if (!(predFlags[0] & B_PRED_FWD))
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[1], mvd_y[1], ctx->mvd_abs[0]);
            }
            // block 2 前向
            if (predFlags[2] & B_PRED_FWD)
            {
                if (left_mb->ref_idxs[1][0] < 0)
                {
                    ctx->mvd_abs[1][0] = 0;
                    ctx->mvd_abs[1][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[2], mvd_y[2], ctx->mvd_abs[1]);
            }
            // block 3 前向
            if (predFlags[3] & B_PRED_FWD)
            {
                if (!(predFlags[2] & B_PRED_FWD))
                {
                    ctx->mvd_abs[1][0] = 0;
                    ctx->mvd_abs[1][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[3], mvd_y[3], ctx->mvd_abs[1]);
            }

            // 后向 MVD
            // block 0 后向
            if (predFlags[0] == B_PRED_BCK)
            {
                if (!(left_mb->avail && left_mb->ref_idxs[0][0] < 0 && left_mb->ref_idxs[0][1] >= 0))
                {
                    tmp_mvd_a[0][0] = 0;
                    tmp_mvd_a[0][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[0], mvd_y[0], tmp_mvd_a[0]);
            }
            // block 1 后向
            if (predFlags[1] == B_PRED_BCK)
            {
                if (predFlags[0] == B_PRED_BCK)
                {
                    ctx->mvd_abs[0][0] = tmp_mvd_a[0][0];
                    ctx->mvd_abs[0][1] = tmp_mvd_a[0][1];
                }
                else
                {
                    ctx->mvd_abs[0][0] = 0;
                    ctx->mvd_abs[0][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[1], mvd_y[1], ctx->mvd_abs[0]);
            }
            // block 2 后向
            if (predFlags[2] == B_PRED_BCK)
            {
                if (!(left_mb->avail && left_mb->ref_idxs[1][0] < 0 && left_mb->ref_idxs[1][1] >= 0))
                {
                    tmp_mvd_a[1][0] = 0;
                    tmp_mvd_a[1][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[2], mvd_y[2], tmp_mvd_a[1]);
            }
            // block 3 后向
            if (predFlags[3] == B_PRED_BCK)
            {
                if (predFlags[2] == B_PRED_BCK)
                {
                    ctx->mvd_abs[1][0] = tmp_mvd_a[1][0];
                    ctx->mvd_abs[1][1] = tmp_mvd_a[1][1];
                }
                else
                {
                    ctx->mvd_abs[1][0] = 0;
                    ctx->mvd_abs[1][1] = 0;
                }
                write_mvd_aec(aenc, mvd_x[3], mvd_y[3], ctx->mvd_abs[1]);
            }
        }
        else
        {
            // VLC: 先所有前向, 再所有后向
            for (int i = 0; i < 4; i++)
                if (predFlags[i] & B_PRED_FWD)
                    write_mvd_vlc(bw, mvd_x[i], mvd_y[i]);
            for (int i = 0; i < 4; i++)
                if (predFlags[i] == B_PRED_BCK)
                    write_mvd_vlc(bw, mvd_x[i], mvd_y[i]);
        }

        //==== 写入 wp_flag ====
        if (ctx->slice_wp_flag && ctx->mb_wp_flag)
        {
            mb->wp_flag = 1;
            if (aec)
                aenc_decision(aenc, 190, mb->wp_flag);
            else
                bits_writer_write_u(bw, mb->wp_flag, 1);
        }
        else
        {
            mb->wp_flag = ctx->slice_wp_flag;
        }

        //==== 生成预测 (4个8x8子块) ====
        uint8_t pred_luma[256] __attribute__((aligned(16))), pred_cb[64], pred_cr[64];
        memset(pred_luma, 0, sizeof(pred_luma));
        memset(pred_cb, 0, sizeof(pred_cb));
        memset(pred_cr, 0, sizeof(pred_cr));

        for (int blk = 0; blk < 4; blk++)
        {
            int pf = predFlags[blk];
            mv_t fwd_mv = blk_mv[blk][0], bwd_mv = blk_mv[blk][1];
            if (pf == B_PRED_SYM)
                bwd_mv = sym_mv_scale(fwd_mv, ctx->back_mv_scale[0]);
            gen_b_block_pred_8x8(ctx, blk, pf, fwd_mv, bwd_mv, pred_luma, pred_cb, pred_cr);
        }

        // 应用加权预测
        if (mb->wp_flag && ctx->slice_wp_flag)
        {
            int ref_idx = (predFlags[0] == B_PRED_BCK) ? 1 : 0;
            int scale  = ctx->wp_luma_scale[ref_idx];
            int delta  = ctx->wp_luma_delta[ref_idx];
            int cscale = ctx->wp_chroma_scale[ref_idx];
            int cdelta = ctx->wp_chroma_delta[ref_idx];
            ctx->dsp->weight_pred_16xN(pred_luma, 16, scale, delta, 16);
            ctx->dsp->weight_pred_8xN(pred_cb, 8, cscale, cdelta, 8);
            ctx->dsp->weight_pred_8xN(pred_cr, 8, cscale, cdelta, 8);
        }

        //==== 计算色度 CBP ====
        enc_frame* curr_b8 = ctx->curr;
        int sm_b8 = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
        const int l_stride_b8 = curr_b8->strides[0] * sm_b8;
        const int c_stride_b8 = curr_b8->strides[1] * sm_b8;
        int l_off_b8 = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
        int c_off_b8 = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
        uint8_t* dst_luma_b8 = curr_b8->planes[0] + l_off_b8 + (ctx->mb_y * l_stride_b8 + ctx->mb_x) * 16;
        uint8_t* dst_cb_b8 = curr_b8->planes[1] + c_off_b8 + (ctx->mb_y * c_stride_b8 + ctx->mb_x) * 8;
        uint8_t* dst_cr_b8 = curr_b8->planes[2] + c_off_b8 + (ctx->mb_y * c_stride_b8 + ctx->mb_x) * 8;

        //==== 量化 + 重建全部 6 块 (CBP 判定后移) ====
        int quant_qp = ctx->fixed_qp ? ctx->cur_qp : mb->qp;
        if (quant_qp < 0) quant_qp = 0;
        if (quant_qp > 63) quant_qp = 63;
        int cb_quant_qp = g_chroma_qp[quant_qp];

        int actual_cbp = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            uint8_t* bd = dst_luma_b8;
            const uint8_t* bp = pred_luma;
            if (blk & 1) { bd += 8; bp += 8; }
            if (blk & 2) { bd += 8 * l_stride_b8; bp += 8 * 16; }
            if (quantize_recon_block(ctx, bd, l_stride_b8, bp, 16, bd, l_stride_b8,
                                     quant_qp, 0, 0, mb->luma_coeff[blk]))
                actual_cbp |= (1 << blk);
        }
        if (quantize_recon_block(ctx, dst_cb_b8, c_stride_b8, pred_cb, 8, dst_cb_b8, c_stride_b8,
                                 cb_quant_qp, 0, 1, mb->cb_coeff))
            actual_cbp |= (1 << 4);
        if (quantize_recon_block(ctx, dst_cr_b8, c_stride_b8, pred_cr, 8, dst_cr_b8, c_stride_b8,
                                 cb_quant_qp, 0, 1, mb->cr_coeff))
            actual_cbp |= (1 << 5);
        mb->cbp = (uint8_t)actual_cbp;

        //==== CBP ====
        int cbp = mb->cbp;
        if (aec)
            write_cbp_aec(aenc, cbp, left_mb->cbp, top_mb->cbp);
        else
            write_cbp_vlc(bw, cbp, 0);

        //==== qp_delta ====
        if (cbp != 0 && !ctx->fixed_qp)
        {
            int qp_delta = mb->qp - ctx->cur_qp;
            int new_qp = ctx->cur_qp + qp_delta;
            if (new_qp < 0) { qp_delta = -ctx->cur_qp; new_qp = 0; }
            if (new_qp > 63) { qp_delta = 63 - ctx->cur_qp; new_qp = 63; }
            mb->qp = new_qp;
            if (aec)
                write_qp_delta_aec(aenc, qp_delta, ctx->prev_qp_delta);
            else
                write_qp_delta_vlc(bw, qp_delta);
            ctx->cur_qp = new_qp;
            ctx->prev_qp_delta = qp_delta;
        }
        else
        {
            mb->qp = ctx->cur_qp;
            ctx->prev_qp_delta = 0;
        }

        //==== 写系数语法 (量化+重建已完成) ====
        for (int blk = 0; blk < 4; blk++)
        {
            if ((cbp >> blk) & 1)
                write_coeff_block(ctx, mb->luma_coeff[blk], 0, 0, aec ? 58 : 0);
        }
        if ((cbp >> 4) & 1)
            write_coeff_block(ctx, mb->cb_coeff, 0, 1, aec ? 124 : 0);
        if ((cbp >> 5) & 1)
            write_coeff_block(ctx, mb->cr_coeff, 0, 1, aec ? 124 : 0);

        //==== 上下文更新 (与解码器 dec_macroblock_B8x8_AEC 一致) ====
        // 构建 ref_idxs[4][2] 和 curMvs[4][2]
        int8_t enc_refs_8x8[4][2];
        mv_t enc_mvs_8x8[4][2];
        memset(enc_refs_8x8, -1, sizeof(enc_refs_8x8));
        memset(enc_mvs_8x8, 0, sizeof(enc_mvs_8x8));

        for (int i = 0; i < 4; i++)
        {
            // 全部子块 (含 DIRECT) 拷贝两个方向的 ref_idx/MV。
            // DIRECT 子块已在上方用 get_bd_mv 填充 (与解码器存储一致);
            // FWD/BCK 未使用方向保持 -1/(0,0), SYM 已填 ref^back_idx_xor 与缩放 MV
            enc_refs_8x8[i][0] = (int8_t)ref_idxs_enc[i][0];
            enc_refs_8x8[i][1] = (int8_t)ref_idxs_enc[i][1];
            enc_mvs_8x8[i][0] = blk_mv[i][0];
            enc_mvs_8x8[i][1] = blk_mv[i][1];
        }

        cur_mb->avail = 1;
        cur_mb->c_ip_flag = 0;
        cur_mb->skip_flag = 0;
        cur_mb->cbp = (uint8_t)cbp;
        cur_mb->cur_qp = (int8_t)ctx->cur_qp;
        cur_mb->left_qp = left_mb->cur_qp;
        cur_mb->top_qp = top_mb->cur_qp;
        cur_mb->ip_mode[0] = -1;
        cur_mb->ip_mode[1] = -1;

        // not_bd8x8 设置 (与解码器一致)
        cur_mb->not_bd8x8[0] = (predFlags[2] != 0) ? 1 : 0;
        cur_mb->not_bd8x8[1] = (predFlags[3] != 0) ? 1 : 0;

        // DIRECT 子块的 mvd_abs 重置 (与解码器 dec_macroblock_b8x8_aec 一致)
        // block 1 DIRECT: mvd_a[0] = 0; block 3 DIRECT: mvd_a[1] = 0
        if (aec)
        {
            if (predFlags[1] == 0)
            {
                ctx->mvd_abs[0][0] = 0;
                ctx->mvd_abs[0][1] = 0;
            }
            if (predFlags[3] == 0)
            {
                ctx->mvd_abs[1][0] = 0;
                ctx->mvd_abs[1][1] = 0;
            }
        }

        // cur_mb 使用 block2 和 block3
        cur_mb->ref_idxs[0][0] = enc_refs_8x8[2][0];
        cur_mb->ref_idxs[0][1] = enc_refs_8x8[2][1];
        cur_mb->ref_idxs[1][0] = enc_refs_8x8[3][0];
        cur_mb->ref_idxs[1][1] = enc_refs_8x8[3][1];
        cur_mb->mvs[0][0] = enc_mvs_8x8[2][0];
        cur_mb->mvs[0][1] = enc_mvs_8x8[2][1];
        cur_mb->mvs[1][0] = enc_mvs_8x8[3][0];
        cur_mb->mvs[1][1] = enc_mvs_8x8[3][1];

        // left_mb 使用 block1 和 block3
        left_mb->avail = 1;
        left_mb->c_ip_flag = 0;
        left_mb->skip_flag = 0;
        left_mb->cbp = (uint8_t)cbp;
        left_mb->not_bd8x8[0] = (predFlags[1] != 0) ? 1 : 0;
        left_mb->not_bd8x8[1] = (predFlags[3] != 0) ? 1 : 0;
        left_mb->cur_qp = (int8_t)ctx->cur_qp;
        left_mb->ip_mode[0] = -1;
        left_mb->ip_mode[1] = -1;
        left_mb->ref_idxs[0][0] = enc_refs_8x8[1][0];
        left_mb->ref_idxs[0][1] = enc_refs_8x8[1][1];
        left_mb->ref_idxs[1][0] = enc_refs_8x8[3][0];
        left_mb->ref_idxs[1][1] = enc_refs_8x8[3][1];
        left_mb->mvs[0][0] = enc_mvs_8x8[1][0];
        left_mb->mvs[0][1] = enc_mvs_8x8[1][1];
        left_mb->mvs[1][0] = enc_mvs_8x8[3][0];
        left_mb->mvs[1][1] = enc_mvs_8x8[3][1];

        return 0;
    }

    return 0;
}


//======================================================================================================================

//======================================================================================================================
// 内部辅助: 对单个参考帧做运动补偿, 生成 16x16 亮度预测和 8x8 色度预测

//======================================================================================================================
static void mc_predict_16x16(mb_encode_ctx* ctx, int ref_idx,
                              uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr,
                              mv_t mv)
{
    int mvx = mv.x;
    int mvy = mv.y;

    // 场编码: ref_idx (0-3) 选择 ref_pad_field
    if (ctx->frame_coding == 0)
    {
        const uint8_t* rpad0 = ctx->ref_pad_field[ref_idx][0];
        const uint8_t* rpad1 = ctx->ref_pad_field[ref_idx][1];
        const uint8_t* rpad2 = ctx->ref_pad_field[ref_idx][2];
        int ref_l_stride = ctx->ref_pad_field_stride[ref_idx][0];
        int ref_c_stride = ctx->ref_pad_field_stride[ref_idx][1];
        int pic_w = ctx->curr->width;
        int pic_h = ctx->curr->height / 2;  // 场高度
        int cw = (pic_w + 1) / 2;
        int ch = (pic_h + 1) / 2;

        int int_x = (ctx->mb_x * 16) + (mvx >> 2);
        int int_y = (ctx->mb_y * 16) + (mvy >> 2);

        ctx->dsp->mc_luma_safe(pred_luma, 16, rpad0, ref_l_stride,
                     int_x, int_y, mvx, mvy, pic_w, pic_h, 16, 16);

        int cmvx = mvx;
        int cmvy = mvy;
        int c_int_x = (ctx->mb_x * 8) + (cmvx >> 3);
        int c_int_y = (ctx->mb_y * 8) + (cmvy >> 3);

        ctx->dsp->mc_chroma_safe(pred_cb, 8, rpad1, ref_c_stride,
                       c_int_x, c_int_y, cmvx, cmvy, cw, ch, 8, 8);
        ctx->dsp->mc_chroma_safe(pred_cr, 8, rpad2, ref_c_stride,
                       c_int_x, c_int_y, cmvx, cmvy, cw, ch, 8, 8);
        return;
    }

    // 帧编码: ref_idx=0 前向, ref_idx=1 后向
    enc_frame* ref_frame = ctx->ref[ref_idx];
    if (!ref_frame)
    {
        memset(pred_luma, 128, 256);
        memset(pred_cb, 128, 64);
        memset(pred_cr, 128, 64);
        return;
    }

    const uint8_t** rpad = (ref_idx == 1) ? ctx->ref_pad_bwd : ctx->ref_pad;
    const int* rpad_stride = (ref_idx == 1) ? ctx->ref_pad_bwd_stride : ctx->ref_pad_stride;

    const int ref_l_stride = rpad_stride[0];
    const int ref_c_stride = rpad_stride[1];
    int pic_w = ref_frame->width;
    int pic_h = ref_frame->height;
    int cw = (pic_w + 1) / 2;
    int ch = (pic_h + 1) / 2;

    // 亮度 - 使用 mc_luma_safe 处理越界 MV (与解码器 edge extension 一致)
    int int_x = (ctx->mb_x * 16) + (mvx >> 2);
    int int_y = (ctx->mb_y * 16) + (mvy >> 2);

    ctx->dsp->mc_luma_safe(pred_luma, 16, rpad[0], ref_l_stride,
                 int_x, int_y, mvx, mvy, pic_w, pic_h, 16, 16);

    // 色度 - 色度 MV = 亮度 MV (1/4-pel = 1/8-pel 色度, 4:2:0 下采样)
    int cmvx = mvx;
    int cmvy = mvy;
    int c_int_x = (ctx->mb_x * 8) + (cmvx >> 3);
    int c_int_y = (ctx->mb_y * 8) + (cmvy >> 3);

    ctx->dsp->mc_chroma_safe(pred_cb, 8, rpad[1], ref_c_stride,
                   c_int_x, c_int_y, cmvx, cmvy, cw, ch, 8, 8);
    ctx->dsp->mc_chroma_safe(pred_cr, 8, rpad[2], ref_c_stride,
                   c_int_x, c_int_y, cmvx, cmvy, cw, ch, 8, 8);
}


//======================================================================================================================
// 内部辅助: 平均两个预测块

//======================================================================================================================
static void avg_predict_16x16(uint8_t* dst_luma, const uint8_t* pred_luma,
                               uint8_t* dst_cb, const uint8_t* pred_cb,
                               uint8_t* dst_cr, const uint8_t* pred_cr)
{
    for (int j = 0; j < 16; j++)
        for (int i = 0; i < 16; i++)
            dst_luma[j * 16 + i] = (dst_luma[j * 16 + i] + pred_luma[j * 16 + i] + 1) >> 1;
    for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++)
        {
            dst_cb[j * 8 + i] = (dst_cb[j * 8 + i] + pred_cb[j * 8 + i] + 1) >> 1;
            dst_cr[j * 8 + i] = (dst_cr[j * 8 + i] + pred_cr[j * 8 + i] + 1) >> 1;
        }
}


//======================================================================================================================
// 内部辅助: 对单个参考帧做 8x8 亮度 + 4x4 色度运动补偿 (B_Direct 使用)
//   blk_idx : 8x8 块索引 (0-3, 0=左上 1=右上 2=左下 3=右下)
//   输出到 pred_luma[64], pred_cb[16], pred_cr[16]

//======================================================================================================================
static void mc_predict_8x8(mb_encode_ctx* ctx, int ref_idx, int blk_idx,
                            mv_t mv,
                            uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr)
{
    // 8x8 块在宏块中的像素偏移
    int blk_x = (blk_idx & 1) * 8;
    int blk_y = (blk_idx & 2) * 4;
    int mvx = mv.x;
    int mvy = mv.y;

    // 场编码: ref_idx (0-3) 选择 ref_pad_field
    if (ctx->frame_coding == 0)
    {
        if (ref_idx < 0 || ref_idx > 3)
        {
            memset(pred_luma, 128, 64);
            memset(pred_cb, 128, 16);
            memset(pred_cr, 128, 16);
            return;
        }
        const uint8_t* rpad0 = ctx->ref_pad_field[ref_idx][0];
        const uint8_t* rpad1 = ctx->ref_pad_field[ref_idx][1];
        const uint8_t* rpad2 = ctx->ref_pad_field[ref_idx][2];
        int ref_l_stride = ctx->ref_pad_field_stride[ref_idx][0];
        int ref_c_stride = ctx->ref_pad_field_stride[ref_idx][1];
        int pic_w = ctx->curr->width;
        int pic_h = ctx->curr->height / 2;  // 场高度
        int cw = (pic_w + 1) / 2;
        int ch = (pic_h + 1) / 2;

        int int_x = (ctx->mb_x * 16) + blk_x + (mvx >> 2);
        int int_y = (ctx->mb_y * 16) + blk_y + (mvy >> 2);
        ctx->dsp->mc_luma_safe(pred_luma, 8, rpad0, ref_l_stride,
                     int_x, int_y, mvx, mvy, pic_w, pic_h, 8, 8);

        int c_blk_x = (blk_idx & 1) * 4;
        int c_blk_y = (blk_idx & 2) * 2;
        int cmvx = mvx;
        int cmvy = mvy;
        int c_int_x = (ctx->mb_x * 8) + c_blk_x + (cmvx >> 3);
        int c_int_y = (ctx->mb_y * 8) + c_blk_y + (cmvy >> 3);
        ctx->dsp->mc_chroma_safe(pred_cb, 4, rpad1, ref_c_stride,
                       c_int_x, c_int_y, cmvx, cmvy, cw, ch, 4, 4);
        ctx->dsp->mc_chroma_safe(pred_cr, 4, rpad2, ref_c_stride,
                       c_int_x, c_int_y, cmvx, cmvy, cw, ch, 4, 4);
        return;
    }

    // 帧编码: ref_idx 0=前向, 1=后向
    enc_frame* ref_frame = ctx->ref[ref_idx];
    if (!ref_frame)
    {
        memset(pred_luma, 128, 64);
        memset(pred_cb, 128, 16);
        memset(pred_cr, 128, 16);
        return;
    }

    const uint8_t** rpad = (ref_idx == 1) ? ctx->ref_pad_bwd : ctx->ref_pad;
    const int* rpad_stride = (ref_idx == 1) ? ctx->ref_pad_bwd_stride : ctx->ref_pad_stride;
    const int ref_l_stride = rpad_stride[0];
    const int ref_c_stride = rpad_stride[1];
    int pic_w = ref_frame->width;
    int pic_h = ref_frame->height;
    int cw = (pic_w + 1) / 2;
    int ch = (pic_h + 1) / 2;

    int int_x = (ctx->mb_x * 16) + blk_x + (mvx >> 2);
    int int_y = (ctx->mb_y * 16) + blk_y + (mvy >> 2);

    ctx->dsp->mc_luma_safe(pred_luma, 8, rpad[0], ref_l_stride,
                 int_x, int_y, mvx, mvy, pic_w, pic_h, 8, 8);

    int c_blk_x = (blk_idx & 1) * 4;
    int c_blk_y = (blk_idx & 2) * 2;
    int cmvx = mvx;
    int cmvy = mvy;
    int c_int_x = (ctx->mb_x * 8) + c_blk_x + (cmvx >> 3);
    int c_int_y = (ctx->mb_y * 8) + c_blk_y + (cmvy >> 3);

    ctx->dsp->mc_chroma_safe(pred_cb, 4, rpad[1], ref_c_stride,
                   c_int_x, c_int_y, cmvx, cmvy, cw, ch, 4, 4);
    ctx->dsp->mc_chroma_safe(pred_cr, 4, rpad[2], ref_c_stride,
                   c_int_x, c_int_y, cmvx, cmvy, cw, ch, 4, 4);
}


//======================================================================================================================
// 内部辅助: B_Direct/B_Skip 的 per-8x8-block 重建 (与解码器 MC_BDirect_16x16 一致)
//   4 个 8x8 块各自 get_bd_mv, 前向+后向 MC 后取平均
//   输出到 pred_luma[256], pred_cb[64], pred_cr[64]

//======================================================================================================================
static void reconstruct_b_direct(mb_encode_ctx* ctx,
                                  uint8_t* pred_luma, uint8_t* pred_cb, uint8_t* pred_cr)
{
    for (int i = 0; i < 4; i++)
    {
        // 获取该 8x8 块的 B_Direct 前向和后向 MV
        int8_t bd_ref[2];
        mv_t bd_mvs[2];
        get_bd_mv(ctx, i, bd_ref, bd_mvs);

        // 前向 MC (8x8 luma + 4x4 chroma)
        // 场编码下 bd_ref[0/1] 是 0-3 (4个参考场), 帧编码下固定 0/1
        uint8_t fwd_luma[64], fwd_cb[16], fwd_cr[16];
        mc_predict_8x8(ctx, bd_ref[0], i, bd_mvs[0], fwd_luma, fwd_cb, fwd_cr);

        // 后向 MC (8x8 luma + 4x4 chroma)
        uint8_t bwd_luma[64], bwd_cb[16], bwd_cr[16];
        mc_predict_8x8(ctx, bd_ref[1], i, bd_mvs[1], bwd_luma, bwd_cb, bwd_cr);

        // 取前向后向平均值, 写入 pred 缓冲区对应位置
        int blk_x = (i & 1) * 8;   // 亮度偏移
        int blk_y = (i & 2) * 4;
        int c_blk_x = (i & 1) * 4; // 色度偏移
        int c_blk_y = (i & 2) * 2;

        for (int j = 0; j < 8; j++)
            for (int k = 0; k < 8; k++)
                pred_luma[(blk_y + j) * 16 + blk_x + k] =
                    (fwd_luma[j * 8 + k] + bwd_luma[j * 8 + k] + 1) >> 1;
        for (int j = 0; j < 4; j++)
            for (int k = 0; k < 4; k++)
            {
                pred_cb[(c_blk_y + j) * 8 + c_blk_x + k] =
                    (fwd_cb[j * 4 + k] + bwd_cb[j * 4 + k] + 1) >> 1;
                pred_cr[(c_blk_y + j) * 8 + c_blk_x + k] =
                    (fwd_cr[j * 4 + k] + bwd_cr[j * 4 + k] + 1) >> 1;
            }
    }
}


//======================================================================================================================
// macroblock_reconstruct: 重建宏块像素 (用于参考)
//
// 根据宏块类型执行:
//   - I_8x8: 帧内预测 + 残差重建
//   - P/B Skip: 运动补偿 (使用预测 MV)
//   - P/B 正常: 运动补偿 + 残差重建
//   - B 帧: 支持前向/后向/双向预测

//======================================================================================================================
void macroblock_reconstruct(mb_encode_ctx* ctx, mb_info* mb)
{
    enc_frame* curr = ctx->curr;
    int stride_mult = (ctx->frame_coding == 0) ? ctx->field_stride_mult : 1;
    const int l_stride = curr->strides[0] * stride_mult;
    const int c_stride = curr->strides[1] * stride_mult;
    int l_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[0] : 0;
    int c_off = (ctx->frame_coding == 0) ? ctx->field_plane_offset[1] : 0;
    uint8_t* luma = curr->planes[0] + l_off + (ctx->mb_y * l_stride + ctx->mb_x) * 16;
    uint8_t* dst_cb = curr->planes[1] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;
    uint8_t* dst_cr = curr->planes[2] + c_off + (ctx->mb_y * c_stride + ctx->mb_x) * 8;

    int cbp = mb->cbp;
    int luma_qp = ctx->cur_qp;
    int cb_qp = g_chroma_qp[ctx->cur_qp];

    // 判断宏块类型决定预测方式
    if (mb->pic_type == 0 || mb->mb_type >= 5)
    {
        // I_8x8: 帧内预测 (已在 macroblock_encode_i 中处理)
        return;
    }

    //==================================================================
    // 帧间预测: 运动补偿
    //==================================================================
    uint8_t pred_luma[256] __attribute__((aligned(16))), pred_cb[64], pred_cr[64];

    if (mb->pic_type == AVS_PIC_TYPE_B)
    {
        // B 帧: 根据 b_pred_flag 选择预测方向 (与解码器 MC_macroblock_B16x16 一致)
        int predFlag = mb->b_pred_flag;

        if (predFlag == B_PRED_FWD)
        {
            // 前向预测 (L0): 仅使用 ref[0]
            mv_t fwd_mv = mb->mvs[0][0];
            mc_predict_16x16(ctx, 0, pred_luma, pred_cb, pred_cr, fwd_mv);
        }
        else if (predFlag == B_PRED_BCK)
        {
            // 后向预测 (L1): 仅使用 ref[1]
            mv_t bwd_mv = mb->mvs[1][0];
            mc_predict_16x16(ctx, 1, pred_luma, pred_cb, pred_cr, bwd_mv);
        }
        else if (predFlag == B_PRED_SYM)
        {
            // 对称双向: 前向 + sym_mv_scale(前向) 后向 + 平均
            // 与解码器 MC_macroblock_B16x16 PRED_SYM 分支一致
            mv_t fwd_mv = mb->mvs[0][0];
            mc_predict_16x16(ctx, 0, pred_luma, pred_cb, pred_cr, fwd_mv);

            // 后向 MV = sym_mv_scale(前向 MV, back_mv_scale)
            mv_t bwd_mv = sym_mv_scale(fwd_mv, ctx->back_mv_scale[0]);

            // 场编码: B_Sym 后向 ref_idx = 前向 ref_idx ^ back_idx_xor = 0 ^ 3 = 3
            int bwd_ref_sym = (ctx->frame_coding == 0) ? 3 : 1;
            uint8_t bwd_luma[256], bwd_cb[64], bwd_cr[64];
            mc_predict_16x16(ctx, bwd_ref_sym, bwd_luma, bwd_cb, bwd_cr, bwd_mv);
            avg_predict_16x16(pred_luma, bwd_luma, pred_cb, bwd_cb, pred_cr, bwd_cr);
        }
        else
        {
            // B_Skip / B_Direct (predFlag == 0): per-8x8-block 双向平均
            // 与解码器 MC_BDirect_16x16 一致: 4 个 8x8 块各自 get_bd_mv
            reconstruct_b_direct(ctx, pred_luma, pred_cb, pred_cr);
        }
    }
    else
    {
        // P 帧: 前向预测
        enc_frame* ref_frame = ctx->ref[0];
        if (!ref_frame)
            return;

        mv_t mv = mb->mvs[0][0];
        mc_predict_16x16(ctx, 0, pred_luma, pred_cb, pred_cr, mv);
    }

    //==================================================================
    // 残差重建 (若有非零系数)
    //==================================================================
    if (cbp == 0)
    {
        // 无残差: 预测直接拷贝到重建
        for (int j = 0; j < 16; j++)
            memcpy(luma + j * l_stride, pred_luma + j * 16, 16);
        for (int j = 0; j < 8; j++)
        {
            memcpy(dst_cb + j * c_stride, pred_cb + j * 8, 8);
            memcpy(dst_cr + j * c_stride, pred_cr + j * 8, 8);
        }
        return;
    }

    // 有残差: 逐块重建
    // 亮度 4 个 8x8 块
    for (int blk = 0; blk < 4; blk++)
    {
        uint8_t* blk_dst = luma;
        const uint8_t* blk_pred = pred_luma;
        if (blk & 1) { blk_dst += 8; blk_pred += 8; }
        if (blk & 2) { blk_dst += 8 * l_stride; blk_pred += 8 * 16; }

        int cbp_block = (cbp >> blk) & 1;
        if (cbp_block)
        {
            int16_t coeff_recon[64];
            const uint8_t* wqm = ctx->wqm;
            uint8_t default_wqm[64];
            if (!wqm) { get_default_wqm(default_wqm); wqm = default_wqm; }
            ctx->dsp->dequant_8x8(coeff_recon, mb->luma_coeff[blk], luma_qp, wqm);
            ctx->dsp->idct_8x8_add(blk_dst, l_stride, coeff_recon);
        }
        else
        {
            reconstruct_block_copy(blk_pred, 16, blk_dst, l_stride, 8, 8);
        }
    }

    // 色度 Cb
    if ((cbp >> 4) & 1)
    {
        int16_t coeff_recon[64];
        const uint8_t* wqm = ctx->wqm;
        uint8_t default_wqm[64];
        if (!wqm) { get_default_wqm(default_wqm); wqm = default_wqm; }
        ctx->dsp->dequant_8x8(coeff_recon, mb->cb_coeff, cb_qp, wqm);
        ctx->dsp->idct_8x8_add(dst_cb, c_stride, coeff_recon);
    }
    else
    {
        reconstruct_block_copy(pred_cb, 8, dst_cb, c_stride, 8, 8);
    }

    // 色度 Cr
    if ((cbp >> 5) & 1)
    {
        int16_t coeff_recon[64];
        const uint8_t* wqm = ctx->wqm;
        uint8_t default_wqm[64];
        if (!wqm) { get_default_wqm(default_wqm); wqm = default_wqm; }
        ctx->dsp->dequant_8x8(coeff_recon, mb->cr_coeff, cb_qp, wqm);
        ctx->dsp->idct_8x8_add(dst_cr, c_stride, coeff_recon);
    }
    else
    {
        reconstruct_block_copy(pred_cr, 8, dst_cr, c_stride, 8, 8);
    }
}


//======================================================================================================================
// 文件结束

//======================================================================================================================

