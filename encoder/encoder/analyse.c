//======================================================================================================================
// analyse.c - AVS+ 模式决策模块实现
//
// 实现:
//   1. 帧内模式分析: 遍历 5 种亮度预测模式, 基于 SATD 选择最优
//   2. 帧间模式分析: 运动估计 + 分区决策 (P_Skip/P_16x16/P_16x8/P_8x16/P_8x8)
//   3. 色度模式分析: 遍历 4 种色度预测模式 (DC/Hor/Ver/Plane)
//   4. CBP 计算: 检查量化后的非零系数
//   5. RD 代价: SATD + lambda * bits
//======================================================================================================================
#include "analyse.h"
#include "common/dct.h"
#include "common/dsp.h"
#include "common/quant.h"
#include "common/tables.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

// P 帧子分区搜索开关, 由编码器 open 从 param.sub_partition_disable 同步 (默认 0=全分区)。
// 快速档 (veryfast 及更快) 置 1: 帧间限 16x16, 跳过 16x8/8x16/8x8 搜索 (x264 ultrafast 语义)。
int g_ana_sub_partition_disable = 0;

//======================================================================================================================
// 内部辅助: 计算块的 SATD 代价 (使用 Hadamard 变换)
//   pred : 预测块 (8x8)
//   src  : 原始块 (8x8)
// 返回: SATD 值
// 注: 本分支始终使用 C 实现。
//======================================================================================================================
static int compute_satd_8x8_c(const uint8_t* pred, int pred_stride,
                              const uint8_t* src, int src_stride)
{
    int16_t diff[64];
    for (int j = 0; j < 8; j++)
        for (int i = 0; i < 8; i++)
            diff[j * 8 + i] = (int16_t)src[j * src_stride + i] - (int16_t)pred[j * pred_stride + i];

    // 2D Hadamard 变换
    int16_t tmp[64];
    // 水平变换
    for (int j = 0; j < 8; j++)
    {
        int16_t* d = diff + j * 8;
        int16_t* t = tmp + j * 8;
        t[0] = d[0] + d[7];
        t[1] = d[1] + d[6];
        t[2] = d[2] + d[5];
        t[3] = d[3] + d[4];
        t[4] = d[3] - d[4];
        t[5] = d[2] - d[5];
        t[6] = d[1] - d[6];
        t[7] = d[0] - d[7];
        int16_t a0 = t[0] + t[3];
        int16_t a1 = t[1] + t[2];
        int16_t a2 = t[1] - t[2];
        int16_t a3 = t[0] - t[3];
        int16_t b0 = t[4] + t[7];
        int16_t b1 = t[5] + t[6];
        int16_t b2 = t[5] - t[6];
        int16_t b3 = t[4] - t[7];
        t[0] = a0 + a1;
        t[1] = a0 - a1;
        t[2] = a2 + a3;
        t[3] = a3 - a2;
        t[4] = b0 + b1;
        t[5] = b0 - b1;
        t[6] = b2 + b3;
        t[7] = b3 - b2;
    }
    // 垂直变换
    for (int i = 0; i < 8; i++)
    {
        int16_t d[8], t[8];
        for (int j = 0; j < 8; j++) d[j] = tmp[j * 8 + i];
        t[0] = d[0] + d[7];
        t[1] = d[1] + d[6];
        t[2] = d[2] + d[5];
        t[3] = d[3] + d[4];
        t[4] = d[3] - d[4];
        t[5] = d[2] - d[5];
        t[6] = d[1] - d[6];
        t[7] = d[0] - d[7];
        int16_t a0 = t[0] + t[3];
        int16_t a1 = t[1] + t[2];
        int16_t a2 = t[1] - t[2];
        int16_t a3 = t[0] - t[3];
        int16_t b0 = t[4] + t[7];
        int16_t b1 = t[5] + t[6];
        int16_t b2 = t[5] - t[6];
        int16_t b3 = t[4] - t[7];
        d[0] = (int16_t)(a0 + a1);
        d[1] = (int16_t)(a0 - a1);
        d[2] = (int16_t)(a2 + a3);
        d[3] = (int16_t)(a3 - a2);
        d[4] = (int16_t)(b0 + b1);
        d[5] = (int16_t)(b0 - b1);
        d[6] = (int16_t)(b2 + b3);
        d[7] = (int16_t)(b3 - b2);
        for (int j = 0; j < 8; j++) tmp[j * 8 + i] = d[j];
    }

    int satd = 0;
    for (int i = 0; i < 64; i++)
        satd += abs(tmp[i]);
    return satd >> 1;
}

static int compute_satd_8x8(const uint8_t* pred, int pred_stride,
                              const uint8_t* src, int src_stride)
{
    return compute_satd_8x8_c(pred, pred_stride, src, src_stride);
}

//======================================================================================================================
// 内部辅助: 计算信号的 SATD 能量 (vs 全零块)
//   用于 psy-RD: 衡量信号的高频细节能量
//   SATD(src, 0) = Hadamard 变换系数绝对值和 / 2
//======================================================================================================================
static int compute_satd_energy_8x8(const uint8_t* src, int src_stride)
{
    static const uint8_t zero_block[64] = {0};
    return compute_satd_8x8(zero_block, 8, src, src_stride);
}

//======================================================================================================================
// 内部辅助: SAD 代价计算 (用于运动估计)
//======================================================================================================================
static int compute_sad_16x16(const dsp_funcs_t* dsp,
                               const uint8_t* a, int a_stride,
                               const uint8_t* b, int b_stride)
{
    return dsp->sad_16x16(a, a_stride, b, b_stride);
}

//======================================================================================================================
// 内部辅助: 计算 8x8 块的 SSD (Sum of Squared Differences) - RDO 失真度量
//======================================================================================================================
static int compute_ssd_8x8(const uint8_t* a, int a_stride,
                             const uint8_t* b, int b_stride)
{
    int ssd = 0;
    for (int j = 0; j < 8; j++)
    {
        for (int i = 0; i < 8; i++)
        {
            int d = (int)a[j * a_stride + i] - (int)b[j * b_stride + i];
            ssd += d * d;
        }
    }
    return ssd;
}

//======================================================================================================================
// 内部辅助: 估计量化系数的编码位数 (RDO 码率估计)
//   基于 non-zero coefficient count 和 total absolute level
//   近似 AVS 熵编码 (VLC/AEC) 的实际位数
//======================================================================================================================
static int estimate_coeff_bits(const int16_t* level)
{
    int nnz = 0;
    int total_abs = 0;
    for (int i = 0; i < 64; i++)
    {
        if (level[i] != 0)
        {
            nnz++;
            int abs_val = level[i] < 0 ? -level[i] : level[i];
            total_abs += abs_val;
        }
    }
    if (nnz == 0)
        return 1;   // EOB only
    // 简化估计: 每个非零系数约 5 位 (run + level), 大系数额外 3 位
    int extra = (total_abs > nnz * 4) ? 3 : 0;
    return nnz * 5 + extra + 1;
}

//======================================================================================================================
// 内部辅助: RDO 单 8x8 亮度块编码 (DCT+Quant+IDCT+Recon+SSD)
//   返回 RD cost = SSD + lambda * bits  (启用 psy-RD 时加入心理视觉项)
//   输出: out_level (量化电平), out_cbp_block (是否有非零系数)
//======================================================================================================================
static int64_t rdo_encode_block_8x8(const dsp_funcs_t* dsp,
                                     const uint8_t* src, int src_stride,
                                     const uint8_t* pred, int pred_stride,
                                     int qp, const uint8_t* wqm,
                                     int mode_bits,
                                     int16_t* out_level, int* out_cbp_block)
{
    // 残差
    int16_t residual[64];
    dsp->sub_block_8x8(residual, 8, src, src_stride, pred, pred_stride);

    // DCT + 量化 (分析决策一律用 round 偏置, 不扰动模式决策)
    int32_t dct[64];
    dsp->fdct_8x8(dct, residual, 8);
    dsp->quant_8x8(out_level, dct, qp, wqm, QZ_BIAS_ROUND);

    // 检查非零系数
    int has_nnz = 0;
    for (int i = 0; i < 64; i++)
        if (out_level[i] != 0) { has_nnz = 1; break; }
    *out_cbp_block = has_nnz;

    // 重建
    uint8_t recon_blk[64];
    for (int j = 0; j < 8; j++)
        memcpy(recon_blk + j * 8, pred + j * pred_stride, 8);

    if (has_nnz)
    {
        int16_t coeff_recon[64];
        dsp->dequant_8x8(coeff_recon, out_level, qp, wqm);
        dsp->idct_8x8_add(recon_blk, 8, coeff_recon);
    }

    // 失真 SSD
    int ssd = compute_ssd_8x8(src, src_stride, recon_blk, 8);

    // 码率估计
    int coeff_bits = estimate_coeff_bits(out_level);
    int total_bits = mode_bits + coeff_bits;

    // RD cost (SSD 域, 保持原 lambda)
    double lambda = xavs_lambda(qp);

    // psy-RD: 心理视觉 RDO
    // 鼓励重建信号保留源信号的高频细节 (避免过度平滑)
    // psy_term = psy_strength * lambda * (SATD_energy(src) - SATD_energy(recon)) / 64
    // 当重建丢失高频时, (energy(src) - energy(recon)) > 0, 减去 psy_term 降低 cost (鼓励保留细节)
    double psy_term = 0.0;
    if (dsp->psy_rd_strength > 0.0)
    {
        int satd_src = compute_satd_energy_8x8(src, src_stride);
        int satd_rec = compute_satd_energy_8x8(recon_blk, 8);
        psy_term = dsp->psy_rd_strength * lambda * (double)(satd_src - satd_rec) / 64.0;
    }

    double cost = (double)ssd + lambda * (double)total_bits - psy_term;
    if (cost < 0.0) cost = 0.0;  // 防止负代价
    return (int64_t)(cost + 0.5);
}

//======================================================================================================================
// 内部辅助: 量化并检查是否有非零系数
//   residual: 残差 (8x8)
//   qp      : 量化参数
//   wqm     : 加权量化矩阵
//   level   : 输出量化电平
// 返回: 1=有非零系数, 0=全零
//======================================================================================================================
static int quantize_and_check_nnz(const dsp_funcs_t* dsp,
                                   const int16_t* residual, int qp,
                                   const uint8_t* wqm, int16_t* level)
{
    int32_t dct[64];
    dsp->fdct_8x8(dct, residual, 8);
    // 分析决策用 round 偏置 (编码端写码流才用 deadzone, CBP 后移保证一致性)
    dsp->quant_8x8(level, dct, qp, wqm, QZ_BIAS_ROUND);

    for (int i = 0; i < 64; i++)
        if (level[i] != 0)
            return 1;
    return 0;
}

//======================================================================================================================
// analyse_intra_mb: 分析 I 帧宏块 (帧内模式决策)
//   遍历 4 个 8x8 亮度块 + 色度块, 基于 SATD 选择最优模式
//======================================================================================================================
int analyse_intra_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                     const uint8_t* src, int src_stride,
                     const uint8_t* recon, int recon_stride,
                     const uint8_t* src_cb, const uint8_t* src_cr,
                     const uint8_t* recon_cb, const uint8_t* recon_cr,
                     int c_stride,
                     analyse_result_t* result, int qp, int mb_width,
                     int top_avail)
{
    memset(result, 0, sizeof(analyse_result_t));
    result->mb_type = 0;
    result->qp = qp;
    result->is_skip = 0;

    uint8_t wqm_buf[64];
    get_default_wqm(wqm_buf);

    int total_satd = 0;

    //==================================================================
    // 遍历 4 个 8x8 亮度块, 为每块选择最优帧内预测模式
    // RDO 模式 (rdo_mode >= 1): 对每个候选模式执行完整编码流程
    //   (DCT+Quant+IDCT+Recon), 使用 SSD + lambda*bits 作为代价
    // SATD 模式 (rdo_mode == 0): 仅用 SATD 选择最优模式
    //==================================================================
    for (int blk = 0; blk < 4; blk++)
    {
        int blk_x = (mb_x * 16) + (blk & 1) * 8;
        int blk_y = (mb_y * 16) + (blk >> 1) * 8;
        const uint8_t* blk_src = src + blk_y * src_stride + blk_x;

        uint8_t left[8], top[8], top_right[8], left_down[8];
        uint8_t top_left;
        int avail;
        dsp->get_intra_refs_luma(left, top, &top_left, top_right, left_down, &avail,
                            recon, recon_stride, mb_x, mb_y, blk, mb_width,
                            top_avail);

        int best_mode = INTRA_LUMA_DC;
        uint8_t best_pred[64];

        if (dsp->rdo_mode >= 1)
        {
            //--------------------------------------------------
            // RDO 路径: 对每个可用模式执行完整编码, 选 RD cost 最小
            //--------------------------------------------------
            int64_t best_rd = INT64_MAX;

            for (int mode = 0; mode < 5; mode++)
            {
                if (mode == INTRA_LUMA_VERT && !(avail & AVAIL_TOP))
                    continue;
                if (mode == INTRA_LUMA_HOR && !(avail & AVAIL_LEFT))
                    continue;
                if (mode == INTRA_LUMA_DOWN_LEFT && (!(avail & AVAIL_TOP_RIGHT) || !(avail & AVAIL_LEFT)))
                    continue;
                if (mode == INTRA_LUMA_DOWN_RIGHT && !(avail & AVAIL_TOP_LEFT))
                    continue;

                uint8_t pred[64];
                dsp->intra_pred_luma(pred, 8, mode, left, top, top_left, top_right, left_down, avail);

                int16_t level[64];
                int cbp_block;
                // 模式位数估计: 平均 2 位 (pred_mode_flag + intra_luma_pred_mode)
                int mode_bits = 2;
                int64_t rd = rdo_encode_block_8x8(dsp, blk_src, src_stride,
                                                   pred, 8, qp, wqm_buf,
                                                   mode_bits, level, &cbp_block);
                if (rd < best_rd)
                {
                    best_rd = rd;
                    best_mode = mode;
                    memcpy(best_pred, pred, 64);
                    if (cbp_block)
                        result->cbp |= (1 << blk);
                    else
                        result->cbp &= ~(1 << blk);
                }
            }

            // RDO 路径下 SATD 仅用于统计 (不参与决策)
            total_satd += compute_satd_8x8(best_pred, 8, blk_src, src_stride);
        }
        else
        {
            //--------------------------------------------------
            // SATD 路径: 用 SATD 选择最优模式, 再做 DCT+Quant 检查 CBP
            // 快速决策: 先测 DC 作为基准, 若 SATD 足够小则提前退出
            //--------------------------------------------------
            int best_satd = INT32_MAX;

            // 先测 DC 模式作为基准 (始终可用, 无边界依赖)
            {
                uint8_t pred[64];
                dsp->intra_pred_luma(pred, 8, INTRA_LUMA_DC, left, top, top_left, top_right, left_down, avail);
                best_satd = compute_satd_8x8(pred, 8, blk_src, src_stride);
                best_mode = INTRA_LUMA_DC;
                memcpy(best_pred, pred, 64);
            }

            // Early termination 阈值: DC 的 SATD < qp 相关阈值时跳过其他模式
            // 阈值随 QP 降低而降低 (低 QP 要求更精确)
            int early_exit_threshold = 20 + (qp >> 1);
            if (best_satd > early_exit_threshold)
            {
                // SATD 较大, 需要遍历其他模式
                for (int mode = 0; mode < 5; mode++)
                {
                    if (mode == INTRA_LUMA_DC)
                        continue; // 已测过
                    if (mode == INTRA_LUMA_VERT && !(avail & AVAIL_TOP))
                        continue;
                    if (mode == INTRA_LUMA_HOR && !(avail & AVAIL_LEFT))
                        continue;
                    if (mode == INTRA_LUMA_DOWN_LEFT && (!(avail & AVAIL_TOP_RIGHT) || !(avail & AVAIL_LEFT)))
                        continue;
                    if (mode == INTRA_LUMA_DOWN_RIGHT && !(avail & AVAIL_TOP_LEFT))
                        continue;

                    uint8_t pred[64];
                    dsp->intra_pred_luma(pred, 8, mode, left, top, top_left, top_right, left_down, avail);

                    int satd = compute_satd_8x8(pred, 8, blk_src, src_stride);
                    if (satd < best_satd)
                    {
                        best_satd = satd;
                        best_mode = mode;
                        memcpy(best_pred, pred, 64);
                    }
                }
            }

            total_satd += best_satd;

            int16_t residual[64];
            dsp->sub_block_8x8(residual, 8, blk_src, src_stride, best_pred, 8);
            int16_t level[64];
            int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
            if (has_nnz)
                result->cbp |= (1 << blk);
        }

        result->intra_luma_mode[blk] = best_mode;
    }

    //==================================================================
    // 色度模式决策: 遍历 4 种色度模式 (DC/Hor/Ver/Plane), 选择 SATD 最小的
    // 参考样本从重建帧色度平面读取 (与 macroblock.c 一致)
    //==================================================================
    {
        const uint8_t* cur_src_cb = src_cb + (mb_y * c_stride + mb_x) * 8;
        const uint8_t* cur_src_cr = src_cr + (mb_y * c_stride + mb_x) * 8;
        const uint8_t* cur_recon_cb = recon_cb + (mb_y * c_stride + mb_x) * 8;
        const uint8_t* cur_recon_cr = recon_cr + (mb_y * c_stride + mb_x) * 8;

        // Cb 参考样本
        uint8_t cb_left[8], cb_top[8], cb_top_right[8], cb_left_down[8];
        uint8_t cb_top_left = 128;
        int cb_avail = 0;

        if (mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                cb_left[i] = cur_recon_cb[i * c_stride - 1];
            cb_avail |= AVAIL_LEFT;
        }
        else
        {
            memset(cb_left, 128, 8);
        }

        if (top_avail)
        {
            memcpy(cb_top, cur_recon_cb - c_stride, 8);
            cb_avail |= AVAIL_TOP;
            if (mb_x + 1 < mb_width)
            {
                memcpy(cb_top_right, cur_recon_cb - c_stride + 8, 8);
                cb_avail |= AVAIL_TOP_RIGHT;
            }
            else
            {
                memset(cb_top_right, 128, 8);
            }
        }
        else
        {
            memset(cb_top, 128, 8);
            memset(cb_top_right, 128, 8);
        }

        if ((cb_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            cb_top_left = cur_recon_cb[-c_stride - 1];

        memset(cb_left_down, 0, 8);

        // Cr 参考样本 (修复: 原代码错误地复用了 Cb 的参考)
        uint8_t cr_left[8], cr_top[8], cr_top_right[8], cr_left_down[8];
        uint8_t cr_top_left = 128;
        int cr_avail = 0;

        if (mb_x > 0)
        {
            for (int i = 0; i < 8; i++)
                cr_left[i] = cur_recon_cr[i * c_stride - 1];
            cr_avail |= AVAIL_LEFT;
        }
        else
        {
            memset(cr_left, 128, 8);
        }

        if (top_avail)
        {
            memcpy(cr_top, cur_recon_cr - c_stride, 8);
            cr_avail |= AVAIL_TOP;
            if (mb_x + 1 < mb_width)
            {
                memcpy(cr_top_right, cur_recon_cr - c_stride + 8, 8);
                cr_avail |= AVAIL_TOP_RIGHT;
            }
            else
            {
                memset(cr_top_right, 128, 8);
            }
        }
        else
        {
            memset(cr_top, 128, 8);
            memset(cr_top_right, 128, 8);
        }

        if ((cr_avail & (AVAIL_LEFT | AVAIL_TOP)) == (AVAIL_LEFT | AVAIL_TOP))
            cr_top_left = cur_recon_cr[-c_stride - 1];

        memset(cr_left_down, 0, 8);

        int best_chroma_mode = INTRA_CHROMA_DC;
        int best_chroma_satd = INT32_MAX;

        for (int mode = 0; mode < 4; mode++)
        {
            if (mode == INTRA_CHROMA_HOR && !(cb_avail & AVAIL_LEFT)) continue;
            if (mode == INTRA_CHROMA_VERT && !(cb_avail & AVAIL_TOP)) continue;
            if (mode == INTRA_CHROMA_PLANE && (!(cb_avail & AVAIL_LEFT) || !(cb_avail & AVAIL_TOP))) continue;

            uint8_t pred_cb[64], pred_cr[64];
            dsp->intra_pred_chroma(pred_cb, 8, mode, cb_left, cb_top, cb_top_left, cb_top_right, cb_left_down, cb_avail);
            dsp->intra_pred_chroma(pred_cr, 8, mode, cr_left, cr_top, cr_top_left, cr_top_right, cr_left_down, cr_avail);

            int satd_cb = compute_satd_8x8(pred_cb, 8, cur_src_cb, c_stride);
            int satd_cr = compute_satd_8x8(pred_cr, 8, cur_src_cr, c_stride);
            int satd = satd_cb + satd_cr;

            if (satd < best_chroma_satd)
            {
                best_chroma_satd = satd;
                best_chroma_mode = mode;
            }
        }

        result->intra_chroma_mode = best_chroma_mode;
        total_satd += best_chroma_satd;

        //------------------------------------------------------------------
        // 色度残差编码: 对最优模式生成预测, 计算残差, DCT+量化, 检查非零系数
        // 设置 CBP bit4 (Cb) 和 bit5 (Cr)
        // 修复: 原代码缺少此步骤, 导致色度 CBP 永远为 0, 色度信息丢失
        // 修复2: Cr 使用独立的参考样本 (原代码错误复用 Cb 参考)
        //------------------------------------------------------------------
        uint8_t best_cb_pred[64], best_cr_pred[64];
        dsp->intra_pred_chroma(best_cb_pred, 8, best_chroma_mode,
                               cb_left, cb_top, cb_top_left, cb_top_right, cb_left_down, cb_avail);
        dsp->intra_pred_chroma(best_cr_pred, 8, best_chroma_mode,
                               cr_left, cr_top, cr_top_left, cr_top_right, cr_left_down, cr_avail);

        int cb_qp = g_chroma_qp[qp];

        // Cb 残差
        int16_t cb_residual[64];
        dsp->sub_block_8x8(cb_residual, 8, cur_src_cb, c_stride, best_cb_pred, 8);
        int16_t cb_level[64];
        if (quantize_and_check_nnz(dsp, cb_residual, cb_qp, wqm_buf, cb_level))
            result->cbp |= (1 << 4);

        // Cr 残差
        int16_t cr_residual[64];
        dsp->sub_block_8x8(cr_residual, 8, cur_src_cr, c_stride, best_cr_pred, 8);
        int16_t cr_level[64];
        if (quantize_and_check_nnz(dsp, cr_residual, cb_qp, wqm_buf, cr_level))
            result->cbp |= (1 << 5);
    }

    result->satd = total_satd;
    result->rd_cost = analyse_rd_cost(total_satd, 0, qp);

    return 0;
}

//======================================================================================================================
// 内部辅助: 估计 se(v) 码流的比特数 (与 bits_writer_write_se 的 exp-Golomb 一致)
//   用于 ME 阶段的 MVD 码率估计, 使 RD 代价与实际编码开销对齐
//======================================================================================================================
static int analyse_mvd_bits(int v)
{
    if (v == 0) return 1;
    uint32_t code = (v > 0) ? (uint32_t)(2 * v - 1) : (uint32_t)(-2 * v);
    uint32_t n = code + 1;
    int k = 0;
    while ((n >> k) > 1) k++;
    return 2 * k + 1;
}

//======================================================================================================================
// 内部辅助: 对单个分区进行运动搜索 (整像素 + 分数像素)
//   pred_mv_x, pred_mv_y: 该参考帧下的 MVP (1/4 像素单位), 作为搜索中心
//   hp: 该参考帧的整帧 hpel 平面组 (NULL=逐块插值路径)
// 返回 RD 代价 (SAD + lambda * MVD_bits), MVD 位数按实际 se(v) 编码估计
//======================================================================================================================
static int64_t analyse_me_partition(const dsp_funcs_t* dsp,
                                     const uint8_t* src, int src_stride,
                                     const uint8_t* ref, int ref_stride,
                                     int mb_x, int mb_y, int part_w, int part_h,
                                     int pic_w, int pic_h, int search_range,
                                     int qp, int pred_mv_x, int pred_mv_y,
                                     hpel_planes_t hp,
                                     int* out_mvx, int* out_mvy)
{
    int mv_x, mv_y, mv_cost;
    mc_set_me_qp(qp);   // 1/4 早停阈值按 QP 缩放
    dsp->motion_search_integer_ex(src, src_stride, ref, ref_stride,
                          mb_x, mb_y, part_w, part_h,
                          search_range, dsp->me_method, pic_w, pic_h,
                          pred_mv_x, pred_mv_y,
                          &mv_x, &mv_y, &mv_cost);
    dsp->motion_search_fractional(src, src_stride, ref, ref_stride,
                             mb_x, mb_y, part_w, part_h,
                             pic_w, pic_h, hp, &mv_x, &mv_y, &mv_cost);
    *out_mvx = mv_x;
    *out_mvy = mv_y;
    // MVD 码率估计: mv - mvp 的 se(v) 实际比特数 (x264 式 MVP 感知代价)
    int mv_bits = analyse_mvd_bits(mv_x - pred_mv_x) + analyse_mvd_bits(mv_y - pred_mv_y);
    return analyse_rd_cost(mv_cost, mv_bits, qp);
}

//======================================================================================================================
// 内部辅助: 边界安全的参考块指针 (分析阶段 MC 的取源)
//
//   分析阶段用 ref_frames[0]->planes[0] 作为参考源。planes 缓冲只在右/下留有边缘填充
//   (frame_copy_from_picture), 上/左没有余量。经 location 钳制 (ref_x/ref_y 钳到 0) 后
//   分数位置 MC 的滤波抽头仍会读到 ref_part[-1] / ref_part[-stride], 即越过 planes 起点。
//   大块分配 (_aligned_malloc) 常以页边界起始, 越界读会直接 SIGSEGV —— 表现为随机崩溃
//   (帧级并行下堆布局随调度变化), 实测 -B 8 多线程约 1/4 概率。
//
//   命中该情形时构造带 2 像素"最近边缘复制"边框的临时块, 与参考帧 pad (mc_extend_border)
//   的边缘扩展语义一致, 也与最终预测 (mc_luma_safe) 的边界处理一致。
//   未命中时零开销, 直接返回原指针 (分析结果与历史码流逐位一致)。
//======================================================================================================================
static const uint8_t* analyse_ref_part(const uint8_t* ref, int ref_stride,
                                       int ref_x, int ref_y, int pw, int ph,
                                       int pic_w, int pic_h, int mvx, int mvy,
                                       uint8_t* buf, int* out_stride)
{
    if (!((mvx & 3) && ref_x == 0) && !((mvy & 3) && ref_y == 0))
    {
        *out_stride = ref_stride;
        return ref + ref_y * ref_stride + ref_x;
    }

    const int m  = 2;                 // 分数位置滤波抽头外扩 (左/上 1~2, 右/下 1~2)
    const int tw = pw + 2 * m;
    for (int j = -m; j < ph + m; j++)
    {
        int sy = ref_y + j;
        if (sy < 0) sy = 0;
        if (sy > pic_h - 1) sy = pic_h - 1;
        const uint8_t* row = ref + (size_t)sy * ref_stride;
        uint8_t* dst = buf + (j + m) * tw;
        for (int i = -m; i < pw + m; i++)
        {
            int sx = ref_x + i;
            if (sx < 0) sx = 0;
            if (sx > pic_w - 1) sx = pic_w - 1;
            dst[i + m] = row[sx];
        }
    }
    *out_stride = tw;
    return buf + m * tw + m;
}

//======================================================================================================================
// 内部辅助: 在给定 MV 处生成预测并计算 SATD 代价 (x264 式模式决策代价)
//   SAD 反映预测的绝对误差, 但无法区分误差结构:
//     噪声型误差 (高频弥散) → DCT 系数分散 → 残差编码比特爆炸
//     平滑型误差 (低频集中) → DCT 系数集中 → 残差编码便宜
//   SATD (Hadamard 变换能量) 与残差变换编码代价成正比, 是模式决策的正确代价基准
//   mv_bits: 该候选的 MVD (+ref_idx) 总位数, 与 SATD 一起参与 λ 加权
//======================================================================================================================
static int64_t analyse_satd_cost(const dsp_funcs_t* dsp,
                                  const uint8_t* src_mb, int src_stride,
                                  const uint8_t* ref, int ref_stride,
                                  int pos_x, int pos_y, int pw, int ph,
                                  int pic_w, int pic_h,
                                  int mvx, int mvy, int mv_bits, int qp)
{
    // 位置钳制 (与步骤 6 预测生成一致)
    int ref_x = pos_x + (mvx >> 2);
    int ref_y = pos_y + (mvy >> 2);
    if (ref_x < 0) ref_x = 0;
    if (ref_y < 0) ref_y = 0;
    if (ref_x + pw > pic_w) ref_x = pic_w - pw;
    if (ref_y + ph > pic_h) ref_y = pic_h - ph;

    // 边界安全的参考块 (上/左边界 + 分数位置时用边缘复制临时块, 见 analyse_ref_part)
    uint8_t ebuf[(16 + 4) * (16 + 4)] __attribute__((aligned(16)));
    int rp_stride;
    const uint8_t* ref_part = analyse_ref_part(ref, ref_stride, ref_x, ref_y, pw, ph,
                                               pic_w, pic_h, mvx, mvy, ebuf, &rp_stride);
    uint8_t pred[256] __attribute__((aligned(16)));
    int pred_stride = pw;
    if ((mvx & 3) == 0 && (mvy & 3) == 0)
    {
        for (int j = 0; j < ph; j++)
            memcpy(pred + j * pred_stride, ref_part + j * rp_stride, pw);
    }
    else
    {
        dsp->mc_luma(pred, pred_stride, ref_part, rp_stride, mvx & 3, mvy & 3, pw, ph);
    }

    int satd = 0;
    for (int by = 0; by < ph; by += 8)
        for (int bx = 0; bx < pw; bx += 8)
            satd += compute_satd_8x8(pred + by * pred_stride + bx, pred_stride,
                                     src_mb + by * src_stride + bx, src_stride);
    return analyse_rd_cost(satd, mv_bits, qp);
}

//======================================================================================================================
// QP 自适应早跳过阈值
//   level 0 = 关闭; 1/2/3 = 保守/平衡/激进
//   判据: 16x16 的 SAD < 256 * (m/100) * 2^(qp/8)  -> 平均每像素残差小于 m/100 * 2^(qp/8)
//   量化步长随 QP 近似按 2^(qp/8) 增长 (QP 每 +8 步长翻倍), 故阈值与步长同阶,
//   高 QP 时命中率高, 低 QP 时几乎不触发。
//======================================================================================================================
static __thread struct { int level; int qp; int thr; } s_fs_cache = { -1, -1, 0 };

static int analyse_fast_skip_hit(int sad, int qp, int level)
{
    static const int s_m[4] = { 0, 20, 40, 80 };
    if (level <= 0)
        return 0;
    if (level > 3)
        level = 3;

    if (s_fs_cache.level != level || s_fs_cache.qp != qp)
    {
        s_fs_cache.level = level;
        s_fs_cache.qp = qp;
        s_fs_cache.thr = (int)(256.0 * ((double)s_m[level] / 100.0) * exp2((double)qp / 8.0));
    }
    return sad < s_fs_cache.thr;
}

//======================================================================================================================
// analyse_inter_mb: 分析 P 帧宏块 (帧间模式决策, 支持子分区)
//   遍历 P_Skip, P_16x16, P_16x8, P_8x16, P_8x8, 基于 RD 代价选择最优
//   多参考: P_16x16 阶段在 ref (最近参考) 与 ref1 (更早参考) 中按 RD 代价
//   选择本宏块的参考帧, 子分区沿用该选择 (x264 式 MB 级参考决策, 控制计算量)
//   pred_mv_x/y  : ref  的 MVP (搜索中心, MVD 代价基准)
//   pred1_mv_x/y : ref1 的 MVP (ref1 非空时必须有效)
//======================================================================================================================
int analyse_inter_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                     const uint8_t* src, int src_stride,
                     const uint8_t* ref, int ref_stride,
                     const uint8_t* ref1, int ref1_stride,
                     int pic_w, int pic_h,
                     analyse_result_t* result, int qp, int search_range,
                     int pred_mv_x, int pred_mv_y,
                     int pred1_mv_x, int pred1_mv_y,
                     hpel_planes_t hp0, hpel_planes_t hp1, int fast_skip,
                     int skip_mv_x, int skip_mv_y)
{
    memset(result, 0, sizeof(analyse_result_t));
    result->qp = qp;

    const uint8_t* src_mb = src + mb_y * 16 * src_stride + mb_x * 16;

    uint8_t wqm_buf[64];
    get_default_wqm(wqm_buf);

    // ME-3: skip SAD 只计算一次, 供 result->satd (码率控制) 使用
    int skip_cost_16x16 = compute_sad_16x16(dsp, src_mb, src_stride,
                                            ref + mb_y * 16 * ref_stride + mb_x * 16,
                                            ref_stride);
    // Skip 的 RD 代价使用 SATD (与后续模式候选同一尺度)
    // 位置取 P_Skip 的实际中值预测 MV: 该模式无残差, 重建即为 ref[skip_mv],
    // 因此只有在这个位置的代价才反映真实重建质量。
    int64_t skip_satd_cost = analyse_satd_cost(dsp, src_mb, src_stride,
                                               ref, ref_stride,
                                               mb_x * 16, mb_y * 16, 16, 16,
                                               pic_w, pic_h,
                                               skip_mv_x, skip_mv_y, 0, qp);

    //==================================================================
    // 步骤 1: 尝试 P_Skip (MV=(0,0), 无残差)
    //==================================================================
    {
        result->rd_cost = skip_satd_cost;
        result->is_skip = 1;
        result->mb_type = 0;
        result->mvs[0][0].x = 0;
        result->mvs[0][0].y = 0;
        result->ref_idx[0][0] = 0;
        result->satd = skip_cost_16x16;
    }

    //==================================================================
    // QP 自适应早跳过 (fast_skip >= 1)
    //   若整块在 MV=(0,0) 下的残差已小到高概率被量化成零, 直接定案 P_Skip,
    //   跳过后续分区搜索 (16x16/16x8/8x16/8x8 共 4~5 次 ME) 与残差编码。
    //   阈值随 QP 增大 (量化步长变大), 因此命中率随 QP 上升 —— 这正是
    //   "高 QP 更快" 的来源; 低 QP 阈值小, 几乎不改变原有决策。
    //   注: 该路径改变编码决策, 默认关闭 (fast_skip=0), 不影响位精确基线。
    //==================================================================
    if (fast_skip > 0 && analyse_fast_skip_hit(skip_cost_16x16, qp, fast_skip))
        return 0;

    //==================================================================
    // 步骤 2: 尝试 P_16x16 (使用 MVP 作为搜索起点)
    // 多参考: 对 ref 与 ref1 分别做 ME, 按 SATD 代价选择本宏块参考帧
    //   ME 搜索用 SAD (快速), 候选间比较用 SATD (正确反映残差编码代价)
    //   ref1 额外计入 1 位 ref_idx 语法开销 (AEC 下约 1 bin), 避免无意义切换
    //==================================================================
    int mb_best_ref_idx = 0;
    {
        int mv_x, mv_y;
        analyse_me_partition(dsp, src_mb, src_stride,
                             ref, ref_stride,
                             mb_x * 16, mb_y * 16, 16, 16,
                             pic_w, pic_h, search_range,
                             qp, pred_mv_x, pred_mv_y,
                             hp0, &mv_x, &mv_y);
        int mvd_bits0 = analyse_mvd_bits(mv_x - pred_mv_x) + analyse_mvd_bits(mv_y - pred_mv_y);
        int64_t cost = analyse_satd_cost(dsp, src_mb, src_stride,
                                         ref, ref_stride,
                                         mb_x * 16, mb_y * 16, 16, 16,
                                         pic_w, pic_h, mv_x, mv_y, mvd_bits0, qp);

        if (ref1)
        {
            // ref1 早停 (x264 式): ref0 已匹配极好 (cost < Skip 代价的 1/4) 时,
            // 更早参考帧的收益可忽略, 省去一整套 16x16 整数+分数搜索
            if (cost < skip_satd_cost >> 2)
                mb_best_ref_idx = 0;
            else
            {
            int mv1_x, mv1_y;
            analyse_me_partition(dsp, src_mb, src_stride,
                                 ref1, ref1_stride,
                                 mb_x * 16, mb_y * 16, 16, 16,
                                 pic_w, pic_h, search_range,
                                 qp, pred1_mv_x, pred1_mv_y,
                                 hp1, &mv1_x, &mv1_y);
            int mvd_bits1 = analyse_mvd_bits(mv1_x - pred1_mv_x) + analyse_mvd_bits(mv1_y - pred1_mv_y);
            int64_t cost1 = analyse_satd_cost(dsp, src_mb, src_stride,
                                              ref1, ref1_stride,
                                              mb_x * 16, mb_y * 16, 16, 16,
                                              pic_w, pic_h, mv1_x, mv1_y, mvd_bits1, qp);
            cost1 += analyse_rd_cost(0, 1, qp);   // ref_idx=1 的语法开销
            if (cost1 < cost)
            {
                cost = cost1;
                mv_x = mv1_x;
                mv_y = mv1_y;
                mb_best_ref_idx = 1;
            }
            }
        }

        if (cost < result->rd_cost || result->satd > 0)
        {
            result->is_skip = 0;
            result->mb_type = 1;
            result->mvs[0][0].x = (int16_t)mv_x;
            result->mvs[0][0].y = (int16_t)mv_y;
            result->ref_idx[0][0] = mb_best_ref_idx;
            result->rd_cost = cost;
            result->satd = (int)cost;
        }
    }

    // 子分区与预测生成都沿用 P_16x16 阶段选出的参考帧
    const uint8_t* mb_ref        = mb_best_ref_idx ? ref1 : ref;
    int             mb_ref_stride = mb_best_ref_idx ? ref1_stride : ref_stride;
    hpel_planes_t   mb_hp = mb_best_ref_idx ? hp1 : hp0;
    int mb_ref_mvp_x = mb_best_ref_idx ? pred1_mv_x : pred_mv_x;
    int mb_ref_mvp_y = mb_best_ref_idx ? pred1_mv_y : pred_mv_y;

    //==================================================================
    // Early termination: 如果 16x16 相比 Skip 改善不大, 跳过更细分区
    // 改善阈值: Skip cost 的 90% (即 16x16 仅比 Skip 好 10% 以内)
    // 此时更细分区带来的收益通常不足以抵消额外码率开销
    //==================================================================
    int do_sub_partitions = 1;
    {
        // Skip 代价与 rd_cost 同为 SATD 尺度, 可直接比较
        int64_t skip_cost = skip_satd_cost;
        // 16x16 匹配已极好 (cost < Skip 代价的一半) 时, 子分区收益可忽略
        // (x264 式决策早停: 完美匹配块的更细分区通常只增加语法开销)
        if (result->rd_cost < skip_cost >> 1)
            do_sub_partitions = 0;
        // 如果当前最佳 cost (16x16 或 Skip) 已经足够好, 跳过子分区
        else if (result->rd_cost < skip_cost - (skip_cost >> 3))
        {
            // 16x16 比 Skip 好很多, 可能值得尝试子分区
            do_sub_partitions = 1;
        }
        else if (result->is_skip)
        {
            // Skip 仍然最优且 16x16 改善不大, 跳过子分区
            // 但如果 16x16 cost 与 Skip 接近, 仍尝试 (因为有 MV 可能更好)
            do_sub_partitions = 0;
        }
    }

    // 快速档: 帧间限 16x16 (param.sub_partition_disable), 任何早退分支不重新启用
    if (g_ana_sub_partition_disable)
        do_sub_partitions = 0;

    if (do_sub_partitions)
    {
    //==================================================================
    // 步骤 3: 尝试 P_16x8 (2 个 16x8 分区)
    // 上块使用帧级 MVP, 下块使用上块 MV 作为预测 (空间相关性)
    //==================================================================
    {
        int mv0_x, mv0_y, mv1_x, mv1_y;
        analyse_me_partition(dsp, src_mb, src_stride,
                             mb_ref, mb_ref_stride,
                             mb_x * 16, mb_y * 16, 16, 8,
                             pic_w, pic_h, search_range,
                             qp, mb_ref_mvp_x, mb_ref_mvp_y,
                             mb_hp, &mv0_x, &mv0_y);
        const uint8_t* src_bot = src_mb + 8 * src_stride;
        // 下块 MVP = 上块 MV (空间相邻, 运动通常一致)
        analyse_me_partition(dsp, src_bot, src_stride,
                             mb_ref, mb_ref_stride,
                             mb_x * 16, mb_y * 16 + 8, 16, 8,
                             pic_w, pic_h, search_range,
                             qp, mv0_x, mv0_y,
                             mb_hp, &mv1_x, &mv1_y);
        // 各分区 SATD 代价 (与 16x16 同尺度)
        int bits0 = analyse_mvd_bits(mv0_x - mb_ref_mvp_x) + analyse_mvd_bits(mv0_y - mb_ref_mvp_y);
        int bits1 = analyse_mvd_bits(mv1_x - mv0_x) + analyse_mvd_bits(mv1_y - mv0_y);
        int64_t cost = analyse_satd_cost(dsp, src_mb, src_stride,
                                         mb_ref, mb_ref_stride,
                                         mb_x * 16, mb_y * 16, 16, 8,
                                         pic_w, pic_h, mv0_x, mv0_y, bits0, qp)
                     + analyse_satd_cost(dsp, src_bot, src_stride,
                                         mb_ref, mb_ref_stride,
                                         mb_x * 16, mb_y * 16 + 8, 16, 8,
                                         pic_w, pic_h, mv1_x, mv1_y, bits1, qp)
                     + analyse_rd_cost(0, 4, qp);

        if (cost < result->rd_cost)
        {
            result->is_skip = 0;
            result->mb_type = 2;
            result->mvs[0][0].x = (int16_t)mv0_x;
            result->mvs[0][0].y = (int16_t)mv0_y;
            result->mvs[0][1].x = (int16_t)mv1_x;
            result->mvs[0][1].y = (int16_t)mv1_y;
            result->ref_idx[0][0] = mb_best_ref_idx;
            result->ref_idx[0][1] = mb_best_ref_idx;
            result->rd_cost = cost;
            // result->satd 由步骤 6 以实际预测重算 (skip 时为步骤 1 的 SAD)
        }
    }

    //==================================================================
    // 步骤 4: 尝试 P_8x16 (2 个 8x16 分区)
    // 左块使用帧级 MVP, 右块使用左块 MV 作为预测
    //==================================================================
    {
        int mv0_x, mv0_y, mv1_x, mv1_y;
        analyse_me_partition(dsp, src_mb, src_stride,
                             mb_ref, mb_ref_stride,
                             mb_x * 16, mb_y * 16, 8, 16,
                             pic_w, pic_h, search_range,
                             qp, mb_ref_mvp_x, mb_ref_mvp_y,
                             mb_hp, &mv0_x, &mv0_y);
        const uint8_t* src_right = src_mb + 8;
        // 右块 MVP = 左块 MV
        analyse_me_partition(dsp, src_right, src_stride,
                             mb_ref, mb_ref_stride,
                             mb_x * 16 + 8, mb_y * 16, 8, 16,
                             pic_w, pic_h, search_range,
                             qp, mv0_x, mv0_y,
                             mb_hp, &mv1_x, &mv1_y);
        // 各分区 SATD 代价 (与 16x16 同尺度)
        int bits0 = analyse_mvd_bits(mv0_x - mb_ref_mvp_x) + analyse_mvd_bits(mv0_y - mb_ref_mvp_y);
        int bits1 = analyse_mvd_bits(mv1_x - mv0_x) + analyse_mvd_bits(mv1_y - mv0_y);
        int64_t cost = analyse_satd_cost(dsp, src_mb, src_stride,
                                         mb_ref, mb_ref_stride,
                                         mb_x * 16, mb_y * 16, 8, 16,
                                         pic_w, pic_h, mv0_x, mv0_y, bits0, qp)
                     + analyse_satd_cost(dsp, src_right, src_stride,
                                         mb_ref, mb_ref_stride,
                                         mb_x * 16 + 8, mb_y * 16, 8, 16,
                                         pic_w, pic_h, mv1_x, mv1_y, bits1, qp)
                     + analyse_rd_cost(0, 4, qp);

        if (cost < result->rd_cost)
        {
            result->is_skip = 0;
            result->mb_type = 3;
            result->mvs[0][0].x = (int16_t)mv0_x;
            result->mvs[0][0].y = (int16_t)mv0_y;
            result->mvs[0][1].x = (int16_t)mv1_x;
            result->mvs[0][1].y = (int16_t)mv1_y;
            result->ref_idx[0][0] = mb_best_ref_idx;
            result->ref_idx[0][1] = mb_best_ref_idx;
            result->rd_cost = cost;
        }
    }

    //==================================================================
    // 步骤 5: 尝试 P_8x8 (4 个 8x8 分区)
    // Early termination: 仅当 16x8/8x16 有改善时才尝试 8x8
    // 每个子块使用前一已搜索子块的 MV 作为预测 (光栅顺序)
    //==================================================================
    if (result->mb_type >= 2) // 16x8 或 8x16 被选中
    {
        int mvs[4][2];
        int64_t total_cost = 0;
        int last_mv_x = mb_ref_mvp_x, last_mv_y = mb_ref_mvp_y;  // 初始用所选参考的 MVP
        for (int blk = 0; blk < 4; blk++)
        {
            int bx = (blk & 1) * 8;
            int by = (blk >> 1) * 8;
            const uint8_t* blk_src = src_mb + by * src_stride + bx;
            analyse_me_partition(dsp, blk_src, src_stride,
                                 mb_ref, mb_ref_stride,
                                 mb_x * 16 + bx, mb_y * 16 + by, 8, 8,
                                 pic_w, pic_h, search_range,
                                 qp, last_mv_x, last_mv_y,
                                 mb_hp, &mvs[blk][0], &mvs[blk][1]);
            int bits = analyse_mvd_bits(mvs[blk][0] - last_mv_x) + analyse_mvd_bits(mvs[blk][1] - last_mv_y);
            total_cost += analyse_satd_cost(dsp, blk_src, src_stride,
                                            mb_ref, mb_ref_stride,
                                            mb_x * 16 + bx, mb_y * 16 + by, 8, 8,
                                            pic_w, pic_h, mvs[blk][0], mvs[blk][1], bits, qp);
            last_mv_x = mvs[blk][0];  // 下一个子块用当前子块 MV 预测
            last_mv_y = mvs[blk][1];
        }
        total_cost += analyse_rd_cost(0, 12, qp);

        if (total_cost < result->rd_cost)
        {
            result->is_skip = 0;
            result->mb_type = 4;
            for (int blk = 0; blk < 4; blk++)
            {
                result->mvs[0][blk].x = (int16_t)mvs[blk][0];
                result->mvs[0][blk].y = (int16_t)mvs[blk][1];
                result->ref_idx[0][blk] = mb_best_ref_idx;
            }
            result->rd_cost = total_cost;
            result->satd = (int)total_cost;
        }
    }
    } // end if (do_sub_partitions)

    //==================================================================
    // 步骤 6: 对选中的非 Skip 模式, 生成预测并计算 CBP
    //==================================================================
    if (!result->is_skip)
    {
        result->cbp = 0;
        int num_partitions = 1;
        if (result->mb_type == 2 || result->mb_type == 3) num_partitions = 2;
        else if (result->mb_type == 4) num_partitions = 4;

        int total_satd = 0;
        for (int p = 0; p < num_partitions; p++)
        {
            int pw = 16, ph = 16;
            int pox = 0, poy = 0;
            if (result->mb_type == 2) { ph = 8;  poy = (p == 1) ? 8 : 0; }
            if (result->mb_type == 3) { pw = 8;  pox = (p == 1) ? 8 : 0; }
            if (result->mb_type == 4) { pw = 8; ph = 8; pox = (p & 1) * 8; poy = (p >> 1) * 8; }

            int mvx = result->mvs[0][p].x;
            int mvy = result->mvs[0][p].y;
            int ref_x = mb_x * 16 + pox + (mvx >> 2);
            int ref_y = mb_y * 16 + poy + (mvy >> 2);

            if (ref_x < 0) ref_x = 0;
            if (ref_y < 0) ref_y = 0;
            if (ref_x + pw > pic_w) ref_x = pic_w - pw;
            if (ref_y + ph > pic_h) ref_y = pic_h - ph;

            // 边界安全的参考块 (上/左边界 + 分数位置, 见 analyse_ref_part)
            uint8_t ebuf[(16 + 4) * (16 + 4)] __attribute__((aligned(16)));
            int rp_stride;
            const uint8_t* ref_part = analyse_ref_part(mb_ref, mb_ref_stride,
                                                       ref_x, ref_y, pw, ph,
                                                       pic_w, pic_h, mvx, mvy,
                                                       ebuf, &rp_stride);

            uint8_t pred[256];
            int pred_stride = pw;
            if ((mvx & 3) == 0 && (mvy & 3) == 0)
            {
                for (int j = 0; j < ph; j++)
                    memcpy(pred + j * pred_stride, ref_part + j * rp_stride, pw);
            }
            else
            {
                dsp->mc_luma(pred, pred_stride, ref_part, rp_stride, mvx & 3, mvy & 3, pw, ph);
            }

            for (int by = 0; by < ph; by += 8)
                for (int bx = 0; bx < pw; bx += 8)
                {
                    int blk_idx = ((poy + by) / 8) * 2 + ((pox + bx) / 8);
                    const uint8_t* blk_src = src_mb + (poy + by) * src_stride + (pox + bx);
                    const uint8_t* blk_pred = pred + by * pred_stride + bx;

                    if (dsp->rdo_mode >= 2)
                    {
                        //--------------------------------------------------
                        // RDO: 比较 "编码残差" vs "不编码残差" 的 RD cost
                        //--------------------------------------------------
                        int16_t level[64];
                        int cbp_block;
                        // 编码残差的 RD cost (含系数位数)
                        int mode_bits = 1;   // CBP flag
                        int64_t rd_with = rdo_encode_block_8x8(dsp,
                                                                blk_src, src_stride,
                                                                blk_pred, pred_stride,
                                                                qp, wqm_buf, mode_bits,
                                                                level, &cbp_block);
                        // 不编码残差的 RD cost (SSD = SAD of pred vs src, 0 系数位)
                        int ssd_without = compute_ssd_8x8(blk_src, src_stride,
                                                           blk_pred, pred_stride);
                        double lambda = xavs_lambda(qp);
                        int64_t lambda_int = xavs_lambda_int(qp);
                        // psy-RD: "不编码残差" 路径也需计算 psy 项 (recon = pred)
                        double psy_without = 0.0;
                        if (dsp->psy_rd_strength > 0.0)
                        {
                            int satd_src = compute_satd_energy_8x8(blk_src, src_stride);
                            int satd_pred = compute_satd_energy_8x8(blk_pred, pred_stride);
                            psy_without = dsp->psy_rd_strength * lambda * (double)(satd_src - satd_pred) / 64.0;
                        }
                        double cost_without = (double)ssd_without + (double)lambda_int - psy_without;
                        if (cost_without < 0.0) cost_without = 0.0;
                        int64_t rd_without = (int64_t)(cost_without + 0.5);

                        if (cbp_block && rd_with < rd_without)
                            result->cbp |= (1 << blk_idx);
                        else
                            result->cbp &= ~(1 << blk_idx);
                    }
                    else
                    {
                        int16_t residual[64];
                        dsp->sub_block_8x8(residual, 8, blk_src, src_stride, blk_pred, pred_stride);
                        int16_t level[64];
                        int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
                        if (has_nnz)
                            result->cbp |= (1 << blk_idx);
                    }

                    total_satd += compute_satd_8x8(blk_pred, pred_stride, blk_src, src_stride);
                }
        }
        result->satd = total_satd;
    }

    return 0;
}

//======================================================================================================================
// B 帧辅助函数 (与 macroblock.c 中的 sym_mv_scale / bd_forward_scale / bd_back_scale 一致)
//======================================================================================================================

static inline mv_t b_sym_mv_scale(mv_t mv_fwd, int scale)
{
    mv_t r;
    r.x = (int16_t)(-((mv_fwd.x * scale + 256) >> 9));
    r.y = (int16_t)(-((mv_fwd.y * scale + 256) >> 9));
    return r;
}

static inline mv_t b_bd_forward_scale(mv_t mv_ref, int dist, int den)
{
    mv_t r;
    int sign, absv;
    sign = mv_ref.x >> 31;
    absv = (mv_ref.x ^ sign) - sign;
    r.x = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    sign = mv_ref.y >> 31;
    absv = (mv_ref.y ^ sign) - sign;
    r.y = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    return r;
}

static inline mv_t b_bd_back_scale(mv_t mv_ref, int dist, int den)
{
    mv_t r;
    int sign, absv;
    sign = mv_ref.x >> 31;
    absv = (mv_ref.x ^ sign) - sign;
    sign = ~sign;
    r.x = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    sign = mv_ref.y >> 31;
    absv = (mv_ref.y ^ sign) - sign;
    sign = ~sign;
    r.y = (int16_t)((((den * (1 + absv * dist) - 1) >> 14) ^ sign) - sign);
    return r;
}

// B 帧预测生成 (决策用) — 必须与宏块编码 MC (mc_luma_safe) 完全同语义:
// 整数 MV memcpy / 分数 MV 插值 / 越界 MV 边缘扩展 clamp 均由 mc_luma_safe 统一处理。
// 旧实现自创 clamp [-6, pic_w-10] 与编码 MC 的边缘扩展语义不同, 边界 MV 时
// 决策用的预测与实际编码预测不一致, 导致 B 帧 RD 决策偏差与 CBP 判定失准
static void b_gen_pred_luma_16x16(const dsp_funcs_t* dsp,
                                    const uint8_t* ref_pad, int ref_pad_stride,
                                    int mb_x, int mb_y, int mvx, int mvy,
                                    int pic_w, int pic_h,
                                    uint8_t* pred)
{
    int int_x = mb_x * 16 + (mvx >> 2);
    int int_y = mb_y * 16 + (mvy >> 2);
    dsp->mc_luma_safe(pred, 16, ref_pad, ref_pad_stride,
                      int_x, int_y, mvx, mvy, pic_w, pic_h, 16, 16);
}

static void b_gen_pred_luma_8x8(const dsp_funcs_t* dsp,
                                   const uint8_t* ref_pad, int ref_pad_stride,
                                   int mb_x, int mb_y, int blk_idx,
                                   int mvx, int mvy,
                                   int pic_w, int pic_h,
                                   uint8_t* pred)
{
    int blk_x = (blk_idx & 1) * 8;
    int blk_y = (blk_idx >> 1) * 8;
    int int_x = mb_x * 16 + blk_x + (mvx >> 2);
    int int_y = mb_y * 16 + blk_y + (mvy >> 2);
    dsp->mc_luma_safe(pred, 8, ref_pad, ref_pad_stride,
                      int_x, int_y, mvx, mvy, pic_w, pic_h, 8, 8);
}

//======================================================================================================================
// analyse_b_mb: 分析 B 帧宏块 (B 帧模式决策: 前向/后向/对称/双向)
//======================================================================================================================
int analyse_b_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                 const uint8_t* src, int src_stride,
                 const uint8_t* ref_fwd, int ref_fwd_stride,
                 const uint8_t* ref_bwd, int ref_bwd_stride,
                 const uint8_t* ref_fwd_pad, int ref_fwd_pad_stride,
                 const uint8_t* ref_bwd_pad, int ref_bwd_pad_stride,
                 int pic_w, int pic_h,
                 const enc_col_mvs* col_mvs, int col_mb_width,
                 int ref_dist0, int ref_dist1,
                 const enc_frame* bwd_ref_frame,
                 int back_mv_scale,
                 analyse_result_t* result, int qp, int search_range,
                 int pred_mv_fwd_x, int pred_mv_fwd_y,
                 int pred_mv_bwd_x, int pred_mv_bwd_y,
                 hpel_planes_t hp_fwd, hpel_planes_t hp_bwd)
{
    memset(result, 0, sizeof(analyse_result_t));
    result->qp = qp;
    mc_set_me_qp(qp);   // 1/4 早停阈值按 QP 缩放 (与 P 帧一致)

    const uint8_t* src_mb = src + (mb_y * 16) * src_stride + mb_x * 16;

    uint8_t wqm_buf[64];
    get_default_wqm(wqm_buf);

    int fwd_mx = 0, fwd_my = 0, fwd_sad = INT32_MAX;
    dsp->motion_search_integer_ex(src_mb, src_stride, ref_fwd, ref_fwd_stride,
                          mb_x * 16, mb_y * 16, 16, 16,
                          search_range, dsp->me_method, pic_w, pic_h,
                          pred_mv_fwd_x, pred_mv_fwd_y,
                          &fwd_mx, &fwd_my, &fwd_sad);
    dsp->motion_search_fractional(src_mb, src_stride, ref_fwd, ref_fwd_stride,
                             mb_x * 16, mb_y * 16, 16, 16,
                             pic_w, pic_h, hp_fwd, &fwd_mx, &fwd_my, &fwd_sad);
    // 注: 曾实验 MVD 语法代价进 RD (FWD/BCK/SYM), 1080p 滚动纹理内容净负收益
    // (码率 +5.7%/PSNR -0.22dB) — 该内容 MVD 是纹理运动的真实信息量, 惩罚大 MVD
    // 即决策劣化, 与 macroblock.c 中 MVD-Skip 教训同源
    int64_t cost_fwd = analyse_rd_cost(fwd_sad, 4, qp);

    int bwd_mx = 0, bwd_my = 0, bwd_sad = INT32_MAX;
    dsp->motion_search_integer_ex(src_mb, src_stride, ref_bwd, ref_bwd_stride,
                          mb_x * 16, mb_y * 16, 16, 16,
                          search_range, dsp->me_method, pic_w, pic_h,
                          pred_mv_bwd_x, pred_mv_bwd_y,
                          &bwd_mx, &bwd_my, &bwd_sad);
    dsp->motion_search_fractional(src_mb, src_stride, ref_bwd, ref_bwd_stride,
                             mb_x * 16, mb_y * 16, 16, 16,
                             pic_w, pic_h, hp_bwd, &bwd_mx, &bwd_my, &bwd_sad);
    int64_t cost_bwd = analyse_rd_cost(bwd_sad, 4, qp);

    int64_t cost_sym = INT64_MAX;
    int sym_sad = INT32_MAX;
    {
        mv_t fwd_mv = { (int16_t)fwd_mx, (int16_t)fwd_my };
        mv_t bwd_mv_sym = b_sym_mv_scale(fwd_mv, back_mv_scale);

        uint8_t pred_fwd[256], pred_bwd[256];
        b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                              fwd_mx, fwd_my, pic_w, pic_h, pred_fwd);
        b_gen_pred_luma_16x16(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y,
                              bwd_mv_sym.x, bwd_mv_sym.y, pic_w, pic_h, pred_bwd);

        sym_sad = 0;
        for (int j = 0; j < 16; j++)
            for (int i = 0; i < 16; i++)
            {
                int avg = (pred_fwd[j * 16 + i] + pred_bwd[j * 16 + i] + 1) >> 1;
                sym_sad += abs(avg - (int)src_mb[j * src_stride + i]);
            }
        cost_sym = analyse_rd_cost(sym_sad, 4, qp);
    }

    int64_t cost_direct = INT64_MAX;
    int64_t cost_skip = INT64_MAX;
    int direct_sad = INT32_MAX;
    if (col_mvs && bwd_ref_frame)
    {
        const enc_col_mvs* col_mb_entry = col_mvs + mb_y * col_mb_width + mb_x;
        direct_sad = 0;

        for (int blk = 0; blk < 4; blk++)
        {
            int blk_x = (blk & 1) * 8;
            int blk_y = (blk >> 1) * 8;
            const uint8_t* blk_src = src_mb + blk_y * src_stride + blk_x;

            int col_ref_idx = col_mb_entry->ref_idxs[blk];
            mv_t fwd_mv_d, bwd_mv_d;

            if (col_ref_idx < 0)
            {
                fwd_mv_d.x = 0; fwd_mv_d.y = 0;
                bwd_mv_d.x = 0; bwd_mv_d.y = 0;
            }
            else
            {
                mv_t mv_ref;
                mv_ref.x = col_mb_entry->mvs[blk][0];
                mv_ref.y = col_mb_entry->mvs[blk][1];
                int dist_den = bwd_ref_frame->bd_dist[0][col_ref_idx];
                fwd_mv_d = b_bd_forward_scale(mv_ref, ref_dist0, dist_den);
                bwd_mv_d = b_bd_back_scale(mv_ref, ref_dist1, dist_den);
            }

            uint8_t pred_f[64], pred_b[64];
            b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blk,
                                fwd_mv_d.x, fwd_mv_d.y, pic_w, pic_h, pred_f);
            b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blk,
                                bwd_mv_d.x, bwd_mv_d.y, pic_w, pic_h, pred_b);

            for (int j = 0; j < 8; j++)
                for (int i = 0; i < 8; i++)
                {
                    int avg = (pred_f[j * 8 + i] + pred_b[j * 8 + i] + 1) >> 1;
                    direct_sad += abs(avg - (int)blk_src[j * src_stride + i]);
                }
        }

        int direct_cbp = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            int bx = blk & 1;
            int by = blk >> 1;
            const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;

            mv_t fwd_mv, bwd_mv;
            int col_ref_idx = col_mb_entry->ref_idxs[blk];
            if (col_ref_idx < 0) { fwd_mv.x=0; fwd_mv.y=0; bwd_mv.x=0; bwd_mv.y=0; }
            else {
                mv_t mv_ref; mv_ref.x=col_mb_entry->mvs[blk][0]; mv_ref.y=col_mb_entry->mvs[blk][1];
                int dist_den = bwd_ref_frame->bd_dist[0][col_ref_idx];
                fwd_mv = b_bd_forward_scale(mv_ref, ref_dist0, dist_den);
                bwd_mv = b_bd_back_scale(mv_ref, ref_dist1, dist_den);
            }
            uint8_t pred_f[64], pred_b[64];
            b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blk,
                                fwd_mv.x, fwd_mv.y, pic_w, pic_h, pred_f);
            b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blk,
                                bwd_mv.x, bwd_mv.y, pic_w, pic_h, pred_b);
            uint8_t pred_avg[64];
            for (int j = 0; j < 8; j++)
                for (int i = 0; i < 8; i++)
                    pred_avg[j*8+i] = (uint8_t)((pred_f[j*8+i] + pred_b[j*8+i] + 1) >> 1);

            int16_t residual[64];
            dsp->sub_block_8x8(residual, 8, blk_src, src_stride, pred_avg, 8);
            int16_t level[64];
            int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
            if (has_nnz) direct_cbp |= (1 << blk);
        }

        if (direct_cbp == 0)
            cost_skip = (int64_t)direct_sad;
        else
            cost_skip = INT64_MAX;
        
        cost_direct = analyse_rd_cost(direct_sad, 4, qp);
        result->cbp = direct_cbp;
    }

    int best_mode = B_MB_16x16_L0;
    int best_pred_flag = B_PRED_FWD;
    int64_t best_cost = cost_fwd;
    int best_sad = fwd_sad;

    if (cost_skip < best_cost)    { best_cost = cost_skip;    best_mode = B_MB_SKIP;      best_pred_flag = 0;            best_sad = direct_sad; }
    if (cost_direct < best_cost)  { best_cost = cost_direct;  best_mode = B_MB_DIRECT;    best_pred_flag = 0;            best_sad = direct_sad; }
    if (cost_fwd < best_cost)     { best_cost = cost_fwd;     best_mode = B_MB_16x16_L0;  best_pred_flag = B_PRED_FWD;  best_sad = fwd_sad; }
    if (cost_bwd < best_cost)     { best_cost = cost_bwd;     best_mode = B_MB_16x16_L1;  best_pred_flag = B_PRED_BCK;  best_sad = bwd_sad; }
    if (cost_sym < best_cost)     { best_cost = cost_sym;     best_mode = B_MB_16x16_SYM; best_pred_flag = B_PRED_SYM;  best_sad = sym_sad; }

    //==================================================================
    // B_16x8 / B_8x16 子分区模式分析
    // 对每个分区尝试 FWD/BCK/SYM 方向, 选择最优组合
    // 仅当 16x16 最优代价较高时尝试 (避免简单块的额外开销)
    //==================================================================
    int best_b16x8_pred0 = 0, best_b16x8_pred1 = 0;
    int64_t cost_b16x8 = INT64_MAX;
    int best_b8x16_pred0 = 0, best_b8x16_pred1 = 0;
    int64_t cost_b8x16 = INT64_MAX;

    // 仅在 16x16 代价不够好时尝试子分区 (阈值: 16x16 SAD > 256, 即每像素 > 1)
    if (best_sad > 256)
    {
        //=== B_16x8: 上下两个 16x8 分区 ===
        {
            int p0_pred = 0, p1_pred = 0;
            int64_t p0_cost = INT64_MAX, p1_cost = INT64_MAX;
            int p0_mx = 0, p0_my = 0, p1_mx = 0, p1_my = 0;

            // 分区 0 (top 16x8): rows 0-7
            {
                const uint8_t* p_src = src_mb;
                int p_sad_fwd = INT32_MAX, p_sad_bwd = INT32_MAX;
                int p_fwd_mx = 0, p_fwd_my = 0, p_bwd_mx = 0, p_bwd_my = 0;

                dsp->motion_search_integer_ex(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16, 16, 8,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_fwd_x, pred_mv_fwd_y,
                    &p_fwd_mx, &p_fwd_my, &p_sad_fwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16, 16, 8,
                    pic_w, pic_h, hp_fwd, &p_fwd_mx, &p_fwd_my, &p_sad_fwd);

                dsp->motion_search_integer_ex(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16, 16, 8,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_bwd_x, pred_mv_bwd_y,
                    &p_bwd_mx, &p_bwd_my, &p_sad_bwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16, 16, 8,
                    pic_w, pic_h, hp_bwd, &p_bwd_mx, &p_bwd_my, &p_sad_bwd);

                // SYM: 使用前向 MV, 后向 = sym_scale(fwd_mv)
                mv_t fwd_mv_p0 = { (int16_t)p_fwd_mx, (int16_t)p_fwd_my };
                mv_t bwd_mv_sym_p0 = b_sym_mv_scale(fwd_mv_p0, back_mv_scale);
                uint8_t pred_f[128], pred_b[128];
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 0,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f);
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 1,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f + 64);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 0,
                                    bwd_mv_sym_p0.x, bwd_mv_sym_p0.y, pic_w, pic_h, pred_b);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 1,
                                    bwd_mv_sym_p0.x, bwd_mv_sym_p0.y, pic_w, pic_h, pred_b + 64);
                int sym_sad_p0 = 0;
                for (int j = 0; j < 8; j++)
                    for (int i = 0; i < 16; i++)
                    {
                        int blk = (i < 8) ? 0 : 1;
                        int li = i % 8;
                        int avg = (pred_f[blk * 64 + j * 8 + li] + pred_b[blk * 64 + j * 8 + li] + 1) >> 1;
                        sym_sad_p0 += abs(avg - (int)p_src[j * src_stride + i]);
                    }

                int64_t c_fwd = analyse_rd_cost(p_sad_fwd, 5, qp);
                int64_t c_bwd = analyse_rd_cost(p_sad_bwd, 5, qp);
                int64_t c_sym = analyse_rd_cost(sym_sad_p0, 5, qp);

                if (c_fwd <= c_bwd && c_fwd <= c_sym) { p0_cost = c_fwd; p0_pred = B_PRED_FWD; p0_mx = p_fwd_mx; p0_my = p_fwd_my; }
                else if (c_bwd <= c_sym)              { p0_cost = c_bwd; p0_pred = B_PRED_BCK; p0_mx = p_bwd_mx; p0_my = p_bwd_my; }
                else                                  { p0_cost = c_sym; p0_pred = B_PRED_SYM; p0_mx = p_fwd_mx; p0_my = p_fwd_my; }
            }

            // 分区 1 (bottom 16x8): rows 8-15
            {
                const uint8_t* p_src = src_mb + 8 * src_stride;
                int p_sad_fwd = INT32_MAX, p_sad_bwd = INT32_MAX;
                int p_fwd_mx = 0, p_fwd_my = 0, p_bwd_mx = 0, p_bwd_my = 0;

                dsp->motion_search_integer_ex(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16 + 8, 16, 8,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_fwd_x, pred_mv_fwd_y,
                    &p_fwd_mx, &p_fwd_my, &p_sad_fwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16 + 8, 16, 8,
                    pic_w, pic_h, hp_fwd, &p_fwd_mx, &p_fwd_my, &p_sad_fwd);

                dsp->motion_search_integer_ex(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16 + 8, 16, 8,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_bwd_x, pred_mv_bwd_y,
                    &p_bwd_mx, &p_bwd_my, &p_sad_bwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16 + 8, 16, 8,
                    pic_w, pic_h, hp_bwd, &p_bwd_mx, &p_bwd_my, &p_sad_bwd);

                // SYM
                mv_t fwd_mv_p1 = { (int16_t)p_fwd_mx, (int16_t)p_fwd_my };
                mv_t bwd_mv_sym_p1 = b_sym_mv_scale(fwd_mv_p1, back_mv_scale);
                uint8_t pred_f[128], pred_b[128];
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 2,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f);
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 3,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f + 64);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 2,
                                    bwd_mv_sym_p1.x, bwd_mv_sym_p1.y, pic_w, pic_h, pred_b);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 3,
                                    bwd_mv_sym_p1.x, bwd_mv_sym_p1.y, pic_w, pic_h, pred_b + 64);
                int sym_sad_p1 = 0;
                for (int j = 0; j < 8; j++)
                    for (int i = 0; i < 16; i++)
                    {
                        int blk = (i < 8) ? 0 : 1;
                        int li = i % 8;
                        int avg = (pred_f[blk * 64 + j * 8 + li] + pred_b[blk * 64 + j * 8 + li] + 1) >> 1;
                        sym_sad_p1 += abs(avg - (int)p_src[j * src_stride + i]);
                    }

                int64_t c_fwd = analyse_rd_cost(p_sad_fwd, 5, qp);
                int64_t c_bwd = analyse_rd_cost(p_sad_bwd, 5, qp);
                int64_t c_sym = analyse_rd_cost(sym_sad_p1, 5, qp);

                if (c_fwd <= c_bwd && c_fwd <= c_sym) { p1_cost = c_fwd; p1_pred = B_PRED_FWD; p1_mx = p_fwd_mx; p1_my = p_fwd_my; }
                else if (c_bwd <= c_sym)              { p1_cost = c_bwd; p1_pred = B_PRED_BCK; p1_mx = p_bwd_mx; p1_my = p_bwd_my; }
                else                                  { p1_cost = c_sym; p1_pred = B_PRED_SYM; p1_mx = p_fwd_mx; p1_my = p_fwd_my; }
            }

            cost_b16x8 = p0_cost + p1_cost;
            best_b16x8_pred0 = p0_pred;
            best_b16x8_pred1 = p1_pred;
            // 保存分区 MV 到 result (分区0: mvs[*][0], 分区1: mvs[*][1])
            if (p0_pred == B_PRED_FWD || p0_pred == B_PRED_SYM) { result->mvs[0][0].x = (int16_t)p0_mx; result->mvs[0][0].y = (int16_t)p0_my; }
            if (p0_pred == B_PRED_BCK) { result->mvs[1][0].x = (int16_t)p0_mx; result->mvs[1][0].y = (int16_t)p0_my; }
            if (p1_pred == B_PRED_FWD || p1_pred == B_PRED_SYM) { result->mvs[0][1].x = (int16_t)p1_mx; result->mvs[0][1].y = (int16_t)p1_my; }
            if (p1_pred == B_PRED_BCK) { result->mvs[1][1].x = (int16_t)p1_mx; result->mvs[1][1].y = (int16_t)p1_my; }
        }

        //=== B_8x16: 左右两个 8x16 分区 ===
        {
            int p0_pred = 0, p1_pred = 0;
            int64_t p0_cost = INT64_MAX, p1_cost = INT64_MAX;
            int p0_mx = 0, p0_my = 0, p1_mx = 0, p1_my = 0;

            // 分区 0 (left 8x16): cols 0-7
            {
                const uint8_t* p_src = src_mb;
                int p_sad_fwd = INT32_MAX, p_sad_bwd = INT32_MAX;
                int p_fwd_mx = 0, p_fwd_my = 0, p_bwd_mx = 0, p_bwd_my = 0;

                dsp->motion_search_integer_ex(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16, 8, 16,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_fwd_x, pred_mv_fwd_y,
                    &p_fwd_mx, &p_fwd_my, &p_sad_fwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16, mb_y * 16, 8, 16,
                    pic_w, pic_h, hp_fwd, &p_fwd_mx, &p_fwd_my, &p_sad_fwd);

                dsp->motion_search_integer_ex(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16, 8, 16,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_bwd_x, pred_mv_bwd_y,
                    &p_bwd_mx, &p_bwd_my, &p_sad_bwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16, mb_y * 16, 8, 16,
                    pic_w, pic_h, hp_bwd, &p_bwd_mx, &p_bwd_my, &p_sad_bwd);

                // SYM
                mv_t fwd_mv_p0 = { (int16_t)p_fwd_mx, (int16_t)p_fwd_my };
                mv_t bwd_mv_sym_p0 = b_sym_mv_scale(fwd_mv_p0, back_mv_scale);
                uint8_t pred_f[128], pred_b[128];
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 0,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f);
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 2,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f + 64);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 0,
                                    bwd_mv_sym_p0.x, bwd_mv_sym_p0.y, pic_w, pic_h, pred_b);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 2,
                                    bwd_mv_sym_p0.x, bwd_mv_sym_p0.y, pic_w, pic_h, pred_b + 64);
                int sym_sad_p0 = 0;
                for (int j = 0; j < 16; j++)
                    for (int i = 0; i < 8; i++)
                    {
                        int blk = (j < 8) ? 0 : 1;
                        int lj = j % 8;
                        int avg = (pred_f[blk * 64 + lj * 8 + i] + pred_b[blk * 64 + lj * 8 + i] + 1) >> 1;
                        sym_sad_p0 += abs(avg - (int)p_src[j * src_stride + i]);
                    }

                int64_t c_fwd = analyse_rd_cost(p_sad_fwd, 5, qp);
                int64_t c_bwd = analyse_rd_cost(p_sad_bwd, 5, qp);
                int64_t c_sym = analyse_rd_cost(sym_sad_p0, 5, qp);

                if (c_fwd <= c_bwd && c_fwd <= c_sym) { p0_cost = c_fwd; p0_pred = B_PRED_FWD; p0_mx = p_fwd_mx; p0_my = p_fwd_my; }
                else if (c_bwd <= c_sym)              { p0_cost = c_bwd; p0_pred = B_PRED_BCK; p0_mx = p_bwd_mx; p0_my = p_bwd_my; }
                else                                  { p0_cost = c_sym; p0_pred = B_PRED_SYM; p0_mx = p_fwd_mx; p0_my = p_fwd_my; }
            }

            // 分区 1 (right 8x16): cols 8-15
            {
                const uint8_t* p_src = src_mb + 8;
                int p_sad_fwd = INT32_MAX, p_sad_bwd = INT32_MAX;
                int p_fwd_mx = 0, p_fwd_my = 0, p_bwd_mx = 0, p_bwd_my = 0;

                dsp->motion_search_integer_ex(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16 + 8, mb_y * 16, 8, 16,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_fwd_x, pred_mv_fwd_y,
                    &p_fwd_mx, &p_fwd_my, &p_sad_fwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_fwd, ref_fwd_stride,
                    mb_x * 16 + 8, mb_y * 16, 8, 16,
                    pic_w, pic_h, hp_fwd, &p_fwd_mx, &p_fwd_my, &p_sad_fwd);

                dsp->motion_search_integer_ex(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16 + 8, mb_y * 16, 8, 16,
                    search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_bwd_x, pred_mv_bwd_y,
                    &p_bwd_mx, &p_bwd_my, &p_sad_bwd);
                dsp->motion_search_fractional(p_src, src_stride, ref_bwd, ref_bwd_stride,
                    mb_x * 16 + 8, mb_y * 16, 8, 16,
                    pic_w, pic_h, hp_bwd, &p_bwd_mx, &p_bwd_my, &p_sad_bwd);

                // SYM
                mv_t fwd_mv_p1 = { (int16_t)p_fwd_mx, (int16_t)p_fwd_my };
                mv_t bwd_mv_sym_p1 = b_sym_mv_scale(fwd_mv_p1, back_mv_scale);
                uint8_t pred_f[128], pred_b[128];
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 1,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f);
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, 3,
                                    p_fwd_mx, p_fwd_my, pic_w, pic_h, pred_f + 64);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 1,
                                    bwd_mv_sym_p1.x, bwd_mv_sym_p1.y, pic_w, pic_h, pred_b);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, 3,
                                    bwd_mv_sym_p1.x, bwd_mv_sym_p1.y, pic_w, pic_h, pred_b + 64);
                int sym_sad_p1 = 0;
                for (int j = 0; j < 16; j++)
                    for (int i = 0; i < 8; i++)
                    {
                        int blk = (j < 8) ? 0 : 1;
                        int lj = j % 8;
                        int avg = (pred_f[blk * 64 + lj * 8 + i] + pred_b[blk * 64 + lj * 8 + i] + 1) >> 1;
                        sym_sad_p1 += abs(avg - (int)p_src[j * src_stride + i]);
                    }

                int64_t c_fwd = analyse_rd_cost(p_sad_fwd, 5, qp);
                int64_t c_bwd = analyse_rd_cost(p_sad_bwd, 5, qp);
                int64_t c_sym = analyse_rd_cost(sym_sad_p1, 5, qp);

                if (c_fwd <= c_bwd && c_fwd <= c_sym) { p1_cost = c_fwd; p1_pred = B_PRED_FWD; p1_mx = p_fwd_mx; p1_my = p_fwd_my; }
                else if (c_bwd <= c_sym)              { p1_cost = c_bwd; p1_pred = B_PRED_BCK; p1_mx = p_bwd_mx; p1_my = p_bwd_my; }
                else                                  { p1_cost = c_sym; p1_pred = B_PRED_SYM; p1_mx = p_fwd_mx; p1_my = p_fwd_my; }
            }

            cost_b8x16 = p0_cost + p1_cost;
            best_b8x16_pred0 = p0_pred;
            best_b8x16_pred1 = p1_pred;
            // 保存分区 MV 到 result (分区0: mvs[*][0], 分区1: mvs[*][1])
            if (p0_pred == B_PRED_FWD || p0_pred == B_PRED_SYM) { result->mvs[0][0].x = (int16_t)p0_mx; result->mvs[0][0].y = (int16_t)p0_my; }
            if (p0_pred == B_PRED_BCK) { result->mvs[1][0].x = (int16_t)p0_mx; result->mvs[1][0].y = (int16_t)p0_my; }
            if (p1_pred == B_PRED_FWD || p1_pred == B_PRED_SYM) { result->mvs[0][1].x = (int16_t)p1_mx; result->mvs[0][1].y = (int16_t)p1_my; }
            if (p1_pred == B_PRED_BCK) { result->mvs[1][1].x = (int16_t)p1_mx; result->mvs[1][1].y = (int16_t)p1_my; }
        }

        // 比较 B_16x8 / B_8x16 与当前最优
        // 子分区额外 bits 开销: mb_type 更大约 +2 bits, 2 个 MVD 对约 +4 bits → 共 +6 bits
        if (cost_b16x8 < best_cost - analyse_rd_cost(0, 6, qp))
        {
            best_cost = cost_b16x8;
            best_mode = -1;  // 标记 B_16x8, 后续通过 pred_flags 映射 mb_type
            best_pred_flag = 0;
            result->b_pred_flags[0] = best_b16x8_pred0;
            result->b_pred_flags[1] = best_b16x8_pred1;
            best_sad = 0;  // 子分区 SAD 不再单独使用
        }
        if (cost_b8x16 < best_cost - analyse_rd_cost(0, 6, qp))
        {
            best_cost = cost_b8x16;
            best_mode = -2;  // 标记 B_8x16
            best_pred_flag = 0;
            result->b_pred_flags[0] = best_b8x16_pred0;
            result->b_pred_flags[1] = best_b8x16_pred1;
            best_sad = 0;
        }

        //=== B_8x8: 4 个 8x8 子块, 每块独立 FWD/BCK/SYM ===
        {
            int blk_preds[4] = {0, 0, 0, 0};
            int blk_mxs[4][2] = {{0,0},{0,0},{0,0},{0,0}};  // [blk][dir] mx
            int blk_mys[4][2] = {{0,0},{0,0},{0,0},{0,0}};  // [blk][dir] my
            int64_t total_cost = 0;

            for (int blk = 0; blk < 4; blk++)
            {
                int bx = blk & 1;
                int by = blk >> 1;
                int blk_x = mb_x * 16 + bx * 8;
                int blk_y = mb_y * 16 + by * 8;
                const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;

                // FWD
                int fwd_mx_b = 0, fwd_my_b = 0, fwd_sad_b = INT32_MAX;
                dsp->motion_search_integer_ex(blk_src, src_stride, ref_fwd, ref_fwd_stride,
                    blk_x, blk_y, 8, 8, search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_fwd_x, pred_mv_fwd_y, &fwd_mx_b, &fwd_my_b, &fwd_sad_b);
                dsp->motion_search_fractional(blk_src, src_stride, ref_fwd, ref_fwd_stride,
                    blk_x, blk_y, 8, 8, pic_w, pic_h, hp_fwd, &fwd_mx_b, &fwd_my_b, &fwd_sad_b);

                // BCK
                int bwd_mx_b = 0, bwd_my_b = 0, bwd_sad_b = INT32_MAX;
                dsp->motion_search_integer_ex(blk_src, src_stride, ref_bwd, ref_bwd_stride,
                    blk_x, blk_y, 8, 8, search_range, dsp->me_method, pic_w, pic_h,
                    pred_mv_bwd_x, pred_mv_bwd_y, &bwd_mx_b, &bwd_my_b, &bwd_sad_b);
                dsp->motion_search_fractional(blk_src, src_stride, ref_bwd, ref_bwd_stride,
                    blk_x, blk_y, 8, 8, pic_w, pic_h, hp_bwd, &bwd_mx_b, &bwd_my_b, &bwd_sad_b);

                // SYM
                mv_t fwd_mv_b = { (int16_t)fwd_mx_b, (int16_t)fwd_my_b };
                mv_t bwd_mv_sym_b = b_sym_mv_scale(fwd_mv_b, back_mv_scale);
                uint8_t pred_f[64], pred_b[64];
                b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blk,
                                    fwd_mx_b, fwd_my_b, pic_w, pic_h, pred_f);
                b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blk,
                                    bwd_mv_sym_b.x, bwd_mv_sym_b.y, pic_w, pic_h, pred_b);
                int sym_sad_b = 0;
                for (int j = 0; j < 8; j++)
                    for (int i = 0; i < 8; i++)
                    {
                        int avg = (pred_f[j*8+i] + pred_b[j*8+i] + 1) >> 1;
                        sym_sad_b += abs(avg - (int)blk_src[j*src_stride+i]);
                    }

                int64_t c_fwd = analyse_rd_cost(fwd_sad_b, 5, qp);
                int64_t c_bwd = analyse_rd_cost(bwd_sad_b, 5, qp);
                int64_t c_sym = analyse_rd_cost(sym_sad_b, 5, qp);

                if (c_fwd <= c_bwd && c_fwd <= c_sym) {
                    total_cost += c_fwd; blk_preds[blk] = B_PRED_FWD;
                    blk_mxs[blk][0] = fwd_mx_b; blk_mys[blk][0] = fwd_my_b;
                } else if (c_bwd <= c_sym) {
                    total_cost += c_bwd; blk_preds[blk] = B_PRED_BCK;
                    blk_mxs[blk][1] = bwd_mx_b; blk_mys[blk][1] = bwd_my_b;
                } else {
                    total_cost += c_sym; blk_preds[blk] = B_PRED_SYM;
                    blk_mxs[blk][0] = fwd_mx_b; blk_mys[blk][0] = fwd_my_b;
                }
            }

            // B_8x8 额外 bits: 4 个 sub_block_type (约 8 bits) + 4 组 MVD (约 +4 bits) = 12 bits
            int64_t cost_b8x8 = total_cost;
            if (cost_b8x8 < best_cost - analyse_rd_cost(0, 12, qp))
            {
                best_cost = cost_b8x8;
                best_mode = B_MB_8x8;
                best_pred_flag = 0;
                for (int i = 0; i < 4; i++) {
                    result->b_pred_flags[i] = blk_preds[i];
                    if (blk_preds[i] == B_PRED_FWD || blk_preds[i] == B_PRED_SYM) {
                        result->mvs[0][i].x = (int16_t)blk_mxs[i][0];
                        result->mvs[0][i].y = (int16_t)blk_mys[i][0];
                    }
                    if (blk_preds[i] == B_PRED_BCK) {
                        result->mvs[1][i].x = (int16_t)blk_mxs[i][1];
                        result->mvs[1][i].y = (int16_t)blk_mys[i][1];
                    }
                }
                best_sad = 0;
            }
        }
    }

    //==================================================================
    // 帧内模式候选 (B_MB_I_8x8)
    // 当所有 inter 模式代价都较高时, 尝试帧内预测
    // 使用 DC 模式 SATD 作为快速估计 (避免完整帧内分析的复杂度)
    //==================================================================
    {
        // 计算 DC 预测的 SATD 作为帧内代价下界
        // DC 预测: 每个像素 = 周围像素均值 (简化: 用 128 作为默认 DC)
        int intra_sad = 0;
        for (int j = 0; j < 16; j++)
            for (int i = 0; i < 16; i++)
                intra_sad += abs((int)src_mb[j * src_stride + i] - 128);

        // 帧内模式 bits 估计: 4*luma_mode(2bit) + chroma_mode(2bit) + cbp(1bit) ≈ 13 bits
        int64_t cost_intra = analyse_rd_cost(intra_sad, 13, qp);

        // 仅当帧内代价显著优于 inter 最优 (12.5% 改善) 时选择帧内
        // (因为帧内模式码率开销更大, 且 B 帧帧内不能用于参考传播)
        if (cost_intra < best_cost - (best_cost >> 3))
        {
            best_cost = cost_intra;
            best_mode = B_MB_I_8x8;
            best_pred_flag = 0;
            best_sad = intra_sad;
            // 帧内模式标记: cbp 将在 macroblock_encode_i 中计算
            result->cbp = 0;  // 占位, 实际 cbp 在编码时确定
            // 设置帧内预测模式为 DC (与代价估计的 128 DC 假设一致)
            for (int i = 0; i < 4; i++)
                result->intra_luma_mode[i] = INTRA_LUMA_DC;
            result->intra_chroma_mode = INTRA_CHROMA_DC;
        }
    }

    //==================================================================
    // 将 B_16x8 (-1) / B_8x16 (-2) 标记转换为标准 mb_type_idx (5-22)
    // g_b_pred_flags 表: 5-22 为 B_16x8/B_8x16, 奇数=16x8, 偶数=8x16
    // 9 种 pred_flag 组合: FWD/FWD=0, BCK/BCK=1, FWD/BCK=2, BCK/FWD=3,
    //                       FWD/SYM=4, BCK/SYM=5, SYM/FWD=6, SYM/BCK=7, SYM/SYM=8
    //==================================================================
    if (best_mode == -1 || best_mode == -2)
    {
        // pred_flag 组合到 combo_idx 的映射 (3x3 = 9 种)
        static const int pred_combo_idx[4][4] = {
            // pred0 \ pred1:  0(Dir)  1(FWD)  2(BCK)  3(SYM)
            { 0, 0, 1, 8 },  // 0(Dir): 不应出现
            { 0, 0, 2, 4 },  // 1(FWD)
            { 1, 3, 1, 5 },  // 2(BCK)
            { 8, 6, 7, 8 },  // 3(SYM)
        };
        int p0 = result->b_pred_flags[0];
        int p1 = result->b_pred_flags[1];
        int combo = pred_combo_idx[p0][p1];
        if (best_mode == -1)
            best_mode = B_MB_16x8_BASE + combo * 2;      // 5,7,9,11,13,15,17,19,21
        else
            best_mode = B_MB_8x16_BASE + combo * 2;      // 6,8,10,12,14,16,18,20,22
    }

    result->b_mb_type = best_mode;
    result->b_pred_flag = best_pred_flag;
    result->is_skip = (best_mode == B_MB_SKIP) ? 1 : 0;
    result->rd_cost = best_cost;
    result->satd = best_sad;

    //==================================================================
    // 存储运动矢量和参考帧索引
    // B_16x16: mvs[dir][0] = 16x16 MV
    // B_16x8/B_8x16: mvs[dir][0..1] = 分区 MV (已在子分区分析中存储)
    // B_8x8: mvs[dir][0..3] = 子块 MV (已在子块分析中存储)
    //==================================================================
    if (best_mode >= B_MB_16x16_L0 && best_mode <= B_MB_16x16_SYM)
    {
        mv_t fwd_mv = { (int16_t)fwd_mx, (int16_t)fwd_my };
        mv_t bwd_mv = { (int16_t)bwd_mx, (int16_t)bwd_my };
        result->mvs[0][0] = fwd_mv;
        result->mvs[1][0] = bwd_mv;
        result->ref_idx[0][0] = 0;
        result->ref_idx[1][0] = 0;
    }
    // B_16x8 (-1) / B_8x16 (-2) / B_8x8 (23) 的 MV 已在子分区分析中存储, 不覆盖

    //==================================================================
    // 计算 CBP (仅非 Skip/Direct/I_8x8 模式)
    //==================================================================
    if (best_mode != B_MB_SKIP && best_mode != B_MB_DIRECT && best_mode != B_MB_I_8x8)
    {
        result->cbp = 0;

        if (best_mode >= B_MB_16x16_L0 && best_mode <= B_MB_16x16_SYM)
        {
            // 16x16 模式 CBP
            uint8_t pred_luma[256];
            mv_t fwd_mv = { (int16_t)fwd_mx, (int16_t)fwd_my };

            if (best_pred_flag == B_PRED_FWD)
            {
                b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                                      fwd_mx, fwd_my, pic_w, pic_h, pred_luma);
            }
            else if (best_pred_flag == B_PRED_BCK)
            {
                b_gen_pred_luma_16x16(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y,
                                      bwd_mx, bwd_my, pic_w, pic_h, pred_luma);
            }
            else
            {
                mv_t bwd_mv_s = b_sym_mv_scale(fwd_mv, back_mv_scale);
                uint8_t pred_bwd_tmp[256];
                b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                                      fwd_mx, fwd_my, pic_w, pic_h, pred_luma);
                b_gen_pred_luma_16x16(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y,
                                      bwd_mv_s.x, bwd_mv_s.y, pic_w, pic_h, pred_bwd_tmp);
                for (int i = 0; i < 256; i++)
                    pred_luma[i] = (uint8_t)((pred_luma[i] + pred_bwd_tmp[i] + 1) >> 1);
            }

            for (int blk = 0; blk < 4; blk++)
            {
                int bx = blk & 1;
                int by = blk >> 1;
                const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;
                const uint8_t* blk_pred = pred_luma + by * 8 * 16 + bx * 8;
                int16_t residual[64];
                dsp->sub_block_8x8(residual, 8, blk_src, src_stride, blk_pred, 16);
                int16_t level[64];
                int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
                if (has_nnz)
                    result->cbp |= (1 << blk);
            }
        }
        else if (best_mode >= B_MB_16x8_BASE && best_mode <= 22)
        {
            // B_16x8 / B_8x16 CBP (按分区生成预测)
            // 奇数 mb_type = B_16x8, 偶数 = B_8x16
            int is_16x8 = (best_mode & 1);
            for (int part = 0; part < 2; part++)
            {
                int pred_flag = result->b_pred_flags[part];
                int part_mx, part_my;
                if (pred_flag == B_PRED_FWD || pred_flag == B_PRED_SYM) {
                    part_mx = result->mvs[0][part].x;
                    part_my = result->mvs[0][part].y;
                } else {
                    part_mx = result->mvs[1][part].x;
                    part_my = result->mvs[1][part].y;
                }

                int blks[2];
                if (is_16x8) {
                    blks[0] = part * 2;
                    blks[1] = part * 2 + 1;
                } else {
                    blks[0] = part;
                    blks[1] = part + 2;
                }

                uint8_t part_pred[128];
                if (pred_flag == B_PRED_FWD) {
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blks[0],
                                        part_mx, part_my, pic_w, pic_h, part_pred);
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blks[1],
                                        part_mx, part_my, pic_w, pic_h, part_pred + 64);
                } else if (pred_flag == B_PRED_BCK) {
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blks[0],
                                        part_mx, part_my, pic_w, pic_h, part_pred);
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blks[1],
                                        part_mx, part_my, pic_w, pic_h, part_pred + 64);
                } else {
                    mv_t fwd_mv_p = { (int16_t)part_mx, (int16_t)part_my };
                    mv_t bwd_mv_sym = b_sym_mv_scale(fwd_mv_p, back_mv_scale);
                    uint8_t pred_f[128], pred_b[128];
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blks[0],
                                        part_mx, part_my, pic_w, pic_h, pred_f);
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blks[1],
                                        part_mx, part_my, pic_w, pic_h, pred_f + 64);
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blks[0],
                                        bwd_mv_sym.x, bwd_mv_sym.y, pic_w, pic_h, pred_b);
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blks[1],
                                        bwd_mv_sym.x, bwd_mv_sym.y, pic_w, pic_h, pred_b + 64);
                    for (int i = 0; i < 128; i++)
                        part_pred[i] = (uint8_t)((pred_f[i] + pred_b[i] + 1) >> 1);
                }

                for (int sb = 0; sb < 2; sb++)
                {
                    int blk = blks[sb];
                    int bx = blk & 1;
                    int by = blk >> 1;
                    const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;
                    int16_t residual[64];
                    dsp->sub_block_8x8(residual, 8, blk_src, src_stride, part_pred + sb * 64, 8);
                    int16_t level[64];
                    int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
                    if (has_nnz)
                        result->cbp |= (1 << blk);
                }
            }
        }
        else if (best_mode == B_MB_8x8)
        {
            // B_8x8 CBP (按子块生成预测)
            for (int blk = 0; blk < 4; blk++)
            {
                int pred_flag = result->b_pred_flags[blk];
                int bx = blk & 1;
                int by = blk >> 1;
                const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;

                int blk_mx, blk_my;
                if (pred_flag == B_PRED_FWD || pred_flag == B_PRED_SYM) {
                    blk_mx = result->mvs[0][blk].x;
                    blk_my = result->mvs[0][blk].y;
                } else {
                    blk_mx = result->mvs[1][blk].x;
                    blk_my = result->mvs[1][blk].y;
                }

                uint8_t blk_pred[64];
                if (pred_flag == B_PRED_FWD) {
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blk,
                                        blk_mx, blk_my, pic_w, pic_h, blk_pred);
                } else if (pred_flag == B_PRED_BCK) {
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blk,
                                        blk_mx, blk_my, pic_w, pic_h, blk_pred);
                } else {
                    mv_t fwd_mv_b = { (int16_t)blk_mx, (int16_t)blk_my };
                    mv_t bwd_mv_sym = b_sym_mv_scale(fwd_mv_b, back_mv_scale);
                    uint8_t pred_f[64], pred_b[64];
                    b_gen_pred_luma_8x8(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y, blk,
                                        blk_mx, blk_my, pic_w, pic_h, pred_f);
                    b_gen_pred_luma_8x8(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y, blk,
                                        bwd_mv_sym.x, bwd_mv_sym.y, pic_w, pic_h, pred_b);
                    for (int i = 0; i < 64; i++)
                        blk_pred[i] = (uint8_t)((pred_f[i] + pred_b[i] + 1) >> 1);
                }

                int16_t residual[64];
                dsp->sub_block_8x8(residual, 8, blk_src, src_stride, blk_pred, 8);
                int16_t level[64];
                int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
                if (has_nnz)
                    result->cbp |= (1 << blk);
            }
        }
    }

    return 0;
}

//======================================================================================================================
// analyse_b_mb_field: B 场模式决策 (场编码版本)
//======================================================================================================================
int analyse_b_mb_field(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                       const uint8_t* src, int src_stride,
                       const uint8_t* ref_fwd, int ref_fwd_stride,
                       const uint8_t* ref_bwd, int ref_bwd_stride,
                       const uint8_t* ref_fwd_pad, int ref_fwd_pad_stride,
                       const uint8_t* ref_bwd_pad, int ref_bwd_pad_stride,
                       const uint8_t* ref_bwd_opp_pad, int ref_bwd_opp_pad_stride,
                       const uint8_t* ref_fwd_same_pad, int ref_fwd_same_pad_stride,
                       int pic_w, int pic_h,
                       const enc_col_mvs* col_mvs_base, int col_mb_width, int col_mb_row_cnt,
                       const int ref_dist_field[4], const int back_mv_scale[4],
                       const enc_frame* col_frame, int field_idx,
                       analyse_result_t* result, int qp, int search_range,
                       int pred_mv_fwd_x, int pred_mv_fwd_y,
                       int pred_mv_bwd_x, int pred_mv_bwd_y)
{
    memset(result, 0, sizeof(analyse_result_t));
    result->qp = qp;
    mc_set_me_qp(qp);   // 1/4 早停阈值按 QP 缩放 (与帧编码路径一致)

    const uint8_t* src_mb = src + (mb_y * 16) * src_stride + mb_x * 16;
    uint8_t wqm_buf[64];
    get_default_wqm(wqm_buf);

    int fwd_mx = 0, fwd_my = 0, fwd_sad = INT32_MAX;
    dsp->motion_search_integer_ex(src_mb, src_stride, ref_fwd, ref_fwd_stride,
                          mb_x * 16, mb_y * 16, 16, 16,
                          search_range, dsp->me_method, pic_w, pic_h,
                          pred_mv_fwd_x, pred_mv_fwd_y,
                          &fwd_mx, &fwd_my, &fwd_sad);
    // 场编码不使用整帧 hpel 平面 (场几何不同), 传空句柄走逐块插值路径
    dsp->motion_search_fractional(src_mb, src_stride, ref_fwd, ref_fwd_stride,
                             mb_x * 16, mb_y * 16, 16, 16,
                             pic_w, pic_h, mc_hpel_get(NULL), &fwd_mx, &fwd_my, &fwd_sad);
    int64_t cost_fwd = analyse_rd_cost(fwd_sad, 4, qp);

    int bwd_mx = 0, bwd_my = 0, bwd_sad = INT32_MAX;
    dsp->motion_search_integer_ex(src_mb, src_stride, ref_bwd, ref_bwd_stride,
                          mb_x * 16, mb_y * 16, 16, 16,
                          search_range, dsp->me_method, pic_w, pic_h,
                          pred_mv_bwd_x, pred_mv_bwd_y,
                          &bwd_mx, &bwd_my, &bwd_sad);
    dsp->motion_search_fractional(src_mb, src_stride, ref_bwd, ref_bwd_stride,
                             mb_x * 16, mb_y * 16, 16, 16,
                             pic_w, pic_h, mc_hpel_get(NULL), &bwd_mx, &bwd_my, &bwd_sad);
    int64_t cost_bwd = analyse_rd_cost(bwd_sad, 4, qp);

    int64_t cost_sym = INT64_MAX;
    int sym_sad = INT32_MAX;
    {
        mv_t fwd_mv = { (int16_t)fwd_mx, (int16_t)fwd_my };
        mv_t bwd_mv_sym = b_sym_mv_scale(fwd_mv, back_mv_scale[0]);

        uint8_t pred_fwd[256], pred_bwd[256];
        b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                              fwd_mx, fwd_my, pic_w, pic_h, pred_fwd);
        b_gen_pred_luma_16x16(dsp, ref_bwd_opp_pad, ref_bwd_opp_pad_stride, mb_x, mb_y,
                              bwd_mv_sym.x, bwd_mv_sym.y, pic_w, pic_h, pred_bwd);

        sym_sad = 0;
        for (int j = 0; j < 16; j++)
            for (int i = 0; i < 16; i++)
            {
                int avg = (pred_fwd[j * 16 + i] + pred_bwd[j * 16 + i] + 1) >> 1;
                sym_sad += abs(avg - (int)src_mb[j * src_stride + i]);
            }
        cost_sym = analyse_rd_cost(sym_sad, 4, qp);
    }

    int64_t cost_direct = INT64_MAX;
    int64_t cost_skip = INT64_MAX;
    int direct_sad = INT32_MAX;
    if (col_mvs_base && col_frame)
    {
        int col_tff = col_frame->topfield_first;
        int curr_tff = 1;
        int dec_idx = curr_tff ^ col_tff ^ field_idx;
        const enc_col_mvs* col_mb_entry = col_mvs_base +
            (dec_idx * col_mb_row_cnt + mb_y) * col_mb_width + mb_x;

        int direct_cbp = 0;
        direct_sad = 0;
        for (int blk = 0; blk < 4; blk++)
        {
            int blk_x = (blk & 1) * 8;
            int blk_y = (blk >> 1) * 8;
            const uint8_t* blk_src = src_mb + blk_y * src_stride + blk_x;

            int col_ref_idx = col_mb_entry->ref_idxs[blk];
            mv_t fwd_mv_d, bwd_mv_d;
            int bd_ref_fwd, bd_ref_bwd;

            if (col_ref_idx < 0)
            {
                fwd_mv_d.x = 0; fwd_mv_d.y = 0;
                bwd_mv_d.x = 0; bwd_mv_d.y = 0;
                bd_ref_fwd = 0;
                bd_ref_bwd = 1;
            }
            else
            {
                bd_ref_fwd = (dec_idx == col_ref_idx) ? 0 : 2;
                bd_ref_bwd = (field_idx << 1) + 1;
                mv_t mv_ref;
                mv_ref.x = col_mb_entry->mvs[blk][0];
                mv_ref.y = col_mb_entry->mvs[blk][1];
                int dist_den = col_frame->bd_dist[dec_idx][col_ref_idx];
                fwd_mv_d = b_bd_forward_scale(mv_ref, ref_dist_field[bd_ref_fwd], dist_den);
                bwd_mv_d = b_bd_back_scale(mv_ref, ref_dist_field[bd_ref_bwd], dist_den);
            }

            const uint8_t* ref_f_pad = (bd_ref_fwd == 0) ? ref_fwd_pad : ref_fwd_same_pad;
            int ref_f_pad_stride = (bd_ref_fwd == 0) ? ref_fwd_pad_stride : ref_fwd_same_pad_stride;
            const uint8_t* ref_b_pad = (bd_ref_bwd == 1) ? ref_bwd_pad : ref_bwd_opp_pad;
            int ref_b_pad_stride = (bd_ref_bwd == 1) ? ref_bwd_pad_stride : ref_bwd_opp_pad_stride;

            uint8_t pred_f[64], pred_b[64];
            b_gen_pred_luma_8x8(dsp, ref_f_pad, ref_f_pad_stride, mb_x, mb_y, blk,
                                fwd_mv_d.x, fwd_mv_d.y, pic_w, pic_h, pred_f);
            b_gen_pred_luma_8x8(dsp, ref_b_pad, ref_b_pad_stride, mb_x, mb_y, blk,
                                bwd_mv_d.x, bwd_mv_d.y, pic_w, pic_h, pred_b);

            for (int j = 0; j < 8; j++)
                for (int i = 0; i < 8; i++)
                {
                    int avg = (pred_f[j * 8 + i] + pred_b[j * 8 + i] + 1) >> 1;
                    direct_sad += abs(avg - (int)blk_src[j * src_stride + i]);
                }

            uint8_t pred_avg[64];
            for (int j = 0; j < 8; j++)
                for (int i = 0; i < 8; i++)
                    pred_avg[j*8+i] = (uint8_t)((pred_f[j*8+i] + pred_b[j*8+i] + 1) >> 1);
            int16_t residual[64];
            dsp->sub_block_8x8(residual, 8, blk_src, src_stride, pred_avg, 8);
            int16_t level[64];
            int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
            if (has_nnz) direct_cbp |= (1 << blk);
        }

        if (direct_cbp == 0)
            cost_skip = (int64_t)direct_sad;
        else
            cost_skip = INT64_MAX;
        cost_direct = analyse_rd_cost(direct_sad, 4, qp);
        result->cbp = direct_cbp;
    }

    int best_mode = B_MB_16x16_L0;
    int best_pred_flag = B_PRED_FWD;
    int64_t best_cost = cost_fwd;
    int best_sad = fwd_sad;

    if (cost_skip < best_cost)    { best_cost = cost_skip;    best_mode = B_MB_SKIP;      best_pred_flag = 0;            best_sad = direct_sad; }
    if (cost_direct < best_cost)  { best_cost = cost_direct;  best_mode = B_MB_DIRECT;    best_pred_flag = 0;            best_sad = direct_sad; }
    if (cost_fwd < best_cost)     { best_cost = cost_fwd;     best_mode = B_MB_16x16_L0;  best_pred_flag = B_PRED_FWD;  best_sad = fwd_sad; }
    if (cost_bwd < best_cost)     { best_cost = cost_bwd;     best_mode = B_MB_16x16_L1;  best_pred_flag = B_PRED_BCK;  best_sad = bwd_sad; }
    if (cost_sym < best_cost)     { best_cost = cost_sym;     best_mode = B_MB_16x16_SYM; best_pred_flag = B_PRED_SYM;  best_sad = sym_sad; }

    result->b_mb_type = best_mode;
    result->b_pred_flag = best_pred_flag;
    result->is_skip = (best_mode == B_MB_SKIP) ? 1 : 0;
    result->rd_cost = best_cost;
    result->satd = best_sad;

    mv_t fwd_mv = { (int16_t)fwd_mx, (int16_t)fwd_my };
    mv_t bwd_mv = { (int16_t)bwd_mx, (int16_t)bwd_my };
    result->mvs[0][0] = fwd_mv;
    result->mvs[1][0] = bwd_mv;
    result->ref_idx[0][0] = 0;
    result->ref_idx[1][0] = 0;

    if (best_mode != B_MB_SKIP && best_mode != B_MB_DIRECT)
    {
        uint8_t pred_luma[256];
        if (best_pred_flag == B_PRED_FWD)
        {
            b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                                  fwd_mx, fwd_my, pic_w, pic_h, pred_luma);
        }
        else if (best_pred_flag == B_PRED_BCK)
        {
            b_gen_pred_luma_16x16(dsp, ref_bwd_pad, ref_bwd_pad_stride, mb_x, mb_y,
                                  bwd_mx, bwd_my, pic_w, pic_h, pred_luma);
        }
        else
        {
            mv_t bwd_mv_s = b_sym_mv_scale(fwd_mv, back_mv_scale[0]);
            uint8_t pred_bwd_tmp[256];
            b_gen_pred_luma_16x16(dsp, ref_fwd_pad, ref_fwd_pad_stride, mb_x, mb_y,
                                  fwd_mx, fwd_my, pic_w, pic_h, pred_luma);
            b_gen_pred_luma_16x16(dsp, ref_bwd_opp_pad, ref_bwd_opp_pad_stride, mb_x, mb_y,
                                  bwd_mv_s.x, bwd_mv_s.y, pic_w, pic_h, pred_bwd_tmp);
            for (int i = 0; i < 256; i++)
                pred_luma[i] = (uint8_t)((pred_luma[i] + pred_bwd_tmp[i] + 1) >> 1);
        }

        for (int blk = 0; blk < 4; blk++)
        {
            int bx = blk & 1;
            int by = blk >> 1;
            const uint8_t* blk_src = src_mb + by * 8 * src_stride + bx * 8;
            const uint8_t* blk_pred = pred_luma + by * 8 * 16 + bx * 8;
            int16_t residual[64];
            dsp->sub_block_8x8(residual, 8, blk_src, src_stride, blk_pred, 16);
            int16_t level[64];
            int has_nnz = quantize_and_check_nnz(dsp, residual, qp, wqm_buf, level);
            if (has_nnz)
                result->cbp |= (1 << blk);
        }
    }

    return 0;
}

//======================================================================================================================
// analyse_compute_cbp: 计算宏块的 CBP
//======================================================================================================================
void analyse_compute_cbp(analyse_result_t* result,
                         const int16_t luma_coeff[4][64],
                         const int16_t cb_coeff[64],
                         const int16_t cr_coeff[64])
{
    int cbp = 0;

    for (int blk = 0; blk < 4; blk++)
        for (int i = 0; i < 64; i++)
            if (luma_coeff[blk][i] != 0)
            {
                cbp |= (1 << blk);
                break;
            }

    for (int i = 0; i < 64; i++)
        if (cb_coeff[i] != 0)
        {
            cbp |= (1 << 4);
            break;
        }

    for (int i = 0; i < 64; i++)
        if (cr_coeff[i] != 0)
        {
            cbp |= (1 << 5);
            break;
        }

    result->cbp = cbp;
}

//======================================================================================================================
// analyse_rd_cost: RD 代价计算
// 简化版: cost = satd + lambda * bits
// lambda = 0.85 * 2^((qp-12)/3) (经验公式)
//======================================================================================================================
int64_t analyse_rd_cost(int satd, int bits, int qp)
{
    // SAD/SATD 域的 RD 代价: 用 SATD 域 lambda (每 6 QP 翻倍, 与量纲匹配);
    // env XAVS_LAMBDA_SATD<=0 时回退旧版统一 lambda (调试/对比用)
    int64_t lambda_int = xavs_lambda_satd_enabled() ? xavs_lambda_satd_int(qp)
                                                    : xavs_lambda_int(qp);
    return (int64_t)satd + lambda_int * (int64_t)bits;
}

//======================================================================================================================
// aq_compute_qp_offset: AQ 自适应量化 QP 偏移计算
// 基于 x264 的方差 AQ 模式:
//   1. 计算 16x16 宏块方差 (均值与均方差)
//   2. 使用对数映射: qp_adj = strength * log2(var / avg_var)
//   3. 高方差 (纹理复杂) → qp_adj < 0 → 降低 QP → 更高质量
//      低方差 (平坦区域) → qp_adj > 0 → 提高 QP → 压缩码率
//   avg_var 使用经验值 400 (对应中等复杂度)
//======================================================================================================================
int aq_compute_qp_offset(const uint8_t* src, int src_stride,
                         double aq_strength, int frame_qp)
{
    (void)frame_qp;   // 预留: 与调用方 (per-MB) 同签名时一致, AQ 偏移按相对 variance 下

    if (aq_strength <= 0.0)
        return 0;

    // 计算 16x16 宏块均值
    int sum = 0;
    for (int y = 0; y < 16; y++)
    {
        const uint8_t* row = src + y * src_stride;
        for (int x = 0; x < 16; x++)
            sum += row[x];
    }
    double mean = (double)sum / 256.0;

    // 计算方差
    double var = 0.0;
    for (int y = 0; y < 16; y++)
    {
        const uint8_t* row = src + y * src_stride;
        for (int x = 0; x < 16; x++)
        {
            double diff = (double)row[x] - mean;
            var += diff * diff;
        }
    }
    var /= 256.0;

    // 方差下限保护 (避免 log2(0))
    if (var < 1.0) var = 1.0;

    // 参考方差 (经验值, 对应中等复杂度场景)
    const double avg_var = 400.0;

    // AQ 偏移: qp_adj = -strength * log2(var / avg_var)
    // 负号: 高方差 → qp 降低, 低方差 → qp 升高
    double qp_adj = -aq_strength * log2(var / avg_var);

    // 限制偏移范围 (±3 QP, 避免过度偏移)
    if (qp_adj > 3.0) qp_adj = 3.0;
    if (qp_adj < -3.0) qp_adj = -3.0;

    return (int)(qp_adj + 0.5);
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
