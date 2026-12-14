//======================================================================================================================
// tables.h - Standard lookup tables for AVS+ encoder
//======================================================================================================================
#ifndef XAVSPLUS_TABLES_H
#define XAVSPLUS_TABLES_H

#include <stdint.h>

// Standard table 62: Dequant scale (from decoder g_DequantScale)
extern const int32_t  g_dequant_scale[64];

// Standard table 62: Dequant shift (from decoder g_DequantShift)
extern const uint8_t  g_dequant_shift[64];

// Standard table 61: Chroma QP mapping (from decoder g_ChromaQp)
extern const uint8_t  g_chroma_qp[80];

// Inverse zig-zag scan order (frame + field, from decoder S_INV_SCAN)
extern const uint8_t  g_inv_scan[128];

// Weighted quantization parameters (from decoder S_WQ_PARAM)
extern const uint8_t  g_wq_param[4][8];

// 8x8 integer DCT transpose matrix (from decoder s_tmatrix)
extern const int16_t  g_tmatrix[64];

// Intra prediction mode derivation table (from decoder S_PRED_INTRA_MODE)
extern const int8_t   g_intra_pred_mode_tab[6][8];

// Loop filter thresholds (from decoder s_alpha_tab/s_beta_tab/s_tc_tab)
extern const uint8_t  g_alpha_tab[80];
extern const uint8_t  g_beta_tab[80];
extern const uint8_t  g_tc_tab[80];

// AEC probability update increment (from decoder S_LG_PMPS_ADD)
extern const int16_t  g_lg_pmps_add[4];

// B 帧预测方向表 (与解码器 g_BPredFlags 一致)
// g_BPredFlags[mb_type_idx][0/1] = 第 0/1 分区的预测方向 (B_PRED_FWD/B_PRED_BCK/B_PRED_SYM)
// mb_type_idx: 0=Skip, 1=Direct, 2-4=B_16x16, 5-22=B_16x8/B_8x16, 23=B_8x8, 24=I_8x8
extern const uint8_t  g_b_pred_flags[24][2];

// CBP to CodeNum mapping for me(v) (standard table 42)
// Intra: CBP -> CodeNum
extern const uint8_t  g_cbp_intra_code[64];
// Inter: CBP -> CodeNum
extern const uint8_t  g_cbp_inter_code[64];
// CodeNum -> CBP for intra
extern const uint8_t  g_cbp_intra_decode[64];
// CodeNum -> CBP for inter
extern const uint8_t  g_cbp_inter_decode[64];

// se(v) value to CodeNum mapping (standard table 41)
// value -> CodeNum: 0->0, 1->1, -1->2, 2->3, -2->4, ...
static inline int se_to_code(int val)
{
    if (val > 0) return 2 * val - 1;
    if (val < 0) return -2 * val;
    return 0;
}

// CodeNum to se(v) value
static inline int code_to_se(int code)
{
    if (code == 0) return 0;
    if (code & 1) return (code + 1) / 2;
    return -(code / 2);
}

// ue(v) encoding: write CodeNum using 0-order exp-golomb
static inline int ue_bit_count(int code)
{
    if (code < 0) return 0;
    int bits = 0;
    int k = code + 1;
    while (k > 1) { k >>= 1; bits++; }
    return bits * 2 + 1;
}

// Intra prediction mode derivation (from decoder get_intra_pred_mode)
static inline int8_t get_intra_pred_mode(int pred_a, int pred_b)
{
    if (pred_a < -1) pred_a = -1;
    if (pred_a > 4) pred_a = 4;
    if (pred_b < -1) pred_b = -1;
    if (pred_b > 4) pred_b = 4;
    return g_intra_pred_mode_tab[pred_a + 1][pred_b + 1];
}

// MB type to MbTypeIndex mapping (standard table 54-57)
// For I-frame: only I_8x8, index=0
// For P-frame: P_Skip=0, P_16x16=1, P_16x8=2, P_8x16=3, P_8x8=4
// For B-frame: B_Skip=0, B_16x16=1, B_16x8=2, B_8x16=3, B_8x8=4

// Get number of MVs for a given MB type
static inline int mb_type_mv_count(int mb_type, int pic_type)
{
    if (pic_type == 0) return 0;     // I-frame: no MVs
    if (mb_type == 0) return 0;      // Skip: no MVs
    if (mb_type <= 1) return 1;      // 16x16: 1 MV
    if (mb_type <= 3) return 2;      // 16x8/8x16: 2 MVs
    return 4;                        // 8x8: 4 MVs
}

//======================================================================================================================
// RD lambda 表 (按 QP 预计算 0~63, 避免热点每块调用 libm pow)
//   SSD 域: lambda = 0.85 * 2^((qp-12)/3)   —— 用于 SSD RDO / trellis
//   SATD 域: lambda = 0.34 * 2^((qp-12)/6)  —— 用于 ME / 模式选择 (analyse_rd_cost)
//     即 0.85 * 2^((qp-12)/6) * 0.4, 倍率 0.4 为 720p 五点 BD-rate 扫描最优;
//     原实现把 SSD 域 lambda 复用到 SAD/SATD 域 (QP28 偏大 6.35 倍), 拆分后
//     preset slow 档 BD-rate -10.1% / BD-PSNR +0.28 dB, 高 QP 省 15~17% 码率。
//   env XAVS_LAMBDA_SATD=<mul> 可覆盖; mul<=0 回退旧版统一 lambda (调试/对比用)
//======================================================================================================================
void     xavs_lambda_init(void);
double   xavs_lambda(int qp);
int64_t  xavs_lambda_int(int qp);

//======================================================================================================================
// SATD 域 lambda: lambda_satd = 0.85 * 2^((qp-12)/6) * 0.4 = 0.34 * 2^((qp-12)/6)
//   理论依据: SAD/SATD 失真 ∝ 量化步长 ∝ 2^(qp/6), 故拉格朗日乘子每 6 QP 翻倍;
//             原 lambda = 0.85 * 2^((qp-12)/3) 是为 SSD 域 (∝ 步长²) 设计的,
//             被 analyse_rd_cost 复用到 SAD/SATD 域时偏大 (QP28 约 6.35 倍)。
//   仅用于 ME / 模式选择 (analyse_rd_cost); SSD RDO / trellis 仍用原 xavs_lambda。
//   env XAVS_LAMBDA_SATD=<mul> 可覆盖 (mul<=0 回退旧版统一 lambda, 调试/对比用)。
//======================================================================================================================
double   xavs_lambda_satd(int qp);
int64_t  xavs_lambda_satd_int(int qp);
int      xavs_lambda_satd_enabled(void);

#endif // XAVSPLUS_TABLES_H
