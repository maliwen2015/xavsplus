//======================================================================================================================
// tables.c - Standard lookup tables for AVS+ encoder
// All values extracted from GB/T 20090.16-2016 and verified against decoder
//======================================================================================================================
#include "tables.h"
#include "xavsplus_internal.h"
#include <math.h>
#include <stdlib.h>

// Standard table 62: Dequant scale
const int32_t g_dequant_scale[64] =
{
    32768, 36061, 38968, 42495, 46341, 50535, 55437, 60424,
    32932, 35734, 38968, 42495, 46177, 50535, 55109, 59933,
    65535, 35734, 38968, 42577, 46341, 50617, 55027, 60097,
    32809, 35734, 38968, 42454, 46382, 50576, 55109, 60056,
    65535, 35734, 38968, 42495, 46320, 50515, 55109, 60076,
    65535, 35744, 38968, 42495, 46341, 50535, 55099, 60087,
    65535, 35734, 38973, 42500, 46341, 50535, 55109, 60097,
    32771, 35734, 38965, 42497, 46341, 50535, 55109, 60099,
};

// Standard table 62: Dequant shift
const uint8_t g_dequant_shift[64] =
{
    14, 14, 14, 14, 14, 14, 14, 14,
    13, 13, 13, 13, 13, 13, 13, 13,
    13, 12, 12, 12, 12, 12, 12, 12,
    11, 11, 11, 11, 11, 11, 11, 11,
    11, 10, 10, 10, 10, 10, 10, 10,
    10,  9,  9,  9,  9,  9,  9,  9,
     9,  8,  8,  8,  8,  8,  8,  8,
     7,  7,  7,  7,  7,  7,  7,  7,
};

// Standard table 61: Chroma QP mapping
const uint8_t g_chroma_qp[80] =
{
     0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
    32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 42, 43, 43, 44, 44,
    45, 45, 46, 46, 47, 47, 48, 48, 48, 49, 49, 49, 50, 50, 50, 51,
    51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51, 51,
};

// Inverse zig-zag scan order (frame + field)
const uint8_t g_inv_scan[128] =
{
    // frame zig-zag scan
     0,  8,  1,  2,  9, 16, 24, 17, 10,  3,  4, 11, 18, 25, 32, 40,
    33, 26, 19, 12,  5,  6, 13, 20, 27, 34, 41, 48, 56, 49, 42, 35,
    28, 21, 14,  7, 15, 22, 29, 36, 43, 50, 57, 58, 51, 44, 37, 30,
    23, 31, 38, 45, 52, 59, 60, 53, 46, 39, 47, 54, 61, 62, 55, 63,
    // field zig-zag scan
     0,  1,  2,  8,  3,  4,  9, 10,  5,  6, 11, 16, 17,  7, 12, 18,
    24, 13, 14, 19, 25, 26, 32, 15, 20, 33, 21, 27, 34, 22, 28, 35,
    40, 41, 23, 29, 36, 42, 48, 43, 30, 37, 49, 50, 44, 31, 38, 51,
    45, 39, 52, 46, 53, 47, 54, 56, 55, 57, 58, 59, 60, 61, 62, 63,
};

// Weighted quantization parameters
const uint8_t g_wq_param[4][8] =
{
    { 128,  98, 106, 116, 116, 128 },
    { 135, 143, 143, 160, 160, 213 },
    { 128,  98, 106, 116, 116, 128 },
};

// 8x8 integer DCT transpose matrix
const int16_t g_tmatrix[64] =
{
     8,  10,  10,   9,   8,   6,   4,   2,
     8,   9,   4,  -2,  -8, -10, -10,  -6,
     8,   6,  -4, -10,  -8,   2,  10,   9,
     8,   2, -10,  -6,   8,   9,  -4, -10,
     8,  -2, -10,   6,   8,  -9,  -4,  10,
     8,  -6,  -4,  10,  -8,  -2,  10,  -9,
     8,  -9,   4,   2,  -8,  10, -10,   6,
     8, -10,  10,  -9,   8,  -6,   4,  -2,
};

// Intra prediction mode derivation table (from standard)
const int8_t g_intra_pred_mode_tab[6][8] =
{
    { 2, 2, 2, 2, 2, 2 },
    { 2, 0, 0, 0, 0, 0 },
    { 2, 0, 1, 1, 1, 1 },
    { 2, 0, 1, 2, 2, 2 },
    { 2, 0, 1, 2, 3, 3 },
    { 2, 0, 1, 2, 3, 4 },
};

// Loop filter thresholds
const uint8_t g_alpha_tab[80] =
{
    0,  0,  0,  0,  0,  0,  1,  1,  1,  1,  1,  2,  2,  2,  3,  3,
    4,  4,  5,  5,  6,  7,  8,  9, 10, 11, 12, 13, 15, 16, 18, 20,
   22, 24, 26, 28, 30, 33, 33, 35, 35, 36, 37, 37, 39, 39, 42, 44,
   46, 48, 50, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64,
   64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,
};

const uint8_t g_beta_tab[80] =
{
    0,  0,  0,  0,  0,  0,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,
    2,  2,  3,  3,  3,  3,  4,  4,  4,  4,  5,  5,  5,  5,  6,  6,
    6,  7,  7,  7,  8,  8,  8,  9,  9, 10, 10, 11, 11, 12, 13, 14,
   15, 16, 17, 18, 19, 20, 21, 22, 23, 23, 24, 24, 25, 25, 26, 27,
   27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27,
};

const uint8_t g_tc_tab[80] =
{
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2,
    2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4,
    5, 5, 5, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 9, 9, 9,
    9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9,
};

// AEC probability update increment
const int16_t g_lg_pmps_add[4] = { 197, 197, 95, 46 };

// B 帧预测方向表 (与解码器 g_BPredFlags 一致, avsplus.c:14730)
// 行: mb_type_idx (0-23), 列: [0/1] 分区预测方向
// 0=Skip, 1=Direct, 2=L0, 3=L1, 4=Sym, 5-22=16x8/8x16, 23=8x8
const uint8_t g_b_pred_flags[24][2] =
{
    {       0,        0}, {       0,        0}, {B_PRED_FWD, B_PRED_FWD}, {B_PRED_BCK, B_PRED_BCK},
    {B_PRED_SYM, B_PRED_SYM}, {B_PRED_FWD, B_PRED_FWD}, {B_PRED_FWD, B_PRED_FWD}, {B_PRED_BCK, B_PRED_BCK},
    {B_PRED_BCK, B_PRED_BCK}, {B_PRED_FWD, B_PRED_BCK}, {B_PRED_FWD, B_PRED_BCK}, {B_PRED_BCK, B_PRED_FWD},
    {B_PRED_BCK, B_PRED_FWD}, {B_PRED_FWD, B_PRED_SYM}, {B_PRED_FWD, B_PRED_SYM}, {B_PRED_BCK, B_PRED_SYM},
    {B_PRED_BCK, B_PRED_SYM}, {B_PRED_SYM, B_PRED_FWD}, {B_PRED_SYM, B_PRED_FWD}, {B_PRED_SYM, B_PRED_BCK},
    {B_PRED_SYM, B_PRED_BCK}, {B_PRED_SYM, B_PRED_SYM}, {B_PRED_SYM, B_PRED_SYM},
};

// Standard table 42: CodeNum -> CBP for intra mode
const uint8_t g_cbp_intra_decode[64] =
{
    63, 15, 31, 47,  0, 14, 13, 11,  7,  5, 10,  8, 12, 61,  4, 55,
     1,  2, 59,  3, 62,  9,  6, 29, 45, 51, 23, 39, 27, 46, 53, 30,
    43, 37, 60, 16, 21, 28, 19, 35, 42, 26, 44, 32, 58, 24, 20, 17,
    18, 48, 22, 33, 25, 49, 40, 36, 34, 50, 52, 54, 41, 56, 38, 57,
};

// Standard table 42: CodeNum -> CBP for inter mode
const uint8_t g_cbp_inter_decode[64] =
{
     0, 15, 63, 31, 16, 32, 47, 13, 14, 11, 12,  5, 10,  7, 48,  3,
     2,  8,  4,  1, 61, 55, 59, 62, 29, 27, 23, 19, 30, 28,  9,  6,
    60, 21, 44, 26, 51, 35, 18, 20, 24, 53, 17, 37, 39, 45, 58, 43,
    42, 46, 36, 33, 34, 40, 52, 49, 50, 56, 25, 22, 54, 57, 41, 38,
};

// CBP -> CodeNum for intra (inverse of g_cbp_intra_decode)
const uint8_t g_cbp_intra_code[64] =
{
     4, 16, 17, 19, 14,  9, 22,  8, 11, 21, 10,  7, 12,  6,  5,  1,
    35, 47, 48, 38, 46, 36, 50, 26, 45, 52, 41, 28, 37, 23, 31,  2,
    43, 51, 56, 39, 55, 33, 62, 27, 54, 60, 40, 32, 42, 24, 29,  3,
    49, 53, 57, 25, 58, 30, 59, 15, 61, 63, 44, 18, 34, 13, 20,  0,
};

// CBP -> CodeNum for inter (inverse of g_cbp_inter_decode)
const uint8_t g_cbp_inter_code[64] =
{
     0, 19, 16, 15, 18, 11, 31, 13, 17, 30, 12,  9, 10,  7,  8,  1,
     4, 42, 38, 27, 39, 33, 59, 26, 40, 58, 35, 25, 29, 24, 28,  3,
     5, 51, 52, 37, 50, 43, 63, 44, 53, 62, 48, 47, 34, 45, 49,  6,
    14, 55, 56, 36, 54, 41, 60, 21, 57, 61, 46, 22, 32, 20, 23,  2,
};

//======================================================================================================================
// RD lambda 表 (QP 0~63): 一次性求值, 与逐次 pow 计算结果逐位一致
//   编码器创建时调用 xavs_lambda_init() (单线程), 之后各 worker 只读
//======================================================================================================================
static double  s_lambda_tab[64];
static int64_t s_lambda_int_tab[64];
static int     s_lambda_ready = 0;

// SAD/SATD 域 lambda (与 SSD 域分离)
//   实测最优倍率 0.4 (720p testsrc2, 五点 BD-rate 扫描 0.05~2.2 的谷底);
//   env XAVS_LAMBDA_SATD=<mul> 可覆盖; mul<=0 回退到旧版统一 lambda (调试/对比用)
static double  s_lambda_satd_tab[64];
static int64_t s_lambda_satd_int_tab[64];
static double  s_lambda_satd_mul = -1.0;   // <0 = 未初始化
static int     s_lambda_satd_on  = 0;

void xavs_lambda_init(void)
{
    if (s_lambda_ready)
        return;
    // SATD 域倍率: 默认 0.4 (实测最优); env 可覆盖, mul<=0 回退旧版
    {
        const char* env = getenv("XAVS_LAMBDA_SATD");
        s_lambda_satd_mul = env ? atof(env) : 0.4;
        s_lambda_satd_on  = (s_lambda_satd_mul > 0.0) ? 1 : 0;
    }
    for (int qp = 0; qp < 64; qp++)
    {
        double lambda = 0.85 * pow(2.0, (double)(qp - 12) / 3.0);
        s_lambda_tab[qp] = lambda;
        s_lambda_int_tab[qp] = (int64_t)(lambda + 0.5);
        double lambda_satd = 0.85 * pow(2.0, (double)(qp - 12) / 6.0) * s_lambda_satd_mul;
        s_lambda_satd_tab[qp] = lambda_satd;
        s_lambda_satd_int_tab[qp] = (int64_t)(lambda_satd + 0.5);
    }
    s_lambda_ready = 1;
}

int xavs_lambda_satd_enabled(void)
{
    if (!s_lambda_ready)
        xavs_lambda_init();
    return s_lambda_satd_on;
}

double xavs_lambda_satd(int qp)
{
    if (!s_lambda_ready)
        xavs_lambda_init();
    if (qp < 0 || qp > 63)
        return 0.85 * pow(2.0, (double)(qp - 12) / 6.0) * s_lambda_satd_mul;
    return s_lambda_satd_tab[qp];
}

int64_t xavs_lambda_satd_int(int qp)
{
    if (!s_lambda_ready)
        xavs_lambda_init();
    if (qp < 0 || qp > 63)
        return (int64_t)(0.85 * pow(2.0, (double)(qp - 12) / 6.0) * s_lambda_satd_mul + 0.5);
    return s_lambda_satd_int_tab[qp];
}

double xavs_lambda(int qp)
{
    // 越界 QP 按原公式即时计算 (保持与原实现完全一致的行为)
    if (qp < 0 || qp > 63)
        return 0.85 * pow(2.0, (double)(qp - 12) / 3.0);
    if (!s_lambda_ready)
        xavs_lambda_init();
    return s_lambda_tab[qp];
}

int64_t xavs_lambda_int(int qp)
{
    if (qp < 0 || qp > 63)
        return (int64_t)(0.85 * pow(2.0, (double)(qp - 12) / 3.0) + 0.5);
    if (!s_lambda_ready)
        xavs_lambda_init();
    return s_lambda_int_tab[qp];
}
