//======================================================================================================================
// quant.c - AVS+ 量化与反量化实现
//
// 量化公式推导:
//   正变换: Y = T8^T * x^T * T8 (fdct_8x8 输出, int32)
//   反变换: output = T8 * S^T * T8^T >> 10 (idct_8x8_add)
//
// T8 矩阵性质 (重要):
//   T8 的行不正交 (T8 * T8^T != 465 * I, 如 row0·row3 = 12)
//   但 T8 的列互相正交: T8^T * T8 = D (对角阵)
//   D = diag(512, 442, 464, 442, 512, 442, 464, 442) (各列范数平方)
//   465 仅为列范数的平均值, 用 465^2 近似会导致 ±10% 的缩放误差
//
//   正确的往返关系 (按位置):
//     IDCT(DCT(x))[i][j] = D[i] * D[j] / 2^10 * x[i][j]
//   反量化: S = ((level * wqm >> 3) * scale >> 4 + rnd) >> shift
//   量化: level[i][j] = Y[i][j] * 2^(shift+17) / (D[i]*D[j] * wqm * scale)
//
// 常数: 2^10 = 1024
//======================================================================================================================
#include "quant.h"
#include "tables.h"
#include "xavsplus_internal.h"
#include "entropy.h"

// T8 各列范数平方: D = diag(512, 442, 464, 442, 512, 442, 464, 442)
// g_dct_norm[i*8+j] = D[i] * D[j], 用于量化分母 (替代错误的 465^2)
// 非 static: 供其他模块访问
const int32_t g_dct_norm[64] =
{
    262144, 226304, 237568, 226304, 262144, 226304, 237568, 226304,
    226304, 195364, 205088, 195364, 226304, 195364, 205088, 195364,
    237568, 205088, 215296, 205088, 237568, 205088, 215296, 205088,
    226304, 195364, 205088, 195364, 226304, 195364, 205088, 195364,
    262144, 226304, 237568, 226304, 262144, 226304, 237568, 226304,
    226304, 195364, 205088, 195364, 226304, 195364, 205088, 195364,
    237568, 205088, 215296, 205088, 237568, 205088, 215296, 205088,
    226304, 195364, 205088, 195364, 226304, 195364, 205088, 195364,
};

// 加权量化矩阵模型 0 的参数索引表 (标准 8.2 节)
// 每个位置对应 6 个参数 (p0~p5) 之一
static const uint8_t s_wqm_model0[64] =
{
    // 与解码器 WQ_MODEL_0 宏逐项一致 (曾误写 [35]=5, 标准参考实现为 1, 已修)
    0, 0, 0, 4, 4, 4, 5, 5,
    0, 0, 3, 3, 3, 3, 5, 5,
    0, 3, 2, 2, 1, 1, 5, 5,
    4, 3, 2, 2, 1, 5, 5, 5,
    4, 3, 1, 1, 5, 5, 5, 5,
    4, 3, 1, 5, 5, 5, 5, 5,
    5, 5, 5, 5, 5, 5, 5, 5,
    5, 5, 5, 5, 5, 5, 5, 5,
};

//======================================================================================================================
// 量化: level[i][j] = Y[i][j] * 2^(shift+17) / (D[i]*D[j] * wqm * scale)
// 其中 D[i]*D[j] = g_dct_norm[i*8+j] (T8 列范数平方的乘积)
// 使用 64 位整数运算避免溢出
//
// 量化偏置 (x264 式 deadzone 思想):
//   level = floor(|dct|/step + bias_num/32)
//   bias_num = 16 → 四舍五入; <16 → 激进置零 (deadzone); >16 → 保守保留
//   分析决策用 16 (round, 不扰动模式决策), 编码写码流用更小值 (恢复 QP→码率响应)
//
// 除法优化 (位精确):
//   分母 q_div = g_dct_norm[i] * wqm[i] * scale 只有 6 种取值 (D 的三个范数两两乘积),
//   默认 wqm 全 128 时同块内相同 → 参数整体按 (qp, wqm0, bias_num) 缓存。
//   每系数用"倒数乘法 + 余数校正": 先估商再按余数修正到 [0, den) 区间,
//   结果与 (|num| + bias) / q_div 的向零截断逐位一致 (校正循环保证精确,
//   double 误差仅使估商偏离 ≤1, 循环 1~2 次即收敛)。
//   另加阈值快路径: mag < den - bias ⇒ 商必为 0, 跳过除法 (量化后多数系数为 0)。
//======================================================================================================================

// 范数分类表: g_dct_norm 的 6 个去重值 (升序) 与其在 8x8 中的分布
static const int32_t s_norm_vals[6] = { 195364, 205088, 215296, 226304, 237568, 262144 };
static const uint8_t s_norm_class[64] =
{
    5, 3, 4, 3, 5, 3, 4, 3,
    3, 0, 1, 0, 3, 0, 1, 0,
    4, 1, 2, 1, 4, 1, 2, 1,
    3, 0, 1, 0, 3, 0, 1, 0,
    5, 3, 4, 3, 5, 3, 4, 3,
    3, 0, 1, 0, 3, 0, 1, 0,
    4, 1, 2, 1, 4, 1, 2, 1,
    3, 0, 1, 0, 3, 0, 1, 0,
};

// 精确除法: num>=0, den>0, inv_den ≈ 1/den (double 精度足够, 余数校正担保精确)
static inline int64_t quant_div_exact(int64_t num, int64_t den, double inv_den)
{
    int64_t q = (int64_t)((double)num * inv_den);
    int64_t r = num - q * den;
    while (r < 0) { q--; r += den; }
    while (r >= den) { q++; r -= den; }
    return q;
}

// wqm 是否同块均匀 (8 次 64 位比较, 默认全 128 时成立)
static inline int wqm_is_uniform(const uint8_t* wqm)
{
    uint64_t pat;
    memcpy(&pat, wqm, sizeof(pat));
    for (int i = 1; i < 8; i++)
    {
        uint64_t v;
        memcpy(&v, wqm + i * 8, sizeof(v));
        if (v != pat)
            return 0;
    }
    return 1;
}

//======================================================================================================================
// 均匀 wqm 的量化参数缓存
//   den[k] = s_norm_vals[k] * wqm0 * scale
//   inv[k] = 1/den[k]        (double 估商, 余数校正担保精确)
//   add[k] = (bias_num*den[k]+16) >> 5   (量化偏置)
//   thr[k] = den[k] - add[k]              (mag < thr ⇒ 商必为 0, 免除法)
// 只依赖 (qp, wqm0, bias_num), 帧内恒定; 每线程各一份避免共享写竞争。
//======================================================================================================================
typedef struct
{
    int     valid;
    int     qp;
    int     wqm0;
    int     bias_num;
    int64_t den[6];
    double  inv[6];
    int64_t add[6];
    int64_t thr[6];
    // 阈值换算到 dct 定义域: |dct| < thr_d[i] ⇔ (|dct|<<ts) + add < den ⇔ 商为 0
    // thr_d[i] = ceil(thr[cls] / 2^ts) - 1 = floor((thr[cls] - 1) / 2^ts)
    int32_t thr_d[64];
} quant_fast_tab;

static __thread quant_fast_tab s_qft;

static inline const quant_fast_tab* quant_fast_tab_get(int qp, int wqm0, int bias_num, int scale)
{
    quant_fast_tab* t = &s_qft;
    if (t->valid && t->qp == qp && t->wqm0 == wqm0 && t->bias_num == bias_num)
        return t;

    for (int k = 0; k < 6; k++)
    {
        int64_t den = (int64_t)s_norm_vals[k] * wqm0 * scale;
        int64_t add = ((int64_t)bias_num * den + 16) >> 5;
        t->den[k] = den;
        t->inv[k] = 1.0 / (double)den;
        t->add[k] = add;
        t->thr[k] = den - add;
    }
    int total_shift = g_dequant_shift[qp] + 17;
    for (int i = 0; i < 64; i++)
    {
        int64_t thr = t->thr[s_norm_class[i]];
        // floor((thr - 1) / 2^ts): thr<=0 时结果 <0, 比较恒成立 -> 必定走精确路径
        t->thr_d[i] = (int32_t)((thr - 1) >> total_shift);
    }
    t->qp = qp;
    t->wqm0 = wqm0;
    t->bias_num = bias_num;
    t->valid = 1;
    return t;
}

void quant_8x8(int16_t* level, const int32_t* dct, int qp, const uint8_t* wqm, int bias_num)
{
    int scale = g_dequant_scale[qp];
    int shift = g_dequant_shift[qp];
    int total_shift = shift + 17;

    if (!wqm_is_uniform(wqm))
    {
        // 非均匀 wqm: 分母逐位置不同, 走整数除法 (与原始公式一致)
        for (int i = 0; i < 64; i++)
        {
            int64_t q_div = (int64_t)g_dct_norm[i] * wqm[i] * scale;
            int64_t q_num = (int64_t)dct[i] << total_shift;
            int64_t bias = ((int64_t)bias_num * q_div + 16) >> 5;
            int64_t mag = q_num >= 0 ? q_num : -q_num;
            int64_t lvl = (mag + bias) / q_div;
            if (q_num < 0)
                lvl = -lvl;
            level[i] = (int16_t)clip3((int)lvl, -32768, 32767);
        }
        return;
    }

    // 均匀 wqm (默认全 128): 分母只有 6 种取值, 参数按 (qp, wqm0, bias_num) 缓存
    const quant_fast_tab* t = quant_fast_tab_get(qp, wqm[0], bias_num, scale);

    // 逐 4 系数处理: 纯 C 分支逐系数量化。
    for (int i = 0; i < 64; i += 4)
    {
        const int mask = 0xF;
        for (int k = 0; k < 4; k++)
        {
            int i2 = i + k;
            if (!((mask >> k) & 1))
            {
                level[i2] = 0;
                continue;
            }
            int cls = s_norm_class[i2];
            int32_t d = dct[i2];
            int64_t den = t->den[cls];
            int64_t add = t->add[cls];
            int64_t mag = (int64_t)(d < 0 ? -(int64_t)d : (int64_t)d) << total_shift;

            int64_t lvl = quant_div_exact(mag + add, den, t->inv[cls]);
            if (d < 0)
                lvl = -lvl;
            if (lvl > 32767)
                lvl = 32767;
            else if (lvl < -32768)
                lvl = -32768;
            level[i2] = (int16_t)lvl;
        }
    }
}

//======================================================================================================================
// 反量化: 与解码器完全一致
// coeff = ((level * wqm >> 3) * scale >> 4 + rnd) >> shift
// 其中 rnd = 2^(shift-1)
//======================================================================================================================
void dequant_8x8(int16_t* coeff, const int16_t* level, int qp, const uint8_t* wqm)
{
    int scale = g_dequant_scale[qp];
    int shift = g_dequant_shift[qp];
    int rnd = 1 << (shift - 1);

    for (int i = 0; i < 64; i++)
    {
        int tmp = ((level[i] * wqm[i]) >> 3) * scale;
        tmp = (tmp >> 4) + rnd;
        coeff[i] = (int16_t)(tmp >> shift);
    }
}

//======================================================================================================================
// 获取默认加权量化矩阵 (全 128, 即 weight_quant_flag = 0 时)
//======================================================================================================================
void get_default_wqm(uint8_t* wqm)
{
    memset(wqm, 128, 64);
}

//======================================================================================================================
// 根据标准表 60 生成加权量化矩阵
//   model_idx   : 量化模型索引 (0~2, 对应 weight_quant_param_index)
//   param_delta : 参数增量 (int8[6], NULL 表示使用默认参数)
// 标准参数数组:
//   wqP[0] = {128,  98, 106, 116, 116, 128}  (Default)
//   wqP[1] = {135, 143, 143, 160, 160, 213}  (Base1)
//   wqP[2] = {128,  98, 106, 116, 116, 128}  (Base2, 同 Default)
//======================================================================================================================
void build_wqm(uint8_t* wqm, int model_idx, const int8_t* param_delta)
{
    // 基础参数 (来自 g_wq_param 表)
    static const uint8_t base_params[3][6] =
    {
        { 128,  98, 106, 116, 116, 128 },   // Default
        { 135, 143, 143, 160, 160, 213 },   // Base1
        { 128,  98, 106, 116, 116, 128 },   // Base2
    };

    if (model_idx < 0 || model_idx > 2)
        model_idx = 0;

    // 计算当前参数 (基础值 + 增量)
    uint8_t params[6];
    for (int i = 0; i < 6; i++)
    {
        int val = base_params[model_idx][i];
        if (param_delta)
            val += param_delta[i];
        params[i] = (uint8_t)clip3(val, 0, 255);
    }

    // 根据模型 0 的索引表填充 WQM
    for (int i = 0; i < 64; i++)
        wqm[i] = params[s_wqm_model0[i]];
}

//======================================================================================================================
// Trellis 量化 (RDO 量化系数优化)
//
// 算法 (简化 Viterbi, 参考 x264 trellis):
//   1. 先做常规量化得到初始 level
//   2. 按扫描顺序从高频到低频遍历非零系数
//   3. 对每个非零系数, 计算两个选择的 RDO 代价:
//      a. 保留: cost = distortion(dct - dequant(level)) + λ * rate(level, run)
//      b. 置零: cost = distortion(dct - 0) + λ * 0
//   4. 选择代价更小的方案
//
// 失真计算 (变换域 -> 像素域归一化):
//   IDCT(DCT(x))[i][j] = D[i]*D[j]/2^10 * x[i][j]
//   g_dct_norm[i*8+j] = D[i]*D[j]
//   d_pixel = (dct[i] - dequant_val)^2 * 1024 / g_dct_norm[i]
//
// 码率估计 (精确 AVS VLC 查表):
//   vlc_coeff_bits() 用真实 VLC 表 (level/run -> code) + egk 位数计算,
//   与 write_coeff_vlc 的常规码/逃逸码路径一致。旧版用 2*log2 粗估把 run
//   重复计位 (run=1 估 6 bit, 实际 2~4 bit), rate 高估约 2 倍 → 高 QP 过度
//   置零 (QP44 掉 2.05dB / 码率降 38%)。修正后按五点 RD 扫描定标 λ*=3.5。
//   run 方向与编码一致 (更低频方向的连续零数), 预计算自初始量化结果。
//======================================================================================================================

// 计算单个系数的反量化值 (与 dequant_8x8 一致)
static inline int trellis_dequant(int level, int wqm_val, int scale, int shift)
{
    int tmp = ((level * wqm_val) >> 3) * scale;
    int rnd = 1 << (shift - 1);
    tmp = (tmp >> 4) + rnd;
    return tmp >> shift;
}

void trellis_quant_8x8(int16_t* level, const int32_t* dct, int qp,
                       const uint8_t* wqm, double lambda, int bias_num, int tab_kind)
{
    // 步骤 1: 常规量化 (偏置与常规量化一致)
    quant_8x8(level, dct, qp, wqm, bias_num);

    int scale = g_dequant_scale[qp];
    int shift = g_dequant_shift[qp];
    const uint8_t* scan_tab = g_inv_scan;
    // trellis 置零激进度定标: 精确 VLC 码率下扫描 0.5~12, 谷底 3.5
    //   (720p testsrc2 五点 RD,BD-rate -12.8% vs 关闭; 见项目笔记)
    lambda *= 3.5;

    // 步骤 2: 预计算每个扫描位置在"原始量化结果"下的 run
    //   run = 该非零点之前 (更低频方向) 的连续零系数个数, 与 write_coeff_vlc 一致。
    //   trellis 从高频往低频遍历, 若用遍历方向的 run 会与真实编码反向 → 码率估计失真。
    //   这里固定用初始量化的 run 作估计基准 (置零只让 run 增, 差异在可接受范围)。
    int run_at[64];
    {
        int last_pos = -1;
        for (int scan_pos = 0; scan_pos < 64; scan_pos++)
        {
            int block_pos = scan_tab[scan_pos];
            run_at[block_pos] = level[block_pos] ? (scan_pos - last_pos - 1) : 0;
            if (level[block_pos])
                last_pos = scan_pos;
        }
    }

    // 步骤 3: 从高频到低频遍历, 对每个非零系数做 RDO 决策
    for (int scan_pos = 63; scan_pos >= 0; scan_pos--)
    {
        int block_pos = scan_tab[scan_pos];
        int orig_level = level[block_pos];
        if (orig_level == 0)
            continue;

        int wqm_val = wqm[block_pos];
        int norm = g_dct_norm[block_pos];

        int dequant_val = trellis_dequant(orig_level, wqm_val, scale, shift);
        int64_t diff_keep = (int64_t)dct[block_pos] - dequant_val;
        int64_t diff_zero = (int64_t)dct[block_pos];
        double dist_keep = (double)(diff_keep * diff_keep) * 1024.0 / (double)norm;
        double dist_zero = (double)(diff_zero * diff_zero) * 1024.0 / (double)norm;

        // 精确码率: 保留时 (level, run) 的真实 VLC 位数; 置零时该点无直接码率
        int rate_keep = vlc_coeff_bits(orig_level, run_at[block_pos], tab_kind, 0);
        double cost_keep = dist_keep + lambda * rate_keep;
        double cost_zero = dist_zero;

        if (cost_zero < cost_keep)
            level[block_pos] = 0;
    }
}
