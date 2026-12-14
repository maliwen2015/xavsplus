//======================================================================================================================
// dsp.c - DSP dispatch table initialization
//
// Initializes the dsp_funcs_t function-pointer table with C defaults only.
// Modeled after the decoder's dsp_funcs_init() at avsplus.c:19866.
//======================================================================================================================
#include "dsp.h"
#include "common/dct.h"
#include "common/quant.h"
#include "common/predict.h"
#include "common/mc.h"
#include <string.h>

//======================================================================================================================
// motion_search_integer_ex 声明 (定义在 mc.c)
//======================================================================================================================
extern void motion_search_integer_ex(const uint8_t* src, int src_stride,
                                     const uint8_t* ref, int ref_stride,
                                     int mb_x, int mb_y, int w, int h,
                                     int search_range, int me_method,
                                     int pic_w, int pic_h,
                                     int pred_mx, int pred_my,
                                     int* out_mx, int* out_my, int* out_cost);

//======================================================================================================================
// 环路滤波 C 实现声明 (定义在 encoder/loop_filter.c, 非 static 以供 dsp 注册)
//======================================================================================================================
void lf_luma_ver_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
void lf_chroma_ver_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
void lf_luma_hor_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
void lf_chroma_hor_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
void lf_luma_ver_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc);
void lf_chroma_ver_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2]);
void lf_luma_hor_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc);
void lf_chroma_hor_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2]);

//======================================================================================================================
// 加权预测 C 参考实现 (原位于 simd/weight_pred_sse4.c, 移至此处使纯 C 构建可用)
//
// 算法 (每像素 p):
//   t  = saturate_int16( (int16)p * scale + 16 );   // _mm_adds_epi16
//   t  = t >> 5 (算术右移, 有符号);                  // _mm_srai_epi16
//   t  = saturate_int16( t + delta );               // _mm_adds_epi16
//   p' = clip_uint8(t);                             // _mm_packus_epi16
// 位精确对应 SSE4.1 实现 (simd/weight_pred_sse4.c) 与解码器实现
//======================================================================================================================
static inline int16_t wp_sat_add_i16(int a, int b)
{
    int s = a + b;
    if (s > 32767)  s = 32767;
    else if (s < -32768) s = -32768;
    return (int16_t)s;
}

static inline uint8_t wp_clip_u8(int v)
{
    if (v < 0)   return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

// 纯 C 单像素加权: _mm_mullo_epi16 保留 (p * scale) 的低 16 位
static inline uint8_t wp_weight_pixel_c(uint8_t p, int scale, int delta)
{
    int16_t mul = (int16_t)((int16_t)p * (int16_t)scale);
    int16_t t   = wp_sat_add_i16(mul, 16);
    t = (int16_t)(t >> 5);                       // 算术右移
    t = wp_sat_add_i16(t, (int16_t)delta);
    return wp_clip_u8(t);
}

void weight_pred_16xN_c(uint8_t* dst, int pitch, int scale, int delta, int N)
{
    assert(((uintptr_t)dst & 15) == 0);
    assert((pitch & 15) == 0);
    for (int i = 0; i < N; i++)
    {
        for (int j = 0; j < 16; j++)
            dst[j] = wp_weight_pixel_c(dst[j], scale, delta);
        dst += pitch;
    }
}

void weight_pred_8xN_c(uint8_t* dst, int pitch, int scale, int delta, int N)
{
    assert((N & 3) == 0);
    for (int i = 0; i < N; i++)
    {
        for (int j = 0; j < 8; j++)
            dst[j] = wp_weight_pixel_c(dst[j], scale, delta);
        dst += pitch;
    }
}

void weight_pred_4xN_c(uint8_t* dst, int pitch, int scale, int delta, int N)
{
    assert((N & 3) == 0);
    for (int i = 0; i < N; i++)
    {
        for (int j = 0; j < 4; j++)
            dst[j] = wp_weight_pixel_c(dst[j], scale, delta);
        dst += pitch;
    }
}

//======================================================================================================================
// Pixel averaging (C reference): dst = (src1 + src2 + 1) >> 1
//======================================================================================================================
void pixel_avg_c(uint8_t* dst, int dst_stride,
                 const uint8_t* src1, int src1_stride,
                 const uint8_t* src2, int src2_stride, int w, int h)
{
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
            dst[i] = (uint8_t)((src1[i] + src2[i] + 1) >> 1);
        dst  += dst_stride;
        src1 += src1_stride;
        src2 += src2_stride;
    }
}

//======================================================================================================================
// DSP initialization
//======================================================================================================================
void dsp_funcs_init(dsp_funcs_t* dsp, int use_simd)
{
    (void)use_simd;   // 纯 C 构建无 SIMD 可覆盖
    // Step 1: Assign all C defaults
    dsp->fdct_8x8          = fdct_8x8;
    dsp->idct_8x8_add      = idct_8x8_add;
    dsp->sub_block_8x8     = sub_block_8x8;
    dsp->quant_8x8         = quant_8x8;
    dsp->dequant_8x8       = dequant_8x8;
    dsp->intra_pred_luma   = intra_pred_luma;
    dsp->intra_pred_chroma = intra_pred_chroma;
    dsp->get_intra_refs_luma = get_intra_refs_luma;
    dsp->mc_luma           = mc_luma;
    dsp->mc_chroma         = mc_chroma;
    dsp->mc_copy           = mc_copy;
    dsp->pixel_avg         = pixel_avg_c;
    dsp->mc_luma_safe      = mc_luma_safe;
    dsp->mc_chroma_safe    = mc_chroma_safe;
    // 环路滤波 C 默认实现 (与解码器 LF 行为一致)
    dsp->lf_luma_ver_bs2   = lf_luma_ver_bs2_c;
    dsp->lf_chroma_ver_bs2 = lf_chroma_ver_bs2_c;
    dsp->lf_luma_hor_bs2   = lf_luma_hor_bs2_c;
    dsp->lf_chroma_hor_bs2 = lf_chroma_hor_bs2_c;
    dsp->lf_luma_ver_bs1   = lf_luma_ver_bs1_c;
    dsp->lf_chroma_ver_bs1 = lf_chroma_ver_bs1_c;
    dsp->lf_luma_hor_bs1   = lf_luma_hor_bs1_c;
    dsp->lf_chroma_hor_bs1 = lf_chroma_hor_bs1_c;
    dsp->loop_filter       = NULL;  // 整平面入口保留, 当前未使用
    // 加权预测 C 默认实现
    dsp->weight_pred_16xN  = weight_pred_16xN_c;
    dsp->weight_pred_8xN   = weight_pred_8xN_c;
    dsp->weight_pred_4xN   = weight_pred_4xN_c;
    dsp->sad_8x8           = sad_8x8;
    dsp->sad_16x16         = sad_16x16;
    dsp->sad_generic       = sad_generic;
    dsp->satd_8x8          = satd_8x8;
    dsp->satd_16x16        = satd_16x16;
    dsp->motion_search_integer   = motion_search_integer;
    dsp->motion_search_integer_ex = motion_search_integer_ex;
    dsp->motion_search_fractional = motion_search_fractional;
    dsp->me_method         = 1;   // 默认 HEX
    dsp->predict_mv        = predict_mv;

    // 纯 C 分支: 仅使用上方 C 默认实现, 无 SIMD 覆盖。
}
