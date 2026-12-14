//======================================================================================================================
// dsp.h - DSP dispatch table initialization (modeled after x264 and decoder's dsp_funcs)
//
// Provides function-pointer table initialization for C DSP routines
// (SAD/SATD, DCT/IDCT, MC, intra prediction).
//======================================================================================================================
#ifndef XAVSPLUS_DSP_H
#define XAVSPLUS_DSP_H

#include "xavsplus_internal.h"

// 纯 C 分支: 无 SIMD 编译开关与 CPU 特性检测。

//======================================================================================================================
// Pixel averaging (C reference, used by pixel_avg dispatch)
//======================================================================================================================
void pixel_avg_c(uint8_t* dst, int dst_stride,
                 const uint8_t* src1, int src1_stride,
                 const uint8_t* src2, int src2_stride, int w, int h);

//======================================================================================================================
// DSP initialization
//   dsp     : dispatch table to fill
//   use_simd: 保留参数兼容性; 纯 C 分支忽略此参数
//======================================================================================================================
void dsp_funcs_init(dsp_funcs_t* dsp, int use_simd);

#endif // XAVSPLUS_DSP_H