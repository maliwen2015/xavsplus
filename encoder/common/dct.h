//======================================================================================================================
// dct.h - AVS+ 8x8 整数 DCT 正变换与反变换模块
// 正变换 fdct_8x8: 残差 -> 变换域系数 (无缩放, int32 输出)
// 反变换 idct_8x8_add: 变换域系数 + 预测 -> 重建像素 (与解码器一致)
// 矩阵关系推导 (参照 GB/T 20090.16-2016 第 9.7 节):
//   反变换: R = T8 * C * T8^T >> 10  (C 为标准 CoeffMatrix)
//   解码器存储 S = C^T (转置布局), 故 R = T8 * S^T * T8^T >> 10
//   正变换: S = T8^T * x^T * T8 (x 为残差), 465^2/2^10 缩放由量化模块处理
//======================================================================================================================
#ifndef XAVSPLUS_DCT_H
#define XAVSPLUS_DCT_H

#include <stdint.h>

//======================================================================================================================
// 残差计算: residual[i][j] = src[i][j] - pred[i][j]
//   residual    : 输出残差 (int16, 8x8)
//   res_stride  : 残差缓冲行步长 (以 int16 元素为单位)
//   src         : 原始像素 (uint8)
//   src_stride  : 原始图像行步长 (以字节为单位)
//   pred        : 预测像素 (uint8)
//   pred_stride : 预测图像行步长 (以字节为单位)
void sub_block_8x8(int16_t* residual, int res_stride,
                   const uint8_t* src, int src_stride,
                   const uint8_t* pred, int pred_stride);

//======================================================================================================================
// 前向 8x8 整数 DCT
// 输入残差, 输出未缩放的变换系数 (int32), 系数布局与解码器一致 (转置布局)
//   dct       : 输出系数缓冲 (64 个 int32)
//   residual  : 输入残差 (int16, 8x8)
//   res_stride: 残差行步长 (以 int16 元素为单位)
// 注: 输出系数未做 465^2/2^10 缩放, 该缩放由 quant_8x8 中的量化步长处理
void fdct_8x8(int32_t* dct, const int16_t* residual, int res_stride);

//======================================================================================================================
// 反向 8x8 整数 DCT (与解码器 IDCT_8x8_add_c 完全一致)
// 输入变换系数 (int16, 解码器布局), 加到预测像素上并截断到 [0,255]
//   dst        : 输出像素缓冲 (uint8, 8x8, 含预测值)
//   dst_stride : 输出行步长 (以字节为单位)
//   coeff      : 变换系数 (int16, 64 个, 解码器转置布局)
void idct_8x8_add(uint8_t* dst, int dst_stride, const int16_t* coeff);

//======================================================================================================================
// 残差重建: dst[i][j] = clip255(pred[i][j] + residual[i][j])
// 用于无变换系数时的直接拷贝 (如 skip 宏块)
//   dst        : 输出像素缓冲
//   dst_stride : 输出行步长
//   pred       : 预测像素
//   pred_stride: 预测行步长
//   residual   : 残差 (int16)
//   res_stride : 残差行步长
void add_residual_8x8(uint8_t* dst, int dst_stride,
                      const uint8_t* pred, int pred_stride,
                      const int16_t* residual, int res_stride);

#endif // XAVSPLUS_DCT_H