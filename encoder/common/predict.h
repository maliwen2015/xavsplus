//======================================================================================================================
// predict.h - AVS+ 帧内预测模块
// 基于 8x8 块的帧内预测, 包含 5 种亮度模式和 4 种色度模式
//======================================================================================================================
#ifndef XAVSPLUS_PREDICT_H
#define XAVSPLUS_PREDICT_H

#include <stdint.h>

//======================================================================================================================
// 可用性标志位 (avail 字段的 bit 定义)
// 用于判断相邻块是否已重建, 从而决定参考样本是否可用
#define AVAIL_LEFT      0x01    // bit 0: 左块可用
#define AVAIL_TOP       0x02    // bit 1: 上块可用
#define AVAIL_TOP_LEFT  0x04    // bit 2: 左上块可用
#define AVAIL_TOP_RIGHT 0x08    // bit 3: 右上块可用
#define AVAIL_LEFT_DOWN 0x10    // bit 4: 左下块可用

//======================================================================================================================
// 预测块尺寸
#define PRED_BLK_SIZE   8

//======================================================================================================================
// 亮度帧内预测
//   dst         : 预测输出缓冲 (8x8)
//   dst_stride  : 输出行步长
//   mode        : 预测模式 (0=Vert, 1=Hor, 2=DC, 3=Down_Left, 4=Down_Right)
//   left        : 左侧参考样本 [0..7] (从上到下)
//   top         : 上方参考样本 [0..7] (从左到右)
//   top_left    : 左上角参考样本
//   top_right   : 右上角参考样本 [0..7] (从左到右, 用于 Down_Left 模式)
//   left_down   : 左下角参考样本 [0..7] (从上到下, 用于 Down_Right 模式)
//   avail       : 可用性标志 (AVAIL_* 位组合)
void intra_pred_luma(uint8_t* dst, int dst_stride, int mode,
                     const uint8_t* left, const uint8_t* top,
                     uint8_t top_left, const uint8_t* top_right, const uint8_t* left_down,
                     int avail);

//======================================================================================================================
// 色度帧内预测 (8x8 色度块, 4:2:0)
//   dst         : 预测输出缓冲 (8x8)
//   dst_stride  : 输出行步长
//   mode        : 预测模式 (0=DC, 1=Horizontal, 2=Vertical, 3=Plane)
//   left        : 左侧参考样本 [0..7]
//   top         : 上方参考样本 [0..7]
//   top_left    : 左上角参考样本
//   top_right   : 右上角参考样本 [0..7] (用于 DC 模式滤波)
//   left_down   : 左下角参考样本 [0..7] (用于 DC 模式滤波)
//   avail       : 可用性标志
void intra_pred_chroma(uint8_t* dst, int dst_stride, int mode,
                       const uint8_t* left, const uint8_t* top,
                       uint8_t top_left, const uint8_t* top_right,
                       const uint8_t* left_down, int avail);

//======================================================================================================================
// 从重建图像中获取 8x8 亮度块的相邻参考样本
//   recon        : 重建图像数据 (亮度平面)
//   recon_stride : 重建图像行步长
//   mb_x         : 宏块 x 坐标 (以宏块为单位)
//   mb_y         : 宏块 y 坐标 (以宏块为单位)
//   blk_idx      : 8x8 块索引 (0=左上, 1=右上, 2=左下, 3=右下)
// 输出:
//   left[8], top[8], top_left, top_right[8], left_down[8], avail
//   top_avail    : 上方宏块行是否可用 (1=可用)。
//                  单 slice 整帧/整场编码时 = (mb_y > 0);
//                  多条带(sliced-threads)编码时 = (mb_y > 本条带首行),
//                  使条带边界与解码器 reset_top_mbs_* 的语义对齐。
void get_intra_refs_luma(uint8_t* left, uint8_t* top, uint8_t* top_left,
                         uint8_t* top_right, uint8_t* left_down, int* avail,
                         const uint8_t* recon, int recon_stride,
                         int mb_x, int mb_y, int blk_idx, int mb_width,
                         int top_avail);

//======================================================================================================================
// 最可能帧内预测模式推导 (标准表 59)
//   pred_a : 左侧块预测模式 (-1~4, -1 表示不可用)
//   pred_b : 上侧块预测模式 (-1~4, -1 表示不可用)
// 返回: 最可能模式 (0~4)
int8_t get_most_probable_mode(int pred_a, int pred_b);

#endif // XAVSPLUS_PREDICT_H