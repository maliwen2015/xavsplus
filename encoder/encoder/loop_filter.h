//======================================================================================================================
// loop_filter.h - AVS+ 环路滤波 (Deblocking Filter) 接口声明
//
// 实现 AVS+ 标准 9.11 节定义的环路滤波算法, 确保编解码一致。
// 滤波在整帧 (或整场) 编码完成后执行, 帧内预测使用滤波前的样本。
//======================================================================================================================
#ifndef XAVSPLUS_LOOP_FILTER_H
#define XAVSPLUS_LOOP_FILTER_H

#include "xavsplus_internal.h"
#include "encoder_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 每个 8x8 块的滤波信息 (从 mb_info 展开得到)
//======================================================================
typedef struct
{
    int8_t  ref_idx[2];  // [0]=前向, [1]=后向 (-1 表示未使用)
    mv_t    mv[2];       // [0]=前向, [1]=后向
    int     is_intra;    // 1=帧内块, 0=帧间块
} lf_block_info;

//======================================================================================================================
// 公开 API
//======================================================================

// 整帧滤波 (帧编码模式)
void loop_filter_frame(encoder_ctx* ctx, enc_frame* frame);

// 整帧滤波 (帧编码多条带模式)
//   slice_rows: 每条带的宏块行数 (>0 时在条带边界跳过顶部水平滤波 HB1; <=0 = 单条带)
//   条带入口解码器延迟启动滤波 (lf_my = 起始行 + 1), 边界处不做跨条带水平滤波,
//   编码器重建必须同样跳过, 否则参考帧与解码器不一致 -> 漂移
void loop_filter_frame_slice(encoder_ctx* ctx, enc_frame* frame, int slice_rows);

// 单场滤波 (场编码模式)
//   field_parity: 0=顶场, 1=底场
//   mb_height_field: 场宏块行数
//   slice_rows: 每条带的宏块行数 (>0 时在条带边界跳过顶部水平滤波; <=0 = 单条带)
void loop_filter_field(encoder_ctx* ctx, enc_frame* frame,
                       int field_parity, int mb_height_field, int slice_rows);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_LOOP_FILTER_H