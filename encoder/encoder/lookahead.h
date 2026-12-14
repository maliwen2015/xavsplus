//======================================================================================================================
// lookahead.h - 帧级复杂度预分析 + MB-tree 宏块级量化传递
//
// 功能 1: 帧级复杂度估计 (SATD 采样)
// 功能 2: MB-tree 宏块级量化传递 (基于 x264 mbtree 算法)
//   - 对 lookahead 窗口内的未来帧进行低成本运动搜索
//   - 反向传播传播代价 (propagation cost)
//   - 为每个宏块计算 QP 偏移量
//======================================================================================================================
#ifndef XAVSPLUS_LOOKAHEAD_H
#define XAVSPLUS_LOOKAHEAD_H

#include <stdint.h>

// 注意: encoder_internal.h 需要 mbtree_frame 类型,
// 而 lookahead.h 需要 encoder_ctx 类型 (循环依赖).
// 解决方案: 先定义 MB-tree 类型, 再包含 encoder_internal.h.

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// MB-tree per-MB 信息 (lookahead 运动搜索 + 传播代价)
//======================================================================================================================
typedef struct
{
    int32_t intra_cost;     // 帧内代价 (SAD vs DC 或前一帧同位置)
    int32_t inter_cost;     // 帧间代价 (SAD vs 运动补偿参考)
    int32_t prop_cost;      // 传播代价 (来自未来帧的引用)
    int16_t mvx;            // 运动矢量 x (1/4 像素精度)
    int16_t mvy;            // 运动矢量 y (1/4 像素精度)
} mbtree_mb_info;

//======================================================================================================================
// MB-tree 帧级数据
//======================================================================================================================
typedef struct mbtree_frame
{
    mbtree_mb_info* mbs;    // mb_width * mb_height 个 MB 信息
    int             mb_count;
    int             mb_width;
    int             mb_height;
    int             pic_type;   // 0=I, 1=P, 2=B
    int             referenced; // 是否被引用 (I/P 帧为 1, B 帧为 0)
} mbtree_frame;

// 现在包含 encoder_internal.h (它需要 mbtree_frame, 定义了 encoder_ctx)
#include "encoder_internal.h"

//======================================================================================================================
// lookahead_compute_complexity: 编码前计算帧级复杂度
//   ctx      : 编码器上下文 (提供 DSP 函数、参考帧、MB 尺寸)
//   frame    : 待编码帧 (像素数据已就绪)
//   pic_type : 0=I, 1=P, 2=B
// 返回: 平均 SATD per pixel (1~255), 0 表示无法计算
//======================================================================================================================
int lookahead_compute_complexity(const encoder_ctx* ctx,
                                  const enc_frame* frame,
                                  int pic_type);

//======================================================================================================================
// scenecut_detect: 检测场景切换
//   对当前帧与参考帧进行采样 SAD 比较, 判断是否发生场景切换
//   ctx       : 编码器上下文 (提供 DSP 函数、MB 尺寸)
//   cur_frame : 当前帧
//   ref_frame : 参考帧 (前一已编码帧)
//   threshold : 场景切换阈值 (平均 SAD per pixel, 超过则判定为场景切换)
// 返回: 1=场景切换, 0=否
//======================================================================================================================
int scenecut_detect(const encoder_ctx* ctx,
                     const enc_frame* cur_frame,
                     const enc_frame* ref_frame,
                     double threshold);

//======================================================================================================================
// mbtree_frame_alloc: 分配 MB-tree 帧数据
//   mb_width, mb_height: 宏块行列数
//======================================================================================================================
mbtree_frame* mbtree_frame_alloc(int mb_width, int mb_height);

//======================================================================================================================
// mbtree_frame_free: 释放 MB-tree 帧数据
//======================================================================================================================
void mbtree_frame_free(mbtree_frame* mtf);

//======================================================================================================================
// mbtree_analyse_frame: 对单帧进行 MB-tree 分析
//   - 对每个 MB 执行低成本运动搜索 (DIA, SAD)
//   - 记录 intra_cost, inter_cost, MV
//   dst_mtf     : 输出 MB-tree 帧数据
//   ctx         : 编码器上下文
//   frame       : 待分析帧
//   ref_frame   : 参考帧 (I/P 帧的前一帧, B 帧的前向参考)
//   pic_type    : 0=I, 1=P, 2=B
//======================================================================================================================
int mbtree_analyse_frame(mbtree_frame* dst_mtf,
                          const encoder_ctx* ctx,
                          const enc_frame* frame,
                          const enc_frame* ref_frame,
                          int pic_type);

//======================================================================================================================
// mbtree_propagate: 反向传播传播代价
//   - 从未来帧反向传播到参考帧
//   - 对每个 MB: prop_cost[ref_mb] += max(intra_cost - inter_cost, 0)
//   ref_mtf     : 参考帧的 MB-tree 数据 (累积 prop_cost)
//   cur_mtf     : 当前帧的 MB-tree 数据 (已分析)
//   ref_frame   : 参考帧 (用于 MB 位置映射)
//======================================================================================================================
int mbtree_propagate(mbtree_frame* ref_mtf,
                      const mbtree_frame* cur_mtf,
                      const enc_frame* ref_frame,
                      int ref_mb_width, int ref_mb_height);

//======================================================================================================================
// mbtree_compute_qp_offset: 为当前帧的每个 MB 计算 QP 偏移
//   - 基于 intra_cost 和 prop_cost 计算 QP 偏移
//   - 传播代价高的 MB (被未来帧大量引用) 降低 QP
//   - 传播代价低的 MB 提高 QP
//   mtf         : 当前帧的 MB-tree 数据 (已完成传播)
//   strength    : MB-tree 强度 (0.0-2.0, 默认 1.0)
//   qp_offsets  : 输出 QP 偏移数组 (mb_count 个, 范围 -3~+3)
//======================================================================================================================
int mbtree_compute_qp_offset(const mbtree_frame* mtf,
                              double strength,
                              int8_t* qp_offsets);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_LOOKAHEAD_H