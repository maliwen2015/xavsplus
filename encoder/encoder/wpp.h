//======================================================================================================================
// wpp.h - 波前并行 (Wavefront Parallel Processing) 多线程编码
//
// 每宏块行独立编码, 行间通过原子进度 + 条件变量传递依赖:
//   - I 帧: 行 N+1 的 mb_x 等待行 N 的 mb_x+1 完成 (top_right 像素依赖)
//   - P/B 帧: 无跨行像素依赖 (MC 只读参考帧), 统一应用波前同步以简化实现
//
// 线程模型: 原子行号分配 + 主线程参与编码
//   - thread_count - 1 个工作线程 + 主线程
//   - 每线程通过 xavsplus_atomic_inc(&next_row) 抢占下一个待编码行
//   - 所有行完成后, 主线程按行顺序合并位流
//======================================================================================================================
#ifndef XAVSPLUS_WPP_H
#define XAVSPLUS_WPP_H

#include "encoder_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// WPP 资源管理
//======================================================================

// 分配 WPP 资源 (在 xavsplus_encoder_open 中调用)
//   ctx          : 编码器上下文
//   thread_count : 线程数 (含主线程)
//   mb_width     : 宏块列数
//   mb_height    : 宏块行数
// 返回: 0=成功, 非 0=失败
int  wpp_open(encoder_ctx* ctx, int thread_count, int mb_width, int mb_height);

// 释放 WPP 资源 (在 xavsplus_encoder_close 中调用)
void wpp_close(encoder_ctx* ctx);

//======================================================================================================================
// WPP 帧编码入口
//   替代 encode_one_frame 中的逐行循环, 改为多线程波前并行
//   ctx        : 编码器上下文 (wpp 字段必须已初始化)
//   frame      : 待编码帧
//   pic_type   : 0=I, 1=P, 2=B
//   frame_complexity : 帧复杂度估计 (0=无预分析)
//   pic_out_list : 输出包数组
//   out_count  : 输出包计数
// 返回: 0=成功, 非 0=错误
//======================================================================
int  encode_one_frame_wpp(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                           int frame_complexity, xavsplus_packet* pic_out_list, int* out_count);

//======================================================================================================================
// 场编码 WPP 入口 (bframes==0 的场编码多线程路径)
//   两场共用一个图像头; 每场单独写条带头, 场内在宏块行间做波前并行, 行位流按序位级合并
//   确定性输出 (与 ST 场编码不逐比特一致, 与帧 WPP 对 bframes==0 的行为一致)
//======================================================================
int  encode_one_frame_wpp_field(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                                int frame_complexity, xavsplus_packet* pic_out_list, int* out_count);

//======================================================================================================================
// 场编码多条带(sliced-threads)入口 (AEC 场编码的多线程路径)
//   把每个场切成若干条带 (每条带 slice_rows 行), 每条带独立 AEC + 独立条带头,
//   条带间零依赖 -> 并行编码后按序拼接。符合标准 (条带 = 光栅序连续宏块行)。
//   确定性输出 (与 ST 单条带不逐比特一致)。
//   注: 需 ctx->wpp 已初始化 (threads>1)
//======================================================================
int  encode_one_frame_field_ms(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                               int frame_complexity, xavsplus_packet* pic_out_list,
                               int* out_count, int slice_rows);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_WPP_H