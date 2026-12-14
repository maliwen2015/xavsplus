//======================================================================================================================
// rc_2pass.h - AVS+ 2-pass VBR 码率控制模块
//
// 两遍编码:
//   Pass 1: 正常编码, 记录每帧统计 (pic_type, complexity, bits, qp) 到 stats 文件
//   Pass 2: 读取 stats, 基于全局码率分配 + VBV 演进规划每帧 QP
//
// 纯编码器侧优化, 输出码流仍符合 AVS+ 标准 (GB/T 20090.16-2016)
//======================================================================================================================
#ifndef XAVSPLUS_RC_2PASS_H
#define XAVSPLUS_RC_2PASS_H

#include <xavsplus.h>
#include "xavsplus_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 单帧统计记录 (Pass 1 写入, Pass 2 读取)
//======================================================================================================================
typedef struct
{
    int      pic_type;      // 0=I, 1=P, 2=B
    int      complexity;    // 帧复杂度 (SATD 估计)
    int      bits;          // 实际编码位数
    int      qp;            // 实际使用 QP
} rc_2pass_record_t;

//======================================================================================================================
// 2-pass 上下文
//======================================================================================================================
typedef struct
{
    int                pass;            // 0=单遍, 1=第一遍, 2=第二遍
    int                frame_count;     // 已记录/已消费帧数
    int                capacity;        // 数组容量 (pass2 加载时确定)
    rc_2pass_record_t* records;         // 帧统计数组 (pass2 使用)

    // Pass 2: 全局规划参数
    double             planned_rf;      // 全局 rate_factor (使总码率匹配目标)
    double             qcomp;           // 复杂度压缩因子 (与 ratecontrol 一致, 0.6)
    double             rf_factor_i;     // I 帧 rate_factor 倍率 (0.5)
    double             rf_factor_b;     // B 帧 rate_factor 倍率 (1.5)

    // Pass 2: VBV 模拟状态 (逐帧推进)
    double             vbv_fill;        // VBV 缓冲填充量 (bits)
    double             vbv_max;         // VBV 缓冲最大值 (bits)
    double             bits_per_frame;  // 每帧目标位数
    double             vbv_margin_ratio;// VBV 安全余量比例
    int                qp_min;          // QP 下限
    int                qp_max;          // QP 上限
    int                qp_step;         // 帧间 QP 最大步长
    int                last_qp;         // 上一帧 QP (步长限制)
} rc_2pass_t;

//======================================================================================================================
// 初始化 2-pass 上下文
//   rc2   : 2-pass 上下文
//   param : 编码参数 (读取 pass, qp_min/max, bitrate 等)
//   fps   : 帧率
//   vbv_max: VBV 缓冲大小 (bits)
// 返回: 0=成功, 非 0=错误
int rc_2pass_init(rc_2pass_t* rc2, const xavsplus_param* param,
                  double fps, double vbv_max);

//======================================================================================================================
// Pass 1: 记录一帧统计 (编码完成后调用)
//   rc2         : 2-pass 上下文
//   pic_type    : 帧类型 (0=I, 1=P, 2=B)
//   complexity  : 帧复杂度 (SATD)
//   bits        : 实际编码位数
//   qp          : 实际使用 QP
// 返回: 0=成功, 非 0=错误 (内存分配失败)
int rc_2pass_record_frame(rc_2pass_t* rc2, int pic_type,
                           int complexity, int bits, int qp);

//======================================================================================================================
// Pass 1: 保存统计到文件 (编码结束时调用)
//   rc2       : 2-pass 上下文
//   file_path : stats 文件路径
// 返回: 0=成功, 非 0=错误
int rc_2pass_save_stats(const rc_2pass_t* rc2, const char* file_path);

//======================================================================================================================
// Pass 2: 从文件加载统计
//   rc2       : 2-pass 上下文
//   file_path : stats 文件路径
// 返回: 0=成功, 非 0=错误
int rc_2pass_load_stats(rc_2pass_t* rc2, const char* file_path);

//======================================================================================================================
// Pass 2: 全局码率规划 (加载 stats 后调用一次)
//   计算全局 rate_factor 使总码率匹配目标, 并模拟 VBV 演进
//   rc2          : 2-pass 上下文
//   target_bits  : 整个序列目标总位数 (bitrate * 1000 * frame_count / fps)
// 返回: 0=成功, 非 0=错误
int rc_2pass_plan(rc_2pass_t* rc2, double target_bits);

//======================================================================================================================
// Pass 2: 获取一帧的规划 QP (编码前调用, 替代 ratecontrol_select_qp)
//   rc2          : 2-pass 上下文
//   pic_type     : 帧类型
//   complexity   : 当前帧复杂度 (Pass 2 仍可做 lookahead, 但主要用 pass1 记录)
//   out_qp       : 输出 QP
// 返回: 0=成功, 非 0=错误 (stats 耗尽)
int rc_2pass_get_frame_qp(rc_2pass_t* rc2, int pic_type,
                           int complexity, int* out_qp);

//======================================================================================================================
// 释放资源
void rc_2pass_close(rc_2pass_t* rc2);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_RC_2PASS_H