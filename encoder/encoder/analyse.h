//======================================================================================================================
// analyse.h - AVS+ 模式决策模块
//
// 负责宏块级别的模式决策:
//   1. 帧内模式分析: 遍历 5 种亮度模式 + 4 种色度模式, 基于 SATD 代价选择最优
//   2. 帧间模式分析: 运动估计 + 分区大小选择 (16x16/16x8/8x16/8x8)
//   3. 代价计算: 综合 SATD + 码率估计的 RD 代价
//
// 参照 x264 的 analyse.c 模块设计
//======================================================================================================================
#ifndef XAVSPLUS_ANALYSE_H
#define XAVSPLUS_ANALYSE_H

#include "xavsplus_internal.h"
#include "common/mc.h"
#include "common/predict.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 宏块分析结果
//======================================================================================================================
typedef struct
{
    // 帧内预测模式 (4 个 8x8 亮度块)
    int intra_luma_mode[4];
    int intra_chroma_mode;

    // 帧间参数
    int mb_type;             // 宏块类型 (0=skip, 1=16x16, 2=16x8, 3=8x16, 4=8x8)
    mv_t mvs[2][4];          // [前向/后向][分区] (max 4 for P8x8)
    int ref_idx[2][4];       // 参考帧索引
    int is_skip;             // 是否为 skip 宏块

    // B 帧专用参数
    int b_mb_type;           // B 帧标准 mb_type_idx (0=B_Skip, 1=B_Direct, 2=L0, 3=L1, 4=Sym)
    int b_pred_flag;         // B 帧预测方向 (B_PRED_FWD/B_PRED_BCK/B_PRED_SYM, 0=Direct)
    int b_pred_flags[4];     // B_16x8/B_8x16 每分区预测方向 ([0-1]用于2分区, [0-3]用于B_8x8的4子块)

    // 残差相关
    int cbp;                 // 编码模板
    int qp;                  // 量化参数

    // 代价
    int64_t rd_cost;         // RD 代价
    int satd;                // SATD (用于模式选择)
} analyse_result_t;

//======================================================================================================================
// 分析一个 I 帧宏块 (帧内模式决策)
//   enc        : 编码器上下文
//   mb_x       : 宏块 x 坐标
//   mb_y       : 宏块 y 坐标
//   src        : 原始像素 (亮度平面)
//   src_stride : 原始图像行步长
//   recon      : 重建图像 (已编码部分)
//   recon_stride: 重建图像行步长
//   result     : 输出分析结果
//   qp         : 量化参数
//   top_avail  : 上方宏块行是否可用 (1=可用; 单 slice = mb_y>0, 多条带 = mb_y>条带首行)
// 返回: 0=成功, 非 0=错误
int analyse_intra_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                     const uint8_t* src, int src_stride,
                     const uint8_t* recon, int recon_stride,
                     const uint8_t* src_cb, const uint8_t* src_cr,
                     const uint8_t* recon_cb, const uint8_t* recon_cr,
                     int c_stride,
                     analyse_result_t* result, int qp, int mb_width,
                     int top_avail);

//======================================================================================================================
// 分析一个 P 帧宏块 (帧间模式决策)
//   enc        : 编码器上下文
//   mb_x       : 宏块 x 坐标
//   mb_y       : 宏块 y 坐标
//   src        : 原始像素 (亮度平面)
//   src_stride : 原始图像行步长
//   ref        : 参考帧 0 (亮度平面, 最近参考帧)
//   ref_stride : 参考帧 0 行步长
//   ref1       : 参考帧 1 (亮度平面, 更早参考帧, 可为 NULL 表示单参考)
//   ref1_stride: 参考帧 1 行步长
//   pic_w      : 图像宽度
//   pic_h      : 图像高度
//   result     : 输出分析结果
//   qp         : 量化参数
//   search_range: 运动搜索范围
//   pred_mv_x, pred_mv_y  : ref  的 MVP (1/4 像素, ME 搜索中心)
//   pred1_mv_x, pred1_mv_y: ref1 的 MVP (ref1 非空时必须有效)
//   hp0, hp1  : ref/ref1 的整帧 hpel 平面组 (mc_hpel_get 取得, i16==NULL=逐块插值路径)
//   fast_skip : QP 自适应早跳过级别 (0=关闭, 1~3 递增激进), 非 0 时改变编码决策
//   skip_mv_x/y: P_Skip 的实际 MV (由 compute_skip_mv_p16x16 得到的中值预测, 1/4 精度)
//               P_Skip 残差恒为 0, 其重建完全由该 MV 决定, 因此 skip 代价必须
//               在此位置评估; 用 (0,0) 评估会与实际重建脱节 (参考帧污染)
// 返回: 0=成功, 非 0=错误
int analyse_inter_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                     const uint8_t* src, int src_stride,
                     const uint8_t* ref, int ref_stride,
                     const uint8_t* ref1, int ref1_stride,
                     int pic_w, int pic_h,
                     analyse_result_t* result, int qp, int search_range,
                     int pred_mv_x, int pred_mv_y,
                     int pred1_mv_x, int pred1_mv_y,
                     hpel_planes_t hp0, hpel_planes_t hp1, int fast_skip,
                     int skip_mv_x, int skip_mv_y);

//======================================================================================================================
// 分析一个 B 帧宏块 (B 帧模式决策: 前向/后向/对称/双向)
//   enc           : 编码器上下文
//   mb_x, mb_y    : 宏块坐标
//   src, src_stride : 当前帧像素
//   ref_fwd, ref_fwd_stride : 前向参考帧
//   ref_bwd, ref_bwd_stride : 后向参考帧
//   pic_w, pic_h  : 图像尺寸
//   col_mvs       : 后向参考帧的 col_mvs (用于 B_Direct)
//   col_mb_width  : 宏块列数
//   ref_dist0     : 前向参考距离
//   ref_dist1     : 后向参考距离
//   bwd_ref_frame : 后向参考帧 (用于 bd_dist)
//   back_mv_scale : B_Sym 后向 MV 缩放因子
//   hp_fwd, hp_bwd: 前/后向参考帧的整帧 hpel 平面组 (i16==NULL=逐块插值路径)
//   result        : 输出分析结果
//   qp            : 量化参数
//   search_range  : 运动搜索范围
int analyse_b_mb(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                 const uint8_t* src, int src_stride,
                 const uint8_t* ref_fwd, int ref_fwd_stride,
                 const uint8_t* ref_bwd, int ref_bwd_stride,
                 const uint8_t* ref_fwd_pad, int ref_fwd_pad_stride,
                 const uint8_t* ref_bwd_pad, int ref_bwd_pad_stride,
                 int pic_w, int pic_h,
                 const enc_col_mvs* col_mvs, int col_mb_width,
                 int ref_dist0, int ref_dist1,
                 const enc_frame* bwd_ref_frame,
                 int back_mv_scale,
                 analyse_result_t* result, int qp, int search_range,
                 int pred_mv_fwd_x, int pred_mv_fwd_y,
                 int pred_mv_bwd_x, int pred_mv_bwd_y,
                 hpel_planes_t hp_fwd, hpel_planes_t hp_bwd);

//======================================================================================================================
// 分析一个 B 场宏块 (B 场模式决策: 前向/后向/对称/双向)
//   与 analyse_b_mb 类似, 但使用 4 个参考场 (场编码)
//   col_mvs_base : 后向参考帧 col_mvs 起始指针 (不带场偏移)
//   col_mb_width : 宏块列数
//   col_mb_row_cnt : 场宏块行数 (用于 dec_idx 偏移)
//   ref_dist_field : 4 个参考场的距离 [0]=前向异极性 [1]=后向同极性 [2]=前向同极性 [3]=后向异极性
//   back_mv_scale : B_Sym 后向 MV 缩放因子 (4 元素)
//   col_frame : 后向参考帧 (用于读取 bd_dist)
//   field_idx : 当前场索引 (0=第一场, 1=第二场)
int analyse_b_mb_field(const dsp_funcs_t* dsp, int mb_x, int mb_y,
                       const uint8_t* src, int src_stride,
                       const uint8_t* ref_fwd, int ref_fwd_stride,
                       const uint8_t* ref_bwd, int ref_bwd_stride,
                       const uint8_t* ref_fwd_pad, int ref_fwd_pad_stride,
                       const uint8_t* ref_bwd_pad, int ref_bwd_pad_stride,
                       const uint8_t* ref_bwd_opp_pad, int ref_bwd_opp_pad_stride,
                       const uint8_t* ref_fwd_same_pad, int ref_fwd_same_pad_stride,
                       int pic_w, int pic_h,
                       const enc_col_mvs* col_mvs_base, int col_mb_width, int col_mb_row_cnt,
                       const int ref_dist_field[4], const int back_mv_scale[4],
                       const enc_frame* col_frame, int field_idx,
                       analyse_result_t* result, int qp, int search_range,
                       int pred_mv_fwd_x, int pred_mv_fwd_y,
                       int pred_mv_bwd_x, int pred_mv_bwd_y);

//======================================================================================================================
// 计算宏块的 CBP (检查哪些块有非零量化系数)
//   result    : 分析结果 (包含 cbp 输出)
//   luma_coeff: 4 个亮度块的量化电平
//   cb_coeff  : Cb 块量化电平
//   cr_coeff  : Cr 块量化电平
// 该函数在量化完成后调用, 根据 cbp 决定是否编码残差
void analyse_compute_cbp(analyse_result_t* result,
                         const int16_t luma_coeff[4][64],
                         const int16_t cb_coeff[64],
                         const int16_t cr_coeff[64]);

//======================================================================================================================
// RD 代价计算 (简化版: SATD + lambda * bits)
//   satd    : 残差 SATD
//   bits    : 估计的编码位数
//   qp      : 量化参数 (用于计算 lambda)
// 返回: RD 代价
int64_t analyse_rd_cost(int satd, int bits, int qp);

//======================================================================================================================
// AQ 自适应量化: 计算宏块 QP 偏移量
//   src        : 当前宏块亮度像素 (16x16)
//   src_stride : 行步长
//   aq_strength: AQ 强度 (0.0-1.0)
//   frame_qp   : 帧级 QP
// 返回: QP 偏移量 (正值=提高 QP 降低质量, 负值=降低 QP 提高质量)
// 算法: 基于宏块方差, 高方差区域 (纹理复杂) 降低 QP, 低方差区域 (平坦) 提高 QP
//        qp_offset = aq_strength * log2(variance / avg_variance) * (-1.0)
int aq_compute_qp_offset(const uint8_t* src, int src_stride,
                         double aq_strength, int frame_qp);

// P 帧子分区搜索开关 (快速档优化): 1=帧间限 16x16, 跳过 16x8/8x16/8x8 搜索。
// 由编码器 open 从 param.sub_partition_disable 同步, 默认 0=全分区。
extern int g_ana_sub_partition_disable;

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_ANALYSE_H