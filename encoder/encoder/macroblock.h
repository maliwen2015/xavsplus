//======================================================================================================================
// macroblock.h - AVS+ 宏块编码模块
//
// 负责宏块级别的码流写入与重建:
//   1. 写入宏块头 (mb_type, 预测模式, CBP, qp_delta, MV 等)
//   2. 残差编码 (正变换 + 量化 + 熵写入)
//   3. 重建像素 (反量化 + 反变换 + 叠加预测), 供后续宏块参考
//
// 参照解码器 dec_macroblock_I8x8 / dec_macroblock_P16x16 等函数的逆过程
// 码流写入顺序与解码器读取顺序严格一致 (GB/T 20090.16-2016 第 7.4 节)
//======================================================================================================================
#ifndef XAVSPLUS_MACROBLOCK_H
#define XAVSPLUS_MACROBLOCK_H

#include "xavsplus_internal.h"
#include "common/bitstream.h"
#include "common/entropy.h"
#include "common/dct.h"
#include "common/quant.h"
#include "common/predict.h"
#include "common/mc.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 宏块编码上下文 (在一次宏块编码过程中使用的临时状态)
//======================================================================================================================
typedef struct
{
    // 输出位流
    bits_writer*  bw;
    aec_encoder* aenc;        // 非 NULL 表示使用 AEC, 否则使用 VLC
    int          aec_enable;

    // 当前帧信息
    enc_frame*   curr;        // 当前编码帧 (含原始像素与重建像素)
    enc_frame*   ref[2];      // 参考帧 [0=前向, 1=后向]

    // 带边界扩展的参考帧 (用于运动补偿, 与解码器边界扩展语义一致)
    // 像素 (x, y) 在 ref_pad 中的位置: (x + MC_PAD) + (y + MC_PAD) * ref_pad_stride
    const uint8_t* ref_pad[3];      // 前向参考帧 [0]=luma, [1]=cb, [2]=cr
    int            ref_pad_stride[3];
    const uint8_t* ref_pad_bwd[3];  // 后向参考帧 (B 帧使用) [0]=luma, [1]=cb, [2]=cr
    int            ref_pad_bwd_stride[3];

    // 编码参数
    int          fixed_qp;    // 1=固定 QP, 不写 qp_delta
    int          cur_qp;      // 当前 QP (随 qp_delta 累积)
    int          prev_qp_delta; // 上一个宏块的 qp_delta (用于 AEC 上下文)
    int          pic_type;    // 0=I, 1=P, 2=B
    int          frame_coding; // 0=场编码, 1=帧编码 (影响 ref_idx 位数)
    int          pic_ref_flag; // picture_reference_flag (0=多参考, 1=单参考)
    int          skip_mode_flag;
    int          weight_quant_enable;
    const uint8_t* wqm;       // 加权量化矩阵 (NULL 表示使用默认)
    int          trellis_enable;  // Trellis 量化 (0=禁用, 1=启用)
    int          qz_bias_inter;   // 帧间量化偏置分子 (RC 驱动, 16=round, 更低=激进置零)
    int          qz_bias_intra;   // 帧内量化偏置分子 (默认 16=round)
    int          emergency_skip;  // CBR 紧急 L1: P 帧残差全部跳过 (CBP 强制 0, mode/MV 照常)

    // Weighted prediction (从 encoder_ctx 传入, 供宏块编码使用)
    uint8_t      slice_wp_flag;      // 条带级加权预测开关
    uint8_t      mb_wp_flag;         // 宏块级加权预测控制 (0=所有MB统一, 1=每MB独立)
    uint8_t      wp_luma_scale[4];   // 亮度缩放参数 (每参考帧一组)
    int8_t       wp_luma_delta[4];   // 亮度平移参数
    uint8_t      wp_chroma_scale[4]; // 色度缩放参数
    int8_t       wp_chroma_delta[4]; // 色度平移参数

    // B 帧运动矢量缩放参数 (与解码器 back_mv_scale/back_idx_xor 对应)
    int          back_idx_xor;    // 后向参考帧索引异或值 (帧编码=1)
    int          back_mv_scale[4]; // B_Sym 后向 MV 缩放因子
    int          ref_dist[4];     // 参考帧距离 [0]=前向, [1]=后向
    int          den_dist[4];     // 距离倒数 (512/dist)
    // colocated MV (用于 B_Direct, 指向后向参考帧的 col_mvs)
    const enc_col_mvs* col_mvs;   // 后向参考帧的 col_mvs 数组 (已带场偏移)
    int          col_mb_width;    // 宏块列数 (用于 col_mvs 索引)
    // B 场编码: 后向参考帧的场信息 (供 get_bd_mv 场编码分支使用)
    int          col_topfield_first;  // 后向参考帧的 topfield_first
    int          col_mb_row_cnt;      // 后向参考帧的场宏块行数
    const enc_col_mvs* col_mvs_base;  // 后向参考帧 col_mvs 起始指针 (不带场偏移, 用于 dec_idx 计算)
    int          col_frame_coding;    // 后向参考帧的 frame_coding (0=场, 1=帧)
    const enc_frame* col_frame;       // 后向参考帧指针 (用于读取 bd_dist)

    // 相邻宏块上下文 (用于预测模式推导与环路滤波)
    mb_context*  left_mb;     // 左侧宏块上下文
    mb_context*  top_line;    // 上方宏块行 (数组, 按 mb_x 索引)
    mb_context*  cur_line;    // 当前宏块行 (数组, 按 mb_x 索引)

    // 宏块坐标
    int          mb_x;
    int          mb_y;
    int          mb_width;    // 图像宏块列数

    // AEC MVD 上下文: 前一块的绝对MVD值 (与解码器 mvd_a[2][2] 对应)
    // [0]=第一个分区, [1]=第二个分区; [][0]=x, [][1]=y
    int16_t      mvd_abs[2][2];

    // 场编码参数 (frame_coding=0 时有效)
    int          field_parity;       // 当前场极性: 0=顶场, 1=底场
    int          field_idx;          // 0=第一场, 1=第二场
    int          mb_height_field;    // 场宏块行数 (= mb_height / 2)
    const uint8_t* ref_pad_field[4][3];  // 4个参考场的padded平面 [场索引][平面]
    int          ref_pad_field_stride[4][3];
    int          ref_dist_field[4]; // 4个参考场的DistanceIndex
    int          den_dist_field[4]; // 512/dist
    int          field_plane_offset[3]; // 当前场各平面的起始偏移 (0 或 stride)
    int          field_stride_mult;     // 步长倍数 (场编码=2, 帧编码=1)
    int          cur_ref_idx;       // 当前宏块的参考场索引 (场编码用)

    int          skip_cbp_write;   // VLC B 帧 I_8x8 时跳过 cbp 写入 (cbp 已编码在 mb_type 中)

    const dsp_funcs_t* dsp;       // SIMD dispatch table
} mb_encode_ctx;

//======================================================================================================================
// 编码一个 I 帧宏块 (I_8x8)
//   ctx : 编码上下文
//   mb  : 宏块信息 (含预测模式, CBP, QP, 系数等)
// 返回: 0=成功, 非 0=错误
int macroblock_encode_i(mb_encode_ctx* ctx, mb_info* mb);

//======================================================================================================================
// 计算 P 帧宏块的 MVP (运动矢量预测值, 1/4 像素)
//   供 analyse 阶段作为 ME 搜索中心与 MVD 代价基准, 与编码时使用的
//   compute_mvp_b16x16(ctx, 0, ref_idx) 完全一致
//   ref_idx: 参考帧索引 (帧编码 0/1, 场编码 0..3)
//======================================================================================================================
mv_t macroblock_mvp_p16x16(mb_encode_ctx* ctx, int ref_idx);

//======================================================================================================================
// 编码一个 P 帧宏块
//   ctx        : 编码上下文
//   mb         : 宏块信息
//   is_skip    : 1=Skip 宏块 (不写 mb_type 与残差), 0=正常宏块
// 返回: 0=成功, 非 0=错误
int macroblock_encode_p(mb_encode_ctx* ctx, mb_info* mb, int is_skip);

//======================================================================================================================
// 编码一个 B 帧宏块
//   ctx        : 编码上下文
//   mb         : 宏块信息
//   is_skip    : 1=Skip 宏块, 0=正常宏块
// 返回: 0=成功, 非 0=错误
int macroblock_encode_b(mb_encode_ctx* ctx, mb_info* mb, int is_skip);

//======================================================================================================================
// 写入宏块跳过游程 (mb_skip_run)
//   ctx       : 编码上下文
//   skip_run  : 跳过宏块数量
void macroblock_write_skip_run(mb_encode_ctx* ctx, int skip_run);

// 计算 P_Skip 宏块的预测 MV (与解码器 dec_macroblock_PSkip 一致)
// 供 CBR 紧急 L2 整帧 Skip 化在帧循环中调用
mv_t compute_skip_mv_p16x16(mb_encode_ctx* ctx);

//======================================================================================================================
// 重置宏块上下文 (每个条带开始时调用, 重置 left + top 为不可用)
//   left_mb : 左边界上下文
//   top_line: 上方宏块行数组
//   mb_count: 宏块行宽度
void macroblock_reset_context(mb_context* left_mb, mb_context* top_line, int mb_count);

//======================================================================================================================
// 重置左边界上下文 (每个宏块行开始时调用, 与解码器 reset_mbctx 一致)
//   left_mb : 左边界上下文
void macroblock_reset_left_context(mb_context* left_mb);

//======================================================================================================================
// 重建宏块像素 (用于参考)
//   ctx : 编码上下文 (curr 指向重建帧)
//   mb  : 宏块信息 (含预测模式, MV, CBP, 系数等)
// 该函数执行:
//   - 帧内预测或帧间运动补偿生成预测像素
//   - 若有残差: 反量化 + 反变换叠加到预测
//   - 结果写入 ctx->curr 的重建平面
void macroblock_reconstruct(mb_encode_ctx* ctx, mb_info* mb);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_MACROBLOCK_H