//======================================================================================================================
// loop_filter.c - AVS+ 环路滤波 (Deblocking Filter) 实现
//
// 实现 AVS+ 标准 9.11 节定义的环路滤波算法。
// 滤波函数和阈值表直接从解码器 (decoder/avsplus.c) 复制, 确保编解码一致。
//
// 滤波流程:
//   1. 整帧 (或整场) 宏块编码完成后调用
//   2. 逐宏块行, 从左到右处理:
//      a. 计算每个宏块的 16 位边界强度 BS (基于 mb_info)
//      b. 对 4 条边界 (VB1/VB2/HB1/HB2) 依次滤波
//   3. 亮度: 4 条边界, 每条 2 个 8x8 段
//      色度: 2 条边界 (VB1/HB1), 每条 1 个 8x8 段 (4:2:0)
//======================================================================================================================
#include "loop_filter.h"
#include <stdlib.h>
#include <string.h>

//======================================================================================================================
// 阈值表 (从 decoder/avsplus.c:11695-11720 复制)
//======================================================================
static const uint8_t s_alpha_tab[64 + 16] =
{
    0,  0,  0,  0,  0,  0,  1,  1,  1,  1,  1,  2,  2,  2,  3,  3,
    4,  4,  5,  5,  6,  7,  8,  9,  10, 11, 12, 13, 15, 16, 18, 20,
    22, 24, 26, 28, 30, 33, 33, 35, 35, 36, 37, 37, 39, 39, 42, 44,
    46, 48, 50, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64,
    64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,
};

static const uint8_t s_beta_tab[64 + 16] =
{
    0,  0,  0,  0,  0,  0,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,
    2,  2,  3,  3,  3,  3,  4,  4,  4,  4,  5,  5,  5,  5,  6,  6,
    6,  7,  7,  7,  8,  8,  8,  9,  9,  10, 10, 11, 11, 12, 13, 14,
    15, 16, 17, 18, 19, 20, 21, 22, 23, 23, 24, 24, 25, 25, 26, 27,
    27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27, 27,
};

static const uint8_t s_tc_tab[64 + 16] =
{
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2,
    2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4,
    5, 5, 5, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 9, 9, 9,
    9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9,
};

// 色度 QP 映射表使用全局 g_chroma_qp (定义在 common/tables.c, 声明在 xavsplus_internal.h)

//======================================================================================================================
// 辅助函数 (从 decoder/avsplus.c:12600-12605 复制)
//======================================================================
static inline int16_t lf_clip_c(int v, int tc)
{
    if (v > tc) return (int16_t)tc;
    if (v < -tc) return (int16_t)-tc;
    return (int16_t)v;
}

static inline uint8_t s_clip_u8_c(int v)
{
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

static inline int bs_b_mv_diff_c(const mv_t* a, const mv_t* b)
{
    int dx = abs(a->x - b->x);
    int dy = abs(a->y - b->y);
    return (dx >= 4) || (dy >= 4);
}

//======================================================================================================================
// 8 个像素级滤波函数 (从 decoder/avsplus.c:12608-12824 复制)
//======================================================================

// BS=2 亮度垂直边界 (8 行, 修改 p1,p0,q0,q1)
void lf_luma_ver_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta)
{
    for (int row = 0; row < 8; row++)
    {
        uint8_t* r = data + row * pitch;
        int p2 = r[-3], p1 = r[-2], p0 = r[-1], q0 = r[0], q1 = r[1], q2 = r[2];

        int ap0 = abs(p0 - q0);
        if (ap0 >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int thresh = (alpha >> 2) + 2;
        int ap = (abs(p2 - p0) < beta) && (ap0 < thresh);
        int aq = (abs(q2 - q0) < beta) && (ap0 < thresh);

        int m3 = p0 + q0 + 2;
        int new_p0 = ap ? ((p1 + p0 + m3) >> 2) : ((2 * p1 + m3) >> 2);
        int new_p1 = ap ? ((2 * p1 + m3) >> 2) : p1;
        int new_q0 = aq ? ((q1 + q0 + m3) >> 2) : ((2 * q1 + m3) >> 2);
        int new_q1 = aq ? ((2 * q1 + m3) >> 2) : q1;

        r[-2] = (uint8_t)new_p1;
        r[-1] = (uint8_t)new_p0;
        r[0]  = (uint8_t)new_q0;
        r[1]  = (uint8_t)new_q1;
    }
}

// BS=2 色度垂直边界 (8 行, 只修改 p0,q0)
void lf_chroma_ver_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta)
{
    for (int row = 0; row < 8; row++)
    {
        uint8_t* r = data + row * pitch;
        int p2 = r[-3], p1 = r[-2], p0 = r[-1], q0 = r[0], q1 = r[1], q2 = r[2];

        int ap0 = abs(p0 - q0);
        if (ap0 >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int thresh = (alpha >> 2) + 2;
        int ap = (abs(p2 - p0) < beta) && (ap0 < thresh);
        int aq = (abs(q2 - q0) < beta) && (ap0 < thresh);

        int m3 = p0 + q0 + 2;
        int new_p0 = ap ? ((p1 + p0 + m3) >> 2) : ((2 * p1 + m3) >> 2);
        int new_q0 = aq ? ((q1 + q0 + m3) >> 2) : ((2 * q1 + m3) >> 2);

        r[-1] = (uint8_t)new_p0;
        r[0]  = (uint8_t)new_q0;
    }
}

// BS=2 亮度水平边界 (8 列, 修改 p1,p0,q0,q1)
void lf_luma_hor_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta)
{
    for (int c = 0; c < 8; c++)
    {
        uint8_t* col = data + c;
        int p2 = col[-pitch * 3], p1 = col[-pitch * 2], p0 = col[-pitch];
        int q0 = col[0], q1 = col[pitch], q2 = col[pitch * 2];

        int ap0 = abs(p0 - q0);
        if (ap0 >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int thresh = (alpha >> 2) + 2;
        int ap = (abs(p2 - p0) < beta) && (ap0 < thresh);
        int aq = (abs(q2 - q0) < beta) && (ap0 < thresh);

        int m3 = p0 + q0 + 2;
        int new_p0 = ap ? ((p1 + p0 + m3) >> 2) : ((2 * p1 + m3) >> 2);
        int new_p1 = ap ? ((2 * p1 + m3) >> 2) : p1;
        int new_q0 = aq ? ((q1 + q0 + m3) >> 2) : ((2 * q1 + m3) >> 2);
        int new_q1 = aq ? ((2 * q1 + m3) >> 2) : q1;

        col[-pitch * 2] = (uint8_t)new_p1;
        col[-pitch]     = (uint8_t)new_p0;
        col[0]          = (uint8_t)new_q0;
        col[pitch]      = (uint8_t)new_q1;
    }
}

// BS=2 色度水平边界 (8 列, 只修改 p0,q0)
void lf_chroma_hor_bs2_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta)
{
    for (int c = 0; c < 8; c++)
    {
        uint8_t* col = data + c;
        int p2 = col[-pitch * 3], p1 = col[-pitch * 2], p0 = col[-pitch];
        int q0 = col[0], q1 = col[pitch], q2 = col[pitch * 2];

        int ap0 = abs(p0 - q0);
        if (ap0 >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int thresh = (alpha >> 2) + 2;
        int ap = (abs(p2 - p0) < beta) && (ap0 < thresh);
        int aq = (abs(q2 - q0) < beta) && (ap0 < thresh);

        int m3 = p0 + q0 + 2;
        int new_p0 = ap ? ((p1 + p0 + m3) >> 2) : ((2 * p1 + m3) >> 2);
        int new_q0 = aq ? ((q1 + q0 + m3) >> 2) : ((2 * q1 + m3) >> 2);

        col[-pitch] = (uint8_t)new_p0;
        col[0]      = (uint8_t)new_q0;
    }
}

// BS=1 亮度垂直边界 (8 行, 修改 p0,q0 + 条件 p1/q1)
void lf_luma_ver_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc)
{
    for (int row = 0; row < 8; row++)
    {
        uint8_t* r = data + row * pitch;
        int p2 = r[-3], p1 = r[-2], p0 = r[-1], q0 = r[0], q1 = r[1], q2 = r[2];

        if (abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int d0 = ((q0 - p0) * 3 + (p1 - q1) + 4) >> 3;
        d0 = lf_clip_c(d0, tc);
        int new_p0 = s_clip_u8_c(p0 + d0);
        int new_q0 = s_clip_u8_c(q0 - d0);

        if (abs(p2 - p0) < beta)
        {
            int d1 = ((new_p0 - p1) * 3 + (p2 - new_q0) + 4) >> 3;
            d1 = lf_clip_c(d1, tc);
            p1 = s_clip_u8_c(p1 + d1);
        }
        if (abs(q2 - q0) < beta)
        {
            int d2 = ((q1 - new_q0) * 3 + (new_p0 - q2) + 4) >> 3;
            d2 = lf_clip_c(d2, tc);
            q1 = s_clip_u8_c(q1 - d2);
        }
        r[-2] = (uint8_t)p1;
        r[-1] = (uint8_t)new_p0;
        r[0]  = (uint8_t)new_q0;
        r[1]  = (uint8_t)q1;
    }
}

// BS=1 色度垂直边界 (8 行, tc[0] 用于 0-3 行, tc[1] 用于 4-7 行)
void lf_chroma_ver_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2])
{
    for (int row = 0; row < 8; row++)
    {
        uint8_t* r = data + row * pitch;
        int p1 = r[-2], p0 = r[-1], q0 = r[0], q1 = r[1];

        if (abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int t = tc[row < 4 ? 0 : 1];
        int d = ((q0 - p0) * 3 + (p1 - q1) + 4) >> 3;
        d = lf_clip_c(d, t);
        r[-1] = s_clip_u8_c(p0 + d);
        r[0]  = s_clip_u8_c(q0 - d);
    }
}

// BS=1 亮度水平边界 (8 列, 修改 p0,q0 + 条件 p1/q1)
void lf_luma_hor_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc)
{
    for (int c = 0; c < 8; c++)
    {
        uint8_t* col = data + c;
        int p2 = col[-pitch * 3], p1 = col[-pitch * 2], p0 = col[-pitch];
        int q0 = col[0], q1 = col[pitch], q2 = col[pitch * 2];

        if (abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int d0 = ((q0 - p0) * 3 + (p1 - q1) + 4) >> 3;
        d0 = lf_clip_c(d0, tc);
        int new_p0 = s_clip_u8_c(p0 + d0);
        int new_q0 = s_clip_u8_c(q0 - d0);

        if (abs(p2 - p0) < beta)
        {
            int d1 = ((new_p0 - p1) * 3 + (p2 - new_q0) + 4) >> 3;
            d1 = lf_clip_c(d1, tc);
            p1 = s_clip_u8_c(p1 + d1);
        }
        if (abs(q2 - q0) < beta)
        {
            int d2 = ((q1 - new_q0) * 3 + (new_p0 - q2) + 4) >> 3;
            d2 = lf_clip_c(d2, tc);
            q1 = s_clip_u8_c(q1 - d2);
        }
        col[-pitch * 2] = (uint8_t)p1;
        col[-pitch]     = (uint8_t)new_p0;
        col[0]          = (uint8_t)new_q0;
        col[pitch]      = (uint8_t)q1;
    }
}

// BS=1 色度水平边界 (8 列, tc[0] 用于 0-3 列, tc[1] 用于 4-7 列)
void lf_chroma_hor_bs1_c(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2])
{
    for (int c = 0; c < 8; c++)
    {
        uint8_t* col = data + c;
        int p1 = col[-pitch * 2], p0 = col[-pitch], q0 = col[0], q1 = col[pitch];

        if (abs(p0 - q0) >= alpha || abs(p1 - p0) >= beta || abs(q1 - q0) >= beta)
            continue;

        int t = tc[c < 4 ? 0 : 1];
        int d = ((q0 - p0) * 3 + (p1 - q1) + 4) >> 3;
        d = lf_clip_c(d, t);
        col[-pitch] = s_clip_u8_c(p0 + d);
        col[0]      = s_clip_u8_c(q0 - d);
    }
}

//======================================================================================================================
// BS 计算: 将 mb_info 展开为 4 个 8x8 块信息
//======================================================================
static void expand_mb_to_blocks(const mb_info* mb, lf_block_info blocks[4], int back_idx_xor)
{
    // 判断帧内: I 帧, P 帧中的 I_8x8 宏块, 或 B 帧中的 I_8x8 宏块
    int is_intra = (mb->pic_type == AVS_PIC_TYPE_I) ||
                   (mb->pic_type == AVS_PIC_TYPE_P && mb->mb_type >= 5) ||
                   (mb->pic_type == AVS_PIC_TYPE_B &&
                    mb->b_mb_type == B_MB_I_8x8);

    if (is_intra)
    {
        for (int i = 0; i < 4; i++)
        {
            blocks[i].is_intra = 1;
            blocks[i].ref_idx[0] = -1;
            blocks[i].ref_idx[1] = -1;
            blocks[i].mv[0].x = 0; blocks[i].mv[0].y = 0;
            blocks[i].mv[1].x = 0; blocks[i].mv[1].y = 0;
        }
        return;
    }

    for (int i = 0; i < 4; i++)
        blocks[i].is_intra = 0;

    if (mb->pic_type == AVS_PIC_TYPE_P)
    {
        // P 帧分区到块的映射
        // P_Skip(0)/P_16x16(1): 全部使用 partition 0
        // P_16x8(2): block 0,1 -> part 0; block 2,3 -> part 1
        // P_8x16(3): block 0,2 -> part 0; block 1,3 -> part 1
        // P_8x8(4):  block i -> part i
        static const int part_map[5][4] = {
            {0, 0, 0, 0},  // Skip/16x16
            {0, 0, 0, 0},  // 16x16
            {0, 0, 1, 1},  // 16x8
            {0, 1, 0, 1},  // 8x16
            {0, 1, 2, 3},  // 8x8
        };
        int mb_type = mb->mb_type;
        if (mb_type < 0 || mb_type > 4) mb_type = 0;
        for (int i = 0; i < 4; i++)
        {
            int p = part_map[mb_type][i];
            blocks[i].ref_idx[0] = (int8_t)mb->ref_idx[0][p];
            blocks[i].ref_idx[1] = -1;  // P 帧无后向参考
            blocks[i].mv[0] = mb->mvs[0][p];
            blocks[i].mv[1].x = 0; blocks[i].mv[1].y = 0;  // P 帧无后向 MV
        }
    }
    else  // B 帧
    {
        int b_type = mb->b_mb_type;

        if (b_type == B_MB_SKIP || b_type == B_MB_DIRECT)
        {
            // B_Skip/B_Direct: 每块使用各自的 B_Direct MV
            for (int i = 0; i < 4; i++)
            {
                blocks[i].ref_idx[0] = (int8_t)mb->ref_idx[0][i];
                blocks[i].ref_idx[1] = (int8_t)mb->ref_idx[1][i];
                blocks[i].mv[0] = mb->mvs[0][i];
                blocks[i].mv[1] = mb->mvs[1][i];
            }
        }
        else if (b_type >= B_MB_16x8_BASE && b_type <= 22)
        {
            // B_16x8 / B_8x16: 两个分区各自的 ref_idx/MV
            // B_16x8 (奇数): block 0,1 = 分区0 (上), block 2,3 = 分区1 (下)
            // B_8x16 (偶数): block 0,2 = 分区0 (左), block 1,3 = 分区1 (右)
            int is_16x8 = (b_type & 1);
            static const int part_of_block16x8[4] = { 0, 0, 1, 1 };
            static const int part_of_block8x16[4] = { 0, 1, 0, 1 };
            for (int i = 0; i < 4; i++)
            {
                int p = is_16x8 ? part_of_block16x8[i] : part_of_block8x16[i];
                blocks[i].ref_idx[0] = (int8_t)mb->ref_idx[0][p];
                blocks[i].ref_idx[1] = (int8_t)mb->ref_idx[1][p];
                blocks[i].mv[0] = mb->mvs[0][p];
                blocks[i].mv[1] = mb->mvs[1][p];
            }
        }
        else if (b_type == B_MB_8x8)
        {
            // B_8x8: block i = 子块 i
            for (int i = 0; i < 4; i++)
            {
                blocks[i].ref_idx[0] = (int8_t)mb->ref_idx[0][i];
                blocks[i].ref_idx[1] = (int8_t)mb->ref_idx[1][i];
                blocks[i].mv[0] = mb->mvs[0][i];
                blocks[i].mv[1] = mb->mvs[1][i];
            }
        }
        else  // B_16x16 (L0/L1/Sym)
        {
            // 与解码器 mc_macroblock_b16x16 一致:
            // dir = (pred_flag & 1) ^ 1 (FWD->0, BCK->1, SYM->0)
            // ref_idxs[dir] = (raw_idx << 1) | dir
            // 未使用方向: ref_idx = -1, mv = 0
            // B_Sym: 后向 ref_idx = 前向 ref_idx ^ back_idx_xor
            int pred_flag = mb->b_pred_flag;
            int dir = (pred_flag & 1) ^ 1;
            int raw_idx = mb->ref_idx[dir][0];

            int8_t enc_ref[2];
            enc_ref[dir] = (int8_t)((raw_idx << 1) | dir);
            enc_ref[dir ^ 1] = -1;

            mv_t enc_mv[2];
            enc_mv[dir] = mb->mvs[dir][0];
            enc_mv[dir ^ 1].x = 0;
            enc_mv[dir ^ 1].y = 0;

            if (pred_flag == B_PRED_SYM)
            {
                enc_ref[dir ^ 1] = (int8_t)(enc_ref[dir] ^ back_idx_xor);
                // mb->mvs[dir^1][0] 已在 macroblock_encode_b 中更新为 sym 缩放后的后向 MV
                enc_mv[dir ^ 1] = mb->mvs[dir ^ 1][0];
            }

            for (int i = 0; i < 4; i++)
            {
                blocks[i].ref_idx[0] = enc_ref[0];
                blocks[i].ref_idx[1] = enc_ref[1];
                blocks[i].mv[0] = enc_mv[0];
                blocks[i].mv[1] = enc_mv[1];
            }
        }
    }
}

//======================================================================================================================
// BS 计算: 两个相邻块之间的 BS 值 (0/1/2)
//======================================================================
static int calc_bs_for_pair(const lf_block_info* a, const lf_block_info* b)
{
    // 任一块为帧内 -> BS=2
    if (a->is_intra || b->is_intra)
        return 2;

    // 参考帧不同 -> BS=1
    int ref_diff = (a->ref_idx[0] ^ b->ref_idx[0]) | (a->ref_idx[1] ^ b->ref_idx[1]);
    if (ref_diff != 0)
        return 1;

    // MV 差 >= 4 像素 -> BS=1
    if (bs_b_mv_diff_c(&a->mv[0], &b->mv[0]) ||
        bs_b_mv_diff_c(&a->mv[1], &b->mv[1]))
        return 1;

    return 0;
}

//======================================================================================================================
// B 帧 BS 计算: 与解码器 dsp_c.c calc_bs_b16x16/b16x8/b8x16/b8x8 及
// mb_b_decoding.c 中邻居 mb_context 的存储规则完全一致
//   lf_bs 位布局 (与解码器相同):
//     VB1(左边界): 位0/1 = 上半 (bs=1/2), 位2/3 = 下半
//     VB2(内部垂直): 位4/5 = 上半, 位6/7 = 下半
//     HB1(顶边界): 位8/9 = 左半, 位10/11 = 右半
//     HB2(内部水平): 位12/13 = 左半, 位14/15 = 右半
//======================================================================
typedef struct {
    int8_t ref_idxs[2][2];   // [slot][dir]
    mv_t   mvs[2][2];        // [slot][dir]
    int    is_intra;         // 对应解码器 ip_mode[0] >= 0
} lf_b_neighbor;

typedef struct {
    int8_t ref_idxs[4][2];   // [part/blk][dir]
    mv_t   mvs[4][2];        // [part/blk][dir]
} lf_b_body;

// 解码器 REFIDX_DIFF_C: 参考帧索引不同
static inline int lf_b_ref_diff(const int8_t a[2], const int8_t b[2])
{
    return ((a[0] ^ b[0]) | (a[1] ^ b[1])) != 0;
}

// 解码器 (SSE4 活动版本) 语义: 单对 MV 的任一分量差 > 3 (即 >= 4)
static inline int lf_b_mv_far1(int16_t ax, int16_t ay, int16_t bx, int16_t by)
{
    return (abs(ax - bx) > 3) | (abs(ay - by) > 3);
}

// 与解码器 calc_bs_b16x16_sse4 一致 (cur 仅使用分区0 的两个方向)
static uint32_t calc_bs_b16x16_lf(const lf_b_body* cur, const lf_b_neighbor* left, const lf_b_neighbor* top)
{
    const int8_t* refs = cur->ref_idxs[0];
    const mv_t* mvs = cur->mvs[0];
    uint32_t lf_bs = 0;

    if (left->is_intra)
        lf_bs |= 0xA;
    else
    {
        if (lf_b_ref_diff(refs, left->ref_idxs[0]) ||
            lf_b_mv_far1(mvs[0].x, mvs[0].y, left->mvs[0][0].x, left->mvs[0][0].y) ||
            lf_b_mv_far1(mvs[1].x, mvs[1].y, left->mvs[0][1].x, left->mvs[0][1].y))
            lf_bs |= 0x1;
        if (lf_b_ref_diff(refs, left->ref_idxs[1]) ||
            lf_b_mv_far1(mvs[0].x, mvs[0].y, left->mvs[1][0].x, left->mvs[1][0].y) ||
            lf_b_mv_far1(mvs[1].x, mvs[1].y, left->mvs[1][1].x, left->mvs[1][1].y))
            lf_bs |= 0x4;
    }
    if (top->is_intra)
        lf_bs |= 0xA00;
    else
    {
        if (lf_b_ref_diff(refs, top->ref_idxs[0]) ||
            lf_b_mv_far1(mvs[0].x, mvs[0].y, top->mvs[0][0].x, top->mvs[0][0].y) ||
            lf_b_mv_far1(mvs[1].x, mvs[1].y, top->mvs[0][1].x, top->mvs[0][1].y))
            lf_bs |= 0x100;
        if (lf_b_ref_diff(refs, top->ref_idxs[1]) ||
            lf_b_mv_far1(mvs[0].x, mvs[0].y, top->mvs[1][0].x, top->mvs[1][0].y) ||
            lf_b_mv_far1(mvs[1].x, mvs[1].y, top->mvs[1][1].x, top->mvs[1][1].y))
            lf_bs |= 0x400;
    }
    return lf_bs;
}

// 与解码器 calc_bs_b16x8_sse4 一致
static uint32_t calc_bs_b16x8_lf(const lf_b_body* cur, const lf_b_neighbor* left, const lf_b_neighbor* top)
{
    uint32_t lf_bs = 0;

    if (left->is_intra)
        lf_bs |= 0xA;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], left->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, left->mvs[0][0].x, left->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, left->mvs[0][1].x, left->mvs[0][1].y))
            lf_bs |= 0x1;
        if (lf_b_ref_diff(cur->ref_idxs[1], left->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[1][0].x, cur->mvs[1][0].y, left->mvs[1][0].x, left->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[1][1].x, cur->mvs[1][1].y, left->mvs[1][1].x, left->mvs[1][1].y))
            lf_bs |= 0x4;
    }
    if (top->is_intra)
        lf_bs |= 0xA00;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], top->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, top->mvs[0][0].x, top->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, top->mvs[0][1].x, top->mvs[0][1].y))
            lf_bs |= 0x100;
        // 注意: 解码器 SSE4 使用 cur 分区0 的 refs 与 top 槽1 比较, MV 为分区0 的两个方向
        if (lf_b_ref_diff(cur->ref_idxs[0], top->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, top->mvs[1][0].x, top->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, top->mvs[1][1].x, top->mvs[1][1].y))
            lf_bs |= 0x400;
    }
    // HB2 (分区0/1 之间的内部水平边界)
    if (lf_b_ref_diff(cur->ref_idxs[0], cur->ref_idxs[1]) ||
        lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, cur->mvs[1][0].x, cur->mvs[1][0].y) ||
        lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, cur->mvs[1][1].x, cur->mvs[1][1].y))
        lf_bs |= 0x5000;
    return lf_bs;
}

// 与解码器 calc_bs_b8x16_sse4 一致
static uint32_t calc_bs_b8x16_lf(const lf_b_body* cur, const lf_b_neighbor* left, const lf_b_neighbor* top)
{
    uint32_t lf_bs = 0;

    if (left->is_intra)
        lf_bs |= 0xA;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], left->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, left->mvs[0][0].x, left->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, left->mvs[0][1].x, left->mvs[0][1].y))
            lf_bs |= 0x1;
        // 注意: 解码器 SSE4 使用 cur 分区0 的 refs 与 left 槽1 比较, MV 为分区0 的两个方向
        if (lf_b_ref_diff(cur->ref_idxs[0], left->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, left->mvs[1][0].x, left->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, left->mvs[1][1].x, left->mvs[1][1].y))
            lf_bs |= 0x4;
    }
    // VB2 (分区0/1 之间的内部垂直边界)
    if (lf_b_ref_diff(cur->ref_idxs[0], cur->ref_idxs[1]) ||
        lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, cur->mvs[1][0].x, cur->mvs[1][0].y) ||
        lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, cur->mvs[1][1].x, cur->mvs[1][1].y))
        lf_bs |= 0x50;
    if (top->is_intra)
        lf_bs |= 0xA00;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], top->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, top->mvs[0][0].x, top->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, top->mvs[0][1].x, top->mvs[0][1].y))
            lf_bs |= 0x100;
        if (lf_b_ref_diff(cur->ref_idxs[1], top->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[1][0].x, cur->mvs[1][0].y, top->mvs[1][0].x, top->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[1][1].x, cur->mvs[1][1].y, top->mvs[1][1].x, top->mvs[1][1].y))
            lf_bs |= 0x400;
    }
    return lf_bs;
}

// 与解码器 calc_bs_b8x8_sse4 一致 (B_8x8 / B_Direct / B_Skip)
static uint32_t calc_bs_b8x8_lf(const lf_b_body* cur, const lf_b_neighbor* left, const lf_b_neighbor* top)
{
    uint32_t lf_bs = 0;

    if (left->is_intra)
        lf_bs |= 0xA;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], left->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, left->mvs[0][0].x, left->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, left->mvs[0][1].x, left->mvs[0][1].y))
            lf_bs |= 0x1;
        if (lf_b_ref_diff(cur->ref_idxs[2], left->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[2][0].x, cur->mvs[2][0].y, left->mvs[1][0].x, left->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[2][1].x, cur->mvs[2][1].y, left->mvs[1][1].x, left->mvs[1][1].y))
            lf_bs |= 0x4;
    }
    // VB2 (块0/1 与 块2/3 之间)
    if (lf_b_ref_diff(cur->ref_idxs[0], cur->ref_idxs[1]) ||
        lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, cur->mvs[1][0].x, cur->mvs[1][0].y) ||
        lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, cur->mvs[1][1].x, cur->mvs[1][1].y))
        lf_bs |= 0x10;
    if (lf_b_ref_diff(cur->ref_idxs[2], cur->ref_idxs[3]) ||
        lf_b_mv_far1(cur->mvs[2][0].x, cur->mvs[2][0].y, cur->mvs[3][0].x, cur->mvs[3][0].y) ||
        lf_b_mv_far1(cur->mvs[2][1].x, cur->mvs[2][1].y, cur->mvs[3][1].x, cur->mvs[3][1].y))
        lf_bs |= 0x40;
    if (top->is_intra)
        lf_bs |= 0xA00;
    else
    {
        if (lf_b_ref_diff(cur->ref_idxs[0], top->ref_idxs[0]) ||
            lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, top->mvs[0][0].x, top->mvs[0][0].y) ||
            lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, top->mvs[0][1].x, top->mvs[0][1].y))
            lf_bs |= 0x100;
        if (lf_b_ref_diff(cur->ref_idxs[1], top->ref_idxs[1]) ||
            lf_b_mv_far1(cur->mvs[1][0].x, cur->mvs[1][0].y, top->mvs[1][0].x, top->mvs[1][0].y) ||
            lf_b_mv_far1(cur->mvs[1][1].x, cur->mvs[1][1].y, top->mvs[1][1].x, top->mvs[1][1].y))
            lf_bs |= 0x400;
    }
    // HB2 (块0/2 与 块1/3 之间)
    if (lf_b_ref_diff(cur->ref_idxs[0], cur->ref_idxs[2]) ||
        lf_b_mv_far1(cur->mvs[0][0].x, cur->mvs[0][0].y, cur->mvs[2][0].x, cur->mvs[2][0].y) ||
        lf_b_mv_far1(cur->mvs[0][1].x, cur->mvs[0][1].y, cur->mvs[2][1].x, cur->mvs[2][1].y))
        lf_bs |= 0x1000;
    if (lf_b_ref_diff(cur->ref_idxs[1], cur->ref_idxs[3]) ||
        lf_b_mv_far1(cur->mvs[1][0].x, cur->mvs[1][0].y, cur->mvs[3][0].x, cur->mvs[3][0].y) ||
        lf_b_mv_far1(cur->mvs[1][1].x, cur->mvs[1][1].y, cur->mvs[3][1].x, cur->mvs[3][1].y))
        lf_bs |= 0x4000;
    return lf_bs;
}

// 构建 B 帧邻居上下文 (与解码器 mb_b_decoding.c 的存储规则一致)
//   left_ctx: 该 MB 作为"左邻居"时的槽位 (解码器 left_mb)
//   top_ctx : 该 MB 作为"上邻居"时的槽位 (解码器 cur_mb, 供下一行使用)
static void build_lf_b_neighbor(const mb_info* mb, lf_b_neighbor* left_ctx, lf_b_neighbor* top_ctx)
{
    memset(left_ctx, 0, sizeof(*left_ctx));
    memset(top_ctx, 0, sizeof(*top_ctx));
    for (int s = 0; s < 2; s++)
    {
        left_ctx->ref_idxs[s][0] = -1;
        left_ctx->ref_idxs[s][1] = -1;
        top_ctx->ref_idxs[s][0] = -1;
        top_ctx->ref_idxs[s][1] = -1;
    }

    int b_type = mb->b_mb_type;
    if (b_type == B_MB_I_8x8)
    {
        left_ctx->is_intra = 1;
        top_ctx->is_intra = 1;
        return;
    }

    if (b_type >= B_MB_16x16_L0 && b_type <= B_MB_16x16_SYM)
    {
        // B_16x16: 左右槽位均为分区0 的 refs/MVs
        for (int s = 0; s < 2; s++)
        {
            left_ctx->ref_idxs[s][0] = (int8_t)mb->ref_idx[0][0];
            left_ctx->ref_idxs[s][1] = (int8_t)mb->ref_idx[1][0];
            left_ctx->mvs[s][0] = mb->mvs[0][0];
            left_ctx->mvs[s][1] = mb->mvs[1][0];
            top_ctx->ref_idxs[s][0] = (int8_t)mb->ref_idx[0][0];
            top_ctx->ref_idxs[s][1] = (int8_t)mb->ref_idx[1][0];
            top_ctx->mvs[s][0] = mb->mvs[0][0];
            top_ctx->mvs[s][1] = mb->mvs[1][0];
        }
    }
    else if (b_type >= B_MB_16x8_BASE && b_type <= 22)
    {
        int is_16x8 = (b_type & 1);   // 奇数=16x8, 偶数=8x16
        if (is_16x8)
        {
            // B_16x8: left 槽0=分区0, 槽1=分区1; top 两槽均=分区1
            left_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][0];
            left_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][0];
            left_ctx->mvs[0][0] = mb->mvs[0][0];
            left_ctx->mvs[0][1] = mb->mvs[1][0];
            left_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][1];
            left_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][1];
            left_ctx->mvs[1][0] = mb->mvs[0][1];
            left_ctx->mvs[1][1] = mb->mvs[1][1];
            top_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][1];
            top_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][1];
            top_ctx->mvs[0][0] = mb->mvs[0][1];
            top_ctx->mvs[0][1] = mb->mvs[1][1];
            top_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][1];
            top_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][1];
            top_ctx->mvs[1][0] = mb->mvs[0][1];
            top_ctx->mvs[1][1] = mb->mvs[1][1];
        }
        else
        {
            // B_8x16: left 两槽均=分区1; top 槽0=分区0, 槽1=分区1
            left_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][1];
            left_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][1];
            left_ctx->mvs[0][0] = mb->mvs[0][1];
            left_ctx->mvs[0][1] = mb->mvs[1][1];
            left_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][1];
            left_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][1];
            left_ctx->mvs[1][0] = mb->mvs[0][1];
            left_ctx->mvs[1][1] = mb->mvs[1][1];
            top_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][0];
            top_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][0];
            top_ctx->mvs[0][0] = mb->mvs[0][0];
            top_ctx->mvs[0][1] = mb->mvs[1][0];
            top_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][1];
            top_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][1];
            top_ctx->mvs[1][0] = mb->mvs[0][1];
            top_ctx->mvs[1][1] = mb->mvs[1][1];
        }
    }
    else
    {
        // B_8x8 / B_Direct / B_Skip: left 槽0=块1, 槽1=块3; top 槽0=块2, 槽1=块3
        left_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][1];
        left_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][1];
        left_ctx->mvs[0][0] = mb->mvs[0][1];
        left_ctx->mvs[0][1] = mb->mvs[1][1];
        left_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][3];
        left_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][3];
        left_ctx->mvs[1][0] = mb->mvs[0][3];
        left_ctx->mvs[1][1] = mb->mvs[1][3];
        top_ctx->ref_idxs[0][0] = (int8_t)mb->ref_idx[0][2];
        top_ctx->ref_idxs[0][1] = (int8_t)mb->ref_idx[1][2];
        top_ctx->mvs[0][0] = mb->mvs[0][2];
        top_ctx->mvs[0][1] = mb->mvs[1][2];
        top_ctx->ref_idxs[1][0] = (int8_t)mb->ref_idx[0][3];
        top_ctx->ref_idxs[1][1] = (int8_t)mb->ref_idx[1][3];
        top_ctx->mvs[1][0] = mb->mvs[0][3];
        top_ctx->mvs[1][1] = mb->mvs[1][3];
    }
}

// B 帧宏块的 16 位 BS 位掩码 (与解码器 calc_bs_b* + 邻居存储规则一致)
static uint32_t calc_bs_b_frame(const mb_info* cur_mb, const mb_info* left_mb_info, const mb_info* top_mb_info, int poc)
{
    (void)poc;   // 预留: 与解码器 calc_bs_b* 同签名时一致 (B 帧 bs 按 POC 无关)
    if (cur_mb->b_mb_type == B_MB_I_8x8)
        return 0xAAAA;   // I_8x8: 全部 8 条边界 bs=2

    lf_b_body cur;
    memset(&cur, 0, sizeof(cur));
    for (int i = 0; i < 4; i++)
    {
        cur.ref_idxs[i][0] = -1;
        cur.ref_idxs[i][1] = -1;
    }

    int b_type = cur_mb->b_mb_type;
    if (b_type >= B_MB_16x16_L0 && b_type <= B_MB_16x16_SYM)
    {
        cur.ref_idxs[0][0] = (int8_t)cur_mb->ref_idx[0][0];
        cur.ref_idxs[0][1] = (int8_t)cur_mb->ref_idx[1][0];
        cur.mvs[0][0] = cur_mb->mvs[0][0];
        cur.mvs[0][1] = cur_mb->mvs[1][0];
    }
    else if (b_type >= B_MB_16x8_BASE && b_type <= 22)
    {
        for (int p = 0; p < 2; p++)
        {
            cur.ref_idxs[p][0] = (int8_t)cur_mb->ref_idx[0][p];
            cur.ref_idxs[p][1] = (int8_t)cur_mb->ref_idx[1][p];
            cur.mvs[p][0] = cur_mb->mvs[0][p];
            cur.mvs[p][1] = cur_mb->mvs[1][p];
        }
    }
    else
    {
        // B_8x8 / B_Direct / B_Skip
        for (int i = 0; i < 4; i++)
        {
            cur.ref_idxs[i][0] = (int8_t)cur_mb->ref_idx[0][i];
            cur.ref_idxs[i][1] = (int8_t)cur_mb->ref_idx[1][i];
            cur.mvs[i][0] = cur_mb->mvs[0][i];
            cur.mvs[i][1] = cur_mb->mvs[1][i];
        }
    }

    lf_b_neighbor left, top, dummy;
    memset(&left, 0, sizeof(left));
    memset(&top, 0, sizeof(top));
    memset(&dummy, 0, sizeof(dummy));
    // left_mb_info 的 "左邻居" 槽位 (解码器 left_mb 存储规则)
    if (left_mb_info)
        build_lf_b_neighbor(left_mb_info, &left, &dummy);
    // top_mb_info 的 "上邻居" 槽位 (解码器 cur_mb 存储规则, 供下一行使用)
    if (top_mb_info)
        build_lf_b_neighbor(top_mb_info, &dummy, &top);

    if (b_type >= B_MB_16x16_L0 && b_type <= B_MB_16x16_SYM)
        return calc_bs_b16x16_lf(&cur, &left, &top);
    if (b_type >= B_MB_16x8_BASE && b_type <= 22)
    {
        if (b_type & 1)    // B_16x8 (奇数 5-21)
            return calc_bs_b16x8_lf(&cur, &left, &top);
        return calc_bs_b8x16_lf(&cur, &left, &top);   // B_8x16 (偶数 6-22)
    }
    // B_Skip(0) / B_Direct(1) / B_8x8(23)
    return calc_bs_b8x8_lf(&cur, &left, &top);
}

//======================================================================================================================
// BS 计算: 计算一个宏块的 16 位 BS 位掩码
//   block 布局: 0=左上, 1=右上, 2=左下, 3=右下
//======================================================================
static uint32_t calc_bs_for_mb(const lf_block_info cur[4],
                                const lf_block_info left_mb[4],
                                const lf_block_info top_mb[4],
                                int has_left, int has_top)
{
    uint32_t bs = 0;

    // VB1 (左边界): cur[0] vs left[1] (上), cur[2] vs left[3] (下)
    if (has_left)
    {
        int bs_v1_top = calc_bs_for_pair(&cur[0], &left_mb[1]);
        int bs_v1_bot = calc_bs_for_pair(&cur[2], &left_mb[3]);
        bs |= (uint32_t)(bs_v1_top & 3);
        bs |= (uint32_t)(bs_v1_bot & 3) << 2;
    }

    // VB2 (宏块内中间垂直): cur[0] vs cur[1] (上), cur[2] vs cur[3] (下)
    {
        int bs_v2_top = calc_bs_for_pair(&cur[0], &cur[1]);
        int bs_v2_bot = calc_bs_for_pair(&cur[2], &cur[3]);
        bs |= (uint32_t)(bs_v2_top & 3) << 4;
        bs |= (uint32_t)(bs_v2_bot & 3) << 6;
    }

    // HB1 (顶边界): cur[0] vs top[2] (左), cur[1] vs top[3] (右)
    if (has_top)
    {
        int bs_h1_left = calc_bs_for_pair(&cur[0], &top_mb[2]);
        int bs_h1_right = calc_bs_for_pair(&cur[1], &top_mb[3]);
        bs |= (uint32_t)(bs_h1_left & 3) << 8;
        bs |= (uint32_t)(bs_h1_right & 3) << 10;
    }

    // HB2 (宏块内中间水平): cur[0] vs cur[2] (左), cur[1] vs cur[3] (右)
    {
        int bs_h2_left = calc_bs_for_pair(&cur[0], &cur[2]);
        int bs_h2_right = calc_bs_for_pair(&cur[1], &cur[3]);
        bs |= (uint32_t)(bs_h2_left & 3) << 12;
        bs |= (uint32_t)(bs_h2_right & 3) << 14;
    }

    return bs;
}

//======================================================================================================================
// 亮度滤波: 滤波一行宏块
//======================================================================
static void filter_luma_row(encoder_ctx* ctx, enc_frame* frame,
                            int mb_y, int alpha_offset, int beta_offset,
                            int plane_offset, int stride_mult, int back_idx_xor,
                            int slice_rows)
{
    int pitch = frame->strides[0] * stride_mult;
    uint8_t* plane = frame->planes[0] + plane_offset;
    int mb_width = ctx->mb_width;
    dsp_funcs_t* dsp = &ctx->dsp;  // 函数指针分发入口

    // 条带边界: 本条带首行的上邻属于上一条带, 解码器在该处 top_qp = -127 从而
    // 跳过 HB1 (顶部水平边界); slice_rows<=0 表示无条带边界 (整帧/整场单条带)
    int top_ok = (mb_y > 0) && (slice_rows <= 0 || (mb_y % slice_rows) != 0);

    for (int mb_x = 0; mb_x < mb_width; mb_x++)
    {
        mb_info* cur_mb = &ctx->mb_array[mb_y * mb_width + mb_x];
        mb_info* left_mb_info = (mb_x > 0) ? &ctx->mb_array[mb_y * mb_width + mb_x - 1] : NULL;
        mb_info* top_mb_info = (mb_y > 0) ? &ctx->mb_array[(mb_y - 1) * mb_width + mb_x] : NULL;

        lf_block_info cur_blocks[4], left_blocks[4], top_blocks[4];
        uint32_t bs;
        if (cur_mb->pic_type == AVS_PIC_TYPE_B)
        {
            bs = calc_bs_b_frame(cur_mb, left_mb_info, top_mb_info, frame->poc);
        }
        else
        {
            expand_mb_to_blocks(cur_mb, cur_blocks, back_idx_xor);
            if (left_mb_info) expand_mb_to_blocks(left_mb_info, left_blocks, back_idx_xor);
            if (top_mb_info)  expand_mb_to_blocks(top_mb_info, top_blocks, back_idx_xor);

            bs = calc_bs_for_mb(cur_blocks,
                                left_blocks, top_blocks,
                                mb_x > 0, mb_y > 0);
        }

        uint8_t* dst = plane + (mb_y * 16) * pitch + mb_x * 16;
        int cur_qp = cur_mb->qp;
        int left_qp = left_mb_info ? left_mb_info->qp : 0;
        int top_qp = top_mb_info ? top_mb_info->qp : 0;

        // === VB1 (左边界) ===
        if (mb_x > 0)
        {
            int av_qp = (left_qp + cur_qp + 1) >> 1;
            int idx_a = av_qp + alpha_offset;
            int idx_b = av_qp + beta_offset;
            if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
            if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

            if (idx_a >= 6 && idx_b >= 6)
            {
                int16_t alpha = s_alpha_tab[idx_a];
                int16_t beta = s_beta_tab[idx_b];
                if (bs & 0xA)
                {
                    dsp->lf_luma_ver_bs2(dst, pitch, alpha, beta);
                    dsp->lf_luma_ver_bs2(dst + 8 * pitch, pitch, alpha, beta);
                }
                else if (idx_a >= 16)
                {
                    if (bs & 0x1)
                        dsp->lf_luma_ver_bs1(dst, pitch, alpha, beta, s_tc_tab[idx_a]);
                    if (bs & 0x4)
                        dsp->lf_luma_ver_bs1(dst + 8 * pitch, pitch, alpha, beta, s_tc_tab[idx_a]);
                }
            }
        }

        // === VB2 (宏块内中间垂直) ===
        {
            int idx_a = cur_qp + alpha_offset;
            int idx_b = cur_qp + beta_offset;
            if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
            if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

            if (idx_a >= 6 && idx_b >= 6)
            {
                int16_t alpha = s_alpha_tab[idx_a];
                int16_t beta = s_beta_tab[idx_b];
                if (bs & 0xA0)
                {
                    dsp->lf_luma_ver_bs2(dst + 8, pitch, alpha, beta);
                    dsp->lf_luma_ver_bs2(dst + 8 + 8 * pitch, pitch, alpha, beta);
                }
                else if (idx_a >= 16)
                {
                    if (bs & 0x10)
                        dsp->lf_luma_ver_bs1(dst + 8, pitch, alpha, beta, s_tc_tab[idx_a]);
                    if (bs & 0x40)
                        dsp->lf_luma_ver_bs1(dst + 8 + 8 * pitch, pitch, alpha, beta, s_tc_tab[idx_a]);
                }
            }
        }

        // === HB1 (顶边界) ===
        if (top_ok)
        {
            int av_qp = (top_qp + cur_qp + 1) >> 1;
            int idx_a = av_qp + alpha_offset;
            int idx_b = av_qp + beta_offset;
            if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
            if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

            if (idx_a >= 6 && idx_b >= 6)
            {
                int16_t alpha = s_alpha_tab[idx_a];
                int16_t beta = s_beta_tab[idx_b];
                if (bs & 0xA00)
                {
                    dsp->lf_luma_hor_bs2(dst, pitch, alpha, beta);
                    dsp->lf_luma_hor_bs2(dst + 8, pitch, alpha, beta);
                }
                else if (idx_a >= 16)
                {
                    if (bs & 0x100)
                        dsp->lf_luma_hor_bs1(dst, pitch, alpha, beta, s_tc_tab[idx_a]);
                    if (bs & 0x400)
                        dsp->lf_luma_hor_bs1(dst + 8, pitch, alpha, beta, s_tc_tab[idx_a]);
                }
            }
        }

        // === HB2 (宏块内中间水平) ===
        {
            int idx_a = cur_qp + alpha_offset;
            int idx_b = cur_qp + beta_offset;
            if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
            if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

            if (idx_a >= 6 && idx_b >= 6)
            {
                int16_t alpha = s_alpha_tab[idx_a];
                int16_t beta = s_beta_tab[idx_b];
                if (bs & 0xA000)
                {
                    dsp->lf_luma_hor_bs2(dst + 8 * pitch, pitch, alpha, beta);
                    dsp->lf_luma_hor_bs2(dst + 8 + 8 * pitch, pitch, alpha, beta);
                }
                else if (idx_a >= 16)
                {
                    if (bs & 0x1000)
                        dsp->lf_luma_hor_bs1(dst + 8 * pitch, pitch, alpha, beta, s_tc_tab[idx_a]);
                    if (bs & 0x4000)
                        dsp->lf_luma_hor_bs1(dst + 8 + 8 * pitch, pitch, alpha, beta, s_tc_tab[idx_a]);
                }
            }
        }
    }
}

//======================================================================================================================
// 色度滤波: 滤波一行宏块的 Cb + Cr
//======================================================================
static void filter_chroma_row(encoder_ctx* ctx, enc_frame* frame,
                              int mb_y, int alpha_offset, int beta_offset,
                              int plane_offset, int stride_mult, int back_idx_xor,
                              int slice_rows)
{
    int pitch = frame->strides[1] * stride_mult;
    int mb_width = ctx->mb_width;
    // 色度 quant delta (当前编码器固定为 0)
    int qp_delta_cb = 1;  // 2 * 0 + 1
    int qp_delta_cr = 1;
    dsp_funcs_t* dsp = &ctx->dsp;  // 函数指针分发入口

    // 条带边界: 解码器在条带首行处 top_qp = -127 → btop_line=0, 跳过色度顶部边界
    int top_ok = (mb_y > 0) && (slice_rows <= 0 || (mb_y % slice_rows) != 0);

    for (int mb_x = 0; mb_x < mb_width; mb_x++)
    {
        mb_info* cur_mb = &ctx->mb_array[mb_y * mb_width + mb_x];
        mb_info* left_mb_info = (mb_x > 0) ? &ctx->mb_array[mb_y * mb_width + mb_x - 1] : NULL;
        mb_info* top_mb_info = (mb_y > 0) ? &ctx->mb_array[(mb_y - 1) * mb_width + mb_x] : NULL;

        lf_block_info cur_blocks[4], left_blocks[4], top_blocks[4];
        uint32_t bs;
        if (cur_mb->pic_type == AVS_PIC_TYPE_B)
        {
            bs = calc_bs_b_frame(cur_mb, left_mb_info, top_mb_info, frame->poc);
        }
        else
        {
            expand_mb_to_blocks(cur_mb, cur_blocks, back_idx_xor);
            if (left_mb_info) expand_mb_to_blocks(left_mb_info, left_blocks, back_idx_xor);
            if (top_mb_info)  expand_mb_to_blocks(top_mb_info, top_blocks, back_idx_xor);

            bs = calc_bs_for_mb(cur_blocks,
                                left_blocks, top_blocks,
                                mb_x > 0, mb_y > 0);
        }

        int cur_qp = cur_mb->qp;
        int left_qp = left_mb_info ? left_mb_info->qp : 0;
        int top_qp = top_mb_info ? top_mb_info->qp : 0;

        // Cb 和 Cr 两个平面
        for (int c_plane = 1; c_plane <= 2; c_plane++)
        {
            int qp_delta = (c_plane == 1) ? qp_delta_cb : qp_delta_cr;
            int cb_qp = cur_qp + qp_delta;
            uint8_t* plane = frame->planes[c_plane] + (plane_offset >> 1);
            uint8_t* dst = plane + (mb_y * 8) * pitch + mb_x * 8;

            // === VB1 (左边界) ===
            if (mb_x > 0)
            {
                // 与解码器一致: left_qp 是亮度 QP, cb_qp 是色度 QP
                int av_qp = (left_qp + cb_qp) >> 1;
                if (av_qp < 0) av_qp = 0;
                if (av_qp > 63) av_qp = 63;
                int idx_a = g_chroma_qp[av_qp] + alpha_offset;
                int idx_b = g_chroma_qp[av_qp] + beta_offset;
                if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
                if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

                if (idx_a >= 6 && idx_b >= 6)
                {
                    int16_t alpha = s_alpha_tab[idx_a];
                    int16_t beta = s_beta_tab[idx_b];
                    if (bs & 0xA)
                    {
                        dsp->lf_chroma_ver_bs2(dst, pitch, alpha, beta);
                    }
                    else if (idx_a >= 16)
                    {
                        int16_t tc[2];
                        tc[0] = s_tc_tab[idx_a] * (bs & 1);
                        tc[1] = s_tc_tab[idx_a] * ((bs >> 2) & 1);
                        if (tc[0] || tc[1])
                            dsp->lf_chroma_ver_bs1(dst, pitch, alpha, beta, tc);
                    }
                }
            }

            // === HB1 (顶边界) ===
            if (top_ok)
            {
                // 与解码器一致: top_qp 是亮度 QP, cb_qp 是色度 QP
                int av_qp = (top_qp + cb_qp) >> 1;
                if (av_qp < 0) av_qp = 0;
                if (av_qp > 63) av_qp = 63;
                int idx_a = g_chroma_qp[av_qp] + alpha_offset;
                int idx_b = g_chroma_qp[av_qp] + beta_offset;
                if (idx_a < 0) idx_a = 0;
            if (idx_a > 79) idx_a = 79;
                if (idx_b < 0) idx_b = 0;
            if (idx_b > 79) idx_b = 79;

                if (idx_a >= 6 && idx_b >= 6)
                {
                    int16_t alpha = s_alpha_tab[idx_a];
                    int16_t beta = s_beta_tab[idx_b];
                    if (bs & 0xA00)
                    {
                        dsp->lf_chroma_hor_bs2(dst, pitch, alpha, beta);
                    }
                    else if (idx_a >= 16)
                    {
                        int16_t tc[2];
                        tc[0] = s_tc_tab[idx_a] * ((bs >> 8) & 1);
                        tc[1] = s_tc_tab[idx_a] * ((bs >> 10) & 1);
                        if (tc[0] || tc[1])
                            dsp->lf_chroma_hor_bs1(dst, pitch, alpha, beta, tc);
                    }
                }
            }
        }
    }
}

//======================================================================================================================
// 整帧滤波 (帧编码模式)
//======================================================================
void loop_filter_frame(encoder_ctx* ctx, enc_frame* frame)
{
    loop_filter_frame_slice(ctx, frame, 0);
}

//======================================================================================================================
// 整帧滤波 (多条带): slice_rows>0 时条带首行跳过顶部水平滤波 (HB1)
//   与解码器条带入口 (lf_my = 条带起始行 + 1) 的行为一致, 边界不做跨条带水平滤波
//======================================================================
void loop_filter_frame_slice(encoder_ctx* ctx, enc_frame* frame, int slice_rows)
{
    int alpha_offset = ctx->param.alpha_c_offset;
    int beta_offset = ctx->param.beta_offset;
    // 帧编码: B 帧 back_idx_xor=1, I/P 帧 back_idx_xor=0 (不影响 BS 计算)
    int back_idx_xor = (ctx->pic_hdr.pic_type == AVS_PIC_TYPE_B) ? 1 : 0;

    for (int mb_y = 0; mb_y < ctx->mb_height; mb_y++)
    {
        filter_luma_row(ctx, frame, mb_y, alpha_offset, beta_offset, 0, 1, back_idx_xor, slice_rows);
        filter_chroma_row(ctx, frame, mb_y, alpha_offset, beta_offset, 0, 1, back_idx_xor, slice_rows);
    }
}

//======================================================================================================================
// 单场滤波 (场编码模式)
//======================================================================
void loop_filter_field(encoder_ctx* ctx, enc_frame* frame,
                       int field_parity, int mb_height_field, int slice_rows)
{
    int alpha_offset = ctx->param.alpha_c_offset;
    int beta_offset = ctx->param.beta_offset;
    // 场编码: B 帧 back_idx_xor=3, I/P 帧 back_idx_xor=0 (不影响 BS 计算)
    int back_idx_xor = (ctx->pic_hdr.pic_type == AVS_PIC_TYPE_B) ? 3 : 0;

    // 场编码: stride * 2, offset = field_parity * stride
    int luma_offset = field_parity * frame->strides[0];
    int stride_mult = 2;

    for (int mb_y = 0; mb_y < mb_height_field; mb_y++)
    {
        filter_luma_row(ctx, frame, mb_y, alpha_offset, beta_offset, luma_offset, stride_mult, back_idx_xor, slice_rows);
        filter_chroma_row(ctx, frame, mb_y, alpha_offset, beta_offset, luma_offset, stride_mult, back_idx_xor, slice_rows);
    }
}
