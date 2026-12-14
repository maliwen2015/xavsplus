//======================================================================================================================
// predict.c - AVS+ 帧内预测模块实现
// 基于 8x8 块, 包含 5 种亮度预测模式和 4 种色度预测模式
// 算法参照解码器 avsplus.c 中的 intra_pred_* 系列函数
//======================================================================================================================
#include "predict.h"
#include "tables.h"
#include "xavsplus_internal.h"

//======================================================================================================================
// 内部辅助函数
//======================================================================================================================

// 3 抽头滤波: (a + 2*b + c + 2) >> 2
static inline uint8_t filter_3tap(uint8_t a, uint8_t b, uint8_t c)
{
    return (uint8_t)(((unsigned)a + 2u * (unsigned)b + (unsigned)c + 2u) >> 2);
}

// 截断到 [0, 255]
static inline uint8_t clip_u8(int v)
{
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

//======================================================================================================================
// 亮度预测 - 垂直预测
// dst[i][j] = top[j]
//======================================================================================================================
static void intra_pred_luma_vert(uint8_t* dst, int dst_stride,
                                 const uint8_t* top)
{
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
            dst[j] = top[j];
        dst += dst_stride;
    }
}

//======================================================================================================================
// 亮度预测 - 水平预测
// dst[i][j] = left[i]
//======================================================================================================================
static void intra_pred_luma_hor(uint8_t* dst, int dst_stride,
                                const uint8_t* left)
{
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
            dst[j] = left[i];
        dst += dst_stride;
    }
}

//======================================================================================================================
// 亮度预测 - DC 预测 (与解码器 intra_pred_dc_c 一致)
// 算法: 对 top 和 left 参考样本分别做 3 抽头滤波, 然后逐像素取平均值
//   左/上都可用: top_pred[c] = filter(top[c-1], top[c], top[c+1])
//                left_pred[r] = filter(left[r-1], left[r], left[r+1])
//                dst[r][c] = (top_pred[c] + left_pred[r]) >> 1
//   仅上可用:   dst[r][c] = top_pred[c]  (top_pred[0] 用 top[0] 替代 top_left)
//   仅左可用:   dst[r][c] = left_pred[r] (left_pred[0] 用 left[0] 替代 top_left)
//   都不可用:   dst[r][c] = 128
//======================================================================================================================
static void intra_pred_luma_dc(uint8_t* dst, int dst_stride,
                               const uint8_t* left, const uint8_t* top,
                               uint8_t top_left, const uint8_t* top_right,
                               const uint8_t* left_down, int avail)
{
    int has_left      = (avail & AVAIL_LEFT) != 0;
    int has_top       = (avail & AVAIL_TOP) != 0;
    int has_top_right = (avail & AVAIL_TOP_RIGHT) != 0;
    int has_left_down = (avail & AVAIL_LEFT_DOWN) != 0;

    if (has_left && has_top)
    {
        uint8_t top_pred[8];
        top_pred[0] = filter_3tap(top_left, top[0], top[1]);
        for (int c = 1; c < 7; c++)
            top_pred[c] = filter_3tap(top[c - 1], top[c], top[c + 1]);
        top_pred[7] = has_top_right
            ? filter_3tap(top[6], top[7], top_right[0])
            : filter_3tap(top[6], top[7], top[7]);

        uint8_t left_pred[8];
        left_pred[0] = filter_3tap(top_left, left[0], left[1]);
        for (int r = 1; r < 7; r++)
            left_pred[r] = filter_3tap(left[r - 1], left[r], left[r + 1]);
        left_pred[7] = has_left_down
            ? filter_3tap(left[6], left[7], left_down[0])
            : filter_3tap(left[6], left[7], left[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            for (int c = 0; c < PRED_BLK_SIZE; c++)
                dst[c] = (uint8_t)(((unsigned)top_pred[c] + (unsigned)left_pred[r]) >> 1);
            dst += dst_stride;
        }
    }
    else if (has_top)
    {
        uint8_t top_pred[8];
        top_pred[0] = filter_3tap(top[0], top[0], top[1]);
        for (int c = 1; c < 7; c++)
            top_pred[c] = filter_3tap(top[c - 1], top[c], top[c + 1]);
        top_pred[7] = has_top_right
            ? filter_3tap(top[6], top[7], top_right[0])
            : filter_3tap(top[6], top[7], top[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            memcpy(dst, top_pred, PRED_BLK_SIZE);
            dst += dst_stride;
        }
    }
    else if (has_left)
    {
        uint8_t left_pred[8];
        left_pred[0] = filter_3tap(left[0], left[0], left[1]);
        for (int r = 1; r < 7; r++)
            left_pred[r] = filter_3tap(left[r - 1], left[r], left[r + 1]);
        left_pred[7] = has_left_down
            ? filter_3tap(left[6], left[7], left_down[0])
            : filter_3tap(left[6], left[7], left[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            for (int c = 0; c < PRED_BLK_SIZE; c++)
                dst[c] = left_pred[r];
            dst += dst_stride;
        }
    }
    else
    {
        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            memset(dst, 128, PRED_BLK_SIZE);
            dst += dst_stride;
        }
    }
}

//======================================================================================================================
// 亮度预测 - Down_Left (左下) 预测 (与解码器 intra_pred_downleft_c 一致)
// 算法: 对 top 参考和 left 参考分别做 3 抽头滤波, 然后逐像素取平均值
//   r[0..7]   = top[0..7]
//   r[8..15]  = top_right[0..7] (或 top[7] 填充)
//   r[16]     = top_right[7]    (或 top[7] 填充)
//   c[0..7]   = left[0..7]
//   c[8..15]  = left_down[0..7] (或 left[7] 填充)
//   c[16]     = left_down[7]    (或 left[7] 填充)
//   rp[i] = filter(r[i], r[i+1], r[i+2])  for i=0..14
//   cp[i] = filter(c[i], c[i+1], c[i+2])  for i=0..14
//   dst[row][col] = (rp[row+col] + cp[row+col]) >> 1
//======================================================================================================================
static void intra_pred_luma_down_left(uint8_t* dst, int dst_stride,
                                      const uint8_t* top, const uint8_t* top_right,
                                      const uint8_t* left, const uint8_t* left_down,
                                      int avail)
{
    int has_top_right = (avail & AVAIL_TOP_RIGHT) != 0;
    int has_left_down = (avail & AVAIL_LEFT_DOWN) != 0;

    // 构建 top 参考数组 r[0..16]
    uint8_t r[17];
    for (int i = 0; i < PRED_BLK_SIZE; i++)
        r[i] = top[i];
    if (has_top_right)
    {
        for (int i = 0; i < PRED_BLK_SIZE; i++)
            r[PRED_BLK_SIZE + i] = top_right[i];
        r[16] = top_right[7];
    }
    else
    {
        for (int i = PRED_BLK_SIZE; i < 17; i++)
            r[i] = top[7];
    }

    // 构建 left 参考数组 c[0..16]
    uint8_t c[17];
    for (int i = 0; i < PRED_BLK_SIZE; i++)
        c[i] = left[i];
    if (has_left_down)
    {
        for (int i = 0; i < PRED_BLK_SIZE; i++)
            c[PRED_BLK_SIZE + i] = left_down[i];
        c[16] = left_down[7];
    }
    else
    {
        for (int i = PRED_BLK_SIZE; i < 17; i++)
            c[i] = left[7];
    }

    // 3 抽头滤波
    uint8_t rp[15], cp[15];
    for (int i = 0; i < 15; i++)
    {
        rp[i] = filter_3tap(r[i], r[i + 1], r[i + 2]);
        cp[i] = filter_3tap(c[i], c[i + 1], c[i + 2]);
    }

    // 逐像素平均
    for (int row = 0; row < PRED_BLK_SIZE; row++)
    {
        for (int col = 0; col < PRED_BLK_SIZE; col++)
            dst[col] = (uint8_t)(((unsigned)rp[row + col] + (unsigned)cp[row + col]) >> 1);
        dst += dst_stride;
    }
}

//======================================================================================================================
// 亮度预测 - Down_Right (右下) 预测
// 使用 left_down[0..7], left[0..7], top_left, top[0..7]
// 参考数组从左下到右上排列: left_down -> left -> top_left -> top
// 预测: dst[i][j] = (ref[idx] + 2*ref[idx+1] + ref[idx+2] + 2) >> 2
//   其中 idx = 8 - i + j - 1 (对应任务公式的中心抽头位置)
//======================================================================================================================
static void intra_pred_luma_down_right(uint8_t* dst, int dst_stride,
                                       const uint8_t* left, const uint8_t* top,
                                       uint8_t top_left, const uint8_t* left_down,
                                       int avail)
{
    // left_down 在标准 8x8 Down_Right 中不使用 (解码器同理), 保留以匹配接口
    (void)left_down;
    (void)avail;

    // 构建参考数组 ref[0..16]
    // ref[0..7]   = left[7], left[6], ..., left[0]  (左侧列, 从下到上)
    // ref[8]      = top_left
    // ref[9..15]  = top[0], top[1], ..., top[6]
    // ref[16]     = top[7]
    uint8_t ref[17];
    for (int i = 0; i < PRED_BLK_SIZE; i++)
        ref[i] = left[PRED_BLK_SIZE - 1 - i];
    ref[PRED_BLK_SIZE] = top_left;
    for (int i = 0; i < PRED_BLK_SIZE - 1; i++)
        ref[PRED_BLK_SIZE + 1 + i] = top[i];
    ref[16] = top[PRED_BLK_SIZE - 1];

    // 预测公式: dst[i][j] = (ref[7-i+j] + 2*ref[8-i+j] + ref[9-i+j] + 2) >> 2
    // 这等价于任务描述的 (ref[8-i+j] + 2*ref[8-i+j-1] + ref[8-i+j-2] + 2) >> 2
    // 但修正了索引以避免负数越界 (任务公式在 i=7,j=0 时会访问 ref[-1])
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
        {
            int k = PRED_BLK_SIZE - 1 - i + j;  // 中心抽头位置
            dst[j] = filter_3tap(ref[k], ref[k + 1], ref[k + 2]);
        }
        dst += dst_stride;
    }
}

//======================================================================================================================
// 亮度帧内预测入口
//======================================================================================================================
void intra_pred_luma(uint8_t* dst, int dst_stride, int mode,
                     const uint8_t* left, const uint8_t* top,
                     uint8_t top_left, const uint8_t* top_right, const uint8_t* left_down,
                     int avail)
{
    switch (mode)
    {
    case INTRA_LUMA_VERT:
        intra_pred_luma_vert(dst, dst_stride, top);
        break;
    case INTRA_LUMA_HOR:
        intra_pred_luma_hor(dst, dst_stride, left);
        break;
    case INTRA_LUMA_DC:
        intra_pred_luma_dc(dst, dst_stride, left, top, top_left, top_right, left_down, avail);
        break;
    case INTRA_LUMA_DOWN_LEFT:
        intra_pred_luma_down_left(dst, dst_stride, top, top_right, left, left_down, avail);
        break;
    case INTRA_LUMA_DOWN_RIGHT:
        intra_pred_luma_down_right(dst, dst_stride, left, top, top_left, left_down, avail);
        break;
    default:
        // 未知模式, 默认用 DC
        intra_pred_luma_dc(dst, dst_stride, left, top, top_left, top_right, left_down, avail);
        break;
    }
}

//======================================================================================================================
// 色度预测 - DC 预测 (与解码器 intra_pred_dc_c 一致, 同亮度 DC 算法)
//======================================================================================================================
static void intra_pred_chroma_dc(uint8_t* dst, int dst_stride,
                                 const uint8_t* left, const uint8_t* top,
                                 uint8_t top_left, const uint8_t* top_right,
                                 const uint8_t* left_down, int avail)
{
    int has_left      = (avail & AVAIL_LEFT) != 0;
    int has_top       = (avail & AVAIL_TOP) != 0;
    int has_top_right = (avail & AVAIL_TOP_RIGHT) != 0;
    int has_left_down = (avail & AVAIL_LEFT_DOWN) != 0;

    if (has_left && has_top)
    {
        uint8_t top_pred[8];
        top_pred[0] = filter_3tap(top_left, top[0], top[1]);
        for (int c = 1; c < 7; c++)
            top_pred[c] = filter_3tap(top[c - 1], top[c], top[c + 1]);
        top_pred[7] = has_top_right
            ? filter_3tap(top[6], top[7], top_right[0])
            : filter_3tap(top[6], top[7], top[7]);

        uint8_t left_pred[8];
        left_pred[0] = filter_3tap(top_left, left[0], left[1]);
        for (int r = 1; r < 7; r++)
            left_pred[r] = filter_3tap(left[r - 1], left[r], left[r + 1]);
        left_pred[7] = has_left_down
            ? filter_3tap(left[6], left[7], left_down[0])
            : filter_3tap(left[6], left[7], left[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            for (int c = 0; c < PRED_BLK_SIZE; c++)
                dst[c] = (uint8_t)(((unsigned)top_pred[c] + (unsigned)left_pred[r]) >> 1);
            dst += dst_stride;
        }
    }
    else if (has_top)
    {
        uint8_t top_pred[8];
        top_pred[0] = filter_3tap(top[0], top[0], top[1]);
        for (int c = 1; c < 7; c++)
            top_pred[c] = filter_3tap(top[c - 1], top[c], top[c + 1]);
        top_pred[7] = has_top_right
            ? filter_3tap(top[6], top[7], top_right[0])
            : filter_3tap(top[6], top[7], top[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            memcpy(dst, top_pred, PRED_BLK_SIZE);
            dst += dst_stride;
        }
    }
    else if (has_left)
    {
        uint8_t left_pred[8];
        left_pred[0] = filter_3tap(left[0], left[0], left[1]);
        for (int r = 1; r < 7; r++)
            left_pred[r] = filter_3tap(left[r - 1], left[r], left[r + 1]);
        left_pred[7] = has_left_down
            ? filter_3tap(left[6], left[7], left_down[0])
            : filter_3tap(left[6], left[7], left[7]);

        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            for (int c = 0; c < PRED_BLK_SIZE; c++)
                dst[c] = left_pred[r];
            dst += dst_stride;
        }
    }
    else
    {
        for (int r = 0; r < PRED_BLK_SIZE; r++)
        {
            memset(dst, 128, PRED_BLK_SIZE);
            dst += dst_stride;
        }
    }
}

//======================================================================================================================
// 色度预测 - 水平预测
//======================================================================================================================
static void intra_pred_chroma_hor(uint8_t* dst, int dst_stride,
                                  const uint8_t* left)
{
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
            dst[j] = left[i];
        dst += dst_stride;
    }
}

//======================================================================================================================
// 色度预测 - 垂直预测
//======================================================================================================================
static void intra_pred_chroma_vert(uint8_t* dst, int dst_stride,
                                   const uint8_t* top)
{
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
            dst[j] = top[j];
        dst += dst_stride;
    }
}

//======================================================================================================================
// 色度预测 - Plane (平面) 预测
// 线性插值, 用 left 和 top 做平面拟合
// 算法参照解码器 intra_pred_plane_c
//======================================================================================================================
static void intra_pred_chroma_plane(uint8_t* dst, int dst_stride,
                                   const uint8_t* left, const uint8_t* top,
                                   uint8_t top_left)
{
    // 计算垂直梯度 iv 和水平梯度 ih
    int iv = (left[4] - left[2]) + (left[5] - left[1]) * 2 +
             (left[6] - left[0]) * 3 + (left[7] - top_left) * 4;
    int ia = ((top[7] + left[7]) << 4) + 16;
    int ih = (top[4] - top[2]) + (top[5] - top[1]) * 2 +
             (top[6] - top[0]) * 3 + (top[7] - top_left) * 4;

    iv = (iv * 17 + 16) >> 5;
    ih = (ih * 17 + 16) >> 5;

    // 预测: dst[i][j] = clip_u8((ia + ih*(j-3) + iv*(i-3)) >> 5)
    for (int i = 0; i < PRED_BLK_SIZE; i++)
    {
        for (int j = 0; j < PRED_BLK_SIZE; j++)
        {
            int val = ia + ih * (j - 3) + iv * (i - 3);
            dst[j] = clip_u8(val >> 5);
        }
        dst += dst_stride;
    }
}

//======================================================================================================================
// 色度帧内预测入口
//======================================================================================================================
void intra_pred_chroma(uint8_t* dst, int dst_stride, int mode,
                       const uint8_t* left, const uint8_t* top,
                       uint8_t top_left, const uint8_t* top_right,
                       const uint8_t* left_down, int avail)
{
    switch (mode)
    {
    case INTRA_CHROMA_DC:
        intra_pred_chroma_dc(dst, dst_stride, left, top, top_left, top_right, left_down, avail);
        break;
    case INTRA_CHROMA_HOR:
        intra_pred_chroma_hor(dst, dst_stride, left);
        break;
    case INTRA_CHROMA_VERT:
        intra_pred_chroma_vert(dst, dst_stride, top);
        break;
    case INTRA_CHROMA_PLANE:
        intra_pred_chroma_plane(dst, dst_stride, left, top, top_left);
        break;
    default:
        intra_pred_chroma_dc(dst, dst_stride, left, top, top_left, top_right, left_down, avail);
        break;
    }
}

//======================================================================================================================
// 从重建图像中获取 8x8 亮度块的相邻参考样本
// 宏块内 8x8 块布局 (编码顺序 0->1->2->3):
//   blk_idx 0 = 左上 (x=0,  y=0)
//   blk_idx 1 = 右上 (x=8,  y=0)
//   blk_idx 2 = 左下 (x=0,  y=8)
//   blk_idx 3 = 右下 (x=8,  y=8)
// 可用性基于光栅扫描编码顺序: 左宏块/上宏块已编码, 右宏块/下宏块未编码
//======================================================================================================================
void get_intra_refs_luma(uint8_t* left, uint8_t* top, uint8_t* top_left,
                         uint8_t* top_right, uint8_t* left_down, int* avail,
                         const uint8_t* recon, int recon_stride,
                         int mb_x, int mb_y, int blk_idx, int mb_width,
                         int top_avail)
{
    // 计算当前 8x8 块在图像中的像素坐标
    int blk_x = mb_x * MB_SIZE + (blk_idx & 1) * BLOCK_SIZE;
    int blk_y = mb_y * MB_SIZE + (blk_idx >> 1) * BLOCK_SIZE;

    // 当前块在宏块内的位置标志
    int is_left_col = (blk_idx & 1) == 0;  // 左列块 (0, 2)
    int is_top_row  = blk_idx < 2;         // 上行块 (0, 1)

    // 当前块的指针 (块左上角)
    const uint8_t* blk = recon + blk_y * recon_stride + blk_x;

    // 初始化可用性标志
    int av = 0;

    //---- 左侧参考样本 left[0..7] ----
    // 左列块 (blk 0, 2): 参考来自左宏块, 可用当 mb_x > 0
    // 右列块 (blk 1, 3): 参考来自同宏块左列块, 已重建
    if (is_left_col)
    {
        if (mb_x > 0)
        {
            for (int i = 0; i < BLOCK_SIZE; i++)
                left[i] = blk[i * recon_stride - 1];
            av |= AVAIL_LEFT;
        }
        else
        {
            for (int i = 0; i < BLOCK_SIZE; i++)
                left[i] = 128;  // 图像左边界, 填充 128
        }
    }
    else  // 右列块: 左侧是同宏块已重建的左列块
    {
        for (int i = 0; i < BLOCK_SIZE; i++)
            left[i] = blk[i * recon_stride - 1];
        av |= AVAIL_LEFT;
    }

    //---- 上方参考样本 top[0..7] ----
    // 上行块 (blk 0, 1): 参考来自上宏块, 可用当 mb_y > 0
    // 下行块 (blk 2, 3): 参考来自同宏块上行块, 已重建
    if (is_top_row)
    {
        if (top_avail)
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top[j] = blk[j - recon_stride];
            av |= AVAIL_TOP;
        }
        else
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top[j] = 128;  // 图像上边界, 填充 128
        }
    }
    else  // 下行块: 上方是同宏块已重建的上行块
    {
        for (int j = 0; j < BLOCK_SIZE; j++)
            top[j] = blk[j - recon_stride];
        av |= AVAIL_TOP;
    }

    //---- 左上角参考样本 top_left ----
    // blk 0: 来自左上宏块, 可用当 mb_x>0 && mb_y>0
    // blk 1: 位于 (blk_x-1, blk_y-1) = 同宏块上方, 可用当 mb_y>0
    // blk 2: 位于 (blk_x-1, blk_y-1) = 左宏块, 可用当 mb_x>0
    // blk 3: 位于 (blk_x-1, blk_y-1) = 同宏块 blk 2 右下角, 已重建
    if (blk_idx == 0)
    {
        if (mb_x > 0 && top_avail)
        {
            *top_left = blk[-recon_stride - 1];
            av |= AVAIL_TOP_LEFT;
        }
        else
        {
            *top_left = 128;
        }
    }
    else if (blk_idx == 1)
    {
        // 左上 = (mb_x*16+7, mb_y*16-1), 在上宏块中
        if (top_avail)
        {
            *top_left = blk[-recon_stride - 1];
            av |= AVAIL_TOP_LEFT;
        }
        else
        {
            *top_left = 128;
        }
    }
    else if (blk_idx == 2)
    {
        // 左上 = (mb_x*16-1, mb_y*16+7), 在左宏块中
        if (mb_x > 0)
        {
            *top_left = blk[-recon_stride - 1];
            av |= AVAIL_TOP_LEFT;
        }
        else
        {
            *top_left = 128;
        }
    }
    else  // blk_idx == 3
    {
        // 左上 = 同宏块 blk 2 的右下角, 已重建
        *top_left = blk[-recon_stride - 1];
        av |= AVAIL_TOP_LEFT;
    }

    //---- 右上角参考样本 top_right[0..7] ----
    // blk 0: 右上 = 上宏块中 blk 1 对应位置, 可用当 mb_y>0
    // blk 1: 右上 = 右上宏块, 可用当 mb_y>0 && mb_x+1<mb_width (与解码器 top_mb[1].avail 一致)
    // blk 2: 右上 = 同宏块 blk 3 上方, 即 blk 1 底行, 已重建
    // blk 3: 右上 = 右宏块, 未编码 (保守不可用)
    if (blk_idx == 0)
    {
        if (top_avail)
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top_right[j] = blk[BLOCK_SIZE + j - recon_stride];
            av |= AVAIL_TOP_RIGHT;
        }
        else
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top_right[j] = top[BLOCK_SIZE - 1];
        }
    }
    else if (blk_idx == 1)
    {
        // 与解码器一致: top_mb[1].avail 即 mb_y>0 && mb_x+1<mb_width
        if (top_avail && mb_x + 1 < mb_width)
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top_right[j] = blk[BLOCK_SIZE + j - recon_stride];
            av |= AVAIL_TOP_RIGHT;
        }
        else
        {
            for (int j = 0; j < BLOCK_SIZE; j++)
                top_right[j] = top[BLOCK_SIZE - 1];
        }
    }
    else if (blk_idx == 2)
    {
        // 右上 = 同宏块 blk 1 底行 (已重建)
        for (int j = 0; j < BLOCK_SIZE; j++)
            top_right[j] = blk[BLOCK_SIZE + j - recon_stride];
        av |= AVAIL_TOP_RIGHT;
    }
    else  // blk_idx == 3: 右宏块未编码
    {
        for (int j = 0; j < BLOCK_SIZE; j++)
            top_right[j] = top[BLOCK_SIZE - 1];  // 用 top[7] 填充
    }

    //---- 左下角参考样本 left_down[0..7] ----
    // blk 0: 左下 = 左宏块右列下半部分, 可用当 mb_x>0
    // blk 1: 左下 = 同宏块 blk 2 右列, 未重建 (编码顺序 0->1->2->3)
    // blk 2: 左下 = 下方宏块, 未编码
    // blk 3: 左下 = 下方宏块, 未编码
    if (blk_idx == 0)
    {
        if (mb_x > 0)
        {
            for (int i = 0; i < BLOCK_SIZE; i++)
                left_down[i] = blk[(BLOCK_SIZE + i) * recon_stride - 1];
            av |= AVAIL_LEFT_DOWN;
        }
        else
        {
            for (int i = 0; i < BLOCK_SIZE; i++)
                left_down[i] = left[BLOCK_SIZE - 1];
        }
    }
    else  // blk 1, 2, 3: 左下不可用
    {
        for (int i = 0; i < BLOCK_SIZE; i++)
            left_down[i] = left[BLOCK_SIZE - 1];  // 用 left[7] 填充
    }

    *avail = av;
}

//======================================================================================================================
// 最可能帧内预测模式推导 (标准表 59)
// 输入 pred_a, pred_b 范围 -1~4 (-1 表示不可用)
// 返回最可能模式 0~4
//======================================================================================================================
int8_t get_most_probable_mode(int pred_a, int pred_b)
{
    // 范围限制
    if (pred_a < -1) pred_a = -1;
    if (pred_a > 4)  pred_a = 4;
    if (pred_b < -1) pred_b = -1;
    if (pred_b > 4)  pred_b = 4;

    // 查表: g_intra_pred_mode_tab[pred_a+1][pred_b+1]
    return g_intra_pred_mode_tab[pred_a + 1][pred_b + 1];
}
