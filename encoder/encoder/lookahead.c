//======================================================================================================================
// lookahead.c - 帧级复杂度预分析 + MB-tree 宏块级量化传递实现
//
// 功能 1: 帧级复杂度估计 (SATD 采样)
// 功能 2: MB-tree 宏块级量化传递 (基于 x264 mbtree 算法)
//======================================================================================================================
#include "lookahead.h"
#include <string.h>
#include <math.h>
#include <stdint.h>

//======================================================================================================================
// 采样步长: 每 4 个宏块取 1 个采样点
//======================================================================================================================
#define LOOKAHEAD_STRIDE 4

//======================================================================================================================
// DC 块 (128), 用于 I 帧无参考帧时的空间复杂度估计
//======================================================================================================================
static uint8_t s_dc_block[256];

//======================================================================================================================
// lookahead_compute_complexity: 编码前计算帧级复杂度
//======================================================================
int lookahead_compute_complexity(const encoder_ctx* ctx,
                                  const enc_frame* frame,
                                  int pic_type)
{
    if (!ctx || !frame || !frame->planes[0])
        return 0;

    const dsp_funcs_t* dsp = &ctx->dsp;
    if (!dsp || !dsp->satd_16x16)
        return 0;

    const uint8_t* cur_y = frame->planes[0];
    int cur_stride = frame->strides[0];

    // 初始化 DC 块 (首次调用时, 线程安全)
    static volatile int s_dc_inited = 0;
    if (!s_dc_inited)
    {
        memset(s_dc_block, 128, sizeof(s_dc_block));
        s_dc_inited = 1;
    }

    // 获取参考帧亮度平面
    const uint8_t* ref0_y = NULL;
    int ref0_stride = 0;
    if (ctx->ref_count > 0 && ctx->ref_frames[0] && ctx->ref_frames[0]->planes[0])
    {
        ref0_y = ctx->ref_frames[0]->planes[0];
        ref0_stride = ctx->ref_frames[0]->strides[0];
    }

    const uint8_t* ref1_y = NULL;
    int ref1_stride = 0;
    if (ctx->ref_count > 1 && ctx->ref_frames[1] && ctx->ref_frames[1]->planes[0])
    {
        ref1_y = ctx->ref_frames[1]->planes[0];
        ref1_stride = ctx->ref_frames[1]->strides[0];
    }

    int64_t total_satd = 0;
    int sample_count = 0;

    for (int mb_y = 0; mb_y < ctx->mb_height; mb_y += LOOKAHEAD_STRIDE)
    {
        for (int mb_x = 0; mb_x < ctx->mb_width; mb_x += LOOKAHEAD_STRIDE)
        {
            int px = mb_x * 16;
            int py = mb_y * 16;

            // 边界保护
            if (px + 16 > frame->width || py + 16 > frame->height)
                continue;

            const uint8_t* cur_mb = cur_y + py * cur_stride + px;

            if (pic_type == AVS_PIC_TYPE_B && ref0_y && ref1_y)
            {
                // B 帧: 取两个参考帧的 SATD 最小值
                const uint8_t* ref0_mb = ref0_y + py * ref0_stride + px;
                const uint8_t* ref1_mb = ref1_y + py * ref1_stride + px;
                int satd0 = dsp->satd_16x16(cur_mb, cur_stride, ref0_mb, ref0_stride);
                int satd1 = dsp->satd_16x16(cur_mb, cur_stride, ref1_mb, ref1_stride);
                total_satd += (satd0 < satd1) ? satd0 : satd1;
            }
            else if (ref0_y)
            {
                // P 帧 / I 帧 (有参考帧): SATD vs ref[0]
                const uint8_t* ref0_mb = ref0_y + py * ref0_stride + px;
                total_satd += dsp->satd_16x16(cur_mb, cur_stride, ref0_mb, ref0_stride);
            }
            else
            {
                // I 帧 (无参考帧, 首帧): SATD vs DC(128)
                total_satd += dsp->satd_16x16(cur_mb, cur_stride, s_dc_block, 16);
            }
            sample_count++;
        }
    }

    if (sample_count == 0)
        return 0;

    // 归一化: 平均 SATD per pixel (每个 16x16 块 256 像素)
    int avg_satd_per_pixel = (int)(total_satd / ((int64_t)sample_count * 256));
    if (avg_satd_per_pixel < 1)
        avg_satd_per_pixel = 1;

    return avg_satd_per_pixel;
}

//======================================================================================================================
// scenecut_detect: 检测场景切换
//   使用与 lookahead_compute_complexity 相同的采样步长 (每 4 个 MB 取 1 个)
//   计算当前帧与参考帧的采样 SAD, 若平均 SAD/像素超过阈值则判定为场景切换
//======================================================================================================================
int scenecut_detect(const encoder_ctx* ctx,
                     const enc_frame* cur_frame,
                     const enc_frame* ref_frame,
                     double threshold)
{
    if (!ctx || !cur_frame || !ref_frame ||
        !cur_frame->planes[0] || !ref_frame->planes[0])
        return 0;

    const dsp_funcs_t* dsp = &ctx->dsp;
    if (!dsp || !dsp->sad_16x16)
        return 0;

    const uint8_t* cur_y = cur_frame->planes[0];
    int cur_stride = cur_frame->strides[0];
    const uint8_t* ref_y = ref_frame->planes[0];
    int ref_stride = ref_frame->strides[0];

    int64_t total_sad = 0;
    int sample_count = 0;

    for (int mb_y = 0; mb_y < ctx->mb_height; mb_y += LOOKAHEAD_STRIDE)
    {
        for (int mb_x = 0; mb_x < ctx->mb_width; mb_x += LOOKAHEAD_STRIDE)
        {
            int px = mb_x * 16;
            int py = mb_y * 16;

            // 边界保护
            if (px + 16 > cur_frame->width || py + 16 > cur_frame->height)
                continue;
            if (px + 16 > ref_frame->width || py + 16 > ref_frame->height)
                continue;

            const uint8_t* cur_mb = cur_y + py * cur_stride + px;
            const uint8_t* ref_mb = ref_y + py * ref_stride + px;
            total_sad += dsp->sad_16x16(cur_mb, cur_stride, ref_mb, ref_stride);
            sample_count++;
        }
    }

    if (sample_count == 0)
        return 0;

    // 平均 SAD per pixel (每个 16x16 块 256 像素)
    double avg_sad_per_pixel = (double)total_sad / ((double)sample_count * 256.0);

    return (avg_sad_per_pixel > threshold) ? 1 : 0;
}

//======================================================================================================================
// MB-tree 实现
//======================================================================================================================

// DC 块 (128), 用于 I 帧无参考时的 intra cost 估计
static uint8_t s_mbtree_dc[256];

//----------------------------------------------------------------------
// mbtree_frame_alloc: 分配 MB-tree 帧数据
//----------------------------------------------------------------------
mbtree_frame* mbtree_frame_alloc(int mb_width, int mb_height)
{
    mbtree_frame* mtf = (mbtree_frame*)malloc(sizeof(mbtree_frame));
    if (!mtf)
        return NULL;
    mtf->mb_count = mb_width * mb_height;
    mtf->mb_width = mb_width;
    mtf->mb_height = mb_height;
    mtf->pic_type = 0;
    mtf->referenced = 0;
    mtf->mbs = (mbtree_mb_info*)malloc(sizeof(mbtree_mb_info) * mtf->mb_count);
    if (!mtf->mbs)
    {
        free(mtf);
        return NULL;
    }
    memset(mtf->mbs, 0, sizeof(mbtree_mb_info) * mtf->mb_count);
    return mtf;
}

//----------------------------------------------------------------------
// mbtree_frame_free: 释放 MB-tree 帧数据
//----------------------------------------------------------------------
void mbtree_frame_free(mbtree_frame* mtf)
{
    if (!mtf)
        return;
    if (mtf->mbs)
        free(mtf->mbs);
    free(mtf);
}

//----------------------------------------------------------------------
// 内部辅助: 简单钻石搜索 (DIA pattern), 返回最佳 MV 和 SAD
//   搜索 pattern: (0,0), (±1,0), (0,±1) 逐步逼近
//----------------------------------------------------------------------
static void mbtree_dia_search(const dsp_funcs_t* dsp,
                               const uint8_t* src, int src_stride,
                               const uint8_t* ref, int ref_stride,
                               int mb_x, int mb_y,
                               int pic_w, int pic_h,
                               int search_range,
                               int* best_mx, int* best_my, int* best_sad)
{
    // 初始化: (0,0) 位置
    int cx = mb_x * 16;
    int cy = mb_y * 16;
    int mx = 0, my = 0;

    // 边界保护
    int rx = cx;
    int ry = cy;
    if (rx < 0) rx = 0;
    if (ry < 0) ry = 0;
    if (rx + 16 > pic_w) rx = pic_w - 16;
    if (ry + 16 > pic_h) ry = pic_h - 16;

    const uint8_t* ref_mb = ref + ry * ref_stride + rx;
    int best = dsp->sad_16x16(src, src_stride, ref_mb, ref_stride);

    // 钻石搜索迭代
    static const int dia[4][2] = { {0,1}, {0,-1}, {1,0}, {-1,0} };
    int changed = 1;
    int iter = 0;
    while (changed && iter < search_range)
    {
        changed = 0;
        for (int d = 0; d < 4; d++)
        {
            int tx = mx + dia[d][0];
            int ty = my + dia[d][1];
            int px = cx + tx;
            int py = cy + ty;
            if (px < 0 || py < 0 || px + 16 > pic_w || py + 16 > pic_h)
                continue;
            const uint8_t* r = ref + py * ref_stride + px;
            int sad = dsp->sad_16x16(src, src_stride, r, ref_stride);
            if (sad < best)
            {
                best = sad;
                mx = tx;
                my = ty;
                changed = 1;
            }
        }
        iter++;
    }

    *best_mx = mx;
    *best_my = my;
    *best_sad = best;
}

//----------------------------------------------------------------------
// mbtree_analyse_frame: 对单帧进行 MB-tree 分析
//   - 对每个 MB 执行低成本运动搜索 (DIA, SAD)
//   - 记录 intra_cost, inter_cost, MV
//----------------------------------------------------------------------
int mbtree_analyse_frame(mbtree_frame* dst_mtf,
                          const encoder_ctx* ctx,
                          const enc_frame* frame,
                          const enc_frame* ref_frame,
                          int pic_type)
{
    if (!dst_mtf || !ctx || !frame || !frame->planes[0])
        return -1;

    // 初始化 DC 块 (首次调用)
    static int s_dc_init = 0;
    if (!s_dc_init)
    {
        memset(s_mbtree_dc, 128, 256);
        s_dc_init = 1;
    }

    const dsp_funcs_t* dsp = &ctx->dsp;
    const uint8_t* cur_y = frame->planes[0];
    int cur_stride = frame->strides[0];
    int pic_w = frame->width;
    int pic_h = frame->height;

    dst_mtf->pic_type = pic_type;
    dst_mtf->referenced = (pic_type == 0 || pic_type == 1) ? 1 : 0;

    // B 帧不参与传播 (非参考帧)
    if (pic_type == 2)
        dst_mtf->referenced = 0;

    for (int mb_y = 0; mb_y < dst_mtf->mb_height; mb_y++)
    {
        for (int mb_x = 0; mb_x < dst_mtf->mb_width; mb_x++)
        {
            int idx = mb_y * dst_mtf->mb_width + mb_x;
            mbtree_mb_info* mb = &dst_mtf->mbs[idx];
            int px = mb_x * 16;
            int py = mb_y * 16;

            // 边界保护
            if (px + 16 > pic_w || py + 16 > pic_h)
            {
                mb->intra_cost = 1;
                mb->inter_cost = 1;
                mb->prop_cost = 0;
                mb->mvx = 0;
                mb->mvy = 0;
                continue;
            }

            const uint8_t* src_mb = cur_y + py * cur_stride + px;

            // intra_cost: SAD vs DC(128)
            int intra_sad = dsp->sad_16x16(src_mb, cur_stride, s_mbtree_dc, 16);
            mb->intra_cost = intra_sad;

            // inter_cost: 运动搜索 vs 参考帧
            if (ref_frame && ref_frame->planes[0] && pic_type != 0)
            {
                const uint8_t* ref_y = ref_frame->planes[0];
                int ref_stride = ref_frame->strides[0];
                int mx, my, sad;
                mbtree_dia_search(dsp, src_mb, cur_stride, ref_y, ref_stride,
                                   mb_x, mb_y, pic_w, pic_h, 16,
                                   &mx, &my, &sad);
                mb->inter_cost = sad;
                mb->mvx = (int16_t)(mx * 4);   // 1/4 像素精度 (整数 * 4)
                mb->mvy = (int16_t)(my * 4);
            }
            else
            {
                // I 帧: 无参考, inter_cost = intra_cost
                mb->inter_cost = intra_sad;
                mb->mvx = 0;
                mb->mvy = 0;
            }

            mb->prop_cost = 0;
        }
    }

    return 0;
}

//----------------------------------------------------------------------
// mbtree_propagate: 反向传播传播代价
//   - 对 cur_mtf 中每个 MB, 计算其引用的 ref MB 位置
//   - 将 max(intra_cost - inter_cost, 0) 传播到 ref_mtf
//----------------------------------------------------------------------
int mbtree_propagate(mbtree_frame* ref_mtf,
                      const mbtree_frame* cur_mtf,
                      const enc_frame* ref_frame,
                      int ref_mb_width, int ref_mb_height)
{
    if (!ref_mtf || !cur_mtf || !ref_frame)
        return -1;

    // B 帧不传播
    if (cur_mtf->pic_type == 2)
        return 0;

    for (int mb_y = 0; mb_y < cur_mtf->mb_height; mb_y++)
    {
        for (int mb_x = 0; mb_x < cur_mtf->mb_width; mb_x++)
        {
            int idx = mb_y * cur_mtf->mb_width + mb_x;
            const mbtree_mb_info* mb = &cur_mtf->mbs[idx];

            // 传播代价 = max(intra_cost - inter_cost, 0)
            // 表示运动预测带来的代价节省 (即该 MB 对参考帧的依赖)
            int32_t cost_delta = mb->intra_cost - mb->inter_cost;
            if (cost_delta < 0)
                cost_delta = 0;

            if (cost_delta == 0)
                continue;

            // 找到该 MB 在参考帧中引用的 MB 位置 (基于 MV)
            // MV 是 1/4 像素精度, 转换为整数像素
            int ref_px = mb_x * 16 + (mb->mvx >> 2);
            int ref_py = mb_y * 16 + (mb->mvy >> 2);

            // 映射到参考帧的 MB 坐标 (使用向下取整, 处理负数 MV)
            int ref_mbx = ref_px >> 4;
            int ref_mby = ref_py >> 4;

            // 边界保护
            if (ref_mbx < 0) ref_mbx = 0;
            if (ref_mby < 0) ref_mby = 0;
            if (ref_mbx >= ref_mb_width) ref_mbx = ref_mb_width - 1;
            if (ref_mby >= ref_mb_height) ref_mby = ref_mb_height - 1;

            int ref_idx = ref_mby * ref_mb_width + ref_mbx;
            ref_mtf->mbs[ref_idx].prop_cost += cost_delta;
        }
    }

    return 0;
}

//----------------------------------------------------------------------
// mbtree_compute_qp_offset: 为当前帧的每个 MB 计算 QP 偏移
//   - 传播代价高的 MB (被未来帧大量引用) 降低 QP (负偏移)
//   - 传播代价低的 MB 提高 QP (正偏移)
//   公式 (简化 x264 mbtree):
//     propagation_fraction = prop_cost / intra_cost
//     qp_offset = -strength * log2(propagation_fraction + 0.1)
//----------------------------------------------------------------------
int mbtree_compute_qp_offset(const mbtree_frame* mtf,
                              double strength,
                              int8_t* qp_offsets)
{
    if (!mtf || !qp_offsets)
        return -1;

    for (int i = 0; i < mtf->mb_count; i++)
    {
        const mbtree_mb_info* mb = &mtf->mbs[i];
        int32_t intra = mb->intra_cost;
        int32_t prop = mb->prop_cost;

        if (intra <= 0)
        {
            qp_offsets[i] = 0;
            continue;
        }

        // 传播比例: 0.0 ~ 很大
        double frac = (double)prop / (double)intra;

        // QP 偏移: 负值 (降低 QP, 提高质量)
        // frac > 1 表示该 MB 被多次引用, 应该降低 QP
        // frac = 0 表示该 MB 不被引用, 可以提高 QP
        double qp_adj;
        if (frac > 0.01)
            qp_adj = -strength * log2(frac + 0.1);
        else
            qp_adj = strength * 1.0;   // 不被引用, 提高 QP

        // 限制范围
        if (qp_adj > 3.0) qp_adj = 3.0;
        if (qp_adj < -3.0) qp_adj = -3.0;

        qp_offsets[i] = (int8_t)(qp_adj + 0.5);
    }

    return 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
