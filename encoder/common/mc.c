//======================================================================================================================
// mc.c - AVS+ 运动估计与运动补偿实现
//
// 实现要点 (参照 GB/T 20090.16-2016 第 9.9 节 和解码器 avsplus.c):
//   1. 亮度 1/2 像素插值: F1(-1,5,5,-1), (sum+4)>>3
//   2. 亮度 1/4 像素插值:
//      - 整数方向滤波: F2(-1,-2,96,42,-7), (sum+64)>>7
//      - 基于 1/2 中间值 (j 位置): (sum+32)>>6
//      - 基于 1/2 中间值的 1/4 滤波: (sum+512)>>10 (但解码器用 split 法避免溢出)
//   3. 色度: 双线性插值, (sum+32)>>6
//   4. MV 预测: 中值预测, 含 BlockDistance 缩放
//======================================================================================================================
#include "mc.h"
#include <string.h>
#include <stdint.h>
#include <limits.h>

// 亚像素细化级别, 由编码器从 param.subme 同步 (默认 2 = 完整 1/2+1/4)
int g_mc_subme = 2;

// 1/4 早停开关 (默认开, x264 式): 1/2 搜索增益小于阈值时跳过 1/4 细化。
// 内容相关: 运动序列明显提速, 静态/边缘可能略降质。
int g_mc_qpel_early_skip = 1;

// QP 自适应 1/4 早停阈值 (由 mc_set_me_qp 每分区更新)
//   QP 越高量化步长越大, 1/4 精化带来的残差收敛大部分会被量化吞掉, 阈值应随之放大。
//   shift: QP20->5 (1/32), QP28->4 (1/16), QP36->3 (1/8), QP44->2 (1/4)
static __thread int s_me_qp = 28;

void mc_set_me_qp(int qp)
{
    s_me_qp = qp;
}

//======================================================================================================================
// 分数搜索插值分派 (纯 C 实现)
//======================================================================================================================
static inline void mc_luma_dispatch(uint8_t* dst, int dst_stride,
                                    const uint8_t* src, int src_stride,
                                    int mx, int my, int w, int h)
{
    mc_luma(dst, dst_stride, src, src_stride, mx, my, w, h);
}

//======================================================================================================================
// 内部辅助函数
//======================================================================================================================
static inline uint8_t clip_u8_mc(int v)
{
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

// 1/2 像素滤波器 F1(-1, 5, 5, -1)
static inline int hp_filter(int a, int b, int c, int d)
{
    return -a + 5 * b + 5 * c - d;
}

// 1/4 像素滤波器 F2(-1, -2, 96, 42, -7)
static inline int qp_filter(int a, int b, int c, int d, int e)
{
    return -a - 2 * b + 96 * c + 42 * d - 7 * e;
}

// 1/4 像素滤波器 (作用于 int16 的 1/2 中间值), 使用 split 技巧避免溢出
// 等价于 (qp_filter(a,b,c,d,e) + 512) >> 10
static inline int qp_filter_i16_split(int a, int b, int c, int d, int e)
{
    int ah = a >> 4, bh = b >> 4, ch = c >> 4, dh = d >> 4, eh = e >> 4;
    int al = a & 15, bl = b & 15, cl = c & 15, dl = d & 15, el = e & 15;
    int qh = -ah - 2 * bh + 96 * ch + 42 * dh - 7 * eh;
    int ql = -al - 2 * bl + 96 * cl + 42 * dl - 7 * el;
    return (qh + (ql >> 4) + 32) >> 6;
}

//======================================================================================================================
// 像素块拷贝
//======================================================================================================================
void mc_copy(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
             int w, int h)
{
    for (int i = 0; i < h; i++)
    {
        memcpy(dst, src, (size_t)w);
        dst += dst_stride;
        src += src_stride;
    }
}

//======================================================================================================================
// 参考帧边界扩展 (与解码器 get_ref_data_32xN 的边界复制语义一致)
// 将参考帧数据复制到带 MC_PAD padding 的缓冲区, 边缘像素向外复制
//======================================================================================================================
// 边界扩展的输出行区间版本 (y 为输出行坐标, 源行按 clamp(y,0,h-1) 取值)
// 与 extend_plane_border 逐字节等价: 左右边缘复制 + 右侧补齐到宏块对齐宽度
static void extend_plane_rows(uint8_t* dst, int dst_stride,
                              const uint8_t* src, int src_stride,
                              int w, int h, int y0, int y1)
{
    int pad_w = (w + 15) & ~15;
    int right_fill = MC_PAD + (pad_w - w);
    for (int y = y0; y < y1; y++)
    {
        int sy = y < 0 ? 0 : (y >= h ? h - 1 : y);
        uint8_t* row = dst + (y + MC_PAD) * dst_stride;
        memcpy(row + MC_PAD, src + sy * src_stride, (size_t)w);
        uint8_t left_val  = row[MC_PAD];
        uint8_t right_val = row[MC_PAD + w - 1];
        memset(row, left_val, (size_t)MC_PAD);
        memset(row + MC_PAD + w, right_val, (size_t)right_fill);
    }
}

static void extend_plane_border(uint8_t* dst, int dst_stride,
                                const uint8_t* src, int src_stride,
                                int w, int h)
{
    // 宏块对齐尺寸 (高度不足 16 的倍数时, 底部行由最后实际行复制填充,
    // 与解码器 get_ref_data_16xN 的底部边界扩展一致, 不能越界读源帧)
    int pad_w = (w + 15) & ~15;
    int pad_h = (h + 15) & ~15;
    int row_bytes = MC_PAD + pad_w + MC_PAD;

    // 1. 复制实际像素到 dst 中心 (偏移 MC_PAD, MC_PAD)
    for (int y = 0; y < h; y++)
        memcpy(dst + (y + MC_PAD) * dst_stride + MC_PAD,
               src + y * src_stride, (size_t)w);

    // 2. 左右边缘扩展: 每行将最左/最右像素向外复制 MC_PAD 个,
    //    并将右侧补齐到宏块对齐宽度
    for (int y = 0; y < h; y++)
    {
        uint8_t* row = dst + (y + MC_PAD) * dst_stride;
        uint8_t left_val = row[MC_PAD];
        uint8_t right_val = row[MC_PAD + w - 1];
        for (int x = 0; x < MC_PAD; x++)
        {
            row[x] = left_val;
            row[MC_PAD + w + x] = right_val;
        }
        for (int x = MC_PAD + w; x < MC_PAD + pad_w; x++)
            row[x] = right_val;
    }

    // 3. 高度补到宏块对齐: 用最后实际行复制 (解码器底部扩展行为一致)
    uint8_t* first_row = dst + MC_PAD * dst_stride;
    uint8_t* last_row = dst + (h - 1 + MC_PAD) * dst_stride;
    for (int y = h; y < pad_h; y++)
        memcpy(dst + (y + MC_PAD) * dst_stride, last_row, (size_t)row_bytes);

    // 4. 上下边缘扩展: 将第一行/最后一行向外复制 MC_PAD 行
    for (int y = 0; y < MC_PAD; y++)
    {
        memcpy(dst + y * dst_stride, first_row, (size_t)row_bytes);
        memcpy(dst + (pad_h + MC_PAD + y) * dst_stride, last_row, (size_t)row_bytes);
    }
}

void mc_extend_border(const enc_frame* ref,
                      uint8_t* dst_pad[3], int dst_stride[3])
{
    // 按实际宽高扩展 (extend_plane_border 内部再补到宏块对齐)。
    // 注意: 重建帧缓冲底部有多余行 (最后宏块行的重建像素), 不能按
    // mb_height*16 拷贝, 否则底部 MC 会读到这些行而非最后实际行的复制,
    // 与解码器 get_ref_data_16xN 的底部边界扩展不一致。
    // 色度宽不能用 frame->chroma_width (那是 8 对齐后的分配宽度, 如 1920 时为 968)
    int w = ref->width;
    int h = ref->height;
    int cw = (ref->width + 1) / 2;
    int ch = ref->chroma_height;

    extend_plane_border(dst_pad[0], dst_stride[0],
                        ref->planes[0], ref->strides[0], w, h);
    extend_plane_border(dst_pad[1], dst_stride[1],
                        ref->planes[1], ref->strides[1], cw, ch);
    extend_plane_border(dst_pad[2], dst_stride[2],
                        ref->planes[2], ref->strides[2], cw, ch);
}

// 场编码边界扩展: 从隔行帧中提取单场数据并做边缘扩展
// extend_plane_border 的场编码版本, 源步长翻倍 (隔行访问), 源偏移由 field_parity 决定
static void extend_plane_border_field(uint8_t* dst, int dst_stride,
                                      const uint8_t* src, int src_stride,
                                      int w, int h, int field_parity)
{
    int src_offset = field_parity * src_stride;
    int field_stride = src_stride * 2;

    // 1. 复制场内部像素到 dst 中心 (隔行提取)
    for (int y = 0; y < h; y++)
        memcpy(dst + (y + MC_PAD) * dst_stride + MC_PAD,
               src + src_offset + y * field_stride, (size_t)w);

    // 2. 左右边缘扩展
    for (int y = 0; y < h; y++)
    {
        uint8_t* row = dst + (y + MC_PAD) * dst_stride;
        uint8_t left_val = row[MC_PAD];
        uint8_t right_val = row[MC_PAD + w - 1];
        for (int x = 0; x < MC_PAD; x++)
        {
            row[x] = left_val;
            row[MC_PAD + w + x] = right_val;
        }
    }

    // 3. 上下边缘扩展
    uint8_t* first_row = dst + MC_PAD * dst_stride;
    uint8_t* last_row = dst + (h - 1 + MC_PAD) * dst_stride;
    for (int y = 0; y < MC_PAD; y++)
    {
        memcpy(dst + y * dst_stride, first_row, (size_t)(w + 2 * MC_PAD));
        memcpy(dst + (h + MC_PAD + y) * dst_stride, last_row, (size_t)(w + 2 * MC_PAD));
    }
}

void mc_extend_border_field(const enc_frame* ref, int field_parity,
                            uint8_t* dst_pad[3], int dst_stride[3])
{
    int w = ref->width;
    int h = ref->height / 2;  // 场高度 = 帧高度 / 2
    int cw = (ref->width + 1) / 2;  // 实际色度宽度 (与 mc_extend_border 一致, 非对齐值)
    int ch = ref->chroma_height / 2;  // 色度场高度

    extend_plane_border_field(dst_pad[0], dst_stride[0],
                              ref->planes[0], ref->strides[0], w, h, field_parity);
    extend_plane_border_field(dst_pad[1], dst_stride[1],
                              ref->planes[1], ref->strides[1], cw, ch, field_parity);
    extend_plane_border_field(dst_pad[2], dst_stride[2],
                              ref->planes[2], ref->strides[2], cw, ch, field_parity);
}

//======================================================================================================================
// 亮度运动补偿 - 各分数位置实现
// 编码顺序: src 已指向整数像素 (mx>>2, my>>2) 位置
//======================================================================

// (0,0): 直接拷贝, 由 mc_copy 处理

// (0.5, 0) 水平 1/2
static void mc_luma_h2(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* s = src - 1;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = hp_filter(s[c], s[c + 1], s[c + 2], s[c + 3]);
            dst[c] = clip_u8_mc((v + 4) >> 3);
        }
        s += src_stride;
        dst += dst_stride;
    }
}

// (0, 0.5) 垂直 1/2
static void mc_luma_v2(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* r0 = src - src_stride;
    const uint8_t* r1 = src;
    const uint8_t* r2 = src + src_stride;
    const uint8_t* r3 = src + src_stride * 2;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = hp_filter(r0[c], r1[c], r2[c], r3[c]);
            dst[c] = clip_u8_mc((v + 4) >> 3);
        }
        r0 = r1; r1 = r2; r2 = r3;
        r3 += src_stride;
        dst += dst_stride;
    }
}

// (0.5, 0.5) 双向 1/2 (先水平后垂直, 对中间值用 F1)
static void mc_luma_h2v2(int w, int h, const uint8_t* src, int src_stride,
                         uint8_t* dst, int dst_stride)
{
    // 预计算水平 1/2 中间值: 需 h+3 行, 每行 w 个 int16
    // 栈上缓冲上限: w*h <= 16*16, 需要 19*16 = 304 个 int16
    int16_t hbuf[19 * 16];
    const uint8_t* s = src - 1 - src_stride;  // 从左上偏移 (-1, -1)
    for (int r = 0; r < h + 3; r++)
    {
        for (int c = 0; c < w; c++)
            hbuf[r * w + c] = (int16_t)hp_filter(s[c], s[c + 1], s[c + 2], s[c + 3]);
        s += src_stride;
    }
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = hp_filter(hbuf[i * w + c], hbuf[(i + 1) * w + c],
                              hbuf[(i + 2) * w + c], hbuf[(i + 3) * w + c]);
            dst[c] = clip_u8_mc((v + 32) >> 6);
        }
        dst += dst_stride;
    }
}

// (0.25/0.75, 0.25/0.75) 1/4 双向, 用 (整数像素 * 64 + j' + 64) >> 7
// src2 指向参考整数像素位置 (用于 e,g,p,r 的计算)
static void mc_luma_q2q(int w, int h, const uint8_t* src, int src_stride,
                        uint8_t* dst, int dst_stride, const uint8_t* src2)
{
    // 先算 j' (1/2 双向中间值), 然后 dst = clip((src2*64 + j' + 64) >> 7)
    int16_t hbuf[19 * 16];
    const uint8_t* s = src - 1 - src_stride;
    for (int r = 0; r < h + 3; r++)
    {
        for (int c = 0; c < w; c++)
            hbuf[r * w + c] = (int16_t)hp_filter(s[c], s[c + 1], s[c + 2], s[c + 3]);
        s += src_stride;
    }
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = hp_filter(hbuf[i * w + c], hbuf[(i + 1) * w + c],
                              hbuf[(i + 2) * w + c], hbuf[(i + 3) * w + c]);
            v = (v + 64) + src2[c] * 64;
            dst[c] = clip_u8_mc(v >> 7);
        }
        src2 += src_stride;
        dst += dst_stride;
    }
}

// (0.25, 0) 水平 1/4
static void mc_luma_h1(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* s = src - 2;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = qp_filter(s[c], s[c + 1], s[c + 2], s[c + 3], s[c + 4]);
            dst[c] = clip_u8_mc((v + 64) >> 7);
        }
        s += src_stride;
        dst += dst_stride;
    }
}

// (0.75, 0) 水平 1/4 (反向)
static void mc_luma_h3(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* s = src - 1;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = qp_filter(s[c + 4], s[c + 3], s[c + 2], s[c + 1], s[c]);
            dst[c] = clip_u8_mc((v + 64) >> 7);
        }
        s += src_stride;
        dst += dst_stride;
    }
}

// (0, 0.25) 垂直 1/4
static void mc_luma_v1(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* r0 = src - src_stride * 2;
    const uint8_t* r1 = src - src_stride;
    const uint8_t* r2 = src;
    const uint8_t* r3 = src + src_stride;
    const uint8_t* r4 = src + src_stride * 2;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = qp_filter(r0[c], r1[c], r2[c], r3[c], r4[c]);
            dst[c] = clip_u8_mc((v + 64) >> 7);
        }
        r0 = r1; r1 = r2; r2 = r3; r3 = r4;
        r4 += src_stride;
        dst += dst_stride;
    }
}

// (0, 0.75) 垂直 1/4 (反向)
static void mc_luma_v3(int w, int h, const uint8_t* src, int src_stride,
                       uint8_t* dst, int dst_stride)
{
    const uint8_t* r0 = src - src_stride;
    const uint8_t* r1 = src;
    const uint8_t* r2 = src + src_stride;
    const uint8_t* r3 = src + src_stride * 2;
    const uint8_t* r4 = src + src_stride * 3;
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            int v = qp_filter(r4[c], r3[c], r2[c], r1[c], r0[c]);
            dst[c] = clip_u8_mc((v + 64) >> 7);
        }
        r0 = r1; r1 = r2; r2 = r3; r3 = r4;
        r4 += src_stride;
        dst += dst_stride;
    }
}

// (0.25, 0.5) 水平 1/4 + 垂直 1/2: 先算垂直 1/2 中间值, 再水平 1/4 滤波
static void mc_luma_h1v2(int w, int h, const uint8_t* src, int src_stride,
                         uint8_t* dst, int dst_stride)
{
    // 先算垂直 1/2 中间值 (h+5 行), 每行 w+4 个 (左偏移 2)
    // 缓冲: (h+5) * (w+4) <= 21 * 20 = 420 个 int16
    int16_t vbuf[21 * 20];
    int vw = w + 4;
    const uint8_t* r0 = src - 2 - src_stride;  // (x-2, y-1)
    const uint8_t* r1 = src - 2;                // (x-2, y)
    const uint8_t* r2 = src - 2 + src_stride;   // (x-2, y+1)
    const uint8_t* r3 = src - 2 + src_stride * 2; // (x-2, y+2)
    for (int r = 0; r < h + 3; r++)
    {
        for (int c = 0; c < vw; c++)
            vbuf[r * vw + c] = (int16_t)hp_filter(r0[c], r1[c], r2[c], r3[c]);
        r0 = r1; r1 = r2; r2 = r3;
        r3 += src_stride;
    }
    // 水平 1/4 滤波 (在中间值上), (sum + 512) >> 10 用 split 法
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            const int16_t* row = vbuf + i * vw + c;
            int v = qp_filter_i16_split(row[0], row[1], row[2], row[3], row[4]);
            dst[c] = clip_u8_mc(v);
        }
        dst += dst_stride;
    }
}

// (0.75, 0.5) 水平 1/4 反向 + 垂直 1/2
static void mc_luma_h3v2(int w, int h, const uint8_t* src, int src_stride,
                        uint8_t* dst, int dst_stride)
{
    int16_t vbuf[21 * 20];
    int vw = w + 4;
    const uint8_t* r0 = src - 1 - src_stride;
    const uint8_t* r1 = src - 1;
    const uint8_t* r2 = src - 1 + src_stride;
    const uint8_t* r3 = src - 1 + src_stride * 2;
    for (int r = 0; r < h + 3; r++)
    {
        for (int c = 0; c < vw; c++)
            vbuf[r * vw + c] = (int16_t)hp_filter(r0[c], r1[c], r2[c], r3[c]);
        r0 = r1; r1 = r2; r2 = r3;
        r3 += src_stride;
    }
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            const int16_t* row = vbuf + i * vw + c;
            int v = qp_filter_i16_split(row[4], row[3], row[2], row[1], row[0]);
            dst[c] = clip_u8_mc(v);
        }
        dst += dst_stride;
    }
}

// (0.5, 0.25) 水平 1/2 + 垂直 1/4: 先算水平 1/2 中间值, 再垂直 1/4
static void mc_luma_h2v1(int w, int h, const uint8_t* src, int src_stride,
                         uint8_t* dst, int dst_stride)
{
    // 先算水平 1/2 中间值: 需要 h+5 行, 每行 w 个
    int16_t hbuf[21 * 16];
    const uint8_t* s = src - 1 - src_stride * 2;
    for (int r = 0; r < h + 5; r++)
    {
        for (int c = 0; c < w; c++)
            hbuf[r * w + c] = (int16_t)hp_filter(s[c], s[c + 1], s[c + 2], s[c + 3]);
        s += src_stride;
    }
    // 垂直 1/4 滤波
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            const int16_t* col = hbuf + i * w + c;
            int v = qp_filter_i16_split(col[0], col[w], col[2 * w], col[3 * w], col[4 * w]);
            dst[c] = clip_u8_mc(v);
        }
        dst += dst_stride;
    }
}

// (0.5, 0.75) 水平 1/2 + 垂直 1/4 反向
static void mc_luma_h2v3(int w, int h, const uint8_t* src, int src_stride,
                         uint8_t* dst, int dst_stride)
{
    int16_t hbuf[21 * 16];
    const uint8_t* s = src - 1 - src_stride;
    for (int r = 0; r < h + 5; r++)
    {
        for (int c = 0; c < w; c++)
            hbuf[r * w + c] = (int16_t)hp_filter(s[c], s[c + 1], s[c + 2], s[c + 3]);
        s += src_stride;
    }
    for (int i = 0; i < h; i++)
    {
        for (int c = 0; c < w; c++)
        {
            const int16_t* col = hbuf + i * w + c;
            int v = qp_filter_i16_split(col[4 * w], col[3 * w], col[2 * w], col[w], col[0]);
            dst[c] = clip_u8_mc(v);
        }
        dst += dst_stride;
    }
}

//======================================================================================================================
// 亮度运动补偿入口
//======================================================================================================================
void mc_luma(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
             int mx, int my, int w, int h)
{
    // 分数部分: xFracL = mx & 3, yFracL = my & 3
    int xf = mx & 3;
    int yf = my & 3;
    int xy = (yf << 2) | xf;

    switch (xy)
    {
    case 0:  // (0, 0)
        mc_copy(dst, dst_stride, src, src_stride, w, h);
        break;
    case 1:  // (0.25, 0)
        mc_luma_h1(w, h, src, src_stride, dst, dst_stride);
        break;
    case 2:  // (0.5, 0)
        mc_luma_h2(w, h, src, src_stride, dst, dst_stride);
        break;
    case 3:  // (0.75, 0)
        mc_luma_h3(w, h, src, src_stride, dst, dst_stride);
        break;
    case 4:  // (0, 0.25)
        mc_luma_v1(w, h, src, src_stride, dst, dst_stride);
        break;
    case 5:  // (0.25, 0.25) - 用 e = (D*64 + j' + 64) >> 7
        mc_luma_q2q(w, h, src, src_stride, dst, dst_stride, src);
        break;
    case 6:  // (0.5, 0.25)
        mc_luma_h2v1(w, h, src, src_stride, dst, dst_stride);
        break;
    case 7:  // (0.75, 0.25) - 用 g = (E*64 + j' + 64) >> 7, src2 = src+1
        mc_luma_q2q(w, h, src, src_stride, dst, dst_stride, src + 1);
        break;
    case 8:  // (0, 0.5)
        mc_luma_v2(w, h, src, src_stride, dst, dst_stride);
        break;
    case 9:  // (0.25, 0.5)
        mc_luma_h1v2(w, h, src, src_stride, dst, dst_stride);
        break;
    case 10: // (0.5, 0.5)
        mc_luma_h2v2(w, h, src, src_stride, dst, dst_stride);
        break;
    case 11: // (0.75, 0.5)
        mc_luma_h3v2(w, h, src, src_stride, dst, dst_stride);
        break;
    case 12: // (0, 0.75)
        mc_luma_v3(w, h, src, src_stride, dst, dst_stride);
        break;
    case 13: // (0.25, 0.75) - 用 p = (H*64 + j' + 64) >> 7, src2 = src + src_stride
        mc_luma_q2q(w, h, src, src_stride, dst, dst_stride, src + src_stride);
        break;
    case 14: // (0.5, 0.75)
        mc_luma_h2v3(w, h, src, src_stride, dst, dst_stride);
        break;
    case 15: // (0.75, 0.75) - 用 r = (I*64 + j' + 64) >> 7, src2 = src + src_stride + 1
        mc_luma_q2q(w, h, src, src_stride, dst, dst_stride, src + src_stride + 1);
        break;
    default:
        mc_copy(dst, dst_stride, src, src_stride, w, h);
        break;
    }
}

//======================================================================================================================
// 色度运动补偿 (双线性插值)
//   dx = mx & 7, dy = my & 7
//   pred = Clip1(((8-dx)*(8-dy)*A + dx*(8-dy)*B + (8-dx)*dy*C + dx*dy*D + 32) >> 6)
//======================================================================================================================
void mc_chroma(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
               int mx, int my, int w, int h)
{
    int dx = mx & 7;
    int dy = my & 7;
    int w8 = 8 - dx;
    int h8 = 8 - dy;

    for (int i = 0; i < h; i++)
    {
        const uint8_t* row0 = src;
        const uint8_t* row1 = src + src_stride;
        for (int c = 0; c < w; c++)
        {
            int a = row0[c];
            int b = row0[c + 1];
            int cc = row1[c];
            int d = row1[c + 1];
            int v = w8 * h8 * a + dx * h8 * b + w8 * dy * cc + dx * dy * d;
            dst[c] = clip_u8_mc((v + 32) >> 6);
        }
        src += src_stride;
        dst += dst_stride;
    }
}

//======================================================================================================================
// 安全运动补偿 - 亮度 (带边缘扩展)
// mc_luma 滤波器余量: left=2, right=3, top=2, bottom=3
// 直接访问条件: 滤波器最远访问 int_x-2 / int_x+w+2 (垂直同理) 均在 padded
//   范围 [-MC_PAD, pic_w+MC_PAD-1] 内, 见函数内注释
// 超出范围时用最近边缘像素填充临时缓冲, 与解码器 MC_extend 一致
//======================================================================================================================
void mc_luma_safe(uint8_t* dst, int dst_stride,
                  const uint8_t* ref_pad, int ref_stride,
                  int int_x, int int_y, int mvx, int mvy,
                  int pic_w, int pic_h, int w, int h)
{
    int dx = mvx & 3;
    int dy = mvy & 3;

    // 直接访问范围: 滤波器余量 [left=2, right=3, top=2, bottom=3] 在 MC_PAD 内
    // MC_PAD=24: 6-tap 水平最左访问 int_x-2, 需 int_x-2 >= -MC_PAD,
    // 即 int_x >= -(MC_PAD-2) = -22; 垂直同理。
    // 注意不能用 MC_PAD-1: int_x=-23 时 int_x-2=-24, src 起始列 -1 会读到
    // 上一行行尾字节 (int_y=-23 时甚至越过缓冲区起始), 且该值与解码器
    // 边缘扩展语义不一致, 曾导致 B 帧 SIMD/CAE 码流分歧。
    if (int_x >= -(MC_PAD - 2) && int_x + w + 2 <= pic_w + (MC_PAD - 1) &&
        int_y >= -(MC_PAD - 2) && int_y + h + 2 <= pic_h + (MC_PAD - 1))
    {
        const uint8_t* src = ref_pad + (int_y + MC_PAD) * ref_stride + (int_x + MC_PAD);
        if (dx == 0 && dy == 0)
        {
            for (int j = 0; j < h; j++)
                memcpy(dst + j * dst_stride, src + j * ref_stride, w);
        }
        else
        {
            mc_luma(dst, dst_stride, src, ref_stride, dx, dy, w, h);
        }
    }
    else
    {
        // 边缘扩展: 复制参考块到临时缓冲, 越界位置用最近边缘像素填充
        const int ml = 2, mt = 2;
        int blk_w = w + 5;   // w + left(2) + right(3)
        int blk_h = h + 5;   // h + top(2) + bottom(3)
        uint8_t tmp[21 * 21]; // max: (16+5)*(16+5) = 441
        int tmp_stride = blk_w;

        for (int j = 0; j < blk_h; j++)
        {
            int sy = int_y - mt + j;
            if (sy < 0) sy = 0;
            if (sy > pic_h - 1) sy = pic_h - 1;
            const uint8_t* row = ref_pad + (sy + MC_PAD) * ref_stride;
            uint8_t* t = tmp + j * tmp_stride;
            for (int i = 0; i < blk_w; i++)
            {
                int sx = int_x - ml + i;
                if (sx < 0) sx = 0;
                if (sx > pic_w - 1) sx = pic_w - 1;
                t[i] = row[sx + MC_PAD];
            }
        }

        const uint8_t* src = tmp + mt * tmp_stride + ml;
        if (dx == 0 && dy == 0)
        {
            for (int j = 0; j < h; j++)
                memcpy(dst + j * dst_stride, src + j * tmp_stride, w);
        }
        else
        {
            mc_luma(dst, dst_stride, src, tmp_stride, dx, dy, w, h);
        }
    }
}

//======================================================================================================================
// 安全运动补偿 - 色度 (带边缘扩展)
// mc_chroma 双线性插值余量: right=1, bottom=1 (无 left/top 余量)
// 直接访问条件: int_x ∈ [-8, pic_w-w], int_y ∈ [-8, pic_h-h]
//======================================================================================================================
void mc_chroma_safe(uint8_t* dst, int dst_stride,
                    const uint8_t* ref_pad, int ref_stride,
                    int int_x, int int_y, int cmvx, int cmvy,
                    int pic_w, int pic_h, int w, int h)
{
    int dx = cmvx & 7;
    int dy = cmvy & 7;

    // 直接访问范围: 双线性插值需要 right=1, bottom=1 余量
    if (int_x >= -MC_PAD && int_x + w <= pic_w + MC_PAD - 1 &&
        int_y >= -MC_PAD && int_y + h <= pic_h + MC_PAD - 1)
    {
        const uint8_t* src = ref_pad + (int_y + MC_PAD) * ref_stride + (int_x + MC_PAD);
        if (dx == 0 && dy == 0)
        {
            for (int j = 0; j < h; j++)
                memcpy(dst + j * dst_stride, src + j * ref_stride, w);
        }
        else
        {
            mc_chroma(dst, dst_stride, src, ref_stride, dx, dy, w, h);
        }
    }
    else
    {
        // 边缘扩展
        const int ml = 0, mt = 0;
        int blk_w = w + 1;  // w + right(1)
        int blk_h = h + 1;  // h + bottom(1)
        uint8_t tmp[9 * 9]; // max: (8+1)*(8+1) = 81
        int tmp_stride = blk_w;

        for (int j = 0; j < blk_h; j++)
        {
            int sy = int_y - mt + j;
            if (sy < 0) sy = 0;
            if (sy > pic_h - 1) sy = pic_h - 1;
            const uint8_t* row = ref_pad + (sy + MC_PAD) * ref_stride;
            uint8_t* t = tmp + j * tmp_stride;
            for (int i = 0; i < blk_w; i++)
            {
                int sx = int_x - ml + i;
                if (sx < 0) sx = 0;
                if (sx > pic_w - 1) sx = pic_w - 1;
                t[i] = row[sx + MC_PAD];
            }
        }

        const uint8_t* src = tmp + mt * tmp_stride + ml;
        if (dx == 0 && dy == 0)
        {
            for (int j = 0; j < h; j++)
                memcpy(dst + j * dst_stride, src + j * tmp_stride, w);
        }
        else
        {
            mc_chroma(dst, dst_stride, src, tmp_stride, dx, dy, w, h);
        }
    }
}

//======================================================================================================================
// SAD 误差度量
//======================================================================================================================
int sad_8x8(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride)
{
    int sad = 0;
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8; j++)
            sad += ABS(a[j] - b[j]);
        a += a_stride;
        b += b_stride;
    }
    return sad;
}

int sad_16x16(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride)
{
    int sad = 0;
    for (int i = 0; i < 16; i++)
    {
        for (int j = 0; j < 16; j++)
            sad += ABS(a[j] - b[j]);
        a += a_stride;
        b += b_stride;
    }
    return sad;
}

int sad_generic(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride,
                int w, int h)
{
    // 纯 C 实现 (任意 w/h)
    int sad = 0;
    for (int i = 0; i < h; i++)
    {
        for (int j = 0; j < w; j++)
            sad += ABS(a[j] - b[j]);
        a += a_stride;
        b += b_stride;
    }
    return sad;
}

//======================================================================================================================
// SATD 误差度量 (8x8 Hadamard 变换)
//======================================================================================================================
static inline void hadamard_4x4(const int* src, int* dst)
{
    int t[16];
    // 水平变换
    for (int i = 0; i < 4; i++)
    {
        int a = src[i * 4 + 0];
        int b = src[i * 4 + 1];
        int c = src[i * 4 + 2];
        int d = src[i * 4 + 3];
        t[i * 4 + 0] = a + b + c + d;
        t[i * 4 + 1] = a + b - c - d;
        t[i * 4 + 2] = a - b + c - d;
        t[i * 4 + 3] = a - b - c + d;
    }
    // 垂直变换
    for (int j = 0; j < 4; j++)
    {
        int a = t[0 * 4 + j];
        int b = t[1 * 4 + j];
        int c = t[2 * 4 + j];
        int d = t[3 * 4 + j];
        dst[0 * 4 + j] = a + b + c + d;
        dst[1 * 4 + j] = a + b - c - d;
        dst[2 * 4 + j] = a - b + c - d;
        dst[3 * 4 + j] = a - b - c + d;
    }
}

int satd_8x8(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride)
{
    int diff[16];
    int trans[16];
    int satd = 0;
    // 把 8x8 分成 4 个 4x4 子块
    for (int blk_y = 0; blk_y < 8; blk_y += 4)
    {
        for (int blk_x = 0; blk_x < 8; blk_x += 4)
        {
            for (int i = 0; i < 4; i++)
            {
                for (int j = 0; j < 4; j++)
                    diff[i * 4 + j] = (int)a[(blk_y + i) * a_stride + blk_x + j] -
                                      (int)b[(blk_y + i) * b_stride + blk_x + j];
            }
            hadamard_4x4(diff, trans);
            for (int k = 0; k < 16; k++)
                satd += ABS(trans[k]);
        }
    }
    // SATD 通常除以 2 以匹配 SAD 的量级
    return satd >> 1;
}

int satd_16x16(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride)
{
    int satd = 0;
    // 把 16x16 分成 4 个 8x8 块
    for (int blk_y = 0; blk_y < 16; blk_y += 8)
    {
        for (int blk_x = 0; blk_x < 16; blk_x += 8)
            satd += satd_8x8(a + blk_y * a_stride + blk_x, a_stride,
                             b + blk_y * b_stride + blk_x, b_stride);
    }
    return satd;
}

//======================================================================================================================
// 内部辅助: 计算指定偏移处的 SAD, 带边界检查
//   返回 INT32_MAX 表示越界
//======================================================================================================================
static inline int sad_at(const uint8_t* src, int src_stride,
                         const uint8_t* ref, int ref_stride,
                         int mb_x, int mb_y, int dx, int dy,
                         int w, int h, int pic_w, int pic_h)
{
    int rx = mb_x + dx;
    int ry = mb_y + dy;
    if (rx < 0 || rx + w > pic_w || ry < 0 || ry + h > pic_h)
        return INT32_MAX;
    return sad_generic(src, src_stride, ref + ry * ref_stride + rx, ref_stride, w, h);
}

//======================================================================================================================
// 运动估计 - 整数像素搜索 (菱形搜索)
//   pred_mx, pred_my: MVP (1/4 像素单位), 搜索从此整数位置开始
//======================================================================================================================
void motion_search_integer(const uint8_t* src, int src_stride,
                           const uint8_t* ref, int ref_stride,
                           int mb_x, int mb_y, int w, int h,
                           int search_range,
                           int pic_w, int pic_h,
                           int pred_mx, int pred_my,
                           int* out_mx, int* out_my, int* out_cost)
{
    // 菱形搜索模式 (大菱形 8 点 + 小菱形 8 点)
    static const int diamond_large[8][2] = {
        { -2, 0 }, { 2, 0 }, { 0, -2 }, { 0, 2 },
        { -1, -1 }, { 1, -1 }, { -1, 1 }, { 1, 1 }
    };
    static const int diamond_small[8][2] = {
        { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 },
        { -1, -1 }, { 1, -1 }, { -1, 1 }, { 1, 1 }
    };

    // 初始搜索中心: MVP 整数像素位置 (MVP 为 1/4 像素单位, >>2 转整数像素)
    int best_x = pred_mx >> 2;
    int best_y = pred_my >> 2;
    int best_cost;

    // 计算起始点 SAD
    best_cost = sad_at(src, src_stride, ref, ref_stride,
                       mb_x, mb_y, best_x, best_y, w, h, pic_w, pic_h);
    if (best_cost == INT32_MAX)
    {
        // MVP 越界, 回退到 (0,0)
        best_x = 0; best_y = 0;
        const uint8_t* ref_ptr = ref + mb_y * ref_stride + mb_x;
        best_cost = sad_generic(src, src_stride, ref_ptr, ref_stride, w, h);
    }

    // Early termination: 起始点 SAD 已足够小 (每像素 < 2), 无需搜索
    if (best_cost < (w * h * 2))
    {
        *out_mx = best_x * 4;
        *out_my = best_y * 4;
        *out_cost = best_cost;
        return;
    }

    // 第一阶段: 大菱形搜索 (步长 2)
    int step = 2;
    int range = search_range;

    // ME-2: 预计算有效搜索边界 (等价于逐候选点的范围+图像边界检查, 输出一致)
    int cx_min = MAX(-range, -mb_x);
    int cx_max = MIN(range, pic_w - mb_x - w);
    int cy_min = MAX(-range, -mb_y);
    int cy_max = MIN(range, pic_h - mb_y - h);
    for (int iter = 0; iter < 64; iter++)
    {
        int prev_best_x = best_x;
        int prev_best_y = best_y;
        int found_better = 0;

        for (int k = 0; k < 8; k++)
        {
            int cx = best_x + diamond_large[k][0] * step;
            int cy = best_y + diamond_large[k][1] * step;
            // 限制搜索范围 + 图像边界 (预计算界, ME-2)
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }

        if (!found_better)
            break;
        // 防止在两点间振荡
        if (best_x == prev_best_x && best_y == prev_best_y)
            break;
    }

    // 第二阶段: 小菱形搜索 (步长 1)
    for (int iter = 0; iter < 16; iter++)
    {
        int prev_best_x = best_x;
        int prev_best_y = best_y;
        int found_better = 0;

        for (int k = 0; k < 8; k++)
        {
            int cx = best_x + diamond_small[k][0];
            int cy = best_y + diamond_small[k][1];
            // ME-2: 复用第一阶段预计算的有效边界 (范围+图像边界, 输出一致)
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }

        if (!found_better)
            break;
        if (best_x == prev_best_x && best_y == prev_best_y)
            break;
    }

    // 输出: 整数像素位置 * 4 = 1/4 像素单位
    *out_mx = best_x * 4;
    *out_my = best_y * 4;
    *out_cost = best_cost;
}

//======================================================================================================================
// 六边形搜索 (HEX)
//   x264 风格的大六边形搜索: 7 点模板, 迭代至收敛后做小菱形细化
//   模板: 中心 + 6 个六边形顶点 (步长 2)
//   pred_mx, pred_my: MVP (1/4 像素单位), 搜索从此整数位置开始
//======================================================================================================================
static void motion_search_hex(const uint8_t* src, int src_stride,
                              const uint8_t* ref, int ref_stride,
                              int mb_x, int mb_y, int w, int h,
                              int search_range, int pic_w, int pic_h,
                              int pred_mx, int pred_my,
                              int* out_mx, int* out_my, int* out_cost)
{
    // 大六边形模板 (步长 2, 6 个顶点)
    static const int hex_large[6][2] = {
        { 2, 0 }, { 1, 2 }, { -1, 2 }, { -2, 0 }, { -1, -2 }, { 1, -2 }
    };
    // 小菱形模板 (收敛后细化, 4 点)
    static const int diamond_small[4][2] = {
        { 0, 1 }, { 0, -1 }, { 1, 0 }, { -1, 0 }
    };

    // 初始搜索中心: MVP 整数像素位置
    int best_x = pred_mx >> 2;
    int best_y = pred_my >> 2;
    int best_cost = sad_at(src, src_stride, ref, ref_stride,
                           mb_x, mb_y, best_x, best_y, w, h, pic_w, pic_h);
    if (best_cost == INT32_MAX)
    {
        best_x = 0; best_y = 0;
        best_cost = sad_at(src, src_stride, ref, ref_stride,
                           mb_x, mb_y, 0, 0, w, h, pic_w, pic_h);
        if (best_cost == INT32_MAX) best_cost = 0;
    }

    // Early termination: 起始点 SAD 已足够小 (每像素 < 2), 无需搜索
    if (best_cost < (w * h * 2))
    {
        *out_mx = best_x * 4;
        *out_my = best_y * 4;
        *out_cost = best_cost;
        return;
    }

    // 第一阶段: 大六边形迭代
    // ME-2: 预计算有效搜索边界 (含图像边界, 与逐候选检查等价, 输出一致)
    int cx_min = MAX(-search_range, -mb_x);
    int cx_max = MIN(search_range, pic_w - mb_x - w);
    int cy_min = MAX(-search_range, -mb_y);
    int cy_max = MIN(search_range, pic_h - mb_y - h);
    for (int iter = 0; iter < 64; iter++)
    {
        int prev_x = best_x;
        int prev_y = best_y;
        int found_better = 0;

        for (int k = 0; k < 6; k++)
        {
            int cx = best_x + hex_large[k][0];
            int cy = best_y + hex_large[k][1];
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }

        if (!found_better)
            break;
        // 防止振荡
        if (best_x == prev_x && best_y == prev_y)
            break;
    }

    // 第二阶段: 小菱形细化 (收敛到整数最优)
    for (int iter = 0; iter < 4; iter++)
    {
        int found_better = 0;
        for (int k = 0; k < 4; k++)
        {
            int cx = best_x + diamond_small[k][0];
            int cy = best_y + diamond_small[k][1];
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }
        if (!found_better)
            break;
    }

    *out_mx = best_x * 4;
    *out_my = best_y * 4;
    *out_cost = best_cost;
}

//======================================================================================================================
// 非对称多级六边形搜索 (UMH)
//   x264 风格: 结合起始点预测 + 多级六边形 + 小范围全搜索
//   适用于高质量编码, 比 HEX 更精确但更慢
//   pred_mx, pred_my: MVP (1/4 像素单位), 搜索从此整数位置开始
//======================================================================================================================
static void motion_search_umh(const uint8_t* src, int src_stride,
                              const uint8_t* ref, int ref_stride,
                              int mb_x, int mb_y, int w, int h,
                              int search_range, int pic_w, int pic_h,
                              int pred_mx, int pred_my,
                              int* out_mx, int* out_my, int* out_cost)
{
    // 大六边形模板 (步长 2)
    static const int hex_large[6][2] = {
        { 2, 0 }, { 1, 2 }, { -1, 2 }, { -2, 0 }, { -1, -2 }, { 1, -2 }
    };
    // 小菱形模板
    static const int diamond_small[4][2] = {
        { 0, 1 }, { 0, -1 }, { 1, 0 }, { -1, 0 }
    };
    // 16 点大范围搜索模板 (用于粗搜索阶段)
    static const int large_pattern[16][2] = {
        { 0, 3 }, { 2, 3 }, { -2, 3 }, { 3, 2 }, { -3, 2 },
        { 3, 0 }, { -3, 0 }, { 3, -2 }, { -3, -2 },
        { 2, -3 }, { -2, -3 }, { 0, -3 },
        { 1, -1 }, { -1, -1 }, { 1, 1 }, { -1, 1 }
    };

    // 初始搜索中心: MVP 整数像素位置
    int best_x = pred_mx >> 2;
    int best_y = pred_my >> 2;
    int best_cost = sad_at(src, src_stride, ref, ref_stride,
                           mb_x, mb_y, best_x, best_y, w, h, pic_w, pic_h);
    if (best_cost == INT32_MAX)
    {
        best_x = 0; best_y = 0;
        best_cost = sad_at(src, src_stride, ref, ref_stride,
                           mb_x, mb_y, 0, 0, w, h, pic_w, pic_h);
        if (best_cost == INT32_MAX) best_cost = 0;
    }

    // Early termination: 起始点 SAD 已足够小 (每像素 < 2), 无需搜索
    if (best_cost < (w * h * 2))
    {
        *out_mx = best_x * 4;
        *out_my = best_y * 4;
        *out_cost = best_cost;
        return;
    }

    // 第一阶段: 大范围粗搜索 (16 点模板, 1~2 次迭代)
    // ME-2: 预计算有效搜索边界 (含图像边界, 与逐候选检查等价, 输出一致)
    int cx_min = MAX(-search_range, -mb_x);
    int cx_max = MIN(search_range, pic_w - mb_x - w);
    int cy_min = MAX(-search_range, -mb_y);
    int cy_max = MIN(search_range, pic_h - mb_y - h);
    // 使用较大步长快速定位大致区域
    for (int iter = 0; iter < 2; iter++)
    {
        int found_better = 0;
        for (int k = 0; k < 16; k++)
        {
            int cx = best_x + large_pattern[k][0];
            int cy = best_y + large_pattern[k][1];
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }
        if (!found_better)
            break;
    }

    // 第二阶段: 中等范围六边形搜索 (步长 2, 多次迭代)
    for (int iter = 0; iter < 32; iter++)
    {
        int prev_x = best_x;
        int prev_y = best_y;
        int found_better = 0;

        for (int k = 0; k < 6; k++)
        {
            int cx = best_x + hex_large[k][0];
            int cy = best_y + hex_large[k][1];
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }

        if (!found_better)
            break;
        if (best_x == prev_x && best_y == prev_y)
            break;
    }

    // 第三阶段: 小菱形细化
    for (int iter = 0; iter < 4; iter++)
    {
        int found_better = 0;
        for (int k = 0; k < 4; k++)
        {
            int cx = best_x + diamond_small[k][0];
            int cy = best_y + diamond_small[k][1];
            if (cx < cx_min || cx > cx_max || cy < cy_min || cy > cy_max)
                continue;

            const uint8_t* rp = ref + (mb_y + cy) * ref_stride + (mb_x + cx);
            int cost = sad_generic(src, src_stride, rp, ref_stride, w, h);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_x = cx;
                best_y = cy;
                found_better = 1;
            }
        }
        if (!found_better)
            break;
    }

    *out_mx = best_x * 4;
    *out_my = best_y * 4;
    *out_cost = best_cost;
}

//======================================================================================================================
// 运动估计 - 扩展接口 (根据 me_method 分发)
//   pred_mx, pred_my: MVP (1/4 像素单位), 搜索从此整数位置开始
//======================================================================================================================
void motion_search_integer_ex(const uint8_t* src, int src_stride,
                              const uint8_t* ref, int ref_stride,
                              int mb_x, int mb_y, int w, int h,
                              int search_range, int me_method,
                              int pic_w, int pic_h,
                              int pred_mx, int pred_my,
                              int* out_mx, int* out_my, int* out_cost)
{
    switch (me_method)
    {
        case 0:  // DIA
            motion_search_integer(src, src_stride, ref, ref_stride,
                                  mb_x, mb_y, w, h, search_range,
                                  pic_w, pic_h, pred_mx, pred_my,
                                  out_mx, out_my, out_cost);
            break;
        case 1:  // HEX
            motion_search_hex(src, src_stride, ref, ref_stride,
                              mb_x, mb_y, w, h, search_range,
                              pic_w, pic_h, pred_mx, pred_my,
                              out_mx, out_my, out_cost);
            break;
        case 2:  // UMH
            motion_search_umh(src, src_stride, ref, ref_stride,
                              mb_x, mb_y, w, h, search_range,
                              pic_w, pic_h, pred_mx, pred_my,
                              out_mx, out_my, out_cost);
            break;
        default:
            motion_search_hex(src, src_stride, ref, ref_stride,
                              mb_x, mb_y, w, h, search_range,
                              pic_w, pic_h, pred_mx, pred_my,
                              out_mx, out_my, out_cost);
            break;
    }

    // 零运动候选 (MV=(0,0)) 补充检查
    //   三种搜索都从 MVP 起步做贪心爬坡, 当 MVP 与真实运动相差很大时, 步长 ±2/±3 的
    //   模板可能在半途的局部极小停下 —— 该极小处的 SAD 仍很大, 于是模式决策会退到
    //   P_Skip, 而 P_Skip 的 MV 是中值预测 (与 MVP 同源, 同样错), 重建误差可达 65/px
    //   (整块被填成错误区域的平坦色)。实测 720p 第 24 帧出现连续 3 个宏块如此崩坏。
    //   静止块是最常见的真实运动之一, 只有一次 SAD 的代价即可保证不漏:
    //   MV=(0,0) 的 SAD 为 0 时, 搜索却因为爬坡困住而给出 8320 的代价。
    {
        int zc = sad_at(src, src_stride, ref, ref_stride,
                        mb_x, mb_y, 0, 0, w, h, pic_w, pic_h);
        if (zc < *out_cost)
        {
            *out_mx = 0;
            *out_my = 0;
            *out_cost = zc;
        }
    }
}
//======================================================================================================================
// 整帧半像素插值平面 (x264 式速度优化)
//   平面路径的位精确性依据: 各分数位置的 mc_luma 分支均先算 int16 中间值再组合,
//   平面提前算好同样的中间值, 逐像素复刻同一公式与舍入 (见 hpel_plane_pred 各 case)
//======================================================================================================================

// 整帧 hpel 平面计算 (公式与范围见 mc.h 注释)
// C 版行区间实现
static void hpel_ph_rows_c(const uint8_t* S, int pad_stride, int w, int hp_stride,
                           int16_t* PH, uint8_t* PH8, int y0, int y1)
{
    for (int y = y0; y < y1; y++)
    {
        const uint8_t* sr = S + y * pad_stride;
        int16_t* ph = PH + y * hp_stride;
        uint8_t* ph8 = PH8 + y * hp_stride;
        for (int x = 0; x <= w; x++)
        {
            int v = hp_filter(sr[x - 1], sr[x], sr[x + 1], sr[x + 2]);
            ph[x] = (int16_t)v;
            ph8[x] = clip_u8_mc((v + 4) >> 3);
        }
    }
}

static void hpel_pv_rows_c(const uint8_t* S, int pad_stride, int w, int hp_stride,
                           int16_t* PV, uint8_t* PV8, int y0, int y1)
{
    for (int y = y0; y < y1; y++)
    {
        const uint8_t* r0 = S + (y - 1) * pad_stride;
        const uint8_t* r1 = S + y * pad_stride;
        const uint8_t* r2 = S + (y + 1) * pad_stride;
        const uint8_t* r3 = S + (y + 2) * pad_stride;
        int16_t* pv = PV + y * hp_stride;
        uint8_t* pv8 = PV8 + y * hp_stride;
        for (int x = 0; x <= w; x++)
        {
            int v = hp_filter(r0[x], r1[x], r2[x], r3[x]);
            pv[x] = (int16_t)v;
            pv8[x] = clip_u8_mc((v + 4) >> 3);
        }
    }
}

static void hpel_pd_rows_c(const int16_t* PH, int w, int hp_stride,
                           int16_t* PD, uint8_t* PD8, int y0, int y1)
{
    for (int y = y0; y < y1; y++)
    {
        const int16_t* p0 = PH + (y - 1) * hp_stride;
        const int16_t* p1 = PH + y * hp_stride;
        const int16_t* p2 = PH + (y + 1) * hp_stride;
        const int16_t* p3 = PH + (y + 2) * hp_stride;
        int16_t* pd = PD + y * hp_stride;
        uint8_t* pd8 = PD8 + y * hp_stride;
        for (int x = 0; x <= w; x++)
        {
            int v = hp_filter(p0[x], p1[x], p2[x], p3[x]);
            pd[x] = (int16_t)v;
            pd8[x] = clip_u8_mc((v + 32) >> 6);
        }
    }
}

static void frame_hpel_compute_rows_c(const uint8_t* pad, int pad_stride, int w,
                                      int16_t* hp[3], uint8_t* hp8[3], int hp_stride,
                                      int stage, int y0, int y1)
{
    const uint8_t* S = pad + MC_PAD * pad_stride + MC_PAD;
    int16_t* PH = hp[0] + MC_PAD * hp_stride + MC_PAD;
    int16_t* PV = hp[1] + MC_PAD * hp_stride + MC_PAD;
    int16_t* PD = hp[2] + MC_PAD * hp_stride + MC_PAD;
    uint8_t* PH8 = hp8[0] + MC_PAD * hp_stride + MC_PAD;
    uint8_t* PV8 = hp8[1] + MC_PAD * hp_stride + MC_PAD;
    uint8_t* PD8 = hp8[2] + MC_PAD * hp_stride + MC_PAD;

    if (stage == 0)
        hpel_ph_rows_c(S, pad_stride, w, hp_stride, PH, PH8, y0, y1);
    else if (stage == 1)
        hpel_pv_rows_c(S, pad_stride, w, hp_stride, PV, PV8, y0, y1);
    else
        hpel_pd_rows_c(PH, w, hp_stride, PD, PD8, y0, y1);
}

static void frame_hpel_compute_c(const uint8_t* pad, int pad_stride, int w, int h,
                                 int16_t* hp[3], uint8_t* hp8[3], int hp_stride)
{
    frame_hpel_compute_rows_c(pad, pad_stride, w, hp, hp8, hp_stride, 0, -2, h + 3);
    frame_hpel_compute_rows_c(pad, pad_stride, w, hp, hp8, hp_stride, 1, 0, h + 1);
    frame_hpel_compute_rows_c(pad, pad_stride, w, hp, hp8, hp_stride, 2, 0, h + 1);
}

// 行区间 hpel 计算入口 (WPP 并行参考帧准备用)
void frame_hpel_compute_rows(const uint8_t* pad, int pad_stride, int w,
                             int16_t* hp[3], uint8_t* hp8[3], int hp_stride,
                             int stage, int y0, int y1)
{
    frame_hpel_compute_rows_c(pad, pad_stride, w, hp, hp8, hp_stride, stage, y0, y1);
}

// 整帧 hpel 平面计算入口 (纯 C 实现)
void frame_hpel_compute(const uint8_t* pad, int pad_stride, int w, int h,
                        int16_t* hp[3], uint8_t* hp8[3], int hp_stride)
{
    frame_hpel_compute_c(pad, pad_stride, w, h, hp, hp8, hp_stride);
}

//======================================================================================================================
// 参考帧准备的行区间切片 (WPP 多线程并行构建 pad/hpel 用)
//
// 每个 stage 处理参考帧准备流水线中一个可独立并行、无内部依赖的片段:
//   stage 0/1/2 : 亮度 U/V 三个平面的边界扩展, y 为"输出行"坐标
//                 (取值域 [-MC_PAD, pad_h + MC_PAD), 由源行 clamp(y,0,h-1) 生成,
//                  与原整帧实现的上下/左右边缘复制结果逐字节一致)
//   stage 3     : hpel 平面缓冲清零, y 为 hpel 缓冲行 [0, h + 2*MC_PAD)
//   stage 4/5/6 : hpel 的 PH / PV / PD 行 (亮度行坐标)
//                 PH 取值域 [-2, h+2], PV/PD 取值域 [0, h];
//                 PD 依赖同帧 stage 4 的 PH, 需在阶段屏障之后执行
//======================================================================
//======================================================================================================================
// hpel 缓冲边界清零
//
// 原实现分配后整缓冲 memset(0) (8.7MB/帧), 但 PH/PV/PD 计算会覆写其中绝大部分:
//   PH 写 行 [MC_PAD-2, MC_PAD+h+2] x 列 [MC_PAD, MC_PAD+w]  (整帧共 h+5 行 x w+1 列)
//   PV/PD 写 行 [MC_PAD, MC_PAD+h] 的同一列区间 (是 PH 行区间的子集)
// 只有下列单元不会被覆写, 只需精确清零这些 (约 0.1MB), 与整缓冲 memset 结果一致:
//   行 [0, MC_PAD-2) 与 [MC_PAD+h+3, h+2*MC_PAD) 的整行
//   行 [MC_PAD-2, MC_PAD+h+3) 的列 [0, MC_PAD) 与 [MC_PAD+w+1, stride)
//======================================================================
void mc_hpel_border_clear(enc_frame* ref)
{
    if (!ref->hpel[0] || !ref->hpel8[0])
        return;
    int stride = ref->hpel_stride;
    int rows = ref->height + 2 * MC_PAD;
    int w = ref->width;
    int top = MC_PAD - 2;                    // PH 首行
    int bot = MC_PAD + ref->height + 3;      // PH 末行 + 1
    if (top < 0) top = 0;
    if (bot > rows) bot = rows;
    int right_bytes = stride - MC_PAD - w - 1;
    if (right_bytes < 0) right_bytes = 0;

    for (int i = 0; i < 3; i++)
    {
        int16_t* p16 = ref->hpel[i];
        uint8_t* p8  = ref->hpel8[i];
        for (int y = 0; y < rows; y++)
        {
            if (y < top || y >= bot)
            {
                memset(p16 + (size_t)y * stride, 0, (size_t)stride * sizeof(int16_t));
                memset(p8  + (size_t)y * stride, 0, (size_t)stride);
            }
            else
            {
                memset(p16 + (size_t)y * stride, 0, (size_t)MC_PAD * sizeof(int16_t));
                memset(p8  + (size_t)y * stride, 0, (size_t)MC_PAD);
                if (right_bytes > 0)
                {
                    memset(p16 + (size_t)y * stride + MC_PAD + w + 1, 0,
                           (size_t)right_bytes * sizeof(int16_t));
                    memset(p8 + (size_t)y * stride + MC_PAD + w + 1, 0, (size_t)right_bytes);
                }
            }
        }
    }
}

void mc_ref_prep_rows(enc_frame* ref, int stage, int y0, int y1)
{
    if (!ref || y1 <= y0)
        return;

    if (stage <= 2)
    {
        int plane = stage;
        int w = (plane == 0) ? ref->width : (ref->width + 1) / 2;
        int h = (plane == 0) ? ref->height : ref->chroma_height;
        extend_plane_rows(ref->pad[plane], ref->pad_stride[plane],
                          ref->planes[plane], ref->strides[plane], w, h, y0, y1);
        return;
    }

    if (stage == 3)
    {
        int stride = ref->hpel_stride;
        for (int i = 0; i < 3; i++)
        {
            int16_t* p16 = ref->hpel[i];
            uint8_t* p8  = ref->hpel8[i];
            if (!p16 || !p8)
                return;
            memset(p16 + (size_t)y0 * stride, 0, (size_t)(y1 - y0) * stride * sizeof(int16_t));
            memset(p8  + (size_t)y0 * stride, 0, (size_t)(y1 - y0) * stride);
        }
        return;
    }

    if (!ref->hpel[0] || !ref->hpel8[0])
        return;
    frame_hpel_compute_rows(ref->pad[0], ref->pad_stride[0], ref->width,
                            ref->hpel, ref->hpel8, ref->hpel_stride,
                            stage - 4, y0, y1);
}

// 确保参考帧的整帧 hpel 平面已计算 (延迟: 仅整帧编码参考帧计算, 场编码不用)
void mc_hpel_prepare(enc_frame* ref, const uint8_t* pad_luma, int pad_stride)
{
    if (!ref || ref->hpel_ready)
        return;
    if (frame_alloc_hpel(ref, MC_PAD) != 0)
        return;  // 分配失败: hpel[0]==NULL, mc_hpel_get 返回空句柄, 回退逐块路径
    frame_hpel_compute(pad_luma, pad_stride, ref->width, ref->height,
                       ref->hpel, ref->hpel8, ref->hpel_stride);
    ref->hpel_ready = 1;
}

// 平面路径候选预测生成 (1/4 位置: 旧路径为 C 双趟链, 平面 1 趟胜出)
// 与 mc_luma 各分支逐位一致 (同一公式与输入区域, 舍入逐位置复刻):
//   (0.25,0.5) h1v2: PV 上水平 F2 split, 行 y0+i, 列 x0-2+c..x0+2+c  (mc_luma_h1v2)
//   (0.75,0.5) h3v2: PV 上水平 F2 反向, 列 x0-1+c..x0+3+c           (mc_luma_h3v2)
//   (0.5,0.25) h2v1: PH 上垂直 F2 split, 列 x0+c, 行 y0-2+i..y0+2+i (mc_luma_h2v1)
//   (0.5,0.75) h2v3: PH 上垂直 F2 反向, 行 y0+3+i..y0-1+i          (mc_luma_h2v3)
//   q2q 四个  : clip((PD[x0+c][y0+i] + 64 + 64*S') >> 7),            (mc_luma_q2q)
//               S' = S(x0+sx,y0+sy) 对应 (1,1)/(3,1)/(1,3)/(3,3)
// 其余位置返回 0: h1/h3/v1/v3 为整数 5 抽头 (不经平面), h2/v2/h2v2 直接从
// u8 平面 SAD (见 motion_search_fractional)。
static int hpel_plane_pred(const hpel_planes_t* hp,
                           int x0, int y0, int w, int h, int fx, int fy,
                           int pic_w, int pic_h,
                           const uint8_t* ref, int ref_stride,
                           uint8_t* dst, int dst_stride)
{
    // 紧边界检查: 候选边界检查 (x0+w+2 <= pic_w) 恰好放行 h3v2/h2v3 对图像外
    // 1 像素的访问 (h3v2 最右列 x0+w+2, h2v3 最底行 y0+h+2)。此时旧逐块路径读
    // planes[0] 的行末回绕/帧底填充值, 平面读的是 ref_pad 边缘复制值, 两者不同。
    // 为保持与旧路径位精确, 此类候选回退逐块路径 (仅极边缘块触发)。
    if (fx == 3 && fy == 2 && x0 + w + 2 > pic_w - 1)
        return 0;
    if (fx == 2 && fy == 3 && y0 + h + 2 > pic_h - 1)
        return 0;

    const int st = hp->stride;
    const int16_t* PV = hp->i16[1] + (MC_PAD + y0) * st + (MC_PAD + x0);
    const int16_t* PH = hp->i16[0] + (MC_PAD + y0) * st + (MC_PAD + x0);
    const int16_t* PD = hp->i16[2] + (MC_PAD + y0) * st + (MC_PAD + x0);

    switch ((fy << 2) | fx)
    {
    case 5:  // (0.25, 0.25) q2q: S' = S(x, y)
    case 7:  // (0.75, 0.25) q2q: S' = S(x+1, y)
    case 13: // (0.25, 0.75) q2q: S' = S(x, y+1)
    case 15: // (0.75, 0.75) q2q: S' = S(x+1, y+1)
    {
        const uint8_t* s2 = ref + (fy == 3) * ref_stride + (fx == 3);
        for (int i = 0; i < h; i++)
        {
            for (int c = 0; c < w; c++)
            {
                int v = PD[c] + 64 + s2[c] * 64;
                dst[c] = clip_u8_mc(v >> 7);
            }
            PD += st;
            s2 += ref_stride;
            dst += dst_stride;
        }
        return 1;
    }
    case 9:  // (0.25, 0.5) h1v2: PV 上水平 5 抽头 (split 法)
        for (int i = 0; i < h; i++)
        {
            for (int c = 0; c < w; c++)
                dst[c] = clip_u8_mc(qp_filter_i16_split(PV[c - 2], PV[c - 1], PV[c], PV[c + 1], PV[c + 2]));
            PV += st;
            dst += dst_stride;
        }
        return 1;
    case 11: // (0.75, 0.5) h3v2: PV 上水平 5 抽头反向
        for (int i = 0; i < h; i++)
        {
            for (int c = 0; c < w; c++)
                dst[c] = clip_u8_mc(qp_filter_i16_split(PV[c + 3], PV[c + 2], PV[c + 1], PV[c], PV[c - 1]));
            PV += st;
            dst += dst_stride;
        }
        return 1;
    case 6:  // (0.5, 0.25) h2v1: PH 上垂直 5 抽头 (split 法)
        for (int i = 0; i < h; i++)
        {
            for (int c = 0; c < w; c++)
            {
                const int16_t* col = PH + c;
                dst[c] = clip_u8_mc(qp_filter_i16_split(col[-2 * st], col[-st], col[0], col[st], col[2 * st]));
            }
            PH += st;
            dst += dst_stride;
        }
        return 1;
    case 14: // (0.5, 0.75) h2v3: PH 上垂直 5 抽头反向
        for (int i = 0; i < h; i++)
        {
            for (int c = 0; c < w; c++)
            {
                const int16_t* col = PH + c;
                dst[c] = clip_u8_mc(qp_filter_i16_split(col[3 * st], col[2 * st], col[st], col[0], col[-st]));
            }
            PH += st;
            dst += dst_stride;
        }
        return 1;
    default:
        return 0;
    }
}

//======================================================================================================================
void motion_search_fractional(const uint8_t* src, int src_stride,
                                          const uint8_t* ref, int ref_stride,
                                          int mb_x, int mb_y, int w, int h,
                                          int pic_w, int pic_h,
                                          hpel_planes_t hp,
                                          int* in_mx, int* in_my, int* in_cost)
{
    // 当前最佳整数位置
    int best_mx = *in_mx;
    int best_my = *in_my;
    int best_cost = *in_cost;

    // subme=0: 跳过全部亚像素细化, 直接用整数 MV (最快, 允许降质)
    if (g_mc_subme <= 0)
        return;

    // 近无损提前终止 (ME-1): 整数匹配已极佳 (平均绝对差 < 0.5/像素),
    // 亚像素细化增益可忽略, 跳过 16 次插值 + 16 次 SAD。保留整数 MV。
    if (best_cost < (w * h) / 4)
        return;

    // 记录整数代价, 供 1/4 早停判定 (1/2 搜索后比较增益)
    int int_cost = best_cost;

    // 临时缓冲区用于存储插值结果
    uint8_t pred[16 * 16];

    // 平面路径: hp.i16 非空时, h2/v2/h2v2 直接从 u8 平面 SAD (零插值),
    // 混合 1/4 位置从 int16 平面 1 趟生成 (旧路径为 C 双趟链)
    const int use_planes = (hp.i16 != NULL);
    const int hp_stride = hp.stride;

    // 第一阶段: 1/2 像素搜索 — 渐进式: 先轴向 4 候选, 有改善才补对角 4 候选
    // (平面路径下插值近零成本, 瓶颈是 SAD 本身, 候选数直接决定耗时)
    static const int half_positions[8][2] = {
        { 0, 2 }, { 0, -2 }, { 2, 0 }, { -2, 0 },
        { 2, 2 }, { 2, -2 }, { -2, 2 }, { -2, -2 }
    };
    for (int k = 0; k < 8; k++)
    {
        // 渐进门控: 轴向 4 候选 (k<4) 先搜; 轴向无改善则跳过对角 4 候选 (k>=4)
        if (k == 4 && best_cost >= int_cost)
            break;
        int cand_mx = best_mx + half_positions[k][0];
        int cand_my = best_my + half_positions[k][1];
        int cx = mb_x + (cand_mx >> 2);
        int cy = mb_y + (cand_my >> 2);
        int fx = cand_mx & 3;
        int fy = cand_my & 3;

        // 边界检查 (考虑滤波器抽头)
        if (cx < 2 || cx + w + 2 > pic_w || cy < 2 || cy + h + 2 > pic_h)
            continue;

        int cost;
        // 直接 SAD 仅限 (2,0)/(0,2)/(2,2) 三个位置。
        // 注意: MVP 感知整数搜索可返回非 4 倍数 MV, 半像素候选因此可能出现
        // 任意分数组合 (如 (2,0)+(2,-2) → (0,0) 整数拷贝), 其余位置必须回退。
        int plane_idx = -1;
        if (fx == 2 && fy == 0) plane_idx = 0;       // PH8
        else if (fx == 0 && fy == 2) plane_idx = 1;  // PV8
        else if (fx == 2 && fy == 2) plane_idx = 2;  // PD8
        if (use_planes && plane_idx >= 0)
        {
            // 直接从 u8 平面 SAD, 零插值
            const uint8_t* pp = hp.u8[plane_idx]
                              + (MC_PAD + cy) * hp_stride + (MC_PAD + cx);
            cost = sad_generic(src, src_stride, pp, hp_stride, w, h);
        }
        else
        {
            const uint8_t* rp = ref + cy * ref_stride + cx;
            if (!use_planes ||
                !hpel_plane_pred(&hp, cx, cy, w, h, fx, fy, pic_w, pic_h,
                                 rp, ref_stride, pred, w))
            {
                mc_luma_dispatch(pred, w, rp, ref_stride, fx, fy, w, h);
            }
            cost = sad_generic(src, src_stride, pred, w, w, h);
        }
        if (cost < best_cost)
        {
            best_cost = cost;
            best_mx = cand_mx;
            best_my = cand_my;
        }
    }

    // subme=1: 只做 1/2 像素搜索, 跳过 1/4 细化 (中等速度)
    if (g_mc_subme <= 1)
    {
        *in_mx = best_mx;
        *in_my = best_my;
        *in_cost = best_cost;
        return;
    }

    // 1/4 早停 (ME-QP): 1/2 搜索增益很小时, 1/4 细化收益可忽略, 跳过 8 次
    // 插值+SAD。阈值随 QP 缩放: QP 越高量化步长越大, 1/4 收敛的残差越容易
    // 被量化吞掉, 因此阈值放大 (QP28 = int_cost/16, QP44 = int_cost/4)。
    // 内容相关 (运动提速明显, 静态/边缘可能略降质), 由 g_mc_qpel_early_skip 开关。
    if (g_mc_qpel_early_skip)
    {
        int shift = 4 - ((s_me_qp - 28) >> 3);
        if (shift < 2) shift = 2;
        if (shift > 6) shift = 6;
        if (int_cost - best_cost < (int_cost >> shift))
        {
            *in_mx = best_mx;
            *in_my = best_my;
            *in_cost = best_cost;
            return;
        }
    }


    // 记录 1/4 相位起点代价 (供渐进门控)
    int cost_before_q = best_cost;

    // 第二阶段: 1/4 像素搜索 — 渐进式: 先轴向 4 候选, 有改善才补对角 4 候选
    static const int quarter_positions[8][2] = {
        { 0, 1 }, { 0, -1 }, { 1, 0 }, { -1, 0 },
        { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 }
    };
    for (int k = 0; k < 8; k++)
    {
        // 渐进门控: 轴向无改善则跳过对角
        if (k == 4 && best_cost >= cost_before_q)
            break;
        int cand_mx = best_mx + quarter_positions[k][0];
        int cand_my = best_my + quarter_positions[k][1];
        int cx = mb_x + (cand_mx >> 2);
        int cy = mb_y + (cand_my >> 2);
        int fx = cand_mx & 3;
        int fy = cand_my & 3;

        if (cx < 2 || cx + w + 2 > pic_w || cy < 2 || cy + h + 2 > pic_h)
            continue;

        int cost;
        if (use_planes && fx != 0 && fy != 0)
        {
            // 混合 4 位置 + q2q 4 位置: 平面 1 趟生成 (SSE4 内核)
            // (2,2) 等未覆盖位置由 hpel_plane_pred 返回 0 回退 mc_luma
            const uint8_t* rp = ref + cy * ref_stride + cx;
            int gen = hpel_plane_pred(&hp, cx, cy, w, h, fx, fy, pic_w, pic_h,
                                      rp, ref_stride, pred, w);
            if (!gen)
                mc_luma_dispatch(pred, w, rp, ref_stride, fx, fy, w, h);
            cost = sad_generic(src, src_stride, pred, w, w, h);
        }
        else
        {
            // h1/h3/v1/v3 (整数 5 抽头) 与 (0,0) 整数拷贝: 逐块路径
            const uint8_t* rp = ref + cy * ref_stride + cx;
            mc_luma_dispatch(pred, w, rp, ref_stride, fx, fy, w, h);
            cost = sad_generic(src, src_stride, pred, w, w, h);
        }
        if (cost < best_cost)
        {
            best_cost = cost;
            best_mx = cand_mx;
            best_my = cand_my;
        }
    }

    *in_mx = best_mx;
    *in_my = best_my;
    *in_cost = best_cost;
}

//======================================================================================================================
// 运动矢量预测 (标准第 9.4.6.2 节)
//======================================================================

// 对单个 MV 分量进行 BlockDistance 缩放
static inline int scale_mv(int mv, int bd_e, int bd_ref)
{
    if (bd_ref == 0) return mv;
    int abs_mv = (mv >= 0) ? mv : -mv;
    int scaled = ((abs_mv * bd_e * (512 / bd_ref) + 256) >> 9);
    return (mv >= 0) ? scaled : -scaled;
}

// 三数中值
static inline int median3(int a, int b, int c)
{
    int max_ab = (a > b) ? a : b;
    int min_ab = (a < b) ? a : b;
    if (c > max_ab) return max_ab;
    if (c < min_ab) return min_ab;
    return c;
}

mv_t predict_mv(const mv_t* mv_a, const mv_t* mv_b, const mv_t* mv_c, const mv_t* mv_d,
                int bd_a, int bd_b, int bd_c, int bd_d,
                int ref_a, int ref_b, int ref_c, int ref_d,
                int bd_e, int ref_e, int mb_type, int partition)
{
    mv_t mvp = { 0, 0 };

    // 处理不可用的相邻块 (参考索引为 -1 表示不可用)
    int ra_valid = (ref_a >= 0);
    int rb_valid = (ref_b >= 0);
    int rc_valid = (ref_c >= 0);

    // 如果 C 不可用, 用 D 替代
    if (!rc_valid)
    {
        mv_c = mv_d;
        bd_c = bd_d;
        ref_c = ref_d;
        rc_valid = (ref_c >= 0);
    }

    // 第一步: 只有一个块有效时直接用其 MV
    int valid_count = (int)ra_valid + (int)rb_valid + (int)rc_valid;
    if (valid_count == 1)
    {
        if (ra_valid) { mvp = *mv_a; return mvp; }
        if (rb_valid) { mvp = *mv_b; return mvp; }
        if (rc_valid) { mvp = *mv_c; return mvp; }
    }

    // 第二步: 16x8 / 8x16 分区预测
    if (mb_type == MB_TYPE_P_16x8 || mb_type == MB_TYPE_B_16x8)
    {
        if (partition == 0)
        { // 上块: 若 B 参考索引同 E, 用 mvB
            if (rb_valid && ref_b == ref_e) { mvp = *mv_b; return mvp; }
        }
        else
        { // 下块: 若 A 参考索引同 E, 用 mvA
            if (ra_valid && ref_a == ref_e) { mvp = *mv_a; return mvp; }
        }
    }
    else if (mb_type == MB_TYPE_P_8x16 || mb_type == MB_TYPE_B_8x16)
    {
        if (partition == 0)
        { // 左块: 若 A 参考索引同 E, 用 mvA
            if (ra_valid && ref_a == ref_e) { mvp = *mv_a; return mvp; }
        }
        else
        { // 右块: 若 C 参考索引同 E, 用 mvC
            if (rc_valid && ref_c == ref_e) { mvp = *mv_c; return mvp; }
        }
    }

    // 第三步: 对 MV 进行 BlockDistance 缩放
    mv_t mva_s = { 0, 0 }, mvb_s = { 0, 0 }, mvc_s = { 0, 0 };
    if (ra_valid)
    {
        mva_s.x = (int16_t)scale_mv(mv_a->x, bd_e, bd_a);
        mva_s.y = (int16_t)scale_mv(mv_a->y, bd_e, bd_a);
    }
    if (rb_valid)
    {
        mvb_s.x = (int16_t)scale_mv(mv_b->x, bd_e, bd_b);
        mvb_s.y = (int16_t)scale_mv(mv_b->y, bd_e, bd_b);
    }
    if (rc_valid)
    {
        mvc_s.x = (int16_t)scale_mv(mv_c->x, bd_e, bd_c);
        mvc_s.y = (int16_t)scale_mv(mv_c->y, bd_e, bd_c);
    }

    // 第四步: 中值预测
    // Dist(MV1, MV2) = |x1-x2| + |y1-y2|
    int vab = ABS(mva_s.x - mvb_s.x) + ABS(mva_s.y - mvb_s.y);
    int vbc = ABS(mvb_s.x - mvc_s.x) + ABS(mvb_s.y - mvc_s.y);
    int vca = ABS(mvc_s.x - mva_s.x) + ABS(mvc_s.y - mva_s.y);

    // FMV = Median(VAB, VBC, VCA)
    int fmv = median3(vab, vbc, vca);

    // 如果 FMV == VAB, 用 MVC
    // 否则如果 FMV == VBC, 用 MVA
    // 否则用 MVB
    if (fmv == vab)
        mvp = mvc_s;
    else if (fmv == vbc)
        mvp = mva_s;
    else
        mvp = mvb_s;

    return mvp;
}
