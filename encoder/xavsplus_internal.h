//======================================================================================================================
// xavsplus_internal.h - AVS+ Encoder internal types and structures
//======================================================================================================================
#ifndef XAVSPLUS_INTERNAL_H
#define XAVSPLUS_INTERNAL_H

#include <xavsplus.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

//======================================================================================================================
// Macros
#ifndef MAX
#define MAX(x, y)   ((x) > (y) ? (x) : (y))
#endif
#ifndef MIN
#define MIN(x, y)   ((x) < (y) ? (x) : (y))
#endif
#ifndef ABS
#define ABS(x)      ((x) < 0 ? -(x) : (x))
#endif

#define ROUND_UP(x, a)  (((x)+(a)-1) & ~((a)-1))

// MB dimensions
#define MB_SIZE        16
#define BLOCK_SIZE      8
#define MB_PIXELS      256     // 16*16
#define BLOCK_PIXELS    64     // 8*8

// Max coefficients per 8x8 block
#define MAX_COEFFS     64

// Max MBs per picture (level 4.6 limit ~ 36864)
#define MAX_MB_WIDTH    256
#define MAX_MB_HEIGHT   256

// Reference frame count
#define MAX_REFS        2       // AVS+ supports up to 2 reference frames

// Start code values
#define SC_SLICE_START     0x00    // 0x00~0xAF
#define SC_SEQ_START       0xB0
#define SC_SEQ_END         0xB1
#define SC_USER_DATA       0xB2
#define SC_I_PICTURE       0xB3
#define SC_EXTENSION       0xB5
#define SC_PB_PICTURE      0xB6
#define SC_VIDEO_EDIT      0xB7

// Macroblock type indices (standard table 54-57)
#define MB_TYPE_I_8x8      0
#define MB_TYPE_P_SKIP      0
#define MB_TYPE_P_16x16     1
#define MB_TYPE_P_16x8      2
#define MB_TYPE_P_8x16      3
#define MB_TYPE_P_8x8       4

// B 帧标准 mb_type_idx (码流中的编号, 0-24, 与解码器 g_BPredFlags 表对应)
// 0: B_Skip, 1: B_Direct, 2-4: B_16x16 (L0/L1/Sym),
// 5-22: B_16x8/B_8x16 (9种组合×2), 23: B_8x8, 24: I_8x8
#define B_MB_SKIP           0
#define B_MB_DIRECT         1
#define B_MB_16x16_L0       2    // PRED_FWD
#define B_MB_16x16_L1       3    // PRED_BCK
#define B_MB_16x16_SYM      4    // PRED_SYM
#define B_MB_16x8_BASE      5    // 5-13: B_16x8 (奇数为 16x8, 偶数为 8x16)
#define B_MB_8x16_BASE      6
#define B_MB_8x8            23
#define B_MB_I_8x8          24

// B 帧分区类型 (用于 predict_mv 分区预测逻辑, 与 P 帧分区共用相同值)
#define MB_TYPE_B_16x8      2
#define MB_TYPE_B_8x16      3

// B 帧预测方向标志 (与解码器 PRED_FWD/PRED_BCK/PRED_SYM 一致)
#define B_PRED_FWD          1    // 前向预测 (L0)
#define B_PRED_BCK          2    // 后向预测 (L1)
#define B_PRED_SYM          3    // 双向对称预测 (Sym)

// Intra prediction modes (standard table 59)
#define INTRA_LUMA_VERT      0
#define INTRA_LUMA_HOR       1
#define INTRA_LUMA_DC        2
#define INTRA_LUMA_DOWN_LEFT  3
#define INTRA_LUMA_DOWN_RIGHT 4

// Intra chroma prediction modes
#define INTRA_CHROMA_DC       0
#define INTRA_CHROMA_HOR      1
#define INTRA_CHROMA_VERT     2
#define INTRA_CHROMA_PLANE    3

// CBP bit positions: bits 0-3 = luma blocks 0-3, bit 4 = cb, bit 5 = cr
#define CBP_LUMA(cbp)         ((cbp) & 0x0F)
#define CBP_CB(cbp)           (((cbp) >> 4) & 1)
#define CBP_CR(cbp)           (((cbp) >> 5) & 1)

//======================================================================================================================
// Motion vector
typedef struct { int16_t x; int16_t y; } mv_t;

//======================================================================================================================
// 整帧半像素插值平面组句柄 (定义于 mc.h 注释, x264 式分数像素搜索加速)
//   i16==NULL 表示平面不可用, 分数搜索回退逐块插值路径
typedef struct hpel_planes
{
    const int16_t* const* i16;   // PH/PV/PD 未 clip 中间值平面 (混合 1/4 位置用)
    const uint8_t* const* u8;    // PH8/PV8/PD8 clip 平面 (h2/v2/h2v2 直接 SAD)
    int stride;                  // 平面行步长 (= pic_w + 2*MC_PAD)
} hpel_planes_t;

// Macroblock position info
typedef struct
{
    int mb_x;
    int mb_y;
    int mb_index;
    int qp;
    int pic_type;
} mb_pos_info;


//======================================================================================================================
// Forward declarations
struct xavsplus_encoder;
struct enc_frame;
struct mb_info;

//======================================================================================================================
// Sequence header (mirror of decoder's avs_seq_hdr)
typedef struct
{
    uint8_t  profile;
    uint8_t  level;
    uint8_t  progressive_seq;
    uint8_t  chroma_format;
    uint16_t width;
    uint16_t height;
    uint8_t  sample_precision;
    uint8_t  aspect_ratio;
    uint8_t  frame_rate_code;
    uint8_t  low_delay;
    uint32_t bitrate;
    uint32_t bbv_buffer_size;
} avs_seq_hdr;

//======================================================================================================================
// Picture header (mirror of decoder's avs_pic_hdr)
typedef struct
{
    uint32_t bbv_delay;
    uint32_t time_code;
    uint8_t  time_code_flag;
    uint8_t  pic_type;          // 0=I, 1=P, 2=B
    uint8_t  pic_distance;
    uint16_t bbv_check_times;
    uint8_t  progressive_frame;
    uint8_t  picture_structure;
    uint8_t  top_field_first;
    uint8_t  repeat_first_field;
    uint8_t  fixed_pic_qp;
    uint8_t  pic_qp;
    uint8_t  pic_ref_flag;
    uint8_t  no_fwd_ref_flag;
    uint8_t  pb_field_enhanced_flag;
    uint8_t  skip_mode_flag;
    uint8_t  loop_filter_disable;
    uint8_t  loop_filter_param_flag;
    int8_t   alpha_c_offset;
    int8_t   beta_offset;
    uint8_t  weight_quant_flag;
    uint8_t  chroma_quant_param_disable;
    int8_t   chroma_quant_delta_cb;
    int8_t   chroma_quant_delta_cr;
    uint8_t  weight_quant_index;
    uint8_t  weight_quant_model;
    int8_t   weight_quant_param_delta[8];
    uint8_t  advanced_pred_mode_disable; // field coding: advanced prediction mode disable
    uint8_t  aec_enable;
} avs_pic_hdr;

//======================================================================================================================
// Macroblock context for encoding (mirror of decoder's mb_context)
typedef struct
{
    int8_t   ip_mode[2];          // intra pred modes (cur_mb: [0]=bottom-left [1]=bottom-right; left_mb: [0]=top-right [1]=bottom-right)
    int8_t   avail;               // neighbor availability flags
    uint8_t  c_ip_flag;           // chroma intra pred flag
    uint8_t  skip_flag;
    uint8_t  cbp;                 // coded block pattern (6 bits)
    uint8_t  not_bd8x8[2];        // B_Direct 8x8 block flag (与解码器一致)
    int8_t   left_qp;
    int8_t   top_qp;
    int8_t   cur_qp;
    int8_t   ref_idxs[2][4];      // reference indices [fwd/bwd][partition]
    mv_t     mvs[2][4];           // motion vectors [fwd/bwd][partition]
} mb_context;

//======================================================================================================================
// Encoded frame (定义在 common/frame.h 中, 此处引入)
//======================================================================================================================
#include "common/frame.h"

//======================================================================================================================
// Macroblock info during encoding
typedef struct mb_info
{
    int      mb_x;
    int      mb_y;
    int      mb_index;

    int      mb_type;             // MB type index
    int      pic_type;            // I/P/B
    int      b_mb_type;           // B 帧标准 mb_type_idx (0-24, 仅 B 帧使用)
    int      b_pred_flag;         // B 帧预测方向 (B_PRED_FWD/B_PRED_BCK/B_PRED_SYM, 仅 B 帧使用)
    int      b_pred_flags[4];     // B_16x8/B_8x16 每分区预测方向 (B_PRED_FWD/B_PRED_BCK/B_PRED_SYM); B_8x8 使用 [0-3]

    // Intra
    int      intra_luma_mode[4];  // per 8x8 block
    int      intra_chroma_mode;

    // Inter
    mv_t     mvs[2][4];          // [fwd/bwd][partition] (max 4 for P8x8)
    int      ref_idx[2][4];      // reference indices
    int      skip_run;           // skip run for P/B

    // Residual
    int      cbp;                // coded block pattern
    int      qp;                 // current QP
    int      qp_delta;           // QP delta from prediction

    // Weighted prediction
    uint8_t  wp_flag;            // per-MB 加权预测标志 (0=不启用, 1=启用)

    // Coefficients (after forward DCT + quantization)
    int16_t  luma_coeff[4][64];  // 4 luma 8x8 blocks
    int16_t  cb_coeff[64];       // chroma Cb block
    int16_t  cr_coeff[64];       // chroma Cr block

    // RD cost
    int64_t  rd_cost;
    int      satd;
} mb_info;

//======================================================================================================================
// DSP function pointers (for SIMD dispatch, modeled after decoder's dsp_funcs)
typedef struct dsp_funcs dsp_funcs_t;

//======================================================================================================================
// Encoder context
typedef struct xavsplus_encoder
{
    xavsplus_param   param;
    avs_seq_hdr      seq_hdr;
    avs_pic_hdr      pic_hdr;

    int              mb_width;
    int              mb_height;
    int              mb_count;
    int              frame_count;
    int              poc;

    // Frame management
    enc_frame*       curr_frame;
    enc_frame*       ref_frames[2];   // reference frames for P/B
    int              ref_count;

    // Working buffers
    mb_info*         mb_array;        // all macroblocks in current frame
    mb_context*      mb_top_line;     // top MB row contexts
    mb_context*      mb_cur_line;     // current MB row contexts

    // Bitstream output buffer
    uint8_t*         bitstream_buf;
    int              bitstream_len;
    int              bitstream_cap;

    // Search buffers
    uint8_t*         mc_buffer;       // motion compensation buffer

    // Rate control state
    void*            rc;              // rate control context

    // Weighted prediction (slice-level)
    uint8_t  slice_wp_flag;      // 条带级加权预测开关
    uint8_t  mb_wp_flag;         // 宏块级加权预测控制 (0=所有MB统一, 1=每MB独立)
    uint8_t  wp_luma_scale[4];   // 亮度缩放参数 (每参考帧一组)
    int8_t   wp_luma_delta[4];   // 亮度平移参数
    uint8_t  wp_chroma_scale[4]; // 色度缩放参数
    int8_t   wp_chroma_delta[4]; // 色度平移参数

    // Statistics
    int64_t        total_bits;
    int            i_frame_count;
    int            p_frame_count;
    int            b_frame_count;
} xavsplus_encoder_t;

//======================================================================================================================
// DSP function pointers (for SIMD dispatch, modeled after decoder's dsp_funcs)
struct dsp_funcs
{
    // DCT: 正变换输出 int32 未缩放系数, 反变换与解码器一致
    void (*fdct_8x8)(int32_t* dct, const int16_t* residual, int res_stride);
    void (*idct_8x8_add)(uint8_t* dst, int dst_stride, const int16_t* block);
    void (*sub_block_8x8)(int16_t* residual, int res_stride,
                          const uint8_t* src, int src_stride,
                          const uint8_t* pred, int pred_stride);

    // Quantization: 输入 int32 DCT系数, 输出 int16 量化电平; 反量化输入int16输出int16
    void (*quant_8x8)(int16_t* level, const int32_t* dct, int qp, const uint8_t* wqm, int is_intra);
    void (*dequant_8x8)(int16_t* coeff, const int16_t* level, int qp, const uint8_t* wqm);

    // Intra prediction (单函数分发, mode 作为参数)
    void (*intra_pred_luma)(uint8_t* dst, int dst_stride, int mode,
                           const uint8_t* left, const uint8_t* top,
                           uint8_t top_left, const uint8_t* top_right,
                           const uint8_t* left_down, int avail);
    void (*intra_pred_chroma)(uint8_t* dst, int dst_stride, int mode,
                              const uint8_t* left, const uint8_t* top,
                              uint8_t top_left, const uint8_t* top_right,
                              const uint8_t* left_down, int avail);
    void (*get_intra_refs_luma)(uint8_t* left, uint8_t* top, uint8_t* top_left,
                                uint8_t* top_right, uint8_t* left_down, int* avail,
                                const uint8_t* recon, int recon_stride,
                                int mb_x, int mb_y, int blk_idx, int mb_width,
                                int top_avail);

    // Motion compensation (单函数分发, w/h 作为参数)
    void (*mc_luma)(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
                    int mx, int my, int w, int h);
    void (*mc_chroma)(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
                      int mx, int my, int w, int h);
    void (*mc_copy)(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
                    int w, int h);
    void (*pixel_avg)(uint8_t* dst, int dst_stride,
                      const uint8_t* src1, int src1_stride,
                      const uint8_t* src2, int src2_stride, int w, int h);
    // MC safe variants (带边界扩展, 编码器宏块重建热路径)
    void (*mc_luma_safe)(uint8_t* dst, int dst_stride,
                         const uint8_t* ref_pad, int ref_stride,
                         int int_x, int int_y, int mvx, int mvy,
                         int pic_w, int pic_h, int w, int h);
    void (*mc_chroma_safe)(uint8_t* dst, int dst_stride,
                           const uint8_t* ref_pad, int ref_stride,
                           int int_x, int int_y, int cmvx, int cmvy,
                           int pic_w, int pic_h, int w, int h);

    // Loop filter (逐边界像素级函数, 与解码器 dsp_funcs 一致)
    void (*lf_luma_ver_bs2)(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
    void (*lf_chroma_ver_bs2)(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
    void (*lf_luma_hor_bs2)(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
    void (*lf_chroma_hor_bs2)(uint8_t* data, int pitch, int16_t alpha, int16_t beta);
    void (*lf_luma_ver_bs1)(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc);
    void (*lf_chroma_ver_bs1)(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2]);
    void (*lf_luma_hor_bs1)(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc);
    void (*lf_chroma_hor_bs1)(uint8_t* data, int pitch, int16_t alpha, int16_t beta, int16_t tc[2]);
    // 整平面入口 (保留用于未来整帧级分发)
    void (*loop_filter)(uint8_t* plane, int stride, int width, int height,
                        int qp, int alpha_offset, int beta_offset);

    // Weighted prediction (加权预测, 从解码器移植)
    void (*weight_pred_16xN)(uint8_t* dst, int pitch, int scale, int delta, int N);
    void (*weight_pred_8xN)(uint8_t* dst, int pitch, int scale, int delta, int N);
    void (*weight_pred_4xN)(uint8_t* dst, int pitch, int scale, int delta, int N);

    // SAD/SATD for motion estimation
    int  (*sad_8x8)(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
    int  (*sad_16x16)(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
    int  (*sad_generic)(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride,
                        int w, int h);
    int  (*satd_8x8)(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
    int  (*satd_16x16)(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);

    // Motion estimation
    void (*motion_search_integer)(const uint8_t* src, int src_stride,
                                  const uint8_t* ref, int ref_stride,
                                  int mb_x, int mb_y, int w, int h,
                                  int search_range, int pic_w, int pic_h,
                                  int pred_mx, int pred_my,
                                  int* out_mx, int* out_my, int* out_cost);
    void (*motion_search_integer_ex)(const uint8_t* src, int src_stride,
                                     const uint8_t* ref, int ref_stride,
                                     int mb_x, int mb_y, int w, int h,
                                     int search_range, int me_method,
                                     int pic_w, int pic_h,
                                     int pred_mx, int pred_my,
                                     int* out_mx, int* out_my, int* out_cost);
    void (*motion_search_fractional)(const uint8_t* src, int src_stride,
                                     const uint8_t* ref, int ref_stride,
                                     int mb_x, int mb_y, int w, int h,
                                     int pic_w, int pic_h,
                                     hpel_planes_t hp,
                                     int* in_mx, int* in_my, int* in_cost);
    int  me_method;     // ME 算法选择 (0=DIA, 1=HEX, 2=UMH)
    int  subme;         // 亚像素细化级别: 0=无, 1=1/2像素, 2=1/2+1/4像素
    int  rdo_mode;      // RDO 模式 (0=禁用, 1=帧内, 2=帧内+帧间)
    double psy_rd_strength;  // psy-RD 强度 (0.0=禁用, 心理视觉 RDO)
    mv_t (*predict_mv)(const mv_t* mv_a, const mv_t* mv_b, const mv_t* mv_c, const mv_t* mv_d,
                       int bd_a, int bd_b, int bd_c, int bd_d,
                       int ref_a, int ref_b, int ref_c, int ref_d,
                       int bd_e, int ref_e, int mb_type, int partition);
};

//======================================================================================================================
// External references to standard tables (defined in tables.c)
extern const int32_t  g_dequant_scale[64];
extern const uint8_t  g_dequant_shift[64];
extern const uint8_t  g_chroma_qp[80];
extern const uint8_t  g_inv_scan[128];
extern const uint8_t  g_wq_param[4][8];
extern const int16_t  g_tmatrix[64];
extern const int8_t   g_intra_pred_mode_tab[6][8];
extern const uint8_t  g_alpha_tab[80];
extern const uint8_t  g_beta_tab[80];
extern const uint8_t  g_tc_tab[80];
extern const int16_t  g_lg_pmps_add[4];

// VLC encoding tables (from standard appendix D)
extern const uint8_t  g_cbp_intra_code[64];    // CBP -> CodeNum for intra
extern const uint8_t  g_cbp_inter_code[64];    // CBP -> CodeNum for inter

//======================================================================================================================
// Utility functions
static inline int clip3(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int clip255(int v)
{
    if (v < 0) return 0;
    if (v > 255) return 255;
    return v;
}

#endif // XAVSPLUS_INTERNAL_H