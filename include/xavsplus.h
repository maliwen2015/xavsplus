//======================================================================================================================
// xavsplus.h - AVS+ Video Encoder Public API
// Modeled after x264's architecture, implementing GB/T 20090.16-2016 (AVS+ Broadcasting Profile)
//======================================================================================================================
#ifndef XAVSPLUS_H
#define XAVSPLUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// Version
#define XAVSPLUS_VERSION_MAJOR  0
#define XAVSPLUS_VERSION_MINOR  1
#define XAVSPLUS_VERSION_BUILD  0
#define XAVSPLUS_VERSION_STR    "0.1.0"

//======================================================================================================================
// Profile / Level constants (from standard appendix B)
#define AVS_PROFILE_BROADCASTING  0x48

#define AVS_LEVEL_1_0  0x10
#define AVS_LEVEL_1_2  0x12
#define AVS_LEVEL_1_4  0x14
#define AVS_LEVEL_2_0  0x20
#define AVS_LEVEL_2_2  0x22
#define AVS_LEVEL_2_6  0x2A
#define AVS_LEVEL_4_0  0x40
#define AVS_LEVEL_4_1  0x41
#define AVS_LEVEL_4_2  0x42
#define AVS_LEVEL_4_4  0x44
#define AVS_LEVEL_4_6  0x46

//======================================================================================================================
// Picture type constants
#define AVS_PIC_TYPE_I  0
#define AVS_PIC_TYPE_P  1
#define AVS_PIC_TYPE_B  2

//======================================================================================================================
// Chroma format (与解码器/标准一致: 4:2:0 = 1)
#define AVS_CHROMA_420  1
#define AVS_CHROMA_422  2

//======================================================================================================================
// Encoder parameters
struct xavsplus_param
{
    //--- input parameters ---
    int      width;                 // picture width in pixels
    int      height;                // picture height in pixels
    int      chroma_format;         // 1=4:2:0, 2=4:2:2
    int      bit_depth;             // sample precision (8 only for now)
    int      profile;               // 0x48 for broadcasting
    int      level;                 // level id
    int      frame_rate_num;        // frame rate numerator
    int      frame_rate_den;        // frame rate denominator
    int      aspect_ratio;          // aspect ratio code
    int      progressive_seq;       // progressive sequence flag
    int      low_delay;             // low delay mode

    //--- encoding parameters ---
    int      keyint;                // max I-frame interval (GOP size)
    int      bframes;               // max consecutive B-frames
    int      b_adaptive;            // adaptive B-frame placement
    int      qp;                   // base quantization parameter (0-63)
    int      fixed_qp;             // use fixed QP (no rate control)
    int      aec_enable;            // 1=use AEC, 0=use VLC
    int      weight_quant_enable;   // enable weighted quantization
    int      loop_filter_disable;   // disable loop filter
    int      alpha_c_offset;        // loop filter alpha offset (-8~8)
    int      beta_offset;           // loop filter beta offset (-8~8)
    int      threads;               // number of encoding threads (1=single)
    int      verbose;               // verbosity level (0=silent)
    int      field_coding;          // 0=frame coding (default), 1=field coding
    int      top_field_first;       // field order: 1=top field first (default), 0=bottom first
    int      slice_rows;            // 场编码每条带的宏块行数 (0=自动, >0=固定)

    //--- rate control ---
    int      rc_method;             // 0=CBR, 1=VBR, 2=CQP, 3=CRF
    int      bitrate;               // target bitrate in kbps (for CBR/VBR)
    int      max_bitrate;           // max bitrate in kbps
    int      vbv_buffer_size;       // VBV buffer size in kbps
    int      qp_min;                // minimum QP
    int      qp_max;                // maximum QP
    int      qp_step;               // max QP step between frames
    int      lookahead_size;        // 预读帧数 (0=禁用, 默认0)
    int      crf;                   // CRF 值 (0-51, 默认 23, 仅 rc_method=3 时生效)
    int      crf_max;               // CRF+VBV: QP 上限 (0=禁用, 5-51 启用 VBV 约束)

    //--- motion estimation ---
    int      me_method;             // 0=DIA, 1=HEX, 2=UMH (默认 1=HEX)
    int      me_range;              // 搜索范围 (默认 32, 整数像素单边)
    int      subme;                 // 亚像素细化级别: 0=无, 1=1/2像素, 2=1/2+1/4像素 (默认 2)
    int      qpel_early_skip;      // 1/4 早停: 1=1/2增益小于阈值时跳过1/4细化 (内容相关, 默认 0)
    int      fast_skip;            // QP 自适应早跳过: 0=关闭(默认), 1~3=递增激进
                                   // 残差已接近零时直接定案 P_Skip, 跳过分区搜索;
                                   // 阈值随 QP 增大 -> 高 QP 命中率高 (高 QP 变快), 但改变编码决策
    int      sub_partition_disable; // 1=禁用 P 帧子分区搜索 (16x8/8x16/8x8), 帧间限 16x16
                                   // 快速档速度优化 (x264 ultrafast 语义), 默认 0=全分区

    //--- adaptive quantization ---
    int      aq_mode;               // 0=禁用, 1=方差模式 (默认 0)
    double   aq_strength;           // AQ 强度 (0.0-1.0, 默认 0.5)

    //--- rate-distortion optimization ---
    int      rdo_mode;              // 0=禁用(仅SATD), 1=帧内RDO, 2=帧内+帧间RDO (默认 1)
    double   psy_rd_strength;       // psy-RD 强度 (0.0=禁用, 默认 0.0, 推荐 0.4-1.0)

    //--- MB-tree ---
    int      mbtree_enable;         // 0=禁用, 1=启用 (默认 0, 需 lookahead_size > 0)
    double   mbtree_strength;       // MB-tree 强度 (0.0-2.0, 默认 1.0)

    //--- scenecut ---
    int      scenecut_enable;       // 0=禁用, 1=启用 (默认 1)
    double   scenecut_threshold;    // 场景切换阈值, 平均 SAD/像素 (默认 40.0)

    //--- trellis quantization ---
    int      trellis_enable;        // 0=禁用, 1=启用 (默认 0)

    //--- weighted prediction ---
    int      weight_pred_enable;    // 0=禁用 (默认), 1=启用加权预测

    //--- weighted quantization (AVS+ 广播档, 需要 profile>=0x48) ---
    // weight_quant_enable 在上方基础参数区定义 (line 72); 此处补充矩阵选择参数
    int      weight_quant_index;    // wqP 参数表索引 0~2 (0=Default, 1=Base1, 2=Base2), 默认 1
    int      weight_quant_model;    // WQ 模型公式 0~2, 默认 0

    //--- 2-pass VBR ---
    int      pass;                  // 0=单遍 (默认), 1=第一遍 (记录 stats), 2=第二遍 (使用 stats)
    char     stats_file[512];       // 2-pass stats 文件路径
};
typedef struct xavsplus_param xavsplus_param;

//======================================================================================================================
// Input picture
struct xavsplus_picture
{
    uint8_t* planes[3];             // Y, U, V planes
    int      strides[3];            // stride for each plane
    int      width;                 // picture width
    int      height;                // picture height
    int      pic_type;              // requested picture type (or -1 for auto)
    int64_t  pts;                   // presentation timestamp
    int64_t  dts;                   // decoding timestamp
    void*    opaque;                 // user data
};
typedef struct xavsplus_picture xavsplus_picture;

//======================================================================================================================
// Output NAL/packet
struct xavsplus_packet
{
    uint8_t* data;                  // encoded bitstream data
    int      len;                   // data length in bytes
    int64_t  pts;                   // presentation timestamp
    int64_t  dts;                   // decoding timestamp
    int      pic_type;              // picture type (I/P/B)
    int      keyframe;              // 1 if keyframe
    void*    opaque;                // user data (owned by encoder)
};
typedef struct xavsplus_packet xavsplus_packet;

//======================================================================================================================
// Export macro
#ifdef XAVSPLUS_SHARED
#ifdef XAVSPLUS_IMPL
#define XAVSPLUS_EXPORT __attribute__((visibility("default")))
#else
#define XAVSPLUS_EXPORT __attribute__((visibility("default")))
#endif
#else
#define XAVSPLUS_EXPORT
#endif

//======================================================================================================================
// API functions (modeled after x264)

// Validate and fill default parameter values; returns 0 on success, -1 on error
XAVSPLUS_EXPORT int xavsplus_param_default(xavsplus_param* param);

// Fill defaults then apply a speed/quality preset (x264-style).
// preset: "ultrafast"..."placebo". Returns 0 on success, -1 on unknown preset.
// Explicit params set after this call override the preset values.
// Note: "slow" and slower also set aec_enable = 1 (entropy coding AEC, ~17-24% lower
// bitrate at the same QP). Since the AEC flag only exists in the broadcasting profile,
// the encoder raises profile to 0x48 at open, which plain cavs decoders may reject.
// Set aec_enable = 0 after this call to keep profile 0x20 for compatibility.
XAVSPLUS_EXPORT int xavsplus_param_default_preset(xavsplus_param* param, const char* preset);

// Validate parameter profile and level; returns 0 on success
XAVSPLUS_EXPORT int xavsplus_param_check(const xavsplus_param* param);

// Create encoder; returns handle or NULL on failure
XAVSPLUS_EXPORT void* xavsplus_encoder_open(xavsplus_param* param);

// Encode one picture; returns number of packets output (0 or 1), -1 on error
XAVSPLUS_EXPORT int xavsplus_encoder_encode(void* encoder, xavsplus_picture* pic_in,
                                              xavsplus_packet* pic_out);

// Get number of delayed frames still in encoder
XAVSPLUS_EXPORT int xavsplus_encoder_delayed_frames(void* encoder);

// Flush encoder and output remaining frames
XAVSPLUS_EXPORT int xavsplus_encoder_flush(void* encoder, xavsplus_packet* pic_out);

// Close encoder and free resources
XAVSPLUS_EXPORT void xavsplus_encoder_close(void* encoder);

//======================================================================================================================
// CLI parameter parsing helper
XAVSPLUS_EXPORT int xavsplus_param_parse(xavsplus_param* param, const char* name, const char* value);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_H