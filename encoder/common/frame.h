//======================================================================================================================
// frame.h - Frame management for AVS+ encoder
//======================================================================================================================
#ifndef XAVSPLUS_FRAME_H
#define XAVSPLUS_FRAME_H

#include <xavsplus.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

//======================================================================================================================
// Colocated MV storage for B_Direct mode (与解码器 bd_col_mvs 对应)
// 每个宏块存储 4 个 8x8 块的 ref_idx 和 MV
//======================================================================================================================
typedef struct
{
    int8_t  ref_idxs[4];   // 4 个 8x8 块的 ref_idx (-1 表示不可用, 如 I 宏块)
    int16_t mvs[4][2];     // 4 个 8x8 块的 MV (x, y), 1/4 像素精度
} enc_col_mvs;

//======================================================================================================================
// Encoder frame structure
typedef struct enc_frame
{
    // Picture planes (Y, U, V)
    uint8_t* planes[3];
    int      width;
    int      height;
    int      strides[3];          // stride for each plane
    int      chroma_width;
    int      chroma_height;

    // Picture info
    int      pic_type;           // 0=I, 1=P, 2=B
    int      poc;                // picture order count
    int      pic_qp;
    int      keyframe;
    int      referenced;         // used as reference
    int64_t  pts;
    int64_t  dts;

    // Bitstream output buffer (for this frame's encoded data)
    uint8_t* bitstream;
    int      bitstream_len;
    int      bitstream_cap;

    // Reference frame pointers (for P/B)
    struct enc_frame* ref_frames[2];

    // MB context arrays (left + current/top lines)
    struct mb_context* mb_top_line;   // MB contexts for top row
    struct mb_context* mb_cur_line;   // MB contexts for current row

    // Colocated MVs for B_Direct mode (与解码器 dec_frame.col_mvs 对应)
    // 每个 MB 行存储 4 个 8x8 块的 ref_idx 和 MV, 供后续 B 帧的 B_Direct 使用
    enc_col_mvs* col_mvs;             // 大小: mb_width * mb_height
    int          bd_dist[2][4];       // B_Direct 距离参数 (与解码器 dec_frame.bd_dist 对应)

    // 整帧半像素插值平面 (x264 式, 供分数像素搜索加速; 场编码不使用)
    // 布局与 mc_extend_border 的 padded 缓冲一致:
    //   图像 (x,y) 位于 hpel[k][(y+MC_PAD)*hpel_stride + (x+MC_PAD)]
    //   hpel  : [0]=PH(水平 1/2) [1]=PV(垂直 1/2) [2]=PD(对角 1/2), 未 clip 的 int16 中间值
    //   hpel8 : 同布局的 clip 后 u8 平面 (h2/v2/h2v2 候选直接从平面做 SAD, 零插值)
    // 延迟分配/计算: 仅当帧被用作整帧编码参考时由 mc_hpel_prepare 填充
    int16_t* hpel[3];
    uint8_t* hpel8[3];
    int      hpel_stride;
    int      hpel_ready;         // 平面已按当前帧内容计算

    // Padded 参考平面 (每帧自持有, 首次被用作参考帧时惰性构建)
    // 布局与 mc_extend_border 一致: 像素 (x,y) 位于 pad[k][(y+MC_PAD)*pad_stride[k] + (x+MC_PAD)]
    // 仅真正被用作参考的 I/P 帧才分配构建; 非参考 B 帧保持 NULL 节省内存
    uint8_t* pad[3];
    int      pad_stride[3];
    int      pad_ready;          // pad 已按当前帧内容构建

    // 场编码参考平面 (每帧自持有, 首次被用作参考场时惰性构建)
    // 索引 [parity] = 本帧 top(0)/bottom(1) 场, 布局与 mc_extend_border_field 一致
    // 仅在 --field-coding 下使用; 使场编码可帧级并行 (原 ctx->ref_pad_field 为共享缓冲)
    uint8_t* field_pad[2][3];
    int      field_pad_stride[2][3];
    int      field_pad_ready[2];

    // 帧级并行: 编码顺序号 (调度器 dispatch 时写入, 轮转 slot 依赖等待用; ST 模式不使用)
    int      encode_seq;

    // Reference count (帧级并行: worker 与调度器可并发 retain/release, 必须原子)
    volatile int ref_cnt;

    // In use flag
    int      in_use;

    // Field coding: top field first flag (stored for reference field selection)
    int      topfield_first;
} enc_frame;

//======================================================================================================================
// Frame pool (simple linked list of pre-allocated frames)
typedef struct
{
    enc_frame** frames;
    int         count;
    int         capacity;
    int         width;
    int         height;
    int         chroma_format;
} frame_pool;

//======================================================================================================================
// Create a new frame with allocated planes
// Returns NULL on failure
enc_frame* frame_create(int width, int height, int chroma_format);

// Increment reference count, returns the same frame
enc_frame* frame_retain(enc_frame* frame);

// Decrement reference count, frees frame when count reaches 0
void frame_release(enc_frame* frame);

// Free a frame and all its resources
void frame_destroy(enc_frame* frame);

// Allocate frame planes
int frame_alloc_planes(enc_frame* frame, int width, int height, int chroma_format);

// Free frame planes
void frame_free_planes(enc_frame* frame);

// Copy picture data into frame planes
void frame_copy_from_picture(enc_frame* frame, const xavsplus_picture* pic);

// Copy frame planes to output picture
void frame_copy_to_picture(const enc_frame* frame, xavsplus_picture* pic);

// Allocate bitstream buffer for frame
int frame_alloc_bitstream(enc_frame* frame, int capacity);

// Allocate colocated MV storage for frame (用于 B_Direct)
//   mb_count : 宏块总数 (mb_width * mb_height)
int frame_alloc_col_mvs(enc_frame* frame, int mb_count);

// 分配整帧 hpel 插值平面 (int16 中间值 + u8 clip 平面; 已分配则直接返回 0)
//   pad : 与 mc_extend_border 一致的边界扩展宽度 (传 MC_PAD)
// 平面行步长约定: hpel_stride = width + 2*pad (mc.c 的平面路径依赖此约定)
int frame_alloc_hpel(enc_frame* frame, int pad);
int frame_alloc_hpel_ex(enc_frame* frame, int pad, int zero_init);

// 分配每帧 padded 参考平面 (仿 frame_alloc_hpel: 已分配则直接返回 0)
//   mb_width/mb_height : 宏块列/行数 (决定 16 对齐的 padded 尺寸)
//   pad                : 边界扩展宽度 (传 MC_PAD)
// 尺寸约定与原 encoder 打开时的 ctx->ref_pad 分配一致:
//   亮度 (mb_width*16 + 2*pad) x (mb_height*16 + 2*pad)
//   色度 ((mb_width*8+15)&~15 + 2*pad) x ((mb_height*8+15)&~15 + 2*pad)
int frame_alloc_pad(enc_frame* frame, int mb_width, int mb_height, int pad);

// 分配场编码参考场平面 (parity: 0=top, 1=bottom; 已分配则直接返回 0)
// 尺寸约定与原 encoder 打开时的 ctx->ref_pad_field 分配一致:
//   亮度 (width + 2*pad) x (coded_height/2 + 2*pad)
//   色度 ((width/2+15)&~15 + 2*pad) x ((coded_height/4+15)&~15 + 2*pad)
int frame_alloc_field_pad(enc_frame* frame, int width, int coded_height, int parity, int pad);

// Frame pool management
void frame_pool_init(frame_pool* pool, int width, int height, int chroma_format);
void frame_pool_destroy(frame_pool* pool);
enc_frame* frame_pool_get(frame_pool* pool);
void frame_pool_release(frame_pool* pool, enc_frame* frame);

//======================================================================================================================
// 帧大块内存分配 (带按尺寸回收的块缓存)
//
// 动机: 每帧会新分配/释放 ~14MB (planes + pad + hpel), 大块 malloc 走系统
// 虚拟内存, 首次写入触发缺页 (实测 1.8MB 新块写入 0.48ms, 复用仅 0.03ms)。
// 以相同尺寸回收复用可消除这部分缺页与分配开销, 且不改变任何字节内容语义。
//
// 约定: frame_free 只接受 frame_malloc 返回的指针; 块头记录原始基址与字节数。
//======================================================================
void* frame_malloc(int size);
void  frame_free(void* ptr);

// 释放块缓存中所有空闲块 (编码器关闭时调用; 未调用的块仍由 frame_free 自行管理)
void  frame_buf_cache_flush(void);

#endif // XAVSPLUS_FRAME_H