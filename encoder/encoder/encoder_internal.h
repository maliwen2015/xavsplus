//======================================================================================================================
// encoder_internal.h - 编码器内部类型定义 (encoder_ctx + WPP 结构)
//
// 将 encoder_ctx 从 encoder.c 提取到此头文件, 以便 wpp.c 也能访问
// 同时定义波前并行 (WPP) 所需的行级同步/上下文结构
//======================================================================================================================
#ifndef XAVSPLUS_ENCODER_INTERNAL_H
#define XAVSPLUS_ENCODER_INTERNAL_H

#include <xavsplus.h>
#include "xavsplus_internal.h"
#include "common/bitstream.h"
#include "common/entropy.h"
#include "common/frame.h"
#include "common/threading.h"
#include "encoder/ratecontrol.h"
#include "encoder/rc_2pass.h"

// 前向声明 mbtree_frame (完整定义在 lookahead.h)
// 避免 lookahead.h ↔ encoder_internal.h 循环依赖
typedef struct mbtree_frame mbtree_frame;

// 前向声明帧级线程池状态 (完整定义在 frame_thread.h)
typedef struct frame_thread_state frame_thread_state;

//======================================================================================================================
// 淡入淡出检测 + 加权预测参数计算 (定义在 encoder.c, 供 wpp.c 复用)
//   cur/ref : 当前帧/参考帧
//   luma_scale/luma_delta/chroma_scale/chroma_delta : 输出权重参数
// 返回: 1=检测到 fade, 0=无 fade
//======================================================================
int detect_fade_and_compute_wp(const enc_frame* cur, const enc_frame* ref,
                                uint8_t* luma_scale, int8_t* luma_delta,
                                uint8_t* chroma_scale, int8_t* chroma_delta);

//======================================================================================================================
// 确保参考帧的 padded 缓冲与 hpel 平面就绪 (每帧惰性构建, 定义在 encoder.c, 供 wpp.c 复用)
//   缓冲本体由帧自持有 (enc_frame.pad), 首次被用作参考时构建一次;
//   参考帧此时已完成环路滤波, 像素内容不再变化, 惰性构建与每帧重填位精确等价
//======================================================================
void frame_ensure_ref_pad(enc_frame* ref, int mb_width, int mb_height);

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// WPP: 行级同步状态
//   每行一个, progress 表示该行已完成的宏块数 (0 ~ mb_width)
//   row_sync[0] 为虚拟第 0 行 (progress = mb_width, 永远完成)
//======================================================================
typedef struct
{
    xavsplus_atomic_t  progress;   // 本行已完成的宏块数 (0 ~ mb_width)
    xavsplus_atomic_t  waiters;    // 正在等待本行的线程数 (0 时信号端跳过唤醒系统调用)
    xavsplus_cond_t    cond;
    xavsplus_mutex_t   mutex;
} wpp_row_sync;

//======================================================================================================================
// WPP: 行级编码上下文 (每行独立, 避免共享竞争)
//======================================================================
typedef struct
{
    bits_writer   bw;           // 每行独立位流写入器 (条带模式下仅条带首行有效, 承载整条带位流)
    aec_encoder   aenc;         // 每行独立 AEC 编码器 (条带模式下仅条带首行有效)
    mb_context    mb_left;      // 每行独立左边界上下文
    mb_context*   cur_line;     // 每行独立当前行上下文数组 (mb_width 个)
    int           row_bits;     // 该行编码后的比特数 (条带模式下为整条带比特数)
    int           slice_qp_delta; // 条带内跨行累积的 prev_qp_delta (仅条带首行条目使用)
} wpp_row_ctx;

//======================================================================================================================
// WPP: 多条带(sliced-threads) 场编码的每 slice 独立上下文
//   每条带独占位流/AEC/左上下文 + 行间交换的双缓冲, 条带间零依赖 (可并行)
//======================================================================
typedef struct
{
    bits_writer   bw;       // 本条带独立位流 (含条带头, 字节对齐)
    aec_encoder   aenc;     // 本条带独立 AEC 编码器 (仅 AEC 模式使用)
    mb_context    mb_left;  // 本条带左边界上下文
    mb_context*   row_a;    // 行间双缓冲 A (mb_width 个)
    mb_context*   row_b;    // 行间双缓冲 B (mb_width 个)
} wpp_field_slice;

//======================================================================================================================
// WPP: 参考帧并行准备任务 (边界扩展 / hpel 平面按行区间切片)
//======================================================================
typedef struct
{
    enc_frame* ref;     // 目标参考帧 (pad/hpel 缓冲已由主线程分配)
    int        stage;   // 见 mc_ref_prep_rows
    int        y0;      // 起始行 (含)
    int        y1;      // 结束行 (不含)
} wpp_prep_task;

// WPP: 一次并行作业的描述 (常驻线程池分发用)
struct wpp_state;
typedef void (*wpp_job_fn)(struct wpp_state* wpp, int tid, void* arg);

//======================================================================================================================
// WPP: 全局状态
//======================================================================
typedef struct wpp_state
{
    wpp_row_sync* row_sync;     // [mb_height + 1], row_sync[0] = 虚拟第0行 (已完成)
    wpp_row_ctx*  row_ctxs;     // [mb_height]
    mb_context*   unavail_top;  // 共享只读不可用 top_line (mb_width 个, 所有行复用)
    xavsplus_thread_t* threads;      // 常驻工作线程数组 [thread_count - 1]
    int           thread_count;
    int           nthreads;          // 逻辑线程数 (含主线程)
    xavsplus_atomic_t  next_row;     // 下一个待分配行号 (原子递增)
    int           mb_height;
    int           mb_width;

    // ---- 常驻线程池: 作业分发 ----
    xavsplus_mutex_t   job_mutex;
    xavsplus_cond_t    job_start_cv;   // 主线程 -> worker: 有新作业
    xavsplus_cond_t    job_done_cv;    // worker -> 主线程: 作业完成
    int                job_generation; // 作业代次 (每帧递增)
    int                job_pending;    // 本次作业尚未完成的线程数
    int                job_shutdown;   // 关闭标志
    wpp_job_fn         job_fn;
    void*              job_arg;
    void*              slots;          // 工作线程槽位数组 [thread_count - 1]
    int                worker_count;   // 实际创建成功的工作线程数

    // ---- 阶段屏障 (参考帧准备的任务阶段之间) ----
    xavsplus_mutex_t   bar_mutex;
    xavsplus_cond_t    bar_cv;
    int                bar_arrived;
    int                bar_generation;

    // ---- 参考帧并行准备任务表 ----
    wpp_prep_task*     prep_tasks;
    int                prep_cap;
    int                prep_ofs[4];    // 各阶段任务区间 [prep_ofs[p], prep_ofs[p+1])
    xavsplus_atomic_t  prep_next;      // 阶段内任务游标

    // 多条带(sliced-threads)场编码: 每 slice 独立上下文 [slice_cap]
    wpp_field_slice* slices;
    int           slice_cap;

    // 帧编码条带分组: 当前帧每 slice_rows 行组成一个条带
    //   1 = 每行一个条带 (VLC 单条带波前不读此字段; AEC 的最小粒度)
    //   >1 = 多条带分组 (条带数 ≈ 线程数), 条带内行上下文连续、条带间零依赖
    int           slice_rows;
} wpp_state;

//======================================================================================================================
// 编码器内部上下文 (从 encoder.c 提取, 供 wpp.c 共享)
//======================================================================
typedef struct encoder_ctx
{
    xavsplus_param     param;
    avs_seq_hdr        seq_hdr;
    avs_pic_hdr        pic_hdr;

    int                mb_width;
    int                mb_height;
    int                mb_count;
    int                coded_height;      // 场编码: 对齐到32的高度 (帧编码同 param.height)
    int                frame_count;       // 已编码帧数 (编码顺序)
    int                display_count;     // 显示顺序帧计数 (用于 pic_distance)
    int                poc;               // 当前 POC

    // 加权量化矩阵 (weight_quant_enable 时由 build_wqm 生成, 否则全 0 不使用;
    // 值数组: 帧级并行 worker 经整体 memcpy 自动获得副本)
    uint8_t            wqm_buffer[64];
    int                wqm_active;        // 1 = 使用 wqm_buffer, 0 = 平坦矩阵

    // 帧管理
    enc_frame*         curr_frame;        // 当前编码帧
    enc_frame*         ref_frames[2];     // 参考帧 [0=前向(过去), 1=后向(未来)]
    int                ref_count;

    // B 帧缓冲: 用于帧重排
    // 容量即最大连续 B 帧数; 超出时无法重排 (会丢帧), 故 open 时钳制 bframes 到此上限
    #define XAVS_MAX_BFRAMES 16
    enc_frame*         b_frame_buf[XAVS_MAX_BFRAMES];   // B 帧输入缓冲
    int                b_frame_count_in;  // 缓冲中 B 帧数量
    int                b_frame_total;     // 已接收的 B 帧总数 (含已编码的)

    // 待输出队列 (B 帧重排需要; 帧级并行时由收集侧填充, 容量需容纳在途帧)
    #define PENDING_PKTS_MAX 64
    xavsplus_packet    pending_pkts[PENDING_PKTS_MAX];  // 待输出的包队列
    int                pending_count;     // 待输出包数量
    int                pending_idx;       // 当前输出索引

    // 当前帧参考帧 padded 缓冲的非拥有别名 (缓冲本体由 enc_frame.pad 每帧自持有, 见 frame.h)
    // encode_one_frame 开头填充: ref_pad = ref_frames[0]->pad, ref_pad_bwd = ref_frames[1]->pad
    // 多线程帧级并行时各 worker 的 ctx_view 各自持有别名, 指向的缓冲只读, 无竞争
    uint8_t*           ref_pad[3];        // 前向参考帧 [0]=luma, [1]=cb, [2]=cr
    int                ref_pad_stride[3];
    uint8_t*           ref_pad_bwd[3];    // 后向参考帧 (B 帧使用)
    int                ref_pad_bwd_stride[3];

    // 场编码: 4个参考场的 padded 平面别名 [场索引][平面]
    // 缓冲本体由参考帧自持有 (enc_frame.field_pad), 此处仅按帧建立非拥有别名
    // (原为 ctx 全局共享缓冲, 使场编码无法帧级并行)
    uint8_t*           ref_pad_field[4][3];
    int                ref_pad_field_stride[4][3];
    int                ref_dist_field[4];   // 场编码: 4个参考场的 DistanceIndex
    int                den_dist_field[4];   // 场编码: 512/dist (MVP缩放用)

    // 工作缓冲区
    mb_info*           mb_array;
    mb_context*        mb_top_line;
    mb_context*        mb_cur_line;
    mb_context         mb_left;          // 左边界宏块上下文

    // 位流
    bits_writer        bw;
    aec_encoder        aenc;

    // 码率控制
    ratecontrol_t      rc;
    rc_2pass_t         rc2;             // 2-pass VBR 上下文

    // Weighted prediction (slice-level)
    uint8_t            slice_wp_flag;      // 条带级加权预测开关
    uint8_t            mb_wp_flag;         // 宏块级加权预测控制 (0=所有MB统一, 1=每MB独立)
    uint8_t            wp_luma_scale[4];   // 亮度缩放参数 (每参考帧一组)
    int8_t             wp_luma_delta[4];   // 亮度平移参数
    uint8_t            wp_chroma_scale[4]; // 色度缩放参数
    int8_t             wp_chroma_delta[4]; // 色度平移参数

    // 统计
    int64_t            total_bits;
    int                i_frame_count;
    int                p_frame_count;
    int                b_frame_count;

    // SIMD dispatch table
    dsp_funcs_t        dsp;

    // GOP 状态
    int                frames_since_last_i;
    int                b_frames_pending;
    int                gop_frame_count;   // 当前 GOP 中已编码帧数 (不含 B)
    int                last_frame_complexity;   // 前一帧复杂度 (场景检测用)
    int                curr_frame_complexity;   // 当前帧复杂度 (场景检测用)

    // WPP 多线程状态 (NULL = 单线程)
    wpp_state*         wpp;

    // 帧级线程池状态 (NULL = 未启用; threads>1 且 bframes>0 且非场编码时开启)
    frame_thread_state* ft;

    // 多帧 look-ahead 队列 (改进1)
    #define LOOKAHEAD_MAX_SIZE 16
    enc_frame*         la_frames[LOOKAHEAD_MAX_SIZE];
    int                la_count;
    int                la_size;

    // MB-tree 状态
    mbtree_frame*      mbtree_cur;           // 当前帧的 MB-tree 数据
    int8_t*            mbtree_qp_offsets;    // 当前帧的 MB-tree QP 偏移 (mb_count 个)
    int                mbtree_active;        // MB-tree 是否在本帧生效
} encoder_ctx;

//======================================================================================================================
// 单帧编码核心 (定义在 encoder.c): 从图像头写到环路滤波+打包, 不含 RC select/update 与统计
//   ST 路径与帧级线程 worker 共用同一实现, 保证码流逐比特一致
//   ctx : 编码上下文 (ST 传主 ctx; worker 传私有 ctx_view, curr_frame/ref_frames/rc 等已就位)
//   pkt : 输出包 (bw 缓冲所有权随 pkt 移交); *out_bits 返回精确 bits
//======================================================================
void encode_one_frame_core(encoder_ctx* ctx, enc_frame* frame, int pic_type, int qp,
                           xavsplus_packet* pkt, int* out_bits);

//======================================================================================================================
// 场编码单帧核心 (定义在 encoder.c): 写图像头 → 两场编码 → 环路滤波 → 打包
//   与 encode_one_frame_core 同语义 (不含 RC select/update 与统计)
//======================================================================
void encode_one_frame_field_core(encoder_ctx* ctx, enc_frame* frame, int pic_type, int qp,
                                 xavsplus_packet* pkt, int* out_bits);

//======================================================================================================================
// 确保参考帧指定场 (parity: 0=top, 1=bottom) 的 padded 缓冲就绪 (定义在 encoder.c, 供 frame_thread.c 复用)
//   缓冲本体由帧自持有 (enc_frame.field_pad), 首次被用作参考场时构建一次;
//   使场编码可帧级并行 (原 ctx->ref_pad_field 为全局共享缓冲)
//======================================================================
void frame_ensure_field_pad(encoder_ctx* ctx, enc_frame* ref, int parity);

//======================================================================================================================
// 场参考建立 (定义在 encoder.c): 设置 4 个参考场的 padded 别名与距离参数
//   供 ST 场路径与 wpp.c 的场波前路径复用
//======================================================================
void setup_field_references(encoder_ctx* ctx, enc_frame* frame,
                            int field_idx, int field_parity,
                            int pic_type, int mb_height_field);

//======================================================================================================================
// 场编码: 编码一个场条带 (定义在 encoder.c)
//   本条带编码 [r0, r1) 宏块行; slice_mb_y 为条带头写入的起始宏块行号 (= 场偏移 + r0)
//   显式传入位流/AEC/上下文, 供单条带 ST 路径与多条带(sliced-threads)并行路径复用
//   top_io/cur_io 为条带内行间交换的双缓冲 (行间传播上下文), 返回时写回
//   帧内分析按 top_avail=(mb_y>r0) 处理, 条带首行 top 不可用 (与解码器 reset 一致)
//======================================================================
int encode_slice_field_area(encoder_ctx* ctx, int r0, int r1, int slice_mb_y,
                            int field_pic_type, int field_parity,
                            int field_idx, int mb_height_field, int cur_qp,
                            bits_writer* bw, aec_encoder* aenc,
                            mb_context* left_ctx, mb_context** top_io, mb_context** cur_io);

//======================================================================================================================
// 内部辅助: 三值中值
//======================================================================
static inline int median3_int(int a, int b, int c)
{
    int max_ab = (a > b) ? a : b;
    int min_ab = (a < b) ? a : b;
    if (c > max_ab) return max_ab;
    if (c < min_ab) return min_ab;
    return c;
}

//======================================================================================================================
// 内部辅助: 从相邻块计算 MVP (简化中值预测, 单参考帧无需 BlockDistance 缩放)
//   left_mb  : 左邻块 context (mb_x>0 时有效, 否则 NULL)
//   top_line : 上行 context 数组 (mb_y>0 时有效, 否则 NULL)
//   mb_x     : 当前宏块列号
//   mb_width : 宏块列数
//   dir      : 0=前向, 1=后向 (B 帧)
// 输出: *out_mv_x, *out_mv_y (1/4 像素单位)
//======================================================================
static inline void compute_simple_mvp(const mb_context* left_mb,
                                       const mb_context* top_line, int mb_x, int mb_width,
                                       int dir,
                                       int* out_mv_x, int* out_mv_y)
{
    // A (左块): 左邻块最后一个分区的 MV
    int a_valid = (left_mb != NULL) && mb_x > 0;
    int a_x = a_valid ? left_mb->mvs[dir][3].x : 0;
    int a_y = a_valid ? left_mb->mvs[dir][3].y : 0;

    // B (上块): 上邻块第一个分区的 MV
    int b_valid = (top_line != NULL);
    int b_x = b_valid ? top_line[mb_x].mvs[dir][0].x : 0;
    int b_y = b_valid ? top_line[mb_x].mvs[dir][0].y : 0;

    // C (右上块): 右上邻块第一个分区的 MV
    int c_valid = (top_line != NULL) && (mb_x + 1 < mb_width);
    int c_x = c_valid ? top_line[mb_x + 1].mvs[dir][0].x : 0;
    int c_y = c_valid ? top_line[mb_x + 1].mvs[dir][0].y : 0;

    // 中值预测 (x264 风格: 至少 2 个有效块才用中值, 否则用单个或零)
    int valid_count = (int)a_valid + (int)b_valid + (int)c_valid;
    if (valid_count >= 2)
    {
        *out_mv_x = median3_int(a_x, b_x, c_x);
        *out_mv_y = median3_int(a_y, b_y, c_y);
    }
    else if (a_valid) { *out_mv_x = a_x; *out_mv_y = a_y; }
    else if (b_valid) { *out_mv_x = b_x; *out_mv_y = b_y; }
    else { *out_mv_x = 0; *out_mv_y = 0; }
}

//======================================================================================================================
// 2-pass 辅助: 选择帧 QP (pass2 使用规划 QP, 否则走 ratecontrol)
//======================================================================
static inline int encoder_select_qp(encoder_ctx* ctx, int pic_type, int frame_complexity)
{
    if (ctx->param.pass == 2)
    {
        int qp;
        if (rc_2pass_get_frame_qp(&ctx->rc2, pic_type, frame_complexity, &qp) == 0)
            return qp;
    }
    return ratecontrol_select_qp(&ctx->rc, pic_type, frame_complexity);
}

//======================================================================================================================
// 2-pass 辅助: 编码后记录帧统计 (pass1 记录, 其他 pass 空操作)
//======================================================================
static inline void encoder_record_frame_stats(encoder_ctx* ctx, int pic_type,
                                               int frame_complexity, int bits, int qp)
{
    if (ctx->param.pass == 1)
        rc_2pass_record_frame(&ctx->rc2, pic_type, frame_complexity, bits, qp);
}

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_ENCODER_INTERNAL_H