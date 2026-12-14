//======================================================================================================================
// wpp.c - 波前并行 (Wavefront Parallel Processing) 多线程编码实现
//
// 从 encode_slice 提取单行编码逻辑, 添加行间波前同步:
//   1. wpp_encode_row: 编码一个宏块行 (含波前等待/信号)
//   2. wpp_worker_thread: 工作线程主循环 (原子抢占行号)
//   3. encode_one_frame_wpp: 帧级编排 (初始化 → 启动线程 → 合并位流)
//
// 同步公式: 行 N+1 的 mb_x 等待行 N 的 min(mb_x+1, mb_width-1) 完成
// (I 帧 top_right 像素依赖; P/B 帧统一应用以简化实现)
//======================================================================================================================
#include "wpp.h"
#include <stdio.h>
#include <xavsplus.h>
#include "xavsplus_internal.h"
#include "encoder_internal.h"
#include "common/bitstream.h"
#include "common/entropy.h"
#include "common/frame.h"
#include "common/mc.h"
#include "common/dsp.h"
#include "common/tables.h"
#include "encoder/set.h"
#include "encoder/macroblock.h"
#include "encoder/analyse.h"
#include "encoder/ratecontrol.h"
#include "encoder/lookahead.h"
#include "encoder/loop_filter.h"
#include <stdlib.h>
#include <string.h>

//======================================================================================================================
// detect_fade_and_compute_wp: 检测 fade 并计算加权预测参数
// 当前实现返回 0 (不检测 fade), 加权预测始终不启用
// (原位于 simd/weight_pred_sse4.c, 移至此处使纯 C 构建可用)
//======================================================================================================================
int detect_fade_and_compute_wp(const enc_frame* cur, const enc_frame* ref,
                                uint8_t* luma_scale, int8_t* luma_delta,
                                uint8_t* chroma_scale, int8_t* chroma_delta)
{
    (void)cur; (void)ref;
    (void)luma_scale; (void)luma_delta;
    (void)chroma_scale; (void)chroma_delta;
    return 0;
}

//======================================================================================================================
// 场波前描述 (wpp_encode_row_field 用; 仅 bframes==0 的 I/P 场需要)
//======================================================================
typedef struct wpp_field_desc
{
    int field_idx;        // 0=第一场, 1=第二场
    int field_parity;     // 场极性 (0=top, 1=bottom)
    int field_pic_type;   // 本场帧类型 (I 或 P)
    int mb_height_field;  // 场宏块行数
} wpp_field_desc;

//======================================================================================================================
// 作业参数 (一次并行作业内对所有线程可见)
//======================================================================
typedef struct
{
    encoder_ctx* ctx;
    enc_frame*   frame;
    int          pic_type;
    int          qp;
    const wpp_field_desc* fd;   // 非 NULL: 场模式
    int          row_count;     // 波前行数 (= mb_height 或 mb_height_field)
} wpp_job_arg;

// 常驻工作线程的槽位 (wpp 指针 + 线程 id, 线程启动时绑定)
typedef struct
{
    wpp_state* wpp;
    int        tid;
} wpp_worker_slot;

// 行编码函数 (定义见后文)
static void wpp_encode_row(wpp_state* wpp, encoder_ctx* ctx, int mb_y,
                           enc_frame* frame, int pic_type, int cur_qp);
static void wpp_encode_row_field(wpp_state* wpp, encoder_ctx* ctx, int mb_y,
                                 enc_frame* frame, const wpp_field_desc* fd, int cur_qp);

//======================================================================================================================
// wpp_barrier: 阶段屏障 (全部 nthreads 个逻辑线程必须各调用一次)
//   记录代次的计数屏障: 最后一个到达者推高代次并广播, 其余人等待代次变化
//======================================================================
static void wpp_barrier(wpp_state* wpp)
{
    xavsplus_mutex_lock(&wpp->bar_mutex);
    int gen = wpp->bar_generation;
    if (++wpp->bar_arrived == wpp->nthreads)
    {
        wpp->bar_arrived = 0;
        wpp->bar_generation = gen + 1;
        xavsplus_cond_broadcast(&wpp->bar_cv);
    }
    else
    {
        while (wpp->bar_generation == gen)
            xavsplus_cond_wait(&wpp->bar_cv, &wpp->bar_mutex);
    }
    xavsplus_mutex_unlock(&wpp->bar_mutex);
}

//======================================================================================================================
// 波前等待: 短自旋 + 长等待阻塞
//   生产者用全屏障写发布 progress, 消费端观察到新值后即可安全读取其写好的宏块上下文/像素
//======================================================================
static inline void wpp_wait_progress(wpp_row_sync* s, int needed)
{
    if (xavsplus_atomic_load(&s->progress) >= needed)
        return;
    // 短自旋: 波前相邻行通常只差 1~2 个宏块, 自旋命中率很高
    for (int i = 0; i < 256; i++)
    {
        xavsplus_cpu_relax();
        if (xavsplus_atomic_load(&s->progress) >= needed)
            return;
    }
    // 长等待转入阻塞, 避免自旋抢走生产者线程的 CPU (线程数可能 >= 核数)
    xavsplus_atomic_inc(&s->waiters);
    xavsplus_mutex_lock(&s->mutex);
    while (xavsplus_atomic_load(&s->progress) < needed)
        xavsplus_cond_wait(&s->cond, &s->mutex);
    xavsplus_mutex_unlock(&s->mutex);
    xavsplus_atomic_dec(&s->waiters);
}

// 发布进度: 无人等待时只做一次原子写 (Interlocked 为全屏障, 保证此前写入的数据可见)
static inline void wpp_signal_progress(wpp_row_sync* s, int v)
{
    xavsplus_atomic_store(&s->progress, v);
    if (xavsplus_atomic_load(&s->waiters) > 0)
    {
        xavsplus_mutex_lock(&s->mutex);
        xavsplus_cond_broadcast(&s->cond);
        xavsplus_mutex_unlock(&s->mutex);
    }
}

// 波前编码主循环: 原子抢占宏块行 (场/帧通用)
// 条带模式 (slice_rows>1): 抢占单位是"整条带", 条带内各行必须由同一线程顺序编码
//   —— 条带共享同一个位流写入器与算术编码状态, 拆给不同线程会互相踩踏
static void wpp_row_loop(wpp_state* wpp, const wpp_job_arg* ja)
{
    int srows = wpp->slice_rows > 0 ? wpp->slice_rows : 1;
    if (srows > 1)
    {
        for (;;)
        {
            int r0 = (xavsplus_atomic_inc(&wpp->next_row) - 1) * srows;
            if (r0 >= ja->row_count)
                break;
            int r1 = r0 + srows;
            if (r1 > ja->row_count) r1 = ja->row_count;
            for (int mb_y = r0; mb_y < r1; mb_y++)
                wpp_encode_row(wpp, ja->ctx, mb_y, ja->frame, ja->pic_type, ja->qp);
        }
        return;
    }

    for (;;)
    {
        int mb_y = xavsplus_atomic_inc(&wpp->next_row) - 1;
        if (mb_y >= ja->row_count)
            break;

        if (ja->fd)
            wpp_encode_row_field(wpp, ja->ctx, mb_y, ja->frame, ja->fd, ja->qp);
        else
            wpp_encode_row(wpp, ja->ctx, mb_y, ja->frame, ja->pic_type, ja->qp);
    }
}

// 参考帧并行准备: 三个阶段依次执行, 阶段之间屏障
//   阶段 0: Y/U/V 边界扩展
//   阶段 1: hpel PH / PV
//   阶段 2: hpel PD (依赖阶段 1 的 PH)
static void wpp_prep_run(wpp_state* wpp)
{
    if (wpp->prep_ofs[3] == 0)
        return;   // 本帧无需准备 (参考帧已就绪)

    for (int p = 0; p < 3; p++)
    {
        int lo = wpp->prep_ofs[p];
        int hi = wpp->prep_ofs[p + 1];
        if (hi > lo)
        {
            xavsplus_atomic_store(&wpp->prep_next, lo);
            for (;;)
            {
                int i = xavsplus_atomic_inc(&wpp->prep_next) - 1;
                if (i >= hi)
                    break;
                const wpp_prep_task* t = &wpp->prep_tasks[i];
                mc_ref_prep_rows(t->ref, t->stage, t->y0, t->y1);
            }
        }
        wpp_barrier(wpp);
    }
}

// 常驻工作线程主循环: 等待代次变化 -> 执行作业 -> 上报完成
static void* wpp_worker_main(void* arg)
{
    wpp_worker_slot* slot = (wpp_worker_slot*)arg;
    wpp_state* wpp = slot->wpp;
    int my_gen = 0;

    for (;;)
    {
        xavsplus_mutex_lock(&wpp->job_mutex);
        while (!wpp->job_shutdown && wpp->job_generation == my_gen)
            xavsplus_cond_wait(&wpp->job_start_cv, &wpp->job_mutex);
        int shutdown = wpp->job_shutdown;
        wpp_job_fn fn = wpp->job_fn;
        void* jarg = wpp->job_arg;
        if (!shutdown)
            my_gen = wpp->job_generation;
        xavsplus_mutex_unlock(&wpp->job_mutex);

        if (shutdown)
            break;
        if (!fn)
            continue;

        fn(wpp, slot->tid, jarg);

        xavsplus_mutex_lock(&wpp->job_mutex);
        if (--wpp->job_pending == 0)
            xavsplus_cond_signal(&wpp->job_done_cv);
        xavsplus_mutex_unlock(&wpp->job_mutex);
    }
    return NULL;
}

//======================================================================================================================
// wpp_run_job: 分发一次并行作业 (主线程也作为最后一个逻辑线程参与), 全部完成后返回
//======================================================================
static void wpp_begin_job(wpp_state* wpp, wpp_job_fn fn, void* arg)
{
    xavsplus_mutex_lock(&wpp->job_mutex);
    wpp->job_fn = fn;
    wpp->job_arg = arg;
    wpp->job_pending = wpp->nthreads - 1;   // 仅工作线程上报完成
    wpp->job_generation++;
    xavsplus_cond_broadcast(&wpp->job_start_cv);
    xavsplus_mutex_unlock(&wpp->job_mutex);
}

static void wpp_wait_job(wpp_state* wpp)
{
    xavsplus_mutex_lock(&wpp->job_mutex);
    while (wpp->job_pending > 0)
        xavsplus_cond_wait(&wpp->job_done_cv, &wpp->job_mutex);
    xavsplus_mutex_unlock(&wpp->job_mutex);
}

// 分发并等待: 主线程也作为最后一个逻辑线程参与
static void wpp_run_job(wpp_state* wpp, wpp_job_fn fn, void* arg)
{
    wpp_begin_job(wpp, fn, arg);
    fn(wpp, wpp->nthreads - 1, arg);
    wpp_wait_job(wpp);
}

// 帧作业: 参考帧准备 (可并行) -> 波前编码所有行
static void wpp_frame_job(wpp_state* wpp, int tid, void* arg)
{
    (void)tid;
    wpp_prep_run(wpp);
    wpp_row_loop(wpp, (const wpp_job_arg*)arg);
}

// 环路滤波作业参数
typedef struct
{
    encoder_ctx* ctx;
    enc_frame*   frame;
    int          slice_rows;   // >0: 条带边界跳过顶部水平滤波 (多条带帧编码)
} wpp_lf_arg;

// 环路滤波作业: 只有一个线程真正执行 (滤波内部存在行/列依赖, 不可行级并行)
static void wpp_lf_job(wpp_state* wpp, int tid, void* arg)
{
    (void)wpp;
    if (tid != 0)
        return;
    const wpp_lf_arg* a = (const wpp_lf_arg*)arg;
    loop_filter_frame_slice(a->ctx, a->frame, a->slice_rows);
}

// 场作业: 单场内波前编码
static void wpp_field_job(wpp_state* wpp, int tid, void* arg)
{
    (void)tid;
    wpp_row_loop(wpp, (const wpp_job_arg*)arg);
}

//======================================================================================================================
// wpp_open: 分配 WPP 资源
//======================================================================
int wpp_open(encoder_ctx* ctx, int thread_count, int mb_width, int mb_height)
{
    // 线程数不超过行数, 至少 1
    if (thread_count < 1) thread_count = 1;
    if (thread_count > mb_height) thread_count = mb_height;
    if (thread_count < 2)
    {
        // 单线程不需要 WPP
        ctx->wpp = NULL;
        return 0;
    }

    wpp_state* wpp = (wpp_state*)calloc(1, sizeof(wpp_state));
    if (!wpp)
        return -1;

    wpp->mb_width = mb_width;
    wpp->mb_height = mb_height;
    wpp->thread_count = thread_count;
    wpp->nthreads = thread_count;

    // 同步对象先初始化: 后续任一分配失败都能安全走统一清理路径
    xavsplus_mutex_init(&wpp->job_mutex);
    xavsplus_cond_init(&wpp->job_start_cv);
    xavsplus_cond_init(&wpp->job_done_cv);
    xavsplus_mutex_init(&wpp->bar_mutex);
    xavsplus_cond_init(&wpp->bar_cv);
    wpp->job_generation = 0;
    wpp->job_pending = 0;
    wpp->job_shutdown = 0;
    wpp->job_fn = NULL;
    wpp->job_arg = NULL;
    wpp->bar_arrived = 0;
    wpp->bar_generation = 0;
    wpp->worker_count = 0;
    memset(wpp->prep_ofs, 0, sizeof(wpp->prep_ofs));
    xavsplus_atomic_store(&wpp->prep_next, 0);
    xavsplus_atomic_store(&wpp->next_row, 0);

    // 分配行同步数组 [mb_height + 1]
    wpp->row_sync = (wpp_row_sync*)calloc(mb_height + 1, sizeof(wpp_row_sync));
    if (!wpp->row_sync) goto fail;
    for (int i = 0; i <= mb_height; i++)
    {
        xavsplus_atomic_store(&wpp->row_sync[i].progress, 0);
        xavsplus_atomic_store(&wpp->row_sync[i].waiters, 0);
        xavsplus_mutex_init(&wpp->row_sync[i].mutex);
        xavsplus_cond_init(&wpp->row_sync[i].cond);
    }

    // 分配行编码上下文 [mb_height]
    wpp->row_ctxs = (wpp_row_ctx*)calloc(mb_height, sizeof(wpp_row_ctx));
    if (!wpp->row_ctxs) goto fail;

    // 每行独立的 cur_line 数组
    for (int i = 0; i < mb_height; i++)
    {
        wpp->row_ctxs[i].cur_line = (mb_context*)calloc(mb_width, sizeof(mb_context));
        if (!wpp->row_ctxs[i].cur_line) goto fail;
        bits_writer_init(&wpp->row_ctxs[i].bw);
    }

    // 共享只读 unavail_top (所有条目 avail=0, 与 macroblock_reset_context 一致)
    wpp->unavail_top = (mb_context*)calloc(mb_width, sizeof(mb_context));
    if (!wpp->unavail_top) goto fail;
    for (int i = 0; i < mb_width; i++)
    {
        wpp->unavail_top[i].avail = 0;
        wpp->unavail_top[i].ip_mode[0] = -1;
        wpp->unavail_top[i].ip_mode[1] = -1;
        wpp->unavail_top[i].cbp = 0xFF;
        wpp->unavail_top[i].cur_qp = -127;
        memset(wpp->unavail_top[i].ref_idxs, -1, sizeof(wpp->unavail_top[i].ref_idxs));
    }

    // 工作线程数组 [thread_count - 1] (主线程也参与, 不在此数组中)
    wpp->threads = (xavsplus_thread_t*)calloc(thread_count - 1, sizeof(xavsplus_thread_t));
    if (!wpp->threads) goto fail;

    // 多条带(sliced-threads)场编码上下文: 最多每行一个条带 (slice_cap = mb_height)
    wpp->slice_cap = mb_height;
    wpp->slices = (wpp_field_slice*)calloc(mb_height, sizeof(wpp_field_slice));
    if (!wpp->slices) goto fail;
    for (int i = 0; i < mb_height; i++)
    {
        wpp->slices[i].row_a = (mb_context*)calloc(mb_width, sizeof(mb_context));
        wpp->slices[i].row_b = (mb_context*)calloc(mb_width, sizeof(mb_context));
        if (!wpp->slices[i].row_a || !wpp->slices[i].row_b) goto fail;
        bits_writer_init(&wpp->slices[i].bw);
    }

    // 完成同步 (作业分发状态已在函数开头初始化)
    // 参考帧准备任务表: 每帧最多 (2 参考帧 x (4+2+1) 类 x nthreads) 个切片
    wpp->prep_cap = 14 * thread_count + 16;
    wpp->prep_tasks = (wpp_prep_task*)calloc((size_t)wpp->prep_cap, sizeof(wpp_prep_task));
    if (!wpp->prep_tasks) goto fail;

    // === 常驻工作线程: 编码器打开时一次性创建, 之后每帧只做作业分发 ===
    {
        int n_workers = thread_count - 1;
        wpp_worker_slot* slots = (wpp_worker_slot*)calloc((size_t)n_workers, sizeof(wpp_worker_slot));
        if (!slots) goto fail;
        wpp->slots = slots;
        for (int i = 0; i < n_workers; i++)
        {
            slots[i].wpp = wpp;
            slots[i].tid = i;
            if (xavsplus_thread_create(&wpp->threads[i], wpp_worker_main, &slots[i]) != 0)
                break;
            wpp->worker_count++;
        }
    }

    ctx->wpp = wpp;
    return 0;

fail:
    if (wpp->slots)
    {
        // 已创建的工作线程需要先退出
        xavsplus_mutex_lock(&wpp->job_mutex);
        wpp->job_shutdown = 1;
        xavsplus_cond_broadcast(&wpp->job_start_cv);
        xavsplus_mutex_unlock(&wpp->job_mutex);
        for (int i = 0; i < wpp->worker_count; i++)
            xavsplus_thread_join(&wpp->threads[i]);
        free(wpp->slots);
    }
    if (wpp->prep_tasks) free(wpp->prep_tasks);
    if (wpp->row_ctxs)
    {
        for (int i = 0; i < mb_height; i++)
        {
            if (wpp->row_ctxs[i].cur_line) free(wpp->row_ctxs[i].cur_line);
            bits_writer_destroy(&wpp->row_ctxs[i].bw);
        }
        free(wpp->row_ctxs);
    }
    if (wpp->row_sync)
    {
        for (int i = 0; i <= mb_height; i++)
        {
            xavsplus_mutex_destroy(&wpp->row_sync[i].mutex);
            xavsplus_cond_destroy(&wpp->row_sync[i].cond);
        }
        free(wpp->row_sync);
    }
    if (wpp->unavail_top) free(wpp->unavail_top);
    if (wpp->threads) free(wpp->threads);
    if (wpp->slices)
    {
        for (int i = 0; i < mb_height; i++)
        {
            if (wpp->slices[i].row_a) free(wpp->slices[i].row_a);
            if (wpp->slices[i].row_b) free(wpp->slices[i].row_b);
            bits_writer_destroy(&wpp->slices[i].bw);
        }
        free(wpp->slices);
    }
    xavsplus_mutex_destroy(&wpp->job_mutex);
    xavsplus_cond_destroy(&wpp->job_start_cv);
    xavsplus_cond_destroy(&wpp->job_done_cv);
    xavsplus_mutex_destroy(&wpp->bar_mutex);
    xavsplus_cond_destroy(&wpp->bar_cv);
    free(wpp);
    return -1;
}

//======================================================================================================================
// wpp_close: 释放 WPP 资源
//======================================================================
void wpp_close(encoder_ctx* ctx)
{
    if (!ctx->wpp)
        return;

    wpp_state* wpp = ctx->wpp;
    int mb_height = wpp->mb_height;

    // 先让常驻工作线程退出并回收
    xavsplus_mutex_lock(&wpp->job_mutex);
    wpp->job_shutdown = 1;
    xavsplus_cond_broadcast(&wpp->job_start_cv);
    xavsplus_mutex_unlock(&wpp->job_mutex);
    for (int i = 0; i < wpp->worker_count; i++)
        xavsplus_thread_join(&wpp->threads[i]);
    if (wpp->slots) free(wpp->slots);
    if (wpp->prep_tasks) free(wpp->prep_tasks);

    for (int i = 0; i < mb_height; i++)
    {
        if (wpp->row_ctxs[i].cur_line) free(wpp->row_ctxs[i].cur_line);
        bits_writer_destroy(&wpp->row_ctxs[i].bw);
    }
    free(wpp->row_ctxs);

    for (int i = 0; i <= mb_height; i++)
    {
        xavsplus_mutex_destroy(&wpp->row_sync[i].mutex);
        xavsplus_cond_destroy(&wpp->row_sync[i].cond);
    }
    free(wpp->row_sync);

    if (wpp->unavail_top) free(wpp->unavail_top);
    if (wpp->threads) free(wpp->threads);

    if (wpp->slices)
    {
        for (int i = 0; i < mb_height; i++)
        {
            if (wpp->slices[i].row_a) free(wpp->slices[i].row_a);
            if (wpp->slices[i].row_b) free(wpp->slices[i].row_b);
            bits_writer_destroy(&wpp->slices[i].bw);
        }
        free(wpp->slices);
    }

    xavsplus_mutex_destroy(&wpp->job_mutex);
    xavsplus_cond_destroy(&wpp->job_start_cv);
    xavsplus_cond_destroy(&wpp->job_done_cv);
    xavsplus_mutex_destroy(&wpp->bar_mutex);
    xavsplus_cond_destroy(&wpp->bar_cv);

    free(wpp);
    ctx->wpp = NULL;
}

//======================================================================================================================
// wpp_encode_row: 编码一个宏块行 (含波前同步)
//
// 从 encode_slice 提取, 修改:
//   - 使用每行独立的 bw/aenc/mb_left/cur_line
//   - top_line 使用共享只读 unavail_top
//   - 每个宏块编码前等待上一行的波前进度
//   - 每个宏块编码后信号当前行进度
//======================================================================
static void wpp_encode_row(wpp_state* wpp, encoder_ctx* ctx, int mb_y,
                           enc_frame* frame, int pic_type, int cur_qp)
{
    wpp_row_ctx*  rc        = &wpp->row_ctxs[mb_y];
    wpp_row_sync* prev_sync = &wpp->row_sync[mb_y];       // 上一行 (mb_y-1 对应 row_sync[mb_y])
    wpp_row_sync* curr_sync = &wpp->row_sync[mb_y + 1];   // 当前行

    // 两种位流组织方式:
    //   VLC: 单 slice —— 条带头在 encode_one_frame_wpp 写一次, 各行位级合并
    //        (VLC 逐比特确定, 合并后等价于 ST 逐宏块编码)
    //   AEC: 多条带 —— 每 slice_rows 行一个条带, 独立条带头 + 独立熵上下文, 按字节拼接
    //        (算术编码状态跨行连续, 位级合并会让解码器按单一上下文解析而错位)
    //        条带入口解码器重置 top/left 上下文, 因此条带首行 top 必须不可用,
    //        不跨行传播 cur_line —— 代价是条带边界 MV 预测变弱 (约 1~3% 码率),
    //        换来条带间零依赖, 可以真正并行。
    // 注: 条带分组只在 AEC (slice_mode) 下生效; VLC 必须保持单条带位级合并 (位精确锚点)
    int slice_mode = ctx->param.aec_enable;

    // 条带分组 (sliced-threads): 每 srows 行组成一个条带
    //   ry      = 本行在条带内的序号 (0 = 条带首行)
    //   is_head = 条带首行 (写条带头 / 重置熵上下文)
    //   is_tail = 条带末行 (flush 算术编码 + 字节对齐, 之后按字节拼接)
    //   srows==1 时 ry 恒 0, is_head/is_tail 恒 1 —— 即"每行一个条带"的旧行为
    //   条带的位流与 AEC 状态由首行条目承载 (hc), 条带内各行共享, 保证算术编码连续
    int srows   = (slice_mode && wpp->slice_rows > 1) ? wpp->slice_rows : 1;
    int ry      = (srows > 1) ? (mb_y % srows) : 0;
    int is_head = (ry == 0);
    int is_tail = 1;
    if (srows > 1)
    {
        int r1 = (mb_y - ry) + srows;                  // 本条带结束行 (不含)
        if (r1 > wpp->mb_height) r1 = wpp->mb_height;
        is_tail = (mb_y + 1 >= r1);
    }

    // 条带首行上下文条目: 承载整条带的位流写入器与算术编码器
    wpp_row_ctx*  hc   = &wpp->row_ctxs[mb_y - ry];
    bits_writer* bw   = slice_mode ? &hc->bw : &rc->bw;
    aec_encoder* aenc = slice_mode ? &hc->aenc : NULL;

    if (slice_mode && is_head)
    {
        bits_writer_set_prevent(bw, 1);          // 条带数据自身防止伪起始码
        int wp_flag = ctx->param.weight_pred_enable ? ctx->slice_wp_flag : 0;
        set_write_slice_header(bw, mb_y, &ctx->pic_hdr, pic_type != AVS_PIC_TYPE_I,
                               wp_flag, cur_qp, ctx->param.fixed_qp, ctx);
        bits_writer_make_byte_aligned(bw);
        aenc_reset(aenc);                        // 条带入口重置熵编码上下文
        hc->slice_qp_delta = 0;                  // 条带入口 prev_qp_delta 归零 (与解码器一致)
    }

    // 重置左边界上下文; 条带模式:
    //   条带首行 (ry=0) 与第二行 (ry=1): top/cur 双缓冲在条带入口都被解码器 reset,
    //     故两行都做全量重置 (对应 ST 帧内 mb_y==0 / mb_y==1 的语义)
    //   ry>=2: 解码器 cur_line 复用"两行前"的缓冲 (未清零), 逐 MB 拷贝该残留 (见下方循环)
    if (slice_mode)
    {
        if (ry <= 1)
            macroblock_reset_context(&rc->mb_left, rc->cur_line, ctx->mb_width);
        else
            macroblock_reset_left_context(&rc->mb_left);
    }
    else
        macroblock_reset_left_context(&rc->mb_left);

    // 模拟 ST 双缓冲 cur_line 残留 (ST 用 2 缓冲 mb_y%2 复用):
    //   行0 cur = mb_cur_line (上一帧最后偶数行的残留)
    //   行1 cur = mb_top_line (slice 起始 reset 为 unavail)
    //   行2+ cur = row mb_y-2 的数据 (2 行复用, 逐 MB 拷贝见 mb_x 循环)
    if (slice_mode)
    {
        // 条带首行: 不做 ST 双缓冲残留模拟 (解码器在条带入口重置, 无跨行状态)
    }
    else if (mb_y == 0)
    {
        int last_even = (ctx->mb_height - 1) & ~1;  // 上一帧 mb_cur_line 最后使用者
        memcpy(rc->cur_line, wpp->row_ctxs[last_even].cur_line,
               (size_t)ctx->mb_width * sizeof(mb_context));
    }
    else if (mb_y == 1)
    {
        macroblock_reset_context(&rc->mb_left, rc->cur_line, ctx->mb_width);
    }

    // 准备宏块编码上下文
    mb_encode_ctx mb_ctx;
    memset(&mb_ctx, 0, sizeof(mb_ctx));   // 与 ST 路径 encoder.c:1419 一致, 清零未显式设置的字段
    mb_ctx.dsp = &ctx->dsp;
    mb_ctx.bw = bw;
    mb_ctx.aenc = aenc;
    mb_ctx.aec_enable = ctx->param.aec_enable;
    mb_ctx.curr = frame;
    mb_ctx.ref[0] = ctx->ref_count > 0 ? ctx->ref_frames[0] : NULL;
    // 帧编码多参考: P 帧 ref_idx=1 指向更早参考帧 (与 ST 路径 encode_slice 一致)
    mb_ctx.ref[1] = ((pic_type == AVS_PIC_TYPE_B || pic_type == AVS_PIC_TYPE_P) && ctx->ref_count > 1)
                    ? ctx->ref_frames[1] : NULL;
    mb_ctx.ref_pad[0] = ctx->ref_pad[0];
    mb_ctx.ref_pad[1] = ctx->ref_pad[1];
    mb_ctx.ref_pad[2] = ctx->ref_pad[2];
    mb_ctx.ref_pad_stride[0] = ctx->ref_pad_stride[0];
    mb_ctx.ref_pad_stride[1] = ctx->ref_pad_stride[1];
    mb_ctx.ref_pad_stride[2] = ctx->ref_pad_stride[2];
    mb_ctx.ref_pad_bwd[0] = ctx->ref_pad_bwd[0];
    mb_ctx.ref_pad_bwd[1] = ctx->ref_pad_bwd[1];
    mb_ctx.ref_pad_bwd[2] = ctx->ref_pad_bwd[2];
    mb_ctx.ref_pad_bwd_stride[0] = ctx->ref_pad_bwd_stride[0];
    mb_ctx.ref_pad_bwd_stride[1] = ctx->ref_pad_bwd_stride[1];
    mb_ctx.ref_pad_bwd_stride[2] = ctx->ref_pad_bwd_stride[2];
    mb_ctx.fixed_qp = ctx->param.fixed_qp;
    mb_ctx.cur_qp = cur_qp;
    mb_ctx.prev_qp_delta = 0;
    mb_ctx.pic_type = pic_type;
    mb_ctx.frame_coding = 1;
    // AQ/MB-tree 偏移必须相对行起始 QP, 不能相对逐 MB 累积的 cur_qp (否则偏移被积分到 63)
    const int frame_base_qp = cur_qp;
    mb_ctx.pic_ref_flag = ctx->pic_hdr.pic_ref_flag;
    mb_ctx.skip_mode_flag = ctx->pic_hdr.skip_mode_flag;
    mb_ctx.weight_quant_enable = ctx->param.weight_quant_enable;
    mb_ctx.wqm = ctx->wqm_active ? ctx->wqm_buffer : NULL;
    mb_ctx.trellis_enable = ctx->param.trellis_enable;
    // RC 驱动量化偏置 (CBR/VBR 超支时压低, CQP/CRF 恒为 round)
    mb_ctx.qz_bias_inter = ctx->rc.cur_bias;
    mb_ctx.qz_bias_intra = ctx->rc.cur_bias_intra;
    mb_ctx.emergency_skip = (ctx->rc.emergency_level >= 1);
    // 加权预测参数 (从 encoder_ctx 传入)
    mb_ctx.slice_wp_flag = ctx->slice_wp_flag;
    mb_ctx.mb_wp_flag = ctx->mb_wp_flag;
    memcpy(mb_ctx.wp_luma_scale, ctx->wp_luma_scale, sizeof(mb_ctx.wp_luma_scale));
    memcpy(mb_ctx.wp_luma_delta, ctx->wp_luma_delta, sizeof(mb_ctx.wp_luma_delta));
    memcpy(mb_ctx.wp_chroma_scale, ctx->wp_chroma_scale, sizeof(mb_ctx.wp_chroma_scale));
    memcpy(mb_ctx.wp_chroma_delta, ctx->wp_chroma_delta, sizeof(mb_ctx.wp_chroma_delta));
    mb_ctx.left_mb = &rc->mb_left;
    // prev_qp_delta 在条带内跨宏块、跨行累积 (解码器只在条带头处清零),
    // 条带内后续行必须承接首行留下的值, 否则 qp_delta 的上下文建模与解码器错位
    mb_ctx.prev_qp_delta = slice_mode ? hc->slice_qp_delta : 0;
    // top_line: 跨行传播上一行的已编码上下文 (cur_line),
    // 使 MV 预测/帧内模式预测与 ST 单 slice 路径一致 (位精确前提)
    // 行 0 无上一行, 使用共享 unavail_top (全不可用)
    // 波前同步保证上一行 mb_x+1 已编码 (条带模式内同行由同一线程顺序编码), 读取安全
    // 条带模式: 条带首行 (ry=0) top 不可用, 条带内其余行与单 slice 语义一致
    int top_avail;
    if (srows > 1)
        top_avail = (ry > 0);
    else
        top_avail = (mb_y > 0 && !slice_mode);
    mb_ctx.top_line = top_avail ? wpp->row_ctxs[mb_y - 1].cur_line : wpp->unavail_top;
    mb_ctx.cur_line = rc->cur_line;
    mb_ctx.mb_width = ctx->mb_width;
    mb_ctx.skip_cbp_write = 0;   // 默认不跳过 cbp 写入 (仅 B 帧 I_8x8 VLC 路径会置 1)
    memset(mb_ctx.mvd_abs, 0, sizeof(mb_ctx.mvd_abs));

    // B 帧: 设置运动矢量缩放参数
    if (pic_type == AVS_PIC_TYPE_B && ctx->ref_count > 1)
    {
        enc_frame* b_frame = frame;
        mb_ctx.back_idx_xor = 1;
        int rd0 = (b_frame->poc - ctx->ref_frames[0]->poc + 512) & 511;
        int rd1 = (ctx->ref_frames[1]->poc - b_frame->poc + 512) & 511;
        if (rd0 == 0) rd0 = 2;
        if (rd1 == 0) rd1 = 2;
        mb_ctx.ref_dist[0] = rd0;
        mb_ctx.ref_dist[1] = rd1;
        mb_ctx.den_dist[0] = 512 / rd0;
        mb_ctx.den_dist[1] = 512 / rd1;
        mb_ctx.back_mv_scale[0] = rd1 * (512 / rd0);
        mb_ctx.back_mv_scale[1] = mb_ctx.back_mv_scale[2] = mb_ctx.back_mv_scale[3] = 0;
        mb_ctx.col_mvs = ctx->ref_frames[1]->col_mvs;
        mb_ctx.col_mb_width = ctx->mb_width;
    }
    else
    {
        // I/P 帧: 根据 POC 距离设置 ref_dist/den_dist (与 ST 路径 encode_slice 一致)
        // b39299b 在 ST 路径添加了动态计算, WPP 路径需同步, 否则 MT 不一致
        mb_ctx.back_idx_xor = 0;
        mb_ctx.back_mv_scale[0] = mb_ctx.back_mv_scale[1] = 0;
        mb_ctx.back_mv_scale[2] = mb_ctx.back_mv_scale[3] = 0;
        if (pic_type == AVS_PIC_TYPE_P && ctx->ref_count > 0 && ctx->ref_frames[0])
        {
            int rd0 = (ctx->curr_frame->poc - ctx->ref_frames[0]->poc + 512) & 511;
            if (rd0 == 0) rd0 = 2;
            int rd1 = rd0;
            if (ctx->ref_count > 1 && ctx->ref_frames[1])
            {
                rd1 = (ctx->curr_frame->poc - ctx->ref_frames[1]->poc + 512) & 511;
                if (rd1 == 0) rd1 = 4;
            }
            mb_ctx.ref_dist[0] = rd0;
            mb_ctx.ref_dist[1] = rd1;
            mb_ctx.den_dist[0] = 512 / rd0;
            mb_ctx.den_dist[1] = 512 / rd1;
        }
        else
        {
            mb_ctx.ref_dist[0] = mb_ctx.ref_dist[1] = 1;
            mb_ctx.den_dist[0] = mb_ctx.den_dist[1] = 512;
        }
        mb_ctx.col_mvs = NULL;
        mb_ctx.col_mb_width = ctx->mb_width;
    }

    // 逐宏块编码 (带波前同步)
    for (int mb_x = 0; mb_x < ctx->mb_width; mb_x++)
    {
        // 波前等待: 等待上一行的 mb_x+1 完成 (I 帧 top_right 依赖)
        // 条带模式下条带间无依赖, 不需要等待
        int needed = (mb_x < ctx->mb_width - 1) ? (mb_x + 2) : ctx->mb_width;
        if (!slice_mode)
            wpp_wait_progress(prev_sync, needed);

        // 模拟 ST 双缓冲 cur_line 残留: ST 的 cur_line 缓冲 2 行复用, I_8x8 等不显式设置
        // mvs[0][1] 的块残留 row mb_y-2 的值 (解码器依赖此行为)。WPP 每行独立缓冲, 残留
        // 来自上一帧 -> B_Direct MVP 偏差。波前同步已保证 row mb_y-2 的 mb_x 已完成, 逐 MB 拷贝。
        // 条带模式: 条带内 ry>=2 的行同样复用本行缓冲原地数据 (与解码器一致);
        //           ry<=1 的缓冲在条带入口已 reset, 不做残留模拟。
        if ((!slice_mode && mb_y >= 2) || (slice_mode && ry >= 2))
            rc->cur_line[mb_x] = wpp->row_ctxs[mb_y - 2].cur_line[mb_x];

        // 编码宏块
        mb_info* mb = &ctx->mb_array[mb_y * ctx->mb_width + mb_x];
        mb_ctx.mb_x = mb_x;
        mb_ctx.mb_y = mb_y;

        memset(mb, 0, sizeof(mb_info));
        mb->mb_x = mb_x;
        mb->mb_y = mb_y;
        mb->mb_index = mb_y * ctx->mb_width + mb_x;
        mb->pic_type = pic_type;

        // MB 级 VBV: 记录编码前 bits, 调整 QP (改进3)
        int bits_before = bits_writer_bits(bw);
        int adjusted_qp = ratecontrol_mb_vbv_adjust(&ctx->rc, mb_x, mb_y,
                                                    ctx->mb_width, ctx->mb_height, cur_qp);
        // AQ 自适应量化: 基于宏块方差调整 QP (与 ST 路径 encoder.c 一致)
        if (ctx->param.aq_mode == 1 && ctx->param.aq_strength > 0.0)
        {
            const uint8_t* mb_src = frame->planes[0] +
                                    mb_y * 16 * frame->strides[0] + mb_x * 16;
            int aq_offset = aq_compute_qp_offset(mb_src, frame->strides[0],
                                                  ctx->param.aq_strength, frame_base_qp);
            adjusted_qp = frame_base_qp + aq_offset;
            if (adjusted_qp < ctx->param.qp_min) adjusted_qp = ctx->param.qp_min;
            if (adjusted_qp > ctx->param.qp_max) adjusted_qp = ctx->param.qp_max;
        }
        // MB-tree QP 偏移: 基于传播代价调整 QP (被未来帧大量引用的 MB 降低 QP)
        // 与 ST 路径 encoder.c:1635-1641 一致, 修复 WPP 路径下 MB-tree 失效
        if (ctx->mbtree_active && ctx->mbtree_qp_offsets)
        {
            int mb_idx = mb_y * ctx->mb_width + mb_x;
            adjusted_qp = frame_base_qp + ctx->mbtree_qp_offsets[mb_idx];
            if (adjusted_qp < ctx->param.qp_min) adjusted_qp = ctx->param.qp_min;
            if (adjusted_qp > ctx->param.qp_max) adjusted_qp = ctx->param.qp_max;
        }
        mb->qp = adjusted_qp;

        if (pic_type == AVS_PIC_TYPE_I)
        {
            const uint8_t* src = frame->planes[0];
            int src_stride = frame->strides[0];
            const uint8_t* recon = frame->planes[0];
            int recon_stride = frame->strides[0];
            const uint8_t* src_cb = frame->planes[1];
            const uint8_t* src_cr = frame->planes[2];
            const uint8_t* recon_cb = frame->planes[1];
            const uint8_t* recon_cr = frame->planes[2];
            int c_stride = frame->strides[1];

            analyse_result_t result;
            analyse_intra_mb(&ctx->dsp, mb_x, mb_y, src, src_stride,
                             recon, recon_stride,
                             src_cb, src_cr, recon_cb, recon_cr, c_stride,
                             &result, cur_qp, ctx->mb_width, top_avail);

            mb->mb_type = 0;
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            macroblock_encode_i(&mb_ctx, mb);
        }
        else if (pic_type == AVS_PIC_TYPE_P)
        {
            const uint8_t* src = frame->planes[0];
            int src_stride = frame->strides[0];
            const uint8_t* ref = ctx->ref_frames[0]->planes[0];
            int ref_stride = ctx->ref_frames[0]->strides[0];
            // 多参考: 与 ST 路径一致, ref1 = 更早参考帧
            const uint8_t* ref1 = (ctx->ref_count > 1 && ctx->ref_frames[1])
                                  ? ctx->ref_frames[1]->planes[0] : NULL;
            int ref1_stride = (ctx->ref_count > 1 && ctx->ref_frames[1])
                              ? ctx->ref_frames[1]->strides[0] : 0;

            //==================================================================
            // CBR 紧急 L2: 整帧 P_Skip 化 (与 ST 路径 encoder.c 一致)
            // 跳过 ME/模式决策, 全部宏块走 P_Skip 语法, 等效降帧率
            //==================================================================
            if (ctx->rc.emergency_level >= 2)
            {
                mb->mb_type = 0;   // P_Skip
                mb->pic_type = pic_type;
                mv_t skip_mv = compute_skip_mv_p16x16(&mb_ctx);
                for (int b = 0; b < 4; b++)
                {
                    mb->mvs[0][b] = skip_mv;     // P_16x16 语义: 4 块同 MV
                    mb->ref_idx[0][b] = 0;
                }
                mb->cbp = 0;
                mb->qp = adjusted_qp;

                macroblock_encode_p(&mb_ctx, mb, 1);
            }
            else
            {
            analyse_result_t result;
            int search_range = ctx->param.me_range;
            // MVP 感知 ME: 与 ST 路径一致 (encoder.c), MVP 作为搜索中心与 MVD 代价基准
            mv_t mvp0 = macroblock_mvp_p16x16(&mb_ctx, 0);
            mv_t mvp1 = ref1 ? macroblock_mvp_p16x16(&mb_ctx, 1) : mvp0;
            // P_Skip 的实际 MV (无残差, 重建完全由它决定)
            mv_t skip_mv = compute_skip_mv_p16x16(&mb_ctx);
            // ME 搜索起点与 ST 路径一致
            // (实际编码的 MVD 在 macroblock_encode 中基于相邻 MV 中值预测, 与此无关)
            // 整帧 hpel 平面 (帧级设置阶段已计算完成, 未就绪为空句柄)
            analyse_inter_mb(&ctx->dsp, mb_x, mb_y, src, src_stride,
                             ref, ref_stride, ref1, ref1_stride,
                             ctx->param.width, ctx->param.height,
                             &result, cur_qp, search_range,
                             mvp0.x, mvp0.y, mvp1.x, mvp1.y,
                             mc_hpel_get(ctx->ref_frames[0]),
                             (ctx->ref_count > 1 && ctx->ref_frames[1])
                                 ? mc_hpel_get(ctx->ref_frames[1]) : mc_hpel_get(NULL),
                             ctx->param.fast_skip, skip_mv.x, skip_mv.y);

            // P_Skip 色度检查
            if (result.is_skip)
            {
                int cs_src = frame->strides[1];
                int cs_ref = ctx->ref_frames[0]->strides[1];
                const uint8_t* src_cu = frame->planes[1] + (mb_y * 8) * cs_src + (mb_x * 8);
                const uint8_t* ref_cu = ctx->ref_frames[0]->planes[1] + (mb_y * 8) * cs_ref + (mb_x * 8);
                const uint8_t* src_cv = frame->planes[2] + (mb_y * 8) * cs_src + (mb_x * 8);
                const uint8_t* ref_cv = ctx->ref_frames[0]->planes[2] + (mb_y * 8) * cs_ref + (mb_x * 8);

                int chroma_diff = 0;
                for (int j = 0; j < 8 && !chroma_diff; j++)
                    for (int i = 0; i < 8 && !chroma_diff; i++)
                    {
                        chroma_diff |= (src_cu[j * cs_src + i] != ref_cu[j * cs_ref + i]) |
                                       (src_cv[j * cs_src + i] != ref_cv[j * cs_ref + i]);
                    }

                if (chroma_diff)
                {
                    result.is_skip = 0;
                    result.mb_type = 1;
                }
            }

            // 注: L1 时 MVD 大的宏块转 P_Skip 实测有害 (PSNR 崩 13dB), 见 encoder.c

            mb->mb_type = result.mb_type;
            mb->pic_type = pic_type;
            memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 4);
            memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 4);
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            int is_skip = result.is_skip;
            macroblock_encode_p(&mb_ctx, mb, is_skip);
            }   // CBR 紧急 L2 else 分支结束

            // P 帧: 填充 col_mvs (按 mb_type 分区, 与解码器 MC_macroblock_P{16x8,8x16,8x8} 一致)
            if (frame->col_mvs)
            {
                enc_col_mvs* col = &frame->col_mvs[mb_y * ctx->mb_width + mb_x];
                int8_t col_ref = (mb->mb_type >= 5) ? -1 : 0;
                mv_t col_mvs[4];
                if (mb->mb_type == 4)  // P_8x8
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][2];
                    col_mvs[3] = mb->mvs[0][3];
                }
                else if (mb->mb_type == 2)  // P_16x8
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][1];
                    col_mvs[3] = mb->mvs[0][1];
                }
                else if (mb->mb_type == 3)  // P_8x16
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][0];
                    col_mvs[3] = mb->mvs[0][1];
                }
                else  // P_16x16 / P_Skip / I
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][0];
                    col_mvs[3] = mb->mvs[0][0];
                }
                // 多参考: 按分区到 8x8 块的映射传播实际 ref_idx (与 ST 路径一致,
                // B_Direct 时间缩放按 col ref_idx 取 bd_dist, 必须与实际参考一致)
                int8_t col_refs[4];
                if (col_ref < 0)
                {
                    for (int j = 0; j < 4; j++) col_refs[j] = -1;
                }
                else if (mb->mb_type == 4)      // P_8x8: 块 1:1
                {
                    col_refs[0] = (int8_t)mb->ref_idx[0][0];
                    col_refs[1] = (int8_t)mb->ref_idx[0][1];
                    col_refs[2] = (int8_t)mb->ref_idx[0][2];
                    col_refs[3] = (int8_t)mb->ref_idx[0][3];
                }
                else if (mb->mb_type == 2)      // P_16x8
                {
                    col_refs[0] = col_refs[1] = (int8_t)mb->ref_idx[0][0];
                    col_refs[2] = col_refs[3] = (int8_t)mb->ref_idx[0][1];
                }
                else if (mb->mb_type == 3)      // P_8x16
                {
                    col_refs[0] = col_refs[2] = (int8_t)mb->ref_idx[0][0];
                    col_refs[1] = col_refs[3] = (int8_t)mb->ref_idx[0][1];
                }
                else                            // P_16x16 / Skip
                {
                    col_refs[0] = col_refs[1] = col_refs[2] = col_refs[3] = (int8_t)mb->ref_idx[0][0];
                }
                for (int j = 0; j < 4; j++)
                {
                    col->ref_idxs[j] = col_refs[j];
                    col->mvs[j][0] = col_mvs[j].x;
                    col->mvs[j][1] = col_mvs[j].y;
                }
            }
        }
        else
        {
            //==================================================================
            // CBR 紧急 L2: B 帧整帧 B_Skip 化 (与 ST 路径 encoder.c 一致)
            //==================================================================
            if (ctx->rc.emergency_level >= 2)
            {
                mb->pic_type = pic_type;
                mb->cbp = 0;
                mb->qp = adjusted_qp;
                macroblock_encode_b(&mb_ctx, mb, 1);
            }
            else
            {
            // B 帧模式决策
            const uint8_t* src = frame->planes[0];
            int src_stride = frame->strides[0];
            const uint8_t* ref_fwd = ctx->ref_frames[0]->planes[0];
            int ref_fwd_stride = ctx->ref_frames[0]->strides[0];
            const uint8_t* ref_bwd = ctx->ref_frames[1]->planes[0];
            int ref_bwd_stride = ctx->ref_frames[1]->strides[0];

            analyse_result_t result;
            int search_range = ctx->param.me_range;
            // ME 搜索起点与 ST 路径一致: ST 传 (0,0,0,0) (encoder.c:1706)
            analyse_b_mb(&ctx->dsp, mb_x, mb_y, src, src_stride,
                         ref_fwd, ref_fwd_stride,
                         ref_bwd, ref_bwd_stride,
                         ctx->ref_pad[0], ctx->ref_pad_stride[0],
                         ctx->ref_pad_bwd[0], ctx->ref_pad_bwd_stride[0],
                         ctx->param.width, ctx->param.height,
                         ctx->ref_frames[1]->col_mvs, ctx->mb_width,
                         mb_ctx.ref_dist[0], mb_ctx.ref_dist[1],
                         ctx->ref_frames[1],
                         mb_ctx.back_mv_scale[0],
                         &result, cur_qp, search_range,
                         0, 0, 0, 0,
                         mc_hpel_get(ctx->ref_frames[0]),
                         mc_hpel_get(ctx->ref_frames[1]));

            mb->pic_type = pic_type;
            mb->b_mb_type = result.b_mb_type;
            mb->b_pred_flag = result.b_pred_flag;
            // B_8x8: 拷贝 4 个子块的预测方向和分区 MV (与 ST 路径 encoder.c 一致)。
            // 缺失此拷贝时 mb->b_pred_flags 保持 memset 的 0, 全部子块被当作
            // SB_Direct 编码 (MV=(0,0)), 与解码器 colocated 缩放推导的 Direct MV 不一致
            memcpy(mb->b_pred_flags, result.b_pred_flags, sizeof(int) * 4);
            if (result.b_mb_type == B_MB_8x8)
            {
                memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 8);
                memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 8);
            }
            // 与 ST 路径 encoder.c:1712-1714 一致: B 帧只显式设置 [0][0]/[1][0],
            // 其余分区保持 memset 后的 0 (避免 2x2->2x4 数组布局不匹配, 否则环路滤波
            // 读取 B_Direct 各分区 MV 时会与 ST 不一致)
            mb->mvs[0][0] = result.mvs[0][0];
            mb->mvs[1][0] = result.mvs[1][0];
            mb->ref_idx[0][0] = result.ref_idx[0][0];
            mb->ref_idx[1][0] = result.ref_idx[1][0];
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;
            // I_8x8 宏块: 拷贝帧内预测模式 (与 ST 路径 encoder.c:1783-1784 一致)
            // 缺失此拷贝会导致 B 帧 I_8x8 用默认 mode 0 而非分析的 DC, 编解码不一致
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;

            // 与 ST 路径 encoder.c:1785-1802 一致 (解码器 mc_macroblock_b16x16):
            // 未使用方向的 MV/ref_idx 必须清零, 否则后续宏块 MVP 计算会使用
            // 陈旧的邻居 MV, 导致 WPP 与 ST 的 B 帧编码不一致。
            if (!result.is_skip && result.b_mb_type >= B_MB_16x16_L0 && result.b_mb_type <= B_MB_16x16_SYM)
            {
                if (result.b_pred_flag == B_PRED_FWD)
                {
                    mb->mvs[1][0].x = 0; mb->mvs[1][0].y = 0;
                    mb->ref_idx[1][0] = -1;
                }
                else if (result.b_pred_flag == B_PRED_BCK)
                {
                    mb->mvs[0][0].x = 0; mb->mvs[0][0].y = 0;
                    mb->ref_idx[0][0] = -1;
                }
            }

            int is_skip = result.is_skip;
            macroblock_encode_b(&mb_ctx, mb, is_skip);
            }   // CBR 紧急 L2 else 分支结束
        }

        // 更新 QP (宏块编码后可能因 qp_delta 变化)
        cur_qp = mb_ctx.cur_qp;

        // MB 级 VBV: 更新已用 bits (改进3, 原子操作线程安全)
        int mb_bits = bits_writer_bits(bw) - bits_before;
        ratecontrol_mb_vbv_update(&ctx->rc, mb_bits, mb->cbp);

        // AEC: 每个非本条带最后一个宏块后写入 stuffing bit = 0
        // (解码器逐宏块读 stuffing bit, 读到 1 即认为条带结束; 条带内跨行时该行的最后一个
        //  宏块不是条带末尾, 因此仍要写 0, 否则条带会被提前截断)
        if (aenc && (mb_x < ctx->mb_width - 1 || !is_tail))
        {
            aenc_stuffing_bit(aenc, 0);
        }

        // 发布当前行进度 (Interlocked 为全屏障: 之前写入的宏块上下文/像素对本行读者可见)
        wpp_signal_progress(curr_sync, mb_x + 1);
    }

    // AEC 刷新与字节对齐只在条带末行执行: 条带内各行共享同一个算术编码流
    // (中途 flush 会截断算术编码状态, 使后续行无法解码)
    if (slice_mode)
    {
        if (is_tail)
        {
            aenc_flush(aenc);
            bits_writer_make_byte_aligned(bw);
        }
        // 承接本条带累积的 prev_qp_delta, 供条带内下一行使用
        hc->slice_qp_delta = mb_ctx.prev_qp_delta;
    }

    // 单 slice 模式 (VLC): 不进行行级字节对齐, 位流在 encode_one_frame_wpp 中按位合并
    // (对齐会引入填充位, 破坏连续 slice 的解码)
    // 条带模式: 只有条带末行完成后整条带的比特数才确定
    if (!slice_mode || is_tail)
        hc->row_bits = bits_writer_bits(bw);
}

//======================================================================================================================
// wpp_encode_row_field: 编码一个"场"宏块行 (含波前同步)
//
// 与 wpp_encode_row 的差异 (场几何):
//   - 像素访问: 源/重建为 planes + parity*stride, 步长 2*stride (隔行)
//   - 参考: 使用 ctx->ref_pad_field[0] (场 padded 平面, 已含 MC_PAD 偏移), 不使用整帧 hpel
//   - mb_ctx: frame_coding=0 + 场参数; mb_array 按"场内行号"复用 (两场各自覆盖)
//   - col_mvs / MB-VBV 使用场偏移
//   - 仅需 I 场与 P 场 (B 场由帧级线程池处理)
// 行间上下文: 行 0 无上一行 (top 不可用); 行>=1 传播上一行的 cur_line;
//   cur_line 残留按 ST 双缓冲语义模拟 (行0 复用上一场最后偶数行, 行1 重置)。
//======================================================================
static void wpp_encode_row_field(wpp_state* wpp, encoder_ctx* ctx, int mb_y,
                                 enc_frame* frame, const wpp_field_desc* fd, int cur_qp)
{
    wpp_row_ctx*  rc        = &wpp->row_ctxs[mb_y];
    wpp_row_sync* prev_sync = &wpp->row_sync[mb_y];       // 上一行
    wpp_row_sync* curr_sync = &wpp->row_sync[mb_y + 1];   // 当前行

    bits_writer* bw = &rc->bw;

    const int field_parity    = fd->field_parity;
    const int field_idx       = fd->field_idx;
    const int mb_height_field = fd->mb_height_field;
    const int field_pic_type  = fd->field_pic_type;

    // 场几何参数
    const int field_stride_y = frame->strides[0] * 2;
    const int field_off_y    = field_parity * frame->strides[0];
    const int field_stride_c = frame->strides[1] * 2;
    const int field_off_c    = field_parity * frame->strides[1];
    const int pic_h_field    = ctx->coded_height / 2;
    const int col_off        = field_idx * ctx->mb_width * mb_height_field;

    macroblock_reset_left_context(&rc->mb_left);

    // 模拟 ST 场路径的双缓冲 cur_line 残留
    //   行0 cur = 上一场最后偶数行的数据 (ST 复用 mb_cur_line)
    //   行1 cur = 复位为不可用 (ST 此时指向已 reset 的 mb_top_line)
    //   行2+ cur = 行 mb_y-2 的数据 (2 行复用, 逐 MB 拷贝见下方循环)
    if (mb_y == 0)
    {
        int last_even = (mb_height_field - 1) & ~1;
        memcpy(rc->cur_line, wpp->row_ctxs[last_even].cur_line,
               (size_t)ctx->mb_width * sizeof(mb_context));
    }
    else if (mb_y == 1)
    {
        macroblock_reset_context(&rc->mb_left, rc->cur_line, ctx->mb_width);
    }

    // 准备宏块编码上下文
    mb_encode_ctx mb_ctx;
    memset(&mb_ctx, 0, sizeof(mb_ctx));
    mb_ctx.dsp = &ctx->dsp;
    mb_ctx.bw = bw;
    mb_ctx.aenc = NULL;                       // 场波前仅 VLC
    mb_ctx.aec_enable = 0;
    mb_ctx.curr = frame;
    // 参考帧指针: 第二场按 P 场编码时 ref_pad_field[0] 指向"当前帧第一场",
    // 故 ref[0] 必须指向当前帧 (否则 NULL 会让 macroblock_encode_p 漏写 cbp/qp_delta/残差)
    if (field_pic_type == AVS_PIC_TYPE_P && field_idx == 1)
        mb_ctx.ref[0] = frame;
    else
        mb_ctx.ref[0] = ctx->ref_count > 0 ? ctx->ref_frames[0] : NULL;
    mb_ctx.ref[1] = NULL;
    mb_ctx.fixed_qp = ctx->param.fixed_qp;
    mb_ctx.cur_qp = cur_qp;
    mb_ctx.prev_qp_delta = 0;
    mb_ctx.pic_type = field_pic_type;
    mb_ctx.frame_coding = 0;                  // 场编码
    mb_ctx.pic_ref_flag = ctx->pic_hdr.pic_ref_flag;
    mb_ctx.skip_mode_flag = ctx->pic_hdr.skip_mode_flag;
    mb_ctx.weight_quant_enable = ctx->param.weight_quant_enable;
    mb_ctx.wqm = ctx->wqm_active ? ctx->wqm_buffer : NULL;
    mb_ctx.trellis_enable = ctx->param.trellis_enable;
    mb_ctx.qz_bias_inter = ctx->rc.cur_bias;
    mb_ctx.qz_bias_intra = ctx->rc.cur_bias_intra;
    mb_ctx.emergency_skip = (ctx->rc.emergency_level >= 1);
    mb_ctx.slice_wp_flag = ctx->slice_wp_flag;
    mb_ctx.mb_wp_flag = ctx->mb_wp_flag;
    memcpy(mb_ctx.wp_luma_scale, ctx->wp_luma_scale, sizeof(mb_ctx.wp_luma_scale));
    memcpy(mb_ctx.wp_luma_delta, ctx->wp_luma_delta, sizeof(mb_ctx.wp_luma_delta));
    memcpy(mb_ctx.wp_chroma_scale, ctx->wp_chroma_scale, sizeof(mb_ctx.wp_chroma_scale));
    memcpy(mb_ctx.wp_chroma_delta, ctx->wp_chroma_delta, sizeof(mb_ctx.wp_chroma_delta));
    mb_ctx.left_mb = &rc->mb_left;
    mb_ctx.top_line = (mb_y > 0) ? wpp->row_ctxs[mb_y - 1].cur_line : wpp->unavail_top;
    mb_ctx.cur_line = rc->cur_line;
    mb_ctx.mb_width = ctx->mb_width;
    mb_ctx.skip_cbp_write = 0;
    // 与 ST 场路径一致: 非首行重置 mvd_a (解码器 decode_slice_P_AEC 行间行为)
    memset(mb_ctx.mvd_abs, 0, sizeof(mb_ctx.mvd_abs));

    // 场参数
    mb_ctx.back_idx_xor = 0;
    mb_ctx.back_mv_scale[0] = mb_ctx.back_mv_scale[1] = 0;
    mb_ctx.back_mv_scale[2] = mb_ctx.back_mv_scale[3] = 0;
    mb_ctx.col_mvs = NULL;
    mb_ctx.col_mb_width = ctx->mb_width;
    mb_ctx.field_parity = field_parity;
    mb_ctx.field_idx = field_idx;
    mb_ctx.mb_height_field = mb_height_field;
    mb_ctx.field_stride_mult = 2;
    mb_ctx.cur_ref_idx = 0;    // 第一阶段: 固定 ref_idx=0
    for (int p = 0; p < 3; p++)
        mb_ctx.field_plane_offset[p] = field_parity * frame->strides[p];
    for (int f = 0; f < 4; f++)
    {
        for (int p = 0; p < 3; p++)
        {
            mb_ctx.ref_pad_field[f][p] = ctx->ref_pad_field[f][p];
            mb_ctx.ref_pad_field_stride[f][p] = ctx->ref_pad_field_stride[f][p];
        }
        mb_ctx.ref_dist_field[f] = ctx->ref_dist_field[f];
        mb_ctx.den_dist_field[f] = ctx->den_dist_field[f];
    }
    // I/P 场: ref_dist 源自场参考距离 (P 场同极性=0/异极性=1)
    if (field_pic_type == AVS_PIC_TYPE_P)
    {
        mb_ctx.ref_dist[0] = ctx->ref_dist_field[0];
        mb_ctx.ref_dist[1] = ctx->ref_dist_field[1];
        mb_ctx.den_dist[0] = ctx->den_dist_field[0];
        mb_ctx.den_dist[1] = ctx->den_dist_field[1];
    }
    else
    {
        mb_ctx.ref_dist[0] = mb_ctx.ref_dist[1] = 1;
        mb_ctx.den_dist[0] = mb_ctx.den_dist[1] = 512;
    }

    // 逐宏块编码 (带波前同步)
    for (int mb_x = 0; mb_x < ctx->mb_width; mb_x++)
    {
        // 波前等待: 等待上一行的 mb_x+1 完成 (无锁自旋)
        int needed = (mb_x < ctx->mb_width - 1) ? (mb_x + 2) : ctx->mb_width;
        wpp_wait_progress(prev_sync, needed);

        // 模拟 ST 双缓冲 cur_line 残留 (行 mb_y-2 的值)
        if (mb_y >= 2)
            rc->cur_line[mb_x] = wpp->row_ctxs[mb_y - 2].cur_line[mb_x];

        mb_info* mb = &ctx->mb_array[mb_y * ctx->mb_width + mb_x];
        mb_ctx.mb_x = mb_x;
        mb_ctx.mb_y = mb_y;

        memset(mb, 0, sizeof(mb_info));
        mb->mb_x = mb_x;
        mb->mb_y = mb_y;
        mb->mb_index = mb_y * ctx->mb_width + mb_x;
        mb->pic_type = field_pic_type;

        // MB 级 VBV: 场编码的 mb_y 需加场偏移
        int bits_before = bits_writer_bits(bw);
        int effective_mb_y = mb_y + field_idx * mb_height_field;
        mb->qp = ratecontrol_mb_vbv_adjust(&ctx->rc, mb_x, effective_mb_y,
                                           ctx->mb_width, ctx->mb_height, cur_qp);

        if (field_pic_type == AVS_PIC_TYPE_I)
        {
            // I 场: 帧内模式决策 (场步长)
            const uint8_t* src   = frame->planes[0] + field_off_y;
            const uint8_t* recon = frame->planes[0] + field_off_y;
            const uint8_t* src_cb   = frame->planes[1] + field_off_c;
            const uint8_t* src_cr   = frame->planes[2] + field_off_c;
            const uint8_t* recon_cb = frame->planes[1] + field_off_c;
            const uint8_t* recon_cr = frame->planes[2] + field_off_c;

            analyse_result_t result;
            analyse_intra_mb(&ctx->dsp, mb_x, mb_y, src, field_stride_y,
                             recon, field_stride_y,
                             src_cb, src_cr, recon_cb, recon_cr, field_stride_c,
                             &result, cur_qp, ctx->mb_width, mb_y > 0);

            mb->mb_type = 0;   // I_8x8
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;
            mb->cbp = result.cbp;
            mb->qp = cur_qp;

            macroblock_encode_i(&mb_ctx, mb);
        }
        else
        {
            // P 场: 帧间模式决策 (参考场 padded 平面, 不使用整帧 hpel)
            const uint8_t* src = frame->planes[0] + field_off_y;
            const uint8_t* ref = ctx->ref_pad_field[0][0] + MC_PAD * ctx->ref_pad_field_stride[0][0] + MC_PAD;
            int ref_stride = ctx->ref_pad_field_stride[0][0];

            analyse_result_t result;
            int search_range = ctx->param.me_range;
            mv_t mvp0 = macroblock_mvp_p16x16(&mb_ctx, 0);
            mv_t skip_mv = compute_skip_mv_p16x16(&mb_ctx);
            analyse_inter_mb(&ctx->dsp, mb_x, mb_y, src, field_stride_y,
                             ref, ref_stride, NULL, 0,
                             ctx->param.width, pic_h_field,
                             &result, cur_qp, search_range,
                             mvp0.x, mvp0.y, mvp0.x, mvp0.y,
                             mc_hpel_get(NULL), mc_hpel_get(NULL), ctx->param.fast_skip,
                             skip_mv.x, skip_mv.y);

            // P_Skip 色度检查
            if (result.is_skip)
            {
                const uint8_t* src_cu = frame->planes[1] + field_off_c + (mb_y * 8) * field_stride_c + (mb_x * 8);
                const uint8_t* ref_cu = ctx->ref_pad_field[0][1] + MC_PAD * ctx->ref_pad_field_stride[0][1] + MC_PAD + (mb_y * 8) * ctx->ref_pad_field_stride[0][1] + (mb_x * 8);
                const uint8_t* src_cv = frame->planes[2] + field_off_c + (mb_y * 8) * field_stride_c + (mb_x * 8);
                const uint8_t* ref_cv = ctx->ref_pad_field[0][2] + MC_PAD * ctx->ref_pad_field_stride[0][2] + MC_PAD + (mb_y * 8) * ctx->ref_pad_field_stride[0][2] + (mb_x * 8);

                int chroma_diff = 0;
                for (int j = 0; j < 8 && !chroma_diff; j++)
                    for (int i = 0; i < 8 && !chroma_diff; i++)
                    {
                        chroma_diff |= (src_cu[j * field_stride_c + i] != ref_cu[j * ctx->ref_pad_field_stride[0][1] + i]) |
                                       (src_cv[j * field_stride_c + i] != ref_cv[j * ctx->ref_pad_field_stride[0][2] + i]);
                    }

                if (chroma_diff)
                {
                    result.is_skip = 0;
                    result.mb_type = 1;  // P_16x16
                }
            }

            mb->mb_type = result.mb_type;
            mb->pic_type = field_pic_type;
            memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 4);
            memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 4);
            mb->cbp = result.cbp;
            mb->qp = cur_qp;

            int is_skip = result.is_skip;
            macroblock_encode_p(&mb_ctx, mb, is_skip);

            // 填充 col_mvs (加场偏移, 与 ST 场路径一致)
            if (frame->col_mvs)
            {
                enc_col_mvs* col = &frame->col_mvs[col_off + mb_y * ctx->mb_width + mb_x];
                int8_t col_ref = (mb->mb_type >= 5) ? -1 : 0;
                mv_t col_mvs[4];
                if (col_ref < 0)
                {
                    for (int j = 0; j < 4; j++) { col_mvs[j].x = 0; col_mvs[j].y = 0; }
                }
                else if (mb->mb_type == 4)      // P_8x8
                {
                    col_mvs[0] = mb->mvs[0][0]; col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][2]; col_mvs[3] = mb->mvs[0][3];
                }
                else if (mb->mb_type == 2)      // P_16x8
                {
                    col_mvs[0] = mb->mvs[0][0]; col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][1]; col_mvs[3] = mb->mvs[0][1];
                }
                else if (mb->mb_type == 3)      // P_8x16
                {
                    col_mvs[0] = mb->mvs[0][0]; col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][0]; col_mvs[3] = mb->mvs[0][1];
                }
                else                            // P_16x16 / P_Skip
                {
                    col_mvs[0] = mb->mvs[0][0]; col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][0]; col_mvs[3] = mb->mvs[0][0];
                }
                int8_t col_refs[4];
                if (col_ref < 0)
                {
                    for (int j = 0; j < 4; j++) col_refs[j] = -1;
                }
                else if (mb->mb_type == 4)
                {
                    col_refs[0] = (int8_t)mb->ref_idx[0][0];
                    col_refs[1] = (int8_t)mb->ref_idx[0][1];
                    col_refs[2] = (int8_t)mb->ref_idx[0][2];
                    col_refs[3] = (int8_t)mb->ref_idx[0][3];
                }
                else if (mb->mb_type == 2)
                {
                    col_refs[0] = col_refs[1] = (int8_t)mb->ref_idx[0][0];
                    col_refs[2] = col_refs[3] = (int8_t)mb->ref_idx[0][1];
                }
                else if (mb->mb_type == 3)
                {
                    col_refs[0] = col_refs[2] = (int8_t)mb->ref_idx[0][0];
                    col_refs[1] = col_refs[3] = (int8_t)mb->ref_idx[0][1];
                }
                else
                {
                    col_refs[0] = col_refs[1] = col_refs[2] = col_refs[3] = (int8_t)mb->ref_idx[0][0];
                }
                for (int j = 0; j < 4; j++)
                {
                    col->ref_idxs[j] = col_refs[j];
                    col->mvs[j][0] = col_mvs[j].x;
                    col->mvs[j][1] = col_mvs[j].y;
                }
            }
        }

        // 注: 与 ST 场路径一致, 不在宏块间传播 cur_qp (ST encode_slice_field 不更新)

        int mb_bits = bits_writer_bits(bw) - bits_before;
        ratecontrol_mb_vbv_update(&ctx->rc, mb_bits, mb->cbp);

        // 发布当前行进度
        wpp_signal_progress(curr_sync, mb_x + 1);
    }

    rc->row_bits = bits_writer_bits(bw);
}

//======================================================================================================================
// 参考帧准备: 主线程分配缓冲 (一次性), 工作线程并行填充
//======================================================================

// 为参考帧分配 pad / hpel 缓冲 (不填充内容)
// 返回 1 = 需要并行填充, 0 = 已就绪或分配失败 (行为与原 frame_ensure_ref_pad 一致)
static int wpp_prep_reserve_ref(enc_frame* ref, int mb_width, int mb_height)
{
    if (!ref || ref->pad_ready)
        return 0;
    if (frame_alloc_pad(ref, mb_width, mb_height, MC_PAD) != 0)
        return 0;                          // 分配失败: pad 保持 NULL (与原实现一致)
    // subme=0: MV 全为整数像素, 跳过半像素平面分配与填充 (空平面 -> hpel_ready 恒 0,
    // mc_hpel_get 返回空句柄 -> 分数 MC 走逐块插值回退, 位精确等价); 阶段 4/5/6 任务
    // 因 planes 为 NULL 自动跳过
    if (g_mc_subme > 0 && frame_alloc_hpel_ex(ref, MC_PAD, 0) == 0)
        mc_hpel_border_clear(ref);         // 只清计算不覆写的边界单元 (等价整缓冲 memset)
    return 1;
}

// 把 [lo, lo+rows) 切成 nb 段, 逐段追加为任务
static int wpp_prep_add(wpp_state* wpp, int count, enc_frame* ref, int stage,
                        int lo, int rows, int nb)
{
    for (int i = 0; i < nb && count < wpp->prep_cap; i++)
    {
        int a = lo + rows * i / nb;
        int b = lo + rows * (i + 1) / nb;
        if (b <= a)
            continue;
        wpp->prep_tasks[count].ref = ref;
        wpp->prep_tasks[count].stage = stage;
        wpp->prep_tasks[count].y0 = a;
        wpp->prep_tasks[count].y1 = b;
        count++;
    }
    return count;
}

// 生成三阶段任务表
//   阶段0: Y/U/V 边界扩展 (输出行 [-MC_PAD, pad_h + MC_PAD))
//   阶段1: hpel PH / PV
//   阶段2: hpel PD (依赖阶段1)
static void wpp_prep_build(wpp_state* wpp, enc_frame* const* refs, int nref)
{
    int nb = wpp->nthreads;
    int count = 0;
    wpp->prep_ofs[0] = 0;

    if (nref <= 0 || !refs)
    {
        wpp->prep_ofs[1] = wpp->prep_ofs[2] = wpp->prep_ofs[3] = 0;
        return;
    }

    for (int r = 0; r < nref; r++)
    {
        enc_frame* ref = refs[r];
        int pad_h  = (ref->height + 15) & ~15;
        int ch_pad = (ref->chroma_height + 15) & ~15;
        count = wpp_prep_add(wpp, count, ref, 0, -MC_PAD, pad_h + 2 * MC_PAD, nb);
        count = wpp_prep_add(wpp, count, ref, 1, -MC_PAD, ch_pad + 2 * MC_PAD, nb);
        count = wpp_prep_add(wpp, count, ref, 2, -MC_PAD, ch_pad + 2 * MC_PAD, nb);
    }
    wpp->prep_ofs[1] = count;

    for (int r = 0; r < nref; r++)
    {
        enc_frame* ref = refs[r];
        if (!ref->hpel[0] || !ref->hpel8[0])
            continue;
        count = wpp_prep_add(wpp, count, ref, 4, -2, ref->height + 5, nb);      // PH [-2, h+2]
        count = wpp_prep_add(wpp, count, ref, 5, 0, ref->height + 1, nb);       // PV [0, h]
    }
    wpp->prep_ofs[2] = count;

    for (int r = 0; r < nref; r++)
    {
        enc_frame* ref = refs[r];
        if (!ref->hpel[0] || !ref->hpel8[0])
            continue;
        count = wpp_prep_add(wpp, count, ref, 6, 0, ref->height + 1, nb);       // PD [0, h]
    }
    wpp->prep_ofs[3] = count;
}

//======================================================================================================================
// encode_one_frame_wpp: WPP 帧编码编排
//======================================================================
int encode_one_frame_wpp(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                           int frame_complexity, xavsplus_packet* pic_out_list, int* out_count)
{
    wpp_state* wpp = ctx->wpp;
    if (!wpp)
        return -1;

    enc_frame* saved_curr = ctx->curr_frame;
    ctx->curr_frame = frame;

    // 码率控制选择 QP (2-pass pass2 使用规划 QP)
    int qp = encoder_select_qp(ctx, pic_type, frame_complexity);

    // MB 级 VBV 帧级初始化 (改进3)
    ratecontrol_mb_vbv_init(&ctx->rc, qp, ctx->mb_count,
                            (double)ctx->rc.mb_vbv_frame_target);

    // 初始化图像头
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, pic_type, qp);
    ctx->pic_hdr.pic_distance = ctx->display_count & 0xFF;

    // 重置主位流写入器 (用于帧头 + 行合并)
    bits_writer_reset(&ctx->bw, ctx->mb_count * 256 * 8 + 1024 * 8);

    // 写入序列头 (仅第 1 帧)
    if (ctx->frame_count == 0)
    {
        bits_writer_set_prevent(&ctx->bw, 0);
        set_write_sequence_header(&ctx->bw, &ctx->seq_hdr);
    }

    // 写入图像头
    // 图像头需要伪起始码防止 (GB/T 20090.16 附录A)
    bits_writer_set_prevent(&ctx->bw, 1);
    if (pic_type == AVS_PIC_TYPE_I)
        set_write_picture_header_i(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    else
        set_write_picture_header_pb(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    // 显式写入 stop bit (与 ST 路径 encoder.c line 1249 一致)
    // 防止图像头恰好字节对齐时解码器 bits_reader_exhausted 误判
    bits_writer_write1(&ctx->bw, 1);

    // VLC 单 slice: 整帧写入一个条带头 (start code 低 8 位 = 0, 与 ST encode_slice 一致)
    // AEC 多 slice: 条带头由 wpp_encode_row 在每个条带起点写入, 这里不写
    // 加权预测检测在 slice header 前执行一次 (结果与每行一致)
    int is_pb           = (pic_type != AVS_PIC_TYPE_I);
    int slice_weight_flag = 0;
    if (ctx->param.weight_pred_enable && pic_type != AVS_PIC_TYPE_I && ctx->ref_count > 0)
    {
        uint8_t ls, cs; int8_t ld, cd;
        if (detect_fade_and_compute_wp(ctx->curr_frame, ctx->ref_frames[0],
                                        &ls, &ld, &cs, &cd))
        {
            ctx->slice_wp_flag = 1;
            ctx->mb_wp_flag = 0;
            ctx->wp_luma_scale[0] = ls;
            ctx->wp_luma_delta[0] = ld;
            ctx->wp_chroma_scale[0] = cs;
            ctx->wp_chroma_delta[0] = cd;
            ctx->wp_luma_scale[1] = 32;
            ctx->wp_luma_delta[1] = 0;
            ctx->wp_chroma_scale[1] = 32;
            ctx->wp_chroma_delta[1] = 0;
            slice_weight_flag = 1;
        }
        else
        {
            ctx->slice_wp_flag = 0;
        }
    }
    // 条带头需要伪起始码防止 (GB/T 20090.16 附录A)
    // AEC 多 slice 模式下条带头逐行写 (见 wpp_encode_row), 这里跳过
    bits_writer_set_prevent(&ctx->bw, 1);
    if (!ctx->param.aec_enable)
        set_write_slice_header(&ctx->bw, 0, &ctx->pic_hdr, is_pb,
                               slice_weight_flag, qp, ctx->param.fixed_qp, ctx);

    // P/B 帧: 前向参考帧 padded 缓冲 + 整帧 hpel 平面的分配在主流线程完成,
    // 实际填充 (缺页/计算密集) 交给常驻工作线程并行执行 (见 prep 任务表)。
    // 建立非拥有别名 (ctx->ref_pad*) 供本帧所有工作线程只读。
    enc_frame* prep_refs[2];
    int n_prep_refs = 0;
    if (pic_type != AVS_PIC_TYPE_I && ctx->ref_count > 0 && ctx->ref_frames[0])
    {
        if (wpp_prep_reserve_ref(ctx->ref_frames[0], ctx->mb_width, ctx->mb_height))
            prep_refs[n_prep_refs++] = ctx->ref_frames[0];
        for (int i = 0; i < 3; i++)
        {
            ctx->ref_pad[i]        = ctx->ref_frames[0]->pad[i];
            ctx->ref_pad_stride[i] = ctx->ref_frames[0]->pad_stride[i];
        }
    }

    // B 帧: 后向参考帧同上建立别名
    // P 帧多参考: ref_idx=1 指向 ref_frames[1], 同样使用 ref_pad_bwd (与 ST 路径一致)
    if ((pic_type == AVS_PIC_TYPE_B || pic_type == AVS_PIC_TYPE_P) &&
        ctx->ref_count > 1 && ctx->ref_frames[1])
    {
        // 与 ref_frames[0] 为同一帧时 (scenecut 合并) 已在上方登记过, 不重复建任务
        if (ctx->ref_frames[1] != ctx->ref_frames[0] &&
            wpp_prep_reserve_ref(ctx->ref_frames[1], ctx->mb_width, ctx->mb_height))
            prep_refs[n_prep_refs++] = ctx->ref_frames[1];
        for (int i = 0; i < 3; i++)
        {
            ctx->ref_pad_bwd[i]        = ctx->ref_frames[1]->pad[i];
            ctx->ref_pad_bwd_stride[i] = ctx->ref_frames[1]->pad_stride[i];
        }
    }

    // P 帧: 设置 bd_dist
    if (pic_type == AVS_PIC_TYPE_P && ctx->ref_count > 0 && ctx->ref_frames[0])
    {
        int rd0 = (frame->poc - ctx->ref_frames[0]->poc + 512) & 511;
        if (rd0 == 0) rd0 = 2;
        int rd1 = rd0;
        if (ctx->ref_count > 1 && ctx->ref_frames[1])
        {
            rd1 = (frame->poc - ctx->ref_frames[1]->poc + 512) & 511;
            if (rd1 == 0) rd1 = 4;
        }
        frame->bd_dist[0][0] = 16384 / rd0;
        frame->bd_dist[0][1] = 16384 / rd1;
    }

    // P/I 帧: 分配 col_mvs
    if (pic_type != AVS_PIC_TYPE_B)
    {
        frame_alloc_col_mvs(frame, ctx->mb_count);
    }

    // === WPP 初始化 ===
    // 重置每行同步状态
    xavsplus_atomic_store(&wpp->row_sync[0].progress, ctx->mb_width);  // 虚拟第0行: 已完成
    for (int i = 1; i <= wpp->mb_height; i++)
        xavsplus_atomic_store(&wpp->row_sync[i].progress, 0);

    // 重置每行位流写入器
    // 条带分组: 目标条带数 = 逻辑线程数 (每条带独立 AEC 流, 条带数 >= 线程数才有并行度)
    //   条带行数 srows = ceil(mb_height / nthreads); 实际条带数 = ceil(mb_height / srows)
    //   srows>1 时条带内多行共享首行的位流/AEC; VLC (单条带波前) 恒为 1
    //   注: 条带越少, 条带边界丢的上下文预测越少 (码率越低), 但并行度越差
    int frame_slice_rows = 1;
    if (ctx->param.aec_enable)
    {
        int nsl = wpp->nthreads;
        if (nsl > wpp->mb_height) nsl = wpp->mb_height;
        if (nsl < 1) nsl = 1;
        frame_slice_rows = (wpp->mb_height + nsl - 1) / nsl;
        if (frame_slice_rows < 1) frame_slice_rows = 1;
    }
    wpp->slice_rows = frame_slice_rows;

    int row_buf_bits = ctx->mb_width * 256 * 8 * frame_slice_rows;
    for (int i = 0; i < wpp->mb_height; i++)
    {
        bits_writer_reset(&wpp->row_ctxs[i].bw, row_buf_bits);
        bits_writer_set_prevent(&wpp->row_ctxs[i].bw, 0);   // 禁用 bit-level stuffing (与解码器不兼容)
        wpp->row_ctxs[i].slice_qp_delta = 0;
        if (ctx->param.aec_enable)
            aenc_init(&wpp->row_ctxs[i].aenc, &wpp->row_ctxs[i].bw);
    }

    // 设置行号分配
    xavsplus_atomic_store(&wpp->next_row, 0);

    // 生成本帧的参考帧准备任务表 (主线程分配缓冲后, 由工作线程并行填充)
    wpp_prep_build(wpp, prep_refs, n_prep_refs);

    // === 分发帧作业: 参考帧准备 (并行, 含阶段屏障) -> 波前编码所有行 ===
    wpp_job_arg jarg;
    jarg.ctx = ctx;
    jarg.frame = frame;
    jarg.pic_type = pic_type;
    jarg.qp = qp;
    jarg.fd = NULL;
    jarg.row_count = wpp->mb_height;
    wpp_run_job(wpp, wpp_frame_job, &jarg);

    // 参考帧准备完成: 置就绪标志 (之后 ST 路径的 ensure 直接命中)
    for (int i = 0; i < n_prep_refs; i++)
    {
        prep_refs[i]->pad_ready = 1;
        if (prep_refs[i]->hpel[0] && prep_refs[i]->hpel8[0])
            prep_refs[i]->hpel_ready = 1;
    }

    // 环路滤波 (整帧, 只依赖 mb_array/重建像素) 与 码流合并/输出 互不相关:
    // 把滤波交给一个工作线程, 主线程同时合并位流, 末尾再同步
    if (!ctx->param.loop_filter_disable)
    {
        wpp_lf_arg lfa;
        lfa.ctx = ctx;
        lfa.frame = frame;
        // 多条带 (AEC): 条带边界跳过顶部水平滤波, 与解码器条带首行 top_qp 不可用
        // (filter 条件 idx_a < 6 直接跳过) 的行为对齐; 单条带 (VLC) 传 0 不跳过
        lfa.slice_rows = ctx->param.aec_enable ? wpp->slice_rows : 0;
        wpp_begin_job(wpp, wpp_lf_job, &lfa);
    }

    // === 合并位流 ===
    // VLC 单 slice: 行数据未防止, 合并时统一防止 (GB/T 20090.16 附录A), 按位拼接
    // AEC 多 slice: 每行已是完整字节对齐条带 (自带条带头 + 自身防止), 按字节拼接
    bits_writer_set_prevent(&ctx->bw, 1);

    int64_t total_bits = bits_writer_bits(&ctx->bw);  // 帧头 (+ VLC 模式下的条带头)
    int aec_slices = ctx->param.aec_enable;
    for (int mb_y = 0; mb_y < wpp->mb_height; mb_y++)
    {
        bits_writer* rbw = &wpp->row_ctxs[mb_y].bw;
        int row_bits = bits_writer_bits(rbw);
        if (row_bits > 0)
        {
            if (aec_slices)
            {
                int nb = (row_bits + 7) / 8;
                bits_writer_append_bytes(&ctx->bw, bits_writer_buffer(rbw), nb);
            }
            else
            {
                bits_writer_append_bits(&ctx->bw, bits_writer_buffer(rbw), row_bits);
            }
        }
        total_bits += aec_slices ? (((row_bits + 7) / 8) * 8)
                                 : wpp->row_ctxs[mb_y].row_bits;
    }

    // 输出编码后的码流
    int total_bytes = (int)((total_bits + 7) / 8);

    xavsplus_packet* pkt = &pic_out_list[*out_count];
    pkt->data = bits_writer_take_buffer(&ctx->bw);
    pkt->len = total_bytes;
    pkt->pts = frame->pts;
    pkt->dts = frame->dts;
    pkt->pic_type = pic_type;
    pkt->keyframe = (pic_type == AVS_PIC_TYPE_I) ? 1 : 0;
    (*out_count)++;

    // 更新码率控制
    ratecontrol_update(&ctx->rc, pic_type, (int)total_bits, qp);

    // 2-pass pass1: 记录帧统计
    encoder_record_frame_stats(ctx, pic_type, frame_complexity, (int)total_bits, qp);

    // 更新统计
    ctx->frame_count++;
    ctx->total_bits += total_bits;
    if (pic_type == AVS_PIC_TYPE_I)
    {
        ctx->i_frame_count++;
        ctx->frames_since_last_i = 0;
    }
    else if (pic_type == AVS_PIC_TYPE_P)
    {
        ctx->p_frame_count++;
        ctx->frames_since_last_i++;
    }
    else
    {
        ctx->b_frame_count++;
    }

    // 等待并行执行的环路滤波结束 (此后本帧重建像素可作参考)
    wpp_wait_job(wpp);

    ctx->curr_frame = saved_curr;
    return 0;
}

//======================================================================================================================
// wpp_run_field_wavefront: 对一个场执行波前并行编码 (每场调用一次)
//======================================================================
static void wpp_run_field_wavefront(wpp_state* wpp, encoder_ctx* ctx, enc_frame* frame,
                                    const wpp_field_desc* fd, int qp)
{
    int rows = fd->mb_height_field;

    // 重置行同步状态 (row_sync[0] = 虚拟已完成行)
    xavsplus_atomic_store(&wpp->row_sync[0].progress, ctx->mb_width);
    for (int i = 1; i <= rows; i++)
        xavsplus_atomic_store(&wpp->row_sync[i].progress, 0);

    // 重置每行位流写入器 (场波前仅 VLC, 无 AEC; 行级禁用 stuffing, 合并时统一防止)
    int row_buf_bits = ctx->mb_width * 256 * 8;
    for (int i = 0; i < rows; i++)
    {
        bits_writer_reset(&wpp->row_ctxs[i].bw, row_buf_bits);
        bits_writer_set_prevent(&wpp->row_ctxs[i].bw, 0);
        wpp->row_ctxs[i].row_bits = 0;
    }

    xavsplus_atomic_store(&wpp->next_row, 0);

    // 场波前路径恒为"每行一条带"语义 (无 AEC): 明确复位, 避免沿用上一帧的条带分组
    wpp->slice_rows = 1;

    // 场波前作业 (参考帧已由帧路径或 ensure 准备好, 此处无需 prep 阶段)
    wpp_job_arg jarg;
    jarg.ctx = ctx;
    jarg.frame = frame;
    jarg.pic_type = fd->field_pic_type;
    jarg.qp = qp;
    jarg.fd = fd;
    jarg.row_count = rows;
    wpp_run_job(wpp, wpp_field_job, &jarg);
}

//======================================================================================================================
// encode_one_frame_wpp_field: 场编码的波前并行版
//   两场共用一个图像头; 每场单独写条带头, 场内在宏块行间做波前并行, 行位流按序位级合并
//   场间仍为顺序 (第二场依赖第一场重建), 因此并行度来自"场内行"
//   注: 确定性输出; 与 ST 场编码不逐比特一致 (与帧 WPP 对 bframes==0 的行为一致)
//======================================================================
int encode_one_frame_wpp_field(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                               int frame_complexity, xavsplus_packet* pic_out_list, int* out_count)
{
    wpp_state* wpp = ctx->wpp;
    if (!wpp)
        return -1;

    enc_frame* saved_curr = ctx->curr_frame;
    ctx->curr_frame = frame;

    // 供 B_Direct 的 dec_idx 计算用 (与 ST 场路径一致)
    frame->topfield_first = ctx->param.top_field_first;

    int qp = ratecontrol_select_qp(&ctx->rc, pic_type, frame_complexity);

    // MB 级 VBV 帧级初始化
    ratecontrol_mb_vbv_init(&ctx->rc, qp, ctx->mb_count,
                            (double)ctx->rc.mb_vbv_frame_target);

    // 图像头 (两场共用一个)
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, pic_type, qp);
    ctx->pic_hdr.pic_distance = ctx->display_count & 0xFF;

    bits_writer_reset(&ctx->bw, ctx->mb_count * 256 * 8 + 1024 * 8);

    // 序列头 (仅第 1 帧)
    if (ctx->frame_count == 0)
    {
        bits_writer_set_prevent(&ctx->bw, 0);
        set_write_sequence_header(&ctx->bw, &ctx->seq_hdr);
    }

    bits_writer_set_prevent(&ctx->bw, 1);
    if (pic_type == AVS_PIC_TYPE_I)
        set_write_picture_header_i(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    else
        set_write_picture_header_pb(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    bits_writer_write1(&ctx->bw, 1);   // stop bit (防止图像头字节对齐误判)

    // col_mvs (I/P 帧)
    if (pic_type != AVS_PIC_TYPE_B)
        frame_alloc_col_mvs(frame, ctx->mb_count);
    if (pic_type == AVS_PIC_TYPE_I && frame->col_mvs)
    {
        for (int i = 0; i < ctx->mb_count; i++)
            for (int j = 0; j < 4; j++)
                frame->col_mvs[i].ref_idxs[j] = -1;
    }

    int mb_height_field = ctx->mb_height / 2;
    int first_parity  = ctx->param.top_field_first ? 0 : 1;
    int second_parity = 1 - first_parity;

    // 逐场: 条带头 → 参考建立 → 场波前 → 环路滤波 → 合并行位流
    for (int fi = 0; fi < 2; fi++)
    {
        int parity = (fi == 0) ? first_parity : second_parity;
        int fpt;
        if (pic_type == AVS_PIC_TYPE_I)
            fpt = (fi == 0) ? AVS_PIC_TYPE_I : AVS_PIC_TYPE_P;   // I 帧第二场按 P 场编码
        else
            fpt = pic_type;   // P

        // 条带头 (第一场地址 0, 第二场地址 mb_height_field)
        bits_writer_set_prevent(&ctx->bw, 1);
        set_write_slice_header(&ctx->bw, fi * mb_height_field, &ctx->pic_hdr,
                               fpt != AVS_PIC_TYPE_I, 0, qp, ctx->param.fixed_qp, NULL);

        // 场参考建立 (惰性构建参考帧场 pad 并建立非拥有别名)
        setup_field_references(ctx, frame, fi, parity, pic_type, mb_height_field);

        // 场内宏块行波前并行
        wpp_field_desc fd = { fi, parity, fpt, mb_height_field };
        wpp_run_field_wavefront(wpp, ctx, frame, &fd, qp);

        // 该场环路滤波
        if (!ctx->param.loop_filter_disable)
            loop_filter_field(ctx, frame, parity, mb_height_field, 0);

        // 合并该场各行位流 (位级合并为单 slice 的连续部分)
        bits_writer_set_prevent(&ctx->bw, 1);
        for (int y = 0; y < mb_height_field; y++)
        {
            bits_writer* rbw = &wpp->row_ctxs[y].bw;
            int row_bits = bits_writer_bits(rbw);
            if (row_bits > 0)
                bits_writer_append_bits(&ctx->bw, bits_writer_buffer(rbw), row_bits);
        }
    }

    int total_bits = (int)bits_writer_bits(&ctx->bw);
    int total_bytes = (total_bits + 7) / 8;

    xavsplus_packet* pkt = &pic_out_list[*out_count];
    pkt->data = bits_writer_take_buffer(&ctx->bw);
    pkt->len = total_bytes;
    pkt->pts = frame->pts;
    pkt->dts = frame->dts;
    pkt->pic_type = pic_type;
    pkt->keyframe = (pic_type == AVS_PIC_TYPE_I) ? 1 : 0;
    (*out_count)++;

    // 更新码率控制与统计 (与 ST 场路径一致)
    ratecontrol_update(&ctx->rc, pic_type, total_bits, qp);
    encoder_record_frame_stats(ctx, pic_type, frame_complexity, total_bits, qp);

    ctx->frame_count++;
    ctx->total_bits += total_bits;
    if (pic_type == AVS_PIC_TYPE_I)
    {
        ctx->i_frame_count++;
        ctx->frames_since_last_i = 0;
    }
    else
    {
        ctx->p_frame_count++;
        ctx->frames_since_last_i++;
    }

    ctx->curr_frame = saved_curr;
    return 0;
}

//======================================================================================================================
// 多条带(sliced-threads) 场编码
//
// 背景: AVS+ 的 AEC 每条带一个连续算术编码流 (标准 8.4.2: 条带第一个语法元素处初始化),
//   无法在单条带内做行级波前 (无 entry point 语法)。符合标准的替代方案是把场切成若干
//   条带 (每条带 N 行, 标准允许"条带 = 光栅序连续的若干宏块行"), 每条带独立 AEC + 独立
//   条带头, 条带间零依赖 -> 可并行 (x264 sliced-threads 模型)。
//
// 条带边界语义 (编码侧必须与解码器 reset 对齐):
//   - 宏块上下文 top/left 在条带入口 reset (encode_slice_field_area 内)
//   - 帧内模式决策按 top_avail=(mb_y>本条带首行) 处理 (不含上方依赖模式)
//   - 环路滤波在条带首行跳过 HB1 (顶部水平边界) (loop_filter_field 的 slice_rows)
//   因此条带间无像素/滤波依赖, 可安全并行; 输出确定性 (与 ST 单条带不逐比特一致)。
//======================================================================================================================
typedef struct
{
    wpp_state*   wpp;
    encoder_ctx* ctx;
    enc_frame*   frame;
    int          field_pic_type;
    int          field_parity;
    int          field_idx;
    int          mb_height_field;
    int          cur_qp;
    int          slice_rows;
    int          n_slices;
} wpp_ms_arg;

// 作业体: 原子抢占条带索引并整条带编码
static void wpp_ms_job(wpp_state* wpp, int tid, void* arg)
{
    (void)tid;
    wpp_ms_arg*  a   = (wpp_ms_arg*)arg;
    encoder_ctx* ctx = a->ctx;

    for (;;)
    {
        int s = xavsplus_atomic_inc(&wpp->next_row) - 1;
        if (s >= a->n_slices)
            break;

        wpp_field_slice* sc = &wpp->slices[s];
        int r0 = s * a->slice_rows;
        int r1 = r0 + a->slice_rows;
        if (r1 > a->mb_height_field) r1 = a->mb_height_field;
        int slice_mb_y = a->field_idx * a->mb_height_field + r0;

        mb_context* top = sc->row_a;
        mb_context* cur = sc->row_b;
        aec_encoder* ae = ctx->param.aec_enable ? &sc->aenc : NULL;

        encode_slice_field_area(ctx, r0, r1, slice_mb_y,
                                a->field_pic_type, a->field_parity, a->field_idx,
                                a->mb_height_field, a->cur_qp,
                                &sc->bw, ae, &sc->mb_left, &top, &cur);
    }
}

//======================================================================================================================
// encode_one_frame_field_ms: 场编码多条带并行版 (AEC/非 AEC 通用)
//   slice_rows: 每条带的宏块行数 (>=1)
//======================================================================================================================
int encode_one_frame_field_ms(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                              int frame_complexity, xavsplus_packet* pic_out_list,
                              int* out_count, int slice_rows)
{
    wpp_state* wpp = ctx->wpp;
    if (!wpp || !wpp->slices)
        return -1;
    if (slice_rows < 1)
        slice_rows = 1;

    enc_frame* saved_curr = ctx->curr_frame;
    ctx->curr_frame = frame;

    // 供 B_Direct 的 dec_idx 计算用 (与 ST 场路径一致)
    frame->topfield_first = ctx->param.top_field_first;

    int qp = encoder_select_qp(ctx, pic_type, frame_complexity);

    // MB 级 VBV 帧级初始化
    ratecontrol_mb_vbv_init(&ctx->rc, qp, ctx->mb_count,
                            (double)ctx->rc.mb_vbv_frame_target);

    // 图像头 (两场共用一个)
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, pic_type, qp);
    ctx->pic_hdr.pic_distance = ctx->display_count & 0xFF;

    bits_writer_reset(&ctx->bw, ctx->mb_count * 256 * 8 + 1024 * 8);

    // 序列头 (仅第 1 帧)
    if (ctx->frame_count == 0)
    {
        bits_writer_set_prevent(&ctx->bw, 0);
        set_write_sequence_header(&ctx->bw, &ctx->seq_hdr);
    }

    bits_writer_set_prevent(&ctx->bw, 1);
    if (pic_type == AVS_PIC_TYPE_I)
        set_write_picture_header_i(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    else
        set_write_picture_header_pb(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    bits_writer_write1(&ctx->bw, 1);   // stop bit (防止图像头字节对齐误判)

    // col_mvs (I/P 帧)
    if (pic_type != AVS_PIC_TYPE_B)
        frame_alloc_col_mvs(frame, ctx->mb_count);
    if (pic_type == AVS_PIC_TYPE_I && frame->col_mvs)
    {
        for (int i = 0; i < ctx->mb_count; i++)
            for (int j = 0; j < 4; j++)
                frame->col_mvs[i].ref_idxs[j] = -1;
    }

    int mb_height_field = ctx->mb_height / 2;
    int first_parity  = ctx->param.top_field_first ? 0 : 1;
    int second_parity = 1 - first_parity;

    // 条带数 (末条带可能不足 slice_rows 行)
    int n_slices = (mb_height_field + slice_rows - 1) / slice_rows;
    if (n_slices < 1) n_slices = 1;
    if (n_slices > wpp->slice_cap) n_slices = wpp->slice_cap;

    int slice_cap_bits = ctx->mb_width * 256 * 8 * slice_rows + 1024 * 8;

    // 逐场: 参考建立 → 多条带并行编码 → 环路滤波 → 顺序拼接条带位流
    for (int fi = 0; fi < 2; fi++)
    {
        int parity = (fi == 0) ? first_parity : second_parity;
        int fpt;
        if (pic_type == AVS_PIC_TYPE_I)
            fpt = (fi == 0) ? AVS_PIC_TYPE_I : AVS_PIC_TYPE_P;   // I 帧第二场按 P 场编码
        else
            fpt = pic_type;

        // 场参考建立 (惰性构建参考帧场 pad 并建立非拥有别名)
        setup_field_references(ctx, frame, fi, parity, pic_type, mb_height_field);

        // 重置每 slice 位流/AEC (prevent=1: 条带自身即完整已防止位流段, 拼接时不再防止)
        for (int s = 0; s < n_slices; s++)
        {
            wpp_field_slice* sc = &wpp->slices[s];
            bits_writer_reset(&sc->bw, slice_cap_bits);
            bits_writer_set_prevent(&sc->bw, 1);
            if (ctx->param.aec_enable)
                aenc_init(&sc->aenc, &sc->bw);
        }

        // 并行编码所有条带 (主线程参与)
        xavsplus_atomic_store(&wpp->next_row, 0);
        wpp_ms_arg marg;
        marg.wpp = wpp;
        marg.ctx = ctx;
        marg.frame = frame;
        marg.field_pic_type = fpt;
        marg.field_parity = parity;
        marg.field_idx = fi;
        marg.mb_height_field = mb_height_field;
        marg.cur_qp = qp;
        marg.slice_rows = slice_rows;
        marg.n_slices = n_slices;

        wpp_run_job(wpp, wpp_ms_job, &marg);

        // 该场环路滤波 (条带边界跳过顶部水平滤波)
        if (!ctx->param.loop_filter_disable)
            loop_filter_field(ctx, frame, parity, mb_height_field, slice_rows);

        // 顺序拼接条带位流 (每段已字节对齐且已防止, 直接按字节追加)
        bits_writer_set_prevent(&ctx->bw, 1);
        for (int s = 0; s < n_slices; s++)
        {
            bits_writer* sbw = &wpp->slices[s].bw;
            int sb = bits_writer_bits(sbw);
            if (sb > 0)
                bits_writer_append_bytes(&ctx->bw, bits_writer_buffer(sbw),
                                         (sb + 7) / 8);
        }
    }

    int total_bits = (int)bits_writer_bits(&ctx->bw);
    int total_bytes = (total_bits + 7) / 8;

    xavsplus_packet* pkt = &pic_out_list[*out_count];
    pkt->data = bits_writer_take_buffer(&ctx->bw);
    pkt->len = total_bytes;
    pkt->pts = frame->pts;
    pkt->dts = frame->dts;
    pkt->pic_type = pic_type;
    pkt->keyframe = (pic_type == AVS_PIC_TYPE_I) ? 1 : 0;
    (*out_count)++;

    // 更新码率控制与统计 (与 ST 场路径一致)
    ratecontrol_update(&ctx->rc, pic_type, total_bits, qp);
    encoder_record_frame_stats(ctx, pic_type, frame_complexity, total_bits, qp);

    ctx->frame_count++;
    ctx->total_bits += total_bits;
    if (pic_type == AVS_PIC_TYPE_I)
    {
        ctx->i_frame_count++;
        ctx->frames_since_last_i = 0;
    }
    else
    {
        ctx->p_frame_count++;
        ctx->frames_since_last_i++;
    }

    ctx->curr_frame = saved_curr;
    return 0;
}
