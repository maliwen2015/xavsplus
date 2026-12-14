//======================================================================================================================
// frame_thread.h - 帧级线程池与 B/P/I 依赖调度
//
// x264 式帧级并行: threads 个持久 worker 线程, 编码序号 seq 轮转分配 slot (seq % threads)。
// 主线程为调度器 (输入复制/帧型决策/B 帧重排/复杂度与 QP 轨迹规划/参考帧管理),
// worker 执行单帧编码核心 (等依赖 → RC select → 编码 → 环路滤波 → rc update)。
//
// 依赖关系 (仅指向更早 seq, 构成 DAG, 无死锁):
//   1. 重建依赖: worker 等待参考帧 (前向/后向) 的编码+环路滤波完成
//   2. RC 顺序:  对非 CQP 模式, select(N) 须等待 update(N-1) 完成
//      (QP 依赖前序帧实际 bits); CQP 模式 QP 与前序无关, 可全并行。
//      update 始终按编码序串行 (total_bits/vbv_fill 累积语义)。
//
// 参考数据所有权: pad/hpel 平面按参考帧自持有, 多个 worker 只读共享; 构建由
// 全局 pad_mu 串行化 (防止两个 worker 同时惰性构建同一参考帧)。
//
// 收集与 slot 复用: 完成帧的包暂存于 worker, slot 在其包被收集后才可复用。
// dispatch 遇 slot 被占时通过 collect_hook (encoder.c 注册: 收集+统计+B 帧销毁
// +延迟释放+pending 入队) 阻塞收集推进, 调度器自排水, 无死锁。
//======================================================================================================================
#ifndef XAVSPLUS_FRAME_THREAD_H
#define XAVSPLUS_FRAME_THREAD_H

#include "encoder_internal.h"

//======================================================================================================================
// worker: 一个持久线程 + 私有编码上下文视图
//======================================================================================================================
typedef struct frame_worker
{
    xavsplus_thread_t thread;
    int               thread_ok;      // 线程创建成功
    encoder_ctx       ctx;            // 私有 ctx 视图 (共享只读 + 私有工作状态, dispatch 时刷新本帧可变字段)
    encoder_ctx*      main_ctx;       // 主 ctx (仅访问共享 rc, 全部在 rc_mu 下)
    enc_frame*        frame;          // 当前任务帧
    int               pic_type;
    int               complexity;     // 调度器算好的 lookahead 复杂度 (消除 ST 双算)
    int               fwd_seq;        // 前向参考帧 seq (-1 = 无)
    int               bwd_seq;        // 后向参考帧 seq (-1 = 无)
    int               seq;            // 全局编码序号
    int               bits;           // 本帧精确 bits (收集侧统计用)
    int               has_job;        // 有待处理任务 (mu/cond 保护)
    xavsplus_cond_t   job_cond;       // 本 worker 专属唤醒 (替代全局 broadcast, 避免惊群)
    int               quit;
    xavsplus_packet   pkt;            // 完成包 (编码完成 → 收集之间暂存于此)
} frame_worker;

//======================================================================================================================
// 线程池状态 (调度字段由 mu 保护; rel_/disp_ 队列仅调度器线程访问, 无需加锁)
//======================================================================================================================
struct frame_thread_state
{
    frame_worker*     workers;
    int               count;          // worker 数 (= param.threads, 上限 FT_MAX_WORKERS)

    xavsplus_mutex_t  mu;             // 保护以下调度状态 + worker 唤醒
    xavsplus_cond_t   cond;
    int               dispatched;     // 已分发的下一 seq (分配游标)
    int               next_seq;       // 待收集的下一 seq (收集游标)
    int               update_done_seq;// 已完成 rc update 的最大 seq (-1 起; 调度器 plan 顺序用)
    int*              slot_done;      // [count] 每 slot 已完成的最大 seq (-1 起)
    int*              slot_last;      // [count] 每 slot 最后分派的 seq (-1 起)

    xavsplus_mutex_t  rc_mu;          // 保护主 ctx->rc (select/plan/update) — 与 mu 不嵌套
    xavsplus_cond_t   rc_cond;        // RC 有序门控: select/update 按 seq 串行唤醒
    xavsplus_mutex_t  pad_mu;         // 串行化参考帧 pad 惰性构建 — 与 mu/rc_mu 不嵌套

    // 收集回调 (encoder.c 注册): 阻塞收集一帧并完成统计/B 帧销毁/释放/入队; 返回 1=收集了一帧
    int (*collect_hook)(encoder_ctx* ctx, int blocking);
    encoder_ctx*      hook_arg;

    // 延迟参考释放: 轮转时被移出参考集的帧, 等待收集序推进到登记 seq 后释放
    #define FT_REL_MAX 64
    enc_frame*        rel_frames[FT_REL_MAX];
    int               rel_seq[FT_REL_MAX];
    int               rel_count;
};

// worker 数上限 (同时限制内存占用: 每 worker bw ~2MB@1080p)
#define FT_MAX_WORKERS 32

//======================================================================================================================
// API (除 worker 主循环外全部由主线程调用)
//======================================================================================================================

// 创建线程池并启动 worker 线程
//   collect_hook: 收集+记录回调 (encoder.c 提供)
//   返回 0=成功 (ctx->ft 就绪), -1=失败 (调用方回退 WPP/ST)
int frame_thread_open(encoder_ctx* ctx,
                      int (*collect_hook)(encoder_ctx* ctx, int blocking));

// 停止并销毁线程池 (调用前须已收集全部在途帧, 即 xavsplus_encoder_flush 之后)
void frame_thread_close(encoder_ctx* ctx);

//======================================================================================================================
// 分发一帧 (阻塞直至其 slot 空闲; 期间经 collect_hook 自动按序收集完成的帧)
//   frame/pic_type/complexity : 任务与预分析结果
//   fwd/bwd/ref_count         : 本帧参考集 (调度器按 ST 语义换算后传入, 不改主 ctx 状态)
//   display_count/frame_count : 本帧快照 (pic_distance 与首帧序列头判断)
//======================================================================================================================
void frame_thread_dispatch(frame_thread_state* ft, encoder_ctx* main_ctx,
                           enc_frame* frame, int pic_type, int complexity,
                           enc_frame* fwd, enc_frame* bwd, int ref_count,
                           int display_count, int frame_count);

//======================================================================================================================
// 原始收集: 取回下一完成帧 (next_seq 序) 的包/帧指针/精确 bits
//   blocking=1: 阻塞等待完成; 0: 无完成帧立即返回 0
//   成功返回 1; 包缓冲所有权随 pkt_out 移交
//======================================================================================================================
int frame_thread_collect(frame_thread_state* ft, xavsplus_packet* pkt_out,
                         enc_frame** frame_out, int* bits_out, int blocking);

//======================================================================================================================
// 阻塞等待 update_done_seq >= seq (调度器 plan_qp_trajectory 前调用,
// 保证 plan 使用前序帧 update 后的 rc 状态, 与 ST plan→select→update 串行语义一致)
//======================================================================================================================
void frame_thread_wait_update_done(frame_thread_state* ft, int seq);

#endif // XAVSPLUS_FRAME_THREAD_H
