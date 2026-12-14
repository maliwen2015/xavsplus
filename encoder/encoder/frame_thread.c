//======================================================================================================================
// frame_thread.c - 帧级线程池与 B/P/I 依赖调度实现
//
// worker 执行体与 ST 路径共用 encode_one_frame_core (encoder.c), 保证码流逐比特一致。
// RC 语义: select_qp / ratecontrol_update 在 rc_mu 下按编码序执行 (顺序由 done 事件链
// 保证: worker N 等待 worker N-1 完成后才 select), select 后将共享 rc 快照到 worker
// 私有副本, 编码期间只读私有副本 (与 ST "select 后 rc 冻结至 update" 语义等价)。
//======================================================================================================================
#include "frame_thread.h"
#include "encoder/lookahead.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

//======================================================================================================================
// worker 主体: 编码一帧 (依赖等待 → pad 就绪 → RC select+快照 → 编码核心 → rc update)
//======================================================================================================================
static void ft_worker_encode_job(frame_thread_state* ft, frame_worker* fw)
{
    encoder_ctx* c   = &fw->ctx;
    enc_frame*   frame = fw->frame;
    int          pic_type = fw->pic_type;

    //------------------------------------------------------------------
    // 1. 等待依赖 (ft->mu 下的条件等待, 不持锁编码)
    //    仅等待参考帧 (前向/后向) 完成 — CQP 模式下 QP 与前序无关,
    //    非 CQP 模式的 RC 顺序由 rc_mu 下的有序门控保证 (见步骤 3/5)。
    //------------------------------------------------------------------
    xavsplus_mutex_lock(&ft->mu);
    if (fw->fwd_seq >= 0)
    {
        while (ft->slot_done[fw->fwd_seq % ft->count] < fw->fwd_seq)
            xavsplus_cond_wait(&ft->cond, &ft->mu);
    }
    if (fw->bwd_seq >= 0 && fw->bwd_seq != fw->fwd_seq)
    {
        while (ft->slot_done[fw->bwd_seq % ft->count] < fw->bwd_seq)
            xavsplus_cond_wait(&ft->cond, &ft->mu);
    }
    xavsplus_mutex_unlock(&ft->mu);

    //------------------------------------------------------------------
    // 1b. 复杂度计算 (依赖完成后: 参考帧已有重建像素, 与 ST 语义一致)
    //     ST 路径中 encode_one_frame 内计算复杂度时, P 帧的前向参考和
    //     B 帧的后向参考均已编码完成 (含重建); 此处同等时序保证位精确。
    //------------------------------------------------------------------
    int complexity = fw->complexity;
    if (complexity <= 0)
        complexity = lookahead_compute_complexity(c, frame, pic_type);

    //------------------------------------------------------------------
    // 2. 参考帧 pad 惰性构建 (全局互斥: 多个 worker 可能同时等待同一参考帧,
    //    唤醒后并发调用会竞争分配; 构建本身罕见, 锁开销可忽略)
    //    帧编码: 整帧 pad; 场编码: 参考帧的 top/bottom 场平面 (同/异极性均可能用到)
    //------------------------------------------------------------------
    xavsplus_mutex_lock(&ft->pad_mu);
    if (c->param.field_coding)
    {
        if (c->ref_frames[0])
        {
            frame_ensure_field_pad(c, c->ref_frames[0], 0);
            frame_ensure_field_pad(c, c->ref_frames[0], 1);
        }
        if (c->ref_frames[1] && c->ref_frames[1] != c->ref_frames[0])
        {
            frame_ensure_field_pad(c, c->ref_frames[1], 0);
            frame_ensure_field_pad(c, c->ref_frames[1], 1);
        }
    }
    else if (c->ref_count > 0 && c->ref_frames[0])
    {
        frame_ensure_ref_pad(c->ref_frames[0], c->mb_width, c->mb_height);
        if ((pic_type == AVS_PIC_TYPE_B || pic_type == AVS_PIC_TYPE_P) &&
            c->ref_count > 1 && c->ref_frames[1])
            frame_ensure_ref_pad(c->ref_frames[1], c->mb_width, c->mb_height);
    }
    xavsplus_mutex_unlock(&ft->pad_mu);

    //------------------------------------------------------------------
    // 3. RC select (rc_mu 互斥 + 有序门控)
    //    CQP: QP 仅依赖 base_qp/帧型, 与前序帧无关 → 不等 update, 可并行
    //    非 CQP: select(N) 须等待 update(N-1) (QP 依赖前序帧实际 bits)
    //    快照共享 rc 到 worker 私有副本, 编码期间 rc 冻结
    //------------------------------------------------------------------
    int is_cqp = (fw->main_ctx->rc.rc_method == 2);
    xavsplus_mutex_lock(&ft->rc_mu);
    if (!is_cqp && fw->seq > 0)
    {
        while (ft->update_done_seq < fw->seq - 1)
            xavsplus_cond_wait(&ft->rc_cond, &ft->rc_mu);
    }
    int qp = ratecontrol_select_qp(&fw->main_ctx->rc, pic_type, complexity);
    c->rc = fw->main_ctx->rc;
    xavsplus_mutex_unlock(&ft->rc_mu);

    //------------------------------------------------------------------
    // 4. 编码核心 (与 ST 路径共用: 图像头/参考 pad 别名/bd_dist/col_mvs/
    //    encode_slice/环路滤波/打包); 场编码走 encode_one_frame_field_core
    //------------------------------------------------------------------
    xavsplus_packet pkt;
    int bits = 0;
    memset(&pkt, 0, sizeof(pkt));
    if (c->param.field_coding)
        encode_one_frame_field_core(c, frame, pic_type, qp, &pkt, &bits);
    else
        encode_one_frame_core(c, frame, pic_type, qp, &pkt, &bits);

    //------------------------------------------------------------------
    // 4b. 参考帧 pad + 半像素平面预构建 (仅在产出帧的 worker 内做一次)
    //     此前由各依赖 worker 在 pad_mu 上串行惰性构建整帧插值, 是帧级并行的
    //     主要串行点; 移到此处后该工作随帧并行, 依赖方只命中 pad_ready 快路径。
    //     pad/hpel 只由重建像素决定, 与原惰性构建逐位等价 (不改码流)。
    //------------------------------------------------------------------
    if (!c->param.field_coding &&
        (pic_type == AVS_PIC_TYPE_I || pic_type == AVS_PIC_TYPE_P))
    {
        frame_ensure_ref_pad(frame, c->mb_width, c->mb_height);
    }

    // 编码完成: 释放 worker 持有的参考帧引用 (与 dispatch 时的 retain 配对;
    //  fwd==bwd 时 dispatch 只 retain 一次, 此处亦只 release 一次)
    enc_frame* fwd_ref = c->ref_frames[0];
    enc_frame* bwd_ref = c->ref_frames[1];
    if (bwd_ref == fwd_ref)
        bwd_ref = NULL;
    c->ref_frames[0] = NULL;
    c->ref_frames[1] = NULL;
    if (fwd_ref) frame_release(fwd_ref);
    if (bwd_ref) frame_release(bwd_ref);

    //------------------------------------------------------------------
    // 5. rc update (rc_mu 互斥 + 有序门控: update 按编码序串行)
    //------------------------------------------------------------------
    xavsplus_mutex_lock(&ft->rc_mu);
    if (fw->seq > 0)
    {
        while (ft->update_done_seq < fw->seq - 1)
            xavsplus_cond_wait(&ft->rc_cond, &ft->rc_mu);
    }
    ratecontrol_update(&fw->main_ctx->rc, pic_type, bits, qp);
    ft->update_done_seq = fw->seq;
    xavsplus_cond_broadcast(&ft->rc_cond);
    xavsplus_mutex_unlock(&ft->rc_mu);

    //------------------------------------------------------------------
    // 6. 发布结果 + 完成标记 (唤醒依赖等待者/收集者/调度器)
    //------------------------------------------------------------------
    fw->pkt = pkt;
    fw->bits = bits;
    xavsplus_mutex_lock(&ft->mu);
    ft->slot_done[fw->seq % ft->count] = fw->seq;
    xavsplus_cond_broadcast(&ft->cond);
    xavsplus_mutex_unlock(&ft->mu);
}

//======================================================================================================================
// worker 线程主循环
//======================================================================================================================
static void* ft_worker_loop(void* arg)
{
    frame_worker* fw = (frame_worker*)arg;
    frame_thread_state* ft = fw->main_ctx->ft;

    xavsplus_mutex_lock(&ft->mu);
    while (!fw->quit)
    {
        while (!fw->has_job && !fw->quit)
            xavsplus_cond_wait(&fw->job_cond, &ft->mu);
        if (fw->quit)
            break;
        fw->has_job = 0;
        xavsplus_mutex_unlock(&ft->mu);

        ft_worker_encode_job(ft, fw);

        xavsplus_mutex_lock(&ft->mu);
    }
    xavsplus_mutex_unlock(&ft->mu);
    return NULL;
}

//======================================================================================================================
// worker ctx 视图初始化 (ft_open 时一次):
//   整份拷贝主 ctx 以复用 encode_slice 等全部现有路径, 随后按 denylist 清理
//   仅调度器可触碰的字段, 并补齐 worker 私有工作缓冲
//======================================================================================================================
static int ft_worker_ctx_init(frame_worker* fw, encoder_ctx* main_ctx,
                              int mb_width, int mb_height, int mb_count)
{
    (void)mb_height;   // 预留: 与调用方同签名时一致, 私有缓冲按 mb_width/mb_count 下

    encoder_ctx* c = &fw->ctx;
    memcpy(c, main_ctx, sizeof(encoder_ctx));

    //--- denylist: 悬垂指针/仅调度器可触碰字段清零 ----------------------------------
    memset(c->pending_pkts, 0, sizeof(c->pending_pkts));   // 含已移交的包缓冲指针
    memset(c->b_frame_buf, 0, sizeof(c->b_frame_buf));
    memset(c->la_frames, 0, sizeof(c->la_frames));
    c->pending_count = 0;
    c->pending_idx = 0;
    c->b_frame_count_in = 0;
    c->la_count = 0;
    c->wpp = NULL;
    c->ft = NULL;
    c->mbtree_cur = NULL;
    c->mbtree_qp_offsets = NULL;
    c->mbtree_active = 0;
    memset(&c->rc2, 0, sizeof(c->rc2));                    // 2-pass 仅调度器侧 (ST 路径本就不用)
    memset(&c->bw, 0, sizeof(c->bw));                      // 防止 bits_writer_reset 释放主 ctx 缓冲
    memset(&c->aenc, 0, sizeof(c->aenc));
    c->aenc.bw = &c->bw;                                   // aenc_reset 不重绑 bw, 必须指向私有 bw
    c->ref_pad[0] = c->ref_pad[1] = c->ref_pad[2] = NULL;          // 每帧由编码核心重建别名
    c->ref_pad_bwd[0] = c->ref_pad_bwd[1] = c->ref_pad_bwd[2] = NULL;
    c->curr_frame = NULL;
    c->ref_frames[0] = NULL;
    c->ref_frames[1] = NULL;
    c->ref_count = 0;

    //--- worker 私有工作缓冲 (calloc: 与 ST 路径 encoder.c 的 calloc 保持一致;
    //    mb_cur_line 等残留上下文会被 ME/RDO 作为 MV 预测参考, 未初始化垃圾
    //    会产生越界候选并读取超出 pad 的像素) --------------------------------------
    c->mb_array = (mb_info*)calloc((size_t)mb_count, sizeof(mb_info));
    c->mb_top_line = (mb_context*)calloc((size_t)mb_width, sizeof(mb_context));
    c->mb_cur_line = (mb_context*)calloc((size_t)mb_width, sizeof(mb_context));
    if (!c->mb_array || !c->mb_top_line || !c->mb_cur_line)
        return -1;
    fw->main_ctx = main_ctx;
    return 0;
}

//======================================================================================================================
// 创建线程池
//======================================================================================================================
int frame_thread_open(encoder_ctx* ctx,
                      int (*collect_hook)(encoder_ctx* ctx, int blocking))
{
    frame_thread_state* ft = (frame_thread_state*)calloc(1, sizeof(frame_thread_state));
    if (!ft)
        return -1;

    int count = ctx->param.threads;
    if (count > FT_MAX_WORKERS)
        count = FT_MAX_WORKERS;
    if (count < 2)
        count = 2;
    ft->count = count;

    ft->workers = (frame_worker*)calloc((size_t)count, sizeof(frame_worker));
    ft->slot_done = (int*)malloc(sizeof(int) * (size_t)count);
    ft->slot_last = (int*)malloc(sizeof(int) * (size_t)count);
    if (!ft->workers || !ft->slot_done || !ft->slot_last)
    {
        free(ft->workers); free(ft->slot_done); free(ft->slot_last);
        free(ft);
        return -1;
    }
    for (int i = 0; i < count; i++)
        ft->slot_done[i] = ft->slot_last[i] = -1;
    ft->dispatched = 0;
    ft->next_seq = 0;
    ft->update_done_seq = -1;
    ft->rel_count = 0;
    ft->collect_hook = collect_hook;
    ft->hook_arg = ctx;

    xavsplus_mutex_init(&ft->mu);
    xavsplus_cond_init(&ft->cond);
    xavsplus_mutex_init(&ft->rc_mu);
    xavsplus_cond_init(&ft->rc_cond);
    xavsplus_mutex_init(&ft->pad_mu);

    for (int i = 0; i < count; i++)
    {
        frame_worker* fw = &ft->workers[i];
        xavsplus_cond_init(&fw->job_cond);
        if (ft_worker_ctx_init(fw, ctx, ctx->mb_width, ctx->mb_height, ctx->mb_count) != 0)
        {
            ft->count = i;
            frame_thread_close(ctx);
            return -1;
        }
        ctx->ft = ft;   // worker loop 通过 main_ctx->ft 反查状态
        if (xavsplus_thread_create(&fw->thread, ft_worker_loop, fw) != 0)
        {
            fw->thread_ok = 0;
            ft->count = i;
            frame_thread_close(ctx);
            return -1;
        }
        fw->thread_ok = 1;
    }

    ctx->ft = ft;
    return 0;
}

//======================================================================================================================
// 销毁线程池 (通知退出 → join → 释放; 须在全部在途帧收集完成后调用)
//======================================================================================================================
void frame_thread_close(encoder_ctx* ctx)
{
    frame_thread_state* ft = ctx->ft;
    if (!ft)
        return;
    ctx->ft = NULL;

    // 通知退出 (worker 主循环在 mu 下检查 quit)
    xavsplus_mutex_lock(&ft->mu);
    for (int i = 0; i < ft->count; i++)
    {
        ft->workers[i].quit = 1;
        ft->workers[i].has_job = 0;
        xavsplus_cond_signal(&ft->workers[i].job_cond);
    }
    xavsplus_cond_broadcast(&ft->cond);
    xavsplus_mutex_unlock(&ft->mu);

    for (int i = 0; i < ft->count; i++)
    {
        frame_worker* fw = &ft->workers[i];
        if (fw->thread_ok)
        {
            xavsplus_thread_join(&fw->thread);
            fw->thread_ok = 0;
        }
    }

    for (int i = 0; i < ft->count; i++)
    {
        frame_worker* fw = &ft->workers[i];
        bits_writer_destroy(&fw->ctx.bw);
        free(fw->ctx.mb_array);
        free(fw->ctx.mb_top_line);
        free(fw->ctx.mb_cur_line);
        xavsplus_cond_destroy(&fw->job_cond);
    }
    free(ft->workers);
    free(ft->slot_done);
    free(ft->slot_last);
    xavsplus_mutex_destroy(&ft->mu);
    xavsplus_cond_destroy(&ft->cond);
    xavsplus_mutex_destroy(&ft->rc_mu);
    xavsplus_mutex_destroy(&ft->pad_mu);
    free(ft);
}

//======================================================================================================================
// 分发一帧: 等待 slot 空闲 (必要时经 collect_hook 阻塞收集完成的帧释放 slot),
// 填任务并唤醒 worker
//======================================================================================================================
void frame_thread_dispatch(frame_thread_state* ft, encoder_ctx* main_ctx,
                           enc_frame* frame, int pic_type, int complexity,
                           enc_frame* fwd, enc_frame* bwd, int ref_count,
                           int display_count, int frame_count)
{
    (void)main_ctx;   // 预留: 与调用方同签名时一致, worker 私有快照经 fw->main_ctx 下

    xavsplus_mutex_lock(&ft->mu);
    int slot = ft->dispatched % ft->count;
    while (ft->next_seq <= ft->slot_last[slot])
    {
        // slot 被未收集的完成帧占用: 先收集推进 (hook 内部按序收集 + 记录)
        xavsplus_mutex_unlock(&ft->mu);
        if (!ft->collect_hook(ft->hook_arg, 1))
        {
            // 收集被拒 (pending 满等): 短暂让出后重试, 依赖调用方推进 pending
            xavsplus_mutex_lock(&ft->mu);
            xavsplus_cond_wait(&ft->cond, &ft->mu);
            continue;
        }
        xavsplus_mutex_lock(&ft->mu);
    }

    frame_worker* fw = &ft->workers[slot];
    fw->frame = frame;
    fw->pic_type = pic_type;
    fw->complexity = complexity;
    fw->seq = ft->dispatched;
    fw->bits = 0;
    fw->fwd_seq = fwd ? fwd->encode_seq : -1;
    fw->bwd_seq = bwd ? bwd->encode_seq : -1;

    // worker ctx 可变字段快照 (调度器纪律: 全部本帧可变状态在此写入)
    encoder_ctx* c = &fw->ctx;
    c->curr_frame = frame;
    c->ref_frames[0] = fwd;
    c->ref_frames[1] = bwd;
    c->ref_count = ref_count;
    c->display_count = display_count;
    c->frame_count = frame_count;

    // 保留参考帧引用: worker 编码期间可能与调度器释放竞争, 此处 retain
    // 保证参考帧在 worker 完成前不被释放; worker 结束时对应 release。
    if (fwd) frame_retain(fwd);
    if (bwd && bwd != fwd) frame_retain(bwd);

    frame->encode_seq = ft->dispatched;
    ft->slot_last[slot] = ft->dispatched;
    ft->dispatched++;
    fw->has_job = 1;
    xavsplus_cond_signal(&fw->job_cond);   // 只唤醒目标 worker
    xavsplus_mutex_unlock(&ft->mu);
}

//======================================================================================================================
// 原始收集: 取回下一完成帧 (next_seq 序)
//======================================================================================================================
int frame_thread_collect(frame_thread_state* ft, xavsplus_packet* pkt_out,
                         enc_frame** frame_out, int* bits_out, int blocking)
{
    xavsplus_mutex_lock(&ft->mu);
    if (ft->next_seq >= ft->dispatched)
    {
        xavsplus_mutex_unlock(&ft->mu);
        return 0;   // 无在途帧
    }
    int slot = ft->next_seq % ft->count;
    if (blocking)
    {
        while (ft->slot_done[slot] < ft->next_seq)
            xavsplus_cond_wait(&ft->cond, &ft->mu);
    }
    else if (ft->slot_done[slot] < ft->next_seq)
    {
        xavsplus_mutex_unlock(&ft->mu);
        return 0;
    }

    frame_worker* fw = &ft->workers[slot];
    *pkt_out = fw->pkt;
    *frame_out = fw->frame;
    *bits_out = fw->bits;
    fw->frame = NULL;
    fw->pkt.data = NULL;
    fw->pkt.len = 0;
    ft->next_seq++;
    xavsplus_cond_broadcast(&ft->cond);   // 唤醒 dispatch 的 slot 等待者
    xavsplus_mutex_unlock(&ft->mu);
    return 1;
}

//======================================================================================================================
// 阻塞等待 update_done_seq >= seq (调度器 plan_qp_trajectory 前调用,
// 保证 plan 消费前序帧 update 后的 rc 状态)
//======================================================================================================================
void frame_thread_wait_update_done(frame_thread_state* ft, int seq)
{
    xavsplus_mutex_lock(&ft->rc_mu);
    while (ft->update_done_seq < seq)
        xavsplus_cond_wait(&ft->rc_cond, &ft->rc_mu);
    xavsplus_mutex_unlock(&ft->rc_mu);
}
