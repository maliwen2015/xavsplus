//======================================================================================================================
// encoder.c - AVS+ 主编码器模块
//
// 实现 xavsplus.h 中定义的公开 API:
//   xavsplus_param_default / xavsplus_param_check / xavsplus_param_parse
//   xavsplus_encoder_open / xavsplus_encoder_encode / xavsplus_encoder_flush / xavsplus_encoder_close
//
// 编码流程:
//   1. 初始化: 创建编码器上下文, 初始化各模块 (帧管理, 码率控制, 位流等)
//   2. 编码一帧:
//      a. 确定图像类型 (I/P/B, 基于 GOP)
//      b. 码率控制选择 QP
//      c. 写入图像头
//      d. 逐宏块行: 写入条带头, 模式决策 + 宏块编码
//      e. 更新码率控制状态
//   3. 输出编码后的码流包
//
// 参照 x264 的 encoder.c 模块设计
//======================================================================================================================
#include <xavsplus.h>
#include "xavsplus_internal.h"
#include "encoder_internal.h"
#include "common/bitstream.h"
#include "common/dsp.h"
#include "common/mc.h"
#include "common/frame.h"
#include "common/tables.h"
#include "common/entropy.h"
#include "encoder/set.h"
#include "encoder/macroblock.h"
#include "encoder/analyse.h"
#include "encoder/ratecontrol.h"
#include "encoder/lookahead.h"
#include "encoder/wpp.h"
#include "encoder/loop_filter.h"
#include "encoder/frame_thread.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>

// 前向声明: 帧级并行收集回调 (定义在文件后部, frame_thread_open 注册用)
static int ft_collect_record(encoder_ctx* ctx, int blocking);

//======================================================================================================================
// xavsplus_param_default: 填充默认参数
//======================================================================================================================
int xavsplus_param_default(xavsplus_param* param)
{
    if (!param)
        return -1;
    memset(param, 0, sizeof(xavsplus_param));

    // 输入参数默认值
    param->width = 1920;
    param->height = 1080;
    param->chroma_format = AVS_CHROMA_420;
    param->bit_depth = 8;
    param->profile = 0x20;               // JiZhun (VLC): 兼容 ffmpeg 标准 cavs 解码器
    param->level = AVS_LEVEL_4_2;       // 1080p 标准档级
    param->frame_rate_num = 25;
    param->frame_rate_den = 1;
    param->aspect_ratio = 3;            // 16:9 (与标准广播流一致)
    param->progressive_seq = 1;         // 逐行序列
    param->low_delay = 0;

    // 编码参数默认值
    param->keyint = 250;
    param->bframes = 0;
    param->b_adaptive = 1;
    param->qp = 28;
    param->fixed_qp = 0;
    param->aec_enable = 0;
    param->weight_quant_enable = 0;
    param->weight_quant_index = 1;    // enable 时默认 Base1 参数 (I 帧高频更粗, 标准推荐)
    param->weight_quant_model = 0;
    param->loop_filter_disable = 0;   // 环路滤波已实现, 默认启用
    param->sub_partition_disable = 0; // P 帧子分区搜索默认启用 (质量优先, 快档 preset 关闭)
    param->alpha_c_offset = 0;
    param->beta_offset = 0;
    param->threads = 1;
    param->verbose = 0;
    param->field_coding = 0;       // 默认帧编码
    param->top_field_first = 1;    // 默认顶场优先
    param->slice_rows = 0;         // 场编码条带行数: 0=自动

    // 码率控制默认值
    param->rc_method = 2;      // CQP
    param->bitrate = 2000;
    param->max_bitrate = 4000;
    // V11: VBV 缓冲默认 0 (让 ratecontrol_init 使用 bitrate 作为缓冲大小, 即 1 倍码率)
    // 与 x264 CBR 的 bufsize = bitrate 一致, 保证 VBV 反馈强度
    param->vbv_buffer_size = 0;
    // V10: 扩展 QP 范围到 AVS+ 标准 (0-63)
    param->qp_min = 5;
    param->qp_max = 63;
    param->qp_step = 4;
    param->lookahead_size = 0;
    param->crf = 23;
    param->crf_max = 0;

    // 运动估计默认值 (与 x264 一致: HEX + range 32)
    param->me_method = 1;       // 1=HEX
    param->me_range = 32;
    param->subme = 2;           // 0=无, 1=1/2, 2=1/2+1/4
    param->qpel_early_skip = 0; // 1/4 早停 (默认关, fast preset 启用)
    param->fast_skip = 0;       // QP 自适应早跳过 (默认关: 保持位精确基线)

    // 自适应量化默认值
    param->aq_mode = 0;
    param->aq_strength = 0.5;

    // RDO / Psy-RD 默认值
    // rdo_mode=1: 帧内 RDO; psy-rd 默认关闭 (实测 rdo2+psy-rd=1.0 在 SATD 代价框架下
    //   PSNR -0.5dB / 比特 +2% / 速度 -13%, 简化 psy 项收益为负; CLI --rdo/--psy-rd 可开启)
    param->rdo_mode = 1;
    param->psy_rd_strength = 0.0;

    // MB-tree 默认值
    param->mbtree_enable = 0;
    param->mbtree_strength = 1.0;

    // 场景切换检测默认值 (默认开启, 阈值与 x264 一致: 40.0)
    param->scenecut_enable = 1;
    param->scenecut_threshold = 40.0;

    // Trellis 量化默认值
    param->trellis_enable = 0;

    // 加权预测默认值
    param->weight_pred_enable = 0;

    // 2-pass 默认值
    param->pass = 0;

    return 0;
}

//======================================================================================================================
// xavsplus_param_default_preset: 填充默认参数 + 应用速度/质量等级 (x264 风格)
//   preset: ultrafast < superfast < veryfast < faster < fast < medium < slow < slower < veryslow < placebo
//   仅覆盖速度相关旋钮 (me_method / me_range / subme / rdo_mode), 其余保持默认。
//   调用后显式设置的参数会覆盖 preset 值。
//======================================================================================================================
int xavsplus_param_default_preset(xavsplus_param* param, const char* preset)
{
    if (!param)
        return -1;
    xavsplus_param_default(param);
    if (!preset || preset[0] == '\0')
        return 0;

    // 速度等级表: name, me_method, me_range, subme, qpel_early_skip, aec, trellis
    // 慢->快方向, x264 语义: 越慢 = 质量越高、速度越慢
    // qpel_early_skip: 1/4 早停 (内容相关, 运动提速明显/静态可能略降质)
    // aec: 熵编码 (0=VLC, 1=AEC)。slow 及更慢的档位自动启用 —— 这些档位是质量优先,
    //      同 QP 下 AEC 比 VLC 省 17~24% 码率 (PSNR 几乎不变), BD-rate 改善约 35 个点。
    //      代价: profile 升到广播档 0x48 (通用播放器可能不支持), 多线程走条带分组
    //      (16T 相比单条带再让出约 8 个点)。medium 及更快的档位保持 VLC:
    //      兼容 ffmpeg 标准 cavs 解码器 + WPP 细粒度并行。用 --aec / --no-aec 可覆盖。
    // trellis: 变换系数 RDO 量化。slow 及更慢自动启用 (精确 VLC 码率 + λ*=3.5),
    //      实测 BD-rate 再降 ~12 点; --trellis / --no-trellis 可覆盖。
    // lf: 环路滤波。ultrafast/superfast 关闭 (x264 ultrafast 语义): 省去逐 MB 滤波开销,
    //      解码端读图像头标志同步跳过; 参考帧为未滤波重建 (编解码一致)。
    // subpart: P 帧子分区搜索 (16x8/8x16/8x8)。veryfast 及更快关闭, 帧间限 16x16 ——
    //      分区搜索是快档最大热点 (每 MB 最多 7 次额外 ME), 关闭后快档速度接近 x264 档距。
    static const struct { const char* name; int me; int range; int subme; int qes; int aec; int trellis; int lf; int subpart; } s_presets[] = {
        { "placebo",   2, 64, 2, 0, 1, 1, 0, 0 },
        { "veryslow",  2, 64, 2, 0, 1, 1, 0, 0 },
        { "slower",    2, 48, 2, 0, 1, 1, 0, 0 },
        { "slow",      2, 32, 2, 0, 1, 1, 0, 0 },
        { "medium",    1, 32, 2, 0, 0, 0, 0, 0 },   // 默认等价 (逐位基线)
        { "fast",      1, 24, 2, 1, 0, 0, 0, 0 },   // 1/4 早停: 运动序列明显提速
        { "faster",    0, 16, 1, 0, 0, 0, 0, 0 },
        { "veryfast",  0, 16, 0, 0, 0, 0, 0, 1 },
        { "superfast", 0, 12, 0, 0, 0, 0, 1, 1 },
        { "ultrafast", 0,  8, 0, 0, 0, 0, 1, 1 },
    };
    int n = (int)(sizeof(s_presets) / sizeof(s_presets[0]));
    for (int i = 0; i < n; i++)
    {
        if (strcmp(preset, s_presets[i].name) == 0)
        {
            param->me_method             = s_presets[i].me;
            param->me_range              = s_presets[i].range;
            param->subme                 = s_presets[i].subme;
            param->qpel_early_skip       = s_presets[i].qes;
            param->aec_enable            = s_presets[i].aec;
            param->trellis_enable        = s_presets[i].trellis;
            param->loop_filter_disable   = s_presets[i].lf;
            param->sub_partition_disable = s_presets[i].subpart;
            return 0;
        }
    }
    return -1;  // 未知 preset
}

//======================================================================================================================
// xavsplus_param_check: 校验参数
//======================================================================================================================
int xavsplus_param_check(const xavsplus_param* param)
{
    if (!param)
        return -1;
    if (param->width <= 0 || param->height <= 0)
        return -1;
    if (param->width % 8 != 0 || param->height % 8 != 0)
        return -1;
    if (param->qp < 0 || param->qp > 63)
        return -1;
    if (param->qp_min < 0 || param->qp_min > 63)
        return -1;
    if (param->qp_max < 0 || param->qp_max > 63)
        return -1;
    if (param->qp_min > param->qp_max)
        return -1;
    if (param->keyint <= 0)
        return -1;
    if (param->bframes < 0)
        return -1;
    if (param->chroma_format != AVS_CHROMA_420 && param->chroma_format != AVS_CHROMA_422)
        return -1;
    // 场编码: height 必须是 8 的倍数 (内部自动 padding 到 32 对齐)
    return 0;
}

//======================================================================================================================
// xavsplus_param_parse: 解析单个参数 (键值对)
//======================================================================================================================
int xavsplus_param_parse(xavsplus_param* param, const char* name, const char* value)
{
    if (!param || !name || !value)
        return -1;

    // 输入参数
    if (strcmp(name, "width") == 0 || strcmp(name, "input-res") == 0)
        param->width = atoi(value);
    else if (strcmp(name, "height") == 0)
        param->height = atoi(value);
    else if (strcmp(name, "chroma") == 0)
        param->chroma_format = atoi(value);
    else if (strcmp(name, "profile") == 0)
        param->profile = (int)strtol(value, NULL, 0);
    else if (strcmp(name, "level") == 0)
        param->level = (int)strtol(value, NULL, 0);
    else if (strcmp(name, "fps") == 0 || strcmp(name, "frame_rate") == 0)
    {
        int num, den = 1;
        if (sscanf(value, "%d/%d", &num, &den) == 2)
        {
            param->frame_rate_num = num;
            param->frame_rate_den = den;
        }
        else
        {
            param->frame_rate_num = atoi(value);
            param->frame_rate_den = 1;
        }
    }
    else if (strcmp(name, "aspect_ratio") == 0)
        param->aspect_ratio = atoi(value);
    else if (strcmp(name, "progressive") == 0)
        param->progressive_seq = atoi(value);
    // 编码参数
    else if (strcmp(name, "keyint") == 0 || strcmp(name, "gop") == 0)
        param->keyint = atoi(value);
    else if (strcmp(name, "bframes") == 0)
        param->bframes = atoi(value);
    else if (strcmp(name, "qp") == 0)
        param->qp = atoi(value);
    else if (strcmp(name, "fixed_qp") == 0)
        param->fixed_qp = atoi(value);
    else if (strcmp(name, "aec") == 0 || strcmp(name, "aec_enable") == 0)
        param->aec_enable = atoi(value);
    else if (strcmp(name, "weight_quant") == 0)
        param->weight_quant_enable = atoi(value);
    else if (strcmp(name, "no_loop_filter") == 0 || strcmp(name, "loop_filter_disable") == 0)
        param->loop_filter_disable = atoi(value);
    else if (strcmp(name, "no_sub_partitions") == 0 || strcmp(name, "sub_partition_disable") == 0)
        param->sub_partition_disable = atoi(value);
    else if (strcmp(name, "alpha_c_offset") == 0)
        param->alpha_c_offset = atoi(value);
    else if (strcmp(name, "beta_offset") == 0)
        param->beta_offset = atoi(value);
    else if (strcmp(name, "threads") == 0)
        param->threads = atoi(value);
    else if (strcmp(name, "verbose") == 0)
        param->verbose = atoi(value);
    else if (strcmp(name, "field_coding") == 0 || strcmp(name, "field-coding") == 0)
        param->field_coding = atoi(value);
    else if (strcmp(name, "top_field_first") == 0)
        param->top_field_first = atoi(value);
    else if (strcmp(name, "slice_rows") == 0 || strcmp(name, "slice-rows") == 0)
        param->slice_rows = atoi(value);
    // 码率控制
    else if (strcmp(name, "rc_method") == 0)
    {
        if (strcmp(value, "cbr") == 0) param->rc_method = 0;
        else if (strcmp(value, "vbr") == 0) param->rc_method = 1;
        else if (strcmp(value, "cqp") == 0) param->rc_method = 2;
        else param->rc_method = atoi(value);
    }
    else if (strcmp(name, "bitrate") == 0)
        param->bitrate = atoi(value);
    else if (strcmp(name, "max_bitrate") == 0)
        param->max_bitrate = atoi(value);
    else if (strcmp(name, "vbv_bufsize") == 0)
        param->vbv_buffer_size = atoi(value);
    else if (strcmp(name, "qp_min") == 0)
        param->qp_min = atoi(value);
    else if (strcmp(name, "qp_max") == 0)
        param->qp_max = atoi(value);
    else if (strcmp(name, "qp_step") == 0)
        param->qp_step = atoi(value);
    else if (strcmp(name, "lookahead") == 0 || strcmp(name, "lookahead_size") == 0)
        param->lookahead_size = atoi(value);
    else
        return -1;   // 未知参数

    return 0;
}

//======================================================================================================================
// xavsplus_encoder_open: 创建编码器
//======================================================================================================================
void* xavsplus_encoder_open(xavsplus_param* param)
{
    if (!param)
        return NULL;
    if (xavsplus_param_check(param) != 0)
        return NULL;

    encoder_ctx* ctx = (encoder_ctx*)calloc(1, sizeof(encoder_ctx));
    if (!ctx)
        return NULL;

    ctx->param = *param;

    // 连续 B 帧数上限: 重排缓冲只有 XAVS_MAX_BFRAMES 个槽位, 超出会在编码中途
    // 丢弃输入帧 (process_one_frame 的溢出分支) → 码流帧数变少。此处钳制并告知。
    if (ctx->param.bframes > XAVS_MAX_BFRAMES)
    {
        fprintf(stderr, "[xavsplus] bframes=%d 超出上限 %d, 已钳制到 %d\n",
                ctx->param.bframes, XAVS_MAX_BFRAMES, XAVS_MAX_BFRAMES);
        ctx->param.bframes = XAVS_MAX_BFRAMES;
    }

    // AEC 熵编码的 aec_enable 标志只在广播档 (0x48) 扩展语法中写入码流,
    // 基准档 (0x20) 码流不含该标志, 解码器会按 VLC 解析 AEC 数据导致乱码.
    // 启用 AEC 时强制升级 profile 为广播档.
    if (ctx->param.aec_enable && ctx->param.profile != AVS_PROFILE_BROADCASTING)
        ctx->param.profile = AVS_PROFILE_BROADCASTING;

    // 加权量化标志位于广播档扩展语法, 同理需广播档 profile
    if (ctx->param.weight_quant_enable && ctx->param.profile != AVS_PROFILE_BROADCASTING)
        ctx->param.profile = AVS_PROFILE_BROADCASTING;

    // 2-pass VBR: 初始化统计/规划上下文
    //   pass 1: 编码中记录每帧 (类型/复杂度/bits/qp), close 时落盘
    //   pass 2: open 时加载 stats → 训练 R-Q 模型 → 全局 rate_factor → 逐帧规划 QP
    //   帧级并行 (bframes>0 且 threads>1) 下 worker 拿到的 rc2 是置空私有副本,
    //   无法按编码序消费规划表 → 该组合回退单遍 (明确告知, 避免静默降级)
    if (ctx->param.pass == 1 || ctx->param.pass == 2)
    {
        if (ctx->param.threads > 1 && ctx->param.bframes > 0)
        {
            fprintf(stderr, "[xavsplus] 2-pass 与帧级并行不兼容 (threads>1 且 bframes>0), 回退单遍\n");
            ctx->param.pass = 0;
        }
        else if (ctx->param.stats_file[0] == '\0')
        {
            fprintf(stderr, "[xavsplus] --pass 需要 --stats <file>, 回退单遍\n");
            ctx->param.pass = 0;
        }
        else
        {
            double fps = (double)ctx->param.frame_rate_num / (double)ctx->param.frame_rate_den;
            if (!(fps > 0.0))
                fps = 25.0;
            int vbv_kbps = ctx->param.vbv_buffer_size > 0 ? ctx->param.vbv_buffer_size
                                                          : ctx->param.bitrate;
            rc_2pass_init(&ctx->rc2, &ctx->param, fps, (double)vbv_kbps * 1000.0);

            if (ctx->param.pass == 2)
            {
                if (rc_2pass_load_stats(&ctx->rc2, ctx->param.stats_file) != 0)
                {
                    fprintf(stderr, "[xavsplus] pass 2 无法加载 stats '%s', 回退单遍\n",
                            ctx->param.stats_file);
                    rc_2pass_close(&ctx->rc2);
                    ctx->param.pass = 0;
                }
                else
                {
                    // 目标总位数 = 码率 * 帧数 / 帧率 (stats 帧数即 pass1 实际编码帧数)
                    double target = (double)ctx->param.bitrate * 1000.0
                                    * (double)ctx->rc2.frame_count / fps;
                    rc_2pass_plan(&ctx->rc2, target);
                }
            }
        }
    }


    // 初始化 SIMD dispatch table (x264-style runtime CPU detection)
    // 启用 SSE4.1 实现 (已验证与 C 实现位精确一致, 输出逐字节相同)
    dsp_funcs_init(&ctx->dsp, 1);

    // RD lambda 表 (按 QP 预计算, 单线程初始化, worker 只读)
    xavs_lambda_init();

    // VLC 码直接索引表 (替代逐系数 59 项线性扫描, 单线程初始化, worker 只读)
    vlc_lut_init();

    // 同步 ME 配置到 dsp / 运动估计模块 (默认值与硬编码一致, 仅用户显式指定时改变行为)
    ctx->dsp.me_method = ctx->param.me_method;
    ctx->dsp.subme     = ctx->param.subme;
    // 同步 RDO / psy-RD 配置 (analyse.c 从 dsp 读取; 此前未复制导致 CLI 选项无效)
    ctx->dsp.rdo_mode        = ctx->param.rdo_mode;
    ctx->dsp.psy_rd_strength = ctx->param.psy_rd_strength;
    g_mc_subme = ctx->param.subme;
    g_ana_sub_partition_disable = ctx->param.sub_partition_disable;

    // 加权量化矩阵: enable 时按 param 生成一次 (编解码一致: 解码器按图像头
    // weight_quant_index/model 重建同一矩阵); disable 时保持平坦 (与旧行为一致)
    ctx->wqm_active = 0;
    if (ctx->param.weight_quant_enable)
    {
        int wq_idx = ctx->param.weight_quant_index;
        int wq_model = ctx->param.weight_quant_model;
        if (wq_idx < 0 || wq_idx > 2) wq_idx = 1;
        if (wq_model < 0 || wq_model > 2) wq_model = 0;
        ctx->param.weight_quant_index = wq_idx;
        ctx->param.weight_quant_model = wq_model;
        build_wqm(ctx->wqm_buffer, wq_idx, NULL);   // delta 不用 (解码端 index!=0 读 delta, 写全 0 等价)
        if (wq_model != 0)
        {
            // build_wqm 当前仅实现模型 0 公式; 模型 1/2 需要额外索引表, 暂不支持
            fprintf(stderr, "[xavsplus] weight_quant_model=%d 暂不支持, 回退模型 0\n", wq_model);
            ctx->param.weight_quant_model = 0;
        }
        ctx->wqm_active = 1;
    }

    // --fast-skip 已改变编码决策, 同时启用 QP 自适应 1/4 精化早停
    // (同一思路: QP 越高, 亚像素收敛的残差越容易被量化吞掉, 码率代价 < 1%)
    g_mc_qpel_early_skip = ctx->param.qpel_early_skip || (ctx->param.fast_skip > 0);

    // 场编码: 强制 progressive_seq = 0 (隔行序列)
    if (ctx->param.field_coding)
        ctx->param.progressive_seq = 0;

    // 场编码: 系数扫描表恒用场扫描 (g_use_field_scan 为熵编码模块的全局开关,
    // 原在 encode_one_frame_field 内逐帧置位/复位; 帧级并行下改为 open 时一次性置位,
    // 使编码期间的读取成为线程安全常量)
    if (ctx->param.field_coding)
        g_use_field_scan = 1;

    // 序列/图像头初始化
    set_init_seq_header(&ctx->seq_hdr, &ctx->param);
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, AVS_PIC_TYPE_I, ctx->param.qp);

    // 宏块尺寸
    ctx->mb_width = (ctx->param.width + 15) / 16;
    if (ctx->param.field_coding)
    {
        ctx->coded_height = (ctx->param.height + 31) & ~31;  // 场编码: 对齐到32
        ctx->mb_height = 2 * (ctx->coded_height / 32);       // 确保偶数宏块行
        // 序列头写入对齐后的高度 (解码器据此分配缓冲区)
        ctx->seq_hdr.height = (uint16_t)ctx->coded_height;
    }
    else
    {
        ctx->coded_height = ctx->param.height;
        ctx->mb_height = (ctx->param.height + 15) / 16;
    }
    ctx->mb_count = ctx->mb_width * ctx->mb_height;

    // 分配宏块数组
    ctx->mb_array = (mb_info*)calloc(ctx->mb_count, sizeof(mb_info));
    ctx->mb_top_line = (mb_context*)calloc(ctx->mb_width, sizeof(mb_context));
    ctx->mb_cur_line = (mb_context*)calloc(ctx->mb_width, sizeof(mb_context));
    if (!ctx->mb_array || !ctx->mb_top_line || !ctx->mb_cur_line)
    {
        free(ctx->mb_array);
        free(ctx->mb_top_line);
        free(ctx->mb_cur_line);
        free(ctx);
        return NULL;
    }

    // 初始化位流写入器
    bits_writer_init(&ctx->bw);

    // 初始化 AEC 编码器
    aenc_init(&ctx->aenc, &ctx->bw);

    // 初始化码率控制
    ratecontrol_init(&ctx->rc, param);

    // 初始化
    ctx->frame_count = 0;
    ctx->display_count = 0;
    ctx->poc = 0;
    ctx->ref_count = 0;
    ctx->total_bits = 0;
    ctx->i_frame_count = 0;
    ctx->p_frame_count = 0;
    ctx->b_frame_count = 0;
    ctx->frames_since_last_i = 0;
    ctx->b_frames_pending = 0;
    ctx->b_frame_count_in = 0;
    ctx->b_frame_total = 0;
    ctx->gop_frame_count = 0;
    // 初始化
    memset(ctx->pending_pkts, 0, sizeof(ctx->pending_pkts));
    ctx->pending_count = 0;
    ctx->pending_idx = 0;

    // 参考帧 padded 缓冲已改为每帧自持有 (enc_frame.pad, 首次被用作参考时惰性分配构建),
    // ctx->ref_pad/ref_pad_bwd 仅为指向参考帧 pad 的非拥有别名, 不再在此分配
    // ctx->ref_pad_field 同理 (指向参考帧 field_pad 的别名), 也不再在此分配

    // 多线程 WPP 资源分配 (threads > 1; 帧编码与场编码均支持, 帧级线程池优先级更高)
    if (ctx->param.threads > 1)
    {
        if (wpp_open(ctx, ctx->param.threads, ctx->mb_width, ctx->mb_height) != 0)
        {
            ctx->param.threads = 1;
        }
    }

    // 帧级线程池 (bframes>0 且 threads>1 时启用, 优先于 WPP; 帧编码与场编码均支持)
    // B 帧组内并行 + P 链跨组流水是帧级并行的主要收益; bframes==0 时 P 链严格
    // 串行无帧间并行度, 保留 WPP。AEC 下帧级线程可用 (aenc 每帧独立, 相对 WPP 的优势)。
    // 场编码: 参考场 pad 已改为参考帧自持有 (enc_frame.field_pad), 故可帧级并行;
    //   同一帧内两场仍由同一 worker 顺序编码 (第二场依赖第一场重建), 与 ST 语义一致。
    ctx->ft = NULL;
    if (ctx->param.threads > 1 && ctx->param.bframes > 0)
    {
        if (frame_thread_open(ctx, ft_collect_record) != 0)
        {
            ctx->ft = NULL;
        }
    }

    // look-ahead 初始化 (改进1)
    ctx->la_count = 0;
    ctx->la_size = param->lookahead_size;
    if (ctx->la_size > LOOKAHEAD_MAX_SIZE)
        ctx->la_size = LOOKAHEAD_MAX_SIZE;

    return ctx;
}

//======================================================================================================================
// xavsplus_encoder_close: 关闭编码器
//======================================================================================================================
void xavsplus_encoder_close(void* encoder)
{
    encoder_ctx* ctx = (encoder_ctx*)encoder;
    if (!ctx)
        return;

    // 释放参考帧
    // 注意: ref_frames[0] 和 [1] 可能指向同一帧 (scenecut 后), 用 frame_release 避免双重释放
    frame_release(ctx->ref_frames[1]);
    if (ctx->ref_frames[0] != ctx->ref_frames[1])
        frame_release(ctx->ref_frames[0]);
    ctx->ref_frames[0] = NULL;
    ctx->ref_frames[1] = NULL;

    // 释放当前帧
    if (ctx->curr_frame)
    {
        frame_free_planes(ctx->curr_frame);
        free(ctx->curr_frame);
    }

    // 释放缓冲中未编码的 B 帧 (异常退出时的防御性清理)
    for (int i = 0; i < ctx->b_frame_count_in; i++)
    {
        if (ctx->b_frame_buf[i])
        {
            frame_destroy(ctx->b_frame_buf[i]);
            ctx->b_frame_buf[i] = NULL;
        }
    }

    // 释放 look-ahead 队列中未处理的帧 (改进1)
    for (int i = 0; i < ctx->la_count; i++)
    {
        if (ctx->la_frames[i])
            frame_destroy(ctx->la_frames[i]);
    }
    ctx->la_count = 0;

    // 释放帧级线程池 (须在 flush 之后: 全部在途帧已收集)
    if (ctx->ft)
        frame_thread_close(ctx);

    // 防御性清理: 未 flush 就关闭时, 待回包队列中仍可能残留已取出的位流缓冲
    for (int i = ctx->pending_idx; i < ctx->pending_count; i++)
    {
        if (ctx->pending_pkts[i].data)
        {
            free(ctx->pending_pkts[i].data);
            ctx->pending_pkts[i].data = NULL;
            ctx->pending_pkts[i].len = 0;
        }
    }
    ctx->pending_count = 0;
    ctx->pending_idx = 0;

    // 2-pass pass1: 把本遍统计写入 stats 文件 (供 pass2 规划)
    if (ctx->param.pass == 1 && ctx->param.stats_file[0] != '\0')
    {
        if (rc_2pass_save_stats(&ctx->rc2, ctx->param.stats_file) == 0 && ctx->param.verbose)
            fprintf(stderr, "[xavsplus] pass1 stats 已写入 %s (%d 帧)\n",
                    ctx->param.stats_file, ctx->rc2.frame_count);
    }
    rc_2pass_close(&ctx->rc2);

    bits_writer_destroy(&ctx->bw);
    ratecontrol_close(&ctx->rc);
    free(ctx->mb_array);
    free(ctx->mb_top_line);
    free(ctx->mb_cur_line);
    // 参考帧 padded 缓冲由各 enc_frame 自持有并随帧释放, 此处无需释放
    // (frame 编码的 pad 与场编码的 field_pad 均由参考帧自持有, ctx 内仅存别名)
    // 释放 WPP 多线程资源
    if (ctx->wpp)
        wpp_close(ctx);
    // 释放帧大块内存缓存 (最后一个编码器关闭时回收全部空闲块)
    frame_buf_cache_flush();
    free(ctx);
}

//======================================================================================================================
// 内部辅助: 确定图像类型 (显示顺序)
//   返回: 0=I, 1=P, 2=B
//   注意: 该函数在输入帧到达时调用, 按显示顺序确定类型
//======================================================================
static int determine_pic_type(encoder_ctx* ctx);

// 前向声明
static int encode_slice(encoder_ctx* ctx, int mb_y_start, int mb_y_end, int pic_type, int cur_qp);
static int encode_one_frame_field(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                                  int frame_complexity, xavsplus_packet* pic_out_list, int* out_count);
static int encode_slice_field(encoder_ctx* ctx, int mb_y_start, int mb_y_end,
                              int mb_y_offset, int field_pic_type, int field_parity,
                              int field_idx, int mb_height_field, int cur_qp);
void setup_field_references(encoder_ctx* ctx, enc_frame* frame,
                            int field_idx, int field_parity,
                            int pic_type, int mb_height_field);
// 场编码: 将 ctx->ref_pad_field[slot] 别名到 (ref, parity) 自持有的场平面 (定义在文件后部)
static void field_pad_alias(encoder_ctx* ctx, int slot, enc_frame* ref, int parity);

// 场编码扫描表切换 (定义在 entropy.c)
extern int g_use_field_scan;

static int determine_pic_type(encoder_ctx* ctx)
{
    int total = ctx->frame_count + ctx->b_frame_total;

    // 第 1 帧必须是 I 帧
    if (total == 0)
        return AVS_PIC_TYPE_I;

    // 到达 keyint 间隔: 强制 I 帧
    // keyint=N 表示 I 帧间隔为 N (I,P,...,P,I), 即 keyint-1 个非 I 帧后强制 I
    if (ctx->frames_since_last_i >= ctx->param.keyint - 1)
        return AVS_PIC_TYPE_I;

    // 场景切换检测: 当当前帧复杂度远大于前一帧时强制 I 帧
    // (避免在场景切换处用 P 帧导致质量骤降)
    // 注: 仅在 keyint >= 50 且帧数充足时启用 (避免短序列测试误触发)
    if (ctx->param.scenecut_enable && ctx->param.keyint >= 50 && ctx->frame_count > 10 &&
        ctx->last_frame_complexity > 0 && ctx->curr_frame_complexity > 0)
    {
        double ratio = (double)ctx->curr_frame_complexity / (double)ctx->last_frame_complexity;
        if (ratio > 3.0 && ctx->frames_since_last_i > 0)
            return AVS_PIC_TYPE_I;
    }

    // B 帧支持
    if (ctx->param.bframes > 0 && ctx->b_frames_pending < ctx->param.bframes)
    {
        ctx->b_frames_pending++;
        return AVS_PIC_TYPE_B;
    }

    // 默认 P 帧
    ctx->b_frames_pending = 0;
    return AVS_PIC_TYPE_P;
}

//======================================================================================================================
// 场编码: 设置参考场 (4 个) 和距离参数
//   与解码器 avsplus.c:10463-10593 一致
//   注: 当前阶段仅支持 topfield_first=1 (顶场优先)
//======================================================================
void setup_field_references(encoder_ctx* ctx, enc_frame* frame,
                            int field_idx, int field_parity,
                            int pic_type, int mb_height_field)
{
    int curr_poc = frame->poc;
    (void)mb_height_field;

    // B 场编码: 4 个参考场 = 前向异极性/后向同极性/前向同极性/后向异极性
    // (与解码器 avsplus.c:10649-10706 第一场, 10730-10755 第二场一致)
    // 注: 第二场不重新设置 ref_pad_field, 保持第一场的物理布局 (与解码器一致),
    //     因为第二场的 ref_dist 按新极性关系计算, 物理布局不变才能匹配.
    if (pic_type == AVS_PIC_TYPE_B)
    {
        enc_frame* fwd_ref = (ctx->ref_count > 0) ? ctx->ref_frames[0] : NULL;
        enc_frame* bwd_ref = (ctx->ref_count > 1) ? ctx->ref_frames[1] : NULL;

        // 仅第一场设置 ref_pad_field 物理布局:
        //   [0]=前向异极性(相对第一场), [1]=后向同极性, [2]=前向同极性, [3]=后向异极性
        // 第二场保持该布局: [0]变为前向同极性(相对第二场), [1]变为后向异极性, 等.
        if (field_idx == 0)
        {
            int opp_parity = 1 - field_parity;
            // 别名到参考帧自持有的场平面 (原为共享 ctx->ref_pad_field 缓冲区)
            field_pad_alias(ctx, 0, fwd_ref, opp_parity);
            field_pad_alias(ctx, 2, fwd_ref, field_parity);
            field_pad_alias(ctx, 1, bwd_ref, field_parity);
            field_pad_alias(ctx, 3, bwd_ref, opp_parity);
        }

        // ref_dist 计算 (avsplus.c:10685-10688 第一场, 10735-10738 第二场)
        int rd0, rd1, rd2, rd3;
        if (field_idx == 0)
        {
            rd0 = (fwd_ref) ? (curr_poc - fwd_ref->poc + 511) & 511 : 1;
            rd2 = (fwd_ref) ? (curr_poc - fwd_ref->poc + 512) & 511 : 2;
            rd1 = (bwd_ref) ? (bwd_ref->poc - curr_poc + 512) & 511 : 2;
            rd3 = (bwd_ref) ? (bwd_ref->poc - curr_poc + 513) & 511 : 3;
        }
        else
        {
            rd0 = (fwd_ref) ? (curr_poc - fwd_ref->poc + 512) & 511 : 2;
            rd2 = (fwd_ref) ? (curr_poc - fwd_ref->poc + 513) & 511 : 3;
            rd1 = (bwd_ref) ? (bwd_ref->poc - curr_poc + 511) & 511 : 1;
            rd3 = (bwd_ref) ? (bwd_ref->poc - curr_poc + 512) & 511 : 2;
        }
        if (rd0 == 0) rd0 = 1;
        if (rd1 == 0) rd1 = 2;
        if (rd2 == 0) rd2 = 2;
        if (rd3 == 0) rd3 = 3;

        ctx->ref_dist_field[0] = rd0;  // 前向异极性
        ctx->ref_dist_field[1] = rd1;  // 后向同极性
        ctx->ref_dist_field[2] = rd2;  // 前向同极性
        ctx->ref_dist_field[3] = rd3;  // 后向异极性
        ctx->den_dist_field[0] = 512 / rd0;
        ctx->den_dist_field[1] = 512 / rd1;
        ctx->den_dist_field[2] = 512 / rd2;
        ctx->den_dist_field[3] = 512 / rd3;
        // back_mv_scale 在 encode_slice_field 中根据 ref_dist_field 计算
        return;
    }

    if (field_idx == 0)
    {
        // 第一场
        if (pic_type == AVS_PIC_TYPE_I)
        {
            // I 帧第一场: 无参考场
            for (int f = 0; f < 4; f++)
                ctx->ref_dist_field[f] = 0;
            return;
        }

        // P 帧第一场: 4 个参考场
        // ref_pad_field[0] = ref0 异极性场, [1] = ref0 同极性场
        // ref_pad_field[2] = ref1 异极性场, [3] = ref1 同极性场
        // topfield_first=1: 顶场(offset 0)=parity 0, 底场(offset pitch)=parity 1
        // 异极性 = 1 - field_parity, 同极性 = field_parity
        if (ctx->ref_count > 0 && ctx->ref_frames[0])
        {
            enc_frame* ref0 = ctx->ref_frames[0];
            int opp_parity = 1 - field_parity;
            field_pad_alias(ctx, 0, ref0, opp_parity);
            field_pad_alias(ctx, 1, ref0, field_parity);

            int rd0 = (curr_poc - ref0->poc + 511) & 511;  // 异极性
            int rd1 = (curr_poc - ref0->poc + 512) & 511;  // 同极性
            if (rd0 == 0) rd0 = 1;
            if (rd1 == 0) rd1 = 2;
            ctx->ref_dist_field[0] = rd0;
            ctx->ref_dist_field[1] = rd1;
            ctx->den_dist_field[0] = 512 / rd0;
            ctx->den_dist_field[1] = 512 / rd1;
            // P 场第一场: 填充 bd_dist[0][0..3] 供后续 B_Direct 使用 (与解码器 avsplus.c:10515-10518 一致)
            frame->bd_dist[0][0] = 16384 / rd0;
            frame->bd_dist[0][1] = 16384 / rd1;
        }
        if (ctx->ref_count > 1 && ctx->ref_frames[1])
        {
            enc_frame* ref1 = ctx->ref_frames[1];
            int opp_parity = 1 - field_parity;
            field_pad_alias(ctx, 2, ref1, opp_parity);
            field_pad_alias(ctx, 3, ref1, field_parity);

            int rd2 = (curr_poc - ref1->poc + 511) & 511;
            int rd3 = (curr_poc - ref1->poc + 512) & 511;
            if (rd2 == 0) rd2 = 3;
            if (rd3 == 0) rd3 = 4;
            ctx->ref_dist_field[2] = rd2;
            ctx->ref_dist_field[3] = rd3;
            ctx->den_dist_field[2] = 512 / rd2;
            ctx->den_dist_field[3] = 512 / rd3;
            frame->bd_dist[0][2] = 16384 / rd2;
            frame->bd_dist[0][3] = 16384 / rd3;
        }
        // I 帧第一场: bd_dist[0][0..1] = 0 (无参考, 与解码器 avsplus.c:10364-10365 一致)
        if (pic_type == AVS_PIC_TYPE_I)
        {
            frame->bd_dist[0][0] = 0;
            frame->bd_dist[0][1] = 0;
        }
    }
    else
    {
        // 第二场: ref_pad_field[0] = 当前帧第一场, [1..3] = ref 帧的场
        // 当前帧第一场存储在 offset 0 (topfield_first=1: 顶场=offset 0)
        int first_field_parity = 1 - field_parity;  // 第一场的极性
        field_pad_alias(ctx, 0, frame, first_field_parity);

        ctx->ref_dist_field[0] = 1;  // 同帧相邻场
        ctx->den_dist_field[0] = 512;
        // I/P 帧第二场: bd_dist[1][0] = 16384/ref_dist[0] = 16384 (与解码器 avsplus.c:10405-10406 一致)
        frame->bd_dist[1][0] = 16384;
        frame->bd_dist[1][1] = 0;

        if (pic_type == AVS_PIC_TYPE_I)
        {
            // I 帧第二场: 仅 1 个参考场 (当前帧第一场)
            ctx->ref_dist_field[1] = 0;
            ctx->ref_dist_field[2] = 0;
            ctx->ref_dist_field[3] = 0;
            return;
        }

        // P 帧第二场: ref_pad_field[1] = ref0 同极性, [2] = ref0 异极性, [3] = ref1 同极性
        if (ctx->ref_count > 0 && ctx->ref_frames[0])
        {
            enc_frame* ref0 = ctx->ref_frames[0];
            field_pad_alias(ctx, 1, ref0, field_parity);
            field_pad_alias(ctx, 2, ref0, 1 - field_parity);

            int rd1 = (curr_poc - ref0->poc + 512) & 511;  // 同极性
            int rd2 = (curr_poc - ref0->poc + 513) & 511;  // 异极性
            if (rd1 == 0) rd1 = 2;
            if (rd2 == 0) rd2 = 3;
            ctx->ref_dist_field[1] = rd1;
            ctx->ref_dist_field[2] = rd2;
            ctx->den_dist_field[1] = 512 / rd1;
            ctx->den_dist_field[2] = 512 / rd2;
            // P 场第二场: bd_dist[1][1..2] (与解码器 avsplus.c:10590-10593 一致)
            frame->bd_dist[1][1] = 16384 / rd1;
            frame->bd_dist[1][2] = 16384 / rd2;
        }
        if (ctx->ref_count > 1 && ctx->ref_frames[1])
        {
            enc_frame* ref1 = ctx->ref_frames[1];
            field_pad_alias(ctx, 3, ref1, field_parity);  // 同极性

            int rd3 = (curr_poc - ref1->poc + 512) & 511;
            if (rd3 == 0) rd3 = 4;
            ctx->ref_dist_field[3] = rd3;
            ctx->den_dist_field[3] = 512 / rd3;
            frame->bd_dist[1][3] = 16384 / rd3;
        }
    }
}

//======================================================================================================================
// 场编码: 编码一个场条带 (显式位流/AEC/上下文, 供单条带 ST 路径与多条带并行路径共用)
//   本条带编码 [r0, r1) 宏块行; slice_mb_y 为条带头写入的起始宏块行号 (= 场偏移 + r0)
//   行间通过交换 top/cur 双缓冲传播上下文 (与解码器 topLine/curLine 交换一致)
//   条带首行的 top 上下文被 reset (与解码器 reset_top_mbs_* 一致), 且帧内分析按
//   top_avail=(mb_y>r0) 处理, 使条带边界两侧无像素依赖 (可并行, 且符合标准)
//======================================================================================================================
int encode_slice_field_area(encoder_ctx* ctx, int r0, int r1, int slice_mb_y,
                            int field_pic_type, int field_parity,
                            int field_idx, int mb_height_field, int cur_qp,
                            bits_writer* bw, aec_encoder* aenc,
                            mb_context* left_ctx, mb_context** top_io, mb_context** cur_io)
{
    int mb_y_start = r0;
    int mb_y_end   = r1;

    // 写入条带头
    int is_pb = (field_pic_type != AVS_PIC_TYPE_I);
    int slice_weight_flag = 0;
    int b_fixed_qp = ctx->param.fixed_qp;
    set_write_slice_header(bw, slice_mb_y, &ctx->pic_hdr, is_pb,
                           slice_weight_flag, cur_qp, b_fixed_qp, NULL);

    if (aenc)
    {
        bits_writer_make_byte_aligned(bw);
        aenc_reset(aenc);
    }

    // 重置宏块上下文: 条带首行重置 top + left 为不可用
    // (与解码器 decode_slice_* 入口 reset_top_mbs_* 一致, 后续行通过交换传播上下文)
    macroblock_reset_context(left_ctx, *top_io, ctx->mb_width);

    // 准备宏块编码上下文
    mb_encode_ctx mb_ctx;
    memset(&mb_ctx, 0, sizeof(mb_ctx));
    mb_ctx.dsp = &ctx->dsp;
    mb_ctx.bw = bw;
    mb_ctx.aenc = aenc;
    mb_ctx.aec_enable = ctx->param.aec_enable;
    mb_ctx.curr = ctx->curr_frame;
    // 参考帧指针:
    //   第二场按 P 场编码时, setup_field_references 把 ref_pad_field[0] 指向"当前帧第一场"
    //   (同帧相邻场), 因此 ref[0] 必须指向当前帧。否则首帧 (ref_count==0) 时 ref[0]=NULL 会让
    //   macroblock_encode_p 在写完 mb_type/ref_idx/mvd 后提前 return -1 (漏写 cbp/qp_delta/残差),
    //   使解码器解析错位、整个第二场丢失; 同时 macroblock_reconstruct 会跳过重建。
    //   (与解码器 decode_frame_I 第二场 ref_pics[0]=当前帧 语义一致)
    if (field_pic_type == AVS_PIC_TYPE_P && field_idx == 1)
        mb_ctx.ref[0] = ctx->curr_frame;
    else
        mb_ctx.ref[0] = ctx->ref_count > 0 ? ctx->ref_frames[0] : NULL;
    mb_ctx.ref[1] = NULL;
    mb_ctx.fixed_qp = ctx->param.fixed_qp;
    mb_ctx.cur_qp = cur_qp;
    mb_ctx.prev_qp_delta = 0;
    mb_ctx.pic_type = field_pic_type;
    mb_ctx.frame_coding = 0;   // 场编码
    mb_ctx.pic_ref_flag = ctx->pic_hdr.pic_ref_flag;
    mb_ctx.skip_mode_flag = ctx->pic_hdr.skip_mode_flag;
    mb_ctx.weight_quant_enable = ctx->param.weight_quant_enable;
    mb_ctx.wqm = ctx->wqm_active ? ctx->wqm_buffer : NULL;
    // RC 驱动量化偏置 (CBR/VBR 超支时压低, CQP/CRF 恒为 round)
    mb_ctx.qz_bias_inter = ctx->rc.cur_bias;
    mb_ctx.qz_bias_intra = ctx->rc.cur_bias_intra;
    mb_ctx.emergency_skip = (ctx->rc.emergency_level >= 1);
    mb_ctx.left_mb = left_ctx;
    // top_line/cur_line 在行循环内设置 (需交换双缓冲)
    mb_ctx.mb_width = ctx->mb_width;
    mb_ctx.back_idx_xor = 0;   // P 场编码

    // B 场编码: 设置后向参考帧和 B_Direct 参数
    if (field_pic_type == AVS_PIC_TYPE_B)
    {
        mb_ctx.ref[1] = ctx->ref_count > 1 ? ctx->ref_frames[1] : NULL;
        mb_ctx.back_idx_xor = 3;  // 场编码 B 帧 (avsplus.c:10653)
        // back_mv_scale (avsplus.c:10702-10705)
        mb_ctx.back_mv_scale[0] = ctx->ref_dist_field[3] * ctx->den_dist_field[0];
        mb_ctx.back_mv_scale[1] = 0;
        mb_ctx.back_mv_scale[2] = ctx->ref_dist_field[1] * ctx->den_dist_field[2];
        mb_ctx.back_mv_scale[3] = 0;

        // B_Direct 的 col_mvs 设置 (指向后向参考帧的 col_mvs)
        if (mb_ctx.ref[1] && mb_ctx.ref[1]->col_mvs)
        {
            mb_ctx.col_frame = mb_ctx.ref[1];
            mb_ctx.col_topfield_first = mb_ctx.ref[1]->topfield_first;
            mb_ctx.col_mb_row_cnt = mb_height_field;
            mb_ctx.col_mvs_base = mb_ctx.ref[1]->col_mvs;
            mb_ctx.col_frame_coding = 0;  // 后向参考帧也是场编码
            mb_ctx.col_mb_width = ctx->mb_width;
            // col_mvs 带场偏移 (第一阶段: dec_idx = field_idx)
            mb_ctx.col_mvs = mb_ctx.ref[1]->col_mvs + field_idx * ctx->mb_width * mb_height_field;
        }
    }

    // 场编码参数
    mb_ctx.field_parity = field_parity;
    mb_ctx.field_idx = field_idx;
    mb_ctx.mb_height_field = mb_height_field;
    mb_ctx.field_stride_mult = 2;
    mb_ctx.cur_ref_idx = 0;    // 第一阶段: 固定 ref_idx=0
    for (int p = 0; p < 3; p++)
        mb_ctx.field_plane_offset[p] = field_parity * ctx->curr_frame->strides[p];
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

    // 场编码像素访问参数
    int field_stride_y = ctx->curr_frame->strides[0] * 2;
    int field_off_y = field_parity * ctx->curr_frame->strides[0];
    int pic_h_field = ctx->coded_height / 2;

    // col_mvs 偏移: 第一场在前半, 第二场在后半
    int col_off = field_idx * ctx->mb_width * mb_height_field;

    // 行间双缓冲指针 (与解码器 topLine/curLine 交换一致)
    mb_context* top_line_ptr = *top_io;
    mb_context* cur_line_ptr = *cur_io;

    // 逐行编码 (条带内行间通过交换 top/cur 传播上下文)
    for (int mb_y = mb_y_start; mb_y < mb_y_end; mb_y++)
    {
        // 非首行: 交换 top/cur 指针, 仅重置左边界
        if (mb_y > mb_y_start)
        {
            mb_context* tmp = top_line_ptr;
            top_line_ptr = cur_line_ptr;
            cur_line_ptr = tmp;
            macroblock_reset_left_context(left_ctx);
            // 与解码器 decode_slice_P_AEC 一致: 行间重置 mvd_a
            memset(mb_ctx.mvd_abs, 0, sizeof(mb_ctx.mvd_abs));
        }
        mb_ctx.top_line = top_line_ptr;
        mb_ctx.cur_line = cur_line_ptr;

    // 逐宏块编码
    for (int mb_x = 0; mb_x < ctx->mb_width; mb_x++)
    {
        mb_info* mb = &ctx->mb_array[mb_y * ctx->mb_width + mb_x];
        mb_ctx.mb_x = mb_x;
        mb_ctx.mb_y = mb_y;

        memset(mb, 0, sizeof(mb_info));
        mb->mb_x = mb_x;
        mb->mb_y = mb_y;
        mb->mb_index = mb_y * ctx->mb_width + mb_x;
        mb->pic_type = field_pic_type;

        // MB 级 VBV: 记录编码前 bits, 调整 QP (改进3)
        // 场编码: 第二场 mb_y 需加场偏移
        int bits_before = bits_writer_bits(bw);
        int effective_mb_y = mb_y + field_idx * mb_height_field;
        int adjusted_qp = ratecontrol_mb_vbv_adjust(&ctx->rc, mb_x, effective_mb_y,
                                                    ctx->mb_width, ctx->mb_height, cur_qp);
        // AQ 自适应量化: 基于宏块方差调整 QP (场编码用场步长/场偏移, 与帧路径一致)
        if (ctx->param.aq_mode == 1 && ctx->param.aq_strength > 0.0)
        {
            const uint8_t* mb_src = ctx->curr_frame->planes[0] + field_off_y +
                                    mb_y * 16 * field_stride_y + mb_x * 16;
            int aq_offset = aq_compute_qp_offset(mb_src, field_stride_y,
                                                  ctx->param.aq_strength, cur_qp);
            adjusted_qp += aq_offset;
            if (adjusted_qp < ctx->param.qp_min) adjusted_qp = ctx->param.qp_min;
            if (adjusted_qp > ctx->param.qp_max) adjusted_qp = ctx->param.qp_max;
        }
        mb->qp = adjusted_qp;

        if (field_pic_type == AVS_PIC_TYPE_I)
        {
            // I 场: 帧内模式决策 (使用场步长)
            const uint8_t* src = ctx->curr_frame->planes[0] + field_off_y;
            const uint8_t* recon = ctx->curr_frame->planes[0] + field_off_y;
            int cs = ctx->curr_frame->strides[1];
            int field_off_c = field_parity * cs;
            int field_stride_c = cs * 2;
            const uint8_t* src_cb = ctx->curr_frame->planes[1] + field_off_c;
            const uint8_t* src_cr = ctx->curr_frame->planes[2] + field_off_c;
            const uint8_t* recon_cb = ctx->curr_frame->planes[1] + field_off_c;
            const uint8_t* recon_cr = ctx->curr_frame->planes[2] + field_off_c;

            analyse_result_t result;
            analyse_intra_mb(&ctx->dsp, mb_x, mb_y, src, field_stride_y,
                             recon, field_stride_y,
                             src_cb, src_cr, recon_cb, recon_cr, field_stride_c,
                             &result, cur_qp, ctx->mb_width, mb_y > mb_y_start);

            mb->mb_type = 0;   // I_8x8
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            macroblock_encode_i(&mb_ctx, mb);
        }
        else if (field_pic_type == AVS_PIC_TYPE_B)
        {
            // B 场: 双向预测模式决策
            const uint8_t* src = ctx->curr_frame->planes[0] + field_off_y;
            // 前向参考场: ref_pad_field[0] (异极性) 或 [2] (同极性), 第一阶段用 [0]
            const uint8_t* ref_fwd = ctx->ref_pad_field[0][0] + MC_PAD * ctx->ref_pad_field_stride[0][0] + MC_PAD;
            int ref_fwd_stride = ctx->ref_pad_field_stride[0][0];
            // 后向参考场: ref_pad_field[1] (同极性)
            const uint8_t* ref_bwd = ctx->ref_pad_field[1][0] + MC_PAD * ctx->ref_pad_field_stride[1][0] + MC_PAD;
            int ref_bwd_stride = ctx->ref_pad_field_stride[1][0];
            const uint8_t* ref_fwd_pad = ctx->ref_pad_field[0][0];
            int ref_fwd_pad_stride = ctx->ref_pad_field_stride[0][0];
            const uint8_t* ref_bwd_pad = ctx->ref_pad_field[1][0];
            int ref_bwd_pad_stride = ctx->ref_pad_field_stride[1][0];
            // B_Sym 后向异极性参考场 (ref_idx=3)
            const uint8_t* ref_bwd_opp_pad = ctx->ref_pad_field[3][0];
            int ref_bwd_opp_pad_stride = ctx->ref_pad_field_stride[3][0];
            // 前向同极性参考场 (ref_idx=2, B_Direct 前向 ref_idx=2 时使用)
            const uint8_t* ref_fwd_same_pad = ctx->ref_pad_field[2][0];
            int ref_fwd_same_pad_stride = ctx->ref_pad_field_stride[2][0];

            analyse_result_t result;
            int search_range = ctx->param.me_range;
            // B 场模式决策 (第一阶段: 简化为 B_Direct 优先)
            analyse_b_mb_field(&ctx->dsp, mb_x, mb_y, src, field_stride_y,
                               ref_fwd, ref_fwd_stride, ref_bwd, ref_bwd_stride,
                               ref_fwd_pad, ref_fwd_pad_stride,
                               ref_bwd_pad, ref_bwd_pad_stride,
                               ref_bwd_opp_pad, ref_bwd_opp_pad_stride,
                               ref_fwd_same_pad, ref_fwd_same_pad_stride,
                               ctx->param.width, pic_h_field,
                               mb_ctx.col_mvs_base, ctx->mb_width, mb_height_field,
                               ctx->ref_dist_field, mb_ctx.back_mv_scale,
                               mb_ctx.col_frame, field_idx,
                               &result, cur_qp, search_range,
                               0, 0, 0, 0);

            mb->mb_type = result.mb_type;
            mb->pic_type = field_pic_type;
            mb->b_mb_type = result.b_mb_type;
            mb->b_pred_flag = result.b_pred_flag;
            memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 4);
            memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 4);
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            // 与解码器一致: 未使用方向的 MV/ref_idx 清零 (场编码同样适用)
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
        }
        else
        {
            // P 场: 帧间模式决策
            const uint8_t* src = ctx->curr_frame->planes[0] + field_off_y;
            // 参考场: ref_pad_field[0] 的 padded 数据 (已含 MC_PAD 偏移)
            const uint8_t* ref = ctx->ref_pad_field[0][0] + MC_PAD * ctx->ref_pad_field_stride[0][0] + MC_PAD;
            int ref_stride = ctx->ref_pad_field_stride[0][0];

            analyse_result_t result;
            int search_range = ctx->param.me_range;
            // 场编码第一阶段: 固定 ref_idx=0 (ref_pad_field[0]), 不做参考场选择
            // MVP 感知 ME: 场编码 MVP 基于 ref_dist_field[0]
            // 场编码不使用整帧 hpel 平面 (场几何不同), 传空句柄走逐块插值路径
            mv_t mvp0 = macroblock_mvp_p16x16(&mb_ctx, 0);
            mv_t skip_mv = compute_skip_mv_p16x16(&mb_ctx);
            analyse_inter_mb(&ctx->dsp, mb_x, mb_y, src, field_stride_y,
                             ref, ref_stride, NULL, 0,
                             ctx->param.width, pic_h_field,
                             &result, cur_qp, search_range,
                             mvp0.x, mvp0.y, mvp0.x, mvp0.y,
                             mc_hpel_get(NULL), mc_hpel_get(NULL), ctx->param.fast_skip,
                             skip_mv.x, skip_mv.y);

            // P_Skip 色度检查 (与帧编码逻辑一致)
            if (result.is_skip)
            {
                int cs = ctx->curr_frame->strides[1];
                int field_off_c = field_parity * cs;
                int field_stride_c = cs * 2;
                const uint8_t* src_cu = ctx->curr_frame->planes[1] + field_off_c + (mb_y * 8) * field_stride_c + (mb_x * 8);
                const uint8_t* ref_cu = ctx->ref_pad_field[0][1] + MC_PAD * ctx->ref_pad_field_stride[0][1] + MC_PAD + (mb_y * 8) * ctx->ref_pad_field_stride[0][1] + (mb_x * 8);
                const uint8_t* src_cv = ctx->curr_frame->planes[2] + field_off_c + (mb_y * 8) * field_stride_c + (mb_x * 8);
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
            mb->qp = adjusted_qp;

            int is_skip = result.is_skip;
            macroblock_encode_p(&mb_ctx, mb, is_skip);

            // 填充 col_mvs (加场偏移, 按 mb_type 分区, 与解码器 MC_macroblock_P{16x8,8x16,8x8} 一致)
            if (ctx->curr_frame->col_mvs)
            {
                enc_col_mvs* col = &ctx->curr_frame->col_mvs[col_off + mb_y * ctx->mb_width + mb_x];
                int8_t col_ref = (mb->mb_type >= 5) ? -1 : 0;
                mv_t col_mvs[4];
                if (col_ref < 0)  // I_8x8: MV 无效, 显式清零
                {
                    for (int j = 0; j < 4; j++) { col_mvs[j].x = 0; col_mvs[j].y = 0; }
                }
                else if (mb->mb_type == 4)  // P_8x8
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
                for (int j = 0; j < 4; j++)
                {
                    col->ref_idxs[j] = col_ref;
                    col->mvs[j][0] = col_mvs[j].x;
                    col->mvs[j][1] = col_mvs[j].y;
                }
            }
        }

        // MB 级 VBV: 更新已用 bits (改进3)
        int mb_bits = bits_writer_bits(bw) - bits_before;
        ratecontrol_mb_vbv_update(&ctx->rc, mb_bits, mb->cbp);

        // AEC: 非本条带最后一个宏块写入 stuffing bit = 0
        // 本条带最后一个宏块的 stuffing bit = 1 由 aenc_flush 写入
        // 对应解码器: dec_macroblock 后调用 dec_stuffing_bit, 返回 1 则结束条带
        if (aenc && !(mb_y == mb_y_end - 1 && mb_x == ctx->mb_width - 1))
        {
            aenc_stuffing_bit(aenc, 0);
        }
    }   // end mb_x loop
    }   // end mb_y loop

    // 写回交换后的双缓冲指针
    *top_io = top_line_ptr;
    *cur_io = cur_line_ptr;

    // AEC 刷新 (若使用 AEC)
    if (aenc)
    {
        aenc_flush(aenc);
    }

    // 字节对齐
    bits_writer_make_byte_aligned(bw);

    return 0;
}

//======================================================================================================================
// 场编码: 编码一个场条带 (单条带 ST 路径; 整场一个 slice)
//   mb_y_offset: 第一场=0, 第二场=mb_height_field (条带头起始行偏移)
//======================================================================================================================
static int encode_slice_field(encoder_ctx* ctx, int mb_y_start, int mb_y_end,
                              int mb_y_offset, int field_pic_type, int field_parity,
                              int field_idx, int mb_height_field, int cur_qp)
{
    aec_encoder* aenc = ctx->param.aec_enable ? &ctx->aenc : NULL;
    return encode_slice_field_area(ctx, mb_y_start, mb_y_end, mb_y_start + mb_y_offset,
                                   field_pic_type, field_parity, field_idx,
                                   mb_height_field, cur_qp,
                                   &ctx->bw, aenc, &ctx->mb_left,
                                   &ctx->mb_top_line, &ctx->mb_cur_line);
}

//======================================================================================================================
// 场编码单帧核心 (ST 路径与帧级线程 worker 共用): 写图像头 → 两场编码 → 环路滤波 → 打包
//   I 帧: 第一场 I 场, 第二场 P 场 (参考第一场); P/B 帧: 两场同类型
//   两场码流合并在一个输出包中
//   不含 RC select/update 与统计 (由调用方负责), 保证位流与 ST 逐比特一致
//   注: g_use_field_scan 在场编码下由 open 时一次性置 1, 本处不再逐帧设置 (线程安全)
//======================================================================================================================
void encode_one_frame_field_core(encoder_ctx* ctx, enc_frame* frame, int pic_type, int qp,
                                 xavsplus_packet* pkt, int* out_bits)
{
    enc_frame* saved_curr = ctx->curr_frame;
    ctx->curr_frame = frame;

    // 设置 topfield_first (供 B_Direct 的 dec_idx 计算用, 必须在编码前设置)
    frame->topfield_first = ctx->param.top_field_first;

    // MB 级 VBV 帧级初始化 (改进3) — 使用本帧 ctx 的 rc (ST=共享; worker=私有快照)
    ratecontrol_mb_vbv_init(&ctx->rc, qp, ctx->mb_count,
                            (double)ctx->rc.mb_vbv_frame_target);

    // 初始化图像头
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, pic_type, qp);
    ctx->pic_hdr.pic_distance = ctx->display_count & 0xFF;

    // 重置位流
    bits_writer_reset(&ctx->bw, ctx->mb_count * 256 * 8);

    // 写序列头 (仅第 1 帧)
    if (ctx->frame_count == 0)
    {
        bits_writer_set_prevent(&ctx->bw, 0);
        set_write_sequence_header(&ctx->bw, &ctx->seq_hdr);
    }

    // 写图像头 (两场共用一个图像头, 只写一次)
    // 图像头需要伪起始码防止 (GB/T 20090.16 附录A)
    bits_writer_set_prevent(&ctx->bw, 1);
    if (pic_type == AVS_PIC_TYPE_I)
        set_write_picture_header_i(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    else
        set_write_picture_header_pb(&ctx->bw, &ctx->pic_hdr, &ctx->seq_hdr);
    // 显式写入 stop bit 防止图像头恰好字节对齐时解码器 bits_reader_exhausted 误判
    // (P 帧场编码 + LF 启用时图像头恰好 56 位 = 7 字节, 解码器解析完全部位后
    //  bits_reader_exhausted 返回 true 导致 parse_pic_header_pb 失败)
    bits_writer_write1(&ctx->bw, 1);

    // 分配 col_mvs (仅 I/P 帧, B 帧不作为参考不需要)
    if (pic_type != AVS_PIC_TYPE_B)
        frame_alloc_col_mvs(frame, ctx->mb_count);

    // I 帧: col_mvs 初始化为 -1 (第一场无运动信息)
    if (pic_type == AVS_PIC_TYPE_I && frame->col_mvs)
    {
        for (int i = 0; i < ctx->mb_count; i++)
            for (int j = 0; j < 4; j++)
                frame->col_mvs[i].ref_idxs[j] = -1;
    }

    // 场宏块行数
    int mb_height_field = ctx->mb_height / 2;

    // 确定编码顺序 (topfield_first=1: 先编顶场, 再编底场)
    int first_parity = ctx->param.top_field_first ? 0 : 1;   // 第一场极性
    int second_parity = 1 - first_parity;                     // 第二场极性

    // 启用伪起始码防止 (GB/T 20090.16 附录A):
    // 解码端 split_and_purify_sc_unit -> remove_faked_start_code 会正确恢复,
    // 对 VLC 和 AEC 均适用, 不会导致算术解码器位流错位.
    bits_writer_set_prevent(&ctx->bw, 1);

    // 编码第一场
    // I 帧: 第一场=I场, 第二场=P场; P/B 帧: 两场同类型
    int first_pic_type;
    int second_pic_type;
    if (pic_type == AVS_PIC_TYPE_I)
    {
        first_pic_type = AVS_PIC_TYPE_I;
        second_pic_type = AVS_PIC_TYPE_P;  // I 帧第二场按 P 场编码
    }
    else
    {
        first_pic_type = pic_type;   // P 或 B
        second_pic_type = pic_type;  // P 或 B
    }
    setup_field_references(ctx, frame, 0, first_parity, pic_type, mb_height_field);
    // 整场编码为单个 slice (与解码器 decode_slice_I 多行解码一致,
    // 避免 reset_top_mbs_I 在行间清除 top 上下文导致环路滤波 HB1 失效)
    encode_slice_field(ctx, 0, mb_height_field, 0, first_pic_type, first_parity,
                       0, mb_height_field, qp);

    // 环路滤波: 第一场 (mb_array 当前保存第一场数据)
    if (!ctx->param.loop_filter_disable)
        loop_filter_field(ctx, frame, first_parity, mb_height_field, 0);

    // 编码第二场
    setup_field_references(ctx, frame, 1, second_parity, pic_type, mb_height_field);
    encode_slice_field(ctx, 0, mb_height_field, mb_height_field, second_pic_type,
                       second_parity, 1, mb_height_field, qp);

    // 环路滤波: 第二场 (mb_array 当前保存第二场数据)
    if (!ctx->param.loop_filter_disable)
        loop_filter_field(ctx, frame, second_parity, mb_height_field, 0);

    // 输出码流包 (缓冲所有权随 pkt 移交)
    int total_bits = bits_writer_bits(&ctx->bw);
    int total_bytes = (total_bits + 7) / 8;

    pkt->data = bits_writer_take_buffer(&ctx->bw);
    pkt->len = total_bytes;
    pkt->pts = frame->pts;
    pkt->dts = frame->dts;
    pkt->pic_type = pic_type;
    pkt->keyframe = (pic_type == AVS_PIC_TYPE_I) ? 1 : 0;
    *out_bits = total_bits;

    ctx->curr_frame = saved_curr;
}

//======================================================================================================================
// 场编码: 编码一帧 (ST 路径; 内部已确定 pic_type)
//======================================================================================================================
static int encode_one_frame_field(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                                  int frame_complexity, xavsplus_packet* pic_out_list, int* out_count)
{
    // 码率控制选择 QP
    // 2-pass: pass2 使用规划 QP, 其余走 ratecontrol (见 encoder_select_qp)
    int qp = encoder_select_qp(ctx, pic_type, frame_complexity);

    // 编码核心 (与帧级线程 worker 共用同一实现, 保证码流逐比特一致)
    xavsplus_packet* pkt = &pic_out_list[(*out_count)++];
    int total_bits = 0;
    encode_one_frame_field_core(ctx, frame, pic_type, qp, pkt, &total_bits);

    // 更新码率控制
    ratecontrol_update(&ctx->rc, pic_type, total_bits, qp);

    // 2-pass pass1: 记录本帧统计 (其他 pass 为空操作)
    encoder_record_frame_stats(ctx, pic_type, frame_complexity, total_bits, qp);

    // 更新统计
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
    return 0;
}

//======================================================================================================================
// 内部辅助: 确保参考帧的 padded 缓冲与 hpel 平面就绪 (每帧惰性构建)
//   缓冲本体由帧自持有 (enc_frame.pad), 首次被用作参考时构建一次;
//   参考帧此时已完成环路滤波, 像素内容不再变化, 惰性构建与原每帧重填位精确等价
//======================================================================================================================
void frame_ensure_ref_pad(enc_frame* ref, int mb_width, int mb_height)
{
    // 线程安全: 帧级并行下仅由 worker 在本帧编码前 (持 ft->pad_mu) 调用,
    // 同一参考帧的首次构建被 pad_mu 串行化; encode_one_frame_core 内的再次调用
    // 因 pad_ready 已置位而直接返回。
    if (ref->pad_ready)
        return;
    if (frame_alloc_pad(ref, mb_width, mb_height, MC_PAD) != 0)
        return;   // 分配失败: pad 保持 NULL (与原实现一致, 编码期 OOM 无额外处理)
    mc_extend_border(ref, ref->pad, ref->pad_stride);
    // subme=0 时 MV 全为整数像素, 半像素平面是纯浪费 (每参考帧 3 张平面的 5 抽头滤波);
    // 跳过构建 -> hpel_ready=0 -> mc_hpel_get 返回空句柄, 极少数分数 MC (B 直接模式缩放 MV)
    // 走逐块插值回退, 结果位精确等价
    if (g_mc_subme > 0)
        mc_hpel_prepare(ref, ref->pad[0], ref->pad_stride[0]);
    ref->pad_ready = 1;
}

//======================================================================================================================
// 内部辅助: 确保参考帧指定场 (parity) 的 padded 缓冲就绪 (每帧自持有, 首次被用作参考场时构建)
//   线程安全: 帧级并行下由 worker 在本帧编码前 (持 ft->pad_mu) 调用, 首次构建被 pad_mu 串行化;
//   setup_field_references 内的再次调用因 field_pad_ready 已置位而直接返回。
//======================================================================================================================
void frame_ensure_field_pad(encoder_ctx* ctx, enc_frame* ref, int parity)
{
    if (!ref || parity < 0 || parity > 1)
        return;
    if (ref->field_pad_ready[parity])
        return;
    if (frame_alloc_field_pad(ref, ctx->param.width, ctx->coded_height, parity, MC_PAD) != 0)
        return;   // 分配失败: field_pad 保持 NULL (与原实现一致, 编码期 OOM 无额外处理)
    mc_extend_border_field(ref, parity, ref->field_pad[parity], ref->field_pad_stride[parity]);
    ref->field_pad_ready[parity] = 1;
}

// 将 ctx->ref_pad_field[slot] 别名到 (ref, parity) 的场平面 (setup_field_references 用)
static void field_pad_alias(encoder_ctx* ctx, int slot, enc_frame* ref, int parity)
{
    if (!ref)
        return;
    frame_ensure_field_pad(ctx, ref, parity);
    for (int k = 0; k < 3; k++)
    {
        ctx->ref_pad_field[slot][k]        = ref->field_pad[parity][k];
        ctx->ref_pad_field_stride[slot][k] = ref->field_pad_stride[parity][k];
    }
}

//======================================================================================================================
// 内部辅助: 编码一帧 (内部调用, 已确定 pic_type)
//   将编码后的数据追加到 pic_out_list
//   返回: 0=成功, -1=错误
//======================================================================
static int encode_one_frame(encoder_ctx* ctx, enc_frame* frame, int pic_type,
                            int cur_qp, xavsplus_packet* pic_out_list, int* out_count)
{
    (void)cur_qp;   // 预留: 调度器侧 QP 快照, ST 路径内 ratecontrol_select_qp 后冻结

    // Look-ahead 复杂度预分析 (改进1)
    int frame_complexity = lookahead_compute_complexity(ctx, frame, pic_type);

    // 场编码分支: I/P 帧走场编码路径
    //   threads>1 且 WPP 就绪:
    //     - AEC: 多条带(sliced-threads)并行, 每场切若干条带 (encode_one_frame_field_ms)
    //     - VLC: 场内在宏块行间做波前并行 (encode_one_frame_wpp_field)
    if (ctx->param.field_coding)
    {
        if (ctx->param.threads > 1 && ctx->wpp)
        {
            if (ctx->param.aec_enable)
            {
                int mb_hf = ctx->mb_height / 2;
                int sr = ctx->param.slice_rows;
                if (sr < 1)
                {
                    // 自动: 使条带数 ≈ 线程数 (每条带至少 1 行)
                    sr = (mb_hf + ctx->param.threads - 1) / ctx->param.threads;
                    if (sr < 1) sr = 1;
                }
                return encode_one_frame_field_ms(ctx, frame, pic_type, frame_complexity,
                                                 pic_out_list, out_count, sr);
            }
            return encode_one_frame_wpp_field(ctx, frame, pic_type, frame_complexity,
                                              pic_out_list, out_count);
        }
        return encode_one_frame_field(ctx, frame, pic_type, frame_complexity, pic_out_list, out_count);
    }

// 多线程分支: threads > 1 且 WPP 已初始化时走波前并行路径
    // 说明: 单 slice WPP 仅支持 VLC 编码 (位级合并), aec_enable=1 时回退 ST
    // I/P/B 帧均走 WPP 多线程。B 帧 WPP 已修复两类 bug:
    //   1) I_8x8 宏块未拷贝 intra_luma_mode 到 mb (导致帧内预测模式错误)
    //   2) WPP 每行独立 cur_line 缓冲, I_8x8 不设 mvs[0][1] 残留与 ST 双缓冲不一致
    //      (通过模拟 ST 2 行复用的 cur_line 残留修复, 与解码器行为一致)
    // 352x288 IPB 19帧: 17帧解码重建与 ST 逐位一致, 末尾2帧残留小差异 (边界B帧组)。
    // 帧级并行 (bframes>0) 时 ctx->wpp 不参与, 由 process_one_frame 的调度器路径处理。
    // AEC 也走 WPP: wpp_encode_row 内 slice_mode 分支把每行编码成独立条带
    // (独立条带头 + 独立熵上下文, 按字节拼接), 条带间无依赖, 因此不必再回退 ST。
    if (ctx->param.threads > 1 && ctx->wpp)
        return encode_one_frame_wpp(ctx, frame, pic_type, frame_complexity, pic_out_list, out_count);

    // 保存当前帧指针
    enc_frame* saved_curr = ctx->curr_frame;
    ctx->curr_frame = frame;

    // 码率控制选择 QP
    // 2-pass: pass2 使用规划 QP, 其余走 ratecontrol (见 encoder_select_qp)
    int qp = encoder_select_qp(ctx, pic_type, frame_complexity);

    // 编码核心 (与帧级线程 worker 共用同一实现, 保证码流逐比特一致)
    xavsplus_packet* pkt = &pic_out_list[(*out_count)++];
    int total_bits = 0;
    encode_one_frame_core(ctx, frame, pic_type, qp, pkt, &total_bits);

    // 更新码率控制
    ratecontrol_update(&ctx->rc, pic_type, total_bits, qp);

    // 2-pass pass1: 记录本帧统计 (其他 pass 为空操作)
    encoder_record_frame_stats(ctx, pic_type, frame_complexity, total_bits, qp);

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
        // B 帧不递增 frames_since_last_i (keyint 只计 I/P 帧数)
    }

    // 恢复当前帧指针
    ctx->curr_frame = saved_curr;
    return 0;
}

//======================================================================================================================
// 单帧编码核心: 从图像头写到环路滤波+打包 (不含 RC select/update 与统计)
//   ST 路径与帧级线程 worker 共用同一实现, 保证码流逐比特一致
//   ctx : 编码上下文 (ST 传主 ctx; worker 传私有 ctx_view, curr_frame/ref_frames/
//         display_count/frame_count/rc 快照等由调用方就位)
//   pkt : 输出包 (bw 缓冲所有权随 pkt 移交); *out_bits 返回精确 bits
//======================================================================================================================
void encode_one_frame_core(encoder_ctx* ctx, enc_frame* frame, int pic_type, int qp,
                           xavsplus_packet* pkt, int* out_bits)
{
    // MB 级 VBV 帧级初始化 (改进3) — 使用本帧 ctx 的 rc (ST=共享; worker=私有快照)
    ratecontrol_mb_vbv_init(&ctx->rc, qp, ctx->mb_count,
                            (double)ctx->rc.mb_vbv_frame_target);

    // 初始化图像头
    set_init_pic_header(&ctx->pic_hdr, &ctx->seq_hdr, &ctx->param, pic_type, qp);
    ctx->pic_hdr.pic_distance = ctx->display_count & 0xFF;

    // 重置位流写入器
    bits_writer_reset(&ctx->bw, ctx->mb_count * 256 * 8);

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
    // 显式写入 stop bit 防止图像头恰好字节对齐时解码器 bits_reader_exhausted 误判
    bits_writer_write1(&ctx->bw, 1);

    // P/B/I 帧: 前向参考帧 padded 缓冲每帧惰性构建 (首次被用作参考时一次), 并建立非拥有别名
    // 注意: I 帧编码后也会成为后续 B/P 帧的参考帧, 同样在首次被用作参考时构建
    if (ctx->ref_count > 0 && ctx->ref_frames[0])
    {
        frame_ensure_ref_pad(ctx->ref_frames[0], ctx->mb_width, ctx->mb_height);
        for (int i = 0; i < 3; i++)
        {
            ctx->ref_pad[i]        = ctx->ref_frames[0]->pad[i];
            ctx->ref_pad_stride[i] = ctx->ref_frames[0]->pad_stride[i];
        }
    }

    // B 帧: 后向参考帧 (与解码器 ref_pics[1] 一致) 同上建立别名
    // P 帧多参考: ref_idx=1 指向更早参考帧 ref_frames[1], 同样使用 ref_pad_bwd
    // (mc_predict_16x16 帧编码: ref_idx=0 → ref_pad, ref_idx=1 → ref_pad_bwd)
    if ((pic_type == AVS_PIC_TYPE_B || pic_type == AVS_PIC_TYPE_P) &&
        ctx->ref_count > 1 && ctx->ref_frames[1])
    {
        frame_ensure_ref_pad(ctx->ref_frames[1], ctx->mb_width, ctx->mb_height);
        for (int i = 0; i < 3; i++)
        {
            ctx->ref_pad_bwd[i]        = ctx->ref_frames[1]->pad[i];
            ctx->ref_pad_bwd_stride[i] = ctx->ref_frames[1]->pad_stride[i];
        }
    }

    // P 帧: 设置 bd_dist (供后续 B 帧的 B_Direct 时间缩放使用, 与解码器 decode_frame_P 一致)
    // I 帧: col_mvs 全为 -1, B_Direct 不走 scale 路径, bd_dist 不被使用 (保持 0, 与解码器一致)
    if (pic_type == AVS_PIC_TYPE_P && ctx->ref_count > 0 && ctx->ref_frames[0])
    {
        int rd0 = (frame->poc - ctx->ref_frames[0]->poc + 512) & 511;
        if (rd0 == 0) rd0 = 2;
        int rd1 = rd0;   // 单参考时, ref_dist[1] 与 ref_dist[0] 相同
        if (ctx->ref_count > 1 && ctx->ref_frames[1])
        {
            // P 帧的两个参考帧都在时间轴更早方向, 距离均为 (当前帧 - 参考帧) 的正数
            // 与 WPP 路径 (wpp.c) 一致
            rd1 = (frame->poc - ctx->ref_frames[1]->poc + 512) & 511;
            if (rd1 == 0) rd1 = 4;
        }
        frame->bd_dist[0][0] = 16384 / rd0;
        frame->bd_dist[0][1] = 16384 / rd1;
    }

    // P/I 帧: 分配 col_mvs (供后续 B 帧的 B_Direct 使用)
    if (pic_type != AVS_PIC_TYPE_B)
    {
        frame_alloc_col_mvs(frame, ctx->mb_count);
    }

    // 启用伪起始码防止 (GB/T 20090.16 附录A):
    // 解码端 split_and_purify_sc_unit -> remove_faked_start_code 会正确恢复,
    // 对 VLC 和 AEC 均适用, 不会导致算术解码器位流错位.
    bits_writer_set_prevent(&ctx->bw, 1);

    // 编码条带: 整帧单 slice (与 x264 一致)
    // 单 slice 保证 top 上下文跨行传播, 避免行间 reset 导致帧内预测质量下降。
    // WPP 多线程路径 (threads>1 + loop_filter_disable) 使用独立 encode_one_frame_wpp。
    encode_slice(ctx, 0, ctx->mb_height, pic_type, qp);

    // 环路滤波: 整帧 (mb_array 已填充完整)
    if (!ctx->param.loop_filter_disable)
        loop_filter_frame(ctx, frame);

    // 输出编码后的码流
    int total_bits = bits_writer_bits(&ctx->bw);
    int total_bytes = (total_bits + 7) / 8;

    pkt->data = bits_writer_take_buffer(&ctx->bw);
    pkt->len = total_bytes;
    pkt->pts = frame->pts;
    pkt->dts = frame->dts;
    pkt->pic_type = pic_type;
    pkt->keyframe = (pic_type == AVS_PIC_TYPE_I) ? 1 : 0;
    *out_bits = total_bits;

}

//======================================================================================================================
// 内部辅助: 编码一个宏块行 (一个条带)
//======================================================================
static int encode_slice(encoder_ctx* ctx, int mb_y_start, int mb_y_end, int pic_type, int cur_qp)
{
    bits_writer* bw = &ctx->bw;
    aec_encoder* aenc = ctx->param.aec_enable ? &ctx->aenc : NULL;

    // 写入条带头 (整帧一个 slice, start code 低 8 位 = mb_y_start)
    int is_pb = (pic_type != AVS_PIC_TYPE_I);
    int slice_weight_flag = 0;
    int b_fixed_qp = ctx->param.fixed_qp;
    set_write_slice_header(bw, mb_y_start, &ctx->pic_hdr, is_pb,
                           slice_weight_flag, cur_qp, b_fixed_qp, NULL);

    // AEC 初始化 (每个条带都要重置, 与解码器 decode_slice_*_AEC 中的
    // avs_aec_parser_make_byte_aligned + avs_aec_parser_init_state 一致)
    if (aenc)
    {
        bits_writer_make_byte_aligned(bw);
        aenc_reset(aenc);
    }

    // 每个 slice 入口都 reset top + left (与解码器 decode_slice_* 入口的
    // reset_top_mbs_PB + reset_mb_ctx 一致)
    // 按行 slice 模式下, top 上下文不跨行传播 (每个 slice 独立)
    macroblock_reset_context(&ctx->mb_left, ctx->mb_top_line, ctx->mb_width);

    // 准备宏块编码上下文
    mb_encode_ctx mb_ctx;
    memset(&mb_ctx, 0, sizeof(mb_ctx));   // 先清零, 避免未初始化字段 (如 slice_wp_flag) 引入垃圾值
    mb_ctx.dsp = &ctx->dsp;
    mb_ctx.bw = bw;
    mb_ctx.aenc = aenc;
    mb_ctx.aec_enable = ctx->param.aec_enable;
    mb_ctx.curr = ctx->curr_frame;
    mb_ctx.ref[0] = ctx->ref_count > 0 ? ctx->ref_frames[0] : NULL;
    // 帧编码多参考: P 帧 ref_idx=1 指向更早参考帧 (mc_predict 经 ctx->ref[1] 取尺寸)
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
    mb_ctx.frame_coding = 1;   // 帧编码
    // AQ/MB-tree 的 QP 偏移必须相对"帧基准 QP", 不能相对逐 MB 累积的 cur_qp,
    // 否则偏移会被 qp_delta 逐宏块积分 (每个 MB +1 → QP 一路爬到 63)。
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
    // 加权预测参数 (从 encoder_ctx 传入, 与 WPP 路径一致)
    mb_ctx.slice_wp_flag = ctx->slice_wp_flag;
    mb_ctx.mb_wp_flag = ctx->mb_wp_flag;
    memcpy(mb_ctx.wp_luma_scale, ctx->wp_luma_scale, sizeof(mb_ctx.wp_luma_scale));
    memcpy(mb_ctx.wp_luma_delta, ctx->wp_luma_delta, sizeof(mb_ctx.wp_luma_delta));
    memcpy(mb_ctx.wp_chroma_scale, ctx->wp_chroma_scale, sizeof(mb_ctx.wp_chroma_scale));
    memcpy(mb_ctx.wp_chroma_delta, ctx->wp_chroma_delta, sizeof(mb_ctx.wp_chroma_delta));
    mb_ctx.left_mb = &ctx->mb_left;
    // top_line/cur_line 在行循环内设置 (需交换双缓冲)
    mb_ctx.mb_width = ctx->mb_width;
    mb_ctx.skip_cbp_write = 0;   // 默认不跳过 cbp 写入 (仅 B 帧 I_8x8 VLC 路径会置 1)

    // B 帧: 设置运动矢量缩放参数 (与解码器 decode_frame_B 一致)
    if (pic_type == AVS_PIC_TYPE_B && ctx->ref_count > 1)
    {
        enc_frame* b_frame = ctx->curr_frame;
        mb_ctx.back_idx_xor = 1;   // 帧编码
        // ref_dist[0] = 前向距离 (B帧 - 前向参考), ref_dist[1] = 后向距离 (后向参考 - B帧)
        // 与解码器 decoder_core.c 的 P帧B参考路径 (ref_frames[0]->poc - curr) 一致
        int rd0 = (b_frame->poc - ctx->ref_frames[0]->poc + 512) & 511;
        int rd1 = (ctx->ref_frames[1]->poc - b_frame->poc + 512) & 511;
        if (rd0 == 0) rd0 = 2;
        if (rd1 == 0) rd1 = 2;
        mb_ctx.ref_dist[0] = rd0;
        mb_ctx.ref_dist[1] = rd1;
        mb_ctx.den_dist[0] = 512 / rd0;
        mb_ctx.den_dist[1] = 512 / rd1;
        mb_ctx.back_mv_scale[0] = rd1 * (512 / rd0);   // back_mv_scale = ref_dist[1] * den_dist[0]
        mb_ctx.back_mv_scale[1] = mb_ctx.back_mv_scale[2] = mb_ctx.back_mv_scale[3] = 0;
        // col_mvs: 后向参考帧的 col_mvs (用于 B_Direct 时间缩放)
        mb_ctx.col_mvs = ctx->ref_frames[1]->col_mvs;
        mb_ctx.col_mb_width = ctx->mb_width;
    }
    else
    {
        // I/P 帧: 根据POC距离设置 ref_dist/den_dist (与解码器 decode_frame_P 一致)
        // 编码器之前固定 ref_dist=1, den_dist=512, 当 POC 距离不是 512 的因数时
        // (如 B=2 时 POC 差=6), scale=den*ref 与解码器不一致, 导致 MV 预测偏差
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
            // I 帧 (无参考帧, ref_dist/den_dist 不被使用)
            mb_ctx.ref_dist[0] = mb_ctx.ref_dist[1] = 1;
            mb_ctx.den_dist[0] = mb_ctx.den_dist[1] = 512;
        }
        mb_ctx.col_mvs = NULL;
        mb_ctx.col_mb_width = ctx->mb_width;
    }

    // 行间双缓冲指针 (与解码器 topLine/curLine 交换一致)
    mb_context* top_line_ptr = ctx->mb_top_line;
    mb_context* cur_line_ptr = ctx->mb_cur_line;

    // 逐行编码 (整帧一个 slice, 行间通过交换 top/cur 传播上下文)
    for (int mb_y = mb_y_start; mb_y < mb_y_end; mb_y++)
    {
        // 非首行: 交换 top/cur 指针, 仅重置左边界
        // (与解码器 ctx->topLine = ctx->curLine; left_mb reset 一致)
        if (mb_y > mb_y_start)
        {
            mb_context* tmp = top_line_ptr;
            top_line_ptr = cur_line_ptr;
            cur_line_ptr = tmp;
            macroblock_reset_left_context(&ctx->mb_left);
            // 与解码器 decode_slice_P_AEC 一致: 行间重置 mvd_a (8字节, 同时清零 [0] 和 [1])
            memset(mb_ctx.mvd_abs, 0, sizeof(mb_ctx.mvd_abs));
        }
        mb_ctx.top_line = top_line_ptr;
        mb_ctx.cur_line = cur_line_ptr;

    // 逐宏块编码
    for (int mb_x = 0; mb_x < ctx->mb_width; mb_x++)
    {
        mb_info* mb = &ctx->mb_array[mb_y * ctx->mb_width + mb_x];
        mb_ctx.mb_x = mb_x;
        mb_ctx.mb_y = mb_y;

        // 清空宏块信息
        memset(mb, 0, sizeof(mb_info));
        mb->mb_x = mb_x;
        mb->mb_y = mb_y;
        mb->mb_index = mb_y * ctx->mb_width + mb_x;
        mb->pic_type = pic_type;

        // MB 级 VBV: 记录编码前 bits, 调整 QP (改进3)
        int bits_before = bits_writer_bits(bw);
        int adjusted_qp = ratecontrol_mb_vbv_adjust(&ctx->rc, mb_x, mb_y,
                                                    ctx->mb_width, ctx->mb_height, cur_qp);
        // AQ 自适应量化: 基于宏块方差调整 QP (与 WPP 路径 wpp.c 一致)
        if (ctx->param.aq_mode == 1 && ctx->param.aq_strength > 0.0)
        {
            const uint8_t* mb_src = ctx->curr_frame->planes[0] +
                                    mb_y * 16 * ctx->curr_frame->strides[0] + mb_x * 16;
            int aq_offset = aq_compute_qp_offset(mb_src, ctx->curr_frame->strides[0],
                                                  ctx->param.aq_strength, frame_base_qp);
            adjusted_qp = frame_base_qp + aq_offset;
            if (adjusted_qp < ctx->param.qp_min) adjusted_qp = ctx->param.qp_min;
            if (adjusted_qp > ctx->param.qp_max) adjusted_qp = ctx->param.qp_max;
        }
        mb->qp = adjusted_qp;

        if (pic_type == AVS_PIC_TYPE_I)
        {
            // 帧内模式决策
            const uint8_t* src = ctx->curr_frame->planes[0];
            int src_stride = ctx->curr_frame->strides[0];
            const uint8_t* recon = ctx->curr_frame->planes[0];
            int recon_stride = ctx->curr_frame->strides[0];
            const uint8_t* src_cb = ctx->curr_frame->planes[1];
            const uint8_t* src_cr = ctx->curr_frame->planes[2];
            const uint8_t* recon_cb = ctx->curr_frame->planes[1];
            const uint8_t* recon_cr = ctx->curr_frame->planes[2];
            int c_stride = ctx->curr_frame->strides[1];

            analyse_result_t result;
            analyse_intra_mb(&ctx->dsp, mb_x, mb_y, src, src_stride,
                             recon, recon_stride,
                             src_cb, src_cr, recon_cb, recon_cr, c_stride,
                             &result, cur_qp, ctx->mb_width, mb_y > 0);

            mb->mb_type = 0;   // I_8x8
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            macroblock_encode_i(&mb_ctx, mb);

            // I 帧: col_mvs 全为 -1 (无运动信息), frame_alloc_col_mvs 已初始化
        }
        else if (pic_type == AVS_PIC_TYPE_P)
        {
            // P 帧帧间模式决策 (多参考: ref0=最近参考, ref1=更早参考)
            const uint8_t* src = ctx->curr_frame->planes[0];
            int src_stride = ctx->curr_frame->strides[0];
            const uint8_t* ref = ctx->ref_frames[0]->planes[0];
            int ref_stride = ctx->ref_frames[0]->strides[0];
            const uint8_t* ref1 = (ctx->ref_count > 1 && ctx->ref_frames[1])
                                  ? ctx->ref_frames[1]->planes[0] : NULL;
            int ref1_stride = (ctx->ref_count > 1 && ctx->ref_frames[1])
                              ? ctx->ref_frames[1]->strides[0] : 0;

            //==================================================================
            // CBR 紧急 L2: 整帧 P_Skip 化 (码率硬约束的最后手段)
            // 跳过 ME/模式决策, 全部宏块走 P_Skip 语法 (每 MB ~1-2 bit),
            // 等效降帧率; 重建 = 参考帧预测 (滚动纹理内容表现为画面凝固)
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
            // MVP 感知 ME: 各参考的 MVP 作为搜索中心与 MVD 代价基准
            // (与 macroblock_encode_p 编码时使用的 MVP 计算完全一致)
            mv_t mvp0 = macroblock_mvp_p16x16(&mb_ctx, 0);
            mv_t mvp1 = ref1 ? macroblock_mvp_p16x16(&mb_ctx, 1) : mvp0;
            // P_Skip 的实际 MV (无残差, 重建完全由它决定)
            mv_t skip_mv = compute_skip_mv_p16x16(&mb_ctx);
            // 整帧 hpel 平面 (未就绪为空句柄, 分数搜索回退逐块插值)
            analyse_inter_mb(&ctx->dsp, mb_x, mb_y, src, src_stride,
                             ref, ref_stride, ref1, ref1_stride,
                             ctx->param.width, ctx->param.height,
                             &result, cur_qp, search_range,
                             mvp0.x, mvp0.y, mvp1.x, mvp1.y,
                             mc_hpel_get(ctx->ref_frames[0]),
                             (ctx->ref_count > 1 && ctx->ref_frames[1])
                                 ? mc_hpel_get(ctx->ref_frames[1]) : mc_hpel_get(NULL),
                             ctx->param.fast_skip, skip_mv.x, skip_mv.y);

            // P_Skip 色度检查: analyse_inter_mb 仅基于亮度 SAD 决策 skip,
            // 当亮度相同但色度不同时 (如 checkerboard 与 circle 模式亮度重合),
            // 需改为 P_16x16 以编码色度残差, 否则色度重建错误
            if (result.is_skip)
            {
                int cs_src = ctx->curr_frame->strides[1];
                int cs_ref = ctx->ref_frames[0]->strides[1];
                const uint8_t* src_cu = ctx->curr_frame->planes[1] + (mb_y * 8) * cs_src + (mb_x * 8);
                const uint8_t* ref_cu = ctx->ref_frames[0]->planes[1] + (mb_y * 8) * cs_ref + (mb_x * 8);
                const uint8_t* src_cv = ctx->curr_frame->planes[2] + (mb_y * 8) * cs_src + (mb_x * 8);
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
                    result.mb_type = 1;  // P_16x16, MV=(0,0)
                }
            }

            // 注: 曾实验 L1 时将 MVD 大的宏块转 P_Skip (语法省), 实测 PSNR 崩 13dB:
            // 滚动纹理的 MV 是纹理运动的真实匹配 (ME 的 SAD 低), MVD 语法是纹理
            // 运动的信息量本身; 转 Skip 后 MVP 预测与真实纹理错位, 污染参考帧

            mb->mb_type = result.mb_type;
            mb->pic_type = pic_type;
            memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 4);
            memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 4);
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;

            int is_skip = result.is_skip;
            macroblock_encode_p(&mb_ctx, mb, is_skip);
            }   // CBR 紧急 L2 else 分支结束

            // P 帧: 填充 col_mvs (4 个 8x8 块, 支持子分区)
            // 供后续 B 帧的 B_Direct 时间缩放使用
            if (ctx->curr_frame->col_mvs)
            {
                enc_col_mvs* col = &ctx->curr_frame->col_mvs[mb_y * ctx->mb_width + mb_x];
                int8_t col_ref = (mb->mb_type >= 5) ? -1 : 0;
                // 根据分区类型映射 4 个 8x8 块的 MV
                int mb_type = mb->mb_type;
                mv_t col_mvs[4];
                if (col_ref < 0)  // I_8x8: MV 无效, 显式清零
                {
                    for (int j = 0; j < 4; j++) { col_mvs[j].x = 0; col_mvs[j].y = 0; }
                }
                else if (mb_type == 4)  // P_8x8: 每个 8x8 块独立 MV
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][2];
                    col_mvs[3] = mb->mvs[0][3];
                }
                else if (mb_type == 2)  // P_16x8: 上/下分区
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][1];
                    col_mvs[3] = mb->mvs[0][1];
                }
                else if (mb_type == 3)  // P_8x16: 左/右分区
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][1];
                    col_mvs[2] = mb->mvs[0][0];
                    col_mvs[3] = mb->mvs[0][1];
                }
                else  // P_16x16: 所有块共享
                {
                    col_mvs[0] = mb->mvs[0][0];
                    col_mvs[1] = mb->mvs[0][0];
                    col_mvs[2] = mb->mvs[0][0];
                    col_mvs[3] = mb->mvs[0][0];
                }
                // 多参考: 每个分区的 ref_idx 按分区到 8x8 块的映射传播
                // (B_Direct 时间缩放按 col ref_idx 取 bd_dist, 必须与实际参考一致)
                int8_t col_refs[4];
                if (col_ref < 0)
                {
                    for (int j = 0; j < 4; j++) col_refs[j] = -1;
                }
                else if (mb_type == 4)          // P_8x8: 块 1:1
                {
                    col_refs[0] = (int8_t)mb->ref_idx[0][0];
                    col_refs[1] = (int8_t)mb->ref_idx[0][1];
                    col_refs[2] = (int8_t)mb->ref_idx[0][2];
                    col_refs[3] = (int8_t)mb->ref_idx[0][3];
                }
                else if (mb_type == 2)          // P_16x8: 上分区→块0,1 下分区→块2,3
                {
                    col_refs[0] = col_refs[1] = (int8_t)mb->ref_idx[0][0];
                    col_refs[2] = col_refs[3] = (int8_t)mb->ref_idx[0][1];
                }
                else if (mb_type == 3)          // P_8x16: 左分区→块0,2 右分区→块1,3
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
            // CBR 紧急 L2: B 帧整帧 B_Skip 化 (与 P 帧 L2 同理)
            // B_Skip = B_Direct 语义 (双向 Direct MV, 无残差, ~1-2 bit/MB)
            // B_Skip 分支自含全部语法/重建/上下文处理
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
            // B 帧模式决策 (前向/后向/对称/双向)
            const uint8_t* src = ctx->curr_frame->planes[0];
            int src_stride = ctx->curr_frame->strides[0];
            const uint8_t* ref_fwd = ctx->ref_frames[0]->planes[0];
            int ref_fwd_stride = ctx->ref_frames[0]->strides[0];
            const uint8_t* ref_bwd = ctx->ref_frames[1]->planes[0];
            int ref_bwd_stride = ctx->ref_frames[1]->strides[0];

            analyse_result_t result;
            int search_range = ctx->param.me_range;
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
            // B 帧: 显式设置 mvs/ref_idx (避免 2x2 -> 2x4 数组布局不匹配)
            mb->mvs[0][0] = result.mvs[0][0];
            mb->mvs[1][0] = result.mvs[1][0];
            mb->ref_idx[0][0] = result.ref_idx[0][0];
            mb->ref_idx[1][0] = result.ref_idx[1][0];
            // B_8x8: 拷贝 4 个子块的预测方向和分区 MV。
            // 缺失此拷贝时 mb->b_pred_flags 保持 memset 的 0, 全部子块被当作
            // SB_Direct 编码 (MV=(0,0)), 与解码器 colocated 缩放推导的 Direct MV 不一致
            memcpy(mb->b_pred_flags, result.b_pred_flags, sizeof(int) * 4);
            if (result.b_mb_type == B_MB_8x8)
            {
                memcpy(mb->mvs, result.mvs, sizeof(mv_t) * 8);
                memcpy(mb->ref_idx, result.ref_idx, sizeof(int) * 8);
            }
            mb->cbp = result.cbp;
            mb->qp = adjusted_qp;
            // I_8x8 宏块: 拷贝帧内预测模式 (与场编码路径 line 1578 一致)
            memcpy(mb->intra_luma_mode, result.intra_luma_mode, sizeof(int) * 4);
            mb->intra_chroma_mode = result.intra_chroma_mode;

            // 与解码器 mc_macroblock_b16x16 一致: 未使用方向的 MV/ref_idx 必须清零
            // 否则后续宏块的 MVP 计算会使用陈旧的邻居 MV, 导致编解码不一致
            if (!result.is_skip && result.b_mb_type >= B_MB_16x16_L0 && result.b_mb_type <= B_MB_16x16_SYM)
            {
                if (result.b_pred_flag == B_PRED_FWD)
                {
                    // 仅前向: 后向 MV/ref_idx 清零 (与解码器 ref_idxs[dir^1]=-1, cur_mvs[dir^1]=0 一致)
                    mb->mvs[1][0].x = 0; mb->mvs[1][0].y = 0;
                    mb->ref_idx[1][0] = -1;
                }
                else if (result.b_pred_flag == B_PRED_BCK)
                {
                    // 仅后向: 前向 MV/ref_idx 清零
                    mb->mvs[0][0].x = 0; mb->mvs[0][0].y = 0;
                    mb->ref_idx[0][0] = -1;
                }
                // B_PRED_SYM: 前后向 MV 都有效, 不需要清零
            }

            int is_skip = result.is_skip;
            macroblock_encode_b(&mb_ctx, mb, is_skip);
            }   // CBR 紧急 L2 else 分支结束
        }

        // 更新 QP (宏块编码后可能因 qp_delta 变化)
        cur_qp = mb_ctx.cur_qp;

        // MB 级 VBV: 更新已用 bits (改进3)
        int mb_bits = bits_writer_bits(bw) - bits_before;
        ratecontrol_mb_vbv_update(&ctx->rc, mb_bits, mb->cbp);

        // AEC: 非整帧最后一个宏块写入 stuffing bit = 0
        // 整帧最后一个宏块的 stuffing bit = 1 由 aenc_flush 写入
        // 对应解码器: dec_macroblock 后调用 dec_stuffing_bit, 返回 1 则结束条带
        if (aenc && !(mb_y == mb_y_end - 1 && mb_x == ctx->mb_width - 1))
        {
            aenc_stuffing_bit(aenc, 0);
        }
}   // end mb_x loop
    }   // end mb_y loop

    // 写回交换后的双缓冲指针
    ctx->mb_top_line = top_line_ptr;
    ctx->mb_cur_line = cur_line_ptr;

    // AEC 刷新 (若使用 AEC)
    if (ctx->param.aec_enable && aenc)
    {
        aenc_flush(aenc);
    }

    // 字节对齐
    bits_writer_make_byte_aligned(bw);

    return 0;
}

//======================================================================================================================
// 帧级并行: 收集 + 记录回调 (collect_hook, 调度器自排水与本函数共用)
//   按序收集一帧: 统计 → 延迟参考释放 → B 帧销毁 → 包入 pending 队列
//   返回 1=收集了一帧, 0=无完成帧 (非阻塞) 或 pending 满
//======================================================================
static int ft_collect_record(encoder_ctx* ctx, int blocking)
{
    frame_thread_state* ft = ctx->ft;
    if (!ft)
        return 0;
    if (ctx->pending_count >= PENDING_PKTS_MAX)
        return 0;   // 队列满 (仅在调用方不排空的病态用法下可达)

    xavsplus_packet pkt;
    enc_frame* frame = NULL;
    int bits = 0;
    if (!frame_thread_collect(ft, &pkt, &frame, &bits, blocking))
        return 0;

    // 统计 (与 ST encode_one_frame 尾部一致)
    ctx->frame_count++;
    ctx->total_bits += bits;
    if (pkt.pic_type == AVS_PIC_TYPE_I)
    {
        ctx->i_frame_count++;
        ctx->frames_since_last_i = 0;
    }
    else if (pkt.pic_type == AVS_PIC_TYPE_P)
    {
        ctx->p_frame_count++;
        ctx->frames_since_last_i++;
    }
    else
    {
        ctx->b_frame_count++;
    }

    // 延迟参考释放: 收集序推进后, 引用已移出参考集帧的任务必然完成
    while (ft->rel_count > 0 && ft->rel_seq[0] < ft->next_seq)
    {
        frame_release(ft->rel_frames[0]);
        ft->rel_count--;
        memmove(&ft->rel_frames[0], &ft->rel_frames[1],
                sizeof(enc_frame*) * (size_t)ft->rel_count);
        memmove(&ft->rel_seq[0], &ft->rel_seq[1],
                sizeof(int) * (size_t)ft->rel_count);
    }

    // B 帧不作参考, 收集后即可销毁
    if (pkt.pic_type == AVS_PIC_TYPE_B)
        frame_destroy(frame);

    // 包入 pending 队列 (压缩已弹出前缀)
    if (ctx->pending_count >= PENDING_PKTS_MAX)
    {
        free(pkt.data);
        return 1;
    }
    if (ctx->pending_idx > 0)
    {
        memmove(&ctx->pending_pkts[0], &ctx->pending_pkts[ctx->pending_idx],
                sizeof(xavsplus_packet) * (size_t)(ctx->pending_count - ctx->pending_idx));
        ctx->pending_count -= ctx->pending_idx;
        ctx->pending_idx = 0;
    }
    ctx->pending_pkts[ctx->pending_count++] = pkt;
    return 1;
}

//======================================================================================================================
// 帧级并行: 尽量收集已完成帧 (非阻塞); min_one=1 时至少阻塞收集一帧 (如有在途)
//======================================================================
static void ft_pump(encoder_ctx* ctx, int min_one)
{
    while (ft_collect_record(ctx, 0))
    {
    }
    if (min_one && ctx->pending_count == 0 && ctx->ft &&
        ctx->ft->next_seq < ctx->ft->dispatched)
    {
        ft_collect_record(ctx, 1);
    }
}

//======================================================================================================================
// 帧级并行: 参考帧轮转 (延迟释放版) — P/I 编码分派后调用
//   与 ST 语义一致: ref[1] ← ref[0], ref[0] ← 新 P; 被移出的旧 ref[1] 由仍引用它的
//   已分发帧使用, 登记为延迟释放 (收集序 ≥ 该帧 seq 后释放)
//======================================================================
static void ft_rotate_refs(encoder_ctx* ctx, enc_frame* new_ref, int new_ref_seq)
{
    frame_thread_state* ft = ctx->ft;
    if (ctx->ref_count >= 2 && ctx->ref_frames[1] && ctx->ref_frames[1] != ctx->ref_frames[0])
    {
        if (ft->rel_count < FT_REL_MAX)
        {
            ft->rel_frames[ft->rel_count] = ctx->ref_frames[1];
            ft->rel_seq[ft->rel_count] = new_ref_seq;
            ft->rel_count++;
        }
        else
        {
            frame_release(ctx->ref_frames[1]);   // 队列满 (不可达), 退化为立即释放
        }
    }
    if (ctx->ref_count >= 1)
        ctx->ref_frames[1] = ctx->ref_frames[0];
    // 所有权转移 (与 ST 一致): 输入帧的唯一引用计数随其进入参考集, 无需 retain
    ctx->ref_frames[0] = new_ref;
    if (ctx->ref_count < 2)
        ctx->ref_count++;
}

//======================================================================================================================
// process_one_frame: 处理一帧 (支持 B 帧重排)
//======================================================================
static int process_one_frame(encoder_ctx* ctx, enc_frame* input_frame,
                             xavsplus_packet* pic_out)
{
    int pic_type = input_frame->pic_type;

    if (pic_type == AVS_PIC_TYPE_B)
    {
        //==================================================================
        // B 帧: 缓冲起来, 等下一个 P/I 帧到达时再编码
        //==================================================================
        // 缓冲溢出 (open 时已把 bframes 钳制到 XAVS_MAX_BFRAMES, 正常不可达;
        // 仅当调用方在编码中途修改 param 时才会命中): 明确报错而不是静默丢帧
        if (ctx->b_frame_count_in >= XAVS_MAX_BFRAMES)
        {
            fprintf(stderr, "[xavsplus] B 帧缓冲溢出 (bframes=%d > %d), 拒绝该帧\n",
                    ctx->param.bframes, XAVS_MAX_BFRAMES);
            frame_destroy(input_frame);
            return -1;
        }
        ctx->b_frame_buf[ctx->b_frame_count_in++] = input_frame;
        ctx->b_frame_total++;

        // 帧级并行: 非阻塞推进收集, 限制在途内存
        if (ctx->ft)
            ft_pump(ctx, 0);

        // B 帧不立即输出, 返回空包
        if (pic_out)
        {
            pic_out->data = NULL;
            pic_out->len = 0;
            pic_out->pic_type = AVS_PIC_TYPE_B;
        }
        return 1;
    }

    //==================================================================
    // P 或 I 帧到达: 先编码 P/I, 再编码缓冲的 B 帧
    //==================================================================
    int nb = ctx->b_frame_count_in;   // 保存 B 帧数量 (用于后续重排)
    int out_count = 0;

    //------------------------------------------------------------------
    // 改进1: 若有 look-ahead 队列, 规划 QP 轨迹
    //------------------------------------------------------------------
    if (ctx->la_count > 0)
    {
        int la_types[LOOKAHEAD_MAX_SIZE + 1];
        int la_cplx[LOOKAHEAD_MAX_SIZE + 1];
        int la_n = 0;

        // 当前帧
        la_types[la_n] = pic_type;
        la_cplx[la_n] = lookahead_compute_complexity(ctx, input_frame, pic_type);
        la_n++;

        // look-ahead 队列中的未来帧 (近似复杂度, 用 P 帧类型)
        for (int i = 0; i < ctx->la_count && la_n < LOOKAHEAD_MAX_SIZE; i++)
        {
            la_types[la_n] = AVS_PIC_TYPE_P;  // 近似
            la_cplx[la_n] = lookahead_compute_complexity(ctx, ctx->la_frames[i],
                                                          AVS_PIC_TYPE_P);
            la_n++;
        }

        // 帧级并行: 保证 plan_qp_trajectory 消费前序帧 update 后的 rc 状态 —
        // 前序帧 (seq < 本帧 seq) 全部完成 rc update 后才规划, 与 ST 的
        // plan→select→update 串行顺序逐比特一致。
        // CQP 模式下 select QP 仅依赖 base_qp/帧型, plan 输出未被消费,
        // 无需等待 update — 调度器可连续分派, worker 全并行编码。
        if (ctx->ft && ctx->rc.rc_method != 2)
            frame_thread_wait_update_done(ctx->ft, ctx->ft->dispatched - 1);
        if (ctx->ft)
            xavsplus_mutex_lock(&ctx->ft->rc_mu);
        ratecontrol_plan_qp_trajectory(&ctx->rc, la_types, la_cplx, la_n);
        if (ctx->ft)
            xavsplus_mutex_unlock(&ctx->ft->rc_mu);
    }

    // 场景检测: 更新复杂度 (在 encode_one_frame 之前计算, 供下一帧的 determine_pic_type 使用)
    int cplx = lookahead_compute_complexity(ctx, input_frame, pic_type);
    ctx->last_frame_complexity = ctx->curr_frame_complexity;
    ctx->curr_frame_complexity = cplx;

    //==================================================================
    // 帧级并行分支: 分派 P/I + B 组到线程池, 按编码序收集
    //==================================================================
    if (ctx->ft)
    {
        frame_thread_state* ft = ctx->ft;

        //--------------------------------------------------------------
        // 分派 P/I 帧 (参考集 = 当前 ref 状态, 与 ST encode 时一致)
        // 复杂度传 0: 由 worker 在依赖完成后计算 (前向参考已有重建),
        // 与 ST encode_one_frame 内同时序, 保证位精确
        //--------------------------------------------------------------
        int seq_p = ft->dispatched;
        frame_thread_dispatch(ft, ctx, input_frame, pic_type, 0,
                              ctx->ref_frames[0],
                              (ctx->ref_count > 1) ? ctx->ref_frames[1] : NULL,
                              ctx->ref_count,
                              (int)input_frame->pts, seq_p);

        //--------------------------------------------------------------
        // 参考轮转 (延迟释放版): ref[1] ← ref[0], ref[0] ← 新 P/I
        //--------------------------------------------------------------
        ft_rotate_refs(ctx, input_frame, seq_p);
        ctx->curr_frame = NULL;

        //--------------------------------------------------------------
        // 分派 B 组: fwd = ref[1] (之前的 I/P), bwd = ref[0] (刚分派的 P)
        // 复杂度不在此计算: 后向参考 (刚分派的 P) 尚未编码, 无重建像素;
        // 改由 worker 在依赖等待完成后计算 (与 ST 同时序, 保证位精确)
        //--------------------------------------------------------------
        for (int i = 0; i < nb; i++)
        {
            enc_frame* b_frame = ctx->b_frame_buf[i];
            enc_frame* fwd = (ctx->ref_count > 1) ? ctx->ref_frames[1] : NULL;
            enc_frame* bwd = (ctx->ref_count > 0) ? ctx->ref_frames[0] : NULL;

            int seq_b = ft->dispatched;
            frame_thread_dispatch(ft, ctx, b_frame, AVS_PIC_TYPE_B, 0,
                                  fwd, bwd,
                                  (fwd && bwd) ? 2 : (fwd ? 1 : 0),
                                  (int)b_frame->pts, seq_b);
            ctx->b_frame_buf[i] = NULL;
        }
        ctx->b_frame_count_in = 0;

        //--------------------------------------------------------------
        // 收集: 至少按序收集一帧 (阻塞), 并尽量排空已完成帧
        //--------------------------------------------------------------
        ft_pump(ctx, 1);

        //--------------------------------------------------------------
        // 从 pending 队列弹出一个包返回 (不足则返回空包, 与摊销语义一致)
        //--------------------------------------------------------------
        if (pic_out && ctx->pending_idx < ctx->pending_count)
            *pic_out = ctx->pending_pkts[ctx->pending_idx++];
        if (ctx->pending_idx >= ctx->pending_count)
        {
            ctx->pending_count = 0;
            ctx->pending_idx = 0;
        }
        return 1;
    }

    //------------------------------------------------------------------
    // 步骤 2: 先编码 P/I 帧 (产生重建帧, 作为 B 帧的后向参考)
    //------------------------------------------------------------------
    ctx->display_count = (int)input_frame->pts;
    encode_one_frame(ctx, input_frame, pic_type, ctx->param.qp,
                   ctx->pending_pkts, &out_count);

    // 此时 input_frame 已编码完成 (含重建像素)
    // 将其加入参考帧列表: ref_frames[0] = 当前 P/I (后向参考)
    //                     ref_frames[1] = 之前的 I/P (前向参考)
    if (pic_type != AVS_PIC_TYPE_B)
    {
        // 释放旧的后向参考帧 (可能是 retained 帧, 用 frame_release)
        if (ctx->ref_count >= 2 && ctx->ref_frames[1] && ctx->ref_frames[1] != ctx->ref_frames[0])
            frame_release(ctx->ref_frames[1]);
        if (ctx->ref_count >= 1)
        {
            ctx->ref_frames[1] = ctx->ref_frames[0];
        }
        ctx->ref_frames[0] = input_frame;
        ctx->curr_frame = NULL;
        if (ctx->ref_count < 2)
            ctx->ref_count++;
    }

    //------------------------------------------------------------------
    // 步骤 3: 编码缓冲中的 B 帧 (使用重建的 P 帧作为后向参考)
    // 编码后按显示顺序输出重建帧: 先 B 帧, 再 P/I 帧
    //------------------------------------------------------------------
    for (int i = 0; i < nb; i++)
    {
        enc_frame* b_frame = ctx->b_frame_buf[i];

        // B 帧: ref[0]=前向(之前的I/P), ref[1]=后向(当前重建的P)
        // 当前 ref_frames[0]=P, ref_frames[1]=前一个I/P, 需要交换
        enc_frame* saved_ref0 = ctx->ref_frames[0];
        enc_frame* saved_ref1 = ctx->ref_frames[1];
        ctx->ref_frames[0] = saved_ref1;   // 前向 = 之前的 I/P
        ctx->ref_frames[1] = saved_ref0;   // 后向 = 当前重建的 P

        ctx->display_count = (int)b_frame->pts;
        encode_one_frame(ctx, b_frame, AVS_PIC_TYPE_B, ctx->param.qp + 2,
                       ctx->pending_pkts, &out_count);

        // 恢复参考帧 (B 帧不更新参考帧列表)
        ctx->ref_frames[0] = saved_ref0;
        ctx->ref_frames[1] = saved_ref1;


        // B 帧编码后释放 (B 帧不作为参考帧)
        frame_destroy(b_frame);
        ctx->b_frame_buf[i] = NULL;
    }

    ctx->b_frame_count_in = 0;


    //------------------------------------------------------------------
    // 步骤 4: 设置待输出队列并返回第一个包
    //------------------------------------------------------------------
    ctx->pending_count = out_count;
    ctx->pending_idx = 0;

    if (pic_out && out_count > 0)
    {
        *pic_out = ctx->pending_pkts[ctx->pending_idx++];
    }
    if (ctx->pending_idx >= ctx->pending_count)
    {
        ctx->pending_count = 0;
        ctx->pending_idx = 0;
    }

    return 1;
}

//======================================================================================================================
// xavsplus_encoder_encode: 编码一帧 (支持 B 帧重排 + look-ahead 缓冲)
//
// 编码顺序: I P B B P B B P ...
// 显示顺序: I B B P B B P ...
//
// 实现原理 (与 x264 一致):
//   1. B 帧到达时缓冲 (不编码)
//   2. P/I 帧到达时:
//      a. 先编码 P/I 帧 (产生重建帧作为后向参考)
//      b. 再编码缓冲中的 B 帧 (使用重建的 P 帧作为后向参考)
//      c. 重排输出包为显示顺序: [B, B, ..., P]
//
// 改进1: la_size > 0 时启用 look-ahead 缓冲层, 帧入队后延迟编码
//======================================================================
int xavsplus_encoder_encode(void* encoder, xavsplus_picture* pic_in, xavsplus_packet* pic_out)
{
    encoder_ctx* ctx = (encoder_ctx*)encoder;
    if (!ctx)
        return -1;

    // 如果有待输出的包, 先返回队列中的下一个
    if (ctx->pending_idx < ctx->pending_count)
    {
        if (pic_out)
            *pic_out = ctx->pending_pkts[ctx->pending_idx++];
        if (ctx->pending_idx >= ctx->pending_count)
        {
            ctx->pending_count = 0;
            ctx->pending_idx = 0;
        }
        return 1;
    }

    // 没有待输出队列且没有输入帧: 帧级并行时先排空在途帧, 再决定返回
    if (!pic_in)
    {
        if (ctx->ft)
            ft_pump(ctx, 1);   // 阻塞收集一帧 (如有在途)
        if (ctx->pending_idx < ctx->pending_count)
        {
            if (pic_out)
                *pic_out = ctx->pending_pkts[ctx->pending_idx++];
            if (ctx->pending_idx >= ctx->pending_count)
            {
                ctx->pending_count = 0;
                ctx->pending_idx = 0;
            }
            return 1;
        }
        return 0;
    }

    //==================================================================
    // 步骤 1: 创建当前帧并复制输入图像
    //   场编码: 使用 coded_height (对齐到32) 分配帧, 复制后 padding 多余行
    //==================================================================
    enc_frame* input_frame = frame_create(ctx->param.width, ctx->coded_height, ctx->param.chroma_format);
    if (!input_frame)
        return -1;

    // 临时设置 frame->height 为原始高度, 确保 frame_copy_from_picture
    // 只从输入图像复制原始高度行 (避免读取超出输入缓冲区)
    int saved_h  = input_frame->height;
    int saved_ch = input_frame->chroma_height;
    input_frame->height = ctx->param.height;
    input_frame->chroma_height = (ctx->param.height + 1) / 2;
    frame_copy_from_picture(input_frame, pic_in);
    input_frame->height = saved_h;
    input_frame->chroma_height = saved_ch;

    // 场编码: padding 对齐行 (复制最后一行到 padding 区域)
    if (ctx->coded_height > ctx->param.height)
    {
        int orig_h = ctx->param.height;
        int coded_h = ctx->coded_height;
        int stride_y = input_frame->strides[0];
        int stride_c = input_frame->strides[1];
        uint8_t* last_row_y = input_frame->planes[0] + (orig_h - 1) * stride_y;
        for (int y = orig_h; y < coded_h; y++)
            memcpy(input_frame->planes[0] + y * stride_y, last_row_y, stride_y);

        int orig_ch = (orig_h + 1) / 2;
        int coded_ch = (coded_h + 1) / 2;
        uint8_t* last_row_cb = input_frame->planes[1] + (orig_ch - 1) * stride_c;
        uint8_t* last_row_cr = input_frame->planes[2] + (orig_ch - 1) * stride_c;
        for (int y = orig_ch; y < coded_ch; y++)
        {
            memcpy(input_frame->planes[1] + y * stride_c, last_row_cb, stride_c);
            memcpy(input_frame->planes[2] + y * stride_c, last_row_cr, stride_c);
        }
    }
    input_frame->pts = pic_in->pts;
    input_frame->dts = pic_in->dts;
    // POC = pic_distance * 2 (与解码器 avsplus.c:10085 curr_frame->poc = pic_distance * 2 一致)
    // 场编码 ref_dist 使用 +511/+512/+513 偏移表示半帧距离, POC 必须以场为单位
    input_frame->poc = (int)pic_in->pts * 2;

    //==================================================================
    // 改进1: Look-ahead 缓冲层
    //==================================================================
    if (ctx->la_size > 0)
    {
        // 入队
        ctx->la_frames[ctx->la_count++] = input_frame;

        // 队列未满: 缓冲等待
        if (ctx->la_count < ctx->la_size)
        {
            // 帧级并行: 非阻塞推进收集, 限制在途内存
            if (ctx->ft)
                ft_pump(ctx, 0);
            if (pic_out)
            {
                pic_out->data = NULL;
                pic_out->len = 0;
            }
            return 1;
        }

        // 队列已满: 释放最旧帧
        enc_frame* process_frame = ctx->la_frames[0];
        for (int i = 1; i < ctx->la_count; i++)
            ctx->la_frames[i - 1] = ctx->la_frames[i];
        ctx->la_count--;

        // 此时确定 pic_type
        process_frame->pic_type = pic_in->pic_type >= 0
            ? pic_in->pic_type
            : determine_pic_type(ctx);

        return process_one_frame(ctx, process_frame, pic_out);
    }

    //==================================================================
    // 无 look-ahead: 原有逻辑
    //==================================================================
    input_frame->pic_type = pic_in->pic_type >= 0 ? pic_in->pic_type : determine_pic_type(ctx);

    return process_one_frame(ctx, input_frame, pic_out);
}

//======================================================================================================================
// xavsplus_encoder_delayed_frames: 获取延迟帧数
//======================================================================
int xavsplus_encoder_delayed_frames(void* encoder)
{
    encoder_ctx* ctx = (encoder_ctx*)encoder;
    if (!ctx)
        return 0;
    return ctx->b_frame_count_in;
}

//======================================================================================================================
// xavsplus_encoder_flush: 刷新编码器, 输出剩余帧
// 尾部 B 帧改为 P 帧编码: 序列末尾的 B 帧没有后向参考帧, 按 B 帧编码
// 会导致解码器 1 帧延迟重排序后末尾帧序错乱 (B 帧立即输出, P 帧延迟输出)
//======================================================================
int xavsplus_encoder_flush(void* encoder, xavsplus_packet* pic_out)
{
    encoder_ctx* ctx = (encoder_ctx*)encoder;
    if (!ctx)
        return 0;

    // 先返回待输出队列中的包 (与 encode 函数一致, 支持多帧 flush)
    if (ctx->pending_idx < ctx->pending_count)
    {
        if (pic_out)
            *pic_out = ctx->pending_pkts[ctx->pending_idx++];
        if (ctx->pending_idx >= ctx->pending_count)
        {
            ctx->pending_count = 0;
            ctx->pending_idx = 0;
        }
        return 1;
    }

    // 帧级并行: 排空在途帧 (收集序严格早于 la/尾部帧, 必须先收集)
    if (ctx->ft && ctx->ft->next_seq < ctx->ft->dispatched)
    {
        if (ft_collect_record(ctx, 1) && ctx->pending_idx < ctx->pending_count)
        {
            if (pic_out)
                *pic_out = ctx->pending_pkts[ctx->pending_idx++];
            if (ctx->pending_idx >= ctx->pending_count)
            {
                ctx->pending_count = 0;
                ctx->pending_idx = 0;
            }
            return 1;
        }
    }

    //==================================================================
    // 改进1: 排空 look-ahead 队列中的剩余帧
    // la_frames 中的帧尚未经过 process_one_frame, 必须先排空
    // (B 帧会被 process_one_frame 缓冲到 b_frame_buf, 随后由下方
    //  b_frame_count_in 逻辑转为 P 帧编码)
    //==================================================================
    while (ctx->la_count > 0)
    {
        enc_frame* process_frame = ctx->la_frames[0];
        for (int i = 1; i < ctx->la_count; i++)
            ctx->la_frames[i - 1] = ctx->la_frames[i];
        ctx->la_count--;

        process_frame->pic_type = determine_pic_type(ctx);
        xavsplus_packet tmp_pkt;
        memset(&tmp_pkt, 0, sizeof(tmp_pkt));
        int ret = process_one_frame(ctx, process_frame, &tmp_pkt);
        if (ret <= 0)
            continue;

        // process_one_frame 对 P/I 帧返回首个输出包, 其余在 pending_pkts
        if (tmp_pkt.data && tmp_pkt.len > 0)
        {
            if (pic_out)
                *pic_out = tmp_pkt;
            return 1;
        }
        // B 帧: 无输出, 继续排空下一帧
    }

    // 尾部 B 帧改为 P 帧编码 (没有后向参考, B 帧会导致解码器重排序错乱)
    if (ctx->b_frame_count_in > 0)
    {
        int out_count = 0;

        for (int i = 0; i < ctx->b_frame_count_in; i++)
        {
            enc_frame* p_frame = ctx->b_frame_buf[i];

            // P 帧使用 ref_frames[0] (最后的 I/P 帧) 作为前向参考
            ctx->display_count = (int)p_frame->pts;

            // 帧级并行: 分派为 P 帧 + 延迟释放轮转 (与上方 encode 路径同语义)
            if (ctx->ft)
            {
                p_frame->pic_type = AVS_PIC_TYPE_P;   // 收集侧销毁判定与实际帧型一致
                int seq_p = ctx->ft->dispatched;
                frame_thread_dispatch(ctx->ft, ctx, p_frame, AVS_PIC_TYPE_P, 0,
                                      ctx->ref_frames[0],
                                      (ctx->ref_count > 1) ? ctx->ref_frames[1] : NULL,
                                      ctx->ref_count,
                                      (int)p_frame->pts, seq_p);
                ft_rotate_refs(ctx, p_frame, seq_p);
                ctx->curr_frame = NULL;
                ctx->b_frame_buf[i] = NULL;
                continue;
            }

            encode_one_frame(ctx, p_frame, AVS_PIC_TYPE_P, ctx->param.qp,
                           ctx->pending_pkts, &out_count);

            // P 帧编码后更新参考帧列表 (与 xavsplus_encoder_encode 一致)
            // P 帧作为参考帧, 不能立即释放
            if (ctx->ref_count >= 2 && ctx->ref_frames[1] && ctx->ref_frames[1] != ctx->ref_frames[0])
            {
                frame_release(ctx->ref_frames[1]);
            }
            if (ctx->ref_count >= 1)
                ctx->ref_frames[1] = ctx->ref_frames[0];
            ctx->ref_frames[0] = p_frame;
            ctx->curr_frame = NULL;
            if (ctx->ref_count < 2)
                ctx->ref_count++;

            // P 帧不释放 (作为后续 P 帧的参考帧, 由 xavsplus_encoder_close 释放)
            ctx->b_frame_buf[i] = NULL;
        }

        ctx->b_frame_count_in = 0;

        // 帧级并行: 收集全部尾部帧 (依赖仅指向更早帧, 必然完成)
        if (ctx->ft)
        {
            ft_pump(ctx, 1);
            while (ft_collect_record(ctx, 0))
            {
            }
            if (pic_out && ctx->pending_idx < ctx->pending_count)
            {
                *pic_out = ctx->pending_pkts[ctx->pending_idx++];
                if (ctx->pending_idx >= ctx->pending_count)
                {
                    ctx->pending_count = 0;
                    ctx->pending_idx = 0;
                }
                return 1;
            }
            if (pic_out)
            {
                pic_out->data = NULL;
                pic_out->len = 0;
            }
            return 0;
        }

        ctx->pending_count = out_count;
        ctx->pending_idx = 0;

        if (pic_out && out_count > 0)
            *pic_out = ctx->pending_pkts[ctx->pending_idx++];
        if (ctx->pending_idx >= ctx->pending_count)
        {
            ctx->pending_count = 0;
            ctx->pending_idx = 0;
        }

        if (out_count > 0)
            return 1;
    }

    if (pic_out)
    {
        pic_out->data = NULL;
        pic_out->len = 0;
    }
    return 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
