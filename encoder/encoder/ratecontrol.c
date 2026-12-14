//======================================================================================================================
// ratecontrol.c - AVS+ 码率控制模块实现
//
// 实现三种码率控制模式:
//   1. CQP: 直接返回基准 QP (带帧类型偏移)
//   2. CBR: 基于目标码率的反馈式 QP 调整
//   3. VBR: 基于 VBV 缓冲的 QP 调整
//
// QP 调整策略:
//   - I 帧: QP 降低 (优先质量)
//   - P 帧: 基准 QP
//   - B 帧: QP 升高 (参考帧)
//   - 帧间平滑: 限制 QP 变化步长
//======================================================================================================================
#include "ratecontrol.h"
#include "common/quant.h"
#include <math.h>
#include <string.h>

//======================================================================================================================
// 内部辅助: 限制 QP 到合法范围
//======================================================================
static int clip_qp(int qp, int qp_min, int qp_max)
{
    if (qp_min > qp_max) qp_min = qp_max;
    if (qp < qp_min) qp = qp_min;
    if (qp > qp_max) qp = qp_max;
    return qp;
}

//======================================================================================================================
// 内部辅助: 限制 QP 变化步长
//======================================================================
static int limit_qp_step(int qp, int last_qp, int qp_step)
{
    if (qp > last_qp + qp_step) qp = last_qp + qp_step;
    if (qp < last_qp - qp_step) qp = last_qp - qp_step;
    return qp;
}

//======================================================================================================================
// ratecontrol_init: 初始化码率控制上下文
//======================================================================================================================
int ratecontrol_init(ratecontrol_t* rc, const xavsplus_param* param)
{
    memset(rc, 0, sizeof(ratecontrol_t));

    rc->rc_method = param->rc_method;
    rc->target_bitrate = param->bitrate;
    rc->max_bitrate = param->max_bitrate > 0 ? param->max_bitrate : param->bitrate;
    rc->vbv_buffer_size = param->vbv_buffer_size > 0 ? param->vbv_buffer_size : param->bitrate;
    // V10: 扩展 QP 范围到 AVS+ 标准 (0-63)
    // qp_min: 用户显式设置 0 时应尊重 (AVS+ 允许 QP 0), 仅当未设置(<0)时用默认值 5
    rc->qp_min = param->qp_min >= 0 ? param->qp_min : 5;
    rc->qp_max = param->qp_max > 0 ? param->qp_max : 63;
    rc->qp_step = param->qp_step > 0 ? param->qp_step : 4;
    // CBR/VBR 允许更大的 QP 步长以加速收敛
    if (rc->rc_method != 2 && rc->qp_step < 6)
        rc->qp_step = 6;
    rc->base_qp = param->qp;
    // CQP 模式: 确保用户指定的 base_qp 可达 (qp_min 不应高于 base_qp)
    if (rc->rc_method == 2 && rc->base_qp < rc->qp_min)
        rc->qp_min = rc->base_qp;
    rc->keyint = param->keyint > 0 ? param->keyint : 250;
    rc->crf = param->crf;
    rc->crf_max = param->crf_max;

    // 帧率
    if (param->frame_rate_num > 0 && param->frame_rate_den > 0)
        rc->fps = (double)param->frame_rate_num / (double)param->frame_rate_den;
    else
        rc->fps = 25.0;

    // 每帧目标位数
    if (rc->target_bitrate > 0 && rc->fps > 0)
        rc->bits_per_frame = (double)rc->target_bitrate * 1000.0 / rc->fps;
    else
        rc->bits_per_frame = 0;

    // CBR/VBR: 根据目标码率估算初始 QP (bpp 模型)
    // CQP: 使用用户指定的 QP
    if (rc->rc_method != 2 && rc->target_bitrate > 0 && rc->fps > 0 &&
        param->width > 0 && param->height > 0)
    {
        double bpp = (double)rc->target_bitrate * 1000.0 /
                     (rc->fps * (double)param->width * (double)param->height);
        if (bpp > 0)
        {
            // V10: 优化 base_qp 估算模型
            // bpp=1.0 → QP=27, QP 每增加 6 码率约减半
            int estimated_qp = (int)(27.0 - 6.0 * log2(bpp) + 0.5);
            // V10: 对极端码率进行修正
            if (bpp < 0.1) estimated_qp += 2;       // 极低码率: 估算偏高
            else if (bpp > 2.0) estimated_qp -= 1;  // 高码率: 估算偏低
            rc->base_qp = clip_qp(estimated_qp, rc->qp_min, rc->qp_max);
        }
    }

    // VBV 缓冲
    rc->vbv_max = (double)rc->vbv_buffer_size * 1000.0;
    rc->vbv_fill = rc->vbv_max * 0.5;   // 初始填充 50%

    rc->last_qp = rc->base_qp;
    rc->last_pic_type = -1;
    rc->last_bits = rc->bits_per_frame;
    rc->avg_complexity = 1.0;
    rc->total_bits = 0;
    rc->frame_count = 0;

    // R-Q 模型初始化
    rc->cur_complexity = 0.0;
    rc->log2_rq_a_i = -1.0;      // 哨兵值: 未训练
    rc->log2_rq_a_pb = -1.0;
    rc->rq_count = 0;

    // V9: rate_factor 自适应初始化 (从 base_qp 推导)
    // qscale = 2^(qp/6), rceq = 1 (初始 cplx=1)
    // rate_factor = rceq / qscale = 2^(-base_qp/6)
    // CRF 模式: rate_factor 从 CRF 值推导 (crf 越低 → rf 越低 → qp 越低 → 质量越高)
    if (rc->rc_method == 3 && rc->crf > 0)
    {
        // CRF → rate_factor 映射: rf = 2^(-(crf)/6)
        // 使 CRF 23 对应初始 QP ≈ 23 (与 x264 行为一致)
        rc->rate_factor = pow(2.0, -(double)rc->crf / 6.0);
        rc->base_qp = rc->crf;   // base_qp 用于显示和参考
    }
    else
    {
        rc->rate_factor = pow(2.0, -(double)rc->base_qp / 6.0);
    }
    rc->rate_factor_init = rc->rate_factor;

    // V10: 增强 VBV 反馈强度 (CBR 从 6.0 提到 8.0)
    rc->vbv_strength = (rc->rc_method == 0) ? 8.0 : 3.0;
    rc->vbv_margin_ratio = 0.1;

    // V9: rceq 复杂度压缩
    rc->qcomp = 0.6;
    rc->rf_factor_i = 0.5;
    rc->rf_factor_b = 1.5;

    // MB 级 VBV 初始化 (改进3)
    rc->mb_vbv_enable = 0;
    rc->mb_vbv_mb_count = 0;
    rc->mb_vbv_mb_done = 0;
    rc->mb_vbv_frame_target = 0;
    rc->mb_vbv_frame_qp = 0;
    rc->mb_vbv_qp_range = 3;
    xavsplus_atomic_store(&rc->mb_vbv_frame_bits, 0);

    // QP 轨迹规划初始化 (改进1)
    rc->planned_count = 0;
    rc->planned_idx = 0;
    rc->lookahead_avg_cplx = 0;
    rc->planned_rf_snapshot = rc->rate_factor;

    // V10: 滑动窗口短期码率检查初始化
    rc->short_term_window = 30;
    rc->short_term_idx = 0;
    rc->short_term_count = 0;
    memset(rc->short_term_bits, 0, sizeof(rc->short_term_bits));

    // RC 驱动量化偏置: 默认 round (CQP/CRF 恒为 round, 仅 CBR/VBR 动态调整)
    rc->cur_bias = QZ_BIAS_ROUND;
    rc->cur_bias_intra = QZ_BIAS_ROUND;
    rc->emergency_level = 0;
    rc->qp_floor_streak = 0;

    return 0;
}

//======================================================================================================================
// ratecontrol_select_qp: 为一帧选择 QP
//======================================================================
int ratecontrol_select_qp(ratecontrol_t* rc, int pic_type, int frame_complexity)
{
    int qp;

    //==================================================================
    // CQP 模式: 恒定 QP (带帧类型偏移)
    //==================================================================
    if (rc->rc_method == 2)   // CQP
    {
        qp = rc->base_qp;
        // 帧类型偏移
        if (pic_type == AVS_PIC_TYPE_I)
            qp -= 2;       // I 帧: QP 降低 (优先质量)
        else if (pic_type == AVS_PIC_TYPE_B)
            qp += 2;       // B 帧: QP 升高
        return clip_qp(qp, rc->qp_min, rc->qp_max);
    }

    //==================================================================
    // CRF 模式: 恒定质量 (x264 风格)
    // 与 CBR/VBR 共用 rceq 复杂度模型, 但 rate_factor 固定不变
    // qp = 6 * (log2(rceq) - log2(rf))
    //   rceq = pow(cplx, 1-qcomp)   复杂度高的帧分配更多 bits (更低 QP)
    //   rf   = 从 CRF 值推导, 不做码率反馈调整
    // 保留帧类型倍率 (I 帧更高质量, B 帧更低质量)
    //
    // CRF+VBV 联合模式 (crf_max > 0):
    //   - 启用预测式 VBV 约束, 防止缓冲溢出/下溢
    //   - QP 上限 = crf_max (CRF 质量下限保证)
    //   - 不做 rate_factor 累积反馈 (保持 CRF 质量恒定)
    //==================================================================
    if (rc->rc_method == 3)   // CRF
    {
        // 更新复杂度
        rc->cur_complexity = (frame_complexity > 0)
            ? (double)frame_complexity
            : (rc->avg_complexity > 0 ? rc->avg_complexity : 1.0);
        if (frame_complexity > 0)
        {
            if (rc->frame_count == 0)
                rc->avg_complexity = rc->cur_complexity;
            else
                rc->avg_complexity = rc->avg_complexity * 0.9 + rc->cur_complexity * 0.1;
        }

        // rceq 复杂度压缩 (使用相对复杂度: cur/avg, 使 QP 在平均复杂度时 ≈ base_qp)
        double cplx_norm = (rc->avg_complexity > 0)
            ? (rc->cur_complexity / rc->avg_complexity)
            : 1.0;
        double rceq = pow(cplx_norm, 1.0 - rc->qcomp);
        double rf = rc->rate_factor;   // 固定, 不做反馈
        if (pic_type == AVS_PIC_TYPE_I)      rf *= rc->rf_factor_i;
        else if (pic_type == AVS_PIC_TYPE_B) rf *= rc->rf_factor_b;

        // qp = 6 * (log2(rceq) - log2(rf))
        double model_qp = 6.0 * (log2(rceq) - log2(rf));

        // CRF+VBV 联合模式: 预测式 VBV 约束 (仅在缓冲紧张时抬升 QP)
        // 不改变 rate_factor (保持 CRF 质量), 仅在 VBV 即将溢出时强制抬升 QP
        if (rc->crf_max > 0 && rc->vbv_max > 0 && rc->bits_per_frame > 0)
        {
            double qscale = pow(2.0, model_qp / 6.0);
            double qscale_base = pow(2.0, (double)rc->base_qp / 6.0);
            double predicted = (double)rc->bits_per_frame * cplx_norm * qscale_base / qscale;

            double margin = rc->vbv_max * rc->vbv_margin_ratio;
            double allowed = rc->vbv_fill + rc->bits_per_frame - margin;
            if (allowed < rc->bits_per_frame * 0.3)
                allowed = rc->bits_per_frame * 0.3;

            if (predicted > allowed && allowed > 1.0)
            {
                double max_qp = model_qp + 6.0 * log2(predicted / allowed);
                if (max_qp > model_qp) model_qp = max_qp;
            }
        }

        // 帧间平滑
        qp = (int)(model_qp + 0.5);
        if (rc->last_pic_type >= 0)
            qp = limit_qp_step(qp, rc->last_qp, rc->qp_step);

        rc->mb_vbv_frame_target = 0;  // CRF 无目标码率

        // CRF+VBV: QP 上限 = crf_max (保证质量下限), 否则使用 qp_max
        int effective_qp_max = (rc->crf_max > 0) ? rc->crf_max : rc->qp_max;
        if (effective_qp_max > rc->qp_max) effective_qp_max = rc->qp_max;
        if (effective_qp_max < rc->qp_min) effective_qp_max = rc->qp_min;
        return clip_qp(qp, rc->qp_min, effective_qp_max);
    }

    //==================================================================
    // CBR / VBR 模式: V9 x264 风格码率控制
    // 核心模型: qscale = rceq / rate_factor, qp = 6*log2(qscale)
    //   rceq = pow(complexity, 1-qcomp)  复杂度压缩
    //   rate_factor 全局码率因子, 累积偏差自适应
    //   rf_factor_i/b 帧类型倍率 (替代帧类型偏移)
    // VBV: 预测式 VBV + 连续反馈 (替代阈值式)
    //==================================================================

    // === Step 3: RC 驱动量化偏置 ===
    // 码率超支时降低量化偏置增强置零 (量化器层面的额外收缩手段)。
    // 背景: 高频内容上 QP→码率响应弱 (语法/MV 底盘 + 参考漂移),
    // 单靠升 QP 可能无法收敛, 偏置与 QP 反馈叠加提供第二条收缩路径。
    // 档位: 累积码率偏差超支 1.2x/1.5x/2.0x 时逐级压低; 帧内仅在严重
    // 超支时压低 (I 帧质量优先, 但 I 帧常是码率底盘需保留手段)。
    if (rc->frame_count > 0 && rc->bits_per_frame > 0)
    {
        double expected = (double)rc->frame_count * rc->bits_per_frame;
        double over = (double)rc->total_bits / expected;
        // 注: bias=0/intra=4 的更狠档位实测无码率收益 (5.4M 为语法底盘)
        // 且 PSNR -3.3dB, 故最狠档止步于 bias=2/intra=10
        if (over > 2.0)       { rc->cur_bias = 2;  rc->cur_bias_intra = 10; }
        else if (over > 1.5)  { rc->cur_bias = 6;  rc->cur_bias_intra = QZ_BIAS_ROUND; }
        else if (over > 1.2)  { rc->cur_bias = 10; rc->cur_bias_intra = QZ_BIAS_ROUND; }
        else                  { rc->cur_bias = QZ_BIAS_ROUND; rc->cur_bias_intra = QZ_BIAS_ROUND; }

        // === CBR 紧急分级 (滞后阈值防振荡) ===
        // QP+bias 双通道收缩仍无法收敛时 (内容码率下限高于目标), 逐步 Skip 化:
        //   L1 残差跳过: 省 P 帧全部系数语法, mode/MV 保留 (时域仍有运动更新)
        //   L2 整帧 Skip: 码率最低 (每 MB ~1-2 bit), 等效降帧率
        // Skip 化同时打破"量化失真→参考变差→残差放大"的恶性循环
        // 用短期窗口 over 驱动 (30 帧, 比累积平均更灵敏, 超支恢复更快);
        // 稳态短期 over 围绕 1 波动, 混合 Skip 稳态自动调节至目标码率
        double over_ctrl = over;
        if (rc->short_term_count >= 10 && rc->bits_per_frame > 0)
        {
            int64_t sum_st = 0;
            for (int i = 0; i < rc->short_term_count; i++)
                sum_st += rc->short_term_bits[i];
            over_ctrl = (double)sum_st / rc->short_term_count / rc->bits_per_frame;
        }
        // 升级阈值收紧 (L1>1.10, L2>1.18), 仅退出带滞后 (<1.02):
        // L1 帧稳态码率约为目标的 1.3-1.5 倍, 若 L2 升级阈值高于该稳态则
        // 永远无法进入混合 Skip 稳态; 退出滞后防止在目标线附近振荡
        //
        // QP 地板门控升级: QP 连续饱和在 qp_max (通道耗尽) 且仍超支时,
        // QP/bias 双通道均已到顶, L2 Skip 化是唯一剩余收缩手段 — 此时
        // 压低 L2 阈值不会牺牲可收敛内容的画质 (正常内容 QP 不到顶,
        // 此分支不触发), 只在"目标码率物理不可达"时启用整帧 Skip。
        // 历史: 1Mbps testsrc2 CQP63 地板 1612kbps, L1 稳态 over≈1.10
        // 永远够不到 1.35, 码率永久超支 +10%; 地板门控后进入混合
        // Skip 稳态, 码率收敛回目标
        int qp_at_floor = (rc->qp_floor_streak >= 3);
        if ((qp_at_floor && over_ctrl > 1.05) || over_ctrl > 1.35)
                                   rc->emergency_level = 2;
        else if (over_ctrl > 1.15) rc->emergency_level = 1;
        else if (over_ctrl < 1.02)
            // 退出目标: 地板场景退到 L1 (残差 Skip) 而非 L0 — L0 全码率帧
            // 会把窗口快速推回升级阈值, 迫使 L2 潜得更深、振荡更剧烈;
            // L1→L2 细粒度振荡稳态更贴近目标且少走全码率高代价弯路
            rc->emergency_level = qp_at_floor ? 1 : 0;
        // 1.02~1.35 之间保持现级别
        // 注: L2 阈值实测调优 — 无地板门控时降到 1.18 码率仅再降 1.3%
        // 但 PSNR -4.6dB (整帧 Skip 时间分辨率损失过大), 1.35 为
        // 画质/码率平衡点; 地板门控场景 QP 通道已耗尽, 无画质可保

        // 紧急模式下帧内偏置同步压低 (I 帧是码率底盘之一)
        if (rc->emergency_level >= 2)      rc->cur_bias_intra = 4;
        else if (rc->emergency_level >= 1) rc->cur_bias_intra = 6;
    }

    // === 更新 cur_complexity 和 avg_complexity ===
    rc->cur_complexity = (frame_complexity > 0)
        ? (double)frame_complexity
        : (rc->avg_complexity > 0 ? rc->avg_complexity : 1.0);
    if (frame_complexity > 0)
    {
        if (rc->frame_count == 0)
            rc->avg_complexity = rc->cur_complexity;
        else
            rc->avg_complexity = rc->avg_complexity * 0.9 + rc->cur_complexity * 0.1;
    }

    // === 计算 target_bits (供 MB 级 VBV 使用) ===
    double type_weight;
    if (pic_type == AVS_PIC_TYPE_I)      type_weight = 2.5;
    else if (pic_type == AVS_PIC_TYPE_B) type_weight = 0.6;
    else                                  type_weight = 1.0;

    double cplx_ratio = 1.0;
    if (rc->avg_complexity > 0)
    {
        cplx_ratio = rc->cur_complexity / rc->avg_complexity;
        if (cplx_ratio < 0.3) cplx_ratio = 0.3;
        if (cplx_ratio > 3.0) cplx_ratio = 3.0;
    }

    double target_bits = rc->bits_per_frame * type_weight * cplx_ratio;
    if (target_bits < 1.0) target_bits = 1.0;
    rc->mb_vbv_frame_target = (int)target_bits;

    // === 单帧反馈 (保留, 短期波动修正) ===
    double frame_offset = 0.0;
    if (rc->last_bits > 0 && target_bits > 0)
    {
        double ratio = rc->last_bits / target_bits;
        if (ratio > 8.0) ratio = 8.0;
        if (ratio < 0.125) ratio = 0.125;
        if (ratio > 1.0)
            frame_offset += 2.0 * log2(ratio);
        else
            frame_offset -= 2.0 * log2(1.0 / ratio);
    }

    // === V10: 滑动窗口短期码率检查 ===
    // 累积偏差反馈(rate_factor)是长期修正, 收敛慢
    // 滑动窗口(30帧)捕捉短期偏差, 快速反馈到 QP
    double short_term_offset = 0.0;
    if (rc->short_term_count >= 10 && rc->bits_per_frame > 0)
    {
        int64_t sum = 0;
        for (int i = 0; i < rc->short_term_count; i++)
            sum += rc->short_term_bits[i];
        double actual_rate = (double)sum / rc->short_term_count;
        if (actual_rate > 0)
        {
            double short_ratio = actual_rate / rc->bits_per_frame;
            if (short_ratio > 4.0) short_ratio = 4.0;
            if (short_ratio < 0.25) short_ratio = 0.25;
            // 短期偏差反馈 (系数 3.0, 比 frame_offset 的 2.0 略强)
            short_term_offset = log2(short_ratio) * 3.0;
        }
    }

    // === V9: rceq 复杂度压缩模型 (使用相对复杂度) ===
    // rceq = pow(cplx_norm, 1-qcomp), qcomp=0.6
    // cplx_norm = cur/avg: 使 QP 在平均复杂度时 ≈ base_qp, 复杂度变化时合理调整
    // 帧类型倍率: I帧 rf*0.5 (高质量), B帧 rf*1.5 (低质量)
    double cplx_norm = (rc->avg_complexity > 0)
        ? (rc->cur_complexity / rc->avg_complexity)
        : 1.0;
    if (cplx_norm < 0.1) cplx_norm = 0.1;
    if (cplx_norm > 10.0) cplx_norm = 10.0;
    double rceq = pow(cplx_norm, 1.0 - rc->qcomp);
    double rf = rc->rate_factor;
    if (pic_type == AVS_PIC_TYPE_I)      rf *= rc->rf_factor_i;
    else if (pic_type == AVS_PIC_TYPE_B) rf *= rc->rf_factor_b;

    double model_qp;

    // === QP 基准计算 ===
    if (rc->planned_idx < rc->planned_count)
    {
        // 计划路径: 使用 planned_qp + rate_factor 偏差微调
        int planned = rc->planned_qp[rc->planned_idx];
        double planned_rf = rc->planned_rf[rc->planned_idx];
        rc->planned_idx++;

        // rate_factor 偏差: 规划时刻 vs 当前的 rate_factor 变化
        double rf_delta = (planned_rf > 0 && rf > 0)
            ? 6.0 * log2(rf / planned_rf)
            : 0.0;
        model_qp = (double)planned + rf_delta + frame_offset + short_term_offset;
    }
    else
    {
        // 非计划路径: rceq 模型直接计算
        // qp = 6 * (log2(rceq) - log2(rf))
        model_qp = 6.0 * (log2(rceq) - log2(rf)) + frame_offset + short_term_offset;
    }

    // === V9: 预测式 VBV + V10 分段线性反馈 ===
    if ((rc->rc_method == 0 || rc->rc_method == 1) && rc->vbv_max > 0 && rc->bits_per_frame > 0)
    {
        // 预测式 VBV: 预测当前 model_qp 下的帧大小
        if (rc->cur_complexity > 0)
        {
            double qscale = pow(2.0, model_qp / 6.0);
            // 预测码率: 优先使用 R-Q 模型 (基于实际测量), 否则使用理论模型
            // R-Q 模型: bits = cplx * rq_a / qscale, 其中 rq_a = 2^log2_rq_a
            // 理论模型: bits = bits_per_frame * cplx_norm * qscale_base / qscale
            double predicted;
            double log2_rq_a = (pic_type == AVS_PIC_TYPE_I)
                ? rc->log2_rq_a_i : rc->log2_rq_a_pb;
            if (log2_rq_a > 0 && rc->rq_count > 2)
            {
                // 使用训练的 R-Q 模型 (安全系数 3.0: 场景切换时 SATD→bits 偏差极大)
                predicted = rc->cur_complexity * pow(2.0, log2_rq_a) / qscale * 3.0;
            }
            else
            {
                // 理论模型 (安全系数 3.0)
                double qscale_base = pow(2.0, (double)rc->base_qp / 6.0);
                predicted = (double)rc->bits_per_frame * cplx_norm * qscale_base / qscale * 3.0;
            }

            double margin = rc->vbv_max * rc->vbv_margin_ratio;
            double allowed = rc->vbv_fill + rc->bits_per_frame - margin;
            // V11: allowed 下限改为 0.3x bits_per_frame (原 0.5x)
            // 缓冲不足时允许更激进的 QP 抬升, 防止单帧耗尽剩余缓冲
            if (allowed < rc->bits_per_frame * 0.3)
                allowed = rc->bits_per_frame * 0.3;

            if (predicted > allowed && allowed > 1.0)
            {
                double max_qp = model_qp + 6.0 * log2(predicted / allowed);
                if (max_qp > model_qp) model_qp = max_qp;
            }
        }

        // V10: 分段线性 VBV 反馈 (接近边界时增强)
        // 缓冲区严重不足/过剩时双倍反馈, 防止溢出/下溢
        double fill_ratio = rc->vbv_fill / rc->vbv_max;
        double vbv_feedback;
        if (fill_ratio < 0.2 || fill_ratio > 0.8)
            vbv_feedback = (0.5 - fill_ratio) * rc->vbv_strength * 2.0;
        else
            vbv_feedback = (0.5 - fill_ratio) * rc->vbv_strength;
        if (vbv_feedback > 4.0) vbv_feedback = 4.0;
        if (vbv_feedback < -4.0) vbv_feedback = -4.0;
        model_qp += vbv_feedback;
    }

    qp = (int)(model_qp + 0.5);

    // V11: VBV 紧急模式 — 缓冲严重不足时放宽 QP 步长限制
    // 正常情况: qp_step=6 保证质量平滑
    // 紧急情况 (fill_ratio<0.1): 允许 3 倍步长, 防止缓冲下溢但避免 QP 跳变到极端值
    if (rc->frame_count > 0)
    {
        double fill_ratio = rc->vbv_max > 0 ? rc->vbv_fill / rc->vbv_max : 0.5;
        int effective_step;
        if (fill_ratio < 0.1)
            effective_step = rc->qp_step * 3;            // 紧急: 3 倍步长
        else if (fill_ratio < 0.2)
            effective_step = rc->qp_step * 2;            // 警告: 双倍步长
        else
            effective_step = rc->qp_step;                // 正常
        qp = limit_qp_step(qp, rc->last_qp, effective_step);
    }

    return clip_qp(qp, rc->qp_min, rc->qp_max);
}

//======================================================================================================================
// ratecontrol_update: 更新码率控制状态
//======================================================================
void ratecontrol_update(ratecontrol_t* rc, int pic_type, int bits, int qp)
{
    // === 改进2: R-Q 模型训练 ===
    // log2_rq_a_measured = log2(bits) - log2(cplx) + qp/6
    if (rc->cur_complexity > 0 && bits > 0 && qp > 0)
    {
        double log2_rq_a_measured = log2((double)bits) - log2(rc->cur_complexity)
                                    + (double)qp / 6.0;

        // 自适应学习率: 前 10 帧快速收敛, 之后稳定
        double alpha = (rc->rq_count < 10) ? 0.5 : 0.1;

        if (pic_type == AVS_PIC_TYPE_I)
        {
            if (rc->log2_rq_a_i < 0)
                rc->log2_rq_a_i = log2_rq_a_measured;
            else
                rc->log2_rq_a_i = rc->log2_rq_a_i * (1.0 - alpha)
                                + log2_rq_a_measured * alpha;
        }
        else
        {
            if (rc->log2_rq_a_pb < 0)
                rc->log2_rq_a_pb = log2_rq_a_measured;
            else
                rc->log2_rq_a_pb = rc->log2_rq_a_pb * (1.0 - alpha)
                                 + log2_rq_a_measured * alpha;
        }
        rc->rq_count++;
    }

    // V10: PI 控制器式 rate_factor 自适应 (大误差快速收敛)
    // 逆约定: qscale = rceq / rate_factor
    //   error_ratio > 0 (超支) → rate_factor ↓ → qp ↑ → 码率 ↓
    //   error_ratio < 0 (欠支) → rate_factor ↑ → qp ↓ → 码率 ↑
    // CRF 模式: rate_factor 固定, 跳过码率反馈调整
    if (rc->rc_method != 2 && rc->rc_method != 3 &&
        rc->frame_count > 0 && rc->bits_per_frame > 0)
    {
        double expected = (double)rc->frame_count * rc->bits_per_frame;
        if (expected > 0)
        {
            double error_ratio = ((double)rc->total_bits - expected) / expected;
            // V10: 自适应学习率 (大误差快速收敛, 小误差稳定)
            double abs_error = fabs(error_ratio);
            double alpha;
            if (abs_error > 0.5)      alpha = 0.5;   // 大误差: 快速收敛
            else if (abs_error > 0.2) alpha = 0.3;   // 中误差
            else if (rc->frame_count < 30) alpha = 0.3;  // 初期
            else                       alpha = 0.15;  // 稳定期
            double adj = -alpha * error_ratio;   // 负号: 逆约定
            // V10: 限制单次调整幅度 (从 ±0.5 提高到 ±1.0)
            if (adj > 1.0) adj = 1.0;
            if (adj < -1.0) adj = -1.0;
            rc->rate_factor *= pow(2.0, adj);
            // 防止 rate_factor 退化
            if (rc->rate_factor < 1e-6) rc->rate_factor = 1e-6;
            if (rc->rate_factor > 1e6)  rc->rate_factor = 1e6;
        }
    }

    rc->total_bits += (int64_t)bits;
    rc->frame_count++;
    rc->last_qp = qp;
    rc->last_pic_type = pic_type;
    rc->last_bits = (double)bits;

    // QP 地板连击计数: 实际编码 QP 饱和在 qp_max 视为 QP 通道耗尽
    // (qp_step 限制下连续多帧到顶才能确认是 sustained 地板而非瞬态)
    if (qp >= rc->qp_max) rc->qp_floor_streak++;
    else                  rc->qp_floor_streak = 0;

    // V10: 记录到滑动窗口
    rc->short_term_bits[rc->short_term_idx] = bits;
    rc->short_term_idx = (rc->short_term_idx + 1) % rc->short_term_window;
    if (rc->short_term_count < rc->short_term_window) rc->short_term_count++;

    // VBV 缓冲更新
    // 编码后: 缓冲 -= 实际位数, 然后缓冲 += 目标位数 (CBR 模拟流入)
    if (rc->vbv_max > 0)
    {
        rc->vbv_fill -= (double)bits;
        rc->vbv_fill += rc->bits_per_frame;

        // 限制缓冲范围
        if (rc->vbv_fill < 0)
            rc->vbv_fill = 0;
        if (rc->vbv_fill > rc->vbv_max)
            rc->vbv_fill = rc->vbv_max;
    }
}

//======================================================================================================================
// ratecontrol_reset: 重置码率控制状态
//======================================================================
void ratecontrol_reset(ratecontrol_t* rc)
{
    rc->total_bits = 0;
    rc->frame_count = 0;
    rc->last_qp = rc->base_qp;
    rc->last_pic_type = -1;
    rc->last_bits = rc->bits_per_frame;
    rc->vbv_fill = rc->vbv_max * 0.5;
    rc->avg_complexity = 1.0;
    rc->cur_complexity = 0.0;
    rc->log2_rq_a_i = -1.0;
    rc->log2_rq_a_pb = -1.0;
    rc->rq_count = 0;
    rc->planned_count = 0;
    rc->planned_idx = 0;
    rc->lookahead_avg_cplx = 0;

    // V9: 重置 rate_factor 和 planned_rf_snapshot
    rc->rate_factor = rc->rate_factor_init;
    rc->planned_rf_snapshot = rc->rate_factor;

    // V10: 重置滑动窗口
    rc->short_term_idx = 0;
    rc->short_term_count = 0;
    memset(rc->short_term_bits, 0, sizeof(rc->short_term_bits));

    // 重置 RC 驱动量化偏置
    rc->cur_bias = QZ_BIAS_ROUND;
    rc->cur_bias_intra = QZ_BIAS_ROUND;
    rc->emergency_level = 0;
    rc->qp_floor_streak = 0;
}

//======================================================================================================================
// ratecontrol_close: 释放资源
//======================================================================
void ratecontrol_close(ratecontrol_t* rc)
{
    (void)rc;   // 无动态分配, 无需释放
}

//======================================================================================================================
// ratecontrol_mb_vbv_init: 帧编码开始时初始化 MB 级 VBV (改进3)
//======================================================================
void ratecontrol_mb_vbv_init(ratecontrol_t* rc, int frame_qp,
                             int mb_count, double frame_target)
{
    // 仅 CBR/VBR 模式启用
    rc->mb_vbv_enable = (rc->rc_method == 0 || rc->rc_method == 1) ? 1 : 0;
    rc->mb_vbv_mb_count = mb_count;
    rc->mb_vbv_mb_done = 0;
    rc->mb_vbv_frame_target = (int)frame_target;
    rc->mb_vbv_frame_qp = frame_qp;
    rc->mb_vbv_qp_range = 3;
    xavsplus_atomic_store(&rc->mb_vbv_frame_bits, 0);
}

//======================================================================================================================
// ratecontrol_mb_vbv_adjust: 编码前计算建议 QP (改进3)
//======================================================================
int ratecontrol_mb_vbv_adjust(ratecontrol_t* rc, int mb_x, int mb_y,
                              int mb_width, int mb_height, int cur_qp)
{
    // V9: 禁用 MB 级 VBV QP 调整
    (void)rc; (void)mb_x; (void)mb_y; (void)mb_width; (void)mb_height;
    return cur_qp;
}

//======================================================================================================================
// ratecontrol_mb_vbv_update: 编码后更新已用 bits (改进3)
//======================================================================
void ratecontrol_mb_vbv_update(ratecontrol_t* rc, int mb_bits, int cbp)
{
    (void)cbp;   // 预留: 与 x264 mb_vbv_update 的 cbp 反馈钩时同签名对齐 (本轮按 cbp 下无调整)
    if (!rc->mb_vbv_enable)
        return;

    // 原子累加已用 bits (WPP 线程安全)
    xavsplus_atomic_add(&rc->mb_vbv_frame_bits, mb_bits);
    rc->mb_vbv_mb_done++;
}

//======================================================================================================================
// ratecontrol_plan_qp_trajectory: 规划 QP 轨迹 (V9: rceq 模型 + 预测式 VBV)
//   使用与 select_qp 一致的 V9 模型, 模拟 VBV 缓冲演进
//   不应用步长限制/连续VBV反馈/单帧反馈, 这些由 select_qp 在消费 planned_qp 时统一应用
//======================================================================
void ratecontrol_plan_qp_trajectory(ratecontrol_t* rc,
                                    const int* pic_types,
                                    const int* complexities,
                                    int count)
{
    if (count <= 0 || !pic_types || !complexities)
    {
        rc->planned_count = 0;
        rc->planned_idx = 0;
        return;
    }

    if (count > 16) count = 16;

    // 1. 计算窗口平均复杂度
    double sum_cplx = 0;
    for (int i = 0; i < count; i++)
        sum_cplx += (complexities[i] > 0) ? (double)complexities[i] : 1.0;
    rc->lookahead_avg_cplx = sum_cplx / count;

    // 2. 存储规划时刻的 rate_factor 快照 (供 select_qp 的 rf_delta 计算用)
    rc->planned_rf_snapshot = rc->rate_factor;

    // 3. 模拟 VBV 缓冲演进 (简化版: 仅预测式 VBV, 不含连续反馈)
    double sim_vbv_fill = rc->vbv_fill;

    // 4. 为每帧预测 QP (V9 rceq 模型)
    for (int i = 0; i < count; i++)
    {
        double cplx = (complexities[i] > 0) ? (double)complexities[i] : 1.0;

        // rceq 复杂度压缩
        double rceq = pow(cplx, 1.0 - rc->qcomp);

        // 帧类型倍率 (与 select_qp 一致)
        double rf = rc->rate_factor;
        if (pic_types[i] == AVS_PIC_TYPE_I)      rf *= rc->rf_factor_i;
        else if (pic_types[i] == AVS_PIC_TYPE_B) rf *= rc->rf_factor_b;

        // 存储 planned_rf (含帧类型倍率)
        rc->planned_rf[i] = rf;

        // rceq 模型预测 QP: qp = 6*(log2(rceq) - log2(rf))
        double model_qp = 6.0 * (log2(rceq) - log2(rf));

        // 预测式 VBV (使用模拟的 VBV 状态)
        if ((rc->rc_method == 0 || rc->rc_method == 1) && rc->vbv_max > 0 && cplx > 0)
        {
            double qscale = pow(2.0, model_qp / 6.0);
            double predicted = cplx / qscale;

            double margin = rc->vbv_max * rc->vbv_margin_ratio;
            double allowed = sim_vbv_fill + rc->bits_per_frame - margin;
            // V11: 与 select_qp 保持一致, allowed 下限改为 0.3x
            if (allowed < rc->bits_per_frame * 0.3)
                allowed = rc->bits_per_frame * 0.3;

            if (predicted > allowed && allowed > 1.0)
            {
                double max_qp = 6.0 * log2(cplx / allowed);
                if (max_qp > model_qp) model_qp = max_qp;
            }
        }

        // 仅 clip 到合法范围; 步长限制/连续VBV反馈/单帧反馈由 select_qp 统一应用
        int qp = (int)(model_qp + 0.5);
        qp = clip_qp(qp, rc->qp_min, rc->qp_max);
        rc->planned_qp[i] = qp;

        // 模拟 VBV 缓冲演进 (供后续帧的预测式 VBV 使用)
        if (rc->vbv_max > 0 && cplx > 0)
        {
            double qscale = pow(2.0, (double)qp / 6.0);
            double pred_bits = cplx / qscale;
            sim_vbv_fill -= pred_bits;
            sim_vbv_fill += rc->bits_per_frame;
            if (sim_vbv_fill < 0) sim_vbv_fill = 0;
            if (sim_vbv_fill > rc->vbv_max) sim_vbv_fill = rc->vbv_max;
        }
    }

    rc->planned_count = count;
    rc->planned_idx = 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
