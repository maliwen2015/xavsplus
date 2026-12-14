//======================================================================================================================
// rc_2pass.c - AVS+ 2-pass VBR 码率控制模块实现
//
// 核心算法:
//   Pass 1: 正常 VBR 编码, 记录每帧 (pic_type, complexity, bits, qp)
//   Pass 2: 全局 rate_factor 求解 + 逐帧 VBV 演进规划 QP
//
// Pass 2 rate_factor 求解:
//   R-Q 模型: bits_i ≈ cplx_i / qscale_i, qscale_i = rceq_i / rf
//   rceq_i = pow(cplx_i, 1-qcomp)  复杂度压缩
//   总 bits = sum(cplx_i * rf / rceq_i) = rf * sum(cplx_i / rceq_i)
//   => rf = target_total / sum(cplx_i / rceq_i)
//
// 帧类型倍率: I 帧 rf*0.5 (更高质量), B 帧 rf*1.5 (更低质量)
// VBV 约束: 预测式 VBV + 连续反馈 (与 ratecontrol.c V9 一致)
//======================================================================================================================
#include "rc_2pass.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

//======================================================================================================================
// 内部辅助: 限制 QP 到合法范围
//======================================================================
static int clip_qp(int qp, int qp_min, int qp_max)
{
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
// rc_2pass_init: 初始化 2-pass 上下文
//======================================================================
int rc_2pass_init(rc_2pass_t* rc2, const xavsplus_param* param,
                  double fps, double vbv_max)
{
    memset(rc2, 0, sizeof(rc_2pass_t));

    rc2->pass = param->pass;
    rc2->frame_count = 0;
    rc2->capacity = 0;
    rc2->records = NULL;

    // 模型参数 (与 ratecontrol.c V9 保持一致)
    rc2->qcomp = 0.6;
    rc2->rf_factor_i = 0.5;
    rc2->rf_factor_b = 1.5;
    rc2->planned_rf = 0.0;

    // VBV 参数
    rc2->vbv_max = vbv_max;
    rc2->vbv_fill = vbv_max * 0.5;
    rc2->vbv_margin_ratio = 0.1;
    rc2->bits_per_frame = (fps > 0 && param->bitrate > 0)
        ? (double)param->bitrate * 1000.0 / fps : 0.0;

    rc2->qp_min = param->qp_min > 0 ? param->qp_min : 5;
    rc2->qp_max = param->qp_max > 0 ? param->qp_max : 63;
    rc2->qp_step = param->qp_step > 0 ? param->qp_step : 6;
    rc2->last_qp = param->qp;

    return 0;
}

//======================================================================================================================
// rc_2pass_record_frame: Pass 1 记录一帧统计
//======================================================================
int rc_2pass_record_frame(rc_2pass_t* rc2, int pic_type,
                           int complexity, int bits, int qp)
{
    if (rc2->pass != 1)
        return 0;

    // 容量不足时扩展 (每次翻倍)
    if (rc2->frame_count >= rc2->capacity)
    {
        int new_cap = rc2->capacity > 0 ? rc2->capacity * 2 : 256;
        rc_2pass_record_t* new_rec = (rc_2pass_record_t*)realloc(
            rc2->records, new_cap * sizeof(rc_2pass_record_t));
        if (!new_rec)
            return -1;
        rc2->records = new_rec;
        rc2->capacity = new_cap;
    }

    rc2->records[rc2->frame_count].pic_type = pic_type;
    rc2->records[rc2->frame_count].complexity = complexity;
    rc2->records[rc2->frame_count].bits = bits;
    rc2->records[rc2->frame_count].qp = qp;
    rc2->frame_count++;
    return 0;
}

//======================================================================================================================
// rc_2pass_save_stats: Pass 1 保存统计到文件
//   文件格式: 文本, 每行一帧 "pic_type complexity bits qp"
//======================================================================
int rc_2pass_save_stats(const rc_2pass_t* rc2, const char* file_path)
{
    if (!rc2 || !file_path)
        return -1;

    FILE* fp = fopen(file_path, "w");
    if (!fp)
    {
        fprintf(stderr, "Error: cannot open stats file '%s' for writing\n", file_path);
        return -1;
    }

    // 头部: 帧数 + 关键参数 (供 pass2 校验)
    fprintf(fp, "# xavsplus 2pass stats\n");
    fprintf(fp, "# frames=%d\n", rc2->frame_count);

    for (int i = 0; i < rc2->frame_count; i++)
    {
        fprintf(fp, "%d %d %d %d\n",
                rc2->records[i].pic_type,
                rc2->records[i].complexity,
                rc2->records[i].bits,
                rc2->records[i].qp);
    }

    fclose(fp);
    return 0;
}

//======================================================================================================================
// rc_2pass_load_stats: Pass 2 从文件加载统计
//======================================================================
int rc_2pass_load_stats(rc_2pass_t* rc2, const char* file_path)
{
    if (!rc2 || !file_path)
        return -1;

    FILE* fp = fopen(file_path, "r");
    if (!fp)
    {
        fprintf(stderr, "Error: cannot open stats file '%s' for reading\n", file_path);
        return -1;
    }

    // 第一遍扫描: 统计帧数
    char line[256];
    int count = 0;
    while (fgets(line, sizeof(line), fp))
    {
        // 跳过注释行
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r')
            continue;
        count++;
    }

    if (count <= 0)
    {
        fprintf(stderr, "Error: stats file contains no frame records\n");
        fclose(fp);
        return -1;
    }

    // 分配数组
    rc2->records = (rc_2pass_record_t*)calloc(count, sizeof(rc_2pass_record_t));
    if (!rc2->records)
    {
        fclose(fp);
        return -1;
    }
    rc2->capacity = count;
    rc2->frame_count = 0;

    // 第二遍扫描: 读取数据
    rewind(fp);
    while (fgets(line, sizeof(line), fp) && rc2->frame_count < count)
    {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r')
            continue;

        int pic_type, complexity, bits, qp;
        if (sscanf(line, "%d %d %d %d", &pic_type, &complexity, &bits, &qp) == 4)
        {
            rc2->records[rc2->frame_count].pic_type = pic_type;
            rc2->records[rc2->frame_count].complexity = complexity;
            rc2->records[rc2->frame_count].bits = bits;
            rc2->records[rc2->frame_count].qp = qp;
            rc2->frame_count++;
        }
    }

    fclose(fp);

    if (rc2->frame_count == 0)
    {
        fprintf(stderr, "Error: no valid frame records in stats file\n");
        free(rc2->records);
        rc2->records = NULL;
        rc2->capacity = 0;
        return -1;
    }

    return 0;
}

//======================================================================================================================
// rc_2pass_plan: Pass 2 全局码率规划
//   1. 从 pass1 数据训练 R-Q 模型系数 rq_a
//   2. 求解全局 rate_factor 使总预测 bits = target_bits
//   3. 模拟 VBV 演进, 记录每帧规划 QP 到 records[i].qp (覆盖 pass1 值)
//
// R-Q 模型: bits_i = rq_a * cplx_i / qscale_i
//   qscale_i = rceq_i / (rf * type_factor_i)
//   => bits_i = rq_a * cplx_i * rf * type_factor_i / rceq_i
//   => total = rq_a * rf * sum(cplx_i * type_factor_i / rceq_i)
//   => rf = target / (rq_a * sum(cplx_i * type_factor_i / rceq_i))
//
// rq_a 训练 (从 pass1 实际数据):
//   log2(rq_a) = log2(bits_i) - log2(cplx_i) + qp_i/6
//======================================================================
int rc_2pass_plan(rc_2pass_t* rc2, double target_bits)
{
    if (!rc2 || rc2->frame_count <= 0)
        return -1;

    // === 1. 从 pass1 数据训练 rq_a ===
    // log2(rq_a) = log2(bits) - log2(cplx) + qp/6
    double sum_log2_rq_a = 0.0;
    int valid_count = 0;
    for (int i = 0; i < rc2->frame_count; i++)
    {
        if (rc2->records[i].complexity > 0 && rc2->records[i].bits > 0 && rc2->records[i].qp > 0)
        {
            double log2_rq_a = log2((double)rc2->records[i].bits)
                             - log2((double)rc2->records[i].complexity)
                             + (double)rc2->records[i].qp / 6.0;
            sum_log2_rq_a += log2_rq_a;
            valid_count++;
        }
    }
    double log2_rq_a = (valid_count > 0) ? sum_log2_rq_a / valid_count : 0.0;
    double rq_a = pow(2.0, log2_rq_a);

    // === 2. 求解全局 rate_factor ===
    // total = rq_a * rf * sum(cplx_i * type_factor_i / rceq_i)
    // => rf = target / (rq_a * sum(cplx_i * type_factor_i / rceq_i))
    double sum_weighted = 0.0;
    for (int i = 0; i < rc2->frame_count; i++)
    {
        double cplx = rc2->records[i].complexity > 0
            ? (double)rc2->records[i].complexity : 1.0;
        double rceq = pow(cplx, 1.0 - rc2->qcomp);

        double type_factor = 1.0;
        if (rc2->records[i].pic_type == AVS_PIC_TYPE_I)
            type_factor = rc2->rf_factor_i;
        else if (rc2->records[i].pic_type == AVS_PIC_TYPE_B)
            type_factor = rc2->rf_factor_b;

        sum_weighted += cplx * type_factor / rceq;
    }

    if (sum_weighted <= 0.0 || target_bits <= 0.0 || rq_a <= 0.0)
    {
        // 无法规划, 使用 pass1 的 qp
        fprintf(stderr, "2pass: warning - invalid target, falling back to pass1 QP\n");
        rc2->planned_rf = 0.0;  // 0 表示使用 pass1 qp
        rc2->frame_count = 0;   // 重置消费索引, 但保持 records
        return 0;
    }

    rc2->planned_rf = target_bits / (rq_a * sum_weighted);

    if (rc2->planned_rf <= 0.0)
    {
        fprintf(stderr, "2pass: warning - invalid planned_rf, falling back to pass1 QP\n");
        rc2->planned_rf = 0.0;
        rc2->frame_count = 0;
        return 0;
    }

    // === 2. 逐帧 VBV 演进 + QP 规划 ===
    // 将规划后的 QP 写回 records[i].qp (覆盖 pass1 值)
    double sim_vbv_fill = rc2->vbv_fill;
    int last_qp = rc2->last_qp;

    for (int i = 0; i < rc2->frame_count; i++)
    {
        double cplx = rc2->records[i].complexity > 0
            ? (double)rc2->records[i].complexity : 1.0;
        double rceq = pow(cplx, 1.0 - rc2->qcomp);

        double rf = rc2->planned_rf;
        if (rc2->records[i].pic_type == AVS_PIC_TYPE_I)
            rf *= rc2->rf_factor_i;
        else if (rc2->records[i].pic_type == AVS_PIC_TYPE_B)
            rf *= rc2->rf_factor_b;

        // qp = 6 * (log2(rceq) - log2(rf))
        double model_qp = 6.0 * (log2(rceq) - log2(rf));

        // 预测式 VBV (仅防溢出, 不做连续反馈)
        // 2-pass 的全局 rate_factor 已保证总码率, 连续反馈会破坏全局精度
        if (rc2->vbv_max > 0 && cplx > 0)
        {
            double qscale = pow(2.0, model_qp / 6.0);
            double predicted = cplx / qscale;

            double margin = rc2->vbv_max * rc2->vbv_margin_ratio;
            double allowed = sim_vbv_fill + rc2->bits_per_frame - margin;
            if (allowed < rc2->bits_per_frame * 0.3)
                allowed = rc2->bits_per_frame * 0.3;

            if (predicted > allowed && allowed > 1.0)
            {
                double max_qp = 6.0 * log2(cplx / allowed);
                if (max_qp > model_qp) model_qp = max_qp;
            }
        }

        int qp = (int)(model_qp + 0.5);

        // 帧间步长限制
        if (i > 0)
            qp = limit_qp_step(qp, last_qp, rc2->qp_step);

        qp = clip_qp(qp, rc2->qp_min, rc2->qp_max);
        rc2->records[i].qp = qp;
        last_qp = qp;

        // 模拟 VBV 缓冲演进
        if (rc2->vbv_max > 0 && cplx > 0)
        {
            double qscale = pow(2.0, (double)qp / 6.0);
            double pred_bits = cplx / qscale;
            sim_vbv_fill -= pred_bits;
            sim_vbv_fill += rc2->bits_per_frame;
            if (sim_vbv_fill < 0) sim_vbv_fill = 0;
            if (sim_vbv_fill > rc2->vbv_max) sim_vbv_fill = rc2->vbv_max;
        }
    }

    // 重置消费索引 (get_frame_qp 从 0 开始消费)
    rc2->frame_count = 0;
    // capacity 仍保存总帧数, 通过单独的 consumed 索引追踪
    // 为简化: 用 frame_count 作为消费索引, capacity 保存总数
    // plan 完成后 frame_count=0, 每次 get_frame_qp 递增
    return 0;
}

//======================================================================================================================
// rc_2pass_get_frame_qp: Pass 2 获取一帧规划 QP
//======================================================================
int rc_2pass_get_frame_qp(rc_2pass_t* rc2, int pic_type,
                           int complexity, int* out_qp)
{
    if (!rc2 || !out_qp)
        return -1;

    // 无规划数据 (pass1 qp 回退或 stats 耗尽)
    if (rc2->capacity <= 0 || rc2->frame_count >= rc2->capacity)
    {
        // 回退: 使用简单 rceq 模型
        double cplx = complexity > 0 ? (double)complexity : 1.0;
        double rceq = pow(cplx, 1.0 - rc2->qcomp);
        double rf = rc2->planned_rf > 0 ? rc2->planned_rf : pow(2.0, -28.0 / 6.0);
        if (pic_type == AVS_PIC_TYPE_I) rf *= rc2->rf_factor_i;
        else if (pic_type == AVS_PIC_TYPE_B) rf *= rc2->rf_factor_b;
        double model_qp = 6.0 * (log2(rceq) - log2(rf));
        int qp = (int)(model_qp + 0.5);
        qp = clip_qp(qp, rc2->qp_min, rc2->qp_max);
        *out_qp = qp;
        return 0;
    }

    // 使用规划 QP
    *out_qp = rc2->records[rc2->frame_count].qp;
    rc2->frame_count++;
    return 0;
}

//======================================================================================================================
// rc_2pass_close: 释放资源
//======================================================================
void rc_2pass_close(rc_2pass_t* rc2)
{
    if (!rc2)
        return;
    free(rc2->records);
    rc2->records = NULL;
    rc2->capacity = 0;
    rc2->frame_count = 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
