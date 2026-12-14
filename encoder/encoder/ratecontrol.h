//======================================================================================================================
// ratecontrol.h - AVS+ 码率控制模块
//
// 支持三种码率控制模式:
//   1. CQP (恒定 QP): 固定量化参数, 无码率控制
//   2. CBR (恒定码率): 基于目标码率和复杂度的 QP 调整
//   3. VBR (可变码率): 基于目标码率和 VBV 缓冲的 QP 调整
//
// 参照 x264 的 ratecontrol.c 模块设计 (简化版)
//======================================================================================================================
#ifndef XAVSPLUS_RATECONTROL_H
#define XAVSPLUS_RATECONTROL_H

#include "xavsplus_internal.h"
#include "common/threading.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 码率控制上下文
//======================================================================================================================
typedef struct
{
    // 配置参数
    int      rc_method;         // 0=CBR, 1=VBR, 2=CQP, 3=CRF
    int      target_bitrate;   // 目标码率 (kbps)
    int      max_bitrate;      // 最大码率 (kbps)
    int      vbv_buffer_size;  // VBV 缓冲大小 (kbps)
    int      qp_min;           // 最小 QP
    int      qp_max;           // 最大 QP
    int      qp_step;          // 相邻帧间最大 QP 步长
    int      base_qp;          // 基准 QP (CQP 模式或初始值)
    int      keyint;           // GOP 大小
    int      crf;              // CRF 值 (0-51, 仅 rc_method=3 时使用)
    int      crf_max;          // CRF+VBV: QP 上限 (0=禁用纯CRF, >0 启用VBV约束并限制QP)

    // 帧率相关
    double   fps;              // 帧率

    // CBR/VBR 状态
    double   bits_per_frame;   // 每帧目标位数
    double   bits_remaining;   // 剩余可用位数 (VBR)
    int64_t  total_bits;       // 已编码总位数
    int      frame_count;      // 已编码帧数

    // VBV 状态
    double   vbv_fill;         // VBV 缓冲当前填充量 (bits)
    double   vbv_max;          // VBV 缓冲最大值 (bits)

    // 上一帧信息
    int      last_qp;          // 上一帧 QP
    int      last_pic_type;    // 上一帧类型 (0=I, 1=P, 2=B)
    double   last_bits;        // 上一帧实际位数

    // 复杂度估计
    double   avg_complexity;   // 平均复杂度 (用于 QP 预测)

    // R-Q 模型 (改进2)
    double   cur_complexity;   // 当前帧复杂度 (select_qp 存储, update 训练用)
    double   log2_rq_a_i;      // I 帧模型系数 log2(rq_a), <0=未训练
    double   log2_rq_a_pb;     // P/B 帧模型系数 log2(rq_a), <0=未训练
    int      rq_count;         // 模型更新次数 (控制学习率衰减)

    // V9: rate_factor 自适应 (x264 风格全局码率因子)
    double   rate_factor;        // 全局码率因子 (累积偏差驱动)
    double   rate_factor_init;   // 初始 rate_factor (基准, 用于 reset)

    // RC 驱动量化偏置 (Step 3: QP→码率响应弱时的补充手段)
    //   码率超支时降低偏置 (<16) 增强量化置零; 分析决策不受影响
    int      cur_bias;           // 帧间偏置 (QZ_BIAS_ROUND=16 或更低, CBR/VBR 动态调整)
    int      cur_bias_intra;     // 帧内偏置 (默认 round, 严重超支时才压低)

    // CBR 紧急分级 (码率硬约束下的最后手段, 仅 CBR/VBR):
    //   0=正常; 1=P 帧残差跳过 (mode/MV 语法照常, CBP 强制 0);
    //   2=整帧 P_Skip 化 (跳过 ME, 全部宏块走 Skip 语法)
    //   分级让画质渐进劣化, 滞后阈值防振荡; Skip 化打破参考漂移恶性循环
    int      emergency_level;

    // QP 地板连击: 连续以 qp_max 编码的帧数 (QP 通道耗尽检测)。
    // 内容码率下限高于目标时 QP 升到顶仍超支, 此时 L2 是唯一剩余
    // 收缩手段, 以此为门控允许在低超支 (over>1.05) 下升级 L2,
    // 避免无条件降 L2 阈值误伤可收敛内容 (历史教训: PSNR -4.6dB)
    int      qp_floor_streak;

    // V9: 预测式 VBV + 连续 VBV 反馈
    double   vbv_strength;       // VBV 连续反馈强度 (CBR=6.0, VBR=3.0)
    double   vbv_margin_ratio;   // VBV 安全余量比例 (默认 0.1)

    // V9: rceq 复杂度压缩
    double   qcomp;              // 复杂度压缩因子 (默认 0.6)
    double   rf_factor_i;        // I 帧 rate_factor 倍率 (默认 0.5, 更低→更高质量)
    double   rf_factor_b;        // B 帧 rate_factor 倍率 (默认 1.5, 更高→更低质量)

    // MB 级 VBV 状态 (改进3)
    int      mb_vbv_enable;          // 1=启用, 0=禁用
    int      mb_vbv_mb_count;        // 帧 MB 总数
    int      mb_vbv_mb_done;         // 已编码 MB 数 (统计用)
    int      mb_vbv_frame_target;    // 帧目标 bits (整型)
    int      mb_vbv_frame_qp;        // 帧级初始 QP
    int      mb_vbv_qp_range;        // MB 级 QP 允许偏移范围 (默认3)
    xavsplus_atomic_t mb_vbv_frame_bits;  // 帧已用 bits (原子操作)

    // QP 轨迹规划 (改进1)
    int      planned_qp[16];         // 计划 QP 数组 (按编码顺序)
    double   planned_rf[16];         // 计划时的 rate_factor 快照 (含帧类型倍率)
    int      planned_count;          // 计划帧数
    int      planned_idx;            // 当前消费索引
    double   lookahead_avg_cplx;     // look-ahead 窗口平均复杂度
    double   planned_rf_snapshot;    // 规划时的 rate_factor (用于偏差计算)

    // V10: 滑动窗口短期码率检查
    int      short_term_bits[32];    // 最近 N 帧的 bits (环形缓冲)
    int      short_term_idx;         // 环形缓冲索引
    int      short_term_count;       // 已记录帧数
    int      short_term_window;      // 窗口大小 (默认 30)
} ratecontrol_t;

//======================================================================================================================
// 初始化码率控制上下文
//   rc    : 码率控制上下文
//   param : 编码参数
// 返回: 0=成功, 非 0=错误
int ratecontrol_init(ratecontrol_t* rc, const xavsplus_param* param);

//======================================================================================================================
// 为一帧选择 QP
//   rc       : 码率控制上下文
//   pic_type : 图像类型 (0=I, 1=P, 2=B)
//   frame_complexity : 帧复杂度估计 (如平均 SATD, 0 表示无预分析)
// 返回: 选择的 QP (0~63)
int ratecontrol_select_qp(ratecontrol_t* rc, int pic_type, int frame_complexity);

//======================================================================================================================
// 更新码率控制状态 (一帧编码完成后调用)
//   rc       : 码率控制上下文
//   pic_type : 图像类型
//   bits     : 实际编码位数
//   qp       : 实际使用的 QP
void ratecontrol_update(ratecontrol_t* rc, int pic_type, int bits, int qp);

//======================================================================================================================
// 重置码率控制状态 (新序列开始时调用)
void ratecontrol_reset(ratecontrol_t* rc);

//======================================================================================================================
// 释放码率控制资源
void ratecontrol_close(ratecontrol_t* rc);

//======================================================================================================================
// MB 级 VBV: 帧编码开始时初始化 (改进3)
//   rc            : 码率控制上下文
//   frame_qp      : 帧级 QP (ratecontrol_select_qp 的返回值)
//   mb_count      : 帧 MB 总数
//   frame_target  : 帧目标 bits (double, 内部转 int 存储)
void ratecontrol_mb_vbv_init(ratecontrol_t* rc, int frame_qp,
                             int mb_count, double frame_target);

//======================================================================================================================
// MB 级 VBV: 编码前计算建议 QP (改进3)
//   rc        : 码率控制上下文
//   mb_x      : 当前 MB 列号
//   mb_y      : 当前 MB 行号 (场编码第二场需加场偏移)
//   mb_width  : 图像 MB 列数
//   mb_height : 图像 MB 行数
//   cur_qp    : 当前累积 QP (来自上一个 MB)
// 返回: 建议 QP (可直接设为 mb->qp)
int ratecontrol_mb_vbv_adjust(ratecontrol_t* rc, int mb_x, int mb_y,
                              int mb_width, int mb_height, int cur_qp);

//======================================================================================================================
// MB 级 VBV: 编码后更新已用 bits (改进3)
//   rc       : 码率控制上下文
//   mb_bits  : 该 MB 编码消耗的 bits
//   cbp      : 该 MB 的 CBP (0 表示无法写 qp_delta)
void ratecontrol_mb_vbv_update(ratecontrol_t* rc, int mb_bits, int cbp);

//======================================================================================================================
// 规划 QP 轨迹 (基于 look-ahead 窗口的复杂度分布, 改进1)
//   rc           : 码率控制上下文
//   pic_types    : 帧类型数组 [0]=当前帧, [1..count-1]=未来帧
//   complexities : 复杂度数组 (与 pic_types 对应)
//   count        : 帧数 (look-ahead 窗口大小)
void ratecontrol_plan_qp_trajectory(ratecontrol_t* rc,
                                    const int* pic_types,
                                    const int* complexities,
                                    int count);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_RATECONTROL_H