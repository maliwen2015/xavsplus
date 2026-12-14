//======================================================================================================================
// mc.h - AVS+ 运动估计与运动补偿模块
//
// 运动补偿插值滤波器 (GB/T 20090.16-2016 第 9.9.2 节):
//   亮度:
//     1/2 样本: 4 抽头滤波器 F1(-1, 5, 5, -1), 输出 = (sum + 4) >> 3
//     1/4 样本: 5 抽头滤波器 F2(-1, -2, 96, 42, -7), 输出 = (sum + 64) >> 7
//     1/4 样本 (1/2 中间值): 输出 = (sum + 32) >> 6 (用于 j 位置)
//     1/4 样本 (基于 1/2 中间值): 输出 = (sum + 512) >> 10
//   色度:
//     双线性插值: (8-dx)*(8-dy)*A + dx*(8-dy)*B + (8-dx)*dy*C + dx*dy*D, >> 6
//   基本单位: 亮度 MV = 1/4 像素, 色度 MV = 1/8 像素
//======================================================================================================================
#ifndef XAVSPLUS_MC_H
#define XAVSPLUS_MC_H

#include <stdint.h>
#include "xavsplus_internal.h"

// 边界扩展 padding 像素数 (覆盖所有滤波器抽头 + 运动搜索候选的读取范围)
// 注 1: 1/2 像素垂直滤波 (mc_luma_hXv2) 对 16x16 块向上向下各读约 20 行,
//       1/4 像素水平滤波需前后各 2~3 像素。
// 注 2: ME/RDO 会评估 MV 超出图像边界的候选 (帧级 MV 可指向图像外),
//       这些候选的 MC 读取会落到 padding 区域; 若 padding 不足会读到缓冲区之外。
//       原值 24 在帧级并行 (每帧自持 pad, 尾部可能落在未提交页) 下会触发越界访问,
//       取 64 覆盖全部候选读取范围 (仅增加少量内存, 不改变码流: 边界复制值恒定)。
#define MC_PAD 64

//======================================================================================================================
// 参考帧边界扩展: 将参考帧复制到带 padding 的缓冲区, 边缘像素向外复制
//   ref            : 输入参考帧
//   dst_pad        : 输出 3 个平面的指针 (调用者预分配, 尺寸见下方)
//   dst_stride     : 输出每个平面的行步长
// 缓冲区尺寸要求:
//   luma:  (width + 2*MC_PAD) x (height + 2*MC_PAD), stride = width + 2*MC_PAD
//   chroma:(width/2 + 2*MC_PAD) x (height/2 + 2*MC_PAD), stride = width/2 + 2*MC_PAD
// 像素 (x, y) 在 dst_pad 中的位置: (x + MC_PAD, y + MC_PAD) * stride + (x + MC_PAD)
void mc_extend_border(const enc_frame* ref,
                      uint8_t* dst_pad[3], int dst_stride[3]);

// 场编码参考场边界扩展: 从隔行帧中提取指定场到 padded 缓冲区
//   ref          : 输入参考帧 (隔行存储的完整帧)
//   field_parity : 0=顶场, 1=底场
//   dst_pad      : 输出 3 个平面的指针 (场尺寸缓冲区)
//   dst_stride   : 输出每个平面的行步长
// 缓冲区尺寸要求:
//   luma:  (width + 2*MC_PAD) x (height/2 + 2*MC_PAD)
//   chroma:(width/2 + 2*MC_PAD) x (height/4 + 2*MC_PAD) for 4:2:0
void mc_extend_border_field(const enc_frame* ref, int field_parity,
                            uint8_t* dst_pad[3], int dst_stride[3]);

//======================================================================================================================
// 运动补偿 - 亮度块
//   dst        : 输出预测样本 (w x h)
//   dst_stride : 输出行步长
//   src        : 参考帧数据 (已对齐到整数像素位置)
//   src_stride : 参考帧行步长
//   mx         : 亮度 MV 水平分量 (1/4 像素单位, 即 &3 得到分数部分)
//   my         : 亮度 MV 垂直分量 (1/4 像素单位)
//   w          : 块宽度 (8 或 16)
//   h          : 块高度 (8 或 16)
// 注: src 指向 (mx>>2, my>>2) 位置的整数像素, 函数内部按 (mx&3, my&3) 选择滤波器
void mc_luma(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
             int mx, int my, int w, int h);

//======================================================================================================================
// 运动补偿 - 色度块
//   dst        : 输出预测样本 (w x h)
//   dst_stride : 输出行步长
//   src        : 参考帧色度数据 (已对齐到整数像素位置)
//   src_stride : 参考帧行步长
//   mx         : 色度 MV 水平分量 (1/8 像素单位)
//   my         : 色度 MV 垂直分量 (1/8 像素单位)
//   w          : 块宽度 (4 或 8)
//   h          : 块高度 (4 或 8)
void mc_chroma(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
               int mx, int my, int w, int h);

//======================================================================================================================
// 像素块拷贝 (整数像素 MV)
//   dst, src 均为 w x h 的像素块
void mc_copy(uint8_t* dst, int dst_stride, const uint8_t* src, int src_stride,
             int w, int h);

//======================================================================================================================
// 安全运动补偿 (带边缘扩展, 与解码器 get_ref_data + MC_extend 语义一致)
// 当参考位置超出 padded 缓冲区有效范围时, 用最近边缘像素填充 (而非裁剪位置),
// 确保编解码器对越界 MV 产生相同的预测值。
//
// 参数:
//   dst        : 输出预测样本 (w x h)
//   dst_stride : 输出行步长
//   ref_pad    : padded 参考缓冲区 (图像在偏移 MC_PAD 处)
//   ref_stride : padded 缓冲区行步长
//   int_x      : 整数像素位置 (图像坐标, 可超出 [0, pic_w-1])
//   int_y      : 整数像素位置 (图像坐标, 可超出 [0, pic_h-1])
//   mvx, mvy   : 完整 MV 值 (luma: 1/4-pel, chroma: 1/8-pel)
//   pic_w, pic_h: 图像尺寸 (不含 padding)
//   w, h       : 块尺寸
void mc_luma_safe(uint8_t* dst, int dst_stride,
                  const uint8_t* ref_pad, int ref_stride,
                  int int_x, int int_y, int mvx, int mvy,
                  int pic_w, int pic_h, int w, int h);

void mc_chroma_safe(uint8_t* dst, int dst_stride,
                    const uint8_t* ref_pad, int ref_stride,
                    int int_x, int int_y, int cmvx, int cmvy,
                    int pic_w, int pic_h, int w, int h);

//======================================================================================================================
// 误差度量函数 (用于运动估计)
//   返回: 绝对差值和 (SAD)
int sad_8x8(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
int sad_16x16(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
int sad_generic(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride,
                int w, int h);

// SATD (Hadamard 变换后绝对值和, 精度更高但计算量更大)
int satd_8x8(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);
int satd_16x16(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride);

//======================================================================================================================
// 运动估计 - 整数像素搜索
//   src        : 当前块 (待编码帧的像素)
//   src_stride : 当前块行步长
//   ref        : 参考帧
//   ref_stride : 参考帧行步长
//   mb_x       : 当前宏块 x (像素坐标)
//   mb_y       : 当前宏块 y (像素坐标)
//   w, h       : 块尺寸
//   search_range : 搜索范围 (整数像素, 单边)
//   out_mx     : 输出最佳 MV x (1/4 像素单位)
//   out_my     : 输出最佳 MV y (1/4 像素单位)
//   out_cost   : 输出最佳 SAD 代价
//   pic_w, pic_h : 参考帧图像尺寸 (用于边界限制)
// 返回: 最佳整数 MV (1/4 像素单位, 即 *4)
void motion_search_integer(const uint8_t* src, int src_stride,
                           const uint8_t* ref, int ref_stride,
                           int mb_x, int mb_y, int w, int h,
                           int search_range,
                           int pic_w, int pic_h,
                           int pred_mx, int pred_my,
                           int* out_mx, int* out_my, int* out_cost);

//======================================================================================================================
// 运动估计 - 扩展接口 (根据 me_method 分发)
//   me_method: 0=DIA(菱形), 1=HEX(六边形), 2=UMH(非对称多级六边形)
//   pred_mx, pred_my: MVP 预测运动矢量 (1/4 像素单位), 搜索从此整数位置开始
//   其余参数与 motion_search_integer 一致
//======================================================================================================================
void motion_search_integer_ex(const uint8_t* src, int src_stride,
                              const uint8_t* ref, int ref_stride,
                              int mb_x, int mb_y, int w, int h,
                              int search_range, int me_method,
                              int pic_w, int pic_h,
                              int pred_mx, int pred_my,
                              int* out_mx, int* out_my, int* out_cost);

//======================================================================================================================
// 运动估计 - 分数像素细化 (1/2 像素 + 1/4 像素)
//   在整数搜索结果基础上, 围绕最佳整数位置进行半像素和四分之一像素搜索
//   输入: *in_mx, *in_my 为整数搜索结果 (1/4 像素单位, 必为 4 的倍数)
//   输出: *in_mx, *in_my 更新为最佳分数 MV
//   ref, ref_stride, pic_w, pic_h: 参考帧信息
//   src, src_stride, mb_x, mb_y, w, h: 当前块信息
//   hp: 整帧 hpel 平面组 (mc_hpel_get 取得; i16==NULL 时走逐块插值路径)
void motion_search_fractional(const uint8_t* src, int src_stride,
                              const uint8_t* ref, int ref_stride,
                              int mb_x, int mb_y, int w, int h,
                              int pic_w, int pic_h,
                              hpel_planes_t hp,
                              int* in_mx, int* in_my, int* in_cost);

//======================================================================================================================
// 整帧半像素插值平面组 (x264 式速度优化, hpel_planes_t 定义于 xavsplus_internal.h)
//   平面存储未 clip 的 int16 中间值 (1/4 位置公式依赖未 clip 中间值, clip 后无法位精确还原)
//   PH[x][y] = F1(S(x-1,y), S(x,y), S(x+1,y), S(x+2,y))        — (x-0.5, y) 位置
//   PV[x][y] = F1(S(x,y-1), S(x,y), S(x,y+1), S(x,y+2))        — (x, y-0.5) 位置
//   PD[x][y] = F1(PH[x][y-1], PH[x][y], PH[x][y+1], PH[x][y+2]) — (x-0.5, y-0.5) 位置
//   另有 clip 后 u8 平面 PH8/PV8/PD8 (各 1/2 位置最终预测值):
//     PH8 = clip_u8((PH+4)>>3), PV8 = clip_u8((PV+4)>>3), PD8 = clip_u8((PD+32)>>6)
//   计算范围: PH/PV/PD 的 x ∈ [0,w], y ∈ [0,h]; PH 额外 y ∈ [-2,h+2] (PD 垂直滤波需要)
//   该范围覆盖分数像素搜索的全部平面访问 (候选边界检查保证整数位置 ∈ [2, pic-w-2])
//======================================================================================================================
// 平面计算
//   pad, pad_stride : mc_extend_border 后的参考亮度 padded 平面
//   w, h            : 图像尺寸
//   hp[3], hp8[3]   : 输出 PH/PV/PD (int16) 与 PH8/PV8/PD8 (u8) 平面 (frame_alloc_hpel 分配)
//   hp_stride       : 输出平面行步长 (= w + 2*MC_PAD)
void frame_hpel_compute(const uint8_t* pad, int pad_stride, int w, int h,
                        int16_t* hp[3], uint8_t* hp8[3], int hp_stride);

// 确保参考帧的整帧 hpel 平面已计算 (已就绪则跳过; 分配失败时 hpel[0] 保持 NULL)
//   ref       : 参考帧 (整帧编码参考)
//   pad_luma  : 该参考帧 mc_extend_border 后的亮度 padded 平面
//   pad_stride: 该 padded 平面行步长
void mc_hpel_prepare(enc_frame* ref, const uint8_t* pad_luma, int pad_stride);

//======================================================================================================================
// 参考帧准备的行区间切片 (WPP 多线程并行构建 pad/hpel 用)
//   stage 0/1/2: Y/U/V 平面边界扩展, y 为输出行 [-MC_PAD, pad_h + MC_PAD)
//   stage 3    : hpel 缓冲清零, y 为 hpel 缓冲行 [0, h + 2*MC_PAD)
//   stage 4/5/6: hpel 的 PH / PV / PD 行 (stage 6 依赖 stage 4 已完成)
//   各 stage 内不同行区间可安全并发 (互不重叠)
//======================================================================
void mc_ref_prep_rows(enc_frame* ref, int stage, int y0, int y1);

// hpel 缓冲中不会被 PH/PV/PD 覆写的边界单元清零 (等价于整缓冲 memset)
void mc_hpel_border_clear(enc_frame* ref);

// 行区间 hpel 计算 (stage: 0=PH, 1=PV, 2=PD)
void frame_hpel_compute_rows(const uint8_t* pad, int pad_stride, int w,
                             int16_t* hp[3], uint8_t* hp8[3], int hp_stride,
                             int stage, int y0, int y1);

// 获取参考帧的 hpel 平面组 (未就绪/分配失败时 i16==NULL, 分数搜索回退逐块插值路径)
static inline hpel_planes_t mc_hpel_get(const enc_frame* ref)
{
    hpel_planes_t hp = { NULL, NULL, 0 };
    if (ref && ref->hpel_ready && ref->hpel[0] && ref->hpel8[0])
    {
        hp.i16 = (const int16_t* const*)ref->hpel;
        hp.u8 = (const uint8_t* const*)ref->hpel8;
        hp.stride = ref->hpel_stride;
    }
    return hp;
}

// 亚像素细化级别 (0=无, 1=1/2像素, 2=1/2+1/4像素), 由编码器从 param 同步
extern int g_mc_subme;

// 1/4 早停开关 (0=关/默认, 1=开): 1/2 增益小于阈值时跳过 1/4 细化
extern int g_mc_qpel_early_skip;

// 当前宏块 QP (用于 1/4 早停阈值随 QP 缩放), 由 analyse 层在每个分区搜索前设置
void mc_set_me_qp(int qp);

//======================================================================================================================
// 运动矢量预测 (MVP) - 标准第 9.4.6.2 节
//   输入相邻块 A(左), B(上), C(右上), D(左上) 的 MV 和参考帧距离
//   输出当前块 E 的预测 MV
//   mv_a, mv_b, mv_c, mv_d : 相邻块 MV (1/4 像素单位), 若不可用则填 0
//   bd_a, bd_b, bd_c, bd_d : 相邻块 BlockDistance, 不可用时为 1
//   ref_a, ref_b, ref_c, ref_d : 相邻块参考索引, 不可用时为 -1
//   bd_e : 当前块 BlockDistance
//   ref_e : 当前块参考索引
//   mb_type : 宏块类型 (用于 16x8/8x16 分区预测逻辑)
//   partition : 分区索引 (0=左/上, 1=右/下)
mv_t predict_mv(const mv_t* mv_a, const mv_t* mv_b, const mv_t* mv_c, const mv_t* mv_d,
                 int bd_a, int bd_b, int bd_c, int bd_d,
                 int ref_a, int ref_b, int ref_c, int ref_d,
                 int bd_e, int ref_e, int mb_type, int partition);

#endif // XAVSPLUS_MC_H