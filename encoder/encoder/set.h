//======================================================================================================================
// set.h - AVS+ 头信息写入模块
//
// 负责将序列头、图像头、条带头写入位流 (GB/T 20090.16-2016 第 7 节)
// 与解码器 parse_seq_header / parse_pic_header_I / parse_pic_header_PB 形成逆过程
//======================================================================================================================
#ifndef XAVSPLUS_SET_H
#define XAVSPLUS_SET_H

#include "xavsplus_internal.h"
#include "common/bitstream.h"

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 写入序列头 (sequence_header)
// 标准 7.1.2 节, 起始码 0x000001B3
//   bw   : 位流写入器
//   seq  : 序列头参数
// 返回: 0=成功, 非 0=错误
int set_write_sequence_header(bits_writer* bw, const avs_seq_hdr* seq);

//======================================================================================================================
// 写入 I 图像头 (picture_header_I)
// 标准 7.1.3.1 节, 起始码 0x000001B3
//   bw   : 位流写入器
//   hdr  : 图像头参数
//   seq  : 序列头 (用于判断 profile 等)
// 返回: 0=成功, 非 0=错误
int set_write_picture_header_i(bits_writer* bw, const avs_pic_hdr* hdr, const avs_seq_hdr* seq);

//======================================================================================================================
// 写入 P/B 图像头 (picture_header_PB)
// 标准 7.1.3.2 节, 起始码 0x000001B6
//   bw   : 位流写入器
//   hdr  : 图像头参数
//   seq  : 序列头
// 返回: 0=成功, 非 0=错误
int set_write_picture_header_pb(bits_writer* bw, const avs_pic_hdr* hdr, const avs_seq_hdr* seq);

//======================================================================================================================
// 写入条带头 (slice_header)
// 标准 7.1.4 节, 起始码 0x000001XX (XX = 宏块行号, 0x00~0xAF)
//   bw           : 位流写入器
//   slice_mb_y    : 条带起始宏块行号
//   pic_hdr       : 图像头 (用于判断 fixed_pic_qp 等)
//   is_pb         : 1=P/B 帧 (写 slice_weight_flag), 0=I 帧
//   slice_weight_flag : 加权预测标志 (仅 P/B)
//   cur_qp        : 初始 QP (仅 !fixed_pic_qp 时写入)
//   b_fixed_qp    : 是否固定 QP (仅 !fixed_pic_qp 时写入)
//   enc           : 编码器上下文 (非 NULL 且 is_pb && slice_weight_flag 时写入权重参数)
//                   类型为 void* 以避免头文件循环依赖, set.c 内部转为 encoder_ctx*
// 返回: 0=成功, 非 0=错误
int set_write_slice_header(bits_writer* bw, int slice_mb_y,
                           const avs_pic_hdr* pic_hdr, int is_pb,
                           int slice_weight_flag, int cur_qp, int b_fixed_qp,
                           const void* enc);

//======================================================================================================================
// 写入序列结束码 (sequence_end)
// 起始码 0x000001B1
void set_write_sequence_end(bits_writer* bw);

//======================================================================================================================
// 将帧率 (num/den) 映射到 AVS frame_rate_code
//   frame_rate_num / frame_rate_den: 帧率分子分母
// 返回: frame_rate_code (1~8), 匹配失败回退到 3 (25fps)
uint8_t xavsplus_frame_rate_to_code(int frame_rate_num, int frame_rate_den);

//======================================================================================================================
// 从编码参数填充序列头结构
//   seq   : 输出序列头
//   param : 编码参数
void set_init_seq_header(avs_seq_hdr* seq, const xavsplus_param* param);

//======================================================================================================================
// 从编码参数填充图像头结构
//   hdr     : 输出图像头
//   seq     : 序列头
//   param   : 编码参数
//   pic_type: 图像类型 (0=I, 1=P, 2=B)
//   pic_qp  : 图像 QP
void set_init_pic_header(avs_pic_hdr* hdr, const avs_seq_hdr* seq,
                         const xavsplus_param* param, int pic_type, int pic_qp);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_SET_H