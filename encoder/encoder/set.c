//======================================================================================================================
// set.c - AVS+ 头信息写入模块实现
//
// 严格遵循 GB/T 20090.16-2016 第 7 节的语法, 与解码器 parse_* 函数形成逆过程
//======================================================================================================================
#include "set.h"
#include "encoder_internal.h"
#include <assert.h>

//======================================================================================================================
// xavsplus_frame_rate_to_code: 将帧率 (num/den) 映射到 AVS frame_rate_code
// AVS-P2 frame_rate_code 标准表 (与解码器 s_FrameRates 对应):
//   0: forbidden, 1: 24000/1001(23.976), 2: 24, 3: 25, 4: 30000/1001(29.97),
//   5: 30, 6: 50, 7: 60000/1001(59.94), 8: 60, 9~15: reserved
// 匹配失败时回退到 code 3 (25fps), 保证 demuxer/播放器能正确推断帧率
//======================================================================================================================
uint8_t xavsplus_frame_rate_to_code(int frame_rate_num, int frame_rate_den)
{
    // 标准 (num, den) 对应表
    static const struct { int num, den; uint8_t code; } table[] =
    {
        { 24000, 1001, 1 },
        { 24,    1,    2 },
        { 25,    1,    3 },
        { 30000, 1001, 4 },
        { 30,    1,    5 },
        { 50,    1,    6 },
        { 60000, 1001, 7 },
        { 60,    1,    8 },
    };
    for (int i = 0; i < (int)(sizeof(table) / sizeof(table[0])); i++)
    {
        if (frame_rate_num == table[i].num && frame_rate_den == table[i].den)
            return table[i].code;
    }
    // 非标准帧率: 回退到 25fps
    return 3;
}

//======================================================================================================================
// set_write_sequence_header: 写入序列头
// 标准 7.1.2 节, 起始码 0x000001B0
//======================================================================================================================
int set_write_sequence_header(bits_writer* bw, const avs_seq_hdr* seq)
{
    // 起始码
    bits_writer_write_start_code(bw, SC_SEQ_START);   // 0x000001B0

    // profile_id (8 bits)
    bits_writer_write_u(bw, seq->profile, 8);
    // level_id (8 bits)
    bits_writer_write_u(bw, seq->level, 8);

    // progressive_sequence (1 bit)
    bits_writer_write_u(bw, seq->progressive_seq, 1);

    // horizontal_size (14 bits)
    bits_writer_write_u(bw, seq->width, 14);
    // vertical_size (14 bits)
    bits_writer_write_u(bw, seq->height, 14);

    // chroma_format (2 bits)
    bits_writer_write_u(bw, seq->chroma_format, 2);
    // sample_precision (3 bits)
    bits_writer_write_u(bw, seq->sample_precision, 3);

    // aspect_ratio (4 bits)
    bits_writer_write_u(bw, seq->aspect_ratio, 4);
    // frame_rate_code (4 bits)
    bits_writer_write_u(bw, seq->frame_rate_code, 4);

    // bit_rate: 30 位 (低 18 位 + marker + 高 12 位)
    uint32_t bitrate = seq->bitrate;
    bits_writer_write_u(bw, bitrate & 0x3FFFF, 18);   // bit_rate_lower
    bits_writer_write_marker(bw);                      // marker_bit
    bits_writer_write_u(bw, (bitrate >> 18) & 0xFFF, 12);  // bit_rate_upper

    // low_delay (1 bit)
    bits_writer_write_u(bw, seq->low_delay, 1);
    bits_writer_write_marker(bw);                      // marker_bit

    // bbv_buffer_size (18 bits)
    bits_writer_write_u(bw, seq->bbv_buffer_size & 0x3FFFF, 18);

    return 0;
}

//======================================================================================================================
// set_write_picture_header_i: 写入 I 图像头
// 标准 7.1.3.1 节, 起始码 0x000001B3
//======================================================================================================================
int set_write_picture_header_i(bits_writer* bw, const avs_pic_hdr* hdr, const avs_seq_hdr* seq)
{
    // 起始码
    bits_writer_write_start_code(bw, SC_I_PICTURE);   // 0x000001B3

    // bbv_delay (16 bits)
    bits_writer_write_u(bw, hdr->bbv_delay & 0xFFFF, 16);

    // AVS+ 广播档: bbv_delay 扩展为 23 位
    if (seq->profile == AVS_PROFILE_BROADCASTING)
    {
        bits_writer_write_marker(bw);
        bits_writer_write_u(bw, (hdr->bbv_delay >> 16) & 0x7F, 7);
    }

    // time_code_flag (1 bit)
    bits_writer_write_u(bw, hdr->time_code_flag, 1);
    if (hdr->time_code_flag)
    {
        // time_code (24 bits)
        bits_writer_write_u(bw, hdr->time_code & 0xFFFFFF, 24);
    }

    bits_writer_write_marker(bw);   // marker_bit

    // pic_distance (8 bits)
    bits_writer_write_u(bw, hdr->pic_distance, 8);

    // bbv_check_times (仅 low_delay 时写入)
    if (seq->low_delay)
        bits_writer_write_ue(bw, hdr->bbv_check_times);

    // progressive_frame (1 bit)
    bits_writer_write_u(bw, hdr->progressive_frame, 1);

    // picture_structure
    if (hdr->progressive_frame == 0)
    {
        bits_writer_write_u(bw, hdr->picture_structure, 1);
    }

    // top_field_first (1 bit)
    bits_writer_write_u(bw, hdr->top_field_first, 1);
    // repeat_first_field (1 bit)
    bits_writer_write_u(bw, hdr->repeat_first_field, 1);

    // fixed_pic_qp (1 bit)
    bits_writer_write_u(bw, hdr->fixed_pic_qp, 1);
    // pic_qp (6 bits)
    bits_writer_write_u(bw, hdr->pic_qp & 0x3F, 6);

    // I 帧不写 pic_ref_flag, no_fwd_ref_flag, pb_field_enhanced_flag

    // skip_mode_flag (仅非逐行且 picture_structure==0 时写入)
    if (hdr->progressive_frame == 0 && hdr->picture_structure == 0)
        bits_writer_write_u(bw, hdr->skip_mode_flag, 1);

    // reserved_bits (4 bits)
    bits_writer_write_r(bw, 4);

    // 环路滤波
    bits_writer_write_u(bw, hdr->loop_filter_disable, 1);
    if (hdr->loop_filter_disable == 0)
    {
        bits_writer_write_u(bw, hdr->loop_filter_param_flag, 1);
        if (hdr->loop_filter_param_flag)
        {
            bits_writer_write_se(bw, hdr->alpha_c_offset);
            bits_writer_write_se(bw, hdr->beta_offset);
        }
    }

    // AVS+ 广播档扩展
    if (seq->profile == AVS_PROFILE_BROADCASTING)
    {
        // weight_quant_flag (1 bit)
        bits_writer_write_u(bw, hdr->weight_quant_flag, 1);
        if (hdr->weight_quant_flag)
        {
            bits_writer_write_r(bw, 1);   // reserved_bits
            bits_writer_write_u(bw, hdr->chroma_quant_param_disable, 1);
            if (hdr->chroma_quant_param_disable == 0)
            {
                bits_writer_write_se(bw, hdr->chroma_quant_delta_cb);
                bits_writer_write_se(bw, hdr->chroma_quant_delta_cr);
            }
            bits_writer_write_u(bw, hdr->weight_quant_index, 2);
            bits_writer_write_u(bw, hdr->weight_quant_model, 2);
            if (hdr->weight_quant_index != 0)
            {
                for (int i = 0; i < 6; i++)
                    bits_writer_write_se(bw, hdr->weight_quant_param_delta[i]);
            }
        }

        // aec_enable (1 bit)
        bits_writer_write_u(bw, hdr->aec_enable, 1);
    }

    return 0;
}

//======================================================================================================================
// set_write_picture_header_pb: 写入 P/B 图像头
// 标准 7.1.3.2 节, 起始码 0x000001B6
//======================================================================================================================
int set_write_picture_header_pb(bits_writer* bw, const avs_pic_hdr* hdr, const avs_seq_hdr* seq)
{
    // 起始码
    bits_writer_write_start_code(bw, SC_PB_PICTURE);   // 0x000001B6

    // bbv_delay (16 bits)
    bits_writer_write_u(bw, hdr->bbv_delay & 0xFFFF, 16);

    // AVS+ 广播档: bbv_delay 扩展为 23 位
    if (seq->profile == AVS_PROFILE_BROADCASTING)
    {
        bits_writer_write_marker(bw);
        bits_writer_write_u(bw, (hdr->bbv_delay >> 16) & 0x7F, 7);
    }

    // P/B 帧不写 time_code_flag 和 time_code

    // pic_type (2 bits): AVS 标准规定 P=1(01), B=2(10)
    // 解码器读 pic_type = 1 + read_bits(2), 故编码 write pic_type
    // (编码器 P=1 -> 写1 -> 解码 1+1=2=P; B=2 -> 写2 -> 解码 1+2=3=B)
    assert(hdr->pic_type == AVS_PIC_TYPE_P || hdr->pic_type == AVS_PIC_TYPE_B);
    bits_writer_write_u(bw, hdr->pic_type, 2);

    // pic_distance (8 bits)
    bits_writer_write_u(bw, hdr->pic_distance, 8);

    // bbv_check_times (仅 low_delay 时写入)
    if (seq->low_delay)
        bits_writer_write_ue(bw, hdr->bbv_check_times);

    // progressive_frame (1 bit)
    bits_writer_write_u(bw, hdr->progressive_frame, 1);

    // picture_structure
    if (hdr->progressive_frame == 0)
    {
        bits_writer_write_u(bw, hdr->picture_structure, 1);
        if (hdr->picture_structure == 0)
            bits_writer_write_u(bw, hdr->advanced_pred_mode_disable, 1);
    }

    // top_field_first (1 bit)
    bits_writer_write_u(bw, hdr->top_field_first, 1);
    // repeat_first_field (1 bit)
    bits_writer_write_u(bw, hdr->repeat_first_field, 1);

    // fixed_pic_qp (1 bit)
    bits_writer_write_u(bw, hdr->fixed_pic_qp, 1);
    // pic_qp (6 bits)
    bits_writer_write_u(bw, hdr->pic_qp & 0x3F, 6);

    // pic_ref_flag (仅 !(B && progressive) 时写入)
    if (!(hdr->pic_type == AVS_PIC_TYPE_B && hdr->progressive_frame == 1))
        bits_writer_write_u(bw, hdr->pic_ref_flag, 1);

    // no_fwd_ref_flag (1 bit)
    bits_writer_write_u(bw, hdr->no_fwd_ref_flag, 1);
    // pb_field_enhanced_flag (1 bit)
    bits_writer_write_u(bw, hdr->pb_field_enhanced_flag, 1);

    // reserved_bits (2 bits)
    bits_writer_write_r(bw, 2);
    // skip_mode_flag (1 bit)
    bits_writer_write_u(bw, hdr->skip_mode_flag, 1);

    // 环路滤波
    bits_writer_write_u(bw, hdr->loop_filter_disable, 1);
    if (hdr->loop_filter_disable == 0)
    {
        bits_writer_write_u(bw, hdr->loop_filter_param_flag, 1);
        if (hdr->loop_filter_param_flag)
        {
            bits_writer_write_se(bw, hdr->alpha_c_offset);
            bits_writer_write_se(bw, hdr->beta_offset);
        }
    }

    // AVS+ 广播档扩展
    if (seq->profile == AVS_PROFILE_BROADCASTING)
    {
        // weight_quant_flag (1 bit)
        bits_writer_write_u(bw, hdr->weight_quant_flag, 1);
        if (hdr->weight_quant_flag)
        {
            bits_writer_write_r(bw, 1);   // reserved_bits
            bits_writer_write_u(bw, hdr->chroma_quant_param_disable, 1);
            if (hdr->chroma_quant_param_disable == 0)
            {
                bits_writer_write_se(bw, hdr->chroma_quant_delta_cb);
                bits_writer_write_se(bw, hdr->chroma_quant_delta_cr);
            }
            bits_writer_write_u(bw, hdr->weight_quant_index, 2);
            bits_writer_write_u(bw, hdr->weight_quant_model, 2);
            if (hdr->weight_quant_index != 0)
            {
                for (int i = 0; i < 6; i++)
                    bits_writer_write_se(bw, hdr->weight_quant_param_delta[i]);
            }
        }

        // aec_enable (1 bit)
        bits_writer_write_u(bw, hdr->aec_enable, 1);
    }

    return 0;
}

//======================================================================================================================
// set_write_slice_header: 写入条带头
// 标准 7.1.4 节, 起始码 0x000001XX (XX = 宏块行号)
//======================================================================================================================
int set_write_slice_header(bits_writer* bw, int slice_mb_y,
                           const avs_pic_hdr* pic_hdr, int is_pb,
                           int slice_weight_flag, int cur_qp, int b_fixed_qp,
                           const void* enc)
{
    // 起始码: 0x000001XX (XX = slice_mb_y)
    assert(slice_mb_y >= 0 && slice_mb_y <= 0xAF);
    bits_writer_write_start_code(bw, (uint8_t)slice_mb_y);

    // 初始量化参数 (仅 !fixed_pic_qp 时写入)
    if (pic_hdr->fixed_pic_qp == 0)
    {
        bits_writer_write_u(bw, b_fixed_qp, 1);
        bits_writer_write_u(bw, cur_qp & 0x3F, 6);
    }

    // P/B 帧写入 slice_weight_flag
    if (is_pb)
    {
        bits_writer_write_u(bw, slice_weight_flag, 1);

        // 加权预测参数 (slice_weight_flag=1 且 enc 非空时写入)
        if (slice_weight_flag && enc != NULL)
        {
            const encoder_ctx* e = (const encoder_ctx*)enc;
            // 每参考帧一组权重参数 (P=2, B=2, 帧编码)
            int num_ref = 2;
            for (int k = 0; k < num_ref; k++)
            {
                bits_writer_write_u(bw, e->wp_luma_scale[k], 8);
                bits_writer_write_u(bw, (uint8_t)e->wp_luma_delta[k], 8);
                bits_writer_write_u(bw, 1, 1);  // marker_bit
                bits_writer_write_u(bw, e->wp_chroma_scale[k], 8);
                bits_writer_write_u(bw, (uint8_t)e->wp_chroma_delta[k], 8);
                bits_writer_write_u(bw, 1, 1);  // marker_bit
            }
            bits_writer_write_u(bw, e->mb_wp_flag, 1);  // mb_weighting_flag
        }
    }

    return 0;
}

//======================================================================================================================
// set_write_sequence_end: 写入序列结束码
//======================================================================================================================
void set_write_sequence_end(bits_writer* bw)
{
    bits_writer_write_start_code(bw, SC_SEQ_END);   // 0x000001B1
}

//======================================================================================================================
// set_init_seq_header: 从编码参数填充序列头结构
//======================================================================================================================
void set_init_seq_header(avs_seq_hdr* seq, const xavsplus_param* param)
{
    seq->profile = (uint8_t)param->profile;
    seq->level = (uint8_t)param->level;
    seq->progressive_seq = (uint8_t)param->progressive_seq;
    seq->width = (uint16_t)param->width;
    seq->height = (uint16_t)param->height;
    seq->chroma_format = (uint8_t)param->chroma_format;
    seq->sample_precision = 1;   // 8 bit
    seq->aspect_ratio = (uint8_t)param->aspect_ratio;
    seq->frame_rate_code = xavsplus_frame_rate_to_code(param->frame_rate_num, param->frame_rate_den);
    seq->low_delay = (uint8_t)param->low_delay;
    seq->bitrate = (uint32_t)param->bitrate;
    // bbv_buffer_size: 0 时回退到 bitrate (与 ratecontrol_init 一致), 避免序列头写入0
    seq->bbv_buffer_size = param->vbv_buffer_size > 0 ? (uint32_t)param->vbv_buffer_size
                                                       : (uint32_t)param->bitrate;
}

//======================================================================================================================
// set_init_pic_header: 从编码参数填充图像头结构
//======================================================================================================================
void set_init_pic_header(avs_pic_hdr* hdr, const avs_seq_hdr* seq,
                         const xavsplus_param* param, int pic_type, int pic_qp)
{
    (void)seq;   // 预留: 图像头按本字段清单与序列头无关初始化 (与标准 7.3.4 下一致)
    memset(hdr, 0, sizeof(avs_pic_hdr));

    hdr->bbv_delay = 0x7FFFFF;   // 23位全1: 表示bbv_delay未知 (与标准广播流一致)
    hdr->time_code_flag = 0;
    hdr->time_code = 0;
    hdr->pic_type = (uint8_t)pic_type;
    hdr->pic_distance = 0;
    hdr->bbv_check_times = 0;
    hdr->fixed_pic_qp = (uint8_t)param->fixed_qp;
    hdr->pic_qp = (uint8_t)pic_qp;

    // 场编码参数
    if (param->field_coding)
    {
        hdr->progressive_frame = 0;
        hdr->picture_structure = 0;   // 场编码
        hdr->top_field_first = (uint8_t)param->top_field_first;
        hdr->repeat_first_field = 0;  // 场编码必须为0
        hdr->advanced_pred_mode_disable = 1; // 广播档次必须为1
    }
    else
    {
        hdr->progressive_frame = 1;   // 默认逐行
        hdr->picture_structure = 1;
        hdr->top_field_first = 0;
        hdr->repeat_first_field = 0;
        hdr->advanced_pred_mode_disable = 0;
    }

    // P/B 帧特有字段
    if (pic_type != AVS_PIC_TYPE_I)
    {
        // pic_ref_flag=0: 码流逐分区携带 ref_idx
        //   P 帧: 0 (启用多参考; 场编码原已为 0, 帧编码新增)
        //   B 帧: 1 (B&&progressive 不写该字段, 解码器默认 1; 场编码写 0 与原行为一致)
        hdr->pic_ref_flag = (param->field_coding || pic_type != AVS_PIC_TYPE_B) ? 0 : 1;
        hdr->no_fwd_ref_flag = 0;
        hdr->pb_field_enhanced_flag = 0;
    }
    else
    {
        hdr->pic_ref_flag = 1;
        hdr->no_fwd_ref_flag = 0;
        hdr->pb_field_enhanced_flag = 0;
    }

    hdr->skip_mode_flag = 0;   // 简化: 不启用跳过模式
    hdr->loop_filter_disable = (uint8_t)param->loop_filter_disable;
    hdr->loop_filter_param_flag = 0;
    hdr->alpha_c_offset = (int8_t)param->alpha_c_offset;
    hdr->beta_offset = (int8_t)param->beta_offset;
    if (hdr->alpha_c_offset != 0 || hdr->beta_offset != 0)
        hdr->loop_filter_param_flag = 1;

    // 加权量化
    hdr->weight_quant_flag = (uint8_t)param->weight_quant_enable;
    hdr->chroma_quant_param_disable = 1;   // 简化: 禁用色度量化增量
    hdr->chroma_quant_delta_cb = 0;
    hdr->chroma_quant_delta_cr = 0;
    // index/model 仅在 flag=1 时写入码流 (解码端按此重建同一矩阵);
    // index!=0 时解码端还会读 param_delta, 写全 0 等价于纯 wqP[index] 参数
    hdr->weight_quant_index = (uint8_t)(param->weight_quant_enable ? param->weight_quant_index : 0);
    hdr->weight_quant_model = (uint8_t)(param->weight_quant_enable ? param->weight_quant_model : 0);
    memset(hdr->weight_quant_param_delta, 0, sizeof(hdr->weight_quant_param_delta));

    // AEC
    hdr->aec_enable = (uint8_t)param->aec_enable;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
