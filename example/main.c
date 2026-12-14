//======================================================================================================================
// main.c - AVS+ 编码器 CLI 前端
//
// 用法:
//   xavsplus --input <yuv_file> --output <avs_file> --width <w> --height <h> [options]
//
// 选项:
//   --input, -i      输入 YUV 文件 (4:2:0, 8bit)
//   --output, -o     输出 AVS+ 码流文件
//   --width, -w      图像宽度 (必须为 16 的倍数)
//   --height, -h     图像高度 (必须为 16 的倍数)
//   --frames, -n     编码帧数 (0=全部)
//   --qp, -q         基准量化参数 (0~63, 默认 28)
//   --keyint, -K     GOP 大小 (默认 250)
//   --bframes, -B     B 帧数量 (默认 0)
//   --fps, -r         帧率 (默认 25)
//   --bitrate, -b     目标码率 (kbps, CBR/VBR 模式)
//   --rc-method       码率控制: cbr/vbr/cqp/crf (默认 cqp)
//   --crf <num>       CRF 值 (0-51, 默认 23, 仅 rc-method=crf 时生效)
//   --me <method>     运动搜索: dia/hex/umh (默认 hex)
//   --me-range <num>  搜索范围 (默认 32)
//   --subme <num>     亚像素细化级别: 0=无, 1=1/2像素, 2=1/2+1/4像素 (默认 2)
//   --preset <name>   速度等级: ultrafast ~ placebo (默认 medium, 显式选项可覆盖)
//   --aq-mode <num>   自适应量化: 0=禁用, 1=方差 (默认 0)
//   --aq-strength <f> AQ 强度 (0.0-1.0, 默认 0.5)
//   --aec             启用 AEC 熵编码 (preset slow 及更慢自动启用)
//   --no-aec          强制回到 VLC (保持 profile 0x20, 兼容标准 cavs 解码器)
//   --no-loopfilter   禁用环路滤波
//   --lookahead       预读帧数 (0=禁用, 默认0)
//   --verbose, -v     详细输出
//
// 参照 x264 的 x264.c 设计
//======================================================================================================================
#include <xavsplus.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

//======================================================================================================================
// 打印用法
//======================================================================
static void print_usage(const char* prog_name)
{
    fprintf(stderr,
        "AVS+ Video Encoder (xavsplus) v%s\n"
        "\n"
        "Usage: %s --input <yuv> --output <avs> --width <w> --height <h> [options]\n"
        "\n"
        "Required:\n"
        "  -i, --input <file>     Input YUV 4:2:0 file\n"
        "  -o, --output <file>    Output AVS+ bitstream\n"
        "  -w, --width <num>     Frame width (multiple of 16)\n"
        "  -h, --height <num>    Frame height (multiple of 16)\n"
        "\n"
        "Options:\n"
        "  -n, --frames <num>    Number of frames to encode (0=all)\n"
        "  -q, --qp <num>        Base QP (0-63, default 28)\n"
        "  -K, --keyint <num>    GOP size (default 250)\n"
        "  -B, --bframes <num>   B-frames count (default 0, max 16)\n"
        "  -r, --fps <num>       Frame rate (default 25)\n"
        "  -b, --bitrate <num>   Target bitrate in kbps (needs --rc-method vbr/cbr)\n"
        "      --rc-method <m>   Rate control: cbr/vbr/cqp/crf (default cqp)\n"
        "      --crf <num>       CRF value 0-51 (default 23, rc-method=crf)\n"
        "      --crf-max <num>   CRF+VBV: QP upper bound (0=disable, 5-51=enable VBV)\n"
        "      --me <method>     Motion search: dia/hex/umh (default hex)\n"
        "      --me-range <num>  Search range (default 32)\n"
        "      --subme <num>     Sub-pixel refinement: 0=none, 1=1/2px, 2=1/2+1/4px (default 2)\n"
        "      --qpel-early-skip Skip 1/4 refinement when 1/2 gain is small (QP-scaled threshold)\n"
        "      --fast-skip <0-3> QP-adaptive early skip: 0=off (default), 1~3 increasing aggressiveness.\n"
        "                        Also enables QP-adaptive 1/4 refinement early-exit.\n"
        "                        Residual near zero -> decide P_Skip directly, skip partition search.\n"
        "                        Threshold grows with QP, so higher QP encodes faster (changes decisions).\n"
        "      --preset <name>   Speed preset: ultrafast/superfast/veryfast/faster/fast/medium/slow/slower/veryslow/placebo\n"
        "                        slow and slower also switch entropy coding to AEC (profile 0x48).\n"
        "      --aq-mode <num>   Adaptive quant: 0=off, 1=variance (default 0)\n"
        "      --aq-strength <f> AQ strength 0.0-1.0 (default 0.5)\n"
        "      --aec             Enable AEC entropy coding (auto-on for preset slow and slower)\n"
        "      --no-aec          Disable AEC (force VLC, keeps profile 0x20 / cavs compatibility)\n"
        "      --field-coding     Enable field coding (interlaced)\n"
        "      --no-loopfilter   Disable loop filter\n"
        "      --threads <num>   Number of encoding threads (default 1)\n"
        "      --slice-rows <num> Field-coding AEC: MB rows per slice (0=auto)\n"
        "      --lookahead <num> Lookahead frames (0=disable, default 0)\n"
        "      --scenecut        Enable scenecut detection (default: on)\n"
        "      --no-scenecut     Disable scenecut detection\n"
        "      --scenecut-threshold <f> Scenecut threshold (default 40.0)\n"
        "      --trellis         Enable trellis quantization (RDO)\n"
        "      --no-trellis      Disable trellis quantization (auto-on for preset slow and slower)\n"
        "      --weight-pred     Enable weighted prediction (for fade scenes)\n"
        "      --psy-rd <f>      Psy-RD strength 0.0-2.0 (default 0.0, requires --rdo-mode >= 1)\n"
        "      --pass <1|2>      2-pass VBR: 1=first pass (record stats), 2=second pass\n"
        "                        needs --bitrate for the target; not with frame-parallel (B + threads>1)\n"
        "      --stats <file>    2-pass stats file path (required with --pass)\n"
        "  -v, --verbose         Verbose output\n"
        "      --help            Show this help\n",
        XAVSPLUS_VERSION_STR, prog_name);
}

//======================================================================================================================
// 解析命令行参数
//======================================================================
static int parse_args(int argc, char** argv, xavsplus_param* param,
                       const char** input_file, const char** output_file,
                       int* num_frames, int* verbose)
{
    xavsplus_param_default(param);
    *input_file = NULL;
    *output_file = NULL;
    *num_frames = 0;
    *verbose = 0;

    // 预扫描 --preset: 先应用速度等级作为基线, 后续显式选项 (--subme/--me/...) 覆盖
    // (x264 语义: preset 设置默认值, 用户显式参数总是优先)
    const char* preset_name = NULL;
    for (int i = 1; i < argc - 1; i++)
    {
        if (strcmp(argv[i], "--preset") == 0)
            preset_name = argv[i + 1];   // 取最后一个 --preset
    }
    if (preset_name)
    {
        if (xavsplus_param_default_preset(param, preset_name) != 0)
        {
            fprintf(stderr, "Error: unknown preset '%s'\n", preset_name);
            return -1;
        }
    }

    for (int i = 1; i < argc; i++)
    {
        const char* arg = argv[i];
        const char* next = (i + 1 < argc) ? argv[i + 1] : NULL;

        if (strcmp(arg, "--input") == 0 || strcmp(arg, "-i") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            *input_file = next; i++;
        }
        else if (strcmp(arg, "--output") == 0 || strcmp(arg, "-o") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            *output_file = next; i++;
        }
        else if (strcmp(arg, "--width") == 0 || strcmp(arg, "-w") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->width = atoi(next); i++;
        }
        else if (strcmp(arg, "--height") == 0 || strcmp(arg, "-h") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->height = atoi(next); i++;
        }
        else if (strcmp(arg, "--frames") == 0 || strcmp(arg, "-n") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            *num_frames = atoi(next); i++;
        }
        else if (strcmp(arg, "--qp") == 0 || strcmp(arg, "-q") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->qp = atoi(next); i++;
        }
        else if (strcmp(arg, "--keyint") == 0 || strcmp(arg, "-K") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->keyint = atoi(next); i++;
        }
        else if (strcmp(arg, "--bframes") == 0 || strcmp(arg, "-B") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->bframes = atoi(next); i++;
        }
        else if (strcmp(arg, "--fps") == 0 || strcmp(arg, "-r") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->frame_rate_num = atoi(next);
            param->frame_rate_den = 1; i++;
        }
        else if (strcmp(arg, "--bitrate") == 0 || strcmp(arg, "-b") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->bitrate = atoi(next); i++;
        }
        else if (strcmp(arg, "--rc-method") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            if (strcmp(next, "cbr") == 0) param->rc_method = 0;
            else if (strcmp(next, "vbr") == 0) param->rc_method = 1;
            else if (strcmp(next, "cqp") == 0) param->rc_method = 2;
            else if (strcmp(next, "crf") == 0) param->rc_method = 3;
            else { fprintf(stderr, "Error: unknown rc-method '%s'\n", next); return -1; }
            i++;
        }
        else if (strcmp(arg, "--crf") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->crf = atoi(next); i++;
        }
        else if (strcmp(arg, "--crf-max") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->crf_max = atoi(next); i++;
        }
        else if (strcmp(arg, "--preset") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            // 已在预扫描中应用, 此处仅消费参数, 避免覆盖显式选项
            i++;
        }
        else if (strcmp(arg, "--me") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            if (strcmp(next, "dia") == 0) param->me_method = 0;
            else if (strcmp(next, "hex") == 0) param->me_method = 1;
            else if (strcmp(next, "umh") == 0) param->me_method = 2;
            else { fprintf(stderr, "Error: unknown me method '%s'\n", next); return -1; }
            i++;
        }
        else if (strcmp(arg, "--me-range") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->me_range = atoi(next); i++;
        }
        else if (strcmp(arg, "--subme") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->subme = atoi(next); i++;
        }
        else if (strcmp(arg, "--qpel-early-skip") == 0)
        {
            param->qpel_early_skip = 1;
        }
        else if (strcmp(arg, "--fast-skip") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->fast_skip = atoi(next); i++;
        }
        else if (strcmp(arg, "--aq-mode") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->aq_mode = atoi(next); i++;
        }
        else if (strcmp(arg, "--aq-strength") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->aq_strength = atof(next); i++;
        }
        else if (strcmp(arg, "--rdo-mode") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->rdo_mode = atoi(next); i++;
        }
        else if (strcmp(arg, "--psy-rd") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->psy_rd_strength = atof(next); i++;
        }
        else if (strcmp(arg, "--pass") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->pass = atoi(next); i++;
        }
        else if (strcmp(arg, "--stats") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            strncpy(param->stats_file, next, sizeof(param->stats_file) - 1);
            param->stats_file[sizeof(param->stats_file) - 1] = '\0';
            i++;
        }
        else if (strcmp(arg, "--mbtree") == 0)
        {
            param->mbtree_enable = 1;
        }
        else if (strcmp(arg, "--mbtree-strength") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->mbtree_strength = atof(next); i++;
        }
        else if (strcmp(arg, "--scenecut") == 0)
        {
            param->scenecut_enable = 1;
        }
        else if (strcmp(arg, "--no-scenecut") == 0)
        {
            param->scenecut_enable = 0;
        }
        else if (strcmp(arg, "--scenecut-threshold") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->scenecut_threshold = atof(next); i++;
        }
        else if (strcmp(arg, "--trellis") == 0)
        {
            param->trellis_enable = 1;
        }
        else if (strcmp(arg, "--no-trellis") == 0)
        {
            param->trellis_enable = 0;
        }
        else if (strcmp(arg, "--weight-pred") == 0 || strcmp(arg, "--weight-prediction") == 0)
        {
            param->weight_pred_enable = 1;
        }
        else if (strcmp(arg, "--wq") == 0 || strcmp(arg, "--weight-quant") == 0)
        {
            param->weight_quant_enable = 1;
        }
        else if (strcmp(arg, "--wq-index") == 0)
        {
            const char* next = argv[++i];
            param->weight_quant_index = atoi(next); i++;
        }
        else if (strcmp(arg, "--wq-model") == 0)
        {
            const char* next = argv[++i];
            param->weight_quant_model = atoi(next); i++;
        }
        else if (strcmp(arg, "--aec") == 0)
        {
            param->aec_enable = 1;
        }
        else if (strcmp(arg, "--no-aec") == 0)
        {
            // slow 及更慢的 preset 默认启用 AEC; 用它回到 VLC (兼容标准 cavs 解码器)
            param->aec_enable = 0;
        }
        else if (strcmp(arg, "--field-coding") == 0)
        {
            param->field_coding = 1;
        }
        else if (strcmp(arg, "--no-loopfilter") == 0)
        {
            param->loop_filter_disable = 1;
        }
        else if (strcmp(arg, "--alpha-offset") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->alpha_c_offset = atoi(next); i++;
        }
        else if (strcmp(arg, "--beta-offset") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->beta_offset = atoi(next); i++;
        }
        else if (strcmp(arg, "--threads") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->threads = atoi(next); i++;
        }
        else if (strcmp(arg, "--slice-rows") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->slice_rows = atoi(next); i++;
        }
        else if (strcmp(arg, "--lookahead") == 0)
        {
            if (!next) { fprintf(stderr, "Error: %s requires a value\n", arg); return -1; }
            param->lookahead_size = atoi(next); i++;
        }
        else if (strcmp(arg, "--verbose") == 0 || strcmp(arg, "-v") == 0)
        {
            *verbose = 1;
            param->verbose = 1;
        }
        else if (strcmp(arg, "--help") == 0)
        {
            print_usage(argv[0]);
            return 1;
        }
        else
        {
            fprintf(stderr, "Error: unknown option '%s'\n", arg);
            return -1;
        }
    }

    // 检查必选参数
    if (!*input_file || !*output_file || param->width <= 0 || param->height <= 0)
    {
        fprintf(stderr, "Error: missing required parameters\n");
        print_usage(argv[0]);
        return -1;
    }

    return 0;
}

//======================================================================================================================
// 读取一帧 YUV 4:2:0 数据
//======================================================================
static int read_yuv_frame(FILE* fp, xavsplus_picture* pic, int width, int height)
{
    int luma_size = width * height;
    int chroma_w = width / 2;
    int chroma_h = height / 2;
    int chroma_size = chroma_w * chroma_h;

    // 亮度
    if (fread(pic->planes[0], 1, luma_size, fp) != (size_t)luma_size)
        return -1;

    // Cb
    if (fread(pic->planes[1], 1, chroma_size, fp) != (size_t)chroma_size)
        return -1;

    // Cr
    if (fread(pic->planes[2], 1, chroma_size, fp) != (size_t)chroma_size)
        return -1;

    return 0;
}

//======================================================================================================================
// main 函数
//======================================================================
int main(int argc, char** argv)
{
    const char* input_file = NULL;
    const char* output_file = NULL;
    int num_frames = 0;
    int verbose = 0;

    xavsplus_param param;
    int ret = parse_args(argc, argv, &param, &input_file, &output_file, &num_frames, &verbose);
    if (ret != 0)
        return ret;

    // 校验参数
    if (xavsplus_param_check(&param) != 0)
    {
        fprintf(stderr, "Error: invalid parameters\n");
        return 1;
    }

    if (verbose)
    {
        fprintf(stderr, "AVS+ Encoder v%s\n", XAVSPLUS_VERSION_STR);
        fprintf(stderr, "  Input:   %s\n", input_file);
        fprintf(stderr, "  Output:  %s\n", output_file);
        fprintf(stderr, "  Width:   %d\n", param.width);
        fprintf(stderr, "  Height:  %d\n", param.height);
        fprintf(stderr, "  QP:      %d\n", param.qp);
        fprintf(stderr, "  Keyint:  %d\n", param.keyint);
        fprintf(stderr, "  RC:      %s\n", param.rc_method == 0 ? "CBR" : param.rc_method == 1 ? "VBR" :
                       param.rc_method == 2 ? "CQP" : "CRF");
        if (param.rc_method == 3)
        {
            fprintf(stderr, "  CRF:     %d\n", param.crf);
            if (param.crf_max > 0)
                fprintf(stderr, "  CRF+VBV: qp_max=%d (VBV constrained)\n", param.crf_max);
        }
        fprintf(stderr, "  ME:      %s (range %d, subme %d)\n",
                param.me_method == 0 ? "DIA" : param.me_method == 1 ? "HEX" : "UMH",
                param.me_range, param.subme);
        if (param.qpel_early_skip)
            fprintf(stderr, "  1/4 early-skip: on\n");
        if (param.aq_mode)
            fprintf(stderr, "  AQ:      mode %d, strength %.2f\n", param.aq_mode, param.aq_strength);
        if (param.rdo_mode)
            fprintf(stderr, "  RDO:     mode %d\n", param.rdo_mode);
        if (param.psy_rd_strength > 0.0)
            fprintf(stderr, "  Psy-RD:  strength %.2f\n", param.psy_rd_strength);
        if (param.mbtree_enable)
            fprintf(stderr, "  MB-tree: strength %.2f\n", param.mbtree_strength);
        if (param.scenecut_enable)
            fprintf(stderr, "  Scenecut: threshold %.1f\n", param.scenecut_threshold);
        if (param.trellis_enable)
            fprintf(stderr, "  Trellis: on\n");
        if (param.weight_pred_enable)
            fprintf(stderr, "  WeightPred: on\n");
        if (param.weight_quant_enable)
            fprintf(stderr, "  WQ:       index %d model %d\n", param.weight_quant_index, param.weight_quant_model);
        if (param.pass == 1)
            fprintf(stderr, "  2pass:  pass 1 (record to %s)\n", param.stats_file);
        else if (param.pass == 2)
            fprintf(stderr, "  2pass:  pass 2 (use %s)\n", param.stats_file);
        fprintf(stderr, "  AEC:     %s\n", param.aec_enable ? "on" : "off");
        fprintf(stderr, "  Threads: %d\n", param.threads);
    }

    // 打开输入文件
    FILE* fp_in = fopen(input_file, "rb");
    if (!fp_in)
    {
        fprintf(stderr, "Error: cannot open input file '%s'\n", input_file);
        return 1;
    }

    // 打开输出文件
    FILE* fp_out = fopen(output_file, "wb");
    if (!fp_out)
    {
        fprintf(stderr, "Error: cannot open output file '%s'\n", output_file);
        fclose(fp_in);
        return 1;
    }

    // 创建编码器
    void* encoder = xavsplus_encoder_open(&param);
    if (!encoder)
    {
        fprintf(stderr, "Error: cannot create encoder\n");
        fclose(fp_in);
        fclose(fp_out);
        return 1;
    }

    // 分配图像缓冲区
    int luma_size = param.width * param.height;
    int chroma_size = (param.width / 2) * (param.height / 2);
    xavsplus_picture pic;
    memset(&pic, 0, sizeof(pic));
    pic.planes[0] = (uint8_t*)malloc(luma_size);
    pic.planes[1] = (uint8_t*)malloc(chroma_size);
    pic.planes[2] = (uint8_t*)malloc(chroma_size);
    pic.strides[0] = param.width;
    pic.strides[1] = param.width / 2;
    pic.strides[2] = param.width / 2;
    pic.width = param.width;
    pic.height = param.height;
    pic.pic_type = -1;   // 自动选择

    if (!pic.planes[0] || !pic.planes[1] || !pic.planes[2])
    {
        fprintf(stderr, "Error: out of memory\n");
        free(pic.planes[0]); free(pic.planes[1]); free(pic.planes[2]);
        xavsplus_encoder_close(encoder);
        fclose(fp_in); fclose(fp_out);
        return 1;
    }

    // 逐帧编码
    int frame_idx = 0;
    int enc_failed = 0;   // 编码中途失败 → 退出码非 0 (避免脚本把残缺码流当成功)
    int64_t total_bytes = 0;

    while (num_frames == 0 || frame_idx < num_frames)
    {
        // 读取一帧
        if (read_yuv_frame(fp_in, &pic, param.width, param.height) != 0)
            break;   // 文件结束

        pic.pts = frame_idx;
        pic.dts = frame_idx;

        // 编码
        xavsplus_packet pkt;
        memset(&pkt, 0, sizeof(pkt));
        int n = xavsplus_encoder_encode(encoder, &pic, &pkt);
        if (n < 0)
        {
            fprintf(stderr, "Error: encoding failed at frame %d\n", frame_idx);
            enc_failed = 1;
            break;
        }

        // 写入输出
        if (n > 0 && pkt.data && pkt.len > 0)
        {
            fwrite(pkt.data, 1, pkt.len, fp_out);
            total_bytes += pkt.len;
            free(pkt.data);

            if (verbose)
            {
                const char* type_str = pkt.pic_type == 0 ? "I" : pkt.pic_type == 1 ? "P" : "B";
                fprintf(stderr, "Frame %4d [%s] %d bytes\n", frame_idx, type_str, pkt.len);
            }
        }

        // 清空待输出队列 (B 帧重排: 输入 P/I 后可能有多个输出包)
        while (1)
        {
            xavsplus_packet dpkt;
            memset(&dpkt, 0, sizeof(dpkt));
            int dn = xavsplus_encoder_encode(encoder, NULL, &dpkt);
            if (dn <= 0 || !dpkt.data || dpkt.len == 0)
                break;
            fwrite(dpkt.data, 1, dpkt.len, fp_out);
            total_bytes += dpkt.len;
            free(dpkt.data);
            if (verbose)
            {
                const char* type_str = dpkt.pic_type == 0 ? "I" : dpkt.pic_type == 1 ? "P" : "B";
                fprintf(stderr, "       [%s] %d bytes (pending)\n", type_str, dpkt.len);
            }
        }

        frame_idx++;
    }

    // 刷新剩余帧
    xavsplus_packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    while (xavsplus_encoder_flush(encoder, &pkt) > 0)
    {
        if (pkt.data && pkt.len > 0)
        {
            fwrite(pkt.data, 1, pkt.len, fp_out);
            total_bytes += pkt.len;
            free(pkt.data);
        }
    }

    // 统计信息
    if (verbose)
    {
        double avg_bitrate = 0;
        if (frame_idx > 0)
        {
            double fps = (double)param.frame_rate_num / (double)param.frame_rate_den;
            avg_bitrate = (double)total_bytes * 8.0 * fps / (double)frame_idx / 1000.0;
        }
        fprintf(stderr, "\nEncoded %d frames, %lld bytes, avg bitrate: %.1f kbps\n",
                frame_idx, (long long)total_bytes, avg_bitrate);
    }

    // 清理
    free(pic.planes[0]); free(pic.planes[1]); free(pic.planes[2]);
    xavsplus_encoder_close(encoder);
    fclose(fp_in);
    fclose(fp_out);

    return enc_failed ? 1 : 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================