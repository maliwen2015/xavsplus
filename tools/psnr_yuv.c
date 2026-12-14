// psnr_yuv.c - 计算两个 YUV 4:2:0 文件之间每帧每分量的 PSNR
// 支持不同高度: 当解码输出高度 > 原始高度时 (如场编码 padding),
//   只比较原始高度范围内的像素
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

int main(int argc, char* argv[])
{
    if (argc < 5)
    {
        printf("Usage: %s <orig.yuv> <recon.yuv> <width> <height> [num_frames] [recon_height]\n", argv[0]);
        return 1;
    }
    const char* f1_path = argv[1];
    const char* f2_path = argv[2];
    int width = atoi(argv[3]);
    int height = atoi(argv[4]);
    int max_frames = (argc > 5) ? atoi(argv[5]) : 1000;
    // 可选: 解码重建帧高度 (场编码 padding 后可能大于原始 height)
    int recon_height = (argc > 6) ? atoi(argv[6]) : height;

    int cw = width / 2;
    int ch = height / 2;
    int y_size = width * height;
    int c_size = cw * ch;
    int frame_size = y_size + 2 * c_size;

    // 解码重建帧的尺寸 (可能更大)
    int recon_ch = recon_height / 2;
    int recon_y_size = width * recon_height;
    int recon_c_size = cw * recon_ch;
    int recon_frame_size = recon_y_size + 2 * recon_c_size;

    FILE* fp1 = fopen(f1_path, "rb");
    FILE* fp2 = fopen(f2_path, "rb");
    if (!fp1 || !fp2)
    {
        printf("Cannot open input file(s)\n");
        return 1;
    }

    unsigned char* buf1 = (unsigned char*)malloc(frame_size);
    unsigned char* buf2 = (unsigned char*)malloc(recon_frame_size);
    if (!buf1 || !buf2)
    {
        printf("Out of memory\n");
        free(buf1); free(buf2);
        fclose(fp1); fclose(fp2);
        return 1;
    }

    int frame = 0;
    while (frame < max_frames)
    {
        size_t r1 = fread(buf1, 1, frame_size, fp1);
        size_t r2 = fread(buf2, 1, recon_frame_size, fp2);
        if (r1 != (size_t)frame_size || r2 != (size_t)recon_frame_size)
            break;

        double y_mse = 0, u_mse = 0, v_mse = 0;
        // 亮度: 只比较原始 height 行
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                int d = (int)buf1[y * width + x] - (int)buf2[y * width + x];
                y_mse += (double)d * d;
            }
        }
        // 色度: 只比较原始 ch 行
        for (int y = 0; y < ch; y++)
        {
            for (int x = 0; x < cw; x++)
            {
                int d = (int)buf1[y_size + y * cw + x] - (int)buf2[recon_y_size + y * cw + x];
                u_mse += (double)d * d;
                int d2 = (int)buf1[y_size + c_size + y * cw + x] - (int)buf2[recon_y_size + recon_c_size + y * cw + x];
                v_mse += (double)d2 * d2;
            }
        }
        y_mse /= y_size;
        u_mse /= c_size;
        v_mse /= c_size;
        double y_psnr = (y_mse == 0) ? 99.0 : 10.0 * log10(255.0 * 255.0 / y_mse);
        double u_psnr = (u_mse == 0) ? 99.0 : 10.0 * log10(255.0 * 255.0 / u_mse);
        double v_psnr = (v_mse == 0) ? 99.0 : 10.0 * log10(255.0 * 255.0 / v_mse);

        printf("Frame %2d: Y_PSNR=%6.2f  U_PSNR=%6.2f  V_PSNR=%6.2f\n",
               frame, y_psnr, u_psnr, v_psnr);
        frame++;
    }

    free(buf1);
    free(buf2);
    fclose(fp1);
    fclose(fp2);
    return 0;
}
