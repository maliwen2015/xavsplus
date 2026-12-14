//======================================================================================================================
// gen_test_yuv.c - 生成测试用 YUV 4:2:0 样本文件
//
// 用途: 为 AVS+ 编码器生成测试样本, 包含多种典型模式, 用于验证:
//   - 帧内预测 (DC / Horizontal / Vertical / Plane)
//   - 残差编码 (DCT + 量化)
//   - 帧间预测 (运动补偿)
//   - 码率控制 (不同复杂度的帧)
//
// 用法: gen_test_yuv <output.yuv> [width] [height] [frames]
//   默认: 320x240, 10 帧
//======================================================================================================================
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

//======================================================================================================================
// 像素操作辅助
//======================================================================================================================
static inline uint8_t clip8(int v)
{
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

//======================================================================================================================
// 伪随机数生成 (确定性, 保证可重现)
//======================================================================
static uint32_t rng_state = 0x12345678;

static inline uint32_t xorshift32()
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

static inline int rand_range(int lo, int hi)
{
    return lo + (int)(xorshift32() % (uint32_t)(hi - lo + 1));
}

//======================================================================================================================
// 帧生成器: 各种测试模式
//======================================================================

// 1. 纯色平面 (测试 DC 预测和 skip)
static void gen_flat(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h,
                     int y_val, int u_val, int v_val)
{
    for (int i = 0; i < w * h; i++)
    {
        y[i] = (uint8_t)y_val;
    }
    for (int i = 0; i < (w / 2) * (h / 2); i++)
    {
        u[i] = (uint8_t)u_val;
        v[i] = (uint8_t)v_val;
    }
}

// 2. 水平渐变 (测试 Horizontal 预测)
static void gen_gradient_h(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    int offset = frame_idx * 8;
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            y[j * w + i] = clip8((i * 255 / (w - 1)) + offset - 40);
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            u[j * (w / 2) + i] = clip8(128 + (i * 60 / (w / 2 - 1)) - 30);
            v[j * (w / 2) + i] = clip8(128 - (i * 60 / (w / 2 - 1)) + 30);
        }
    }
}

// 3. 垂直渐变 (测试 Vertical 预测)
static void gen_gradient_v(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    int offset = frame_idx * 6;
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            y[j * w + i] = clip8((j * 255 / (h - 1)) + offset - 40);
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            u[j * (w / 2) + i] = clip8(128 + (j * 50 / (h / 2 - 1)) - 25);
            v[j * (w / 2) + i] = clip8(128 - (j * 50 / (h / 2 - 1)) + 25);
        }
    }
}

// 4. 对角渐变 (测试 Plane 预测)
static void gen_gradient_diag(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    int offset = frame_idx * 5;
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            int val = (i + j) * 127 / (w + h - 2) + offset;
            y[j * w + i] = clip8(val);
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            u[j * (w / 2) + i] = clip8(128 + (i + j) * 40 / (w / 2 + h / 2 - 2) - 20);
            v[j * (w / 2) + i] = clip8(128 - (i + j) * 40 / (w / 2 + h / 2 - 2) + 20);
        }
    }
}

// 5. 棋盘格 (测试高频残差)
static void gen_checkerboard(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h,
                               int block_size, int frame_idx)
{
    int offset = frame_idx * 3;
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            int bx = i / block_size;
            int by = j / block_size;
            int val = ((bx + by + offset) & 1) ? 200 : 56;
            y[j * w + i] = (uint8_t)val;
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            int bx = i / (block_size / 2);
            int by = j / (block_size / 2);
            u[j * (w / 2) + i] = (uint8_t)(((bx + by) & 1) ? 160 : 96);
            v[j * (w / 2) + i] = (uint8_t)(((bx + by) & 1) ? 96 : 160);
        }
    }
}

// 6. 随机噪声 (测试复杂纹理, 高码率)
static void gen_noise(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    int base = 128 + (frame_idx - 6) * 5;
    for (int i = 0; i < w * h; i++)
    {
        y[i] = clip8(base + rand_range(-50, 50));
    }
    for (int i = 0; i < (w / 2) * (h / 2); i++)
    {
        u[i] = clip8(128 + rand_range(-30, 30));
        v[i] = clip8(128 + rand_range(-30, 30));
    }
}

// 7. 移动的矩形 (测试帧间预测, 运动估计)
static void gen_moving_rect(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    // 背景: 渐变
    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            y[j * w + i] = clip8(100 + (i + j) * 30 / (w + h));
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            u[j * (w / 2) + i] = 128;
            v[j * (w / 2) + i] = 128;
        }
    }

    // 矩形: 每帧向右下移动 4 像素
    int rect_w = 64;
    int rect_h = 48;
    int rect_x = 20 + frame_idx * 4;
    int rect_y = 16 + frame_idx * 4;

    // 限制矩形在图像内
    if (rect_x + rect_w > w) rect_x = w - rect_w;
    if (rect_y + rect_h > h) rect_y = h - rect_h;

    for (int j = 0; j < rect_h; j++)
    {
        for (int i = 0; i < rect_w; i++)
        {
            int py = rect_y + j;
            int px = rect_x + i;
            if (py >= 0 && py < h && px >= 0 && px < w)
            {
                y[py * w + px] = 220;
            }
        }
    }

    // 色度矩形
    int cw = rect_w / 2;
    int ch = rect_h / 2;
    int cx = rect_x / 2;
    int cy = rect_y / 2;
    for (int j = 0; j < ch; j++)
    {
        for (int i = 0; i < cw; i++)
        {
            int py = cy + j;
            int px = cx + i;
            if (py >= 0 && py < h / 2 && px >= 0 && px < w / 2)
            {
                u[py * (w / 2) + px] = 180;
                v[py * (w / 2) + px] = 100;
            }
        }
    }
}

// 8. 圆形渐变 (测试复杂边缘)
static void gen_circle(uint8_t* y, uint8_t* u, uint8_t* v, int w, int h, int frame_idx)
{
    int cx = w / 2;
    int cy = h / 2;
    int radius = 40 + frame_idx * 2;
    int radius_sq = radius * radius;

    for (int j = 0; j < h; j++)
    {
        for (int i = 0; i < w; i++)
        {
            int dx = i - cx;
            int dy = j - cy;
            int dist_sq = dx * dx + dy * dy;
            if (dist_sq < radius_sq)
            {
                y[j * w + i] = 200;
            }
            else
            {
                int dist = (int)sqrt((double)dist_sq);
                y[j * w + i] = clip8(80 + dist * 2);
            }
        }
    }
    for (int j = 0; j < h / 2; j++)
    {
        for (int i = 0; i < w / 2; i++)
        {
            u[j * (w / 2) + i] = 128;
            v[j * (w / 2) + i] = 128;
        }
    }
}

//======================================================================================================================
// 主函数
//======================================================================
int main(int argc, char** argv)
{
    const char* output_file = "test.yuv";
    int width = 320;
    int height = 240;
    int num_frames = 10;

    if (argc >= 2) output_file = argv[1];
    if (argc >= 3) width = atoi(argv[2]);
    if (argc >= 4) height = atoi(argv[3]);
    if (argc >= 5) num_frames = atoi(argv[4]);

    // 确保尺寸为偶数 (色度采样要求)
    width = (width + 1) & ~1;
    height = (height + 1) & ~1;

    printf("AVS+ Encoder Test YUV Generator\n");
    printf("  Output:  %s\n", output_file);
    printf("  Size:    %dx%d\n", width, height);
    printf("  Frames:  %d\n", num_frames);
    printf("  Format:  YUV 4:2:0, 8bit\n\n");

    FILE* fp = fopen(output_file, "wb");
    if (!fp)
    {
        fprintf(stderr, "Error: cannot create output file '%s'\n", output_file);
        return 1;
    }

    int luma_size = width * height;
    int chroma_size = (width / 2) * (height / 2);

    uint8_t* y = (uint8_t*)malloc(luma_size);
    uint8_t* u = (uint8_t*)malloc(chroma_size);
    uint8_t* v = (uint8_t*)malloc(chroma_size);

    if (!y || !u || !v)
    {
        fprintf(stderr, "Error: out of memory\n");
        free(y); free(u); free(v);
        fclose(fp);
        return 1;
    }

    for (int f = 0; f < num_frames; f++)
    {
        // 选择测试模式
        int mode = f % 10;

        switch (mode)
        {
        case 0:
            // 帧 0: 纯色 (测试 I 帧 DC 预测, 应该有极少残差)
            printf("Frame %d: Flat (Y=128) - DC prediction test\n", f);
            gen_flat(y, u, v, width, height, 128, 128, 128);
            break;

        case 1:
            // 帧 1: 纯色偏移 (测试 P 帧 skip, 应该全部为 skip)
            printf("Frame %d: Flat (Y=135) - P-frame skip test\n", f);
            gen_flat(y, u, v, width, height, 135, 130, 126);
            break;

        case 2:
            // 帧 2: 水平渐变 (测试 Horizontal 预测)
            printf("Frame %d: Horizontal gradient - H pred test\n", f);
            gen_gradient_h(y, u, v, width, height, f);
            break;

        case 3:
            // 帧 3: 水平渐变变化 (测试帧间残差)
            printf("Frame %d: Horizontal gradient (shifted) - inter test\n", f);
            gen_gradient_h(y, u, v, width, height, f + 2);
            break;

        case 4:
            // 帧 4: 垂直渐变 (测试 Vertical 预测)
            printf("Frame %d: Vertical gradient - V pred test\n", f);
            gen_gradient_v(y, u, v, width, height, f);
            break;

        case 5:
            // 帧 5: 对角渐变 (测试 Plane 预测)
            printf("Frame %d: Diagonal gradient - Plane pred test\n", f);
            gen_gradient_diag(y, u, v, width, height, f);
            break;

        case 6:
            // 帧 6: 棋盘格 (测试高频残差)
            printf("Frame %d: Checkerboard - high-freq residual test\n", f);
            gen_checkerboard(y, u, v, width, height, 16, f);
            break;

        case 7:
            // 帧 7: 随机噪声 (测试复杂纹理)
            printf("Frame %d: Random noise - texture test\n", f);
            gen_noise(y, u, v, width, height, f);
            break;

        case 8:
            // 帧 8: 移动矩形 (测试运动估计)
            printf("Frame %d: Moving rectangle - motion estimation test\n", f);
            gen_moving_rect(y, u, v, width, height, f - 7);
            break;

        case 9:
            // 帧 9: 圆形 (测试复杂边缘)
            printf("Frame %d: Circle - complex edge test\n", f);
            gen_circle(y, u, v, width, height, f);
            break;
        }

        // 写入 YUV 数据
        fwrite(y, 1, luma_size, fp);
        fwrite(u, 1, chroma_size, fp);
        fwrite(v, 1, chroma_size, fp);
    }

    fclose(fp);
    free(y); free(u); free(v);

    long file_size = (long)width * height * 3 / 2 * num_frames;
    printf("\nDone. Generated %d frames, %ld bytes\n", num_frames, file_size);
    printf("Usage: xavsplus -i %s -o out.avs -w %d -h %d -n %d -v\n",
           output_file, width, height, num_frames);

    return 0;
}

//======================================================================================================================
// 文件结束
//======================================================================================================================
