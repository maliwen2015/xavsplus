// check_test.c - 判定一次闭环测试结果
// 用法: check_test <psnr_log> <expected_frames> <min_psnr>
// 读取 psnr_yuv 输出, 检查: 1) 帧数正确 2) 所有帧 Y_PSNR >= min_psnr
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv)
{
    if (argc < 4) { printf("FAIL usage\n"); return 1; }
    const char* psnr_path = argv[1];
    int expect_frames = atoi(argv[2]);
    double min_psnr = atof(argv[3]);

    // 解析 PSNR 日志
    FILE* fp = fopen(psnr_path, "rb");
    if (!fp) { printf("FAIL no-psnr-log\n"); return 1; }
    char line[1024];
    int frames = 0;
    double min_y = 999.0;
    while (fgets(line, sizeof(line), fp))
    {
        // 格式: "Frame  4: Y_PSNR= 49.25  U_PSNR= ..."
        char* p = strstr(line, "Y_PSNR=");
        if (!p) continue;
        frames++;
        double y = atof(p + 7);
        if (y < min_y) min_y = y;
    }
    fclose(fp);

    if (frames != expect_frames)
    {
        printf("FAIL frames=%d expected=%d (minY=%.2f)\n", frames, expect_frames, min_y);
        return 1;
    }
    if (min_y < min_psnr)
    {
        printf("FAIL minY=%.2f < %.2f\n", min_y, min_psnr);
        return 1;
    }

    printf("PASS frames=%d minY=%.2f\n", frames, min_y);
    return 0;
}
