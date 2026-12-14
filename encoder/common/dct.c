//======================================================================================================================
// dct.c - AVS+ 8x8 整数 DCT 正变换与反变换实现
//
// 变换矩阵 T8 (g_tmatrix, 行主序):
//    8,  10,  10,   9,   8,   6,   4,   2
//    8,   9,   4,  -2,  -8, -10, -10,  -6
//    8,   6,  -4, -10,  -8,   2,  10,   9
//    8,   2, -10,  -6,   8,   9,  -4, -10
//    8,  -2, -10,   6,   8,  -9,  -4,  10
//    8,  -6,  -4,  10,  -8,  -2,  10,  -9
//    8,  -9,   4,   2,  -8,  10, -10,   6
//    8, -10,  10,  -9,   8,  -6,   4,  -2
//
// 性质: T8 的行不正交 (T8 * T8^T != 465 * I, 如 row0·row3 = 12)
//       但 T8 的列互相正交: T8^T * T8 = D (对角阵)
//       D = diag(512, 442, 464, 442, 512, 442, 464, 442)
//       465 仅为列范数的平均值 (3720/8=465)
//
// 解码器 IDCT 计算: output = T8 * S^T * T8^T >> 10
//   其中 S 为存储的系数 (转置布局: S[r][c] = C[c][r], C 为标准 CoeffMatrix)
//
// 编码器正变换计算: S = T8^T * x^T * T8
//   步骤 1: temp[i][j] = sum_k x[k][i] * T8[k][j]  (转置残差 * T8)
//   步骤 2: S[i][j]   = sum_k T8[k][i] * temp[k][j]  (T8^T * temp)
//   验证: IDCT(DCT(x)) = T8 * S^T * T8^T = T8 * (T8^T * x^T * T8)^T * T8^T
//                       = T8 * T8^T * x * T8 * T8^T
//   由于行不正交, 此式无法简化为标量 * x
//   但按系数位置 [i][j], 往返增益为 D[i]*D[j]/2^10 (列正交性保证)
//   量化模块使用 g_dct_norm[i*8+j] = D[i]*D[j] 作为分母
//======================================================================================================================
#include "dct.h"
#include "tables.h"
#include "xavsplus_internal.h"

//======================================================================================================================
// 残差计算: residual = src - pred
//======================================================================================================================
void sub_block_8x8(int16_t* residual, int res_stride,
                   const uint8_t* src, int src_stride,
                   const uint8_t* pred, int pred_stride)
{
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8; j++)
            residual[j] = (int16_t)src[j] - (int16_t)pred[j];
        residual += res_stride;
        src += src_stride;
        pred += pred_stride;
    }
}

//======================================================================================================================
// 前向 8x8 整数 DCT
// 输出系数存储在解码器转置布局: dct[r*8+c] = S[r][c]
// 其中 S = T8^T * x^T * T8
//======================================================================================================================
void fdct_8x8(int32_t* dct, const int16_t* residual, int res_stride)
{
    int32_t temp[64];

    // 步骤 1: temp[i][j] = sum_k residual[k][i] * T8[k][j]
    // 即对残差的每一列 (固定 i, 遍历 k) 做 T8 行变换
    // 等价于 temp = x^T * T8
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8; j++)
        {
            int32_t sum = 0;
            for (int k = 0; k < 8; k++)
                sum += residual[k * res_stride + i] * g_tmatrix[k * 8 + j];
            temp[i * 8 + j] = sum;
        }
    }

    // 步骤 2: dct[i][j] = sum_k T8[k][i] * temp[k][j]
    // 即对 temp 的每一列 (固定 i, 遍历 k) 做 T8^T 行变换
    // 等价于 S = T8^T * temp
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8; j++)
        {
            int32_t sum = 0;
            for (int k = 0; k < 8; k++)
                sum += g_tmatrix[k * 8 + i] * temp[k * 8 + j];
            dct[i * 8 + j] = sum;
        }
    }
}

//======================================================================================================================
// 反向 8x8 整数 DCT (与解码器 IDCT_8x8_add_c 完全一致)
// 输入 coeff 为解码器布局 (转置), 计算 output = T8 * S^T * T8^T >> 10
//======================================================================================================================
void idct_8x8_add(uint8_t* dst, int dst_stride, const int16_t* coeff)
{
    int16_t temp[64];

    // 列变换: temp[j][i] = clip((sum_k T8[j][k] * S[k][i] + 4) >> 3)
    // 等价于 temp = (T8 * S + 4) >> 3
    for (int j = 0; j < 8; j++)
    {
        const int16_t* tm_row = g_tmatrix + 8 * j;  // T8 的第 j 行
        for (int i = 0; i < 8; i++)
        {
            int32_t sum = 0;
            sum += coeff[i + 8 * 0] * tm_row[0] + coeff[i + 8 * 1] * tm_row[1];
            sum += coeff[i + 8 * 2] * tm_row[2] + coeff[i + 8 * 3] * tm_row[3];
            sum += coeff[i + 8 * 4] * tm_row[4] + coeff[i + 8 * 5] * tm_row[5];
            sum += coeff[i + 8 * 6] * tm_row[6] + coeff[i + 8 * 7] * tm_row[7];
            temp[i + j * 8] = (int16_t)clip3((sum + 4) >> 3, -32768, 32767);
        }
    }

    // 行变换: output[i][j] = clip(dst + (sum_k T8[i][k] * temp[j][k] + 64) >> 7, 0, 255)
    // 等价于 output = dst + (T8 * temp^T + 64) >> 7
    for (int i = 0; i < 8; i++)
    {
        uint8_t* dst_row = dst + dst_stride * i;
        const int16_t* tm_row = g_tmatrix + 8 * i;  // T8 的第 i 行
        for (int j = 0; j < 8; j++)
        {
            int32_t sum = 0;
            sum += tm_row[0] * temp[8 * j + 0] + tm_row[1] * temp[8 * j + 1];
            sum += tm_row[2] * temp[8 * j + 2] + tm_row[3] * temp[8 * j + 3];
            sum += tm_row[4] * temp[8 * j + 4] + tm_row[5] * temp[8 * j + 5];
            sum += tm_row[6] * temp[8 * j + 6] + tm_row[7] * temp[8 * j + 7];
            sum = clip3((sum + 64) >> 7, -32768, 32767);
            dst_row[j] = (uint8_t)clip3(dst_row[j] + sum, 0, 255);
        }
    }
}

//======================================================================================================================
// 残差重建: dst = clip255(pred + residual)
//======================================================================================================================
void add_residual_8x8(uint8_t* dst, int dst_stride,
                      const uint8_t* pred, int pred_stride,
                      const int16_t* residual, int res_stride)
{
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8; j++)
            dst[j] = (uint8_t)clip255((int)pred[j] + (int)residual[j]);
        dst += dst_stride;
        pred += pred_stride;
        residual += res_stride;
    }
}
