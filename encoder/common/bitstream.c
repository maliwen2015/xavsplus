//======================================================================================================================
// bitstream.c - Bitstream writer implementation for AVS+ encoder
//======================================================================================================================
#include "bitstream.h"

// Internal: write bit with pseudo-startcode prevention
static void bw_write_bit_internal(bits_writer* bw, uint8_t bit)
{
    if (bw->m_bit_cnt + 1 > bw->m_bit_capacity)
        bits_writer_reserve(bw, bw->m_bit_capacity > 0 ? bw->m_bit_capacity * 3 / 2 : 1024);

    int i = bw->m_bit_cnt >> 3;
    bw->m_buf[i] |= bit << ((bw->m_bit_cnt & 7) ^ 7);
    bw->m_bit_cnt++;
}

void bits_writer_init(bits_writer* bw)
{
    bw->m_buf = NULL;
    bw->m_bit_capacity = 0;
    bw->m_bit_cnt = 0;
    bw->m_zeros = 0;
    bw->m_prevent = 0;
}

void bits_writer_destroy(bits_writer* bw)
{
    free(bw->m_buf);
    bw->m_buf = NULL;
    bw->m_bit_capacity = 0;
    bw->m_bit_cnt = 0;
    bw->m_zeros = 0;
    bw->m_prevent = 0;
}

void bits_writer_reset(bits_writer* bw, int bit_capacity)
{
    if (bit_capacity <= 0)
    {
        free(bw->m_buf);
        bw->m_buf = NULL;
        bw->m_bit_capacity = 0;
        bw->m_bit_cnt = 0;
        bw->m_zeros = 0;
        return;
    }

    int byte_cap = (bit_capacity + 7) >> 3;
    // Add 4 bytes padding for safe writes
    byte_cap += 4;

    uint8_t* new_buf = (uint8_t*)malloc(byte_cap);
    assert(new_buf);
    if (!new_buf) return;

    memset(new_buf, 0, byte_cap);
    free(bw->m_buf);
    bw->m_buf = new_buf;
    bw->m_bit_capacity = byte_cap << 3;
    bw->m_bit_cnt = 0;
    bw->m_zeros = 0;
}

void bits_writer_reserve(bits_writer* bw, int bit_capacity)
{
    if (bit_capacity <= bw->m_bit_capacity)
        return;

    int byte_cap = (bit_capacity + 7) >> 3;
    byte_cap += 4;  // padding

    uint8_t* new_buf = (uint8_t*)malloc(byte_cap);
    assert(new_buf);
    if (!new_buf) return;

    if (bw->m_buf)
    {
        memcpy(new_buf, bw->m_buf, (bw->m_bit_cnt + 7) >> 3);
        free(bw->m_buf);
    }
    else
    {
        bw->m_bit_cnt = 0;
    }

    // Zero the rest
    int used = (bw->m_bit_cnt + 7) >> 3;
    if (byte_cap > used)
        memset(new_buf + used, 0, byte_cap - used);

    bw->m_buf = new_buf;
    bw->m_bit_capacity = byte_cap << 3;
}

void bits_writer_clear(bits_writer* bw)
{
    bw->m_bit_cnt = 0;
    bw->m_zeros = 0;
    if (bw->m_buf)
        memset(bw->m_buf, 0, (bw->m_bit_capacity + 7) >> 3);
}

void bits_writer_set_prevent(bits_writer* bw, int enable)
{
    bw->m_prevent = enable;
    bw->m_zeros = 0;
}

// AVS+ pseudo-startcode prevention (GB/T 20090.16 附录A) 的慢路径:
// 写入一位后, 若该位是字节的第二最低有效位 (bit 1), 且其前 22 位全为 0,
// 则在该位之前插入 "10", 使当前字节成为 0x02 而非 0x00/0x01.
// 解码端 remove_faked_start_code 检测 00 00 02 并丢弃最低 2 位来恢复.
// 条件 m_bit_cnt&7==6 表示已写入 6 位 (bits 7..2), 接下来应写 bit 1.
// 编码端从不启用该机制 (m_prevent==0), 故独立成冷函数, 不拖累热路径.
static void bw_write1_prevent(bits_writer* bw, uint8_t bit)
{
    if (bit == 0)
    {
        bw->m_zeros++;
        if (bw->m_zeros >= 22 && (bw->m_bit_cnt & 7) == 6)
        {
            bw_write_bit_internal(bw, 1);   // bit 1 = '1'
            bw_write_bit_internal(bw, 0);   // bit 0 = '0'
            bw->m_zeros = 0;
        }
    }
    else
    {
        bw->m_zeros = 0;
    }
}

void bits_writer_write1(bits_writer* bw, uint8_t bit)
{
    assert(bit == 0 || bit == 1);

    int cnt = bw->m_bit_cnt;
    if (cnt + 1 > bw->m_bit_capacity)
    {
        bits_writer_reserve(bw, bw->m_bit_capacity > 0 ? bw->m_bit_capacity * 3 / 2 : 1024);
    }

    bw->m_buf[cnt >> 3] |= (uint8_t)(bit << ((cnt & 7) ^ 7));
    bw->m_bit_cnt = cnt + 1;

    if (bw->m_prevent)
        bw_write1_prevent(bw, bit);
}

void bits_writer_write_bits(bits_writer* bw, uint32_t value, int bit_count)
{
    assert(bit_count > 0 && bit_count <= 32);

    if (bw->m_bit_cnt + bit_count > bw->m_bit_capacity)
        bits_writer_reserve(bw, (bw->m_bit_capacity > 0 ? bw->m_bit_capacity * 3 / 2 : 1024) + bit_count);

    // Handle pseudo-SC prevention: if prevention is on, write bit by bit
    if (bw->m_prevent)
    {
        for (int i = bit_count - 1; i >= 0; i--)
        {
            bits_writer_write1(bw, (uint8_t)((value >> i) & 1));
        }
        return;
    }

    // Fast path: write without prevention
    value <<= (32 - bit_count);
    int j = 8 - (bw->m_bit_cnt & 7);

    if (j == 8)
    {
        // Byte aligned
        int byte_pos = bw->m_bit_cnt >> 3;
        bw->m_buf[byte_pos]     = (uint8_t)(value >> 24);
        bw->m_buf[byte_pos + 1] = (uint8_t)(value >> 16);
        bw->m_buf[byte_pos + 2] = (uint8_t)(value >> 8);
        bw->m_buf[byte_pos + 3] = (uint8_t)(value);
    }
    else
    {
        int byte_pos = bw->m_bit_cnt >> 3;
        uint32_t v1 = value >> (32 - j);
        uint32_t v2 = value << j;

        bw->m_buf[byte_pos]     |= (uint8_t)(v1);
        bw->m_buf[byte_pos + 1]  = (uint8_t)(v2 >> 24);
        bw->m_buf[byte_pos + 2]  = (uint8_t)(v2 >> 16);
        bw->m_buf[byte_pos + 3]  = (uint8_t)(v2 >> 8);
        bw->m_buf[byte_pos + 4]  = (uint8_t)(v2);
    }

    bw->m_bit_cnt += bit_count;
}

void bits_writer_write_ue(bits_writer* bw, uint32_t value)
{
    // 0-order exp-golomb: code = value, code+1 in binary with leading zeros
    // CodeNum = value, so we write value+1
    uint32_t code = value + 1;
    int bits = 0;
    uint32_t tmp = code;
    while (tmp > 1)
    {
        tmp >>= 1;
        bits++;
    }

    // 合并为一次写: 前 bits 位前导 0 + bits+1 位 code, 总长 2*bits+1
    // (code 的最高有效位恒为 1, 高位补 0 与逐位写前导 0 等价)
    if (2 * bits + 1 <= 32)
    {
        bits_writer_write_bits(bw, code, 2 * bits + 1);
        return;
    }

    // 超长码 (极少): 保留逐位写
    for (int i = 0; i < bits; i++)
        bits_writer_write1(bw, 0);
    bits_writer_write_bits(bw, code, bits + 1);
}

void bits_writer_write_se(bits_writer* bw, int32_t value)
{
    // se(v): value -> CodeNum mapping
    // 0 -> 0, 1 -> 1, -1 -> 2, 2 -> 3, -2 -> 4, ...
    uint32_t code;
    if (value > 0)
        code = 2 * value - 1;
    else if (value < 0)
        code = -2 * value;
    else
        code = 0;
    bits_writer_write_ue(bw, code);
}

void bits_writer_write_egk(bits_writer* bw, uint32_t value, int k)
{
    // k-order exp-golomb
    // CodeNum = value, code = value + 2^k
    uint32_t code = value + (1u << k);
    int bits = 0;
    uint32_t tmp = code;
    while (tmp > 1)
    {
        tmp >>= 1;
        bits++;
    }

    // 合并为一次写: (bits-k) 位前导 0 + (bits+1) 位 code, 总长 2*bits+1-k
    if (2 * bits + 1 - k <= 32)
    {
        bits_writer_write_bits(bw, code, 2 * bits + 1 - k);
        return;
    }

    // 超长码 (极少): 保留逐位写
    for (int i = 0; i < bits - k; i++)
        bits_writer_write1(bw, 0);
    bits_writer_write_bits(bw, code, bits + 1);
}

void bits_writer_make_byte_aligned(bits_writer* bw)
{
    if (bw->m_bit_cnt & 7)
    {
        // AVS+ 字节对齐: 写入 1 个 stop bit (1), 其余用 0 填充
        // 解码器依赖此模式 (0x80 移位后) 检测 slice 结束
        int i = bw->m_bit_cnt >> 3;
        int j = 8 - (bw->m_bit_cnt & 7);
        bw->m_buf[i] |= 1u << (j - 1);
        bw->m_bit_cnt = (bw->m_bit_cnt + 7) & ~7;
    }
    bw->m_zeros = 0;
}

void bits_writer_write_start_code(bits_writer* bw, uint8_t code)
{
    // Start code = 0x000001XX, byte aligned
    bits_writer_make_byte_aligned(bw);
    // 起始码本身不应进行伪起始码防止, 临时禁用
    int saved_prevent = bw->m_prevent;
    bw->m_prevent = 0;
    // Write 4 bytes: 00 00 01 XX
    bits_writer_write_bits(bw, 0x00, 8);
    bits_writer_write_bits(bw, 0x00, 8);
    bits_writer_write_bits(bw, 0x01, 8);
    bits_writer_write_bits(bw, code, 8);
    bw->m_zeros = 0;
    bw->m_prevent = saved_prevent;
}

void bits_writer_append_bytes(bits_writer* bw, const uint8_t* data, int size)
{
    int needed_bits = size * 8;
    if (bw->m_bit_cnt + needed_bits > bw->m_bit_capacity)
        bits_writer_reserve(bw, bw->m_bit_cnt + needed_bits + 64);

    // Make byte aligned first
    bits_writer_make_byte_aligned(bw);

    int byte_pos = bw->m_bit_cnt >> 3;
    memcpy(bw->m_buf + byte_pos, data, size);
    bw->m_bit_cnt += size * 8;
    bw->m_zeros = 0;
}

//======================================================================================================================
// bits_writer_append_bits: 追加不定长原始比特 (MSB-first)
//
// 语义: 不做字节对齐, 直接续写在当前位流末尾 (WPP 单 slice 行数据合并必需)。
//
// 实现: 按 8 位为单位批量写 (单次 24 位 OR 展开到最多 3 字节), 取代逐位写。
//   伪起始码防止 (m_prevent) 仍需按位判定, 但判定条件是"连续 22 个 0 之后
//   再写一个位于字节 bit1 的 0", 因此当已累计零游程 < 14 时, 本批最多再累加
//   8 个 0 (总数 <= 21), 批内不可能触发插入, 可安全批量写; 只有零游程接近
//   阈值时才退回逐位路径 (逐位路径本身已含 prevent 逻辑)。
//======================================================================
static inline uint32_t bw_append_extract(const uint8_t* src, int i, int n)
{
    int byte_idx = i >> 3;
    int shift    = i & 7;
    uint32_t mask = (1u << n) - 1u;
    if (shift + n <= 8)
        return ((uint32_t)src[byte_idx] >> (8 - shift - n)) & mask;
    uint32_t v = ((uint32_t)src[byte_idx] << 8) | (uint32_t)src[byte_idx + 1];
    return (v >> (16 - shift - n)) & mask;
}

// 将 n (<=8) 位值 v 直接 OR 进位流当前位置 (缓冲区已清零, 顺序写入, OR 安全)
static inline void bw_append_or(bits_writer* bw, uint32_t v, int n)
{
    int p = bw->m_bit_cnt;
    int b = p >> 3;
    int off = p & 7;
    uint32_t x = (v & ((1u << n) - 1u)) << (24 - off - n);
    bw->m_buf[b] |= (uint8_t)(x >> 16);
    if (off + n > 8)
    {
        bw->m_buf[b + 1] |= (uint8_t)(x >> 8);
        if (off + n > 16)
            bw->m_buf[b + 2] |= (uint8_t)x;
    }
    bw->m_bit_cnt = p + n;
}

void bits_writer_append_bits(bits_writer* bw, const uint8_t* src, int src_bit_cnt)
{
    if (src_bit_cnt <= 0)
        return;

    // 预留足够的位容量 (含最坏情况每 22 位插入 2 位: 乘 3/2 足够)
    int need = bw->m_bit_cnt + src_bit_cnt + src_bit_cnt / 2 + 64;
    if (need > bw->m_bit_capacity)
        bits_writer_reserve(bw, need);

    int i = 0;
    if (!bw->m_prevent)
    {
        for (; i + 8 <= src_bit_cnt; i += 8)
            bw_append_or(bw, bw_append_extract(src, i, 8), 8);
        if (i < src_bit_cnt)
            bw_append_or(bw, bw_append_extract(src, i, src_bit_cnt - i), src_bit_cnt - i);
        return;
    }

    while (i < src_bit_cnt)
    {
        int remain = src_bit_cnt - i;
        int n = remain >= 8 ? 8 : remain;
        if (bw->m_zeros < 14)
        {
            uint32_t v = bw_append_extract(src, i, n);
            bw_append_or(bw, v, n);
            // 同步零游程计数 (与原逐位路径的 m_zeros 语义完全一致)
            if (v == 0)
            {
                bw->m_zeros += n;
            }
            else
            {
                int z = 0;
                while (((v >> z) & 1u) == 0)
                    z++;
                bw->m_zeros = z;
            }
        }
        else
        {
            // 零游程接近阈值: 逐位写, 由 write1 内部完成插入判定与 m_zeros 维护
            for (int k = 0; k < n; k++)
            {
                int bit = (src[(i + k) >> 3] >> (7 - ((i + k) & 7))) & 1;
                bits_writer_write1(bw, (uint8_t)bit);
            }
        }
        i += n;
    }
}

uint8_t* bits_writer_take_buffer(bits_writer* bw)
{
    uint8_t* pbuf = bw->m_buf;
    bw->m_buf = NULL;
    bw->m_bit_capacity = 0;
    bw->m_bit_cnt = 0;
    bw->m_zeros = 0;
    return pbuf;
}
