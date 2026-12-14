//======================================================================================================================
// bitstream.h - Bitstream writer for AVS+ encoder
// Includes pseudo-startcode prevention (standard appendix A)
//======================================================================================================================
#ifndef XAVSPLUS_BITSTREAM_H
#define XAVSPLUS_BITSTREAM_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

//======================================================================================================================
// Big-endian bitstream writer
typedef struct bits_writer
{
    uint8_t* m_buf;
    int      m_bit_capacity;    // buffer capacity in bits
    int      m_bit_cnt;         // current written bits count
    int      m_zeros;           // consecutive zero bit count (for pseudo-SC prevention)
    int      m_prevent;         // enable pseudo-startcode prevention
} bits_writer;

// Initialize writer (no buffer allocated)
void bits_writer_init(bits_writer* bw);

// Destroy writer and free buffer
void bits_writer_destroy(bits_writer* bw);

// Reset writer: allocate/resize buffer, clear data
// bit_capacity = 0 frees the buffer
void bits_writer_reset(bits_writer* bw, int bit_capacity);

// Reserve buffer capacity (bits), preserving existing data
void bits_writer_reserve(bits_writer* bw, int bit_capacity);

// Get inner buffer
static inline const uint8_t* bits_writer_buffer(const bits_writer* bw) { return bw->m_buf; }
static inline uint8_t* bits_writer_buffer_mut(bits_writer* bw) { return bw->m_buf; }

// Current bits written
static inline int bits_writer_bits(const bits_writer* bw) { return bw->m_bit_cnt; }

// Current bytes written (rounded up)
static inline int bits_writer_bytes(const bits_writer* bw) { return (bw->m_bit_cnt + 7) >> 3; }

// Clear existing data (keep buffer)
void bits_writer_clear(bits_writer* bw);

// Enable/disable pseudo-startcode prevention (for non-header data)
void bits_writer_set_prevent(bits_writer* bw, int enable);

// Write one bit (0/1)
void bits_writer_write1(bits_writer* bw, uint8_t bit);

// Write least significant bit_count bits of value
void bits_writer_write_bits(bits_writer* bw, uint32_t value, int bit_count);

// Write order 0 unsigned exp-golomb value (ue(v))
void bits_writer_write_ue(bits_writer* bw, uint32_t value);

// Write order 0 signed exp-golomb value (se(v))
void bits_writer_write_se(bits_writer* bw, int32_t value);

// Write order k exp-golomb value (ce(v))
void bits_writer_write_egk(bits_writer* bw, uint32_t value, int k);

// Make next write position byte aligned (pad with 1s)
void bits_writer_make_byte_aligned(bits_writer* bw);

// Write a 32-bit start code (0x000001XX)
void bits_writer_write_start_code(bits_writer* bw, uint8_t code);

// Append raw byte data
void bits_writer_append_bytes(bits_writer* bw, const uint8_t* data, int size);

// Append raw bits (bit_cnt bits from src, MSB-first) at current write position (no byte align)
void bits_writer_append_bits(bits_writer* bw, const uint8_t* src, int src_bit_cnt);

// Take inner buffer (caller owns it), writer is reset
uint8_t* bits_writer_take_buffer(bits_writer* bw);

//======================================================================================================================
// Write helper: fixed bits f(n)
static inline void bits_writer_write_f(bits_writer* bw, uint32_t value, int n)
{
    bits_writer_write_bits(bw, value, n);
}

// Write reserved bits r(n) - all zeros
static inline void bits_writer_write_r(bits_writer* bw, int n)
{
    bits_writer_write_bits(bw, 0, n);
}

// Write unsigned u(n)
static inline void bits_writer_write_u(bits_writer* bw, uint32_t value, int n)
{
    bits_writer_write_bits(bw, value, n);
}

// Write marker bit (always 1)
static inline void bits_writer_write_marker(bits_writer* bw)
{
    bits_writer_write1(bw, 1);
}

#endif // XAVSPLUS_BITSTREAM_H