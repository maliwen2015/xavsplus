//======================================================================================================================
// frame.c - Frame management implementation
//======================================================================================================================
#include "frame.h"
#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#endif

//======================================================================================================================
// 大块内存缓存 (按字节数精确匹配回收)
//
//   frame_malloc 在返回指针前留 16 字节块头, 记录原始对齐基址与实际字节数,
//   frame_free 依块头把块放回缓存而不是归还系统, 从而复用已驻留的物理页。
//   所有使用者都会完整覆写或 memset 分配到的缓冲 (planes/pad/hpel 均如此),
//   因此复用旧的脏数据对编码结果无影响。
//
//   缓存容量有上限 (条目数 + 总字节数), 超限时淘汰最久未用的块。
//======================================================================
#define FRAME_BUF_MAX_SLOTS   64
#define FRAME_BUF_MAX_BYTES   (192u * 1024u * 1024u)

typedef struct
{
    void*  base;      // 原始对齐分配指针
    size_t bytes;     // 有效字节数 (不含块头)
} frame_buf_hdr;

// 块头固定 16 字节 (x64 下 8+8), 保证返回指针仍保持 16 字节对齐
typedef char frame_buf_hdr_size_check[(sizeof(frame_buf_hdr) <= 16) ? 1 : -1];

static void*  s_buf_base[FRAME_BUF_MAX_SLOTS];
static size_t s_buf_bytes[FRAME_BUF_MAX_SLOTS];
static int    s_buf_count;
static size_t s_buf_total;
static volatile int s_buf_lock;

static void frame_buf_lock(void)
{
    while (__atomic_test_and_set(&s_buf_lock, __ATOMIC_ACQUIRE))
    {
        // 临界区极短 (每帧仅数十次), 自旋即可
    }
}

static void frame_buf_unlock(void)
{
    __atomic_clear(&s_buf_lock, __ATOMIC_RELEASE);
}

static void* frame_buf_raw_alloc(size_t bytes)
{
#ifdef _WIN32
    return _aligned_malloc(bytes, 16);
#else
    void* ptr = NULL;
    if (posix_memalign(&ptr, 16, bytes) != 0)
        return NULL;
    return ptr;
#endif
}

static void frame_buf_raw_free(void* ptr)
{
#ifdef _WIN32
    _aligned_free(ptr);
#else
    free(ptr);
#endif
}

//======================================================================================================================
// 守卫页调试模式 (env XAVSPLUS_FRAME_GUARD=1)
//
//   把每个帧缓冲的起点放到页边界, 前面紧邻一个 PAGE_NOACCESS 守卫页:
//   任何"读/写到缓冲起点之前"的越界访问都会立即在该处 SIGSEGV, 而不是等到某次
//   堆布局变化才随机崩 (这正是 analyse_satd_cost 上/左边界越界读的暴露方式)。
//   尾部守卫页在向上取整的页边界, 因此超过一页的越界写同样会命中。
//
//   仅在调试时启用 (默认关闭, 不影响码流与性能): 每次分配都是独立的
//   VirtualAlloc, 不复用缓存。
//======================================================================
#if defined(_WIN32)
static int frame_guard_mode(void)
{
    static int s_mode = -1;
    if (s_mode < 0)
    {
        const char* e = getenv("XAVSPLUS_FRAME_GUARD");
        s_mode = (e && e[0] == '1') ? 1 : 0;
    }
    return s_mode;
}

static size_t frame_guard_page(void)
{
    static size_t s_page;
    if (!s_page)
    {
        SYSTEM_INFO si;
        GetSystemInfo(&si);
        s_page = si.dwPageSize;
    }
    return s_page;
}

// 布局: [守卫页][数据 … 向上取整到页][守卫页]
// 数据起点即页边界且紧邻前守卫页 → 任何"读/写缓冲起点之前"的访问立即 SIGSEGV;
// 尾部守卫页捕获超过尾部余量的越界写。返回指针天然页对齐 (满足 16 字节对齐)。
static void* frame_guard_alloc(size_t bytes)
{
    size_t page = frame_guard_page();
    size_t body = ((bytes + page - 1) / page) * page;
    size_t total = body + 2 * page;

    unsigned char* mem = (unsigned char*)VirtualAlloc(NULL, total,
                                                      MEM_RESERVE | MEM_COMMIT,
                                                      PAGE_NOACCESS);
    if (!mem)
        return NULL;
    DWORD old = 0;
    if (!VirtualProtect(mem + page, body, PAGE_READWRITE, &old))
    {
        VirtualFree(mem, 0, MEM_RELEASE);
        return NULL;
    }
    return mem + page;
}

static void frame_guard_free(void* ptr)
{
    VirtualFree((char*)ptr - frame_guard_page(), 0, MEM_RELEASE);
}
#endif

void* frame_malloc(int size)
{
    if (size <= 0)
        return NULL;

#if defined(_WIN32)
    if (frame_guard_mode())
        return frame_guard_alloc((size_t)size);
#endif

    size_t bytes = (size_t)size;

    // 1. 先在缓存中找同尺寸块
    void* base = NULL;
    frame_buf_lock();
    for (int i = 0; i < s_buf_count; i++)
    {
        if (s_buf_bytes[i] == bytes)
        {
            base = s_buf_base[i];
            // 尾部块前移覆盖被取走的槽位 (顺序无关)
            s_buf_base[i]  = s_buf_base[s_buf_count - 1];
            s_buf_bytes[i] = s_buf_bytes[s_buf_count - 1];
            s_buf_count--;
            s_buf_total -= bytes;
            break;
        }
    }
    frame_buf_unlock();

    // 2. 缓存未命中: 向系统申请 (块头 + 数据)
    if (!base)
    {
        base = frame_buf_raw_alloc(bytes + sizeof(frame_buf_hdr));
        if (!base)
            return NULL;
    }

    frame_buf_hdr* hdr = (frame_buf_hdr*)base;
    hdr->base  = base;
    hdr->bytes = bytes;
    return (char*)base + sizeof(frame_buf_hdr);
}

void frame_free(void* ptr)
{
    if (!ptr)
        return;

#if defined(_WIN32)
    if (frame_guard_mode())   // 守卫页分配: 数据指针前恰为一页
    {
        frame_guard_free(ptr);
        return;
    }
#endif

    frame_buf_hdr* hdr = (frame_buf_hdr*)((char*)ptr - sizeof(frame_buf_hdr));
    void*  base  = hdr->base;
    size_t bytes = hdr->bytes;
    if (!base)
        return;

    // 回收到缓存; 超过上限则直接归还系统
    int cached = 0;
    frame_buf_lock();
    if (s_buf_count < FRAME_BUF_MAX_SLOTS &&
        s_buf_total + bytes <= FRAME_BUF_MAX_BYTES)
    {
        s_buf_base[s_buf_count]  = base;
        s_buf_bytes[s_buf_count] = bytes;
        s_buf_count++;
        s_buf_total += bytes;
        cached = 1;
    }
    frame_buf_unlock();

    if (!cached)
        frame_buf_raw_free(base);
}

void frame_buf_cache_flush(void)
{
    frame_buf_lock();
    for (int i = 0; i < s_buf_count; i++)
        frame_buf_raw_free(s_buf_base[i]);
    s_buf_count = 0;
    s_buf_total = 0;
    frame_buf_unlock();
}

enc_frame* frame_create(int width, int height, int chroma_format)
{
    enc_frame* frame = (enc_frame*)calloc(1, sizeof(enc_frame));
    if (!frame)
        return NULL;

    if (frame_alloc_planes(frame, width, height, chroma_format) != 0)
    {
        free(frame);
        return NULL;
    }

    frame->ref_cnt = 1;
    frame->in_use = 0;
    return frame;
}

enc_frame* frame_retain(enc_frame* frame)
{
    if (frame)
        __atomic_add_fetch(&frame->ref_cnt, 1, __ATOMIC_ACQ_REL);
    return frame;
}

void frame_release(enc_frame* frame)
{
    if (!frame)
        return;
    // 原子递减: 帧级并行下 worker (编码期持有参考) 与调度器 (延迟释放) 可能并发
    if (__atomic_sub_fetch(&frame->ref_cnt, 1, __ATOMIC_ACQ_REL) <= 0)
    {
        frame_free_planes(frame);
        free(frame->bitstream);
        free(frame->col_mvs);
        free(frame);
    }
}

int frame_alloc_hpel_ex(enc_frame* frame, int pad, int zero_init)
{
    if (frame->hpel[0])
        return 0;
    int stride = frame->width + 2 * pad;
    size_t i16_bytes = (size_t)stride * (frame->height + 2 * pad) * sizeof(int16_t);
    size_t u8_bytes = (size_t)stride * (frame->height + 2 * pad);
    for (int i = 0; i < 3; i++)
    {
        frame->hpel[i] = (int16_t*)frame_malloc(i16_bytes);
        frame->hpel8[i] = (uint8_t*)frame_malloc(u8_bytes);
        if (!frame->hpel[i] || !frame->hpel8[i])
        {
            for (int j = 0; j < 3; j++)
            {
                if (frame->hpel[j]) { frame_free(frame->hpel[j]); frame->hpel[j] = NULL; }
                if (frame->hpel8[j]) { frame_free(frame->hpel8[j]); frame->hpel8[j] = NULL; }
            }
            return -1;
        }
        if (zero_init)
        {
            memset(frame->hpel[i], 0, i16_bytes);
            memset(frame->hpel8[i], 0, u8_bytes);
        }
    }
    frame->hpel_stride = stride;
    return 0;
}

int frame_alloc_hpel(enc_frame* frame, int pad)
{
    return frame_alloc_hpel_ex(frame, pad, 1);
}

int frame_alloc_pad(enc_frame* frame, int mb_width, int mb_height, int pad)
{
    if (frame->pad[0])
        return 0;
    // 尺寸约定与原 encoder 打开时的 ctx->ref_pad 分配一致 (encoder.c)
    int lw = mb_width * 16 + 2 * pad;
    int lh = mb_height * 16 + 2 * pad;
    int cw = ((mb_width * 8 + 15) & ~15) + 2 * pad;
    int ch = ((mb_height * 8 + 15) & ~15) + 2 * pad;
    frame->pad[0] = (uint8_t*)frame_malloc((size_t)lw * lh);
    frame->pad[1] = (uint8_t*)frame_malloc((size_t)cw * ch);
    frame->pad[2] = (uint8_t*)frame_malloc((size_t)cw * ch);
    if (!frame->pad[0] || !frame->pad[1] || !frame->pad[2])
    {
        for (int i = 0; i < 3; i++)
        {
            if (frame->pad[i])
            {
                frame_free(frame->pad[i]);
                frame->pad[i] = NULL;
            }
        }
        return -1;
    }
    frame->pad_stride[0] = lw;
    frame->pad_stride[1] = cw;
    frame->pad_stride[2] = cw;
    return 0;
}

void frame_destroy(enc_frame* frame)
{
    if (!frame)
        return;
    frame_free_planes(frame);
    free(frame->bitstream);
    free(frame->col_mvs);
    free(frame);
}

// 场编码参考场平面分配 (尺寸约定与原 encoder 打开时 ctx->ref_pad_field 分配一致)
int frame_alloc_field_pad(enc_frame* frame, int width, int coded_height, int parity, int pad)
{
    if (parity < 0 || parity > 1)
        return -1;
    if (frame->field_pad[parity][0])
        return 0;
    int lw = width + 2 * pad;
    int lh = coded_height / 2 + 2 * pad;                        // 场高度
    int cw = ((width / 2 + 15) & ~15) + 2 * pad;
    int ch = ((coded_height / 4 + 15) & ~15) + 2 * pad;          // 色度场高度 (4:2:0)
    frame->field_pad[parity][0] = (uint8_t*)frame_malloc((size_t)lw * lh);
    frame->field_pad[parity][1] = (uint8_t*)frame_malloc((size_t)cw * ch);
    frame->field_pad[parity][2] = (uint8_t*)frame_malloc((size_t)cw * ch);
    if (!frame->field_pad[parity][0] || !frame->field_pad[parity][1] ||
        !frame->field_pad[parity][2])
    {
        for (int i = 0; i < 3; i++)
        {
            if (frame->field_pad[parity][i])
            {
                frame_free(frame->field_pad[parity][i]);
                frame->field_pad[parity][i] = NULL;
            }
        }
        return -1;
    }
    frame->field_pad_stride[parity][0] = lw;
    frame->field_pad_stride[parity][1] = cw;
    frame->field_pad_stride[parity][2] = cw;
    return 0;
}

int frame_alloc_planes(enc_frame* frame, int width, int height, int chroma_format)
{
    // Align width to 16 for luma, 8 for chroma
    int luma_stride = (width + 15) & ~15;
    int chroma_w, chroma_h;

    if (chroma_format == 2) // 4:2:2
    {
        chroma_w = (width + 7) & ~7;
        chroma_h = height;
    }
    else // 4:2:0
    {
        chroma_w = (width + 15) >> 1;
        chroma_w = (chroma_w + 7) & ~7;
        chroma_h = (height + 1) >> 1;
    }

    int chroma_stride = (chroma_w + 15) & ~15;

    frame->planes[0] = (uint8_t*)frame_malloc(luma_stride * (height + 16));
    frame->planes[1] = (uint8_t*)frame_malloc(chroma_stride * (chroma_h + 16));
    frame->planes[2] = (uint8_t*)frame_malloc(chroma_stride * (chroma_h + 16));

    if (!frame->planes[0] || !frame->planes[1] || !frame->planes[2])
    {
        frame_free_planes(frame);
        return -1;
    }

    memset(frame->planes[0], 0, luma_stride * (height + 16));
    memset(frame->planes[1], 128, chroma_stride * (chroma_h + 16));
    memset(frame->planes[2], 128, chroma_stride * (chroma_h + 16));

    frame->width = width;
    frame->height = height;
    frame->strides[0] = luma_stride;
    frame->strides[1] = chroma_stride;
    frame->strides[2] = chroma_stride;
    frame->chroma_width = chroma_w;
    frame->chroma_height = chroma_h;

    return 0;
}

void frame_free_planes(enc_frame* frame)
{
    for (int i = 0; i < 3; i++)
    {
        if (frame->hpel[i])
        {
            frame_free(frame->hpel[i]);
            frame->hpel[i] = NULL;
        }
        if (frame->hpel8[i])
        {
            frame_free(frame->hpel8[i]);
            frame->hpel8[i] = NULL;
        }
    }
    frame->hpel_ready = 0;
    for (int i = 0; i < 3; i++)
    {
        if (frame->pad[i])
        {
            frame_free(frame->pad[i]);
            frame->pad[i] = NULL;
        }
    }
    frame->pad_ready = 0;
    for (int p = 0; p < 2; p++)
    {
        for (int i = 0; i < 3; i++)
        {
            if (frame->field_pad[p][i])
            {
                frame_free(frame->field_pad[p][i]);
                frame->field_pad[p][i] = NULL;
            }
        }
        frame->field_pad_ready[p] = 0;
    }
    for (int i = 0; i < 3; i++)
    {
        if (frame->planes[i])
        {
            frame_free(frame->planes[i]);
            frame->planes[i] = NULL;
        }
    }
}

void frame_copy_from_picture(enc_frame* frame, const xavsplus_picture* pic)
{
    int luma_w = frame->width;
    int luma_h = frame->height;
    int chroma_w = frame->chroma_width;
    int chroma_h = frame->chroma_height;

    // Copy Y plane
    const uint8_t* src = pic->planes[0];
    uint8_t* dst = frame->planes[0];
    int src_stride = pic->strides[0];
    int dst_stride = frame->strides[0];

    for (int y = 0; y < luma_h; y++)
    {
        memcpy(dst + y * dst_stride, src + y * src_stride, luma_w);
    }

    // Copy chroma planes
    int chroma_src_w = (frame->width + 1) >> 1;
    if (frame->width == chroma_w)
        chroma_src_w = frame->width;

    for (int c = 1; c < 3; c++)
    {
        src = pic->planes[c];
        dst = frame->planes[c];
        src_stride = pic->strides[c];
        dst_stride = frame->strides[c];

        for (int y = 0; y < chroma_h; y++)
        {
            memcpy(dst + y * dst_stride, src + y * src_stride, chroma_src_w);
        }
    }

    //==================================================================
    // 8 对齐支持: 把边缘像素复制进 padding 区
    //   内部帧缓冲底部已 +16 行、宽度对齐到 16, 但 padding 区初始为
    //   0/128。当宽高仅为 8 的倍数 (如 1920x1080) 时, 底部/右侧的最后
    //   一个宏块只覆盖部分真实像素, 其余读 padding 区。此处复制边缘
    //   像素, 避免部分宏块读到 0 值产生错误编码。
    //==================================================================
    int mb_h = (frame->height + 15) >> 4;

    // 亮度右缘: 复制最后一列到 [width, strides)
    if (frame->width < frame->strides[0])
    {
        uint8_t* Y = frame->planes[0];
        int ys = frame->strides[0];
        for (int y = 0; y < frame->height; y++)
        {
            uint8_t last = Y[y * ys + frame->width - 1];
            for (int x = frame->width; x < ys; x++)
                Y[y * ys + x] = last;
        }
    }
    // 亮度底缘: 复制最后一行到 [height, mb_h*16)
    {
        uint8_t* Y = frame->planes[0];
        int ys = frame->strides[0];
        for (int y = frame->height; y < mb_h * 16; y++)
            memcpy(Y + y * ys, Y + (frame->height - 1) * ys, (size_t)ys);
    }

    // 色度右缘 + 底缘 (4:2:0 每宏块 8x8 色度)
    for (int c = 1; c < 3; c++)
    {
        uint8_t* P = frame->planes[c];
        int cs = frame->strides[c];
        int cw = (frame->width + 1) >> 1;   // 实际色度数据宽 (列数)
        int ch = frame->chroma_height;
        if (cw < cs)
        {
            for (int y = 0; y < ch; y++)
            {
                uint8_t last = P[y * cs + cw - 1];
                for (int x = cw; x < cs; x++)
                    P[y * cs + x] = last;
            }
        }
        for (int y = ch; y < mb_h * 8; y++)
            memcpy(P + y * cs, P + (ch - 1) * cs, (size_t)cs);
    }
}

void frame_copy_to_picture(const enc_frame* frame, xavsplus_picture* pic)
{
    // Not typically needed for encoder, but useful for debugging
    pic->width = frame->width;
    pic->height = frame->height;
    for (int i = 0; i < 3; i++)
    {
        pic->planes[i] = frame->planes[i];
        pic->strides[i] = frame->strides[i];
    }
}

int frame_alloc_bitstream(enc_frame* frame, int capacity)
{
    if (frame->bitstream_cap >= capacity)
    {
        frame->bitstream_len = 0;
        return 0;
    }

    free(frame->bitstream);
    frame->bitstream = (uint8_t*)malloc(capacity);
    if (!frame->bitstream)
        return -1;

    frame->bitstream_cap = capacity;
    frame->bitstream_len = 0;
    return 0;
}

int frame_alloc_col_mvs(enc_frame* frame, int mb_count)
{
    if (frame->col_mvs)
        return 0;
    frame->col_mvs = (enc_col_mvs*)calloc(mb_count, sizeof(enc_col_mvs));
    if (!frame->col_mvs)
        return -1;
    // 初始化: 所有 ref_idx 设为 -1 (表示 I 宏块, 无可用 MV)
    for (int i = 0; i < mb_count; i++)
    {
        for (int j = 0; j < 4; j++)
            frame->col_mvs[i].ref_idxs[j] = -1;
    }
    return 0;
}

//======================================================================================================================
// Frame pool

void frame_pool_init(frame_pool* pool, int width, int height, int chroma_format)
{
    pool->frames = NULL;
    pool->count = 0;
    pool->capacity = 0;
    pool->width = width;
    pool->height = height;
    pool->chroma_format = chroma_format;
}

void frame_pool_destroy(frame_pool* pool)
{
    for (int i = 0; i < pool->count; i++)
    {
        if (pool->frames[i])
            frame_destroy(pool->frames[i]);
    }
    free(pool->frames);
    pool->frames = NULL;
    pool->count = 0;
    pool->capacity = 0;
}

enc_frame* frame_pool_get(frame_pool* pool)
{
    // Try to find an unused frame
    for (int i = 0; i < pool->count; i++)
    {
        if (pool->frames[i] && !pool->frames[i]->in_use)
        {
            pool->frames[i]->in_use = 1;
            pool->frames[i]->bitstream_len = 0;
            pool->frames[i]->ref_cnt = 1;
            // 帧内容将被新图像覆盖, 旧的 hpel 平面失效 (延迟重算)
            pool->frames[i]->hpel_ready = 0;
            // pad 同理失效 (内容由下次 ensure 全量重建)
            pool->frames[i]->pad_ready = 0;
            return pool->frames[i];
        }
    }

    // Create new frame
    enc_frame* frame = frame_create(pool->width, pool->height, pool->chroma_format);
    if (!frame)
        return NULL;

    // Add to pool
    if (pool->count >= pool->capacity)
    {
        int new_cap = pool->capacity > 0 ? pool->capacity * 2 : 4;
        enc_frame** new_frames = (enc_frame**)realloc(pool->frames, new_cap * sizeof(enc_frame*));
        if (!new_frames)
        {
            frame_destroy(frame);
            return NULL;
        }
        pool->frames = new_frames;
        pool->capacity = new_cap;
    }

    pool->frames[pool->count++] = frame;
    frame->in_use = 1;
    return frame;
}

void frame_pool_release(frame_pool* pool, enc_frame* frame)
{
    (void)pool;
    if (frame)
        frame->in_use = 0;
}
