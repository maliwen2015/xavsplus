//======================================================================================================================
// threading.c - 平台抽象同步原语实现
//
// Windows: CRITICAL_SECTION + CONDITION_VARIABLE + _beginthreadex + Interlocked*
// POSIX:   pthread_mutex_t + pthread_cond_t + pthread_create + __sync_*
//======================================================================================================================
#include "threading.h"

#ifdef _WIN32
#include <process.h>   // _beginthreadex
#include <intrin.h>    // _mm_pause (MSVC)
#endif

//======================================================================================================================
// Atomic
//======================================================================
int xavsplus_atomic_load(const xavsplus_atomic_t* p)
{
#ifdef _WIN32
    return *(volatile const LONG*)p;
#else
    return __sync_add_and_fetch((xavsplus_atomic_t*)p, 0);
#endif
}

void xavsplus_atomic_store(xavsplus_atomic_t* p, int v)
{
#ifdef _WIN32
    InterlockedExchange((volatile LONG*)p, (LONG)v);
#else
    __sync_lock_test_and_set(p, (long)v);
#endif
}

int xavsplus_atomic_inc(xavsplus_atomic_t* p)
{
#ifdef _WIN32
    return InterlockedIncrement((volatile LONG*)p);
#else
    return __sync_add_and_fetch(p, 1);
#endif
}

int xavsplus_atomic_add(xavsplus_atomic_t* p, int v)
{
#ifdef _WIN32
    return InterlockedExchangeAdd((volatile LONG*)p, (LONG)v) + v;
#else
    return __sync_add_and_fetch(p, v);
#endif
}

int xavsplus_atomic_dec(xavsplus_atomic_t* p)
{
#ifdef _WIN32
    return InterlockedDecrement((volatile LONG*)p);
#else
    return __sync_sub_and_fetch(p, 1);
#endif
}

//======================================================================================================================
// 自旋等待辅助
//======================================================================
void xavsplus_cpu_relax(void)
{
#if defined(__i386__) || defined(__x86_64__) || defined(_M_IX86) || defined(_M_X64)
#if defined(_MSC_VER)
    _mm_pause();
#else
    __builtin_ia32_pause();
#endif
#else
    __asm__ __volatile__("" ::: "memory");
#endif
}

//======================================================================================================================
// Mutex
//======================================================================
void xavsplus_mutex_init(xavsplus_mutex_t* m)
{
#ifdef _WIN32
    InitializeCriticalSection(m);
#else
    pthread_mutex_init(m, NULL);
#endif
}

void xavsplus_mutex_destroy(xavsplus_mutex_t* m)
{
#ifdef _WIN32
    DeleteCriticalSection(m);
#else
    pthread_mutex_destroy(m);
#endif
}

void xavsplus_mutex_lock(xavsplus_mutex_t* m)
{
#ifdef _WIN32
    EnterCriticalSection(m);
#else
    pthread_mutex_lock(m);
#endif
}

void xavsplus_mutex_unlock(xavsplus_mutex_t* m)
{
#ifdef _WIN32
    LeaveCriticalSection(m);
#else
    pthread_mutex_unlock(m);
#endif
}

//======================================================================================================================
// Condition variable
//======================================================================
void xavsplus_cond_init(xavsplus_cond_t* c)
{
#ifdef _WIN32
    InitializeConditionVariable(c);
#else
    pthread_cond_init(c, NULL);
#endif
}

void xavsplus_cond_destroy(xavsplus_cond_t* c)
{
#ifdef _WIN32
    (void)c;
#else
    pthread_cond_destroy(c);
#endif
}

void xavsplus_cond_wait(xavsplus_cond_t* c, xavsplus_mutex_t* m)
{
#ifdef _WIN32
    SleepConditionVariableCS(c, m, INFINITE);
#else
    pthread_cond_wait(c, m);
#endif
}

void xavsplus_cond_signal(xavsplus_cond_t* c)
{
#ifdef _WIN32
    WakeConditionVariable(c);
#else
    pthread_cond_signal(c);
#endif
}

void xavsplus_cond_broadcast(xavsplus_cond_t* c)
{
#ifdef _WIN32
    WakeAllConditionVariable(c);
#else
    pthread_cond_broadcast(c);
#endif
}

//======================================================================================================================
// Thread
//======================================================================
#ifdef _WIN32
// Windows _beginthreadex 需要 unsigned __stdcall 签名, 用 heap 分配的 wrapper 转换
typedef struct
{
    xavsplus_thread_func_t func;
    void*             arg;
} xavsplus_thread_arg_t;

static unsigned __stdcall xavsplus_thread_wrapper(void* arg)
{
    xavsplus_thread_arg_t* targ = (xavsplus_thread_arg_t*)arg;
    void* ret = targ->func(targ->arg);
    free(targ);
    (void)ret;
    return 0;
}
#endif

int xavsplus_thread_create(xavsplus_thread_t* t, xavsplus_thread_func_t func, void* arg)
{
#ifdef _WIN32
    xavsplus_thread_arg_t* targ = (xavsplus_thread_arg_t*)malloc(sizeof(xavsplus_thread_arg_t));
    if (!targ)
        return -1;
    targ->func = func;
    targ->arg = arg;
    unsigned tid = 0;
    *t = (HANDLE)_beginthreadex(NULL, 0, &xavsplus_thread_wrapper, targ, 0, &tid);
    if (!*t)
    {
        free(targ);
        return -1;
    }
    return 0;
#else
    pthread_t tid;
    int err = pthread_create(&tid, NULL, func, arg);
    if (err != 0)
        return err;
    *t = tid;
    return 0;
#endif
}

void xavsplus_thread_join(xavsplus_thread_t* t)
{
#ifdef _WIN32
    if (*t)
    {
        WaitForSingleObject(*t, INFINITE);
        CloseHandle(*t);
        *t = NULL;
    }
#else
    if (*t)
    {
        pthread_join(*t, NULL);
        *t = 0;
    }
#endif
}
