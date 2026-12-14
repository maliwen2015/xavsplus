//======================================================================================================================
// threading.h - 平台抽象同步原语
//
// 封装 Windows CRITICAL_SECTION + POSIX pthread, 为 WPP 多线程编码提供:
//   - mutex / condition variable / thread / atomic
//
// 参照解码器 avsplus.c:50-101 的平台抽象层设计
//======================================================================================================================
#ifndef XAVSPLUS_THREADING_H
#define XAVSPLUS_THREADING_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//======================================================================================================================
// 平台类型定义
//======================================================================================================================
#ifdef _WIN32
#include <windows.h>
typedef CRITICAL_SECTION xavsplus_mutex_t;
typedef CONDITION_VARIABLE xavsplus_cond_t;
typedef HANDLE xavsplus_thread_t;
#else
#include <pthread.h>
typedef pthread_mutex_t xavsplus_mutex_t;
typedef pthread_cond_t xavsplus_cond_t;
typedef pthread_t xavsplus_thread_t;
#endif

//======================================================================================================================
// Atomic (volatile long + 平台原子操作)
//======================================================================================================================
typedef volatile long xavsplus_atomic_t;

int  xavsplus_atomic_load(const xavsplus_atomic_t* p);
void xavsplus_atomic_store(xavsplus_atomic_t* p, int v);
int  xavsplus_atomic_inc(xavsplus_atomic_t* p);
int  xavsplus_atomic_add(xavsplus_atomic_t* p, int v);
int  xavsplus_atomic_dec(xavsplus_atomic_t* p);

//======================================================================================================================
// Mutex
//======================================================================
void xavsplus_mutex_init(xavsplus_mutex_t* m);
void xavsplus_mutex_destroy(xavsplus_mutex_t* m);
void xavsplus_mutex_lock(xavsplus_mutex_t* m);
void xavsplus_mutex_unlock(xavsplus_mutex_t* m);

//======================================================================================================================
// Condition variable
//======================================================================
void xavsplus_cond_init(xavsplus_cond_t* c);
void xavsplus_cond_destroy(xavsplus_cond_t* c);
void xavsplus_cond_wait(xavsplus_cond_t* c, xavsplus_mutex_t* m);
void xavsplus_cond_signal(xavsplus_cond_t* c);
void xavsplus_cond_broadcast(xavsplus_cond_t* c);

//======================================================================================================================
// Thread
//======================================================================
typedef void* (*xavsplus_thread_func_t)(void* arg);

// 创建线程, 返回 0=成功
int  xavsplus_thread_create(xavsplus_thread_t* t, xavsplus_thread_func_t func, void* arg);

// 等待线程结束
void xavsplus_thread_join(xavsplus_thread_t* t);

//======================================================================================================================
// 自旋等待辅助
//======================================================================
// CPU 空转提示 (x86 PAUSE / 其它架构编译器屏障)
void xavsplus_cpu_relax(void);

#ifdef __cplusplus
}
#endif

#endif // XAVSPLUS_THREADING_H