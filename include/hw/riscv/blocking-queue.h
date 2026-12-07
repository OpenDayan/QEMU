#ifndef BLOCKING_QUEUE_H
#define BLOCKING_QUEUE_H

#include <pthread.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

static inline void dayan_bq_cpu_pause(void) {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    __asm__ __volatile__("yield" ::: "memory");
#endif
}

#define DEFINE_BLOCKING_QUEUE(T, QUEUE_NAME) \
\
typedef struct QUEUE_NAME##_s { \
    T *data; \
    int capacity; \
    int front; \
    int rear; \
    int count; \
    int waiters_empty; \
    int waiters_full; \
    bool closed; \
    pthread_mutex_t lock; \
    pthread_cond_t not_full; \
    pthread_cond_t not_empty; \
} QUEUE_NAME##_t; \
\
static inline int QUEUE_NAME##_init(QUEUE_NAME##_t *q, int capacity) { \
    if (capacity <= 0) return -1; \
    q->capacity = capacity; \
    q->front = 0; \
    q->rear = 0; \
    q->count = 0; \
    q->waiters_empty = 0; \
    q->waiters_full = 0; \
    q->closed = false; \
    q->data = (T *)malloc(sizeof(T) * capacity); \
    if (!q->data) return -1; \
    if (pthread_mutex_init(&q->lock, NULL) != 0) { \
        free(q->data); \
        return -1; \
    } \
    if (pthread_cond_init(&q->not_full, NULL) != 0) { \
        pthread_mutex_destroy(&q->lock); \
        free(q->data); \
        return -1; \
    } \
    if (pthread_cond_init(&q->not_empty, NULL) != 0) { \
        pthread_mutex_destroy(&q->lock); \
        pthread_cond_destroy(&q->not_full); \
        free(q->data); \
        return -1; \
    } \
    return 0; \
} \
\
static inline void QUEUE_NAME##_destroy(QUEUE_NAME##_t *q) { \
    free(q->data); \
    pthread_mutex_destroy(&q->lock); \
    pthread_cond_destroy(&q->not_full); \
    pthread_cond_destroy(&q->not_empty); \
} \
\
static inline void QUEUE_NAME##_put(QUEUE_NAME##_t *q, T value) { \
    pthread_mutex_lock(&q->lock); \
    while (!q->closed && q->count == q->capacity) { \
        q->waiters_full++; \
        pthread_cond_wait(&q->not_full, &q->lock); \
        q->waiters_full--; \
    } \
    if (q->closed) { \
        pthread_mutex_unlock(&q->lock); \
        return; \
    } \
    q->data[q->rear] = value; \
    q->rear = (q->rear + 1) % q->capacity; \
    __atomic_store_n(&q->count, q->count + 1, __ATOMIC_RELEASE); \
    bool wake = q->waiters_empty > 0; \
    pthread_mutex_unlock(&q->lock); \
    if (wake) { \
        pthread_cond_signal(&q->not_empty); \
    } \
} \
\
static inline bool QUEUE_NAME##_wait_take(QUEUE_NAME##_t *q, T *value) { \
    for (int spin = 0; spin < 256; ++spin) { \
        if (__atomic_load_n(&q->count, __ATOMIC_ACQUIRE) > 0 || \
            __atomic_load_n(&q->closed, __ATOMIC_ACQUIRE)) { \
            break; \
        } \
        dayan_bq_cpu_pause(); \
    } \
    pthread_mutex_lock(&q->lock); \
    while (!q->closed && q->count == 0) { \
        q->waiters_empty++; \
        pthread_cond_wait(&q->not_empty, &q->lock); \
        q->waiters_empty--; \
    } \
    if (q->closed) { \
        pthread_mutex_unlock(&q->lock); \
        return false; \
    } \
    *value = q->data[q->front]; \
    q->front = (q->front + 1) % q->capacity; \
    __atomic_store_n(&q->count, q->count - 1, __ATOMIC_RELEASE); \
    bool wake = q->waiters_full > 0; \
    pthread_mutex_unlock(&q->lock); \
    if (wake) { \
        pthread_cond_signal(&q->not_full); \
    } \
    return true; \
} \
 \
static inline T QUEUE_NAME##_take(QUEUE_NAME##_t *q) { \
    T value = {0}; \
    QUEUE_NAME##_wait_take(q, &value); \
    return value; \
} \
 \
static inline void QUEUE_NAME##_close(QUEUE_NAME##_t *q) { \
    pthread_mutex_lock(&q->lock); \
    __atomic_store_n(&q->closed, true, __ATOMIC_RELEASE); \
    pthread_cond_broadcast(&q->not_full); \
    pthread_cond_broadcast(&q->not_empty); \
    pthread_mutex_unlock(&q->lock); \
} \
\
static inline int QUEUE_NAME##_try_put(QUEUE_NAME##_t *q, T value) { \
    int result = 0; \
    bool wake = false; \
    pthread_mutex_lock(&q->lock); \
    if (!q->closed && q->count < q->capacity) { \
        q->data[q->rear] = value; \
        q->rear = (q->rear + 1) % q->capacity; \
        __atomic_store_n(&q->count, q->count + 1, __ATOMIC_RELEASE); \
        wake = q->waiters_empty > 0; \
        result = 1; \
    } \
    pthread_mutex_unlock(&q->lock); \
    if (wake) { \
        pthread_cond_signal(&q->not_empty); \
    } \
    return result; \
} \
\
static inline int QUEUE_NAME##_try_take(QUEUE_NAME##_t *q, T *value) { \
    int result = 0; \
    bool wake = false; \
    pthread_mutex_lock(&q->lock); \
    if (!q->closed && q->count > 0) { \
        *value = q->data[q->front]; \
        q->front = (q->front + 1) % q->capacity; \
        __atomic_store_n(&q->count, q->count - 1, __ATOMIC_RELEASE); \
        wake = q->waiters_full > 0; \
        result = 1; \
    } \
    pthread_mutex_unlock(&q->lock); \
    if (wake) { \
        pthread_cond_signal(&q->not_full); \
    } \
    return result; \
} \
\
static inline int QUEUE_NAME##_size(QUEUE_NAME##_t *q) { \
    int size; \
    pthread_mutex_lock(&q->lock); \
    size = q->count; \
    pthread_mutex_unlock(&q->lock); \
    return size; \
} \
\
static inline int QUEUE_NAME##_is_empty(QUEUE_NAME##_t *q) { \
    int empty; \
    pthread_mutex_lock(&q->lock); \
    empty = (q->count == 0); \
    pthread_mutex_unlock(&q->lock); \
    return empty; \
} \
\
static inline int QUEUE_NAME##_is_full(QUEUE_NAME##_t *q) { \
    int full; \
    pthread_mutex_lock(&q->lock); \
    full = (q->count == q->capacity); \
    pthread_mutex_unlock(&q->lock); \
    return full; \
} \
\
static inline void QUEUE_NAME##_clear(QUEUE_NAME##_t *q) { \
    pthread_mutex_lock(&q->lock); \
    q->front = 0; \
    q->rear = 0; \
    __atomic_store_n(&q->count, 0, __ATOMIC_RELEASE); \
    bool wake = q->waiters_full > 0; \
    pthread_mutex_unlock(&q->lock); \
    if (wake) { \
        pthread_cond_broadcast(&q->not_full); \
    } \
}

#endif // BLOCKING_QUEUE_H
