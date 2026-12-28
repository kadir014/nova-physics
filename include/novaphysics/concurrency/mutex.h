/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONCURRENCY_MUTEX_H
#define NOVAPHYSICS_CONCURRENCY_MUTEX_H

#include "novaphysics/internal.h"


/**
 * @brief Opaque non-recursive mutex lock type.
 */
typedef struct nvMutex nvMutex;

/**
 * @brief Create a new non-recursive mutex.
 * 
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvMutex *nvMutex_new();

/**
 * @brief Free a mutex.
 * 
 * The mutex must not be locked and must not have any waiters.
 * 
 * It's safe to pass `NULL` to this function.
 * 
 * @param mutex Mutex.
 */
void nvMutex_free(nvMutex *mutex);

/**
 * @brief Lock a mutex, block until it is acquired.
 * 
 * The mutex is not recursive, locking it again from the same thread is undefined
 * behavior and may deadlock.
 * 
 * @param mutex Mutex.
 */
void nvMutex_lock(nvMutex *mutex);

/**
 * @brief Unlock a mutex.
 * 
 * The calling thread must own the mutex.
 * 
 * @param mutex Mutex.
 */
void nvMutex_unlock(nvMutex *mutex);

/**
 * @brief Attempts to lock a mutex without blocking.
 * 
 * @param mutex Mutex.
 * @return True if the mutex was acquired, false if it's already locked.
 */
nv_bool nvMutex_trylock(nvMutex *mutex);


#endif // NOVAPHYSICS_CONCURRENCY_MUTEX_H