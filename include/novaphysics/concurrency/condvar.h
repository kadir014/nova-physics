/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONCURRENCY_CONDVAR_H
#define NOVAPHYSICS_CONCURRENCY_CONDVAR_H

#include "novaphysics/internal.h"
#include "novaphysics/concurrency/mutex.h"


/**
 * @brief Opaque condition variable type.
 */
typedef struct nvCondVar nvCondVar;

/**
 * @brief Create a new condition variable.
 * 
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvCondVar *nvCondVar_new();

/**
 * @brief Free a condition variable.
 * 
 * The condition variable must not have any waiters.
 * 
 * It is safe to pass `NULL` to this function.
 * 
 * @param cond Condition variable.
 */
void nvCondVar_free(nvCondVar *condvar);

/**
 * @brief Wait until the condition variable is signalled or broadcasted.
 * 
 * The calling thread must own the mutex before calling this function. The mutex
 * is released while the thread waits and is reqacquird before the function returns.
 * 
 * Spurious wakeups are possible. Callers must re-check the condition they are
 * waiting for in a loop (instead of a singular if branch) after this function returns.
 * 
 * @param cond Condition variable.
 * @param mutex Mutex associated with the condition variable.
 * @return Non-zero on error. Use @ref nv_get_error to get more information.
 */
int nvCondVar_wait(nvCondVar *condvar, nvMutex *mutex);

/**
 * @brief Wakes at least one thread waiting on the condtion variable.
 * 
 * If no threads are waiting on it, this function has no effect.
 * 
 * @param condvar Condition variable.
 */
void nvCondVar_signal(nvCondVar *condvar);

/**
 * @brief Wakes all threads waiting on the condtion variable.
 * 
 * If no threads are waiting on it, this function has no effect.
 * 
 * @param condvar Condition variable.
 */
void nvCondVar_broadcast(nvCondVar *condvar);


#endif // NOVAPHYSICS_CONCURRENCY_CONDVAR_H