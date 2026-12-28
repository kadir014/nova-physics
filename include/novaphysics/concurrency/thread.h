/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONCURRENCY_THREAD_H
#define NOVAPHYSICS_CONCURRENCY_THREAD_H

#include "novaphysics/internal.h"


/**
 * @brief Returns the number of logical processors available.
 * 
 * Returns value is the number of logical processors (hardware threads), not
 * actual physical cores.
 * 
 * For example, a CPU with 6 physical cores and 2-way SMT would report 12.
 * 
 * @return size_t 
 */
size_t nv_get_cpu_count();


/**
 * @brief Opaque joinable thread type.
 */
typedef struct nvThread nvThread;

/**
 * @brief Entry point for a thread created with @ref nvThread_new().
 *
 * @param user_arg User argument.
 * @returns Return value that can be obtained through @ref nvThread_join().
 */
typedef void *( *nvThreadFunc)(void *user_arg);

/**
 * @brief Create a new joinable thread.
 * 
 * The thread begins executing immediately. Every successfully created thread
 * must be joined and then freed.
 * 
 * @param func Thread entry point.
 * @param user_arg Optional user argument.
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvThread *nvThread_new(nvThreadFunc func, void *user_arg);

/**
 * @brief Free a thread.
 * 
 * The thread must be already joined. Calling this function before joining or
 * while it's still running the entry routine is undefined behavior.
 * 
 * It's safe to pass `NULL` to this function.
 * 
 * @param thread Thread.
 */
void nvThread_free(nvThread *thread);

/**
 * @brief Waits for the thread to terminate and retrieves its return value.
 * 
 * The thread must not have been joined before.
 * 
 * @param thread Thread.
 * @param result Optional output for thread's function's return value.
 * @return Non-zero on error. Use @ref nv_get_error to get more information.
 */
int nvThread_join(nvThread *thread, void **result);


#endif // NOVAPHYSICS_CONCURRENCY_THREAD_H