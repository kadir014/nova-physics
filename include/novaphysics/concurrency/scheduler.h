/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONCURRENCY_SCHEDULER_H
#define NOVAPHYSICS_CONCURRENCY_SCHEDULER_H

#include "novaphysics/internal.h"


/**
 * @brief Opaque thread-pool scheduler type.
 */
typedef struct nvScheduler nvScheduler;

/**
 * @brief Entry point for a task submitted to a scheduler via @ref nvScheduler_submit.
 *
 * @param arg User argument.
 */
typedef void (*nvSchedulerTaskFunc)(void *user_arg);

/**
 * @brief Create a new scheduler and start its worker threads immediately.
 * 
 * The scheduler owns a fixed pool of worker threads and a ready queue of
 * submitted tasks. Tasks are executed by the worker threads. The thread that
 * submits a task does not execute it.
 * 
 * Task execution order is not guaranteed, and so is completion order.
 * 
 * @param worker_count Number of worker threads to spawn.
 *                     Pass 0 to choose system's logical processor count.
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvScheduler *nvScheduler_new(size_t worker_count);

/**
 * @brief Shut down a scheduler and free its resources.
 * 
 * This function first waits for all tasks to be completed, joins the threads
 * and finally frees the scheduler.
 * 
 * It must not be called from a worker thread. Do not call other scheduler
 * methods while this one is running.
 * 
 * It's safe to pass `NULL` to this function.
 * 
 * @param scheduler Scheduler.
 */
void nvScheduler_free(nvScheduler *scheduler);

/**
 * @brief Submit a new task to the scheduler. 
 * 
 * The user argument must remain valid until the task has finished executing.
 * This function only registers the task into the queue, it does not wait
 * until the task is finished.
 * 
 * This function can be called from any thread, including from inside a task.
 * 
 * @param scheduler Scheduler.
 * @param func Task function.
 * @param user_arg Optional user argument.
 * @return Non-zero on error. Use @ref nv_get_error to get more information.
 */
int nvScheduler_submit(
    nvScheduler *scheduler,
    nvSchedulerTaskFunc func,
    void *user_arg
);

/**
 * @brief Wait until the scheduler has no outstanding tasks.
 * 
 * A task is outstanding from the moment it is submitted until its function
 * has finished executing and returned.
 * 
 * This function must not be called from a worker task, the caller's own task
 * is outstanding and the call could wait forever.
 * 
 * A task submitted while this function is waiting may run or may remain pending.
 * So it is not an absolute barrier against other threads submitting
 * new tasks concurrently.
 * 
 * @param scheduler Scheduler.
 */
void nvScheduler_wait_idle(nvScheduler *scheduler);


#endif // NOVAPHYSICS_CONCURRENCY_SCHEDULER_H