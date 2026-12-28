/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/concurrency/scheduler.h"
#include "novaphysics/concurrency/thread.h"
#include "novaphysics/concurrency/mutex.h"
#include "novaphysics/concurrency/condvar.h"


typedef struct {
    nvSchedulerTaskFunc func;
    void *user_arg;
} nvSchedulerTask;

/**
 * @brief Ring queue for scheduler tasks.
 * 
 * Capacity must always be a power of 2.
 */
typedef struct {
    nvSchedulerTask *tasks;
    size_t capacity;
    size_t head;
    size_t count;
} nvTaskQueue;

nvTaskQueue *nvTaskQueue_new(size_t initial_capacity) {
    if (
        initial_capacity == 0 ||
        (initial_capacity & (initial_capacity - 1)) != 0
    ) {
        nv_set_error("Initial capacity is either 0 or not a power of two.")
        return NULL;
    }

    nvTaskQueue *queue = NV_NEW(nvTaskQueue);
    NV_MEM_CHECK(queue);

    nvSchedulerTask *tasks = NV_MALLOC(initial_capacity * sizeof(nvSchedulerTask));
    NV_MEM_CHECK(tasks);

    queue->tasks = tasks;
    queue->capacity = initial_capacity;
    queue->head = 0;
    queue->count = 0;

    return queue;
}

static void nvTaskQueue_free(nvTaskQueue *queue) {
    if (!queue) return;

    NV_FREE(queue->tasks);
    NV_FREE(queue);
}

static nv_bool nvTaskQueue_grow(nvTaskQueue *queue) {
    size_t new_capacity;
    nvSchedulerTask *new_tasks;

    new_capacity = queue->capacity * 2;

    new_tasks = NV_MALLOC(new_capacity * sizeof(nvSchedulerTask));
    if (!new_tasks) {
        nv_set_error("Failed to allocate memory.")
        return false;
    }

    for (size_t i = 0; i < queue->count; i++) {
        size_t old_index = (queue->head + i) & (queue->capacity - 1);

        new_tasks[i] = queue->tasks[old_index];
    }

    NV_FREE(queue->tasks);
    queue->tasks = new_tasks;
    queue->capacity = new_capacity;
    queue->head = 0;

    return true;
}

static nv_bool nvTaskQueue_push(nvTaskQueue *queue, nvSchedulerTask task) {
    size_t index;

    if (queue->count == queue->capacity && !nvTaskQueue_grow(queue)) {
        return false;
    }

    index = (queue->head + queue->count) & (queue->capacity - 1);
    queue->tasks[index] = task;
    queue->count++;

    return true;
}

static nvSchedulerTask nvTaskQueue_pop(nvTaskQueue *queue) {
    nvSchedulerTask task = queue->tasks[queue->head];
    queue->head = (queue->head + 1) & (queue->capacity - 1);
    queue->count--;

    return task;
}


struct nvScheduler {
    nvMutex *mutex;
    nvCondVar *work_available;
    nvCondVar *idle;

    nvTaskQueue *queue;

    size_t pending;
    size_t worker_count;
    nvThread **workers;

    nv_bool stopping;
    nv_bool failed;
};

/**
 * @brief Scheduler failed during tasks.
 * 
 * Marks the scheduler as failed and wakes every thread that could be waiting
 * on it. The scheduler mutex must be held by the caller.
 * 
 * @param scheduler Scheduler.
 */
static void nvScheduler_fail_locked(nvScheduler *scheduler) {
    scheduler->failed = true;
    nvCondVar_broadcast(scheduler->work_available);
    nvCondVar_broadcast(scheduler->idle);
}

static void *nvScheduler_worker_main(void *user_arg) {
    nvScheduler *scheduler = user_arg;

    while (true) {
        nvMutex_lock(scheduler->mutex);

        // Wait until a new task is submitted
        while (
            scheduler->queue->count == 0 &&
            !scheduler->stopping &&
            !scheduler->failed
        ) {
            int wait_status = nvCondVar_wait(
                scheduler->work_available,
                scheduler->mutex
            );
            if (wait_status != 0) {
                nvScheduler_fail_locked(scheduler);
                break;
            }
        }

        // Scheduler was stopped
        if (
            scheduler->queue->count == 0 &&
            (scheduler->stopping || scheduler->failed)
        ) {
            nvMutex_unlock(scheduler->mutex);
            break;
        }

        nvSchedulerTask task = nvTaskQueue_pop(scheduler->queue);
        nvMutex_unlock(scheduler->mutex);

        task.func(task.user_arg);

        nvMutex_lock(scheduler->mutex);
        scheduler->pending--;
        if (scheduler->pending == 0) {
            nvCondVar_broadcast(scheduler->idle);
        }
        nvMutex_unlock(scheduler->mutex);
    }

    return NULL;
}

static void nvScheduler_stop_workers(nvScheduler *scheduler) {
    nvMutex_lock(scheduler->mutex);
    scheduler->stopping = true;
    nvMutex_unlock(scheduler->mutex);

    nvCondVar_broadcast(scheduler->work_available);

    for (size_t i = 0; i < scheduler->worker_count; i++) {
        nvThread *thread = scheduler->workers[i];

        if (!thread) {
            continue;
        }

        nvThread_join(thread, NULL);
        nvThread_free(thread);
        scheduler->workers[i] = NULL;
    }
}

nvScheduler *nvScheduler_new(size_t worker_count) {
    if (worker_count == 0) {
        // 1 for the main thread
        worker_count = nv_get_cpu_count() - 1;

        // If cpu count fails too, we need to fallback to 1 worker
        if (worker_count == 0) {
            worker_count = 1;
        }
    }

    nvScheduler *scheduler = NV_NEW_ZEROED(nvScheduler);
    NV_MEM_CHECK(scheduler);

    scheduler->worker_count = worker_count;

    scheduler->mutex = nvMutex_new();
    if (!scheduler->mutex) goto fail;

    scheduler->work_available = nvCondVar_new();
    if (!scheduler->work_available) goto fail;

    scheduler->idle = nvCondVar_new();
    if (!scheduler->idle) goto fail;

    scheduler->queue = nvTaskQueue_new(NV_SCHEDULER_INITIAL_QUEUE_CAPACITY);
    if (!scheduler->queue) goto fail;

    scheduler->workers = NV_CALLOC(worker_count, sizeof(nvThread *));
    if (!scheduler->workers) goto fail;

    for (size_t i = 0; i < worker_count; i++) {
        scheduler->workers[i] = nvThread_new(nvScheduler_worker_main, scheduler);
        if (!scheduler->workers[i]) goto fail;
    }

    return scheduler;

fail:
    if (scheduler->workers) {
        nvScheduler_stop_workers(scheduler);
        NV_FREE(scheduler->workers);
    }
    nvTaskQueue_free(scheduler->queue);
    nvCondVar_free(scheduler->idle);
    nvCondVar_free(scheduler->work_available);
    nvMutex_free(scheduler->mutex);
    NV_FREE(scheduler);
    return NULL;
}

void nvScheduler_free(nvScheduler *scheduler) {
    if (!scheduler) return;

    nvScheduler_wait_idle(scheduler);
    nvScheduler_stop_workers(scheduler);

    nvTaskQueue_free(scheduler->queue);
    nvCondVar_free(scheduler->idle);
    nvCondVar_free(scheduler->work_available);
    nvMutex_free(scheduler->mutex);

    NV_FREE(scheduler->workers);
    NV_FREE(scheduler);
}

int nvScheduler_submit(
    nvScheduler *scheduler,
    nvSchedulerTaskFunc func,
    void *user_arg
) {
    if (!scheduler || !func) {
        nv_set_error("Arguments are invalid, either scheduler or func is NULL.");
        return 1;
    }

    nvSchedulerTask task = {
        .func = func,
        .user_arg = user_arg
    };

    nvMutex_lock(scheduler->mutex);

    if (scheduler->failed || scheduler->stopping) {
        nvMutex_unlock(scheduler->mutex);
        return 2;
    }

    nv_bool queued = nvTaskQueue_push(scheduler->queue, task);
    if (!queued) {
        nvMutex_unlock(scheduler->mutex);
        return 3;
    }

    scheduler->pending++;
    nvCondVar_signal(scheduler->work_available);

    nvMutex_unlock(scheduler->mutex);
    return 0;
}

void nvScheduler_wait_idle(nvScheduler *scheduler) {
    if (scheduler == NULL) {
        return;
    }

    nvMutex_lock(scheduler->mutex);

    while (scheduler->pending > 0) {
        // I don't know how, but there is a chance this condvar could fail
        int wait_status = nvCondVar_wait(scheduler->idle, scheduler->mutex);
        if (wait_status != 0) {
            nvScheduler_fail_locked(scheduler);
        }
    }

    nvMutex_unlock(scheduler->mutex);
}