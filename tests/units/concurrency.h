/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "tinytest/tinytest.h"
#include "novaphysics/novaphysics.h"
#include "novaphysics/concurrency/thread.h"
#include "novaphysics/concurrency/mutex.h"
#include "novaphysics/concurrency/condvar.h"
#include "novaphysics/concurrency/scheduler.h"
#include "random.h"


/* nvThread */

typedef struct {
    ttUnitTestSuite *test;
    int value;
} ThreadContext;

static void *test_worker(void *user_arg) {
    ThreadContext *ctx = user_arg;

    tt_expect_int(ctx->value, 42, ctx->test);

    return NULL;
}

void test_nvThread(ttUnitTestSuite *test) {
    ThreadContext ctx = {
        .test = test,
        .value = 42
    };
    nvThread *thread = nvThread_new(test_worker, &ctx);
    tt_expect(thread != NULL, test);
    if (!thread) return;

    int r = nvThread_join(thread, NULL);
    tt_expect_int(r, 0, test);

    nvThread_free(thread);
}


/* nvMutex */

#define TEST_MUTEX_THREAD_COUNT 12
#define TEST_MUTEX_ITERS 10000

typedef struct {
    nvMutex *mutex;
    unsigned int counter;
} MutexContext;

static void *mutext_worker(void *user_arg) {
    MutexContext *ctx = user_arg;

    for (unsigned int i = 0; i < TEST_MUTEX_ITERS; i++) {
        nvMutex_lock(ctx->mutex);
        ctx->counter++;
        nvMutex_unlock(ctx->mutex);
    }

    return NULL;
}

static void test_nvMutex(ttUnitTestSuite *test) {
    nvThread *threads[TEST_MUTEX_THREAD_COUNT] = {0};

    nvMutex *mutex = nvMutex_new();
    tt_expect(mutex != NULL, test);
    if (!mutex) return;

    MutexContext ctx =  {
        .mutex = mutex,
        .counter = 0
    };

    tt_expect(nvMutex_trylock(mutex), test);
    nvMutex_unlock(mutex);

    for (size_t i = 0; i < TEST_MUTEX_THREAD_COUNT; i++) {
        threads[i] = nvThread_new(mutext_worker, &ctx);
    }

    for (size_t i = 0; i < TEST_MUTEX_THREAD_COUNT; i++) {
        nvThread_join(threads[i], NULL);
        nvThread_free(threads[i]);
    }

    unsigned int expected_counter = TEST_MUTEX_THREAD_COUNT * TEST_MUTEX_ITERS;
    tt_expect_unsigned_int(ctx.counter, expected_counter, test);

    nvMutex_free(mutex);
}


/* nvScheduler */

#define TEST_SCHEDULER_TASK_COUNT 10

static void scheduler_flag_task(void *user_arg) {
    int *flag = user_arg;

    *flag = 2;
}

static void test_nvScheduler(ttUnitTestSuite *test) {
    nvScheduler *scheduler = nvScheduler_new(4);
    tt_expect(scheduler != NULL, test);
    if (!scheduler) return;

    int flags[TEST_SCHEDULER_TASK_COUNT] = {0};

    for (size_t i = 0; i < TEST_SCHEDULER_TASK_COUNT; i++) {
        int status = nvScheduler_submit(
            scheduler,
            scheduler_flag_task,
            &flags[i]
        );
        tt_expect_int(status, 0, test);
    }

    nvScheduler_wait_idle(scheduler);

    int sum = 0;
    for (size_t i = 0; i < TEST_SCHEDULER_TASK_COUNT; i++) {
        sum += flags[i];
    }
    tt_expect_int(sum, TEST_SCHEDULER_TASK_COUNT * 2, test);

    nvScheduler_free(scheduler);
}


void run_concurrency_tests(ttUnitTestSuite *test) {
    TT_RUN_TEST_P(test_nvThread);
    TT_RUN_TEST_P(test_nvMutex);
    // TODO: CondVar test
    TT_RUN_TEST_P(test_nvScheduler);
}