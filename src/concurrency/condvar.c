/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/concurrency/condvar.h"
#include "mutex_internal.h"


/*
    Win32 mapping:
    --------------
    type      -> CONDITION_VARIABLE
    create    -> InitializeConditionVariable
    wait      -> SleepConditionVariableSRW
    signal    -> WakeConditionVariable
    broadcast -> WakeAllConditionVariable

    POSIX mapping:
    --------------
    type      -> pthread_cond_t
    create    -> pthread_cond_init
    wait      -> pthread_cond_wait
    signal    -> pthread_cond_signal
    broadcast -> pthread_cond_broadcast
*/


#if defined(NV_WINDOWS)

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif

    #include <windows.h>


    struct nvCondVar {
        CONDITION_VARIABLE condvar;
    };

    nvCondVar *nvCondVar_new() {
        nvCondVar *condvar = NV_NEW(nvCondVar);
        NV_MEM_CHECK(condvar);

        InitializeConditionVariable(&condvar->condvar);

        return condvar;
    }

    void nvCondVar_free(nvCondVar *condvar) {
        if (!condvar) return;

        NV_FREE(condvar);
    }

    int nvCondVar_wait(nvCondVar *condvar, nvMutex *mutex) {
        if (!condvar || !mutex) {
            nv_set_error("Invalid arguments, either condvar or mutex is NULL.");
            return 1;
        }

        BOOL wait_result = SleepConditionVariableSRW(
            &condvar->condvar, &mutex->lock, INFINITE, 0
        );
        if (!wait_result) {
            nv_set_error("SleepConditionVariableSRW failed.");
            return 2;
        }

        return 0;
    }

    void nvCondVar_signal(nvCondVar *condvar) {
        WakeConditionVariable(&condvar->condvar);
    }

    void nvCondVar_broadcast(nvCondVar *condvar) {
        WakeAllConditionVariable(&condvar->condvar);
    }

#else // NV_POSIX

#endif