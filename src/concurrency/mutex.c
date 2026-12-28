/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/concurrency/mutex.h"
#include "mutex_internal.h"


/*
    Win32 mapping:
    --------------
    type    -> SRWLOCK
    create  -> InitializeSRWLock
    lock    -> AcquireSRWLockExclusive
    unlock  -> ReleaseSRWLockExclusive
    trylock -> TryAcquireSRWLockExclusive

    POSIX mapping:
    --------------
    type    -> pthread_mutex_t
    create  -> pthread_mutex_init
    lock    -> pthread_mutex_lock
    unlock  -> pthread_mutex_unlock
    trylock -> pthread_mutex_trylock
*/


#if defined(NV_WINDOWS)

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif

    #include <windows.h>


    nvMutex *nvMutex_new() {
        nvMutex *mutex = NV_NEW(nvMutex);
        NV_MEM_CHECK(mutex);

        InitializeSRWLock(&mutex->lock);

        return mutex;
    }

    void nvMutex_free(nvMutex *mutex) {
        if (!mutex) return;

        NV_FREE(mutex);
    }

    void nvMutex_lock(nvMutex *mutex) {
        AcquireSRWLockExclusive(&mutex->lock);
    }

    void nvMutex_unlock(nvMutex *mutex) {
        ReleaseSRWLockExclusive(&mutex->lock);
    }

    nv_bool nvMutex_trylock(nvMutex *mutex) {
        return TryAcquireSRWLockExclusive(&mutex->lock) != FALSE;
    }

#else // NV_POSIX

#endif