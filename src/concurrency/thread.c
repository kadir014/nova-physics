/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/concurrency/thread.h"


/*
    Win32 mapping:
    --------------
    create -> _beginthreadex
    join   -> WaitForSingleObject & CloseHandle

    POSIX mapping:
    --------------
    create -> pthread_create
    join   -> pthread_join
*/


#if defined(NV_WINDOWS)

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif

    #include <windows.h>
    #include <process.h>


    size_t nv_get_cpu_count() {
        DWORD processor_count = GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
        if (processor_count > 0) {
            return (size_t)processor_count;
        }

        SYSTEM_INFO system_info;
        GetSystemInfo(&system_info);
        return (size_t)system_info.dwNumberOfProcessors;
    }


    struct nvThread {
        HANDLE handle;
        unsigned int id;
        nvThreadFunc func;
        void *user_arg;
        void *result;
    };

    static unsigned __stdcall nvThread_entry(void *thrd_arg) {
        nvThread *thread = thrd_arg;

        thread->result = thread->func(thread->user_arg);
        return 0;
    }

    nvThread *nvThread_new(nvThreadFunc func, void *user_arg) {
        if (func == NULL) {
            nv_set_error("Thread entry function can't be NULL.");
            return NULL;
        }

        nvThread *thread = NV_NEW_ZEROED(nvThread);
        NV_MEM_CHECK(thread);

        thread->func = func;
        thread->user_arg = user_arg;

        uintptr_t raw_handle = _beginthreadex(
            NULL,           // SECURITY_ATTRIBUTES
            0,              // Initial stack size, 0 means the same as executable
            nvThread_entry, // Entry function
            thread,         // Entry function argument
            0,              // Initial creation flags
            &thread->id     // 32-bit unsigned thread ID
        );
        if (raw_handle == 0) {
            NV_FREE(thread);
            return NULL;
        }

        thread->handle = (HANDLE)raw_handle;

        return thread;
    }

    void nvThread_free(nvThread *thread) {
        if (!thread) return;

        NV_FREE(thread);
    }

    int nvThread_join(nvThread *thread, void **result) {
        if (!thread) {
            nv_set_error("Thread is NULL.");
            return 1;
        }

        DWORD wait_result = WaitForSingleObject(thread->handle, INFINITE);
        if (wait_result != WAIT_OBJECT_0) {
            nv_set_error("WaitForSingleObject failed.");
            return 2;
        }

        if (result) {
            *result = thread->result;
        }

        // CloseHandle can fail too, but like... does it even matter?
        CloseHandle(thread->handle);
        thread->handle = NULL;

        return 0;
    }

#else // NV_POSIX

#endif