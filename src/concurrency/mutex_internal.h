/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONCURRENCY_MUTEX_INTERNAL_H
#define NOVAPHYSICS_CONCURRENCY_MUTEX_INTERNAL_H

#include "novaphysics/internal.h"
#include "novaphysics/concurrency/mutex.h"


#if defined(NV_WINDOWS)

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif

    #include <windows.h>


    struct nvMutex {
        SRWLOCK lock;
    };

#else

    #include <pthread.h>


    struct nvMutex {
        pthread_mutex_t lock;
    };

#endif


#endif // NOVAPHYSICS_CONCURRENCY_MUTEX_INTERNAL_H
