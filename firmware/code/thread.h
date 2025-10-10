#include <cstring>
#include <thread>
#include <pthread.h>
#include <cstring>  // for memset
#include <sched.h>  // for SCHED_FIFO

int thread_create_rt(std::thread &thandle, int stacksize, void *(*func)(void *), void *param,int pr_num)
{
    int ret;
    pthread_attr_t attr;
    struct sched_param schparam;
    pthread_t thread_id;

    // Initialize pthread attributes
    pthread_attr_init(&attr);

    // Set the stack size
    pthread_attr_setstacksize(&attr, stacksize);

    // Create the thread with the given function and parameters
    ret = pthread_create(&thread_id, &attr, func, param);
    pthread_attr_destroy(&attr);
    if (ret != 0)
    {
        return 0;  // Error occurred
    }

    // Set real-time priority
    memset(&schparam, 0, sizeof(schparam));
    schparam.sched_priority = pr_num;
    ret = pthread_setschedparam(thread_id, SCHED_FIFO, &schparam);
    if (ret != 0)
    {
        return 0;  // Failed to set the scheduler
    }

    // Wrap the native pthread in a C++ thread object
    thandle = std::thread([thread_id]() {
        pthread_join(thread_id, nullptr);  // Ensures the thread runs to completion
    });

    return 1;  // Success
}
