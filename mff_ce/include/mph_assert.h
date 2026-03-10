#ifndef MPH_ASSERT_H
#define MPH_ASSERT_H

#include <assert.h>

#ifdef MPH_FRAMEWORK_ON

    #define mph_assert(x) 

#else

    #define mph_assert(x) assert(x)

#endif

#endif