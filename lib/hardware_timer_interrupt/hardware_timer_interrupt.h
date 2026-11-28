#ifndef HARDWARE_TIMER_INTERRUPT_H
#define HARDWARE_TIMER_INTERRUPT_H


#define TIMER_HZ 10000000u
#define MAX_STEP_HZ 20000u

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>



#include "driver/gptimer.h"
#include "esp_err.h"
#include "esp_attr.h"          


/*======================================================*/
/*ISR State and Values                                  */
/*======================================================*/

/// @brief The function the ISR will call, uses a uint32_t as the arg as the only value the ISR has access to is the timer alarm count
typedef void (*ISR_Function)(int32_t array_val, uint32_t array_index, void *arg);

typedef void (*ISR_END_Function)(void *arg);

typedef struct {
    /// @brief  The hardware timer the ISR is connected to
    gptimer_handle_t    timer;    

    /// @brief  The function the ISR will trigger
    ISR_Function        function;

    /// @brief The paramerter of the ISR function
    void                *arg;
    
    /// @brief The function the ISR will trigger when it finishes
    ISR_END_Function    end_function;

    /// @brief The argument to be passed into the end function
    void                *end_arg;    

    /// @brief  The array the ISR will index over to define its alarm count
    int32_t            *array;  
    
    /// @brief  The current index of the ISR array
    uint32_t            array_index; 

    /// @brief The size of the array being passed in, dont put max index, put the number of indexes
    uint32_t            array_size;

    /// @brief Bool to check if the ISR is already running
    volatile bool       running;

    /// @brief Bool to check if the ISR has been initialized
    bool                intialized;

    /// @brief For use when the array is less than the number of cycles to run
    int32_t             repeating_value;

    /// @brief The number of times the repeating value is repeated, if 0 it does not repeat
    uint32_t            repeating_count;


} ISR_t;

esp_err_t create_timer_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end, void *end_arg, int32_t *array, uint32_t array_len, int32_t repeating_value, uint32_t repeating_count);

esp_err_t resume_ISR_timer(ISR_t *ISR);

void pause_ISR_timer(ISR_t *ISR);

esp_err_t start_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end, void *end_arg, int32_t *array, uint32_t array_len, int32_t repeating_value, uint32_t repeating_count);


#endif