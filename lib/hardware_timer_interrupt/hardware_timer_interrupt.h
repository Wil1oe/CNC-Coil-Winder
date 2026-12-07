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

/// @brief Pointer to the function that the ISR will call, 2 args as listed below are required
typedef void (*ISR_Function)(void *arg);

/// @brief Called when a segment finishes. Load the next segment with ISR_load_segment and return true, or return false to stop
typedef bool (*ISR_END_Function)(void *arg);

typedef struct {
    /// @brief The Timer the ISR is using
    gptimer_handle_t    Timer;

    /// @brief The ISR Function
    ISR_Function        Function;

    /// @brief The Argument passed into the ISR Function
    void                *Function_Arg;

    /// @brief The End Function
    ISR_END_Function    End_Function;

    /// @brief The Argument passed into the end function
    void                *End_Function_Arg;

    /// @brief The Timer Period Array
    int32_t             *Timer_Period_Array;

    /// @brief The currnet index of the Period Array
    uint32_t            Array_Index;

    /// @brief The length of the array, this is needed because the array is a fixed length but not all of it will be used
    uint32_t            Array_Length;

    /// @brief The repeating value
    int32_t             Repeating_Value;

    /// @brief How many times the repeating value goes for
    uint32_t            Repeating_Count;

    /// @brief Bit 0: If the ISR is running, Bit 1: If the ISR is initialized (owns a hardware timer)
    volatile uint8_t    Status;
} ISR_t;

/// @brief Create the hardware timer ONCE. The ISR_t must start zeroed (static/global) and must never be copied or moved afterwards
esp_err_t create_timer_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end_callback, void *end_arg);

/// @brief Point the ISR at a new segment. Call from End_Function, or from a task while the timer is stopped
/// @return false if the segment is empty (nothing loaded)
bool ISR_load_segment(ISR_t *ISR, int32_t *periods, uint32_t len, int32_t repeating_val, uint32_t repeating_count);

esp_err_t Stop_ISR_Timer(ISR_t *ISR);

esp_err_t start_ISR_timer(ISR_t *ISR);

#endif