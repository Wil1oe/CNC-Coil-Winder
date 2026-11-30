# TO-DO
## drive_motor
Redo do the driver_motor files to use the new s_curve functions
Put the velocity to step period in the drive motors functions, from the old s_curve files
Structure
- Input a motion path struct (Found in s_curve)
- Convert it to a new struct that stores a step period array
  - int32_t so the direction can be stored for each step allowing for direction change during a single velocity profile
- Store if the max velocity repeats at the end of the array and for how long
- Store the length of the array

Redo the step_motor ISR function, parameters must include
   - The step period (from event data)
   - void *ctx (a void pointer that you can assign when creating the timer
     - Everything other than the step period that is needed must  be put in this struct
     - This struct must contain
       - The step period array
       - The index its going to 
       - The repeating value
       - How long that value repeats for
       - gptimer_handler_t for storing the timer

Redo the end function
- Pass in the motion-path as the argument
- If there is still profiles remaining in the path creating another timer with the next profile
- If not return and this completely ends the timer

When creating a timer
- Need to pass in
  - The ISR function pointer
  - The ISR function parameter pointer
  - The End function
  - The End function pointer




Add functions for creating the motor ISR using the create_timer_ISR function from hardware_timer_interrupt.h
- Callback is step_motor
- Callback arg is the motor_t motor
- End Callback is End_Motion_Profile
- End Callback Arg is the motor_t motor

Use the current_period_profile index of profile_period to get
- pulse_array
- array_len
- repeating_val
- repeating_count

Create the ISR struct in the motor_t point its arrays to the motor_t structs own arrays to avoid uneeded memory usage


Create the Convert motion path to step period profiles
Inputs should be a motor struct and a motion_path struct
This will create the array in step periods from the velocities, then calculate the repeating values based on v_set, then use accel_end_step and step_count to get the repeating count and step period array length

Make the start motor ISR function, this should just use the start_timer function from hardware_timer_interrupt.h


