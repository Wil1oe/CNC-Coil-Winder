# TO-DO

## Homing Sequence
Change the step_motor_individual _steps direction after calibrating

## Carriage Drive
Change pins after deciding hardware pins
const int *carriage_pins = {1,0};

const int *limit_switch_pins = {2,3};

## Spindle
Make the spindle files using drive_motor
Give angle to step conversion with remainders calculated
have create motion_path function, make sure this considers step remainders

## Drive_motor
   change current_period >= 0 in step_motor function after calibrating directions 


## Control Connection
Make the control connection files 
This should initialize everything when recieving a startup command, home the carriage then return a "initialized" signal
The active intake should be a motion set, then load that to the carraige and/or spindle
A start signal should then start the motion set
Another pin should be linked to an interrupt that stops the motors immedietly

## Major Overhaul
Redo the drive motors, hardware timer interrupt, and s_curve to be specific to spindle and carraige cases
- Spindle only needs to define a start, an end, and a single full rotation that loops. Then have an array of changes for each layer so the surface velocity where the wire is contacting is constant
   - Circular profile is easy w = v / (r + q)
      - v is the set surface velocity
      - r is the spindle radius
      - q is wire thickness * layer count
   - Want to add support for triangular and rectangular profiles with rounded corners (rounded corners are needed and will have a minimum defined by the wire size) need to do the math for this to find r as a function of the spindle angle

- Carriage still needs a s-curve path, however this will always be a speed up to max then slow down to stop, then do the same in the other direction.
   - Simplify the carriage control to a 2 s-curve profile that just gets the direction flipped and looped
   - To later add support for the carriage to wind multiple coils on the spindle without reseting
      - Have a function that uses the same s-curve pathing for the normal winding and then sets virtual zero