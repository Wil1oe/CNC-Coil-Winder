# TO-DO

## Homing Switches
Use the GPIO interrupt functions to pass in the stop_motor function from drive motor, with the carriage motor as the argument so it can stop the motor.

Maybe pass in another function that then calls stop_motor function so i can do some other things like tell the system that the homing switch has flipped

## Carriage Drive
Make the carriage drive files using drive_motor
Determine the lead screw pitch
Give a mm to step conversion with remainders calculated
Have create motion_path function, make sure this considers the step remainders.
Have a homing sequence using the homing switches functions

## Spindle
Make the spindle files using drive_motor
Give angle to step conversion with remainders calculated
have create motion_path function, make sure this considers step remainders
