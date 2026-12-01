# TO-DO

## Homing Sequence
Change the step_motor_individual _steps direction after calibrating

## Carriage Drive
Change pins after deciding hardware pins
const int *carriage_pins = {1,0};

const int *limit_switch_pins = {2,3};

MM -> Steps conversion
```
#define LEAD_SCREW_PITCH 1
#define MICRO_STEPS 4
#define FULL_STEPS_PER_REV 200
#define STEPS_PER_REV MICRO_STEPS * STEPS_PER_REV
#define STEPS_PER_MM STEPS_PER_REV / LEAD_SCREW_PITCH
```

## Spindle
Make the spindle files using drive_motor
Give angle to step conversion with remainders calculated
have create motion_path function, make sure this considers step remainders

## Drive_motor
   change current_period >= 0 in step_motor function after calibrating directions 