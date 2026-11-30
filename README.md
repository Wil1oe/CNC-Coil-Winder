# Coil-Winder

The embedded code for my coil winder project

Uses ESP-IDF to implement hardware timer interrupts for stepper motor driving, hardware GPIO interrupts for a limit switch based homing seqence, and hardware register GPIO control for cycle clock cycle GPIO control

Uses S-Curve velocity profiles for the stepper motors so reduce jolting

Timer interrupt and GPIO pin interrupt functions are built to be general purpose. They intake function pointers and void pointers as arguments in the ISR struct so you can call anything you want