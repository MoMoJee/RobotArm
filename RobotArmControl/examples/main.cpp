#include <Arduino.h>
#include "hal/em_motor.h"
 
void setup()
{
    em_motor_init();
}
 
void loop()
{
 
    em_motor_run_by_angle(250,50,140,30);
    delay(5000);
    em_motor_run_by_angle(90,0,180,0);
    delay(5000);
}