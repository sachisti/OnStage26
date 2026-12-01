#include <Arduino.h>
#include <Servo.h>
#include "config.h"

static unsigned long arm_update_freq = 30;

Servo s[6];
int selected_servo = 0;
int targets[6] = {90, 90, 90, 90, 90, 90};

int positions[6];
int positions_robots[2][6] = { {50, 73, 134, 97, 61, 145 },
                               {78, 117, 130, 97, 126, 29} };

int motor_pins[6] = { 27, 26, 22, 9, 8, 7 };

void setup_arm()
{ 
  delay(3000);

  if (cislo_robota < 2)
    for (int i = 0; i < 6; i++)
    {
      positions[i] = positions_robots[cislo_robota][i];
      targets[i] = positions[i];
    }
      
 for (int i = 0; i < 6; i++)
  {
    s[i].attach(motor_pins[i], 500, 2500);
    s[i].write(positions[i]);
    delay(1000);
  }

  delay(3000);
  
}

void new_arm_target(int target_positions[])
{
  for (int i = 0; i < 6; i++)
    targets[i] = target_positions[i];
}

unsigned long last_time_updated = 0;
void loop_arm()
{
  if (millis() - last_time_updated > arm_update_freq)
  {
      for (int servo = 0; servo < 6; servo++)
      {
        if (positions[servo] > targets[servo])
        {
           positions[servo]--;
           s[servo].write(positions[servo]); 
        }
        else if (positions[servo] < targets[servo])
        {
           positions[servo]++;
           s[servo].write(positions[servo]); 
        }
      }
      last_time_updated = millis();
  } 
}
