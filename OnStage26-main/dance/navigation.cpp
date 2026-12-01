#include <Arduino.h>
#include "lidar.h"
#include "mecanum.h"

#define GOOD_ENOUGH_NAVIGATION 0.05

static int navigating = 0;
static int moving_because_of_me = 0;
static float dx, dy;
static unsigned long timeout;
static int counter = 0;

void navigation(float dest_x, float dest_y, int ako_dlho)
{
  dx = dest_x;
  dy = dest_y;
  timeout = millis() + ako_dlho;
  counter = 0;
  navigating = 1;
  Serial.print("goto ["); Serial.print(dx); Serial.print(", "); Serial.print(dy); Serial.println("]");
}

void setup_navigation()
{
  navigating = 0;  
}

void loop_navigation()
{
  if (!navigating) return;
  if (millis() > timeout) 
  {
    navigating = 0;
    if (moving_because_of_me) stop_all_motors();
    moving_because_of_me = 0;
    return;
  }

  float dist = (rx - dx) * (rx - dx) + (ry - dy) * (ry - dy);
  if (dist < GOOD_ENOUGH_NAVIGATION)
  {
    if (moving_because_of_me) stop_all_motors();
    moving_because_of_me = 0;
    return;
  }

  float azimut = 180.0 * atan2(dy - ry, dx - rx) / M_PI;
  int spd = 1000;
  if (dist > 0.5) spd = 800;
  else if (dist < 0.3) spd = 700;
  else if (dist < 0.15) spd = 600;

  if (counter == 0)
  {
    Serial.print("d=["); Serial.print(dx); Serial.print(", "); Serial.print(dy); Serial.print("], r=[");
    Serial.print(rx); Serial.print(", "); Serial.print(ry); Serial.print(", alfa="); Serial.print(azimut); 
    Serial.print(", "); Serial.print("spd="); Serial.println(spd);
  }
  counter ++;
  if (counter == 100) counter = 0;
   
  sikmo(spd, azimut);
  moving_because_of_me = 1;
}
