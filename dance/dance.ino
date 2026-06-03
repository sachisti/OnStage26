#include "lidar.h"
#include "mecanum.h"
#include "arm.h"
#include "husky.h"
#include "danceplan.h"
#include "config.h"
#include "ai.h"
#include "navigation.h"

void setup()
{
  Serial.begin(115200);
  delay(1000);
  setup_config();
  setup_mecanum();
  setup_arm();
  setup_husky();
  setup_ai();
  setup_navigation();
  setup_danceplan();
}

void setup1()   // druhe jadro
{
  setup_lidar();
}

void loop()
{
  loop_arm();
  loop_husky();
  loop_ai();
  loop_navigation();
  loop_danceplan();
}

void loop1()
{
  loop_lidar();
}
