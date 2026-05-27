#include <Arduino.h>
#include "mecanum.h"
#include "husky.h"


//TODO:  
//  - detect multiple objects and select the largest one, then keep focus on the selected one
//  - use camera to check if the object was picked, if not, go back, approach it again, and try picking again

int catching_red = 0;
unsigned long hlada_do;

void setup_ai()
{
  catching_red = 0;
}

void loop_ai()
{
  static int counter = 0;

  if (!catching_red) return;
  if (millis() > hlada_do) 
  {
    catching_red = 0;
    stop_all_motors();
    Serial.println("timeout");
    return;
  }
  
  if (vidi_cervena)
  {
    Serial.print(x_cervena); Serial.print(" "); Serial.println(y_cervena);
    if (y_cervena > 150) 
    {
       stop_all_motors();
       Serial.println("got it");
       catching_red = 0;
    }
    else 
    sikmo(700, x_cervena - 150);
/*    
    if (counter++ == 20)
    {
      
      counter = 0;    
      Serial.print("c:[");
      Serial.print(x_cervena);
      Serial.print(", ");
      Serial.print(y_cervena);
      Serial.print(", ");
      Serial.print(sirka_cervena);
      Serial.print("x");
      Serial.print(vyska_cervena);
      Serial.println("]");
    }
    */
  }
}

int cube(int timeout)
{
  hlada_do = millis() + timeout;
  catching_red = 1;  
  return 0;
}
