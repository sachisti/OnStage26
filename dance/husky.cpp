#include <Arduino.h>

#include "HUSKYLENS.h"    // https://github.com/HuskyLens


HUSKYLENS huskylens;

static int have_husky = 0;

int vidi_cervena;
int sirka_cervena, vyska_cervena, x_cervena, y_cervena;

void setup_husky()
{
  Serial1.begin(9600);
  delay(500);
  if (!huskylens.begin(Serial1))
  {
    Serial.println("could not setup husky");
    have_husky = 0;
  }
  else 
  {
    Serial.println("have Husky");
    have_husky = 1;
    huskylens.writeAlgorithm(ALGORITHM_COLOR_RECOGNITION);
  }  
}

void printResult(HUSKYLENSResult result){
    if (result.command == COMMAND_RETURN_BLOCK){
        Serial.println(String()+F("Block:xCenter=")+result.xCenter+F(",yCenter=")+result.yCenter+F(",width=")+result.width+F(",height=")+result.height+F(",ID=")+result.ID);
    }
    else if (result.command == COMMAND_RETURN_ARROW){
        Serial.println(String()+F("Arrow:xOrigin=")+result.xOrigin+F(",yOrigin=")+result.yOrigin+F(",xTarget=")+result.xTarget+F(",yTarget=")+result.yTarget+F(",ID=")+result.ID);
    }
    else{
        Serial.println("Object unknown!");
    }
}


void loop_husky()
{
  if (!have_husky) return;

  if (huskylens.request())
  {
    if (huskylens.available())
    {
      HUSKYLENSResult result = huskylens.read();      
      x_cervena = result.xCenter;
      y_cervena = result.yCenter;
      sirka_cervena = result.width;
      vyska_cervena = result.height;
      vidi_cervena = 1;
      //Serial.println("vidi");
    }
    else 
    {
      vidi_cervena = 0;
      //Serial.println("nevidi");
    }
  }
  else vidi_cervena = 0;
  // printResult(result);
}
