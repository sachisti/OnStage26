#include <Arduino.h>
#include <Pico4Drive.h>

int cislo_robota;
const int buzzer = 6;

extern Pico4Drive board;

void beep_number()
{
  tone(buzzer, 880, 50);
  if (cislo_robota > 0)
  {
    delay(100);
    tone(buzzer, 880, 50);
    if (cislo_robota > 1)
    {
      delay(100);
      tone(buzzer, 880, 50);
    }
  }
}

void wait_for_start()
{
  delay(5000);
  tone(buzzer, 440, 50);
  delay(50);
  while(board.read_adc(0) < 300) { //Serial.println(board.read_adc(0)); 
    }
  Serial.println("start");
  delay(1000);
  delay(1000 * cislo_robota);
  beep_number();
  delay(3000 - 1000 * cislo_robota);
}

void setup_config()
{
  pinMode(buzzer, OUTPUT);
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(6, INPUT_PULLUP);
  if ((digitalRead(2) == 0) && (digitalRead(3) == 0)) cislo_robota = 2;
  else if ((digitalRead(2) == 1) && (digitalRead(3) == 1)) cislo_robota = 0;
  else cislo_robota = 1;
  beep_number();
  Serial.print("Cislo robota: "); Serial.println(cislo_robota);
}
