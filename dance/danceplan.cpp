#include <Arduino.h>
#include "mecanum.h"
#include "arm.h"
#include "config.h"
#include "ai.h"
#include "navigation.h"

#define MAX_POCET_KROKOV  29

int pocet_krokov[POCET_ROBOTOV] = { 10, 16,5 };  //29

#define POCET_POZICII 7

// prikazy
#define ZASTAV         0                  // nic
#define SIKMO          1                  // rychlost, uhol
#define OTOCKA_VPRAVO  2                  // rychlost
#define OTOCKA_VLAVO   3                  // rychlost
#define OBLUCIK_VLAVO  4                  // rychlost1, rychlost2
#define OBLUCIK_VPRAVO 5                  // rychlost1, rychlost2
#define RAMENO         6                  // index pozicie (napr. 3 => pozicia3)
#define KOCKA          7                  // timeout [ms]
#define CHODNA         8                  // x, y, timeout

#define NIC            -1

// robot s id 1
int pozicia0[6] = {53, 87, 130, 97, 126, 29};
int pozicia1[6] = {136, 56, 130, 95, 87, 27};
int pozicia2[6] = {147, 56, 128, 97, 81, 27 };
int pozicia3[6] = {147, 56, 128, 97, 135, 27};
int pozicia4[6] = {104, 78, 121, 97, 135, 27};
int pozicia5[6] = {99, 92, 141, 97, 123, 27};
int pozicia6[6] = {78, 117, 130, 97, 126, 29};   //zaciatocna pozicia   

//2 - paza

// robot s id 0
int pozicia100[6] = {58, 104, 133, 108, 21, 145};
int pozicia101[6] = {53, 129, 60, 105, 21, 145};
int pozicia102[6] = {53, 129, 60, 105, 50, 145};
int pozicia103[6] = {76, 139, 95, 105, 50, 145};
int pozicia104[6] = {46, 76, 134, 105, 50, 145};
int pozicia105[6] = {45, 70, 137, 106, 50, 145};
int pozicia106[6] = {30, 70, 122, 97, 61, 145 };   //zaciatocna pozicia robota No. 0




int *pozicie[] = { pozicia0, pozicia1, pozicia2, pozicia3, pozicia4, pozicia5, pozicia6, pozicia100, pozicia101, pozicia102, pozicia103, pozicia104, pozicia105, pozicia106 };

class Prikaz {
  public:
  unsigned long cas_kroku;
  Prikaz(unsigned long cas) { cas_kroku = cas; }
  void virtual vykonaj() { } 
};

class Zastav : public Prikaz {
  public:
  Zastav(unsigned long cas) : Prikaz(cas) { }
  void virtual vykonaj() { stop_all_motors();} 
};

class Sikmo : public Prikaz {
  public:
  int rychlost_pohybu;
  int smer_pohybu;
  Sikmo(unsigned long cas, int rychlost, int uhol) : Prikaz(cas)
  {
    rychlost_pohybu = rychlost;
    smer_pohybu = uhol;
  }
  void virtual vykonaj() { sikmo(rychlost_pohybu, smer_pohybu); } 
};

class Otocka_vpravo : public Prikaz {
  public:
  int rychlost_pohybu;
  Otocka_vpravo(unsigned long cas, int rychlost) : Prikaz(cas)
  {
    rychlost_pohybu = rychlost;
  }
  void virtual vykonaj() { otocka_vpravo(rychlost_pohybu); } 
};

class Otocka_vlavo : public Prikaz {
  public:
  int rychlost_pohybu;
  Otocka_vlavo(unsigned long cas, int rychlost) : Prikaz(cas)
  {
    rychlost_pohybu = rychlost;
  }
  void virtual vykonaj() { otocka_vlavo(rychlost_pohybu); } 
};

class Oblucik_vpravo : public Prikaz {
  public:
  int rychlost_pohybu;
  int smer_pohybu;
  Oblucik_vpravo(unsigned long cas, int rychlost, int smer) : Prikaz(cas)
  {
    rychlost_pohybu = rychlost;
    smer_pohybu = smer;
  }
  void virtual vykonaj() { oblucik_vpravo(rychlost_pohybu, smer_pohybu); } 
};

class Oblucik_vlavo : public Prikaz {
  public:
  int rychlost_pohybu;
  int smer_pohybu;
  Oblucik_vlavo(unsigned long cas, int rychlost, int smer) : Prikaz(cas)
  {
    rychlost_pohybu = rychlost;
    smer_pohybu = smer;
  }
  void virtual vykonaj() { oblucik_vlavo(rychlost_pohybu, smer_pohybu); } 
};

class Rameno : public Prikaz {
  public:
  int pozicia;
  Rameno(unsigned long cas, int cislo_pozicie) : Prikaz(cas)
  {
    pozicia = cislo_pozicie;
  }
  void virtual vykonaj() { new_arm_target(pozicie[pozicia]); } 
};

class Kocka : public Prikaz {
  public:
  int ako_dlho;
  Kocka(unsigned long cas, int timeout) : Prikaz(cas)
  {
    ako_dlho = timeout;
  }
  void virtual vykonaj() { cube(ako_dlho); } 
};

class ChodNa : public Prikaz {
  public:
  float dest_x, dest_y;
  int ako_dlho;
  ChodNa(unsigned long cas, float x, float y, int timeout) : Prikaz(cas)
  {
    dest_x = x;
    dest_y = y;
    ako_dlho = timeout;
  }
  void virtual vykonaj() { navigation(dest_x, dest_y, ako_dlho); } 
};

Prikaz *kroky[POCET_ROBOTOV][MAX_POCET_KROKOV]={
{
  new Kocka(2000, 10000),  
  new Rameno(6000,7),
  new Rameno(9000,8),
  new Rameno(12000,9),
  new Rameno(15000,10),
  new Rameno(18000,11),
  new Rameno(21000,12),
  new Zastav(34000)
},
{
  new Kocka(2000, 10000),  
  new Rameno(4000,0),
  new Rameno(6000,1),
  new Rameno(8000,2),
  new Rameno(10000,3),
  new Rameno(12000,4),
  new Rameno(14000,5),
  new Rameno(16000,5),
  new Rameno(18000,4),
  new Rameno(20000,3),
  new Rameno(22000,2),
  new Rameno(24000,1),
  new Rameno(26000,0),
  new Rameno(28000,6),
  new Sikmo(30000,800,180),
  new Zastav(31000)
  
/*
  new Sikmo(12000, 700, 0), 
  new Zastav(4000),
  new Rameno(6000,0),
  new Rameno(8000,1),
  new Rameno(10000,0),
  new Rameno(12000,1),
  new Rameno(14000,8),
  new Zastav (14050),
  new Sikmo(16000, 700, 180),
  new Sikmo(18000, 700, 45),
  new Zastav(20000),
  new Rameno(22000,2),
  new Rameno(24000,3),
  new Rameno(24000,8),
  new Sikmo(26000, 700, 225),
  new Sikmo(28000, 700, 0),
  new Zastav(30000),
  new Rameno(32000,4),
  new Rameno(34000,5),
  new Rameno(34000,8),
  new Sikmo(36000, 700, 180),
  new Sikmo(38000, 700, 225),
  new Zastav(40000),
  new Rameno(42000,6),
  new Rameno(44000,7),
  new Rameno(44000,8),
  new Sikmo(46000, 700, 45),
  new Zastav(48000) */
},
{
    new ChodNa(2000, 0.75, 0.3, 4000),
    new ChodNa(6010, 0.25, 0.8, 4000),
    new ChodNa(10020, 0.125, 0.8, 4000),
    new ChodNa(14030, 0.75, 0.3, 4000),
    new Zastav(48040)
/*
  new Sikmo(2000, 700, 0),
  new Sikmo(4000, 700, 30),  
  new Sikmo(6000, 700, 60),
  new Sikmo(8000, 700, 90),
  new Sikmo(10000, 700, 120),
  new Sikmo(12000, 700, 150),
  new Sikmo(14000, 700, 180),
  new Sikmo(16000, 700, 210),
  new Sikmo(18000, 700, 240),
  new Sikmo(20000, 700, 270),
  new Sikmo(22000, 700, 300),
  new Sikmo(24000, 700, 330),
  new Zastav(26000) */
  }
};
   



static int krok = 0;
static unsigned long cas_startu;

void setup_danceplan()
{
   int krok = 0;
   wait_for_start();
/*

   motors(700, 0, 0, 0);
   delay(2000);
   motors(-700, 0, 0, 0);
   delay(2000);
   
   delay(1000);
   
   motors(0, 700, 0, 0);
   delay(2000);
   motors(0, -700, 0, 0);
   delay(2000);

   delay(1000);

   motors(0, 0, 700, 0);
   delay(2000);
   motors(0, 0, -700, 0);
   delay(2000);

   delay(1000);
   
   motors(0, 0, 0, 700);
   delay(2000);
   motors(0, 0, 0, -700);

   delay(1000);
   while(1) {}
  */ 
   cas_startu = millis();
   Serial.print("dance start r");
   Serial.println(cislo_robota);
}

void loop_danceplan()
{
   if (krok == pocet_krokov[cislo_robota]) return;

   if (millis() - cas_startu > kroky[cislo_robota][krok]->cas_kroku)
   {
      Serial.print("krok "); Serial.println(krok);
      kroky[cislo_robota][krok]->vykonaj();
      krok ++;
      if (krok == pocet_krokov[cislo_robota]) stop_all_motors();
   }
}
