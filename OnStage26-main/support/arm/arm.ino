#include <Servo.h>

#define buzzer 6

#define PAZA   0
#define LAKET  1
#define ZLOMZAPASTIE 2
#define OTOCZAPASTIE 3
#define PRSTY 4
#define OTACA 5


void print_usage()
{
  Serial.println("Control keys:");
  Serial.println(" * / :  select servo");
  Serial.println(" + - :  move servo");
}

int cislo_robota;
Servo s[6];
int selected_servo = 0;
//int positions[6] = {74, 132, 179, 104, 113, 192};

int positions[6];
int positions_robots[2][6] = { //{110, 32, 95, 122, 83, 78},
                               {30, 70, 122, 97, 61, 145 },
                               {78, 117, 130, 97, 126, 29} };  // treba doladit 0 a 5
//int positions[6] = {110, 104, 142, 122, 83, 78};

// RAMENO NORMALNA POZICIA ROBOT No.0 positions[6] = {110, 32, 95, 122, 83, 78};
// RAMENO DIVNA POZICIA SMEROM HORE ROBOT No.0 positions[6] = {110, 104, 142, 122, 83, 78};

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
  if (cislo_robota < 2)
    for (int i = 0; i < 6; i++)
      positions[i] = positions_robots[cislo_robota][i];
}

int motor_pins[6] = { 27, 26, 22, 9, 8, 7 };
void setup()
{
  Serial.begin(115200);
  delay(2000);
  setup_config();
  delay(2000);
  

  delay(3000);
  print_usage();

  for (int i = 0; i < 6; i++)
  {
    s[i].attach(motor_pins[i], 500, 2500);
    s[i].write(positions[i]);
    delay(1000);
  }
}

char key_up[7] = "qwerty";
char key_down[7] = "asdfgh";

void execute_command(char cmd)
{
  int update_servo = 0;
  int update_position = 0;
  
  for (int i = 0; i < 6; i++)
    if (cmd == key_up[i])
    {
       if (positions[i] < 180) 
         positions[i]++;
       s[i].write(positions[i]);
       Serial.print(i); Serial.print(": ");
       Serial.println(positions[i]);
    }
    else if (cmd == key_down[i])
    {
       if (positions[i] > 0) 
         positions[i]--;
       s[i].write(positions[i]);
       Serial.print(i); Serial.print(": ");
       Serial.println(positions[i]);
    }
    
  switch (cmd)
  {
    case '*': if (selected_servo < 5) selected_servo++; update_servo = 1;  break;
    case '/': if (selected_servo > 0) selected_servo--; update_servo = 1; break;
    case '+': if (positions[selected_servo] < 1000) positions[selected_servo]++; update_position = 1; break;
    case '-': if (positions[selected_servo] > -1000) positions[selected_servo]--; update_position = 1;  break;
    case '?': print_usage(); break;
    case ' ': Serial.println("--------------"); 
              for (int i = 0; i < 6; i++) 
              { 
                  Serial.print(i); Serial.print(": "); Serial.println(positions[i]); 
              } 
              break;                  
  }
  if (update_servo)
  {
    Serial.print("Servo ");
    Serial.println(selected_servo);
  }
  if (update_position)
  {
    s[selected_servo].write(positions[selected_servo]);
    Serial.println(positions[selected_servo]);
  }
}

void loop()
{
  char cmd = Serial.read();
  execute_command(cmd);
}
