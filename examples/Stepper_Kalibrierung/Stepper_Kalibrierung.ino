#include "Arduino.h"
#include "TeensyStepper.h"
#define stepPinE1 6   // Freigabe-Pin des Treibers
#define stepPinE2 7   // Freigabe-Pin des Treibers
// ################## ENDLAGE PINs ####################
#define SW_PIN_A 20  // "rechts vorn v.o. vom Motor"
#define SW_PIN_B 21  //  links vorn
#define SW_PIN_C 22  //  links hinten
#define SW_PIN_D 23  //  rechts hinten

// ################## TASTEN PINs ####################
#define SW_PIN0 14  // Pin 14 : Reset Entlage
#define SW_PIN1 15  // Pin 15 : 
#define SW_PIN2 16  // Pin 16 : 
#define SW_PIN3 17  // Pin 17 : 
#define SW_PIN4 18  // Pin 18 : 
#define SW_PIN5 19  // Pin 19 : 

// ################## LED PIN ####################
#define LED_PIN 13  // interne LED

TeensyStepper s1(11, 12);
TeensyStepper s2(10, 9);

/*
int arr[4][6] = {
  { 0,  250,     2000, 1000,    0, 3500 },
  { 250, 250,  1000, 1000, 3500, 3500 },
  { 250,  0,  1000,    2000, 3500,    0 },
  { 0,   0,     2000,    2000,    0,    0 }
};
*/
int arr[4][3] = {
  { 0,    2000,  3500 },
  { 250,  1000,  3500 },
  { 250,  1000,     0 },
  { 0,    2000,     0 }
};

int stepwide_a=5000;
int stepwide_vs=100;
int Error_s1,Error_s2;
int a_s=10000;
int v_s=5000;
int v_start_s=100;
int a;
int v;
int v_start;
int e_sum1=0;
int e_sum2=0;

// Setzt Nullpunkt nach neu
void Referenziere(int ziel_s1, int ziel_s2){   

  // move two steppers simultaneously (not synchronized) wenn Entlage nicht betätigt

  if(digitalRead(SW_PIN_D)){
    s1.moveSlow(-100);
  };
  
  if(digitalRead(SW_PIN_C)){
    s2.moveSlow(-100);
  }; 

  //Serial.println("Start move");
  bool t =true;
  bool M1 = false;
  bool M2 = false;
  while (t){
    if(digitalRead(SW_PIN_D)==0){
      s1.NotStopp();
      M1=true;
    };
    if(digitalRead(SW_PIN_C)==0){
      s2.NotStopp();
      M2=true;
    };
    if(M1 && M2){
      t=false;
    };
    delay(1);
  }

  Error_s1=s1.getPosition()+250;
  Error_s2=s2.getPosition()+250;

  e_sum1+=Error_s1;
  e_sum2+=Error_s2;

  // Setze Nullpunkt Neu
  s1.setPosition(-250);
  s2.setPosition(-250);


  // move two steppers simultaneously (not synchronized) zum übergebenen Ziellpunkt
  s1.moveToPosition(ziel_s1);
  s2.moveToPosition(ziel_s2);

  //warte bis Entlage frei
  while (digitalRead(SW_PIN_C)==0 or digitalRead(SW_PIN_D)==0){
    delay(1);   
  }
  // warte auf Ankunft am Ziel
   while (s1.isMoving()|| s2.isMoving()){
    delay(10);
    if(digitalRead(SW_PIN5)==0){
      Serial.println();
      Serial.print(s1.getPosition());
      Serial.print("=");
      Serial.print(ziel_s1);
      Serial.print("   ");
      Serial.print(s2.getPosition());
      Serial.print("=");
      Serial.println(ziel_s2);
    }

  }

}

// Überprüft ungewolltes Anfahren der Entlagen (z.B durch Schrittverlust)
void pruefEntlage(){
  bool Merker=0;
  // Prüfe ob Entlage überfahren wurde
  if(digitalRead(SW_PIN_A)==0 or digitalRead(SW_PIN_B)==0 or digitalRead(SW_PIN_C)==0 or digitalRead(SW_PIN_D)==0){
    Merker=1;
    s1.NotStopp();
    s2.NotStopp();
    Serial.print("Nothalt");
    Serial.print(digitalRead(SW_PIN_A));
    Serial.print(digitalRead(SW_PIN_B));
    Serial.print(digitalRead(SW_PIN_C));
    Serial.println(digitalRead(SW_PIN_D));
  };
  // warte auf Reset Button
  if (Merker==1){
    while (digitalRead(SW_PIN0) == HIGH ){
      delay(1);
    }
    Referenziere(0,0);
  }
}

void move(int p1, int p2){
  s1.moveToPosition(p1);
  s2.moveToPosition(p2);
  while (s1.isMoving() || s2.isMoving()){
   pruefEntlage();
      delay(1);
  }
  delay(10);
  
}

void setup() {
  Serial.begin(11520);
  pinMode(stepPinE1, OUTPUT);  // Freigabe-Pin des Treibers
  pinMode(stepPinE2, OUTPUT);  // Freigabe-Pin des Treibers
  // ################## ENDLAGE PINs ####################
  pinMode(SW_PIN_A, INPUT);  // "rechts vorn v.o. vom Motor"
  pinMode(SW_PIN_B, INPUT);  //  links vorn
  pinMode(SW_PIN_C, INPUT);  //  links hinten
  pinMode(SW_PIN_D, INPUT);  //  rechts hinten
  // ################## TASTEN PINs ####################
  pinMode(SW_PIN0, INPUT);  // Pin 14 : Reset Button
  pinMode(SW_PIN1, INPUT);  // Pin 15 : 
  pinMode(SW_PIN2, INPUT);  // Pin 16 : 
  pinMode(SW_PIN3, INPUT);  // Pin 17 : 
  pinMode(SW_PIN4, INPUT);  // Pin 18 : 
  pinMode(SW_PIN5, INPUT);  // Pin 19 : 
  // ################## LED PIN ####################
  pinMode(LED_PIN, OUTPUT);  // interne LED

  //Gebe Regler frei
  // E ist Invertiert
  digitalWrite(stepPinE1, HIGH);
  digitalWrite(stepPinE2, HIGH);
  delay(10);
  digitalWrite(stepPinE1, LOW);
  digitalWrite(stepPinE2, LOW);
  delay(10);
  Serial.println("Regler freigegeben");
  v=v_s;
  v_start=v_start_s;
  a=a_s;
  s1.calcTimervalues(10000, 70000, 200);
  s2.calcTimervalues(10000, 70000, 200);
  Referenziere(0,0);
  e_sum1=0;e_sum2=0;
  
  Serial.println("--- Ermittle Parameter ---");
  Serial.print("Startwerte a: ");
  Serial.print(a);
  Serial.print(" v: ");
  Serial.print(v);
  Serial.print(" v_start: ");
  Serial.print(v_start);
  Serial.println(" ");
  Serial.println(" ");
 

  bool avail_1 = s1.calcTimervalues(v, a, v_start);
  bool avail_2 = s2.calcTimervalues(v, a, v_start);

  delay(1000);
  if(avail_1 && avail_2){
    for (int j=0;j<3;j+=1){
      v=v_s;
      v_start=v_start_s;
      a=a_s;
      bool restart = true;
      while (restart){
      //while (false){  
        avail_1 = s1.calcTimervalues(v, a, v_start);
        avail_2 = s2.calcTimervalues(v, a, v_start);
        Referenziere(0,0);
        for (int i=0;i<10;i++){
          move(arr[0][j],arr[1][j]);
          move(arr[2][j],arr[3][j]);
        }
        if(j>1)
          move(1000,1000);
        Referenziere(-200,-200);
        Serial.print("x");
        int e1=Error_s1;int e2=Error_s2;
        Referenziere(-200,-200);
        delay(5000);
        if(abs(Error_s1+e1)+abs(Error_s2+e2)>30||a>=520000){
          // a_max überschritten
          a-=stepwide_a;
          restart = false;
        }else{
          a+=stepwide_a;          
        }  
      }
      restart = true;
      while (restart){
        s1.calcTimervalues(v, a, v_start);
        s2.calcTimervalues(v, a, v_start);
        Referenziere(0,0);
        for (int i=0;i<10;i++){
          move(arr[0][j],arr[1][j]);
          move(arr[2][j],arr[3][j]);
        }
        if(j>1)
          move(1000,1000);
        Referenziere(-200,-200);
        int e1=Error_s1;int e2=Error_s2;
        Referenziere(-200,-200);
        Serial.print("#");
        delay(5000);
        if(abs(Error_s1+e1)+abs(Error_s2+e2)>30){
          // a_max überschritten
          v_start-=stepwide_vs;
          restart = false;
        }else{
          v_start+=stepwide_vs;
        }  
      }
      Serial.println("");
      Serial.print("S1: ");
      Serial.print(arr[0][j]);
      Serial.print(" --> ");
      Serial.print(arr[2][j]);
      Serial.print(" --> ");
      Serial.println(arr[0][j]);

      Serial.print("S2: ");
      Serial.print(arr[1][j]);
      Serial.print(" --> ");
      Serial.print(arr[3][j]);
      Serial.print(" --> ");
      Serial.println(arr[1][j]);
    
      Serial.print("Bei v= ");
      Serial.print(v);
      Serial.println(" sind folgende Werte nicht zu überschreiten: ");
      Serial.print("a: ");
      Serial.print(a);
      Serial.print(" v_start ");
      Serial.println(v_start);
      Serial.println();
      delay(90000);
    }
  }else{
    Serial.println("v  nicht erreichbar");
  }
  Serial.println("DONE");
}

void loop() { 
  delay(1000);
}
