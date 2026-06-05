#include "Arduino.h"
#include "TeensyStepper.h"
#define stepPinE1 6   // Freigabe-Pin des Treibers
#define stepPinE2 7   // Freigabe-Pin des Treibers
// ################## ENDLAGE PINs ####################
#define SW_PIN_A 20  // "rechts vorn v.o. vom Motor"
#define SW_PIN_B 21  //  links vorn
#define SW_PIN_C 22  //  links hinten
#define SW_PIN_D 23  //  rechts hinten

// Analog Pin Temperatur
#define pin_t_s1 24
#define pin_t_s2 26

// ################## TASTEN PINs ####################
#define SW_PIN0 14  // Pin 14 : Reset Entlage
#define SW_PIN1 15  // Pin 15 : 
#define SW_PIN2 16  // Pin 16 : 
#define SW_PIN3 17  // Pin 17 : 
#define SW_PIN4 18  // Pin 18 : 
#define SW_PIN5 19  // Pin 19 : 

// ################## LED PIN ####################
#define LED_PIN 13  // interne LED

String datenString=" ";
int counter = 0;
// Grenzwerte Motor
int a = 150'000;
int v = 20'000;
int v_start = 1000;

int s1_max=3500;
int s2_max=3500;

// lege Motoren an 
TeensyStepper s1(11, 12);
TeensyStepper s2(10, 9);

int t_s1,t_s2;


// Variablen für Programmauswahl
char Mode;
int value_1,value_2;
bool newDataFlag = 0;

// Wertet Befehl von serieller Schnittstelle aus
void parseCommand(char* data) {
  if (data[0] < 'A' || data[0] > 'Z') return;
  Mode = data[0];
  char* p1 = strchr(data, '_');
  char* p2 = strrchr(data, '_');
  if (p1 && p2 && p1 != p2) {
    value_1 = atoi(p1 + 1);
    value_2 = atoi(p2 + 1);
  }
}

// liest serielle Schnittstelle aus
void readSerialCommand() {
  static char buffer[32];
  static byte index = 0;

  while (Serial.available()) {
    newDataFlag=1;
    char c = Serial.read();
    // Zeilenenden ignorieren
    if (c == '\n' || c == '\r') {
      continue;
    }

    if (c == ';') {
      buffer[index] = '\0';
      index = 0;
      parseCommand(buffer);
    }
    else if (index < sizeof(buffer) - 1) {
      buffer[index++] = c;
    }
  }
}

// Beispiel-Ausgabe des Befehls zum Testen
void printSerialCommand(){
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();

    Serial.print("Char: ");
    Serial.print(Mode);
    Serial.print("  Int1: ");
    Serial.print(value_1);
    Serial.print("  Int2: ");
    Serial.println(value_2);
  }
}


// Setzt Nullpunkt nach neu
void Referenziere(int ziel_s1, int ziel_s2){   
  // move two steppers wenn Entlage nicht betätigt
  if(digitalRead(SW_PIN_D)){
    s1.moveSlow(-600);
  };
  
  if(digitalRead(SW_PIN_C)){
    s2.moveSlow(-600);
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

  // Gebe seit letzter Referenzierung verlorene Schritte aus
  Serial.print("Error S1: ");
  Serial.print(s1.getPosition()+50);
  Serial.print(" Error S2: ");
  Serial.println(s2.getPosition()+50);

  // Setze Nullpunkt Neu
  s1.setPosition(-50);
  s2.setPosition(-50);


  // move two steppers simultaneously (not synchronized) zum übergebenen Ziellpunkt
  s1.moveToPosition(ziel_s1);
  s2.moveToPosition(ziel_s2);
  //warte bis Entlage frei
  while (digitalRead(SW_PIN_C)==0 or digitalRead(SW_PIN_D)==0){
    delay(1);   
  }
  // warte auf Ankunft am Ziel
   while (s1.isMoving()|| s2.isMoving()){
    pruefEntlage();
    delay(1);
  }
}

// Setzt Nullpunkt neu durch referenzierung auf obere entlagen
void MaxRef(int ziel_s1, int ziel_s2){   
  // move two steppers wenn Entlage nicht betätigt

  if(digitalRead(SW_PIN_A)){
    s1.moveSlow(600);
  };
  
  if(digitalRead(SW_PIN_B)){
    s2.moveSlow(600);
  }; 
  //Serial.println("Start move");
  bool t =true;
  bool M1 = false;
  bool M2 = false;
  while (t){
    if(digitalRead(SW_PIN_A)==0){
      s1.NotStopp();
      M1=true;
    };
    if(digitalRead(SW_PIN_B)==0){
      s2.NotStopp();
      M2=true;
    };
    if(M1 && M2){
      t=false;
    };
    delay(1);
  }
  
  // Setze Nullpunkt Neu
  s1.setPosition(s1_max+50);
  s2.setPosition(s2_max+50);

  delay(500);
  // move two steppers simultaneously (not synchronized) zum übergebenen Ziellpunkt
  s1.moveToPosition(ziel_s1);
  s2.moveToPosition(ziel_s2);
  //warte bis Entlage frei
  while (digitalRead(SW_PIN_A)==0 or digitalRead(SW_PIN_B)==0){
    delay(1);   
  }
  // warte auf Ankunft am Ziel
   while (s1.isMoving()|| s2.isMoving()){
    pruefEntlage();
    delay(1);
  }
}

// Ermittelt maximalen Verfahrbereich der Achse
void Verfahrbereich(int ziel_s1, int ziel_s2){
  // 
  Referenziere(0,0);
  move(4000,4000);
  // sichere Parameter
      
  // move two steppers simultaneously (not synchronized) wenn Entlage nicht betätigt
  if(digitalRead(SW_PIN_A)){
    s1.moveSlow(600);
  };
  if(digitalRead(SW_PIN_B)){
    s2.moveSlow(600);
  }; 
  //Serial.println("Start move");
  bool t =true;
  bool M1 = false;
  bool M2 = false;
  while (t){
    if(digitalRead(SW_PIN_A)==0){

      s1.NotStopp();
      M1=true;
    };
    if(digitalRead(SW_PIN_B)==0){
      s2.NotStopp();
      M2=true;
    };
    if(M1 && M2){
      t=false;
    };
    delay(1);
  }

  s1_max=s1.getPosition()-50;
  s2_max=s2.getPosition()-50;

  // Gebe verfügbare Wegstrecke aus
  Serial.print("Weg S1: ");
  Serial.print(s1_max);
  Serial.print(" Weg S2: ");
  Serial.println(s2_max);


  // move two steppers simultaneously (not synchronized) zum übergebenen Ziellpunkt
  s1.moveToPosition(ziel_s1);
  s2.moveToPosition(ziel_s2);
  //warte bis Entlage frei
  while (digitalRead(SW_PIN_C)==0 or digitalRead(SW_PIN_D)==0){
    delay(1);   
  }
  // warte auf Ankunft am Ziel
   while (s1.isMoving()|| s2.isMoving()){

    delay(1);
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
  delay(1);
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
  // Temperatursensoren
  pinMode(pin_t_s1, INPUT);
  pinMode(pin_t_s2, INPUT);

  //Gebe Regler frei
  // E ist Invertiert
  digitalWrite(stepPinE1, HIGH);
  digitalWrite(stepPinE2, HIGH);
  delay(10);
  digitalWrite(stepPinE1, LOW);
  digitalWrite(stepPinE2, LOW);
  delay(10);
  //Serial.println("Regler freigegeben");
 
  s1.calcTimervalues(v, a, v_start);
  s2.calcTimervalues(v, a, v_start);
  //Verfahrbereich(0,0);  
  
  

  
}

void loop() {
  //Serial.print(digitalRead(SW_PIN_A));
  //Serial.println(digitalRead(SW_PIN_B));
  //delay(100);
  pruefEntlage();
  readSerialCommand();
  
if(newDataFlag){
  //printSerialCommand();
  // Prüfe Modus
    switch (Mode){
      // Disenabel_0_0;
      case 'D':
        digitalWrite(stepPinE1, HIGH);
        digitalWrite(stepPinE2, HIGH);
        delay(1);
        //Serial.println("Reglerfreigabe entzogen");
        Serial.println("DONE_D_0_0;;");
        break;

      // Enabel_0_0;
      case 'E':
        if (value_1<0 or value_2<0 || value_1>s1_max or value_2>s1_max){
          Serial.println("----- WARNUNG -----");
          Serial.println("Zielposition nicht erreichbar");
          Serial.println("----- WARNUNG -----");
        }else{
          digitalWrite(stepPinE1, HIGH);
          digitalWrite(stepPinE2, HIGH);
          delay(10);
          digitalWrite(stepPinE1, LOW);
          digitalWrite(stepPinE2, LOW);
          delay(10);
          Referenziere(value_1,value_2);
          Serial.print("DONE_E_");
          Serial.print(value_1);
          Serial.print("_");
          Serial.print(value_2);
          Serial.println(";");
        }
        break;    

      // Fahrbereich_0_0;
      case 'F':
        if (value_1<0 or value_2<0 || value_1>s1_max or value_2>s1_max){
          Serial.println("----- WARNUNG -----");
          Serial.println("Zielposition nicht erreichbar");
          Serial.println("----- WARNUNG -----");
        }else{
          //Serial.println("Ermittle Verfahrbereich");    
          Verfahrbereich(value_1,value_2);
          Serial.print("DONE_F_");
          Serial.print(value_1);
          Serial.print("_");
          Serial.print(value_2);
          Serial.println(";");
        }
        break;  
      
      // GO_S1_S2
      case 'G':
        if (value_1<0 or value_2<0 || value_1>s1_max or value_2>s1_max){
          Serial.println("----- WARNUNG -----");
          Serial.println("Zielposition nicht erreichbar");
          Serial.println("----- WARNUNG -----");
        }else{
          s1.moveToPosition(value_1);
          s2.moveToPosition(value_2);
          datenString = String("DONE_G_") + value_1 + "_" + value_2 + ";";
          counter=0;
        }  
        break;

      // Referenziere_0_0;
      case 'R':
        if (value_1<0 or value_2<0 || value_1>s1_max or value_2>s1_max){
          Serial.println("----- WARNUNG -----");
          Serial.println("Zielposition nicht erreichbar");
          Serial.println("----- WARNUNG -----");
        }else{   
          Referenziere(value_1,value_2);
          Serial.print("DONE_R_");
          Serial.print(value_1);
          Serial.print("_");
          Serial.print(value_2);
          Serial.println(";");
        }
        break;

      // Schnellreferenzieren_0_0;
      case 'S':
        if (value_1<0 or value_2<0 || value_1>s1_max or value_2>s1_max){
          Serial.println("----- WARNUNG -----");
          Serial.println("Zielposition nicht erreichbar");
          Serial.println("----- WARNUNG -----");
        }else{
          //Serial.println("Starte Schnellreferenzierung");  
          move(value_1,value_1);
          //delay(500);
          MaxRef(value_2,value_2);
          //Serial.println("Schnellreferenzierung beendet");
          Serial.print("DONE_S_");
          Serial.print(value_1);
          Serial.print("_");
          Serial.print(value_2);
          Serial.println(";");
        }
        break;

      

      // Temperatur_wert1_wert2;
      case 'T':
          // Überwache Motortemperatur
        t_s1 = analogRead(pin_t_s1);
        t_s2 = analogRead(pin_t_s2);
        Serial.print("DONE_T_");
          Serial.print(t_s1);
          Serial.print("_");
          Serial.print(t_s2);
          Serial.println(";");
        break; 

    }
    newDataFlag=0;
  }
  if(digitalRead(SW_PIN1) == LOW ){
      Referenziere(0,0);
  }
  
  // Überwache Motortemperatur
  t_s1 = analogRead(pin_t_s1);
  t_s2 = analogRead(pin_t_s2);

  //Serial.print("Temperatur:");
  /*
  Serial.print(t_s1);
  Serial.print(";");
  Serial.print(t_s2);
  Serial.println(";");
*/
  if (datenString != " "){
    if (s1.isMoving() || s2.isMoving()){
      ;
      /*
      Serial.print(s1.getCurrentCommandType());
      Serial.print(" ");
      Serial.print(s1.get_CommandIndex());
      Serial.print(" ");
      Serial.print(s1.getCurrentCommandValueI());
      Serial.print(" ");
      Serial.print(s1.getCurrentCommandValueS());
      Serial.print("   ");
      Serial.print(s2.getCurrentCommandType());
      Serial.print(" ");
      Serial.print(s2.get_CommandIndex());
      Serial.print(" ");
      Serial.print(s2.getCurrentCommandValueI());
      Serial.print(" ");
      Serial.println(s2.getCurrentCommandValueS());
      */
    }else{
      Serial.print("DONE_");
      Serial.println(datenString);
      datenString=" ";
    }
    
    /* if(counter==10){
      Serial.print("DONE_");
      Serial.println(datenString);
      datenString=" ";
    }else{
      counter+=1;
    }
    */
  }  
  delay(10);

}


