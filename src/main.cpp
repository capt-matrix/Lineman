#include<Arduino.h>


//Connections

int SENSOR_N=8;
int IR_ARRAY[]={35,34,33,32,4,15,36,39};
int IR_ENABLE=5;

//Update Variables
int *SENSOR_READ= new int[SENSOR_N];
void setup(){
     pinMode(IR_ENABLE,OUTPUT);

     analogReadResolution(12);
     
     Serial.begin(115200);
}

void loop(){
     digitalWrite(IR_ENABLE,HIGH);
     delayMicroseconds(15);
     for(int i=0;i<SENSOR_N;i++){
          int rawRead=analogRead(IR_ARRAY[i]);
          SENSOR_READ[i]=(rawRead>4000)?1:0;
          Serial.printf("IR%d : %u ",i,SENSOR_READ[i]);
     }
     Serial.println();
     digitalWrite(IR_ENABLE,LOW);
     delayMicroseconds(15);
}

