#include<Arduino.h>


//Connections

int SENSOR_N=8;
int IR_ARRAY[]={35,34,33,32,4,15,36,39};
int IR_ENABLE=5;

int LM_FWD=27,LM_RVS=14,RM_FWD=26,RM_RVS=25;
int LM_PWM=13,RM_PWM=12;
int LED_L=16,LED_R=17;

//Constants
float SENSOR_WEIGHTS[]={10.0f,20.0f,30.0f,40.0f,50.0f,60.0f,70.0f,80.0f};
float SENSOR_CENTER=45.0f;
int IR_THRESHOLD=4000;

int BASE_SPEED=120;
int MAX_SPEED=150;
float Kp=4.0f;
float Kd=25.0f;

int LEFT=1;
int RIGHT=-1;
int STRAIGHT=0;

int TURN_SPEED=100;
int PRETURN_WAIT_TIME=120;

int TIME_PER_CM=3; //seconds/cm

int MOTOR_GUARD=1;

//Auto Callibration Variables
int *REF_IR_READ =new int[SENSOR_N];
int CALIBRATION_SPEED=50;

//Update Variables
int *sensorRead= new int[SENSOR_N];
int sensorReadb;
int activeSensorCount;

float weightedReadSum;
float weightedReadAvg;

float eSignal;
float prevESignal;
float dESignal;

float pidCorrection;

int lmSpeed;
int rmSpeed;
int direction;


void readIR(){
     sensorReadb=0;
     activeSensorCount=0;
     weightedReadSum=0.0f;
     digitalWrite(IR_ENABLE,HIGH);
     delayMicroseconds(15);
     for(int i=0;i<SENSOR_N;i++){
          int rawRead=analogRead(IR_ARRAY[i]);
          if(rawRead>IR_THRESHOLD){
               sensorRead[i]=1;
               activeSensorCount++;
          }
          else{
               sensorRead[i]=0;
          }
          weightedReadSum+=sensorRead[i]*SENSOR_WEIGHTS[i];
          sensorReadb=(sensorReadb<<1)|sensorRead[i];
          Serial.printf("%d",sensorRead[i]);
     }
     if(activeSensorCount>0){
     weightedReadAvg=weightedReadSum/activeSensorCount;
     }
     eSignal=SENSOR_CENTER-weightedReadAvg;
     digitalWrite(IR_ENABLE,LOW);
     delayMicroseconds(15);
}
void lightLed(int L_LED, int R_LED){
     digitalWrite(LED_L,L_LED);
     digitalWrite(LED_R,R_LED);
}
void driveMotor(int L_PWM, int R_PWM){
     if(L_PWM<0){
          digitalWrite(LM_FWD,0);
          digitalWrite(LM_RVS,1);
     }
     else{
          digitalWrite(LM_FWD,1);
          digitalWrite(LM_RVS,0);
     }
     if(R_PWM<0){
          digitalWrite(RM_FWD,0);
          digitalWrite(RM_RVS,1);
     }
     else{
          digitalWrite(RM_FWD,1);
          digitalWrite(RM_RVS,0);
     }

     L_PWM=constrain(L_PWM,-MAX_SPEED,MAX_SPEED);
     R_PWM=constrain(R_PWM,-MAX_SPEED,MAX_SPEED);

     if(MOTOR_GUARD){
     analogWrite(LM_PWM,abs(L_PWM));
     analogWrite(RM_PWM,abs(R_PWM));
     }
}

void moveCM(int distance){
     unsigned long moveTime=distance*TIME_PER_CM;
     unsigned long startTime=millis();
     while(millis()-startTime < moveTime){
          if(distance<0)
          driveMotor(-BASE_SPEED,-BASE_SPEED);
          else
          driveMotor(BASE_SPEED,BASE_SPEED);
     }
}
void turnLeft(){
     lightLed(1,0);
     while(sensorRead[4]!=1){
          driveMotor(-TURN_SPEED,TURN_SPEED);
          readIR();
          
     }
     direction=STRAIGHT;
     lightLed(0,0);
}
void turnRight(){
     lightLed(0,1);
     while(sensorRead[3]!=1){
          driveMotor(TURN_SPEED,-TURN_SPEED);
          readIR();
     }
     direction=STRAIGHT;
     lightLed(0,0);
}
void PIDControl(){
     dESignal=eSignal-prevESignal;
     pidCorrection=Kp*eSignal+Kd*dESignal;

     switch(sensorReadb){
          case 0b00001111: direction = LEFT; break;
          case 0b00011111: direction = LEFT; break;
          case 0b00111111: direction = LEFT; break;
          
          case 0b11110000: direction = RIGHT; break;
          case 0b11111000: direction = RIGHT; break;
          case 0b11111100: direction = RIGHT; break;
          
          // default: direction=STRAIGHT; break;
     }
}
void pathControl(){
     if(sensorReadb==0){
          if(direction!=STRAIGHT){
               delay(PRETURN_WAIT_TIME);
               if(direction==LEFT){
                    turnLeft();
               }
               else{
                    turnRight();
               }
          }
     }
     else if(sensorReadb==255){
          lightLed(1,1);
          moveCM(10);
          readIR();

          while(sensorReadb==255){
               driveMotor(0,0);
               readIR();
          }
          if(sensorReadb==0){
               direction=-direction; //todo
          }
          else if(sensorReadb>0 && sensorReadb<255){
               direction=STRAIGHT;
          }
     }
}
void callibrateSensor(){
     int *MAX_IR_READ =new int[SENSOR_N];
     int *MIN_IR_READ =new int[SENSOR_N];
     for(int i=0;i<SENSOR_N;i++){
          MAX_IR_READ[i]=0;
          MIN_IR_READ[i]=4096;
     }

     int testDirections[][2]={
          {-1,1},
          {1,-1},
          {1,-1},
          {1,-1}
     };
     for(int i=0;i<4;i++){
          driveMotor(CALIBRATION_SPEED*testDirections[i][0],CALIBRATION_SPEED*testDirections[i][1]);
          for (int sweep = 0; sweep < 500; sweep++) {
               for (int i = 0; i < SENSOR_N; i++) {                
                    sensorRead[i] = analogRead(IR_ARRAY[i]);
                    MAX_IR_READ[i] = max(MAX_IR_READ[i], sensorRead[i]);
                    MIN_IR_READ[i] = min(MAX_IR_READ[i], sensorRead[i]);
               }
          }
          driveMotor(0,0);
          delay(200);
     }
     for(int i=0;i<SENSOR_N;i++){
          REF_IR_READ[i]=(MAX_IR_READ[i]+MIN_IR_READ[i])/2.0;
     }
}
void setup(){
     Serial.begin(115200);
     delay(2000);
     Serial.println("SERIAL MONITOR STARTED");
     
     pinMode(IR_ENABLE,OUTPUT);

     pinMode(LM_FWD,OUTPUT);
     pinMode(LM_RVS,OUTPUT);
     pinMode(RM_FWD,OUTPUT);
     pinMode(RM_RVS,OUTPUT);

     pinMode(LED_L,OUTPUT);
     pinMode(LED_R,OUTPUT);

     analogReadResolution(12);
     analogWriteResolution(8);

     // callibrateSensor();
}
void loop(){
     readIR();
     PIDControl();
     pathControl();
     lmSpeed=BASE_SPEED+pidCorrection;
     rmSpeed=BASE_SPEED-pidCorrection;
     driveMotor(lmSpeed,rmSpeed);
     Serial.printf(" ws: %f, lp: %f ,e: %f de: %f, Q: %f l: %d r: %d, %u , %d \n",weightedReadSum,weightedReadAvg,eSignal,dESignal,pidCorrection,lmSpeed,rmSpeed,sensorReadb,direction);
     prevESignal=eSignal;
}