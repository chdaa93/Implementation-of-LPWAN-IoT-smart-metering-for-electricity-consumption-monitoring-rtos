//Autor: Chedy Souffargi
#include "KY-035.h"


void KY_035::init(int pin){
 
  sensorPin=pin;
 
}

bool KY_035::magnetDetection(){
	
if((analogRead(sensorPin)<2050) || (analogRead(sensorPin)> 2150)) 
{
b=false;

}
else {
  b=true;
}
return b;
}
