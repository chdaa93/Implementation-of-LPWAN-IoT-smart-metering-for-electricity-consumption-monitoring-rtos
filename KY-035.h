//Autor: Chedy Souffargi

#include "Arduino.h"


class KY_035{
	public:

  void init(int pin);
  bool magnetDetection();
 


	private:

  bool b;
	int sensorPin;
};
