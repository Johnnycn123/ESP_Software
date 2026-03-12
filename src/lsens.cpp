#include "lsens.hpp"
#include <math.h>

lsens::lsens(PinName sens1, PinName sens2, PinName sens3, PinName sens4, PinName sens5, PinName sens6, PinName e1, PinName e2, PinName e3) :
  s1(sens1),
  s2(sens2),
  s3(sens3),
  s4(sens4),
  s5(sens5),
  s6(sens6), 
  en1(e1),
  en2(e2),
  en3(e3)
  {
  sensors = {&s1, &s2, &s3, &s4, &s5, &s6}; 
}

float lsens::read(int sel) {
  return (sel >= 0 && sel < 6) ? sensors[sel]->read() : -INFINITY;
}

float lsens::operator[](int sel) noexcept {
  return read(sel);
}

void lsens::enable(int sel) {
  switch (sel) {
    case 0:
      en1.write(1);
      en2.write(1);
      en3.write(1);
    break;
    
    case 1:
      en1.write(1);  
    break;
      
    case 2:
      en2.write(1);  
    break;
      
    case 3:
      en3.write(1);  
    break;
    
    default:
    break;    
  }
  return;
}

void lsens::disable(int sel) {
  switch (sel) {
    case 0:
      en1.write(0);
      en2.write(0);
      en3.write(0);
    break;
    
    case 1:
      en1.write(0);  
    break;
      
    case 2:
      en2.write(0);  
    break;
      
    case 3:
      en3.write(0);  
    break;
    
    default:
    break;    
  }
  return;
}

int lsens::read_all(float *buff, int offs) {
  if (NULL == buff) {
    printf("\r[ERROR]: Null input buffer for sensor read\n");
    return -1;
  }
  int i = 0;
  for (const auto& sensor : sensors) {
    buff[(i++) + offs] = sensor->read();
  }
  return 0;
}















