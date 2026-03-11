#include "lsens.hpp"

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

}

float lsens::read(int sel) {
  switch (sel) {
    case 1:
      return s1.read();  
    break;
      
    case 2:
      return s2.read();  
    break;
      
    case 3:
      return s3.read();  
    break;
      
    case 4:
      return s4.read();  
    break;
      
    case 5:
      return s5.read();  
    break;
      
    case 6:
      return s6.read();  
    break; 
    
    default:
      return -1.0f;
    break;
  }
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
  buff[0+offs] = s1.read();
  buff[1+offs] = s2.read();
  buff[2+offs] = s3.read();
  buff[3+offs] = s4.read();
  buff[4+offs] = s5.read();
  buff[5+offs] = s6.read();
  
  return 0;
}
