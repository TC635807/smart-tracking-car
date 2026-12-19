#include "student_work.h"
typedef char NameLengthCheck[(sizeof(BLUETOOTH_DEVICE_NAME)>1&&sizeof(BLUETOOTH_DEVICE_NAME)<=19)?1:-1];

int Car_ServoPulse(float degrees) {
 float a,p;int pulse;
 if(degrees>30) degrees=30;if(degrees< -30) degrees= -30;
 a=degrees*0.01745329252f;p=-0.628f*a*a*a+1.269f*a*a-1.772f*a;
 pulse=car_params.servo_center+(int)(p*640.62f);
 return pulse<800?800:(pulse>2200?2200:pulse);
}

/* 根据同一标定曲线反算指令角，不是传感器实测角。 */
float Car_PulseAngle(int pulse) {
 float lo=-65,hi=65,mid,a,p;int i;
 for(i=0;i<20;++i) {
  mid=(lo+hi)*0.5f;a=mid*0.01745329252f;
  p=car_params.servo_center+(-0.628f*a*a*a+1.269f*a*a-1.772f*a)*640.62f;
  if(p>pulse) lo=mid;else hi=mid;
 }
 return (lo+hi)*0.5f;
}
