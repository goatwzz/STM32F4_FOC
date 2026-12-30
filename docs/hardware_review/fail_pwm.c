#define main suite_main
#include "test_foc.c"
#undef main
unsigned failed;
int main(void){
 OpenLoopMotor_Init(); TorqueControl_Init();
 TorqueControl_SetAcquisitionReady(1);
 for(unsigned i=0;i<100;i++){mock_tick++;sample();}
 int accepted=TorqueControl_Start(8000,8000);
 printf("CH2 errors=%u, closed accepted=%d, EN=%u\n",failed,accepted,mock_gpio.pins&3);
 TorqueControl_Stop();
 OpenLoopMotor_SetTargetRpm(35);
 OpenLoopMotor_Start(1);
 printf("open running=%d, EN=%u\n",OpenLoopMotor_IsRunning(1),mock_gpio.pins&3);
 return 0;
}
