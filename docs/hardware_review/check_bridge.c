#define main suite_main
#include "test_foc.c"
#undef main
static void trip(void){
 TorqueControl_CurrentSample(1,900,0);
 assert(TorqueControl_GetState()==TORQUE_CONTROL_FAULT_OVERCURRENT);
 assert(!(mock_gpio.pins&3));
}
static void after_second(void){mock_pending_irq=trip;}
static void after_first(void){mock_pending_irq=after_second;}
int main(void){ OpenLoopMotor_Init(); TorqueControl_Init();
 for(unsigned k=0;k<3;k++){
 reset();sample_power_off=(k==2);
 assert(TorqueControl_Start(8000,8000));
 unsigned end=k==2?FOC_OWNER_HOLD_MS+FOC_ROUTE_BLANK_MS:(k+1)*FOC_OWNER_HOLD_MS;
 for(unsigned i=1;i<end;i++)tick(8000,8000,3);
 mock_pending_irq=after_first;
 tick(8000,8000,3);
 printf("t=%u overcurrent=%d EN_mask=%u\n",end,TorqueControl_GetState()==TORQUE_CONTROL_FAULT_OVERCURRENT,mock_gpio.pins&3);
 }
 return 0;
}
