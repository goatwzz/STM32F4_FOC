/* Extended offline load sweep using the same PMSM and controller as the host suite. */
#define main normal_host_suite
#include "test_foc.c"
#undef main

int main(void)
{
  OpenLoopMotor_Init();
  TorqueControl_Init();
  plant_reset();
  CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
  plant_run(TEST_ALIGN_MS*.001f+1.0f);
  TorqueControl_Stop();
  const int rates[]={30,100,175};
  const int travels[]={30,90,147,185};
  puts("hand,mirror,rpm,travel_deg,holding_ma,error_deg,final_rpm");
  for (unsigned hand=0;hand<2;hand++)
    for (int mirror=-1;mirror<=1;mirror+=2)
      for (int sign=-1;sign<=1;sign+=2)
        for (unsigned i=0;i<3;i++)
          for (unsigned j=0;j<4;j++) {
            unsigned held=1-hand;
            CHECK(TorqueControl_StartLink(plant_raw(0),plant_raw(1),0,mirror*100));
            prescribed[0]=prescribed[1]=1;
            hand_speed[held]=0;
            hand_speed[hand]=sign*rates[i]*FOC_TWO_PI/60.0f;
            plant_run((float)travels[j]/(6*rates[i]));
            hand_speed[hand]=0;
            plant_run(.2f);
            int ma=TorqueControl_GetEffectiveTarget(hand+1);
            CHECK(sign*ma<=-99);
            CHECK(mirror*sign*TorqueControl_GetEffectiveTarget(held+1)>=99);
            prescribed[hand]=0;
            plant_run(1.5f);
            float err=(TorqueControl_GetPosition(hand+1)-mirror*TorqueControl_GetPosition(held+1))*180.0f/FOC_PI;
            float rpm=plant[hand].speed*60.0f/FOC_TWO_PI;
            printf("%u,%d,%d,%d,%d,%.4f,%.4f\n",hand+1,mirror,sign*rates[i],travels[j],ma,err,rpm);
            fflush(stdout);
            CHECK(fabsf(err)<2 && fabsf(rpm)<2);
            prescribed[held]=0;
            TorqueControl_Stop();
          }
  return 0;
}
