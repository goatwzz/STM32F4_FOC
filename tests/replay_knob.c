/* Replay sampled hand motion into the PMSM fixture, then simulate release.
 * Input: trial id, milliseconds, M1 degrees. No physical hardware access. */
#define main host_suite_main
#include "test_foc.c"
#undef main

static void release_knob(int trial)
{
  prescribed[0]=0;
  plant_run(1.8f);
  int gear=TorqueControl_Gear();
  const float origin=0.0f; /* Check the original physical center. */
  float angle=TorqueControl_GetPosition(1)*180.0f/FOC_PI;
  float follower=TorqueControl_GetPosition(2)*180.0f/FOC_PI;
  float target=(gear-2)*120.0f;
  CHECK(gear>=1 && gear<=3);
  CHECK(fabsf(angle-origin-target)<4.0f);
  CHECK(fabsf(follower-target)<4.0f);
  printf("%d,%d,%.3f,%.3f,%.3f,%.3f\n",trial,gear,angle,origin,angle-origin,follower);
  TorqueControl_Stop();
}

int main(void)
{
  int id,last=-1;
  unsigned tick,prev=0;
  float angle,old=0;
  OpenLoopMotor_Init();
  TorqueControl_Init();
  puts("trial,gear,physical_deg,origin_deg,logical_deg,follower_deg");
  while (scanf("%d%u%f",&id,&tick,&angle)==3) {
    CHECK(id>0 && isfinite(angle));
    if (id!=last) {
      if (last>=0) release_knob(last);
      plant_reset();
      CHECK(TorqueControl_StartSpeed(plant_raw(0),plant_raw(1),0));
      plant_run(TEST_ALIGN_MS*.001f+1);
      TorqueControl_Stop();
      CHECK(TorqueControl_StartKnob(plant_raw(0),plant_raw(1)));
      prescribed[0]=1;
      last=id;
    } else {
      unsigned elapsed=tick-prev;
      CHECK(elapsed>0 && elapsed<=80);
      hand_speed[0]=(angle-old)*FOC_PI/180.0f*1000.0f/elapsed;
      plant_run(elapsed*.001f);
    }
    old=angle;
    prev=tick;
  }
  CHECK(last>0 && feof(stdin));
  release_knob(last);
  return 0;
}
