#include "foc_trial.h"
#include "torque_control.h"
#include "foc_math.h"
#include "foc_config.h"
#include "open_loop_motor.h"
#include "foc_trace.h"
#include <string.h>

/* A5 5A, op, id16, signed target16, duration (live seconds except
 * legacy i, bench commands in 100 ms), five gain
 * percentages, CRC16/XMODEM of preceding bytes. All integers big endian. */
#define TRIAL_RX_RING_SIZE 64U
static uint8_t frame[15], used;
static uint8_t rx_ring[TRIAL_RX_RING_SIZE];
static uint32_t rx_tick[TRIAL_RX_RING_SIZE];
static volatile uint8_t rx_head, rx_tail;
static uint32_t last_rx;
static uint16_t id;
static uint8_t status; /* 0 idle, 1 active, 2 complete, 3 aborted, 4 rejected, 5 live stop ack */
static uint32_t heartbeat, started, duration, run_start;
static uint8_t running;
static const char *stop_reason="idle";
static uint8_t stop_axis;
const char *Trial_StopReason(void) { return stop_reason; }
uint8_t Trial_StopAxis(void) { return stop_axis; }
static uint8_t live;
uint8_t Trial_LiveOp(void) { return status == 1 ? live : 0U; }
static int16_t saved_current, trial_target;
int16_t Trial_Target(void) { return Trial_LiveOp()=='g' ? TorqueControl_KnobCode() : trial_target; }

uint16_t Trial_Id(void) { return id; }
uint8_t Trial_Status(void) { return status; }

/* Display-only frames never change the control session, heartbeat or UI page. */
static uint8_t display_mode;
static int16_t display_detail;
static uint32_t display_tick, local_tick;
static uint8_t local_priority;

uint8_t Trial_DisplayMode(int16_t *detail)
{
  if (!display_mode || HAL_GetTick()-display_tick >= 1600U) return 0;
  *detail=display_detail;
  return display_mode;
}

void Trial_Byte(uint8_t b)
{
  uint8_t next = (uint8_t)((rx_head + 1U) & (TRIAL_RX_RING_SIZE - 1U));
  if (next == rx_tail) return;
  rx_ring[rx_head] = b;
  rx_tick[rx_head] = HAL_GetTick();
  __asm__ volatile ("" ::: "memory");
  rx_head = next;
}

static uint16_t word(const uint8_t *p) { return (uint16_t)((p[0]<<8) | p[1]); }
static uint8_t valid(const uint8_t *p)
{
  uint16_t crc = 0;
  for (unsigned i=0; i<13; ++i) {
    crc ^= (uint16_t)p[i]<<8;
    for (unsigned bit=0; bit<8; ++bit)
      crc = (uint16_t)((crc<<1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
  }
  return crc == word(p+13);
}

void Trial_Process(MotorUI *ui, uint8_t local_event, uint8_t (*ready)(uint16_t *, uint16_t *))
{
  uint8_t p[sizeof(frame)], op = 0;
  uint32_t now = HAL_GetTick();
  while (rx_tail != rx_head) {
    uint8_t b = rx_ring[rx_tail];
    uint32_t ts = rx_tick[rx_tail];
    __asm__ volatile ("" ::: "memory");
    rx_tail = (uint8_t)((rx_tail + 1U) & (TRIAL_RX_RING_SIZE - 1U));
    if (ts - last_rx > 30U) used = 0;
    last_rx = ts;
    if (!used && b != 0xa5) continue;
    if (used == 1 && b != 0x5a) { used = (b == 0xa5); continue; }
    frame[used++] = b;
    if (used == sizeof(frame)) {
      used = 0;
      memcpy(p, frame, sizeof(p));
      now = HAL_GetTick();
      if (now - ts < 100U && valid(p)) {
        op = p[2];
        break;
      }
    }
  }
  if (local_event) {
    display_mode=0;
    local_tick=now;
    local_priority=1;
  }
  if (local_priority && now-local_tick >= 8000U) local_priority=0;
  if (op=='D') {
    uint8_t m=p[7];
    int16_t detail=(int16_t)word(p+5);
    if (word(p+3)==0 && !local_priority && status!=1 && !MotorUI_IsRunning() &&
        !ui->edit && !ui->blocked && TorqueControl_GetState()==TORQUE_CONTROL_IDLE &&
        ((m=='g' && TorqueControl_KnobValid(detail)) ||
         ((m=='i'||m=='v'||m=='p'||m=='h') && detail>=-1 && detail<=1))) {
      display_mode=m;
      display_detail=detail;
      display_tick=now;
    }
    op=0; /* Always run the existing timeout and stop checks below. */
  }
  if (status == 1) {
    if (!running && TorqueControl_GetState() == TORQUE_CONTROL_RUNNING) {
      run_start = now;
      running = 1;
    }
    uint8_t abort = local_event || op == 'S' || !TorqueControl_IsActive() ||
                    now-heartbeat >= 500U || (!running && now-started >= 9000U);
    if (abort || (running && (live=='z' || (duration && now-run_start >= duration)))) {
      uint8_t requested = live && op=='S' && word(p+3)==id && !local_event &&
                          TorqueControl_IsActive() && now-heartbeat<500U;
      stop_axis=TorqueControl_StopAxis();
      TorqueControl_State_t state=TorqueControl_GetState();
      stop_reason=state==TORQUE_CONTROL_FAULT_OVERSPEED ? "overspeed" :
                  state>=TORQUE_CONTROL_FAULT_OVERCURRENT ? "fault" :
                  live=='g' && stop_axis ? "travel" :
                  local_event ? "local" : now-heartbeat>=500U ? "heartbeat" :
                  requested ? "stop" : abort ? "abort" : "done";
      MotorUI_Cancel(ui);
      TorqueControl_SetTarget(saved_current);
      TorqueControl_SetGains(NULL);
      status = (abort || TorqueControl_GetState() != TORQUE_CONTROL_IDLE) ? 3 : 2;
      if (requested && TorqueControl_GetState()==TORQUE_CONTROL_IDLE) status=5;
    } else if (op=='U' && live=='i' && running && word(p+3)==id && p[7]==0) {
      /* Update in place. Never re-arm the duration or reset the current PI. */
      int16_t ma=(int16_t)word(p+5);
      int limit=(int)(FOC_CURRENT_LIMIT_A*1000.f+.5f);
      if (ma>=-limit && ma<=limit) {
        TorqueControl_SetTarget(ma);
        trial_target=ma;
        heartbeat=now;
      }
    } else if (op == 'H' && word(p+3) == id) {
      heartbeat = now;
      /* Piggyback absolute selections on heartbeats; zero leaves hand control alone. */
      if (live=='g' && word(p+5)) TorqueControl_KnobSelect(word(p+5));
    }
    return;
  }
  /* j uses seconds, zero means heartbeat-controlled continuous operation.
   * Keep legacy i/5 at 500 ms and report both variants as live i. */
  uint8_t timed_current=op=='j';
  if (timed_current) {
    if (p[7]>100) return;
    op='i';
  }
  /* G uses four gain bytes for two absolute MT6816 targets.
   * Use nominal gains and report the operation as a knob hold. */
  uint8_t home=op=='G';
  uint16_t raw_home[2]={0,0};
  if (home) {
    if (word(p+5)!=KNOB_HOME || p[12]!=100 || word(p+8)>=16384 || word(p+10)>=16384) return;
    raw_home[0]=word(p+8);
    raw_home[1]=word(p+10);
    for (unsigned i=8;i<12;i++) p[i]=100;
    op='g';
  }
  uint8_t recover=op=='R';
  if (recover) {
    if (word(p+3)!=(id==UINT16_MAX ? 1U : id+1U)) return;
    op='z';
  }
  uint8_t pulse = op == 'B' || op == 'C';
  uint8_t link = op=='l' || op=='r' || op=='h';
  uint8_t demo = link || op=='g' || op=='v' || op=='p' || op=='i' || op=='z';
  if (!demo && op != 'I' && !pulse && op != 'V' && op != 'P') return;
  if (!word(p+3) || word(p+3) == id) return;
  id = word(p+3);
  stop_reason="rejected";
  stop_axis=0;
  status = 4;
  int16_t target = (int16_t)word(p+5);
  uint8_t current = op == 'I' || pulse || op=='i' || op=='z';
  uint8_t speed = op=='V' || op=='v';
  if (demo && op!='z' && !TorqueControl_HasCalibration()) return;
  if (op=='g' && !TorqueControl_KnobValid(target)) return;
  if ((op=='z' && target) || (op=='i' && !timed_current && p[7]!=5)) return;
  if (pulse && p[7] != 5) return;
  /* P is signed int16 degrees, already inside the controller's 100 turns. */
  int limit = current ? (int)(FOC_CURRENT_LIMIT_A*1000.0f + 0.5f) :
              op=='v' ? FOC_SPEED_TARGET_RPM :
              speed ? (int)(FOC_VELOCITY_LIMIT*60.0f/FOC_TWO_PI + 0.5f) : INT16_MAX;
  if (local_event || MotorUI_IsRunning() || ui->edit || ui->calibration_only ||
      (recover ? !TorqueControl_RecoveryReady() : TorqueControl_GetState()!=TORQUE_CONTROL_IDLE) ||
      !TorqueControl_AcquisitionReady() ||
      target < -limit || target > limit || (!timed_current && p[7]<5) || p[7]>100) return;
  for (unsigned i=8; i<13; ++i) if (p[i]<80 || p[i]>120) return;
  uint16_t a, b;
  if (!ready(&a,&b)) return;
  if (recover) {
    if (p[7]!=5U) return;
    for (unsigned i=8;i<13;i++) if (p[i]!=100U) return;
    if (!TorqueControl_RecoveryReady() || !TorqueControl_ClearFault()) return;
  }
  saved_current = TorqueControl_GetTarget();
  TorqueControl_SetGains(p+8);
  uint8_t ok;
  if (op=='g') {
    ok=TorqueControl_StartKnob(a,b);
    if (ok && home) TorqueControl_AbsoluteHome(raw_home[0],raw_home[1]);
    else if (ok) TorqueControl_KnobSelect(target);
  }
  else if (link) ok=TorqueControl_StartLink(a,b,op=='l'?1U:op=='r'?2U:0U,target);
  else if (current) {
    TorqueControl_SetTarget(target);
    ok = pulse ? TorqueControl_StartPulse(a,b,op=='C') :
         op=='i' ? TorqueControl_StartLiveCurrent(a,b) : TorqueControl_Start(a,b);
  } else if (speed) ok = TorqueControl_StartSpeed(a,b,target);
  else ok = TorqueControl_StartPosition(a,b,target*(FOC_PI/180.0f));
  if (!ok) {
    TorqueControl_SetTarget(saved_current);
    TorqueControl_SetGains(NULL);
    return;
  }
  display_mode=0;
  live = demo ? op : 0U;
  if (live) {
    /* Suppress the offline trace dump for the 50 Hz live stream. */
    uint32_t lock=__get_PRIMASK();
    __disable_irq();
    FOC_TraceArm();
    FOC_TraceFreeze();
    __set_PRIMASK(lock);
  }
  *ui = (MotorUI){.page = current || link || op=='g' ? MOTOR_UI_TORQUE :
                         speed ? MOTOR_UI_SPEED : MOTOR_UI_POSITION};
  trial_target = target;
  status = 1;
  stop_reason="active";
  running = 0;
  started = heartbeat = now;
  duration = live && (op!='i' || timed_current) ? p[7]*1000U : p[7]*100U;
}
