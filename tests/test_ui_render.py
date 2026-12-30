"""Compile the actual board drawing functions with fixed display snapshots.

This checks every page/state for missing glyphs and out-of-bounds text and
exports a contact sheet. It does not simulate panel timing or the motor plant.
"""
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/ui-preview"


def drawing_source(source):
    functions = {}
    for match in re.finditer(r"^static [^;\n]+?\b(BoardDemo_\w+)\([^;]*?\)\s*\{", source, re.M):
        begin = source.index("{", match.start())
        end, depth = begin + 1, 1
        while depth:
            depth += (source[end] == "{") - (source[end] == "}")
            end += 1
        functions[match[1]] = source[match.start():end]
    required, pending = set(), ["BoardDemo_DrawPage","BoardDemo_DrawIntro"]
    while pending:
        name = pending.pop()
        if name in required:
            continue
        required.add(name)
        pending.extend(set(re.findall(r"\b(BoardDemo_\w+)\s*\(", functions[name])) - required)
    selected = [body for name, body in functions.items() if name in required]
    declarations = [body[:body.index("{")].strip() + ";" for body in selected]
    return "\n".join(declarations + selected)


PREAMBLE = r'''
#include "foc_hal_mock.h"
#include "st7789.h"
#include "foc_config.h"
#include "foc_current_sense.h"
#include "torque_control.h"
#include "motor_ui.h"
#include "mt6816.h"
#include "w25q32.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
static MotorUI ui;
static uint16_t frame[240*135], *render_buffer = frame;
static MT6816_Handle_t encoder1, encoder2;
static int16_t encoder_speed_rpm[2] = {70, 69};
static int32_t position_counts[2] = {16384, 16300};
static int16_t current_ma[4] = {20, -10, 21, -11};
static uint16_t current_raw[4] = {2048,2048,2048,2048};
static uint8_t current_sampling_ready=1, current_fault_code, current_zero_valid=1;
static uint8_t current_software_mode, current_trigger_seen_mask=3, current_rate_valid=1;
static uint16_t current_zero_count=CURRENT_ZERO_SAMPLES;
static W25Q32_TestResult_t flash_test_result = {{0xEF,0x40,0x16},1,0,0,0};
static uint16_t adc3_sample_count=1, adc3_average[3];
static uint32_t adc3_sum[3] = {1435, 2048, 2048};
static MotorUI_Status fixture_status;
static TorqueControl_State_t fixture_fault;
static uint8_t fixture_calibration;
static unsigned assertions;
#define CHECK(v) do { assert(v); assertions++; } while (0)
MotorUI_Status MotorUI_GetStatus(const MotorUI *p) {(void)p; return fixture_status;}
TorqueControl_State_t TorqueControl_GetState(void) {return fixture_fault;}
uint8_t TorqueControl_HasCalibration(void) {return fixture_calibration;}
int16_t TorqueControl_GetTarget(void) {return -100;}
int16_t TorqueControl_GetIq(uint8_t i) {return i == 1 ? -98 : -99;}
uint8_t TorqueControl_GetRouteMask(void) {return 0;}
void TorqueControl_GetAlignDiagnostic(TorqueControl_AlignDiagnostic_t *d)
{memset(d,0,sizeof(*d)); d->failed_motor=1; d->travel_failed_motor=2; d->reason[0]=TORQUE_ALIGN_SENSE_SAMPLES;}
static void ServiceEncoderDuringRender(void) {}
uint8_t Trial_Status(void) {return fixture_status == MOTOR_UI_RUNNING;}
static int fixture_gear;
static uint8_t fixture_op;
volatile int8_t foc_encoder_direction[2]={1,-1};
float TorqueControl_GetPosition(uint8_t i) {return i==1?-31.4f:31.4f;}
float TorqueControl_GetVelocity(uint8_t i) {return i==1?-12.f:12.f;}
uint8_t Trial_LiveOp(void) {return fixture_gear?'g':fixture_op;}
int16_t Trial_Target(void) {
  if (fixture_gear) return fixture_gear;
  return !fixture_op || fixture_op=='p' ? -360 : fixture_op=='i' ? 10 : fixture_op=='z' ? 0 : 100;
}
int16_t OpenLoopMotor_GetTargetRpm(void) {return -100;}
void ST7789_FillRect(uint16_t x,uint16_t y,uint16_t w,uint16_t h,uint16_t color)
{(void)x;(void)y;(void)w;(void)h;(void)color; assert(!"Drawing must use the framebuffer");}
'''

HARNESS = r'''
static unsigned pixel_count(uint16_t color, unsigned y0, unsigned y1)
{
  unsigned n=0;
  for (unsigned y=y0;y<y1;y++) for (unsigned x=0;x<240;x++) n += frame[y*240+x]==color;
  return n;
}
static void save_frame(unsigned page, unsigned status)
{
  char path[80];
  snprintf(path,sizeof(path),"build/ui-preview/page%u_status%u.ppm",page,status);
  FILE *file=fopen(path,"wb"); CHECK(file != NULL);
  fprintf(file,"P6\n240 135\n255\n");
  for (unsigned i=0;i<240*135;i++)
  {
    uint16_t v=frame[i];
    unsigned char rgb[3]={(unsigned char)(((v>>11)&31)*255/31),
      (unsigned char)(((v>>5)&63)*255/63),(unsigned char)((v&31)*255/31)};
    fwrite(rgb,1,3,file);
  }
  fclose(file);
}
int main(void)
{
  for (char c='A';c<='Z';c++)
  {
    const uint8_t *g=BoardDemo_GetGlyph(c);
    unsigned n=0; for (unsigned i=0;i<7;i++) n += g[i];
    CHECK(n>0);
  }
  for (unsigned page=0;page<MOTOR_UI_PAGE_COUNT;page++)
    for (unsigned status=MOTOR_UI_READY;status<=MOTOR_UI_NEEDS_CAL;status++)
    {
      ui = (MotorUI){.page=page,.blocked=2,
        .edit=status==MOTOR_UI_EDITING ? (page==PAGE_TORQUE?MOTOR_UI_EDIT_CURRENT:MOTOR_UI_EDIT_SPEED) : MOTOR_UI_EDIT_NONE};
      fixture_status=(MotorUI_Status)status;
      fixture_fault=status==MOTOR_UI_FAULT?TORQUE_CONTROL_FAULT_CURRENT_TRACKING:TORQUE_CONTROL_IDLE;
      fixture_calibration=status==MOTOR_UI_CAL_READY;
      memset(frame,0xFF,sizeof(frame));
      BoardDemo_DrawPage(page);
      CHECK(pixel_count(ST7789_COLOR_BLACK,24,135)>1000);
      if (status==MOTOR_UI_FAULT) CHECK(pixel_count(ST7789_COLOR_RED,0,135)>0);
      /* A second draw of identical state must be bit-identical, without ghosts. */
      static uint16_t before[240*135];
      memcpy(before,frame,sizeof(frame));
      BoardDemo_DrawPage(page);
      CHECK(memcmp(before,frame,sizeof(frame))==0);
      save_frame(page,status);
    }
  for (unsigned fault=TORQUE_CONTROL_FAULT_OVERCURRENT;fault<=TORQUE_CONTROL_FAULT_MOTOR_MAP;fault++)
  {
    fixture_status=MOTOR_UI_FAULT; fixture_fault=(TorqueControl_State_t)fault;
    for (unsigned page=0;page<MOTOR_UI_PAGE_COUNT;page++)
    {ui.page=page; BoardDemo_DrawPage(page); CHECK(pixel_count(ST7789_COLOR_BLACK,24,135)>1000);}
  }
  fixture_status=MOTOR_UI_RUNNING;
  for (fixture_gear=1;fixture_gear<=3;fixture_gear++) {
    BoardDemo_DrawPage(PAGE_TORQUE);
    save_frame(90,fixture_gear);
    CHECK(pixel_count(ST7789_COLOR_CYAN,39,105)>3000);
  }
  fixture_gear=0;
  for (const char *op="hlrpviz";*op;op++) {
    fixture_op=*op;
    BoardDemo_DrawPage(PAGE_TORQUE);
    save_frame(91,fixture_op);
    CHECK(pixel_count(0xFD8C,96,132)>130);
  }
  for (unsigned ms=0;ms<1400;ms+=100) {
    BoardDemo_DrawIntro(ms);
    save_frame(92,ms);
    CHECK(pixel_count(0x5738,114,118)==4*(ms>1260?180:ms/7));
  }
  printf("PASS: %u UI render assertions (88 local, 3 gears, 7 live, 14 boot frames)\n",assertions);
  return 0;
}
'''


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    source = (ROOT / "Core/Src/board_demo.c").read_text(encoding="utf-8")
    defines = "\n".join(re.findall(r"^#define .*", source, re.M))
    drawing = drawing_source(source)
    # Instrument the actual draw functions at their entry. All real layout
    # strings and arithmetic are retained, so a missing glyph/clipped label fails.
    signature = "static void BoardDemo_DrawText(uint16_t x, uint16_t y, const char *text,\n                               uint8_t scale, uint16_t color)\n{"
    if signature not in drawing:
        raise RuntimeError("DrawText signature changed; update the rendering harness")
    drawing = drawing.replace(signature, signature + r'''
  CHECK(x+(strlen(text)*6U-1U)*scale <= LCD_FRAME_WIDTH);
  CHECK(y+7U*scale <= LCD_FRAME_HEIGHT);
  for (const char *s=text;*s;s++)
    if (*s!=' ')
    {
      const uint8_t *g=BoardDemo_GetGlyph(*s);
      unsigned n=0;for(unsigned i=0;i<7;i++) n += g[i];
      CHECK(n>0);
    }
''')
    generated = OUT / "render_ui.c"
    generated.write_text(defines + "\n" + PREAMBLE + "\n" + drawing + "\n" + HARNESS, encoding="utf-8")
    exe = OUT / "render_ui.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-Itests", "-ICore/Inc", str(generated), "-lm", "-o", str(exe)], cwd=ROOT, check=True)
    subprocess.run([str(exe)], cwd=ROOT, check=True)
    from PIL import Image, ImageDraw
    cases = [(2, 4, "Speed: edit"), (2, 5, "Speed: first calibration"),
             (2, 6, "Speed: running"), (2, 1, "Speed: stopped"),
             (3, 7, "Position: hold"), (5, 8, "Torque: fault"),
             (7, 10, "Calibration required"), (7, 9, "Calibration ready"),
             (6, 6, "Open loop: running"), (4, 8, "Fault on diagnostic page")]
    sheet = Image.new("RGB", (1008, 5 * 310), "#20252b")
    draw = ImageDraw.Draw(sheet)
    for i, (page, status, label) in enumerate(cases):
        x, y = (i % 2) * 504 + 12, (i // 2) * 310 + 10
        draw.text((x, y), label, fill="white")
        frame = Image.open(OUT / f"page{page}_status{status}.ppm")
        sheet.paste(frame.resize((480, 270), Image.Resampling.NEAREST), (x, y + 23))
    target = ROOT / "docs/measurements/ui_session_preview_20261111.png"
    sheet.save(target)
    modes=[(92,1100),(90,2)]+[(91,ord(op)) for op in 'hlrpvi']
    live=Image.new("RGB",(752,858),"#203144")
    for n,(page,status) in enumerate(modes):
        preview=Image.open(OUT / f"page{page}_status{status}.ppm")
        live.paste(preview.resize((360,202),Image.Resampling.NEAREST),(10+n%2*372,10+n//2*212))
    live.save(ROOT / "docs/measurements/studio_lcd.png")
    print(f"Preview: {target.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
