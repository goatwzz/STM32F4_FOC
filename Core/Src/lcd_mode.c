#include "lcd_mode.h"
#include <math.h>
#include "lcd_masks.inc"

/* All masks stay in flash. Draw directly into the existing RGB565 frame. */
#define BG 0x0883U
#define WHITE 0xF7DFU
#define DIM 0x9D55U
#define TRACK 0x19C9U
#define MINT 0x4F99U
#define GOLD 0xFE48U
typedef struct { const uint8_t *title,*hint,*en,*icon; uint16_t accent; } Face;
#define FACE(n,c) {pic_##n,pic_##n##_hint,pic_##n##_en,pic_##n##_icon,c}
static const Face faces[]={
 FACE(open,GOLD),FACE(current,0xFE27),FACE(speed,0x45FF),FACE(position,0xB49F),
 FACE(link,MINT),FACE(gear,MINT),FACE(ratchet,0xFE28),FACE(spring,0xF49B),
 FACE(free,0x55FF),FACE(glide,0x73FF),FACE(home,MINT),FACE(damp,0xC51F),FACE(cal,GOLD)
};
static uint16_t blend(unsigned bg,unsigned fg,unsigned a)
{
  unsigned rb=((bg&0xf81fU)*(16-a)+(fg&0xf81fU)*a)>>4;
  unsigned g=((bg&0x07e0U)*(16-a)+(fg&0x07e0U)*a)>>4;
  return (uint16_t)((rb&0xf81fU)|(g&0x07e0U));
}
static void paint(uint16_t *p,int x,int cy,const uint8_t *im,unsigned fg,unsigned bg)
{
  int w=*im++,h=*im++,y=cy-h/2;
  if(x<0 || y<0 || x+w>240 || y+h>135) return;
  uint16_t lut[16];
  for(unsigned k=0;k<16;k++) lut[k]=blend(bg,fg,k+(k>>3));
  int col=0;
  p+=240*y+x;
  for(int left=w*h;left>0;) {
    unsigned r=*im++,len=(r&15)+1;
    left-=(int)len;
    uint16_t c=lut[r>>4];
    while(len--) {
      *p++=c;
      if(++col==w) { col=0; if(left || len) p+=240-w; }
    }
  }
}
static void rect(uint16_t *p,int x,int y,int w,int h,unsigned color)
{
  for(int i=y;i<y+h;i++)
    for(int j=x;j<x+w;j++) p[i*240+j]=(uint16_t)color;
}
static void pill(uint16_t *p,int x,int y,int w,int h,unsigned color)
{
  rect(p,x+4,y,w-8,h,color);
  rect(p,x+2,y+1,w-4,h-2,color);
  rect(p,x+1,y+2,w-2,h-4,color);
  rect(p,x,y+4,w,h-8,color);
}
void LcdMode_Boot(uint16_t *p,uint32_t ms)
{
  unsigned frame=ms/50;
  if(frame>26) frame=26;
  rect(p,0,0,240,135,BG);
  paint(p,64,39,boot_frames[frame],MINT,BG);
  unsigned a=frame<4?0:frame<12?(frame-4)*2:16;
  paint(p,120-pic_boot[0]/2,82,pic_boot,blend(BG,WHITE,a),BG);
  paint(p,120-pic_sub[0]/2,105,pic_sub,blend(BG,DIM,a),BG);
  rect(p,52,121,136,2,TRACK);
  rect(p,52,121,136*(frame+1)/27,2,MINT);
}
void LcdMode_Draw(uint16_t *p,int mode,int state,int value,uint32_t ms)
{
  const Face *f=&faces[mode];
  unsigned c=f->accent;
  const uint8_t *status[]={pic_idle,pic_preview,pic_live,pic_hold,pic_align,pic_wait};
  const uint8_t *badge=status[state];
  unsigned ink=state==LCD_WAIT||state==LCD_ALIGN?GOLD:state==LCD_SELECTED?DIM:c;
  unsigned tint=blend(BG,ink,2);
  rect(p,0,0,240,135,BG);
  for(int i=0;i<3;i++) rect(p,12+i*5,15-i*3,3,7+i*3,c);
  paint(p,33,16,pic_brand,WHITE,BG);
  int w=badge[0]+18;
  pill(p,228-w,5,w,23,tint);
  paint(p,237-w,16,badge,ink,tint);
  if(mode==LCD_GEAR) {
    paint(p,12,47,f->title,WHITE,BG);
    paint(p,228-f->en[0],47,f->en,c,BG);
    /* Positive motor angle is leftwards. Keep the wire and haptic codes unchanged. */
    value=4-value;
    const uint8_t *digits[]={pic_num1,pic_num2,pic_num3};
    for(int i=0;i<3;i++) {
      int active=value==i+1,x=12+74*i;
      unsigned fill=active?c:TRACK;
      pill(p,x,65,68,60,fill);
      paint(p,x+34-digits[i][0]/2,94,digits[i],active?BG:DIM,fill);
      if(active)rect(p,x+23,118,22,2,BG);
    }
    return;
  }
  const uint8_t *hint=f->hint;
  if(mode==LCD_LINK)hint=value<0?pic_mirror:value==2?pic_a:value==3?pic_b:hint;
  if(mode==LCD_SPEED || mode==LCD_OPEN)hint=value<0?pic_left:value>0?pic_right:pic_zero;
  if(mode==LCD_CURRENT)hint=value<0?pic_pull:value>0?pic_push:pic_zero;
  if(mode==LCD_POSITION && state==LCD_HOLD)hint=pic_at;
  if(mode==LCD_DAMP)hint=value<134?pic_weak:value<167?pic_medium:pic_strong;
  paint(p,12,49,f->en,c,BG);
  paint(p,11,81,f->title,WHITE,BG);
  paint(p,13,114,hint,DIM,BG);
  if(mode!=LCD_RATCHET) paint(p,150,78,f->icon,c,BG);
  else if(state!=LCD_LIVE) LcdMode_Ratchet(p,0,0);
  if(mode==LCD_DAMP) {
    rect(p,70,112,62,5,TRACK);
    if(value>=100 && value<=200)rect(p,70,112,(value-100)*62/100,5,c);
  }
  (void)ms;
}

/* The handwheel and follower use measured positions, not a timer or target.
 * Each outer mark spans one 15-degree click. M1 turns the gold wheel with
 * its white index. M2 moves the green dot only when the shaft actually moves. */
static void mark(uint16_t *p,float x,float y,int r,int size,uint16_t color)
{
  int px=190+(int)lroundf(x*r), py=78+(int)lroundf(y*r);
  rect(p,px-size/2,py-size/2,size,size,color);
}
void LcdMode_Ratchet(uint16_t *p,float m1,float m2)
{
  const uint16_t gold=faces[LCD_RATCHET].accent;
  if (!isfinite(m1) || !isfinite(m2)) return;
  /* Snap only the display to one degree so repeated turns have identical pixels. */
  const float degree=0.01745329252f;
  m1=roundf(remainderf(m1,360.0f*degree)/degree)*degree;
  m2=roundf(remainderf(m2,360.0f*degree)/degree)*degree;
  float x=0,y=-1;
  for (int k=0;k<24;k++) {
    mark(p,x,y,36,k%6?2:3,k%6?0x43CFU:DIM);
    float u=x*0.96592583f-y*0.25881905f;
    y=x*0.25881905f+y*0.96592583f;
    x=u;
  }
  for(int dy=-23;dy<=23;dy++) for(int dx=-23;dx<=23;dx++) {
    int rr=dx*dx+dy*dy;
    if ((rr>=18*18 && rr<=23*23) || rr<=36)
      p[(78+dy)*240+190+dx]=gold;
  }
  float sx=-sinf(m1),sy=-cosf(m1);
  x=sx; y=sy;
  for(int k=0;k<12;k++) {
    for(int r=22;r<=26;r+=2) mark(p,x,y,r,5,gold);
    if (k%4==0) for(int r=5;r<=18;r++) mark(p,x,y,r,3,gold);
    float u=x*0.8660254f-y*0.5f;
    y=x*0.5f+y*0.8660254f;
    x=u;
  }
  for(int r=11;r<=26;r++) mark(p,sx,sy,r,3,WHITE);
  mark(p,sx,sy,26,5,WHITE);
  float fx=-sinf(m2),fy=-cosf(m2);
  int px=190+(int)lroundf(fx*36),py=78+(int)lroundf(fy*36);
  rect(p,px-3,py-1,7,3,MINT);
  rect(p,px-1,py-3,3,7,MINT);
  rect(p,px-2,py-2,5,5,MINT);
}

/* Live artwork is confined to (150,36)..(229,123). Gear markers use
 * the narrow strip under the buttons instead. No second framebuffer. */
static int bound(int x,int limit)
{
  return x < -limit ? -limit : x > limit ? limit : x;
}
static void spoke(uint16_t *p,int degrees,int r0,int r1,int size,uint16_t color)
{
  float a=degrees*0.01745329252f;
  float x=sinf(a), y=-cosf(a);
  for(int r=r0;r<=r1;r++) mark(p,x,y,r,size,color);
}
static void ring(uint16_t *p,int r,uint16_t color)
{
  for(int y=-r;y<=r;y++) {
    int x=(int)(sqrtf((float)(r*r-y*y))+.5f);
    for(int k=-1;k<=1;k+=2) {
      rect(p,189+k*x,77+y,2,2,color);
      rect(p,189+y,77+k*x,2,2,color);
    }
  }
}
static void spring(uint16_t *p,int y,int angle,uint16_t color)
{
  int len=32+bound(angle,90)*21/90;
  rect(p,156,y-9,3,19,DIM);
  int prev=0;
  for(int j=0;j<=len;j++) {
    int u=(j*8*16/len)%32;
    int offset=(u<=16?u:32-u)-8;
    if(!j || j==len) offset=0;
    int lo=prev<offset?prev:offset,hi=prev>offset?prev:offset;
    rect(p,159+j,y+lo-1,2,hi-lo+3,color);
    prev=offset;
  }
  rect(p,159+len,y-1,5,3,color);
  pill(p,163+len,y-6,10,13,color);
}
void LcdMode_Update(uint16_t *p,int mode,const LcdMotion *m)
{
  const uint16_t axis[]={MINT,GOLD};
  uint16_t c=faces[mode].accent;
  if(mode==LCD_GEAR) {
    rect(p,8,125,224,10,BG);
    for(int k=0;k<2;k++) {
      int x=120+bound(m->angle[k],84)*74/60;
      rect(p,x-4,126+k*4,9,3,axis[k]);
    }
    return;
  }
  rect(p,150,36,80,88,BG);
  if(mode==LCD_RATCHET) {
    LcdMode_Ratchet(p,-m->angle[0]*0.01745329252f,-m->angle[1]*0.01745329252f);
  } else if(mode==LCD_CURRENT) {
    /* Signed bars keep the center line fixed when current reverses. */
    for(int k=0;k<2;k++) {
      int y=60+k*26, len=bound(m->iq[k],100)*35/100;
      rect(p,154,y,73,14,TRACK);
      if(len)rect(p,190+(len<0?len:0),y,len<0?-len:len,14,axis[k]);
      rect(p,189,y-3,2,20,WHITE);
    }
    for(int i=-3;i<=3;i++)rect(p,190+11*i,109,1,4,DIM);
  } else if(mode==LCD_SPEED || mode==LCD_OPEN) {
    for(int i=-6;i<=6;i++)spoke(p,i*22,30,35,2,i==0?WHITE:DIM);
    for(int k=1;k>=0;k--) {
      int d=bound(m->speed[k],200)*132/200;
      spoke(p,d,k?3:18,k?16:28,3,axis[k]);
    }
    rect(p,187,75,7,7,WHITE);
    for(int k=0;k<2;k++) {
      int w=bound(m->speed[k],200)*32/200;
      rect(p,158,108+k*6,65,3,TRACK);
      if(w)rect(p,190+(w<0?w:0),108+k*6,w<0?-w:w,3,axis[k]);
    }
  } else if(mode==LCD_SPRING || mode==LCD_DAMP) {
    rect(p,195,49,1,61,TRACK);
    spring(p,63,m->angle[0],axis[0]);
    spring(p,95,m->angle[1],axis[1]);
  } else {
    /* The outer marker tracks M1 and the inner one tracks M2. */
    ring(p,32,0x328C); ring(p,20,TRACK);
    if(mode==LCD_POSITION || mode==LCD_HOME || mode==LCD_LINK) {
      spoke(p,0,28,36,2,WHITE);
      spoke(p,0,17,23,2,DIM);
    }
    for(int k=0;k<2;k++) {
      int r=k?20:32, angle=m->angle[k];
      if(mode==LCD_GLIDE || mode==LCD_FREE) {
        int tail=bound(m->speed[k],150)/5;
        for(int i=1;i<=6 && tail;i++)
          spoke(p,angle-tail*i/4,r,r,3,blend(BG,axis[k],15-2*i));
      } else if(mode==LCD_LINK || mode==LCD_POSITION) {
        spoke(p,angle,k?4:23,r-3,2,axis[k]);
      }
      spoke(p,angle,r,r,6,axis[k]);
    }
    rect(p,188,76,4,4,c);
  }
}
