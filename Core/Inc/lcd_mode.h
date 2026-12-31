#ifndef LCD_MODE_H
#define LCD_MODE_H
#include <stdint.h>
enum { LCD_OPEN,LCD_CURRENT,LCD_SPEED,LCD_POSITION,LCD_LINK,LCD_GEAR,LCD_RATCHET,
       LCD_SPRING,LCD_FREE,LCD_GLIDE,LCD_HOME,LCD_DAMP,LCD_CAL };
enum { LCD_IDLE,LCD_SELECTED,LCD_LIVE,LCD_HOLD,LCD_ALIGN,LCD_WAIT };
void LcdMode_Draw(uint16_t *pixels,int mode,int state,int value,uint32_t ms);
void LcdMode_Ratchet(uint16_t *pixels,float m1,float m2);
typedef struct {
  int16_t angle[2]; /* degrees, positive to the right */
  int16_t speed[2]; /* signed rpm */
  int16_t iq[2];    /* mA */
} LcdMotion;
void LcdMode_Update(uint16_t *pixels,int mode,const LcdMotion *motion);
void LcdMode_Boot(uint16_t *pixels,uint32_t ms);
#endif
