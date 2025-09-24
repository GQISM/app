#include "watch_ui.h"


void GUI_ShowStr(void)
{
    LCD_SetFont(&LCD_DEFAULT_FONT); 
    LCD_SetColors(LCD_COLOR_GREEN, LCD_COLOR_BLACK);
    LCD_DispStr(LCD_LINE_3, LCD_GetFont()->Width, (uint8_t *)"how are you?");
    
    LCD_DispStr(128, 0, (uint8_t *)"运动手表GT-2");
}

void GUI_DrawDial(void)
{
    LCD_DrawCircle(400, 128, 128);
}
