#ifndef _INCLUDE_H
#define _INCLUDE_H


/*
*********************************************************************************************************
*                                                 OS
*********************************************************************************************************
*/

#include  "os.h"

/*
*********************************************************************************************************
*                                              LIBRARIES
*********************************************************************************************************
*/

#include  <cpu.h>
#include  <lib_def.h>
#include  <lib_ascii.h>
#include  <lib_math.h>
#include  <lib_mem.h>
#include  <lib_str.h>
#include  <stdlib.h>
#include  <string.h>
#include  <stdbool.h>


/*
*********************************************************************************************************
*                                              APP / BSP
*********************************************************************************************************
*/
#include  <app_cfg.h>
#include  <bsp.h>
#include  "bsp_led.h"
#include  "bsp_adc.h"
#include  "bsp_rtc.h"
#include  "bsp_usart.h"
#include 	"Mcmodbus_ascii.h"
#include 	"pid_compute.h"
#include  "./lcd/bsp_lcd.h"
#include 	"UI.h"
#include 	"./touch/bsp_touch_gtxx.h"
#include 	"bsp_button.h" 
/*
*********************************************************************************************************
*                                              INFO
*********************************************************************************************************
*/
// 
typedef struct {
    float temp_preheat;   // 
    float temp_firing;    // 
    float temp_cooling;   // 
    char* timestamp;  // 
    // 
} Data_RealTimeTypeDef;

// 
typedef struct {
    float heat_power[3]; // 
} Control_OutputTypeDef;

// ?
typedef struct {
    float target_preheat;  // ??????????
    float target_firing;   // ??????????
    float target_cooling;  // ???????????
    uint32_t curr_time;    // ??????????s??
} Process_CurveTypeDef;

// ?????????
typedef enum {
    PROCESS_STOP = 0,    // ????
    PROCESS_RUN,         // ??????
    PROCESS_PAUSE,       // ?????
    PROCESS_COMPLETE     // ?????
} Process_StateTypeDef;

// ?????????????????????????????????
typedef enum {
    PREHEAT_ZONE = 0,
    FIRING_ZONE,
    COOLING_ZONE,
    ZONE_MAX
} Zone_TypeDef;

// ?????‰Í?›¥???????????????????
typedef struct {
    char name[32];               // ??????
    uint32_t total_time;         // ???????????
    uint16_t target_temp[ZONE_MAX][1000];  // ???????????????????????????
} Recipe_TypeDef;

extern OS_Q          DataQueue;        // ????????????????????????
extern OS_FLAG_GRP   SafetyFlag;       // ???????????
extern OS_MUTEX      ProcessMutex;     // ?????????????

//??????¦Ë???‰Í???????????
#define FLAG_EMERGENCY  (1 << 0)       // ????????????bit0??
#define FLAG_OVERTEMP   (1 << 1)       // ???¡À????bit1??

#endif
