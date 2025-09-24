/*
*********************************************************************************************************
*                                              EXAMPLE CODE
*
*                             (c) Copyright 2013; Micrium, Inc.; Weston, FL
*
*                   All rights reserved.  Protected by international copyright laws.
*                   Knowledge of the source code may not be used to write a similar
*                   product.  This file may only be used in accordance with a license
*                   and should not be redistributed in any way.
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*
*                                            EXAMPLE CODE
*
*                                       IAR Development Kits
*                                              on the
*
*                                    STM32F429II-SK KICKSTART KIT
*
* Filename      : main.c
* Version       : V1.00
* Programmer(s) : YS
*                 DC
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                             INCLUDE FILES
* 说明：包含系统所需的头文件，此处include.h应为汇总头文件（包含uC/OS、硬件驱动等定义）
*********************************************************************************************************
*/

#include "include.h"

#define target_temperature  40.0
// ==================== 任务优先级定义 ====================
// 优先级数值越小，优先级越高（uC/OS特性）
#define TASK_INIT_PRIO        7   // 初始化任务：创建其他任务和系统资源，完成后自删除
#define TASK_SAFETY_PRIO      1   // 安全监控任务：最高优先级，实时监控系统异常
#define TASK_DATA_ACQ_PRIO    2   // 数据采集任务：100ms周期，获取传感器数据
#define TASK_CONTROL_PRIO     3   // 控制任务：200ms周期，执行PID控制算法
#define TASK_PROCESS_PRIO     4   // 工艺管理任务：1s周期，管理工艺曲线执行
#define TASK_HMI_LOCAL_PRIO   5   // 本地HMI任务：500ms周期，更新本地人机界面
#define TASK_HMI_REMOTE_PRIO  6   // 远程HMI任务：1s周期，处理远程通信（如RS485）

// ==================== 任务栈大小定义（单位：栈元素） ====================
#define TASK_INIT_STK_SIZE             	512   // 初始化任务栈大小
#define TASK_SAFETY_STK_SIZE  					512   // 安全任务栈大小
#define TASK_DATA_ACQ_STK_SIZE 					512   // 数据采集任务栈大小
#define TASK_CONTROL_STK_SIZE 					1024  // 控制任务栈大小（较大，因包含PID计算）
#define TASK_PROCESS_STK_SIZE 					1024  // 工艺任务栈大小（较大，因处理工艺曲线数据）
#define TASK_HMI_LOCAL_STK_SIZE					2048  // 本地HMI任务栈大小（最大，因可能包含GUI操作）
#define TASK_HMI_REMOTE_STK_SIZE 				1024  // 远程HMI任务栈大小

// ==================== 任务控制块(TCB)和任务栈定义 ====================
// TCB：uC/OS中用于管理任务的结构体（包含任务状态、栈指针等信息）
// 栈：任务运行时的堆栈空间
OS_TCB  TaskInitTCB;
CPU_STK TaskInitStk[TASK_INIT_STK_SIZE];  // 初始化任务栈

OS_TCB  TaskSafetyTCB;
CPU_STK TaskSafetyStk[TASK_SAFETY_STK_SIZE];  // 安全任务栈

OS_TCB  TaskDataAcqTCB;
CPU_STK TaskDataAcqStk[TASK_DATA_ACQ_STK_SIZE];  // 数据采集任务栈

OS_TCB  TaskControlTCB;
CPU_STK TaskControlStk[TASK_CONTROL_STK_SIZE];  // 控制任务栈

OS_TCB  TaskProcessTCB;
CPU_STK TaskProcessStk[TASK_PROCESS_STK_SIZE];  // 工艺任务栈

OS_TCB  TaskHMILocalTCB;
CPU_STK TaskHMILocalStk[TASK_HMI_LOCAL_STK_SIZE];  // 本地HMI任务栈

OS_TCB  TaskHMIRemoteTCB;
CPU_STK TaskHMIRemoteStk[TASK_HMI_REMOTE_STK_SIZE];  // 远程HMI任务栈

/*
*********************************************************************************************************
*                                         FUNCTION PROTOTYPES
* 说明：声明所有任务函数和辅助函数，便于编译器提前识别
*********************************************************************************************************
*/

void  	Task_Init  				(void *p_arg);               // 初始化任务：创建系统资源和其他任务
void    Task_Safety				(void *p_arg);               // 安全任务：监控系统异常（如超温）
void    Task_DataAcq			(void *p_arg);               // 数据采集任务：读取传感器数据
void 		Task_Control			(void *p_arg);               // 控制任务：执行PID调节，控制执行器
void 		Task_Process			(void *p_arg);               // 工艺任务：管理工艺曲线（运行/暂停/停止）
void 		Task_HMI_Local		(void *p_arg);               // 本地HMI任务：更新本地显示（如LCD）
void 		Task_HMI_Remote		(void *p_arg);               // 远程HMI任务：处理远程通信（如Modbus）

//============================================================================================================
// 系统核心资源定义
OS_Q          DataQueue;        // 数据队列：用于数据采集任务向控制任务传递传感器数据
OS_FLAG_GRP   SafetyFlag;       // 安全标志组：用于安全任务触发紧急停止（如FLAG_EMERGENCY标志）
OS_MUTEX      ProcessMutex;     // 工艺互斥锁：保护工艺曲线数据（Process_Curve）的线程安全访问

// 工艺全局变量
Process_StateTypeDef Process_State = PROCESS_STOP;  // 工艺状态（运行/暂停/停止/完成）
Process_CurveTypeDef Process_Curve = {0};           // 工艺曲线数据（各阶段目标温度、当前时间等）

// 串口接收缓冲区（仅使用COM3，用于Modbus通信）
static char com3_recv_buf[64] = {0};
//============================================================================================================

// 辅助函数声明
void BSP_Alarm_Error(void );                        // 系统错误报警（如初始化失败）
void BSP_Alarm_TaskDel_Fail(void);                  // 任务删除失败报警
void Actuator_OutputZero(void);                     // 执行器归零（紧急停止时关闭所有输出）
//void Safety_Handle(uint8_t fault_code);             // 安全异常处理（根据故障码执行操作）
static int Recipe_LoadDefault(Recipe_TypeDef *recipe);  // 加载默认工艺配方
static float Recipe_GetTarget(Recipe_TypeDef *recipe, Zone_TypeDef zone, uint32_t time); // 获取指定时间的目标温度

/*
*********************************************************************************************************
*                                                main()
* 说明：程序入口，完成底层初始化并创建第一个任务（初始化任务）
*
* Arguments   : none
* Returns     : none
*********************************************************************************************************
*/

int main(void)
{
    OS_ERR err;  // uC/OS函数返回的错误码


    BSP_Init();  // 板级初始化：初始化GPIO、UART、定时器等硬件


    OSInit(&err);  // 初始化uC/OS内核
    if (err != OS_ERR_NONE) {
        // 内核初始化失败，触发错误报警
        BSP_Alarm_Error(); 
        while(1);  // 死循环，防止程序继续运行
    }


    // 创建初始化任务（系统第一个运行的任务）
    OSTaskCreate(
        (OS_TCB     *)&TaskInitTCB,            // 任务控制块指针
        (CPU_CHAR   *)"Task_Init",             // 任务名称（调试用）
        (OS_TASK_PTR )Task_Init,               // 任务函数入口
        (void       *)0,                       // 传递给任务的参数（此处无参数）
        (OS_PRIO     )TASK_INIT_PRIO,          // 任务优先级
        (CPU_STK    *)&TaskInitStk[0],         // 任务栈起始地址
        (CPU_STK_SIZE)TASK_INIT_STK_SIZE / 10, // 任务栈水线（用于栈检查，通常为栈大小的1/10）
        (CPU_STK_SIZE)TASK_INIT_STK_SIZE,      // 任务栈总大小
        0, 0, (void *)0,                       // 消息队列大小、信号量等（未使用，设为0）
        (OS_OPT      )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR), // 任务选项：启用栈检查+栈清零
        (OS_ERR     *)&err                     // 错误码输出
    );
    if (err != OS_ERR_NONE) {
        BSP_Alarm_Error();  // 任务创建失败，触发错误报警
        while(1);
    }


    // 启动uC/OS多任务调度（从此处开始，系统进入多任务运行）
    OSStart(&err);  
    if (err != OS_ERR_NONE) {
        BSP_Alarm_Error();
        while(1);
    }


    return 0;  // 理论上不会执行到此处（OSStart后不会返回）
}


/*
*********************************************************************************************************
*                                          STARTUP TASK (Task_Init)
* 说明：初始化任务，负责创建系统资源（队列、标志组、互斥锁）和其他任务，完成后自删除
*
* Arguments   : p_arg   任务参数（未使用）
* Returns     : none
*********************************************************************************************************
*/

void Task_Init(void *p_arg)
{
    CPU_INT32U  cpu_clk_freq;  // CPU时钟频率
    CPU_INT32U  cnts;          // SysTick计数器值
    OS_ERR      err;           // 错误码


   (void)p_arg;  // 未使用参数，消除编译器警告

    CPU_Init();  // CPU初始化（如缓存、中断配置等）
    BSP_Init();  // 再次初始化BSP（确保硬件状态正确）

    // 初始化系统滴答定时器（uC/OS的时基）
    cpu_clk_freq = BSP_CPU_ClkFreq();                           // 获取CPU时钟频率
    cnts = cpu_clk_freq / (CPU_INT32U)OSCfg_TickRate_Hz;        // 计算SysTick计数周期（与系统节拍频率匹配）
    OS_CPU_SysTickInit(cnts);                                   // 初始化SysTick定时器

    Mem_Init();  // 初始化内存管理模块（如动态内存分配）

#if OS_CFG_STAT_TASK_EN > 0u
    OSStatTaskCPUUsageInit(&err);  // 初始化CPU使用率统计任务
#endif

#ifdef CPU_CFG_INT_DIS_MEAS_EN
    CPU_IntDisMeasMaxCurReset();  // 重置中断禁用时间测量
#endif


    // --------------------- Step 1: 创建系统核心资源 ---------------------
    // 1. 创建数据队列（数据采集任务向控制任务传递数据）
    OSQCreate(
         &DataQueue, 
        (CPU_CHAR *)"DataQueue", 
        (OS_MSG_QTY)10,  // 队列最大消息数：10条
        (OS_ERR   *)&err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;  // 创建失败，跳转到错误处理

    // 2. 创建安全标志组（用于触发紧急停止）
     OSFlagCreate(
         &SafetyFlag, 
        (CPU_CHAR   *)"SafetyFlag", 
        (OS_FLAGS    )0,  // 初始标志值：0（无标志触发）
        (OS_ERR     *)&err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 3. 创建工艺互斥锁（保护工艺曲线数据的线程安全访问）
     OSMutexCreate(
        &ProcessMutex, 
        (CPU_CHAR  *)"ProcessMutex", 
        (OS_ERR    *)&err
    );
    if (err != OS_ERR_NONE) {
        printf("ProcessMutex create failed: %d\n", err);
        goto ERR_EXIT;
    }


    // --------------------- Step 2: 创建所有应用任务 ---------------------
    // 1. 创建安全监控任务（最高优先级）
    OSTaskCreate(
        &TaskSafetyTCB,
        "Task_Safety",
        Task_Safety,
        (void *)0,
        TASK_SAFETY_PRIO,
        &TaskSafetyStk[0],
        TASK_SAFETY_STK_SIZE / 10,
        TASK_SAFETY_STK_SIZE,
        0, 0, (void *)0,
        OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 2. 创建数据采集任务（100ms周期）
    OSTaskCreate(
        &TaskDataAcqTCB,
        "Task_DataAcq",
        Task_DataAcq,
        (void *)0,
        TASK_DATA_ACQ_PRIO,
        &TaskDataAcqStk[0],
        TASK_DATA_ACQ_STK_SIZE / 10,
        TASK_DATA_ACQ_STK_SIZE,
        0, 0, (void *)0,
        OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 3. 创建控制任务（200ms周期，执行PID控制）
    OSTaskCreate(
        &TaskControlTCB,
        "Task_Control",
        Task_Control,
        (void *)0,
        TASK_CONTROL_PRIO,
        &TaskControlStk[0],
        TASK_CONTROL_STK_SIZE / 10,
        TASK_CONTROL_STK_SIZE,
        0, 0, (void *)0,
       OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 4. 创建工艺管理任务（1s周期，管理工艺曲线）
    OSTaskCreate(
        &TaskProcessTCB,
        "Task_Process",
        Task_Process,
        (void *)0,
        TASK_PROCESS_PRIO,
        &TaskProcessStk[0],
        TASK_PROCESS_STK_SIZE / 10,
        TASK_PROCESS_STK_SIZE,
        0, 0, (void *)0,
        OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 5. 创建本地HMI任务（500ms周期，更新本地显示）
    OSTaskCreate(
        &TaskHMILocalTCB,
        "Task_HMI_Local",
        Task_HMI_Local,
        (void *)0,
        TASK_HMI_LOCAL_PRIO,
        &TaskHMILocalStk[0],
        TASK_HMI_LOCAL_STK_SIZE / 10,
        TASK_HMI_LOCAL_STK_SIZE,
        0, 0, (void *)0,
        OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;

    // 6. 创建远程HMI任务（1s周期，处理远程通信）
    OSTaskCreate(
        &TaskHMIRemoteTCB,
        "Task_HMI_Remote",
        Task_HMI_Remote,
        (void *)0,
        TASK_HMI_REMOTE_PRIO,
        &TaskHMIRemoteStk[0],
        TASK_HMI_REMOTE_STK_SIZE / 10,
        TASK_HMI_REMOTE_STK_SIZE,
        0, 0, (void *)0,
        OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR,
        &err
    );
    if (err != OS_ERR_NONE) goto ERR_EXIT;


    // --------------------- Step 3: 初始化任务完成，自删除 ---------------------
    OSTaskDel(OSTCBCurPtr, &err);  // 删除当前任务（Task_Init）
    if (err != OS_ERR_NONE) {
        BSP_Alarm_TaskDel_Fail();  // 删除失败，触发报警
    }
    return;


    // 资源创建或任务创建失败时的错误处理
ERR_EXIT:
    // 销毁已创建的资源
    OSQDel(&DataQueue, OS_OPT_DEL_ALWAYS, &err);
    OSFlagDel(&SafetyFlag, OS_OPT_DEL_ALWAYS, &err);
    OSMutexDel(&ProcessMutex, OS_OPT_DEL_ALWAYS, &err);

    BSP_Alarm_TaskDel_Fail();  // 触发错误报警
    OSTaskDel(OSTCBCurPtr, &err);  // 自删除
}

/*
*********************************************************************************************************
*                                         Task_DataAcq（数据采集任务）
* 说明：周期1秒，通过Modbus读取传感器数据（如温度），解析后发送到数据队列
*********************************************************************************************************
*/


Data_RealTimeTypeDef data;  // 实时数据结构体（温度、时间戳等）

void Task_DataAcq(void *p_arg) {
    OS_ERR err;
   
    uint32_t timeout = 0;       // 超时计数器
    const uint32_t MAX_TIMEOUT = 50;  // 最大超时计数（约500ms，每10ms计数一次）

    while (1) {  // 任务主循环（永不退出）
        // 发送Modbus ASCII查询帧（读取传感器数据）
        Usart_SendString(USART3, ":010300000002FA\r\n");
        printf("已发送查询: :010300000002FA\r\n");

        // 等待从机响应（带超时机制）
        clear_modbus_frame();  // 清除上一次的Modbus帧数据
        memset(com3_recv_buf, 0, sizeof(com3_recv_buf));  // 清空接收缓冲区
        timeout = 0;
        while (timeout < MAX_TIMEOUT) {
            // 检查是否接收到完整数据（通过串口驱动判断）
            if (Usart_GetString(COM3, com3_recv_buf) > 0) {
                printf("收到响应: {%s}\r\n", com3_recv_buf);
                break;  // 接收成功，退出等待
            }
            // 未收到数据，延时10ms后重试
            OSTimeDlyHMSM(0, 0, 0, 10, OS_OPT_TIME_DLY, &err);
            timeout++;
        }

        // 处理接收结果
        if (timeout >= MAX_TIMEOUT) {
            printf("接收超时，未收到从机响应\r\n");
        } else {
            // 解析Modbus ASCII帧
            parse_modbus_ascii_frame(com3_recv_buf);
            
            // 检查帧有效性
            if (modbus_frame.valid) {
                // 提取解析后的温度数据（假设float1对应MAX6675，float2对应PT100）
                data.temp_firing = modbus_frame.float1;    // 烧成区温度（MAX6675）
                data.temp_preheat = modbus_frame.float2;   // 预热区温度（PT100）
                data.timestamp = RTC_GetDateTimeString();  // 获取当前时间戳

                // 打印采集到的数据
                printf("采集成功 - PT100: %.2f, MAX6675: %.2f, 时间: %s\r\n",
                       data.temp_preheat,
                       data.temp_firing,
                       data.timestamp);

                // 将实时数据发送到数据队列（供控制任务使用）
                OSQPost(&DataQueue, (void *)&data, sizeof(data), OS_OPT_POST_FIFO, &err);
                if (err != OS_ERR_NONE) {
                    printf("数据发送到队列失败: %d\r\n", err);
                }
            } else {
                printf("响应无效: 帧错误或CRC校验失败\r\n");
            }
        }

        // 任务周期延时（1秒）
        OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_DLY, &err);
    }
}

/*
*********************************************************************************************************
*                                         Task_Control（控制任务）
* 说明：周期200ms，从数据队列获取传感器数据，结合工艺曲线目标值执行PID控制，输出到执行器
*********************************************************************************************************
*/

// PID控制器实例（分预热区和烧成区）
PID_HandleTypeDef pid_preheat;   // 预热区PID控制器
PID_HandleTypeDef pid_firing;    // 烧成区PID控制器

float send_floats[2] = {1.0f, 1.0f};  // 测试用浮点数据
char modbus_frame1[64] = {0};           // Modbus发送帧缓存

// 初始化所有PID参数（在Task_Init中调用）
void PID_All_Init(void) {
    PID_Init(&pid_preheat,
             PID_PREHEAT_KP, PID_PREHEAT_KI, PID_PREHEAT_KD,  // PID参数（宏定义）
             PID_PREHEAT_OUT_MIN, PID_PREHEAT_OUT_MAX,        // 输出限幅
             PID_PREHEAT_INT_MIN, PID_PREHEAT_INT_MAX,        // 积分限幅
             PID_PREHEAT_FILTER);                             // 微分滤波系数

    PID_Init(&pid_firing,
             PID_FIRING_KP, PID_FIRING_KI, PID_FIRING_KD,
             PID_FIRING_OUT_MIN, PID_FIRING_OUT_MAX,
             PID_FIRING_INT_MIN, PID_FIRING_INT_MAX,
             PID_FIRING_FILTER);
}


// 设置执行器功率
void Actuator_SetPower(float* send_floats) {
    if (float_array_to_modbus_ascii(0x02, send_floats, modbus_frame1) == 0) {
    Usart_SendString(USART3, modbus_frame1); // 通过USART3发送
}
}


void Task_Control(void *p_arg) {
    OS_ERR err;
    (void)p_arg;  // 未使用参数

//    Data_RealTimeTypeDef data;        // 从队列接收的实时数据
    Control_OutputTypeDef ctrl = {0}; // 控制输出（执行器功率）
    Process_CurveTypeDef curve;       // 工艺曲线（目标温度）
    CPU_TS ts;                        // 时间戳（用于uC/OS函数）

    // 初始化PID控制器
    PID_All_Init();

    while (1) {  // 任务主循环
        printf("Task_Control运行中...\r\n");

        // 检查紧急停止标志（非阻塞等待）
        if (OSFlagPend(&SafetyFlag, FLAG_EMERGENCY, 0,
                      OS_OPT_PEND_NON_BLOCKING, &ts, &err) == FLAG_EMERGENCY) {
            printf("紧急停止! 关闭所有执行器.\r\n");
            Actuator_OutputZero();  // 关闭所有执行器输出
            OSTimeDlyHMSM(0, 0, 0, 200, OS_OPT_TIME_DLY, &err);
            continue;
        }

        // 从数据队列获取传感器数据（阻塞等待，直到有数据）
        OSQPend(&DataQueue, 0, OS_OPT_PEND_BLOCKING,
               (void *)&data, NULL, &err);
        if (err != OS_ERR_NONE) {
            printf("从队列获取数据失败! 错误码: %d\r\n", err);
            BSP_Alarm_Error();  // 触发系统错误
            OSTimeDlyHMSM(0, 0, 0, 200, OS_OPT_TIME_DLY, &err);
            continue;
        }

        // 获取当前工艺曲线目标值（通过互斥锁保护共享数据）
        OSMutexPend(&ProcessMutex, 0, OS_OPT_PEND_BLOCKING, &ts, &err);
        if (err != OS_ERR_NONE) {
            printf("获取ProcessMutex失败! 错误码: %d\r\n", err);
            BSP_Alarm_Error();
            OSTimeDlyHMSM(0, 0, 0, 200, OS_OPT_TIME_DLY, &err);
            continue;
        }
        curve = Process_Curve;  // 拷贝工艺曲线数据（避免长期持有锁）
        OSMutexPost(&ProcessMutex, OS_OPT_POST_NONE, &err);  // 释放锁

        // 根据工艺状态执行控制逻辑
        if (Process_State == PROCESS_RUN) {
            // 设置PID目标值（来自工艺曲线）
            pid_preheat.setpoint = target_temperature;//curve.target_preheat;
            pid_firing.setpoint = curve.target_firing;

            // 执行PID计算（输入当前测量值，输出控制量）
            ctrl.heat_power[0] = PID_Compute(&pid_preheat, data.temp_preheat);
            ctrl.heat_power[1] = PID_Compute(&pid_firing, data.temp_firing);
						
						send_floats[0] = ctrl.heat_power[0];
						send_floats[1] = ctrl.heat_power[1];
					
//						send_floats[0] = 100.0;
//						send_floats[1] = ctrl.heat_power[1];
            // 输出控制量到执行器
            Actuator_SetPower(send_floats);

            // 打印控制信息
            printf("控制: 预热区(目标=%.1f, 测量=%.1f, 功率=%.1f)\r\n",
                   (float)target_temperature, data.temp_preheat, ctrl.heat_power[0]);
            printf("控制: 烧成区(目标=%.1f, 测量=%.1f, 功率=%.1f)\r\n",
                   curve.target_firing, data.temp_firing, ctrl.heat_power[1]);
        } else if (Process_State == PROCESS_STOP || Process_State == PROCESS_COMPLETE) {
            // 工艺停止或完成时，关闭所有执行器
          // Actuator_OutputZero();
            ctrl.heat_power[0] = 0.0f;
            ctrl.heat_power[1] = 0.0f;
            printf("工艺已停止，执行器关闭.\r\n");
        } else if (Process_State == PROCESS_PAUSE) {
            // 工艺暂停时，保持当前输出
            printf("工艺暂停，维持当前输出.\r\n");
        }

        // 任务周期延时（200ms）
        OSTimeDlyHMSM(0, 0, 0, 200, OS_OPT_TIME_DLY, &err);
    }
}

/*
*********************************************************************************************************
*                                         Task_Safety（安全监控任务）
* 说明：最高优先级，周期10ms，监控系统关键参数（如温度超限），触发紧急停止
*********************************************************************************************************
*/

void Task_Safety(void *p_arg) {
    OS_ERR err;
//    Data_RealTimeTypeDef data;  // 临时存储数据
    uint8_t fault_code = 0;     // 故障码（0表示无故障）
    
    while (1) {  // 任务主循环
        // 从Modbus帧中获取烧成区温度（简化处理，实际应从共享数据读取）
        data.temp_firing = modbus_frame.float1;  
        
        // 检查温度是否超过工艺目标值+10℃（通过互斥锁访问共享的工艺曲线）
        OSMutexPend(&ProcessMutex, 0, OS_OPT_PEND_BLOCKING, (void *)0, &err);
        if (data.temp_firing > Process_Curve.target_firing + 10) {
            fault_code = 0x01;  // 故障码：烧成区超温
        }
        OSMutexPost(&ProcessMutex, OS_OPT_POST_NONE, &err);  // 释放锁
        
        // 若检测到故障，设置紧急停止标志并处理
        if (fault_code != 0) {
            OSFlagPost(&SafetyFlag, FLAG_EMERGENCY, OS_OPT_POST_FLAG_SET, &err);  // 触发紧急停止
            //Safety_Handle(0);  // 执行具体的安全处理（如记录日志）
        }
        
        // 任务周期延时（10ms，高频监控）
        OSTimeDlyHMSM(0, 0, 0, 10, OS_OPT_TIME_DLY, &err);
    }
}


/*
*********************************************************************************************************
*                                         Task_Process（工艺管理任务）
* 说明：周期1秒，管理工艺状态（运行/暂停/停止），更新工艺曲线目标值
*********************************************************************************************************
*/

void Task_Process(void *p_arg)
{
    OS_ERR err;
    (void)p_arg;  // 未使用参数
    
    uint32_t process_tick = 0;               // 工艺运行计时（秒）
    Recipe_TypeDef curr_recipe;              // 当前工艺配方
    CPU_TS ts;                               // 时间戳
    bool recipe_loaded = false;              // 配方是否加载成功标志

    // 加载默认工艺配方
    if (Recipe_LoadDefault(&curr_recipe) != 0) {
        printf("加载默认配方失败!\r\n");
        OSFlagPost(&SafetyFlag, FLAG_EMERGENCY, OS_OPT_POST_FLAG_SET, &err);  // 触发紧急状态
        Process_State = PROCESS_STOP;  // 强制工艺停止
    } else {
        recipe_loaded = true;
        printf("默认配方加载成功: %s, 总时长: %ds\r\n", 
               curr_recipe.name, curr_recipe.total_time);
    }

    while (1) {  // 任务主循环
        // 检查紧急停止标志（非阻塞）
        if (OSFlagPend(&SafetyFlag, FLAG_EMERGENCY, 0, 
                      OS_OPT_PEND_NON_BLOCKING, &ts, &err) == FLAG_EMERGENCY) {
            if (Process_State != PROCESS_STOP) {
                printf("紧急停止触发!\r\n");
                Process_State = PROCESS_STOP;  // 强制工艺停止
                process_tick = 0;  // 重置计时
            }
            OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_DLY, &err);
            continue;
        }

        // 若配方未加载，等待1秒后重试
        if (!recipe_loaded) {
            OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_DLY, &err);
            continue;
        }

        // 根据工艺状态执行对应逻辑
        switch (Process_State) {
            case PROCESS_RUN:
                // 更新工艺曲线目标值（通过互斥锁保护共享数据）
                OSMutexPend(&ProcessMutex, 0, OS_OPT_PEND_BLOCKING, &ts, &err);
                if (err == OS_ERR_NONE) {
                    // 获取各区域当前时间点的目标温度
                    Process_Curve.target_preheat = Recipe_GetTarget(
                        &curr_recipe, PREHEAT_ZONE, process_tick);
                    Process_Curve.target_firing = Recipe_GetTarget(
                        &curr_recipe, FIRING_ZONE, process_tick);
                    Process_Curve.target_cooling = Recipe_GetTarget(
                        &curr_recipe, COOLING_ZONE, process_tick);
                    Process_Curve.curr_time = process_tick;  // 更新当前时间
                    
                    OSMutexPost(&ProcessMutex, OS_OPT_POST_NONE, &err);  // 释放锁
                    // 打印工艺运行信息
                    printf("工艺运行中 - 时间: %ds, 预热区: %.1f, 烧成区: %.1f, 冷却区: %.1f\r\n",
                           process_tick,
                           Process_Curve.target_preheat,
                           Process_Curve.target_firing,
                           Process_Curve.target_cooling);
                } else {
                    printf("获取工艺互斥锁失败!\r\n");
                }

                // 工艺计时递增
                process_tick++;

//                // 检查工艺是否完成（达到总时长）
//                if (process_tick >= curr_recipe.total_time) {
//                    printf("工艺完成!\r\n");
//                    Process_State = PROCESS_COMPLETE;  // 切换到完成状态
//                    process_tick = 0;  // 重置计时
//                }
                break;

            case PROCESS_PAUSE:
                // 暂停状态：仅打印信息，不更新计时
                printf("工艺暂停中 - 当前时间: %ds\r\n", process_tick);
                break;

            case PROCESS_STOP:
                // 停止状态：重置工艺曲线目标值和计时
                OSMutexPend(&ProcessMutex, 0, OS_OPT_PEND_BLOCKING, &ts, &err);
                if (err == OS_ERR_NONE) {
                    Process_Curve.target_preheat = 0.0f;
                    Process_Curve.target_firing = 0.0f;
                    Process_Curve.target_cooling = 0.0f;
                    Process_Curve.curr_time = 0;
                    OSMutexPost(&ProcessMutex, OS_OPT_POST_NONE, &err);
                }
                process_tick = 0;
                printf("工艺已停止\r\n");
                break;

            case PROCESS_COMPLETE:
                // 完成状态：等待重置
                printf("工艺已完成 - 等待重置\r\n");
                OSMutexPend(&ProcessMutex, 0, OS_OPT_PEND_BLOCKING, &ts, &err);
                if (err == OS_ERR_NONE) {
                    Process_Curve.target_preheat = 0.0f;
                    Process_Curve.target_firing = 0.0f;
                    Process_Curve.target_cooling = 0.0f;
                    OSMutexPost(&ProcessMutex, OS_OPT_POST_NONE, &err);
                }
                break;

            default:
                // 无效状态：强制切换到停止
                printf("无效工艺状态!\r\n");
                Process_State = PROCESS_STOP;  
                break;
        }

        // 任务周期延时（1秒）
        OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_DLY, &err);
    }
}

/*
*********************************************************************************************************
*                                         Recipe_LoadDefault（加载默认配方）
* 说明：初始化默认工艺配方的温度曲线（预热区、烧成区、冷却区）
*********************************************************************************************************
*/

static int Recipe_LoadDefault(Recipe_TypeDef *recipe)
{
    if (recipe == NULL) return -1;  // 参数校验

    // 配方基本信息
    strcpy(recipe->name, "Default_Recipe");  // 配方名称
    recipe->total_time = 300;                // 总时长300秒（5分钟）

    // 初始化各区域的温度曲线（按时间点设置目标温度）
    for (uint32_t t = 0; t < recipe->total_time; t++) {
        // 预热区温度曲线：0-100秒从30℃升到100℃，100-200秒保持100℃，200-300秒降至50℃
        if (t < 100) {
            recipe->target_temp[PREHEAT_ZONE][t] = 30 + (70 * t) / 100;
        } else if (t < 200) {
            recipe->target_temp[PREHEAT_ZONE][t] = 100;
        } else {
            recipe->target_temp[PREHEAT_ZONE][t] = 100 - (50 * (t - 200)) / 100;
        }

        // 烧成区温度曲线：0-150秒从30℃升到200℃，150-250秒保持200℃，250-300秒降至100℃
        if (t < 150) {
            recipe->target_temp[FIRING_ZONE][t] = 30 + (170 * t) / 150;
        } else if (t < 250) {
            recipe->target_temp[FIRING_ZONE][t] = 200;
        } else {
            recipe->target_temp[FIRING_ZONE][t] = 200 - (100 * (t - 250)) / 50;
        }

        // 冷却区温度曲线：全程保持50℃
        recipe->target_temp[COOLING_ZONE][t] = 50;
    }

    return 0;  // 加载成功
}


/*
*********************************************************************************************************
*                                         Recipe_GetTarget（获取目标温度）
* 说明：根据当前时间和区域，从配方中获取目标温度
*********************************************************************************************************
*/

static float Recipe_GetTarget(Recipe_TypeDef *recipe, Zone_TypeDef zone, uint32_t time)
{
    // 参数校验：配方为空、区域无效或时间超范围时返回0
    if (recipe == NULL || zone >= ZONE_MAX || time >= recipe->total_time) {
        return 0.0f;  
    }
    return (float)recipe->target_temp[zone][time];  // 返回对应时间点的目标温度
}

/*
*********************************************************************************************************
*                                         Task_HMI_Local（本地HMI任务）
* 说明：周期500ms，更新本地人机界面（如LCD显示工艺状态、温度等）
*********************************************************************************************************
*/
     
void Task_HMI_Local(void *p_arg)
{
    OS_ERR err;
    (void)p_arg;  // 未使用参数
			
		 /* LED 端口初始化 */
    LED_GPIO_Config();	 
   
	/* 触摸屏初始化 */
    GTP_Init_ReadID();
  
  
    /* 初始化液晶 */
    LCD_Init();
    LCD_LayerInit();
    LTDC_Cmd(ENABLE);
		
		 /* 设置背景层为黑色 */
    LCD_SetLayer(LCD_BACKGROUND_LAYER);  
    LCD_Clear(LCD_COLOR_BLACK);
	
    /* 设置前景层为黑色 */
    LCD_SetLayer(LCD_FOREGROUND_LAYER); 
    LCD_SetTransparency(0xFF);
    LCD_Clear(LCD_COLOR_BLACK);
	
    LED_BLUE;  // 点亮蓝色LED表示系统启动完成
		
	 // 初始显示主界面
    UI_UpdateInterface(MAIN_INTERFACE);
		
    while(1)
    {
        // 扫描按键状态
			if(IsKey2Pressed() && Process_State != PROCESS_RUN)
			{
				Process_State = PROCESS_RUN;
			}
			
        KeyState key = KEY_Scan();
        if (key != KEY_NONE) {
            UI_HandleKey(key);  // 处理按键事件
        }
        
        // 短延时，降低CPU占用同时保证按键响应灵敏
    }   
		  OSTimeDlyHMSM(0, 0, 0, 50, OS_OPT_TIME_DLY, &err);
}

/*
*********************************************************************************************************
*                                         Task_HMI_Remote（远程HMI任务）
* 说明：周期500ms，处理远程通信（如通过RS485接收控制指令、发送状态数据）
*********************************************************************************************************
*/

void 	Task_HMI_Remote(void *p_arg)
{
    OS_ERR err;
    (void)p_arg;  // 未使用参数
    
    // 初始化远程通信（如RS485）
//    HMI_Init();
//    HMI_DisplayInit();  // 预留初始化接口

    while (1) {  // 任务主循环
        printf("Task_HMI_Remote运行中\r\n");  // 模拟远程通信处理
        OSTimeDlyHMSM(0, 0, 0, 500, OS_OPT_TIME_DLY, &err);  // 500ms周期
    }
	
}


/*
*********************************************************************************************************
*                                         辅助函数实现
*********************************************************************************************************
*/

void BSP_Alarm_Error()
{
    LED1_ON;  // 系统错误报警：点亮LED1
}	

void BSP_Alarm_TaskDel_Fail()
{
    LED2_ON;  // 任务删除失败报警：点亮LED2
}

void Actuator_OutputZero()
{
    LED3_ON;  // 执行器归零：点亮LED3（模拟关闭输出）
}



//===============================endif==========================================
