/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  * Licensed AS-IS.
  *
  ** Function summary of this project:
* 1) Collect battery voltage (PA6 voltage divider), current (ACS712), and three channels of NTC temperature (ADC1_CH10/11/12)
* 2) Parse data from JW01 CO2 sensor via UART6
* 3) Real-time calculate SoC (battery charge status)
* 4) Drive ST7789 LCD to display three user interfaces:
*    - UI_MAIN: Text parameter interface
*    - UI_CHART: Temperature + CO2 curve interface
*    - UI_VICHART: Voltage/Current curve interface
* 5) Implement protection logic control for MOS transistor (SWITCH_MOS_Pin) based on voltage, current, temperature, CO2, etc.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "st7789.h"      /* LCD 驱动 */  ///* LCD Driver */
#include "acs712.h"      /* 电流传感器驱动 */ ///* Current Sensor Driver */
#include <stdio.h>
#include "soc.h"         /* SoC 估算库 */  ///* SoC Estimation Library */
#include <math.h>
#include "therm_table.h" /* NTC 查表数据 */ ///* NTC Lookup Table Data */
#include <string.h>
#include <stdlib.h>      /* abs() */ ///* abs() */
#include "ICM20948.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
	CAN_PACKET_SET_DUTY = 0, //Duty cycle mode
	CAN_PACKET_SET_CURRENT = 1, //Current loop mode
	CAN_PACKET_SET_CURRENT_BRAKE = 2, // Current brake mode
	CAN_PACKET_SET_RPM = 3, //Velocity mode
	CAN_PACKET_SET_POS = 4, // Position mode
	CAN_PACKET_SET_ORIGIN_HERE = 5, //Set origin mode
	CAN_PACKET_SET_POS_SPD = 6, //Position velocity loop mode
} CAN_PACKET_ID;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ================== Screen layout ==================
 * 文字 UI 的布局坐标宏
 */
#define BLK_W   200
#define BLK_H1   24
#define BLK_H2   32

#define X0 20
#define Y_TITLE 40
#define Y_SOC   100
#define Y_V     140
#define Y_VV0   160
#define Y_I     180
#define Y_T     220
#define Y_CO2   260

/* ===== Protection threshold and hysteresis =====
 * 各类保护阈值及其恢复阈值（带回差）
 */
#define OVP_TRIP_V     4.25f   /* 单节过压触发电压 */ ///* Single-cell overvoltage trigger voltage */
#define OVP_RESUME_V   4.15f   /* 单节过压恢复电压 */ ///* Single Cell Overvoltage Recovery Voltage */

#define UVP_TRIP_V     2.50f   /* 欠压触发电压 */  ///* Under-voltage trigger voltage */
#define UVP_RESUME_V   2.70f   /* 欠压恢复电压 */  ///* Under-voltage Recovery Voltage */

#define OCP_TRIP_A     15.0f   /* 过流触发电流 */  ///* Overcurrent Trigger Current */
#define OCP_RESUME_A   14.0f   /* 过流恢复电流 */  ///* Overcurrent Recovery Current */

#define I_DIR_DEADBAND 0.20f   /* 判断充放电方向的电流死区（避免抖动） */  ///* Current dead zone for determining charge and discharge direction (to avoid jitter) */

#define T_CHG_TRIP_C      60.0f   /* 充电高温触发 */  ///* Charging High Temperature Trigger */
#define T_CHG_RESUME_C    50.0f   /* 充电高温恢复 */  ///* High-Temperature Charging Recovery */

#define T_DSG_TRIP_C     (-20.0f) /* 放电低温触发 */  ///* Low Temperature Discharge Trigger */
#define T_DSG_RESUME_C   (-15.0f) /* 放电低温恢复 */  ///* Low-temperature recovery after discharge */

#define CO2_TRIP_PPM      1000u   /* CO2 触发浓度 */  ///* CO2 Trigger Concentration */
#define CO2_RESUME_PPM     700u   /* CO2 恢复浓度 */  ///* CO2 restoration concentration */

/* ==== ADC/NTC Parameters ====
 * ADC 及 NTC 分压参数
 */
#define VREF_ADC        3.3f
#define ADC_FS          4095.0f
#define R_FIXED_OHMS    10000.0f
#define NTC_SAMP_CYCLES ADC_SAMPLETIME_480CYCLES
#define N_AVG           16      /* ADC 平均采样次数 */ ///* ADC average sampling times */

/* ---- Temperature smoothing parameter ----
 * 温度一阶低通滤波 + 量化步进
 */
#define TEMP_DT_S     0.5f // sensor sampling period 0.5 second
#define TEMP_TAU_S    2.0f // filter time constant 2 sec
#define TEMP_ALPHA    (TEMP_DT_S/(TEMP_TAU_S+TEMP_DT_S))
#define TEMP_STEP_C   0.5f // temp resolution 0.5 degree

/* 温度滤波状态变量 */ ///* Temperature filter state variable */
static float t1_f, t2_f, t3_f;
static uint8_t t1_inited=0, t2_inited=0, t3_inited=0;

/* 简单 EMA 更新（带首次赋值） */ //Exponential Moving Average
static inline float ema_update_seed(float *state, uint8_t *inited, float x){
    if(!*inited){
        *state = x;
        *inited = 1;
        return *state;
    }
    *state = *state + TEMP_ALPHA * (x - *state);
    return *state;
}

/* 将浮点数按照 step 大小进行四舍五入量化 */ ///* Round the floating-point number to the nearest step size */
static inline float round_step(float x, float step){
    return floorf(x/step + 0.5f) * step;
}

/* ====== Curved interface layout (general) ======
 * 曲线界面的坐标定义（温度/CO2 与 V/I 共用一套区域） //Coordinate definition of the curve interface (temperature/CO2 shares the same area with V/I)
 */
#define PLOT_X   30
#define PLOT_Y   60
#define PLOT_W   180
#define PLOT_H   220
#define PLOT_XR  (PLOT_X + PLOT_W - 1)
#define PLOT_YB  (PLOT_Y + PLOT_H - 1)
#define TICK_FONT     1
#define TICK_XPAD_L   6
#define TICK_XPAD_R   6

/* ---- Temperature/CO2 calibration range ----
 * 温度与 CO2 Y 轴映射的物理范围 //Physical range of temperature and CO2 mapped on the Y-axis
 */
//#define T_MIN_C      (-10.0f)
//#define T_MAX_C      (60.0f)
//#define CO2_MIN_PPM  (200.0f)
//#define CO2_MAX_PPM  (1000.0f)

#define T_MIN_C      (0.0f) //load cell
#define T_MAX_C      (50.0f) //load cell
#define CO2_MIN_PPM  (-200.0f) //IMU
#define CO2_MAX_PPM  (200.0f) //IMU

/* ---- Voltage/Current Calibration Range ----
 * 电压/电流 Y 轴映射范围
 */
//#define V_MIN_V      (2.5f)
//#define V_MAX_V      (4.4f)
//#define I_MIN_A      (-20.0f)
//#define I_MAX_A      (20.0f)

#define V_MIN_V      (0.0f)
#define V_MAX_V      (5.0f)
#define I_MIN_A      (-10.0f)
#define I_MAX_A      (10.0f)

/* 用户按键（板载 USER） */
#define USER_Btn_Pin        GPIO_PIN_13
#define USER_Btn_GPIO_Port  GPIOC
#define USER_Btn_EXTI_IRQn  EXTI15_10_IRQn

/* Frame rate throttling
 * 帧率控制（大约 30fps） //Frame rate control (around 30fps)
 */
#define FRAME_MS 33u  /* About 30Hz */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* 简单整数夹紧宏 */
static inline int clampi(int v, int lo, int hi){ return v<lo?lo:(v>hi?hi:v); }
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_tx;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart6;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
/* SoC 状态与参数 */  ///* SoC Status and Parameters */
static SOC_State  g_soc_state;
static SOC_Params g_soc_params;

/* 保护状态结构体，全部使用 latch 逻辑 */  ///* Protection state structure, all using latch logic */
typedef struct {
    uint8_t chg_block;       /* 过压导致的充电禁止 */  // /* Charging prohibited due to overvoltage */
    uint8_t dsg_block;       /* 欠压导致的放电禁止 */ ///* Discharge inhibition due to undervoltage */
    uint8_t oc_block;        /* 过流禁止 */  ///* Overcurrent Prohibited */
    uint8_t temp_chg_block;  /* 高温充电锁存 */  ///* High-temperature charge latch */
    uint8_t temp_dsg_block;  /* 低温放电锁存 */ ///* Low temperature discharge latch */
    uint8_t co2_block;  	    /* CO2 锁存 */ ///* CO2 Latching */
} ProtState;

/* 初始化为 0（C99 复合字面量写法） */  ///* Initialize to 0 (C99 compound literal syntax) */
static ProtState g_prot = (ProtState){0};

/* ===== JW01 UART6 Analysis =====  ///* ===== JW01 UART6 Analysis =====
* JW01 CO2 module outputs frames via UART6:
* Frame format: 0x2C 0xE4 ... 8 bytes   checksum (lower 8 bits)
 * JW01 CO2 模块通过 UART6 输出帧：
 * 帧格式：0x2C 0xE4 ... 8bytes + checksum(低 8 bit)
 */
static volatile uint16_t g_co2_ppm = 0;  /* 最新 CO2 浓度 */ ///* Latest CO2 Concentration */
static volatile uint8_t  g_co2_valid = 0;/* 是否有有效数据 */ ///* Whether there is valid data */

static uint8_t  jw01_rx_byte;            /* UART6 单字节缓冲 */ ///* UART6 single-byte buffer */
static uint8_t  jw01_frame[9];           /* 保存 9 字节帧 */ ///* Save 9-byte frame */
static uint8_t  jw01_idx = 0;            /* 帧解析状态机索引 */ ///* Frame Parsing State Machine Index */

/* 重置帧解析状态机 */ ///* Reset frame parsing state machine */
static inline void JW01_ResetFSM(void) { jw01_idx = 0; }

/* JW01 校验和：前 8 字节求和取低 8 bit */ // /* JW01 Checksum: Sum the first 8 bytes and take the lower 8 bits */
static inline uint8_t JW01_Checksum(const uint8_t *buf8)
{
    uint16_t s = 0;
    for (int i = 0; i < 8; ++i) s += buf8[i];
    return (uint8_t)(s & 0xFF);
}

/* 按字节喂入状态机，解析出完整帧后更新 CO2 变量 */ ///* Feed the state machine byte by byte, update the CO2 variable after parsing a complete frame */
static void JW01_ProcessByte(uint8_t b)
{
    switch (jw01_idx) {
    case 0:  /* 等待帧头 0x2C */  ///* Waiting for frame header 0x2C */
        if (b == 0x2C) {
            jw01_frame[jw01_idx++] = b;
        }
        break;
    case 1:  /* 帧头第二字节 0xE4 */ // /* Second byte of the frame header 0xE4 */
        if (b == 0xE4) {
            jw01_frame[jw01_idx++] = b;
        } else {
            JW01_ResetFSM();
        }
        break;
    default:
        /* 收集后续字节 */    ///* Collect subsequent bytes */
        jw01_frame[jw01_idx++] = b;
        if (jw01_idx >= 9) {
            /* 收满 9 字节，进行校验 */  ///* Once 9 bytes are received, perform a check */
            if (JW01_Checksum(jw01_frame) == jw01_frame[8]) {
                uint16_t val = ((uint16_t)jw01_frame[6] << 8) | jw01_frame[7];
                if (val >= 200 && val <= 5000) { /* 合理范围过滤 */  ///* Reasonable range filtering */
                    g_co2_ppm = val;
                    g_co2_valid = 1;
                }
            }
            JW01_ResetFSM();
        }
        break;
    }
}

/* 串口接收计数，仅用于调试显示 */  ///* Serial port receive count, for debugging display only */
volatile uint32_t g_rx_cnt = 0;

/* ===== Circular buffering: ISR writes, main loop reads =====
 * 中断里轻量写入环形缓冲，主循环读取，避免在中断里做大量工作  //Lightweight writes to a ring buffer in the interrupt, and the main loop reads from it to avoid doing heavy work in the interrupt.
 */
#ifndef JW01_RB_SIZE
#define JW01_RB_SIZE 256
#endif
#if (JW01_RB_SIZE & (JW01_RB_SIZE-1))
#error "JW01_RB_SIZE must be power of two"
#endif

static volatile uint8_t  jw01_rb[JW01_RB_SIZE];
static volatile uint16_t jw01_head = 0, jw01_tail = 0;

static inline uint16_t jw01_mask(uint16_t x){ return x & (JW01_RB_SIZE-1); }

/* 环形缓冲写入：覆盖保护（满了就丢弃新字节） */ ///* Circular buffer write: overwrite protection (discard new bytes when full) */
static inline void jw01_ringbuf_put(uint8_t b){
    uint16_t next=jw01_mask(jw01_head+1);
    if(next!=jw01_tail){ /* 仅当未满时写入 */  ///* Write only when not full */
        jw01_rb[jw01_head]=b;
        jw01_head=next;
    }
}

/* 环形缓冲读取：带简易关中断保护 */ ///* Circular buffer reading: with simple interrupt protection */
static inline int jw01_ringbuf_get(uint8_t *out){
    uint32_t prim = __get_PRIMASK();
    __disable_irq();

    if (jw01_head == jw01_tail) {
        if (!prim) __enable_irq();
        return 0;
    }

    uint8_t v = jw01_rb[jw01_tail];
    jw01_tail  = jw01_mask(jw01_tail + 1);

    if (!prim) __enable_irq();
    *out = v;
    return 1;
}

/* ===== Interface status ===== ///* ===== Interface status =====
* Three UI modes: Text, Temperature curve, V/I curve
 * 三种 UI 模式：文本、温度曲线、V/I 曲线
 */
typedef enum { UI_MAIN=0, UI_CHART=1, UI_VICHART=2 } UIMode;
static volatile UIMode g_ui_mode = UI_MAIN;
static volatile uint8_t g_full_redraw = 1; /* 进入新界面时进行全屏静态绘制 */  ///* Perform full-screen static drawing when entering a new interface */
static volatile uint8_t g_need_prime = 0;  /* 曲线首帧填充标记 */  ///* Curve first frame fill marker */

/* ====== Screen-sweeping curve buffering (circular, non-copying) ======
 * 曲线采用“扫屏”方式：  //The curve uses a 'screen sweep' method:
 *  - 每帧写入一个 X 列（环形）  //- Write one X column per frame (circular)
 *  - 每列只存当前 Y 值，不拷贝整屏数据  //- Each column only stores the current Y value, without copying the entire screen data
 */
static uint16_t wr_x_chart = 0;   /* 温度/CO2 曲线写入列 [0..PLOT_W-1] */ ///* Temperature/CO2 curve written to columns [0..PLOT_W-1] */
static uint16_t wr_x_vi    = 0;   /* V/I 曲线写入列 */ ///* V/I curve write column */

static int16_t y_t1[PLOT_W], y_t2[PLOT_W], y_t3[PLOT_W], y_co2[PLOT_W];
static int16_t y_v [PLOT_W], y_i[PLOT_W];

static uint8_t primed_chart = 0;  /* 是否已完成温度/CO2 曲线的首帧填充 */ ///* Whether the first frame of the temperature/CO2 curve has been filled */
static uint8_t primed_vi    = 0;  /* 是否已完成 V/I 曲线的首帧填充 */ ///* Whether the first frame of the V/I curve has been filled */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM2_Init(void);
static void MX_CAN2_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */
/* UI - 文本模式静态部分绘制 */  ///* UI - Static Part Rendering in Text Mode */
static void UI_DrawStatic(void);

/* Temperature/CO2 Curve Interface */
static void UI_DrawChartStatic(void);
static inline int y_from_temp(float t);
static inline int y_from_co2(float c);
static void Chart_PrimeSweep(int16_t y1, int16_t y2, int16_t y3, int16_t yc);
static void Chart_PushAndDrawSweep(int16_t y1, int16_t y2, int16_t y3, int16_t yc);

/* Voltage/Current Curve Interface */
static void UI_DrawVIChartStatic(void);
static inline int y_from_v(float v);
static inline int y_from_i(float i);
static void VI_PrimeSweep(int16_t yv, int16_t yi);
static void VI_PushAndDrawSweep(int16_t yv, int16_t yi);

/* ADC / Temperature tool */
//static float Read_BatteryVoltage_PA1(void);
static uint16_t adc_read_avg_single_channel(uint32_t channel, uint32_t samp_cycles, int N);
//static uint16_t adc_avg_read_ch14(uint32_t samp_cycles);
//static float Read_Voltage_PC4(void);
static uint16_t adc_avg_read(uint32_t channel, uint32_t samp_cycles);
static inline float adc_raw_to_v(uint16_t raw);
static inline float v_to_r_ntc_ohm(float v);
static float tempC_from_r_ohm(float r_ohm);
static float Read_Temp_ByChannel(uint32_t adc_channel);

/* Drawing tools */
#ifndef COLOR_DARKGREY
#define COLOR_DARKGREY 0x7BEF
#endif
static void ST7789_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief 文本 UI 静态部分（边框、标题）绘制  //Rendering of static parts of the text UI (borders, titles)
 */
static void UI_DrawStatic(void)
{
    ST7789_FillScreen(COLOR_BLACK);
    ST7789_DrawRect(10,10,230,310,COLOR_YELLOW);
  //  ST7789_DrawTextTransparent("BATTERY PARAMETER:", X0, Y_TITLE, COLOR_YELLOW, 2);
    ST7789_DrawTextTransparent("EXO PARAMETER:", X0, Y_TITLE, COLOR_YELLOW, 2);
}

/**
 * @brief 本地直线绘制函数（Bresenham 算法） //Local Line Drawing Function (Bresenham Algorithm)
 */
static void ST7789_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    int dx = abs((int)x1 - (int)x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs((int)y1 - (int)y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, e2;
    for (;;) {
        ST7789_DrawPixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2*err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* ===================== 温度 & CO2 曲线坐标映射 ===================== */   //Temperature & CO2 Curve Coordinate Mapping

/**
 * @brief 温度值 -> 屏幕 Y 坐标映射 //Temperature Value -> Screen Y Coordinate Mapping
 */
static inline int y_from_temp(float t)
{
    if (t < T_MIN_C) t = T_MIN_C;
    if (t > T_MAX_C) t = T_MAX_C;
    float r = (t - T_MIN_C) / (T_MAX_C - T_MIN_C);
    int y = PLOT_YB - (int)lroundf(r * (PLOT_H - 1));
    return clampi(y, PLOT_Y, PLOT_YB);
}

/**
 * @brief CO2 浓度 -> 屏幕 Y 坐标映射 // CO2 Concentration -> Screen Y Coordinate Mapping
 */
static inline int y_from_co2(float c)
{
    if (c < CO2_MIN_PPM) c = CO2_MIN_PPM;
    if (c > CO2_MAX_PPM) c = CO2_MAX_PPM;
    float r = (c - CO2_MIN_PPM) / (CO2_MAX_PPM - CO2_MIN_PPM);
    int y = PLOT_YB - (int)lroundf(r * (PLOT_H - 1));
    return clampi(y, PLOT_Y, PLOT_YB);
}

/* ===================== 电压 & 电流 曲线坐标映射 ===================== */

/**
 * @brief 电压值 -> 屏幕 Y 坐标映射 // Voltage Value -> Screen Y Coordinate Mapping //* @brief Voltage Value -> Screen Y Coordinate Mapping // Voltage Value -> Screen Y Coordinate Mapping
 */
static inline int y_from_v(float v)
{
    if (v < V_MIN_V) v = V_MIN_V;
    if (v > V_MAX_V) v = V_MAX_V;
    float r = (v - V_MIN_V) / (V_MAX_V - V_MIN_V);
    int y = PLOT_YB - (int)lroundf(r * (PLOT_H - 1));
    return clampi(y, PLOT_Y, PLOT_YB);
}

/**
 * @brief 电流值 -> 屏幕 Y 坐标映射  //Current Value -> Screen Y Coordinate Mapping
 */
static inline int y_from_i(float i)
{
    if (i < I_MIN_A) i = I_MIN_A;
    if (i > I_MAX_A) i = I_MAX_A;
    float r = (i - I_MIN_A) / (I_MAX_A - I_MIN_A);
    int y = PLOT_YB - (int)lroundf(r * (PLOT_H - 1));
    return clampi(y, PLOT_Y, PLOT_YB);
}

/* ===================== 温度/CO2 曲线界面静态部分 ===================== */

/**
 * @brief 温度+CO2 曲线界面静态元素绘制（网格+刻度） //Static Element Rendering of Temperature-CO2 Curve Interface (Grid, Scale)
 */
static void UI_DrawChartStatic(void)
{
//    ST7789_FillScreen(COLOR_BLACK);
//    ST7789_DrawTextTransparent("TEMP", X0, 20, COLOR_RED, 2);
//    ST7789_DrawTextTransparent("CO2", X0+180, 20, COLOR_YELLOW, 2);
//    ST7789_DrawTextTransparent("T_T1", X0, 36, COLOR_CYAN, 1);
//    ST7789_DrawTextTransparent("M_T2", X0+36, 36, COLOR_MAGENTA, 1);
//    ST7789_DrawTextTransparent("B_T3", X0+72, 36, COLOR_RED, 1);
//    ST7789_DrawTextTransparent("CO2", X0+110, 36, COLOR_YELLOW, 1);
//    ST7789_DrawTextTransparent("DT 33ms", X0+130, 36, COLOR_WHITE, 1);

    ST7789_FillScreen(COLOR_BLACK);
    ST7789_DrawTextTransparent("LOAD", X0, 20, COLOR_RED, 2);
    ST7789_DrawTextTransparent("IMU", X0+180, 20, COLOR_YELLOW, 2);
    ST7789_DrawTextTransparent("L_F1", X0, 36, COLOR_CYAN, 1);
    ST7789_DrawTextTransparent("L_F2", X0+36, 36, COLOR_MAGENTA, 1);
    ST7789_DrawTextTransparent("L_T1", X0+72, 36, COLOR_RED, 1);
    ST7789_DrawTextTransparent("L_T2", X0+110, 36, COLOR_YELLOW, 1);
    ST7789_DrawTextTransparent("DT 33ms", X0+130, 36, COLOR_WHITE, 1);

    /* 外框 */  ///* Outer Frame */
    ST7789_DrawRect(PLOT_X-1, PLOT_Y-1, PLOT_W+2, PLOT_H+2, COLOR_WHITE);

    /* 水平网格线 */  ///* Horizontal grid lines */
    for (int i=0;i<=5;i++) {
        int y = PLOT_Y + (PLOT_H*i)/5;
        ST7789_DrawLine(PLOT_X, y, PLOT_XR, y, COLOR_DARKGREY);
    }
    /* 垂直网格线 */  ///* Vertical grid lines */
    for (int i=1;i<5;i++) {
        int x = PLOT_X + (PLOT_W*i)/5;
        ST7789_DrawLine(x, PLOT_Y, x, PLOT_YB, COLOR_DARKGREY);
    }

    /* 左侧温度刻度 */  ///* Left-side temperature scale */
    for (int i=0;i<=5;i++) {
        float r = (float)i/5.0f;
        float t_val = T_MAX_C - r*(T_MAX_C - T_MIN_C);
        int y = PLOT_Y + (int)lroundf(r * (float)PLOT_H);
        char buf[12]; snprintf(buf, sizeof(buf), "%d", (int)lroundf(t_val));
        int tx = (int)(PLOT_X - 8*TICK_FONT - TICK_XPAD_L);
        int ty = y - 4*TICK_FONT; if (ty < 0) ty = 0;
        ST7789_DrawTextTransparent(buf, tx, ty, COLOR_RED, TICK_FONT);
    }

    /* 右侧 CO2 刻度 */  ///* Right-side CO2 scale */
    for (int i=0;i<=5;i++) {
        float r = (float)i/5.0f;
        float c_val = CO2_MAX_PPM - r*(CO2_MAX_PPM - CO2_MIN_PPM);
        int y = PLOT_Y + (int)lroundf(r * (float)PLOT_H);
        char buf[16]; snprintf(buf, sizeof(buf), "%d", (int)lroundf(c_val));
        int tx = (int)(PLOT_XR + TICK_XPAD_R);
        int ty = y - 4*TICK_FONT;
        ST7789_DrawTextTransparent(buf, tx, ty, COLOR_YELLOW, TICK_FONT);
    }
}

/* ===================== 电压/电流 曲线界面静态部分 ===================== */  //Voltage/Current Curve Interface - Static Part

/**
 * @brief V/I 曲线界面静态元素绘制（网格+刻度） //V/I curve interface static element rendering (grid, scale)
 */
static void UI_DrawVIChartStatic(void)
{
    ST7789_FillScreen(COLOR_BLACK);
    ST7789_DrawTextTransparent("VOLT", X0, 20, COLOR_CYAN, 2);
    ST7789_DrawTextTransparent("CURR", X0+160, 20, COLOR_MAGENTA, 2);
    ST7789_DrawTextTransparent("Vbat", X0, 36, COLOR_CYAN, 1);
    ST7789_DrawTextTransparent("I(A)", X0+48, 36, COLOR_MAGENTA, 1);
    ST7789_DrawTextTransparent("DT 33ms", X0+130, 36, COLOR_WHITE, 1);

    /* 外框 */ ///* Outline */
    ST7789_DrawRect(PLOT_X-1, PLOT_Y-1, PLOT_W+2, PLOT_H+2, COLOR_WHITE);

    /* 水平网格线 */ ///* Horizontal grid lines */
    for (int i=0;i<=5;i++) {
        int y = PLOT_Y + (PLOT_H*i)/5;
        ST7789_DrawLine(PLOT_X, y, PLOT_XR, y, COLOR_DARKGREY);
    }
    /* 垂直网格线 */ ///* Vertical grid lines */
    for (int i=1;i<5;i++) {
        int x = PLOT_X + (PLOT_W*i)/5;
        ST7789_DrawLine(x, PLOT_Y, x, PLOT_YB, COLOR_DARKGREY);
    }

    /* 左侧：电压刻度 */ ///* Left side: Voltage scale */
    for (int i=0;i<=5;i++) {
        float r = (float)i/5.0f;
        float v_val = V_MAX_V - r*(V_MAX_V - V_MIN_V);
        int y = PLOT_Y + (int)lroundf(r * (float)PLOT_H);
        char buf[12]; snprintf(buf, sizeof(buf), "%.2f", v_val);
        int tx = (int)(PLOT_X - 10*TICK_FONT - TICK_XPAD_L);
        int ty = y - 4*TICK_FONT; if (ty < 0) ty = 0;
        ST7789_DrawTextTransparent(buf, tx, ty, COLOR_CYAN, TICK_FONT);
    }

    /* 右侧：电流刻度 */ ///* Right side: Current scale */
    for (int i=0;i<=5;i++) {
        float r = (float)i/5.0f;
        float i_val = I_MAX_A - r*(I_MAX_A - I_MIN_A);
        int y = PLOT_Y + (int)lroundf(r * (float)PLOT_H);
        char buf[16]; snprintf(buf, sizeof(buf), "%.0f", i_val);
        int tx = (int)(PLOT_XR + TICK_XPAD_R);
        int ty = y - 4*TICK_FONT;
        ST7789_DrawTextTransparent(buf, tx, ty, COLOR_MAGENTA, TICK_FONT);
    }
}

/* ===================== 曲线首帧填充与推入绘制 ===================== */   //Curve First Frame Filling and Push Rendering

/**
 * @brief 温度/CO2 曲线首帧填充，所有列置为相同值，并清空绘制区 //Fill the first frame of the temperature/CO2 curve, set all columns to the same value, and clear the drawing area
 */
static void Chart_PrimeSweep(int16_t y1, int16_t y2, int16_t y3, int16_t yc)
{
    for (int x=0;x<PLOT_W;x++){
        y_t1[x]=y1;
        y_t2[x]=y2;
        y_t3[x]=y3;
        y_co2[x]=yc;
    }
    wr_x_chart = 0;
    primed_chart = 1;
    /* 清空曲线区域 */  ///* Clear the curve area */
    ST7789_FillRect(PLOT_X, PLOT_Y, PLOT_W, PLOT_H, COLOR_BLACK);
}

/**
 * @brief 推入新点并绘制温度/CO2 曲线的一个垂直列（扫屏） //Push in a new point and plot a vertical column of temperature/CO2 curves (sweep screen)
 */
static void Chart_PushAndDrawSweep(int16_t ny1, int16_t ny2, int16_t ny3, int16_t nyc)
{
    if (!primed_chart) {
        /* 若尚未首帧填充，先执行 Prime 再返回 */ // /* If the first frame has not been filled yet, execute Prime first and then return */
        Chart_PrimeSweep(ny1,ny2,ny3,nyc);
        return;
    }

    uint16_t x_screen = PLOT_X + wr_x_chart;

    /* 擦除当前列 */ ///* Erase current column */
    ST7789_FillRect(x_screen, PLOT_Y, 1, PLOT_H, COLOR_BLACK);

    /* 前一列索引（环形） */ ///* Previous column index (circular) */
    uint16_t prev = (wr_x_chart==0)? (PLOT_W-1) : (wr_x_chart-1);

    /* 在同一列画出“旧值→新值”的小线段，实现连续曲线效果 */ ///* Draw small line segments of 'old value → new value' in the same column to achieve a continuous curve effect */
    ST7789_DrawLine(x_screen, y_t1[prev], x_screen, ny1, COLOR_CYAN);
    ST7789_DrawLine(x_screen, y_t2[prev], x_screen, ny2, COLOR_MAGENTA);
    ST7789_DrawLine(x_screen, y_t3[prev], x_screen, ny3, COLOR_RED);
    ST7789_DrawLine(x_screen, y_co2[prev], x_screen, nyc, COLOR_YELLOW);

    /* 更新当前列数据并前移写指针 */ // /* Update the current column data and advance the write pointer */
    y_t1[wr_x_chart] = ny1;
    y_t2[wr_x_chart] = ny2;
    y_t3[wr_x_chart] = ny3;
    y_co2[wr_x_chart] = nyc;

    wr_x_chart++;
    if (wr_x_chart >= PLOT_W) wr_x_chart = 0;
}

/**
 * @brief V/I 曲线首帧填充 //First frame filling of V/I curve
 */
static void VI_PrimeSweep(int16_t yv, int16_t yi)
{
    for (int x=0;x<PLOT_W;x++){
        y_v[x]=yv;
        y_i[x]=yi;
    }
    wr_x_vi = 0;
    primed_vi = 1;
    ST7789_FillRect(PLOT_X, PLOT_Y, PLOT_W, PLOT_H, COLOR_BLACK);
}

/**
 * @brief 推入新点并绘制 V/I 曲线的一列 //A column for pushing new points and plotting the V/I curve
 */
static void VI_PushAndDrawSweep(int16_t yv_new, int16_t yi_new)
{
    if (!primed_vi) {
        VI_PrimeSweep(yv_new, yi_new);
        return;
    }

    uint16_t x_screen = PLOT_X + wr_x_vi;
    ST7789_FillRect(x_screen, PLOT_Y, 1, PLOT_H, COLOR_BLACK);

    uint16_t prev = (wr_x_vi==0)? (PLOT_W-1) : (wr_x_vi-1);

    ST7789_DrawLine(x_screen, y_v[prev], x_screen, yv_new, COLOR_CYAN);
    ST7789_DrawLine(x_screen, y_i[prev], x_screen, yi_new, COLOR_MAGENTA);

    y_v[wr_x_vi] = yv_new;
    y_i[wr_x_vi] = yi_new;

    wr_x_vi++;
    if (wr_x_vi >= PLOT_W) wr_x_vi = 0;
}

/* ===================== ADC / NTC 工具函数 ===================== */  //ADC / NTC Utility Functions

/**
 * @brief 指定 ADC 通道多次采样并平均 //Specify ADC channel for multiple sampling and averaging
 * @param channel     ADC 通道 //ADC channel
 * @param samp_cycles 采样周期 //Sampling period
 * @param N           平均次数 //Average number of times
 */
static uint16_t adc_read_avg_single_channel(uint32_t channel, uint32_t samp_cycles, int N)
{
    ADC_ChannelConfTypeDef s = {0};
    s.Channel = channel;
    s.Rank = ADC_REGULAR_RANK_1;
    s.SamplingTime = samp_cycles;
    HAL_ADC_ConfigChannel(&hadc1, &s);

    /* 先丢弃一次，避免旧数据 */  //
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    (void)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    uint32_t acc = 0;
    for (int i = 0; i < N; ++i) {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        acc += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
    }
    return (uint16_t)(acc / (uint32_t)N);
}

/**
 * @brief 读取 ADC1_IN6 (PA6) 并平均 //Read ADC1_IN6 (PA6) and take the average
 */
static uint16_t adc_avg_read_ch6(uint32_t samp_cycles)
{
    return adc_read_avg_single_channel(ADC_CHANNEL_6, samp_cycles, 16);
}

/**
 * @brief 读取 PA6 分压电压并还原被测电压              //Read the PA6 voltage divider voltage and restore the measured voltage
* The voltage divider is 12k/12k, V_in = V_adc * 2
 *        分压为 12k/12k 等值，V_in = V_adc * 2
 */
static float Read_Voltage_PA6(void)
{
    uint16_t raw = adc_avg_read_ch6(ADC_SAMPLETIME_480CYCLES);
    const float VREF = 3.3f;
    float v_adc = (raw / 4095.0f) * VREF;  /* MCU ADC 脚电压 */  ///* MCU ADC pin voltage */
    return v_adc * 2.0f;                   /* 被测端电压（12k/12k恢复系数） */  ///* Tested end voltage (12k/12k recovery factor) */
}

/**
 * @brief 通用 ADC 通道多次采样平均 // Multiple Sampling Averaging for General ADC Channels
 */
static uint16_t adc_avg_read(uint32_t channel, uint32_t samp_cycles)
{
    uint32_t acc = 0;
    ADC_ChannelConfTypeDef s = {0};
    s.Channel = channel;
    s.Rank = ADC_REGULAR_RANK_1;
    s.SamplingTime = samp_cycles;

    for (int i = 0; i < N_AVG; ++i) {
        HAL_ADC_ConfigChannel(&hadc1, &s);
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        acc += HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
    }
    return (uint16_t)(acc / N_AVG);
}

/* ADC 原始值 -> 电压 */  ///* ADC raw value -> voltage */
static inline float adc_raw_to_v(uint16_t raw){
    return (raw / ADC_FS) * VREF_ADC;
}

/* NTC 分压电压 -> NTC 电阻值（欧姆） */  ///* NTC Voltage Divider Voltage -> NTC Resistance (Ohms) */
static inline float v_to_r_ntc_ohm(float v)
{
    if (v <= 0.0f) return 1e9f;  /* 防止除零，认为开路 */ ///* Prevent division by zero, treat as an open circuit */
    if (v >= VREF_ADC) return 1e-3f; /* 防止分母为负，认为短路 */  ///* Prevent the denominator from being negative, treat as short circuit */
    return R_FIXED_OHMS * (VREF_ADC - v) / v;
}

/**
 * @brief 使用 therm_table.h 中的电阻表，log 插值计算温度  //@brief Use the resistance table in therm_table.h and log interpolation to calculate temperature
* @param r_ohm NTC resistance value (ohms)
 * @param r_ohm NTC 电阻值（欧姆）
 */
static float tempC_from_r_ohm(float r_ohm)
{
    const float *Rk = Rnor_kohm_range;
    const int N = THERM_N_POINTS;
    const float T0 = (float)THERM_T_MIN;
    float r_k = r_ohm/1000.0f;

    /* 超出表范围则裁剪 */ ///* Clip if it exceeds the table range */
    if (r_k >= Rk[0])   return (float)THERM_T_MIN;
    if (r_k <= Rk[N-1]) return (float)THERM_T_MAX;

    /* 二分搜索，找到电阻所在区间 */ ///* Binary search to find the interval where the resistor is located */
    int lo=0, hi=N-1;
    while (hi-lo>1){
        int mid=(lo+hi)>>1;
        if (Rk[mid] > r_k) lo=mid;
        else hi=mid;
    }

    /* 在 log(R)-T 坐标下线性插值 */ ///* Linear interpolation in log(R)-T coordinates */
    float x0=logf(Rk[lo]), x1=logf(Rk[hi]);
    float y0=T0+lo,        y1=T0+hi;
    float xr=logf(r_k);
    return y0 + (y1-y0)*(xr-x0)/(x1-x0);
}

/**
 * @brief 指定 ADC 通道读取温度（NTC） //Read temperature (NTC) from specified ADC channel
 */
static float Read_Temp_ByChannel(uint32_t adc_channel)
{
    uint16_t raw = adc_avg_read(adc_channel, NTC_SAMP_CYCLES);
    float v = adc_raw_to_v(raw);
    float r = v_to_r_ntc_ohm(v);
    float t = tempC_from_r_ohm(r);

    /* 读完后恢复一个默认通道，避免后续意外 */  ///* Restore a default channel after reading to prevent subsequent accidents */
    ADC_ChannelConfTypeDef s_reset = {0};
    s_reset.Channel = ADC_CHANNEL_0;
    s_reset.Rank = ADC_REGULAR_RANK_1;
    s_reset.SamplingTime = ADC_SAMPLETIME_3CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &s_reset);

    return t;
}

/* ===================== HAL 回调函数实现 ===================== */  //HAL Callback Function Implementation

/**
 * @brief UART 接收完成中断回调
 *        每收到 1 字节就放入环形缓冲，并重新启动下一字节接收 //UART receive complete interrupt callback
* Each time 1 byte is received, it is placed into the circular buffer, and the next byte reception is restarted
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) {
        g_rx_cnt++;
        jw01_ringbuf_put(jw01_rx_byte);
        HAL_UART_Receive_IT(&huart6, &jw01_rx_byte, 1);
    }
}

/**
 * @brief EXTI 中断回调，用于按键切换 UI 模式  //EXTI interrupt callback, used for switching UI modes with a button
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == USER_Btn_Pin) {
        /* UI 模式轮换 */   ///* UI mode rotation */
        if (g_ui_mode == UI_MAIN)      g_ui_mode = UI_CHART;
        else if (g_ui_mode == UI_CHART) g_ui_mode = UI_VICHART;
        else                            g_ui_mode = UI_MAIN;

        g_full_redraw = 1;
        g_need_prime  = 1;
    }
}

/* ==== V/I 去尖峰 + 低通工具 ==== */ //Peak removal low pass tool
/* 三数最小与最大 */
static inline float fminf3(float a,float b,float c){ return fminf(a,fminf(b,c)); }
static inline float fmaxf3(float a,float b,float c){ return fmaxf(a,fmaxf(b,c)); }

/* 三点中值滤波，用于去除明显尖峰 */ ///* Three-point median filtering, used to remove obvious spikes */
static inline float median3(float a, float b, float c){
    float mn = fminf3(a,b,c), mx = fmaxf3(a,b,c);
    return a + b + c - mn - mx;
}

/* 与帧率耦合的 EMA 参数，近似一阶低通滤波 */ //Exponential Moving Average
#define VI_DT_S   (FRAME_MS/1000.0f)  /* ≈0.033s */
#define TAU_V_S   0.20f               /* 电压滤波时间常数 */  ///* Voltage filter time constant */
#define TAU_I_S   0.20f               /* 电流滤波时间常数 */  ///* Current filter time constant */
#define ALPHA_V   (VI_DT_S/(TAU_V_S+VI_DT_S))
#define ALPHA_I   (VI_DT_S/(TAU_I_S+VI_DT_S))

static uint8_t vi_inited = 0; /* EMA 是否已经初始化 */ ///* Has the EMA been initialized */
static float   v_bat_f   = 0.0f; /* EMA 电压 */  ///* EMA Voltage */
static float   i_f       = 0.0f; /* EMA 电流 */  ///* EMA Current */

/* 通用 EMA 步进函数（首次调用直接赋值） */  ///* General EMA step function (initial call assigns value directly) */
static inline float ema_step(float *state, uint8_t *inited, float x, float alpha){
    if(!*inited){
        *state = x;
        *inited = 1;
        return *state;
    }
    *state = *state + alpha * (x - *state);
    return *state;
}

 //Motor parameters


CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;

uint32_t TxMailbox;

uint8_t TxData[8];
uint8_t RxData[8];

// variables for the motor functions
double theta0, theta_ref, theta_diff, theta1, theta_now, prev_pos, pos_error, pos_now, error, theta_ref1, theta_ref2, ref;
double t0, t1, t_prev, t_now, error_now, error_prev, int_now, int_prev, time, time_now, tcurrent, current, error2;
double area;
float control;
double Ku;  // unstable gain constant
double Kp;  // proportional constant
double Ki; // integral constant
double Pu; //time
int16_t pos, speed_rpm, given_current, temperature, merror; // raw values from motor
float M_pos, M_rpm, M_cur, M_temp, M_error; // calculated final values in decimal as per cubemars

//motor function declarations
void buffer_append_int64(uint8_t *buffer, int64_t number, int64_t *index);
void buffer_append_int32(uint8_t *buffer, int32_t number, int32_t *index);
void buffer_append_int16(uint8_t *buffer, int16_t number, int16_t *index);
void comm_can_transmit_eid(uint32_t id, uint8_t *data, uint8_t len);
void comm_can_set_duty(uint8_t controller_id, float duty);
void comm_can_set_current(uint8_t controller_id, float current);
void comm_can_set_current_brake(uint8_t controller_id, float current);
void comm_can_set_rpm(uint8_t controller_id, float rpm);
void comm_can_set_pos(uint8_t controller_id, float pos);
void comm_can_set_origin(uint8_t controller_id, uint8_t set_origin_mode);
//void comm_can_set_pos_spd(uint8_t controller_id, double pos, double spd,double RPA);
void comm_can_set_pos_spd(uint8_t controller_id, float pos,int16_t spd, int16_t RPA );
// Receiving function --
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {

	HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &RxHeader, RxData); //MOTOR CAN DATA RECEIVE

	pos = (int16_t) (RxData[0] << 8 | RxData[1]);
	speed_rpm = (int16_t) (RxData[2] << 8 | RxData[3]);
	given_current = (int16_t) (RxData[4] << 8 | RxData[5]);
	temperature = RxData[6];
	merror= RxData[7];
	/*********************************************************/ // converted raw values to float to be understand by human
	M_pos = (float) (pos * 0.1f);
	M_rpm = (float) (speed_rpm * 10.0f);
	M_cur = (float) (given_current * 0.01f);
	M_temp = (float) (temperature);
	M_error= (float) (merror);
}
  // Load cell function started
#define DT_PIN GPIO_PIN_3 //gpio input
#define DT_PORT GPIOA
#define SCK_PIN GPIO_PIN_2 // gpio output
#define SCK_PORT GPIOA

#define DT2_PIN GPIO_PIN_3 //gpio input
#define DT2_PORT GPIOF
#define SCK2_PIN GPIO_PIN_5 // gpio output
#define SCK2_PORT GPIOF

#define DT3_PIN GPIO_PIN_4 //gpio input
#define DT3_PORT GPIOC
#define SCK3_PIN GPIO_PIN_5 // gpio output
#define SCK3_PORT GPIOC

#define DT4_PIN GPIO_PIN_8 //gpio input
#define DT4_PORT GPIOF
#define SCK4_PIN GPIO_PIN_9 // gpio output
#define SCK4_PORT GPIOF
/*********************************************************/ // load cell 1
//uint32_t tare = 8472397; // raw value
//float knownOriginal = 500000; // in milli gram
//float knownHX711 = 262782;
/********************************************************/

uint32_t tare = 7425040; // raw value 13435038
float knownOriginal = 500000; // in milli gram 500000
float knownHX711 = -70040;  //-70053
float weight;
float new_weight;

uint32_t tare2 = 8472397; // raw value 13435038
float knownOriginal2 = 500000; // in milli gram 500000
float known2HX711 = 262782;  //-70053
float weight2;
float new_weight2;

uint32_t tare3 = 7425040; // raw value 13435038
float knownOriginal3 = 500000; // in milli gram 500000
float known3HX711 = -70040;  //-70053
float weight3;
float new_weight3;

uint32_t tare4 = 8572397; // raw value 13435038
float knownOriginal4 = 500000; // in milli gram 500000
float known4HX711 = 262782;  //-70053
float weight4;
float new_weight4;
/*********************************************************************/
void microDelay(uint16_t delay)
{
__HAL_TIM_SET_COUNTER(&htim2, 0);
while (__HAL_TIM_GET_COUNTER(&htim2) < delay);
}

int32_t getHX711(void)  //load cell 1
{
uint32_t data = 0;
uint32_t startTime = HAL_GetTick();
while(HAL_GPIO_ReadPin(DT_PORT, DT_PIN) == GPIO_PIN_SET)
{
if(HAL_GetTick() - startTime > 200)
return 0;
}
for(int8_t len=0; len<24 ; len++)
{
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_SET);
microDelay(1);
data = data << 1;
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
microDelay(1);
if(HAL_GPIO_ReadPin(DT_PORT, DT_PIN) == GPIO_PIN_SET)
data ++;
}
data = data ^ 0x800000;
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_SET);
microDelay(1);
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
microDelay(1);
return data;
}

int32_t get2HX711(void) //load cell2
{
uint32_t data = 0;
uint32_t startTime = HAL_GetTick();
while(HAL_GPIO_ReadPin(DT2_PORT, DT2_PIN) == GPIO_PIN_SET)
{
if(HAL_GetTick() - startTime > 200)
return 0;
}
for(int8_t len=0; len<24 ; len++)
{
HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_SET);
microDelay(1);
data = data << 1;
HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_RESET);
microDelay(1);
if(HAL_GPIO_ReadPin(DT2_PORT, DT2_PIN) == GPIO_PIN_SET)
data ++;
}
data = data ^ 0x800000;
HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_SET);
microDelay(1);
HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_RESET);
microDelay(1);
return data;
}

/**********************************************************************/
int32_t get3HX711(void) // load cell3
{
uint32_t data = 0;
uint32_t startTime = HAL_GetTick();
while(HAL_GPIO_ReadPin(DT3_PORT, DT3_PIN) == GPIO_PIN_SET)
{
if(HAL_GetTick() - startTime > 200)
return 0;
}
for(int8_t len=0; len<24 ; len++)
{
HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_SET);
microDelay(1);
data = data << 1;
HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_RESET);
microDelay(1);
if(HAL_GPIO_ReadPin(DT3_PORT, DT3_PIN) == GPIO_PIN_SET)
data ++;
}
data = data ^ 0x800000;
HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_SET);
microDelay(1);
HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_RESET);
microDelay(1);
return data;
}
/**********************************************************************/

int32_t get4HX711(void) //loadcell4
{
uint32_t data = 0;
uint32_t startTime = HAL_GetTick();
while(HAL_GPIO_ReadPin(DT4_PORT, DT4_PIN) == GPIO_PIN_SET)
{
if(HAL_GetTick() - startTime > 200)
return 0;
}
for(int8_t len=0; len<24 ; len++)
{
HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_SET);
microDelay(1);
data = data << 1;
HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_RESET);
microDelay(1);
if(HAL_GPIO_ReadPin(DT4_PORT, DT4_PIN) == GPIO_PIN_SET)
data ++;
}
data = data ^ 0x800000;
HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_SET);
microDelay(1);
HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_RESET);
microDelay(1);
return data;
}
//
///*******************************************************************/
//
int weigh()
{
int32_t total = 0;
int32_t samples = 50;
int milligram;
float coefficient;
for(uint16_t i=0 ; i<samples ; i++)
{
total += getHX711();
}
int32_t average = (int32_t)(total / samples);
coefficient = knownOriginal / knownHX711;
milligram = (int)(average-tare)*coefficient;
return milligram;
}
/**********************************************/

int weigh2()
{
int32_t total = 0;
int32_t samples = 50;
int milligram;
float coefficient;
for(uint16_t i=0 ; i<samples ; i++)
{
total += get2HX711();
}
int32_t average = (int32_t)(total / samples);
coefficient = knownOriginal2 / known2HX711;
milligram = (int)(average-tare2)*coefficient;
return milligram;
}
/***********************************************/
int weigh3()
{
int32_t total = 0;
int32_t samples = 50;
int milligram;
float coefficient;
for(uint16_t i=0 ; i<samples ; i++)
{
total += get3HX711();
}
int32_t average = (int32_t)(total / samples);
coefficient = knownOriginal3 / known3HX711;
milligram = (int)(average-tare3)*coefficient;
return milligram;
}
/**********************************************/
int weigh4()
{
int32_t total = 0;
int32_t samples = 50;
int milligram;
float coefficient;
for(uint16_t i=0 ; i<samples ; i++)
{
total += get4HX711();
}
int32_t average = (int32_t)(total / samples);
coefficient = knownOriginal4 / known4HX711;
milligram = (int)(average-tare4)*coefficient;
return milligram;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM4_Init();
  MX_USART6_UART_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  MX_CAN2_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */

  /* 启动 TIM4 CH1 PWM，用于 LCD 背光等用途 */   ///* Start TIM4 CH1 PWM, used for LCD backlight and other purposes */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

  /* 调整 UART6 中断优先级 */  ///* Adjust UART6 interrupt priority */
  HAL_NVIC_SetPriority(USART6_IRQn, 15, 0);
  HAL_NVIC_EnableIRQ(USART6_IRQn);

  /* LCD 初始化与背光设置 */  ///* LCD Initialization and Backlight Settings */
  ST7789_SetBacklight(1000);   /* 最大占空比 */   ///* Maximum duty cycle */
  ST7789_Init();

  /* ACS712 电流传感器初始化 */   ///* ACS712 Current Sensor Initialization */
  ACS712_Init();

  /* 初始 UI：文本界面 */   ///* Initial UI: Text Interface */
  UI_DrawStatic();

  /* SoC 参数初始化 */   ///* SoC parameter initialization */
  SOC_DefaultParams(&g_soc_params);

  /* VI 去尖峰缓存（3 点中值滤波用到的历史值） */  ///* VI Remove peak cache (historical values used for 3-point median filtering) */
  static float v_buf2=0.0f, v_buf1=0.0f;
  static float i_buf2=0.0f, i_buf1=0.0f;

  /* 一次性读取，用于 SoC 初始化的起始点 */  ///* One-time read, used as the starting point for SoC initialization */
  float i0 = ACS712_ReadCurrent_A();
  float v_bat0 = Read_Voltage_PA6();
  SOC_DefaultParams(&g_soc_params);
  SOC_Init(&g_soc_state, &g_soc_params, v_bat0, i0, HAL_GetTick());

  /* 启动 UART6 接收中断（单字节模式） */   ///* Enable UART6 receive interrupt (single-byte mode) */
  HAL_UART_Receive_IT(&huart6, &jw01_rx_byte, 1);

  uint32_t last_frame = HAL_GetTick(); /* 用于帧率控制 */   ///* Used for frame rate control */

/*Motor CAN init*/
HAL_CAN_Start(&hcan2);
HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);

  /*IMU functions*/

icm20948_init(0x68<<1);
icm20948_init(0x69<<1);

// load cell function
HAL_TIM_Base_Start(&htim2);
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_SET);
HAL_Delay(10);
HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
HAL_Delay(10);

HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_SET);
HAL_Delay(10);
HAL_GPIO_WritePin(SCK2_PORT, SCK2_PIN, GPIO_PIN_RESET);
HAL_Delay(10);

 HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_SET);
 HAL_Delay(10);
 HAL_GPIO_WritePin(SCK3_PORT, SCK3_PIN, GPIO_PIN_RESET);
 HAL_Delay(10);

  HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_SET);
  HAL_Delay(10);
  HAL_GPIO_WritePin(SCK4_PORT, SCK4_PIN, GPIO_PIN_RESET);
  HAL_Delay(10);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* ======================================================
     * 1. 串口环形缓冲处理：从 ring buffer 取字节交给 JW01 状态机  // Number 1. Serial port ring buffer processing: take bytes from the ring buffer and pass them to the JW01 state machine
     * ====================================================== */
    uint8_t b;
    while (jw01_ringbuf_get(&b)) {
        JW01_ProcessByte(b);
    }

    /* ======================================================
     * 2. 采样电流、电压 → 中值 3 点去尖峰 → EMA 低通滤波  //* 2. Sample current and voltage → median of 3 points to remove spikes → EMA low-pass filtering
     * ====================================================== */
    float i_raw     = ACS712_ReadCurrent_A(); /* 原始电流 */  ///* Original Current */
    float v_bat_raw = Read_Voltage_PA6();     /* 原始电压 */ ///* Original voltage */

    /* 三点中值滤波：对突发尖峰的抑制 */ ///* Three-point median filtering: Suppression of sudden spikes */
    float v_bat_med = median3(v_bat_raw, v_buf1, v_buf2);
    float i_med     = median3(i_raw,     i_buf1, i_buf2);

    /* 更新历史缓冲，最新值放 v_buf1/i_buf1 */ ///* Update the historical buffer, place the latest value in v_buf1/i_buf1 */
    v_buf2 = v_buf1; v_buf1 = v_bat_raw;
    i_buf2 = i_buf1; i_buf1 = i_raw;

    /* EMA 低通滤波，与 UI 帧率耦合，增强观感稳定性 */ // /* EMA low-pass filter, coupled with UI frame rate, enhances visual stability */
    float v_bat = ema_step(&v_bat_f, &vi_inited, v_bat_med, ALPHA_V);
    float i     = ema_step(&i_f,     &vi_inited, i_med,     ALPHA_I);

    /* ======================================================
     * 3. NTC 温度采样 + EMA + 量化 ///*   //NTC Temperature Sampling EMA Quantization ///*
     * ====================================================== */
    float t1_m = Read_Temp_ByChannel(ADC_CHANNEL_10);
    float t2_m = Read_Temp_ByChannel(ADC_CHANNEL_11);
    float t3_m = Read_Temp_ByChannel(ADC_CHANNEL_12);

    float t1_s = ema_update_seed(&t1_f, &t1_inited, t1_m); (void)t1_s;
    float t2_s = ema_update_seed(&t2_f, &t2_inited, t2_m); (void)t2_s;
    float t3_s = ema_update_seed(&t3_f, &t3_inited, t3_m); (void)t3_s;

    /* 量化到 0.5℃ 步进，减少抖动 */ ///* Quantize to 0.5℃ steps to reduce jitter */ ///* Quantize to 0.5℃ steps to reduce jitter */
    float t1_q = round_step(t1_f, TEMP_STEP_C);
    float t2_q = round_step(t2_f, TEMP_STEP_C);
    float t3_q = round_step(t3_f, TEMP_STEP_C);

    int t1 = (int)lroundf(t1_q);
    int t2 = (int)lroundf(t2_q);
    int t3 = (int)lroundf(t3_q);

    /* 显示用的平均温度（当前没有直接显示） */ ///* Average temperature for display (not currently displayed directly) */
    float t_disp = round_step((t1_f + t2_f + t3_f) / 3.0f, TEMP_STEP_C); (void)t_disp;





   /* ======================================================
     * 4. SoC 更新  // 4. SoC Update
     * ====================================================== */
    SOC_Update(&g_soc_state, &g_soc_params, v_bat, i, HAL_GetTick());
    int soc_pct = (int)(SOC_GetPercent(&g_soc_state) + 0.5f);

    /* ======================================================
     * 5. UI 渲染（根据 g_ui_mode 分三种界面）  //* 5. UI rendering (three types of interfaces based on g_ui_mode)
     * ====================================================== */
    if (g_ui_mode == UI_MAIN) {
        /* 文字主界面 */  ///* Main text interface */
        if (g_full_redraw) {
            UI_DrawStatic();
            g_full_redraw = 0;
        }

        /* 板载 LED 闪烁，指示程序运行 */  ///* On-board LED blinks to indicate program operation */
//        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
//        HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

        /* 所有文本采用 PrintLineIfChanged 避免刷新闪烁 */  ///* Use PrintLineIfChanged for all text to avoid screen flicker */
//        ST7789_PrintLineIfChanged(0, X0, Y_SOC, BLK_W, BLK_H2, COLOR_GREEN,   2,"SOC: %d %%", soc_pct);
//        ST7789_PrintLineIfChanged(1, X0, Y_V,   BLK_W, BLK_H2, COLOR_CYAN,    2,"V: %.2f V", v_bat);
//        ST7789_PrintLineIfChanged(3, X0, Y_I,   BLK_W, BLK_H2, COLOR_MAGENTA, 2,"I: %.1f A", i);
//        ST7789_PrintLineIfChanged(4, X0, Y_T,   BLK_W, BLK_H2, COLOR_RED,     2,"T: %d/%d/%d \xB0\x43", t1, t2, t3);


        ST7789_PrintLineIfChanged(0, X0, Y_SOC, BLK_W, BLK_H2, COLOR_GREEN,   2,"L_Knee: %.2f \xB0", M_pos);
        ST7789_PrintLineIfChanged(1, X0, Y_V,   BLK_W, BLK_H2, COLOR_CYAN,    2,"R_Knee: %.2f \xB0", v_bat);
        ST7789_PrintLineIfChanged(3, X0, Y_I,   BLK_W, BLK_H2, COLOR_MAGENTA, 2,"IMU: %.2f \xB0", Ax);
        ST7789_PrintLineIfChanged(4, X0, Y_T,   BLK_W, BLK_H2, COLOR_RED,     2,"Load: %.2f, %.2f, %.2f, %.2f ", new_weight, weight2, weight3, weight4);

//        if (g_co2_valid) {
//            ST7789_PrintLineIfChanged(5, X0, Y_CO2, BLK_W, BLK_H2, COLOR_YELLOW, 2,"CO2: %u ppm", (unsigned)g_co2_ppm);
//        } else {
//            ST7789_PrintLineIfChanged(5, X0, Y_CO2, BLK_W, BLK_H2, COLOR_YELLOW, 2,"CO2: --- ppm");
//        }
//        ST7789_PrintLineIfChanged(6, X0, 290, BLK_W, BLK_H1, COLOR_WHITE, 1,
//                                  "RX:%lu", (unsigned long)g_rx_cnt);

    } else if (g_ui_mode == UI_CHART) {
        /* 温度 + CO2 曲线界面 */  ///* Temperature CO2 Curve Interface */
        if (g_full_redraw) {
            UI_DrawChartStatic();
            g_full_redraw = 0;
            g_need_prime  = 1;
        }
        float co2 = g_co2_valid ? (float)g_co2_ppm : CO2_MIN_PPM;

        int16_t ny1 = (int16_t)y_from_temp(t1_q);
        int16_t ny2 = (int16_t)y_from_temp(t2_q);
        int16_t ny3 = (int16_t)y_from_temp(t3_q);
        int16_t nyc = (int16_t)y_from_co2(co2);

        if (g_need_prime) {
            Chart_PrimeSweep(ny1,ny2,ny3,nyc);
            g_need_prime = 0;
        } else {
            Chart_PushAndDrawSweep(ny1,ny2,ny3,nyc);
        }

    } else { /* UI_VICHART */
        /* V/I 曲线界面 */  ///* V/I curve interface */
        if (g_full_redraw) {
            UI_DrawVIChartStatic();
            g_full_redraw = 0;
            g_need_prime  = 1;
        }

        int16_t yv = (int16_t)y_from_v(v_bat);
        int16_t yi = (int16_t)y_from_i(i);

        if (g_need_prime) {
            VI_PrimeSweep(yv, yi);
            g_need_prime = 0;
        } else {
            VI_PushAndDrawSweep(yv, yi);
        }
    }

    /* ======================================================
     * 6. 保护逻辑状态机（电压 / 电流 / 温度 / CO2）  //* 6. Protect the logic state machine (voltage / current / temperature / CO2)
     * ====================================================== */

    /* 过压：只对充电方向有效，采用滞回 */  ///* Overvoltage: Only effective in the charging direction, using hysteresis */
    if (v_bat >= OVP_TRIP_V)            g_prot.chg_block = 1;
    else if (v_bat <= OVP_RESUME_V)     g_prot.chg_block = 0;

    /* 欠压：只对放电方向有效 */  ///* Undervoltage: only effective in the discharge direction */
    if (v_bat <= UVP_TRIP_V)            g_prot.dsg_block = 1;
    else if (v_bat >= UVP_RESUME_V)     g_prot.dsg_block = 0;

    /* 过流：双向，按电流绝对值判断 */  // /* Overcurrent: bidirectional, determined by the absolute value of the current */
    float ia = (i >= 0.0f) ? i : -i;
    if (ia >= OCP_TRIP_A)               g_prot.oc_block  = 1;
    else if (ia <= OCP_RESUME_A)        g_prot.oc_block  = 0;

    /* 当前是否视为充电/放电（用于方向性限制） */ ///* Whether currently considered charging/discharging (used for directional restriction) */
//    uint8_t charging    = (i < -I_DIR_DEADBAND);  /* 负电流 → 充电 */  ///* Negative current → Charging */
//    uint8_t discharging = (i >  I_DIR_DEADBAND);  /* 正电流 → 放电 */  // /* Positive current → Discharge */

    /* 温度极值用于温度保护 */  ///* Temperature extremes used for temperature protection */
    float t_max = fmaxf(fmaxf(t1_f, t2_f), t3_f);
    float t_min = fminf(fminf(t1_f, t2_f), t3_f);

    /* 充电高温：任一温度 >= 60℃ 触发；最高温 <= 50℃ 才恢复 */  ///* Charging high temperature: triggered when any temperature >= 60℃; will only recover when the highest temperature <= 50℃ */
    if (t_max >= T_CHG_TRIP_C)        g_prot.temp_chg_block = 1;
    else if (t_max <= T_CHG_RESUME_C) g_prot.temp_chg_block = 0;

    /* 放电低温：任一温度 <= -20℃ 触发；所有温度 >= -15℃ 才恢复 */  ///* Low temperature discharge: triggered when any temperature <= -20℃; only resumes when all temperatures >= -15℃ */
    if (t_min <= T_DSG_TRIP_C)         g_prot.temp_dsg_block = 1;
    else if (t_min >= T_DSG_RESUME_C)  g_prot.temp_dsg_block = 0;

    /* CO2：>=1000 触发；<=700 恢复（仅在有有效帧时更新） */  ///* CO2: >=1000 triggers; <=700 recovers (only updated when there is a valid frame) */
    if (g_co2_valid && g_co2_ppm >= CO2_TRIP_PPM)        g_prot.co2_block = 1;
    else if (g_co2_valid && g_co2_ppm <= CO2_RESUME_PPM) g_prot.co2_block = 0;

//    uint8_t allow = 1;
//
//    /* 优先级最高：CO2 或 过流，任何一个触发都禁止 */   ///* Highest priority: CO2 or overcurrent, triggering either one is prohibited */
//    if (g_prot.co2_block)                      allow = 0;
//    else if (g_prot.oc_block)                  allow = 0;
//
//    /* 温度方向性限制：只在对应方向时生效 */  ///* Temperature direction constraint: only effective in the corresponding direction */
//    else if (charging    && g_prot.temp_chg_block) allow = 0; /* 高温禁止充电 */  ///* Do not charge at high temperatures */
//    else if (discharging && g_prot.temp_dsg_block) allow = 0; /* 低温禁止放电 */  ///* Do not discharge at low temperatures */
//
//    /* 电压类限制（方向性） */  ///* Voltage-type Limitations (Directional) */
//    else if (charging    && g_prot.chg_block)      allow = 0; /* OVP 导致禁止充电 */  ///* OVP causes charging to be disabled */
//    else if (discharging && g_prot.dsg_block)      allow = 0; /* UVP 导致禁止放电 */  ///* UVP causes discharge prohibition */
//
//    /* 根据 allow 控制 MOS 开关 */  ///* Control MOS switch according to allow */
//    HAL_GPIO_WritePin(SWITCH_MOS_GPIO_Port, SWITCH_MOS_Pin,
//                      allow ? GPIO_PIN_SET : GPIO_PIN_RESET);
    /* 充/放电通道分开控制 */  ///* Separate control of charging and discharging channels */
    uint8_t allow_chg = 1;
    uint8_t allow_dsg = 1;

    /* 全局故障：两路都关掉 */ ///* Global fault: both circuits are off */
    if (g_prot.co2_block || g_prot.oc_block) {
        allow_chg = 0;
        allow_dsg = 0;
    } else {
        /* 只影响充电通道的故障：过压 + 充电高温 */  ///* Faults affecting only the charging path: overvoltage, charging high temperature */
        if (g_prot.chg_block || g_prot.temp_chg_block) {
            allow_chg = 0;
        }

        /* 只影响放电通道的故障：欠压 + 放电低温 */  ///* Faults affecting only the discharge channel: undervoltage   low discharge temperature */
        if (g_prot.dsg_block || g_prot.temp_dsg_block) {
            allow_dsg = 0;
        }
    }

    /* 根据 allow_chg / allow_dsg 控制两个 MOS */  ///* Control two MOS based on allow_chg / allow_dsg */

    /* 这里“PF11=充电，PB2=放电”来控制： */  ///* Here, "PF11 = charge, PB2 = discharge" is used to control: */

    GPIO_PinState chg_state = allow_chg ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState dsg_state = allow_dsg ? GPIO_PIN_SET : GPIO_PIN_RESET;

    /* PF11：充电 MOS */  ///* PF11: Charging MOS */
    HAL_GPIO_WritePin(SWITCH_DSG_GPIO_Port, SWITCH_DSG_Pin, chg_state);

    /* 原来 PB 上的 SWITCH_MOS：放电 MOS */  ///* The original SWITCH_MOS on the PB: discharge MOS */
    HAL_GPIO_WritePin(SWITCH_MOS_GPIO_Port, SWITCH_MOS_Pin, dsg_state);


    /* ======================================================
     * 6.5 告警显示：在屏幕上提示当前保护状态  //6.5 Alarm Display: Indicates the current protection status on the screen
     * ====================================================== */
    uint8_t any_fault =
        g_prot.chg_block      ||
        g_prot.dsg_block      ||
        g_prot.oc_block       ||
        g_prot.temp_chg_block ||
        g_prot.temp_dsg_block ||
        g_prot.co2_block;

    /* 文本主界面：用一行 ALM 文本显示告警原因 */  ///* Main text interface: Display alarm reasons in one line of ALM text */
    if (g_ui_mode == UI_MAIN) {
        char alm_buf[48];

        if (!any_fault) {
            /* 正常 */  ///* Normal */
            snprintf(alm_buf, sizeof(alm_buf), "ALM: OK");
            ST7789_PrintLineIfChanged(7, X0, Y_TITLE + BLK_H1, BLK_W, BLK_H1,
                                      COLOR_GREEN, 2, "%s", alm_buf);
        } else {
            /* 组合所有触发的保护标志 */  ///* Combine all triggered protection flags */
            strcpy(alm_buf, "ALM:");
            if (g_prot.chg_block)      strcat(alm_buf, " OVP");
            if (g_prot.dsg_block)      strcat(alm_buf, " UVP");
            if (g_prot.oc_block)       strcat(alm_buf, " OCP");
            if (g_prot.temp_chg_block) strcat(alm_buf, " T_CHG");
            if (g_prot.temp_dsg_block) strcat(alm_buf, " T_DSG");
            if (g_prot.co2_block)      strcat(alm_buf, " CO2");

            ST7789_PrintLineIfChanged(7, X0, Y_TITLE + BLK_H1, BLK_W, BLK_H1,
                                      COLOR_RED, 2, "%s", alm_buf);
        }
    } else {
        /* 曲线界面：在上边缘叠加一个红色 ALM 指示块 */  ///* 曲线界面：在上边缘叠加一个红色 ALM 指示块 */  ///* Curved interface: Overlay a red ALM indicator block on the top edge */
        if (any_fault) {
            /* 画一个红底告警条，不影响原有坐标轴 */  ///* Draw a red warning bar without affecting the original axes */
            ST7789_FillRect(80, 20, 80, 16, COLOR_BLACK);
            ST7789_DrawTextTransparent("ALM!", 80, 20, COLOR_RED, 2);
        } else {
            /* 清掉告警条 */  ///* Clear alert messages */
            ST7789_FillRect(80, 20, 80, 16, COLOR_BLACK);
        }
    }


    /* ======================================================
     * 7. 轮询式按键备份逻辑（防止 EXTI 丢中断）  //* 7. Polling-based key backup logic (to prevent EXTI from missing interrupts)
     * ====================================================== */
    static uint8_t last_btn = 0;
    uint8_t cur_btn = (uint8_t)HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin);
    if (cur_btn && !last_btn) {
        /* 检测到上升沿：切换 UI 模式 */  ///* Rising edge detected: switch UI mode */
        if (g_ui_mode == UI_MAIN)      g_ui_mode = UI_CHART;
        else if (g_ui_mode == UI_CHART) g_ui_mode = UI_VICHART;
        else                            g_ui_mode = UI_MAIN;

        g_full_redraw = 1;
        g_need_prime  = 1;
        primed_chart  = 0;
        primed_vi     = 0;
    }
    last_btn = cur_btn;

    /* ======================================================
     * 8. 帧率控制（大约 30fps）  //8. Frame rate control (approximately 30fps)
     *    使用 HAL_Delay 做粗略限速。若刷新过慢，则立即下一帧。  //Use HAL_Delay for rough speed limiting. If the refresh is too slow, go immediately to the next frame.
     * ====================================================== */
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_frame;
    if (elapsed < FRAME_MS) {
        HAL_Delay(FRAME_MS - elapsed);
        last_frame += FRAME_MS;
    } else {
        /* 若前面处理耗时过长，则重置时间基准 */   ///* If the previous processing takes too long, reset the time reference */
        last_frame = now;
    }

     weight = weigh(); // in milligram
     new_weight= weight/1000.0;
     weight2 = weigh2(); // in milligram
     new_weight2= weight2/1000.0;
     weight3 = weigh3(); // in milligram
     new_weight3= weight3/1000.0;
     weight4 = weigh4(); // in milligram
     new_weight4= weight4/1000.0;
     /* IMU*/
     ICM20948_Task();

     if (HAL_CAN_AddTxMessage(&hcan2, &TxHeader, TxData, &TxMailbox)
        	 	  	  				!= HAL_OK) {
        	 	  	  			//printf("CAN peripheral error!!\r\n");
        	 	  	  		}
        	 	  	  		if (HAL_CAN_AddTxMessage(&hcan2, &TxHeader, TxData, &TxMailbox)
        	 	  	  				== HAL_OK) {

        	 //	  	  		t_now = HAL_GetTick();
        	 //	  	  		time= ((t_now-t0)/1000);
        	 //	  	  		theta_ref = 90*sin(2*3.142*0.01*(time));
        	 ////	  	  		phase +=phase_step;
        	 ////	  	  		if (phase>3.14)
        	 ////	  	  		{
        	 ////	  	  			phase=0.0f;
        	 ////	  	  		}
        	 ////	  	  		time+=0.01f;
 //if (M_cur>= 1.0)
 //{
 //	M_cur=1.0;
 //}
        	 	  	  	//	comm_can_set_pos_spd(0x01, theta_ref, 8000, 3000);
        	 	  	  		comm_can_set_pos_spd(0x01, 20.0f, 8000, 3000);
        	 	  	  		HAL_Delay(1000);
        	 	  	  	    comm_can_set_pos_spd(0x01, 0.0f, 8000, 3000);
        	 	  	  		HAL_Delay(1000);

        	 	  	  		}

        	 	  	  		if (HAL_CAN_IsTxMessagePending(&hcan2, TxMailbox) == HAL_OK) { //Transmit buffer check function
        	 	  	  			//printf("Motor power off\r\n");

        	 	  	  		}
    	 //   printf("%.2f, %.2f, %.2f, %.2f, %.2f \r\n", new_weight, new_weight2, new_weight3, new_weight4, M_pos);
    	//  printf("0x68 Accel: %.2f %.2f %.2f | Gyro: %.3f %.3f %.3f | Roll/Pitch: %.2f %.2f\r\n", Ax, Ay, Az, Gx, Gy, Gz, P * 57.2958f, Q * 57.2958f);
    	//  printf("0x69 Accel: %.2f %.2f %.2f | Gyro: %.3f %.3f %.3f | Roll/Pitch: %.2f %.2f\r\n", Ax1, Ay1, Az1, Gx1, Gy1, Gz1, P1 * 57.2958f, Q1 * 57.2958f);


  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */
  /* 如有特殊 ADC 配置（比如校准）可在这里添加 */
  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */
  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 9;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 9;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_2TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */
  // CAN filter configuration
   	CAN_FilterTypeDef canfilterconfig;

   	canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
   	canfilterconfig.FilterBank = 12;
   	canfilterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
   	canfilterconfig.FilterIdHigh = 0;
   	canfilterconfig.FilterIdLow = 0x0000;
   	canfilterconfig.FilterMaskIdHigh = 0;
   	canfilterconfig.FilterMaskIdLow = 0x0000;
   	canfilterconfig.FilterMode = CAN_FILTERMODE_IDMASK;
   	canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
   	canfilterconfig.SlaveStartFilterBank = 14;

   	HAL_CAN_ConfigFilter(&hcan2, &canfilterconfig);
  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00808CD2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00808CD2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */
  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */
  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_1LINE;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */
  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */
  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 8;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */
  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */
  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */
  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT|UART_ADVFEATURE_DMADISABLEONERROR_INIT;
  huart6.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
  huart6.AdvancedInit.DMADisableonRxError = UART_ADVFEATURE_DMA_DISABLEONRXERROR;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */
  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */
  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */
  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */
  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_5|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DC_Pin|RST_Pin|SWITCH_MOS_Pin|LD3_Pin
                          |LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SWITCH_DSG_GPIO_Port, SWITCH_DSG_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PF3 PF8 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PF5 PF9 SWITCH_DSG_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_9|SWITCH_DSG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : CS_Pin */
  GPIO_InitStruct.Pin = CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PC4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PC5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : DC_Pin */
  GPIO_InitStruct.Pin = DC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(DC_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RST_Pin SWITCH_MOS_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = RST_Pin|SWITCH_MOS_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : STLK_RX_Pin STLK_TX_Pin */
  GPIO_InitStruct.Pin = STLK_RX_Pin|STLK_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* 将 PA7 配为模拟输入，避免浮空带来干扰 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//// Pre-built motor functions
//void buffer_append_int64(uint8_t *buffer, int64_t number, int64_t *index) {
//	buffer[(*index)++] = number >> 56;
//	buffer[(*index)++] = number >> 48;
//	buffer[(*index)++] = number >> 40;
//	buffer[(*index)++] = number >> 31;
//	buffer[(*index)++] = number >> 24;
//	buffer[(*index)++] = number >> 16;
//	buffer[(*index)++] = number >> 8;
//	buffer[(*index)++] = number;
//}
void buffer_append_int32(uint8_t *buffer, int32_t number, int32_t *index) {
	buffer[(*index)++] = number >> 24;
	buffer[(*index)++] = number >> 16;
	buffer[(*index)++] = number >> 8;
	buffer[(*index)++] = number;
}
void buffer_append_int16(uint8_t *buffer, int16_t number, int16_t *index) {
	buffer[(*index)++] = number >> 8;
	buffer[(*index)++] = number;
}

void comm_can_transmit_eid(uint32_t id, uint8_t *data, uint8_t len) {
	uint8_t i = 0;
	if (len > 8) {
		len = 8;
	}
	TxHeader.StdId = 0;
	TxHeader.IDE = CAN_ID_EXT;
	TxHeader.ExtId = id;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.DLC = len;
	for (i = 0; i < len; i++)
		TxData[i] = data[i];

	HAL_CAN_AddTxMessage(&hcan2, &TxHeader, TxData, &TxMailbox);

}

void comm_can_set_origin(uint8_t controller_id, uint8_t set_origin_mode) {
	int8_t send_index = 1;
	//uint8_t buffer[4];
	uint8_t buffer;
	buffer=set_origin_mode;
	comm_can_transmit_eid(
			controller_id | ((uint32_t) CAN_PACKET_SET_ORIGIN_HERE << 8),
			&buffer, send_index);
}

void comm_can_set_duty(uint8_t controller_id, float duty) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t) (duty * 100000.0), &send_index);
	comm_can_transmit_eid(controller_id | ((uint32_t) CAN_PACKET_SET_DUTY << 8),
			buffer, send_index);
}

void comm_can_set_current(uint8_t controller_id, float current) {

	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t) (current * 1000.0), &send_index);
	comm_can_transmit_eid(
			controller_id | ((uint32_t) CAN_PACKET_SET_CURRENT << 8), buffer,
			send_index);
}

void comm_can_set_current_brake(uint8_t controller_id, float current) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t) (current * 1000.0), &send_index);
	comm_can_transmit_eid(
			controller_id | ((uint32_t) CAN_PACKET_SET_CURRENT_BRAKE << 8),
			buffer, send_index);
}

void comm_can_set_rpm(uint8_t controller_id, float rpm) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t) rpm, &send_index);
	comm_can_transmit_eid(controller_id | ((uint32_t) CAN_PACKET_SET_RPM << 8), // id and which mode
	buffer, send_index);
}

void comm_can_set_pos(uint8_t controller_id, float pos) {
	int32_t send_index = 0;
	uint8_t buffer[4];
	buffer_append_int32(buffer, (int32_t) (pos * 10000.0), &send_index);
	comm_can_transmit_eid(controller_id | ((uint32_t) CAN_PACKET_SET_POS << 8),
			buffer, send_index);
}

//void comm_can_set_pos_spd(uint8_t controller_id, double pos, double spd,
//		double RPA) {
//	int64_t send_index = 0;
//	uint8_t buffer[8];
//	int32_t position = (int32_t) (pos * 10000.0);
//	int64_t data = (int64_t) (((int64_t) position << 32)
//			| (uint32_t) (spd * 0.1) << 16 | (int16_t) RPA);
//	buffer_append_int64(buffer, data, &send_index);
//	comm_can_transmit_eid(
//			controller_id | ((uint32_t) CAN_PACKET_SET_POS_SPD << 8), buffer,
//			send_index);
//
//
//}

void comm_can_set_pos_spd(uint8_t controller_id, float pos,int16_t spd, int16_t RPA ){
int32_t send_index = 0;
int16_t send_index1 = 4;
uint8_t buffer[8];
buffer_append_int32(buffer, (int32_t)(pos * 10000.0), &send_index);
buffer_append_int16(buffer,spd/10.0, & send_index1);
buffer_append_int16(buffer,RPA/10.0, & send_index1);
comm_can_transmit_eid(controller_id |
((uint32_t)CAN_PACKET_SET_POS_SPD << 8), buffer, send_index1);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
