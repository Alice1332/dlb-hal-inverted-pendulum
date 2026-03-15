#include "app_core.h"
#include "pid.h"
#include "OLED.h"

#include <stdio.h>
#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart1;

#define ANGLE_ADC_MIN           500U
#define ANGLE_ADC_MAX           3600U
#define ANGLE_MECH_RANGE_DEG    100.0f
#define CENTER_ANGLE            2010U
#define DEG_PER_ADC             (ANGLE_MECH_RANGE_DEG / (float)(ANGLE_ADC_MAX - ANGLE_ADC_MIN))
#define ADC_PER_DEG             (1.0f / DEG_PER_ADC)

#define BALANCE_RANGE_ADC       ((uint16_t)(20.0f * ADC_PER_DEG + 0.5f))
#define FALL_RANGE_ADC          ((uint16_t)(24.0f * ADC_PER_DEG + 0.5f))

#define ENCODER_CPR_DEFAULT     1040
#define ENCODER_CPR_EFFECTIVE   ENCODER_CPR_DEFAULT
#define LOCATION_STEP           ((ENCODER_CPR_EFFECTIVE * 4) / 10)
#define LOCATION_LIMIT          (ENCODER_CPR_EFFECTIVE * 4)

#define START_PWM               55
#define START_TIME              130
#define ANGLE_SAMPLE_AVG        6
#define ANGLE_SPIKE_LIMIT_ADC   180
#define ANGLE_LPF_SHIFT         1
#define CENTER_STEP_ADC         40U

#define MOTOR_DIR_SIGN          (+1)
#define MOTOR_PWM_LIMIT         95
#define ENCODER_DIR_SIGN        (+1)

#define OLED_REFRESH_MS         40U

#define IN_ADC_WINDOW(v, c, r)  ((v) > ((c) - (r)) && (v) < ((c) + (r)))

/*
 * 电机方向引脚映射：
 * 1: 兼容原标准库硬件（PB12/PB13）
 * 0: 使用 CubeMX 当前配置（AIN1/AIN2）
 */
#define MOTOR_PINMAP_LEGACY     1

#if MOTOR_PINMAP_LEGACY
#define MOTOR_IN1_GPIO_Port     GPIOB
#define MOTOR_IN1_Pin           GPIO_PIN_12
#define MOTOR_IN2_GPIO_Port     GPIOB
#define MOTOR_IN2_Pin           GPIO_PIN_13
#else
#define MOTOR_IN1_GPIO_Port     AIN1_GPIO_Port
#define MOTOR_IN1_Pin           AIN1_Pin
#define MOTOR_IN2_GPIO_Port     AIN2_GPIO_Port
#define MOTOR_IN2_Pin           AIN2_Pin
#endif

/*
 * 运行状态定义：
 * 0    : 停止/空闲
 * 1    : 观察摆动并等待触发
 * 21~24: 自动启摆流程 A
 * 31~34: 自动启摆流程 B
 * 4    : 进入平衡控制
 */
static volatile uint8_t g_run_state;
static volatile uint16_t g_angle;
static volatile int16_t g_speed;
static volatile int16_t g_location;
static volatile uint16_t g_center_angle = CENTER_ANGLE;

static volatile uint8_t g_key_num;
static volatile uint8_t g_last_key;

static volatile uint8_t g_send_pending;
static volatile int16_t g_send_location;
static volatile uint16_t g_send_angle;

static uint8_t g_uart_rx_byte;
static uint32_t g_oled_tick;

static PID_t AnglePID = {
    .Target = CENTER_ANGLE,
    .Kp = 0.45f,
    .Ki = 0.00f,
    .Kd = 1.20f,
    .OutMax = 100.0f,
    .OutMin = -100.0f,
};

static PID_t LocationPID = {
    .Target = 0.0f,
    .Kp = 0.00f,
    .Ki = 0.00f,
    .Kd = 0.00f,
    .OutMax = 100.0f,
    .OutMin = -100.0f,
};

static void Process_Command(uint8_t cmd);
static uint16_t ADC_ReadChannel(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t sample_time);
static uint16_t AD_GetValue(void);
static uint16_t AD_GetAverage(uint8_t times);
static int16_t Encoder_Get(void);
static void Motor_SetPWM(int8_t pwm);
static uint8_t Key_GetState(void);
static uint8_t Key_GetNum(void);
static void Key_Tick(void);
static void Send_Protocol_Data(int loc, int ang);
static void UI_Update(void);

void App_Core_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 方向引脚按原项目映射重新初始化，避免“只单向转”。 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = MOTOR_IN1_Pin | MOTOR_IN2_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MOTOR_IN1_GPIO_Port, &gpio);
    HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);

    /* 先开启电机 PWM 输出。 */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 启动编码器反馈，并清零初始增量。 */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    /* 校准用于角度采样的 ADC。 */
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADCEx_Calibration_Start(&hadc2);

    /* TIM1 提供固定频率控制中断。 */
    HAL_TIM_Base_Start_IT(&htim1);

    /* 打开串口 1 字节中断接收。 */
    HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1);

    /* 初始化显示，启动后即可看到运行参数。 */
    OLED_Init();
    OLED_Clear();
    OLED_Update();

    Motor_SetPWM(0);
}

void App_Core_Loop(void)
{
    /* 读取由 Key_Tick() 产生的消抖按键事件。 */
    uint8_t key = Key_GetNum();
    if (key != 0U)
    {
        g_last_key = key;
        Process_Command(key);
    }

    /* 遥测发送放在主循环，避免中断内耗时。 */
    if (g_send_pending)
    {
        int16_t loc;
        uint16_t ang;

        __disable_irq();
        loc = g_send_location;
        ang = g_send_angle;
        g_send_pending = 0U;
        __enable_irq();

        Send_Protocol_Data(loc, ang);
    }

    UI_Update();
}

void App_Core_OnTimElapsed(TIM_HandleTypeDef *htim)
{
    static uint16_t count0;
    static uint16_t count1;
    static uint16_t count2;
    static uint16_t count_time;
    static uint16_t angle0;
    static uint16_t angle1;
    static uint16_t angle2;
    static uint16_t send_divisor;
    static int32_t angle_lpf_q8 = -1;

    uint16_t angle_raw;
    int32_t angle_est;
    int32_t diff;

    if (htim->Instance != TIM1)
    {
        return;
    }

    /* 按键扫描基于时间片，保证消抖稳定。 */
    Key_Tick();

    /* 角度处理链：采样 -> 毛刺限制 -> 低通滤波。 */
    angle_raw = AD_GetAverage(ANGLE_SAMPLE_AVG);

    if (angle_lpf_q8 < 0)
    {
        angle_lpf_q8 = ((int32_t)angle_raw) << 8;
    }
    else
    {
        angle_est = angle_lpf_q8 >> 8;
        diff = (int32_t)angle_raw - angle_est;

        if (diff > ANGLE_SPIKE_LIMIT_ADC)
        {
            angle_raw = (uint16_t)(angle_est + ANGLE_SPIKE_LIMIT_ADC);
        }
        else if (diff < -ANGLE_SPIKE_LIMIT_ADC)
        {
            angle_raw = (uint16_t)(angle_est - ANGLE_SPIKE_LIMIT_ADC);
        }

        angle_lpf_q8 += ((((int32_t)angle_raw) << 8) - angle_lpf_q8) >> ANGLE_LPF_SHIFT;
    }

    g_angle = (uint16_t)(angle_lpf_q8 >> 8);
    g_speed = Encoder_Get();
    g_location += g_speed;

    /* 从控制节拍降采样后再发送遥测。 */
    send_divisor++;
    if (send_divisor >= 50U)
    {
        send_divisor = 0U;
        g_send_location = g_location;
        g_send_angle = g_angle;
        g_send_pending = 1U;
    }

    /* 主状态机：停止、自动启摆、平衡控制。 */
    if (g_run_state == 0U)
    {
        Motor_SetPWM(0);
    }
    else if (g_run_state == 1U)
    {
        count0++;
        if (count0 >= 20U)
        {
            count0 = 0U;
            angle2 = angle1;
            angle1 = angle0;
            angle0 = g_angle;

            if (angle0 > g_center_angle + FALL_RANGE_ADC &&
                angle1 > g_center_angle + FALL_RANGE_ADC &&
                angle2 > g_center_angle + FALL_RANGE_ADC &&
                angle1 < angle0 &&
                angle1 < angle2)
            {
                g_run_state = 21U;
            }

            if (angle0 < g_center_angle - FALL_RANGE_ADC &&
                angle1 < g_center_angle - FALL_RANGE_ADC &&
                angle2 < g_center_angle - FALL_RANGE_ADC &&
                angle1 > angle0 &&
                angle1 > angle2)
            {
                g_run_state = 31U;
            }

            if (IN_ADC_WINDOW(angle0, g_center_angle, BALANCE_RANGE_ADC) &&
                IN_ADC_WINDOW(angle1, g_center_angle, BALANCE_RANGE_ADC))
            {
                /* 进入平衡前按当前穿越点微调中位，降低硬件偏差影响。 */
                g_center_angle = (uint16_t)(((uint32_t)angle0 + (uint32_t)angle1) / 2U);
                g_location = 0;
                AnglePID.ErrorInt = 0.0f;
                LocationPID.ErrorInt = 0.0f;
                AnglePID.Target = g_center_angle;
                g_run_state = 4U;
            }
        }
    }
    else if (g_run_state == 21U)
    {
        Motor_SetPWM(START_PWM);
        count_time = START_TIME;
        g_run_state = 22U;
    }
    else if (g_run_state == 22U)
    {
        count_time--;
        if (count_time == 0U) { g_run_state = 23U; }
    }
    else if (g_run_state == 23U)
    {
        Motor_SetPWM(-START_PWM);
        count_time = START_TIME;
        g_run_state = 24U;
    }
    else if (g_run_state == 24U)
    {
        count_time--;
        if (count_time == 0U)
        {
            Motor_SetPWM(0);
            g_run_state = 1U;
        }
    }
    else if (g_run_state == 31U)
    {
        Motor_SetPWM(-START_PWM);
        count_time = START_TIME;
        g_run_state = 32U;
    }
    else if (g_run_state == 32U)
    {
        count_time--;
        if (count_time == 0U) { g_run_state = 33U; }
    }
    else if (g_run_state == 33U)
    {
        Motor_SetPWM(START_PWM);
        count_time = START_TIME;
        g_run_state = 34U;
    }
    else if (g_run_state == 34U)
    {
        count_time--;
        if (count_time == 0U)
        {
            Motor_SetPWM(0);
            g_run_state = 1U;
        }
    }
    else if (g_run_state == 4U)
    {
        /* 倾角超出安全范围时退出平衡。 */
        if (!IN_ADC_WINDOW(g_angle, g_center_angle, FALL_RANGE_ADC))
        {
            g_run_state = 0U;
        }

        /* 快内环：姿态角稳定。 */
        count1++;
        if (count1 >= 3U)
        {
            count1 = 0U;
            AnglePID.Actual = g_angle;
            PID_Update(&AnglePID);
            Motor_SetPWM((int8_t)AnglePID.Out);
        }

        /* 慢外环：位置回正并修正角度目标。 */
        count2++;
        if (count2 >= 50U)
        {
            count2 = 0U;
            LocationPID.Actual = g_location;
            PID_Update(&LocationPID);
            AnglePID.Target = g_center_angle - LocationPID.Out;
        }
    }
}

void App_Core_OnUartRx(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        /* 处理单字节命令并重新挂载接收中断。 */
        Process_Command(g_uart_rx_byte);
        HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1);
    }
}

void App_Core_OnUartError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        /* 错误恢复：立即重新开启单字节接收。 */
        HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1);
    }
}

static void Process_Command(uint8_t cmd)
{
    /* 同时支持按键数字命令和串口 ASCII 命令。 */
    if (cmd == 1U || cmd == 'S')
    {
        if (g_run_state == 0U)
        {
            AnglePID.Target = g_center_angle;
            g_run_state = 21U;
        }
        else
        {
            g_run_state = 0U;
        }
    }
    else if (cmd == 2U || cmd == 'R')
    {
        if (LocationPID.Kp == 0.0f && LocationPID.Kd == 0.0f)
        {
            /* 位置环关闭时：键2用于抬高中位。 */
            if (g_center_angle + CENTER_STEP_ADC < ANGLE_ADC_MAX)
            {
                g_center_angle += CENTER_STEP_ADC;
            }
            else
            {
                g_center_angle = ANGLE_ADC_MAX;
            }
            AnglePID.Target = g_center_angle;
        }
        else
        {
            LocationPID.Target += LOCATION_STEP;
            if (LocationPID.Target > LOCATION_LIMIT)
            {
                LocationPID.Target = LOCATION_LIMIT;
            }
        }
    }
    else if (cmd == 3U || cmd == 'L')
    {
        if (LocationPID.Kp == 0.0f && LocationPID.Kd == 0.0f)
        {
            /* 位置环关闭时：键3用于降低中位。 */
            if (g_center_angle > ANGLE_ADC_MIN + CENTER_STEP_ADC)
            {
                g_center_angle -= CENTER_STEP_ADC;
            }
            else
            {
                g_center_angle = ANGLE_ADC_MIN;
            }
            AnglePID.Target = g_center_angle;
        }
        else
        {
            LocationPID.Target -= LOCATION_STEP;
            if (LocationPID.Target < -LOCATION_LIMIT)
            {
                LocationPID.Target = -LOCATION_LIMIT;
            }
        }
    }
    else if (cmd == 4U || cmd == 'C')
    {
        /* 手动校中位：扶正摆杆后按键4或发'C'。 */
        g_center_angle = g_angle;
        AnglePID.Target = g_center_angle;
    }
}

static uint16_t ADC_ReadChannel(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t sample_time)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = sample_time;
    if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    /* 单次转换模式，采样时序更可控。 */
    if (HAL_ADC_Start(hadc) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_ADC_PollForConversion(hadc, 5) != HAL_OK)
    {
        Error_Handler();
    }

    {
        uint16_t value = (uint16_t)HAL_ADC_GetValue(hadc);
        (void)HAL_ADC_Stop(hadc);
        return value;
    }
}

static uint16_t AD_GetValue(void)
{
    return ADC_ReadChannel(&hadc1, ADC_CHANNEL_8, ADC_SAMPLETIME_239CYCLES_5);
}

static uint16_t AD_GetAverage(uint8_t times)
{
    uint32_t sum = 0;
    uint16_t min_value = 0xFFFFU;
    uint16_t max_value = 0U;
    uint16_t value;
    uint8_t i;

    if (times == 0U)
    {
        return AD_GetValue();
    }

    for (i = 0; i < times; i++)
    {
        value = AD_GetValue();
        sum += value;
        if (value < min_value) { min_value = value; }
        if (value > max_value) { max_value = value; }
    }

    /* 去掉一个最大值和一个最小值，抑制脉冲噪声。 */
    if (times > 2U)
    {
        sum = sum - min_value - max_value;
        return (uint16_t)(sum / (times - 2U));
    }

    return (uint16_t)(sum / times);
}

static int16_t Encoder_Get(void)
{
    /* 读取上一个控制周期以来的增量位移。 */
    int16_t temp = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    return (int16_t)(ENCODER_DIR_SIGN * temp);
}

static void Motor_SetPWM(int8_t pwm)
{
    int16_t pwm_limited = (int16_t)pwm * MOTOR_DIR_SIGN;

    /* 输出限幅，保护驱动并简化调参。 */
    if (pwm_limited > MOTOR_PWM_LIMIT) { pwm_limited = MOTOR_PWM_LIMIT; }
    if (pwm_limited < -MOTOR_PWM_LIMIT) { pwm_limited = -MOTOR_PWM_LIMIT; }

    if (pwm_limited >= 0)
    {
        HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint16_t)pwm_limited);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint16_t)(-pwm_limited));
    }
}

static uint8_t Key_GetState(void)
{
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET) { return 1U; }
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET) { return 2U; }
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) == GPIO_PIN_RESET) { return 3U; }
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET) { return 4U; }
    return 0U;
}

static uint8_t Key_GetNum(void)
{
    uint8_t temp = g_key_num;
    g_key_num = 0U;
    return temp;
}

static void Key_Tick(void)
{
    static uint8_t count;
    static uint8_t curr_state;
    static uint8_t prev_state;

    /* 每 20 次节拍扫描一次，按键释放沿产生事件。 */
    count++;
    if (count >= 20U)
    {
        count = 0U;
        prev_state = curr_state;
        curr_state = Key_GetState();

        if (curr_state == 0U && prev_state != 0U)
        {
            g_key_num = prev_state;
        }
    }
}

static void Send_Protocol_Data(int loc, int ang)
{
    char payload[48];
    char packet[80];
    uint8_t checksum = 0;
    int payload_len;
    int i;
    int packet_len;

    /* 数据包格式：$DAT,<loc>,<ang>*<xor>\\n */
    payload_len = snprintf(payload, sizeof(payload), "DAT,%d,%d", loc, ang);
    if (payload_len <= 0)
    {
        return;
    }

    for (i = 0; i < payload_len; i++)
    {
        checksum ^= (uint8_t)payload[i];
    }

    packet_len = snprintf(packet, sizeof(packet), "$%s*%02X\n", payload, checksum);
    if (packet_len > 0)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)packet, (uint16_t)packet_len, 20);
    }
}

static void UI_Update(void)
{
    uint32_t now = HAL_GetTick();
    /* OLED 刷新限频，减少总线占用。 */
    if ((now - g_oled_tick) < OLED_REFRESH_MS)
    {
        return;
    }

    g_oled_tick = now;

    OLED_Printf(0, 0, OLED_6X8, "RS:%02u", (unsigned)g_run_state);
    OLED_Printf(0, 12, OLED_6X8, "A:%04u", (unsigned)g_angle);
    OLED_Printf(0, 24, OLED_6X8, "S:%+05d", (int)g_speed);
    OLED_Printf(0, 36, OLED_6X8, "L:%+05d", (int)g_location);

    OLED_Printf(64, 0, OLED_6X8, "TP:%+05d", (int)LocationPID.Target);
    OLED_Printf(64, 12, OLED_6X8, "AP:%+05d", (int)AnglePID.Target);
    OLED_Printf(64, 24, OLED_6X8, "PO:%+05d", (int)AnglePID.Out);
    OLED_Printf(64, 36, OLED_6X8, "CP:%04u", (unsigned)g_center_angle);
    OLED_Printf(64, 48, OLED_6X8, "K:%u", (unsigned)g_last_key);

    OLED_Update();
}
