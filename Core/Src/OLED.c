#include "main.h"
#include "OLED.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define OLED_WIDTH           128U
#define OLED_HEIGHT          64U
#define OLED_PAGE_COUNT      (OLED_HEIGHT / 8U)
#define OLED_I2C_ADDR_WRITE  0x78U

#define OLED_SCL_PORT        GPIOB
#define OLED_SCL_PIN         GPIO_PIN_8
#define OLED_SDA_PORT        GPIOB
#define OLED_SDA_PIN         GPIO_PIN_9

static uint8_t g_oled_buffer[OLED_PAGE_COUNT][OLED_WIDTH];
/* 显存组织：8 页 * 128 列，每页对应垂直 8 个像素。 */

static void OLED_GPIO_Init(void);
static void OLED_I2C_Start(void);
static void OLED_I2C_Stop(void);
static void OLED_I2C_SendByte(uint8_t byte);
static void OLED_WriteCommand(uint8_t command);
static void OLED_WriteData(const uint8_t *data, uint8_t count);
static void OLED_SetCursor(uint8_t page, uint8_t x);
static void OLED_SetPointRaw(int16_t x, int16_t y, uint8_t value);
static void OLED_DrawHLine(int16_t x0, int16_t x1, int16_t y);

static uint8_t OLED_CharIndex(char ch)
{
    if (ch < ' ' || ch > '~')
    {
        return (uint8_t)('?' - ' ');
    }
    return (uint8_t)(ch - ' ');
}

static void OLED_DelayShort(void)
{
    __NOP();
    __NOP();
    __NOP();
    __NOP();
}

static void OLED_WriteSCL(uint8_t level)
{
    HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OLED_WriteSDA(uint8_t level)
{
    HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OLED_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = OLED_SCL_PIN | OLED_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 开漏空闲态应为高电平。 */
    OLED_WriteSCL(1U);
    OLED_WriteSDA(1U);
}

static void OLED_I2C_Start(void)
{
    OLED_WriteSDA(1U);
    OLED_WriteSCL(1U);
    OLED_DelayShort();
    OLED_WriteSDA(0U);
    OLED_DelayShort();
    OLED_WriteSCL(0U);
}

static void OLED_I2C_Stop(void)
{
    OLED_WriteSDA(0U);
    OLED_DelayShort();
    OLED_WriteSCL(1U);
    OLED_DelayShort();
    OLED_WriteSDA(1U);
    OLED_DelayShort();
}

static void OLED_I2C_SendByte(uint8_t byte)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        OLED_WriteSDA((byte & 0x80U) ? 1U : 0U);
        OLED_DelayShort();
        OLED_WriteSCL(1U);
        OLED_DelayShort();
        OLED_WriteSCL(0U);
        byte <<= 1U;
    }

    OLED_WriteSDA(1U);
    OLED_DelayShort();
    /* 简化实现：发送后不读取 ACK，仅补一个时钟周期。 */
    OLED_WriteSCL(1U);
    OLED_DelayShort();
    OLED_WriteSCL(0U);
}

static void OLED_WriteCommand(uint8_t command)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_I2C_ADDR_WRITE);
    OLED_I2C_SendByte(0x00U);
    OLED_I2C_SendByte(command);
    OLED_I2C_Stop();
}

static void OLED_WriteData(const uint8_t *data, uint8_t count)
{
    uint8_t i;

    if (data == NULL || count == 0U)
    {
        return;
    }

    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_I2C_ADDR_WRITE);
    OLED_I2C_SendByte(0x40U);

    for (i = 0U; i < count; i++)
    {
        OLED_I2C_SendByte(data[i]);
    }

    OLED_I2C_Stop();
}

static void OLED_SetCursor(uint8_t page, uint8_t x)
{
    OLED_WriteCommand((uint8_t)(0xB0U | (page & 0x07U)));
    OLED_WriteCommand((uint8_t)(0x10U | ((x >> 4U) & 0x0FU)));
    OLED_WriteCommand((uint8_t)(0x00U | (x & 0x0FU)));
}

void OLED_Init(void)
{
    OLED_GPIO_Init();
    HAL_Delay(50U);

    /* SSD1306 常用初始化序列。 */
    OLED_WriteCommand(0xAEU);
    OLED_WriteCommand(0xD5U);
    OLED_WriteCommand(0x80U);
    OLED_WriteCommand(0xA8U);
    OLED_WriteCommand(0x3FU);
    OLED_WriteCommand(0xD3U);
    OLED_WriteCommand(0x00U);
    OLED_WriteCommand(0x40U);
    OLED_WriteCommand(0xA1U);
    OLED_WriteCommand(0xC8U);
    OLED_WriteCommand(0xDAU);
    OLED_WriteCommand(0x12U);
    OLED_WriteCommand(0x81U);
    OLED_WriteCommand(0xCFU);
    OLED_WriteCommand(0xD9U);
    OLED_WriteCommand(0xF1U);
    OLED_WriteCommand(0xDBU);
    OLED_WriteCommand(0x30U);
    OLED_WriteCommand(0xA4U);
    OLED_WriteCommand(0xA6U);
    OLED_WriteCommand(0x8DU);
    OLED_WriteCommand(0x14U);
    OLED_WriteCommand(0xAFU);

    OLED_Clear();
    OLED_Update();
}

void OLED_Update(void)
{
    uint8_t page;

    /* 按页整屏刷新，保证显示与显存一致。 */
    for (page = 0U; page < OLED_PAGE_COUNT; page++)
    {
        OLED_SetCursor(page, 0U);
        OLED_WriteData(g_oled_buffer[page], (uint8_t)OLED_WIDTH);
    }
}

void OLED_UpdateArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height)
{
    int16_t x0 = X;
    int16_t y0 = Y;
    int16_t x1;
    int16_t y1;
    uint8_t page_start;
    uint8_t page_end;
    uint8_t page;

    if (Width == 0U || Height == 0U)
    {
        return;
    }

    x1 = (int16_t)(X + (int16_t)Width - 1);
    y1 = (int16_t)(Y + (int16_t)Height - 1);

    /* 区域刷新前先做边界裁剪。 */
    if (x1 < 0 || y1 < 0 || x0 >= (int16_t)OLED_WIDTH || y0 >= (int16_t)OLED_HEIGHT)
    {
        return;
    }

    if (x0 < 0) { x0 = 0; }
    if (y0 < 0) { y0 = 0; }
    if (x1 >= (int16_t)OLED_WIDTH) { x1 = (int16_t)OLED_WIDTH - 1; }
    if (y1 >= (int16_t)OLED_HEIGHT) { y1 = (int16_t)OLED_HEIGHT - 1; }

    page_start = (uint8_t)(y0 / 8);
    page_end = (uint8_t)(y1 / 8);

    for (page = page_start; page <= page_end; page++)
    {
        OLED_SetCursor(page, (uint8_t)x0);
        OLED_WriteData(&g_oled_buffer[page][x0], (uint8_t)(x1 - x0 + 1));
    }
}

void OLED_Clear(void)
{
    memset(g_oled_buffer, 0, sizeof(g_oled_buffer));
}

void OLED_ClearArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height)
{
    int16_t x;
    int16_t y;
    int16_t x0 = X;
    int16_t y0 = Y;
    int16_t x1;
    int16_t y1;

    if (Width == 0U || Height == 0U)
    {
        return;
    }

    x1 = (int16_t)(X + (int16_t)Width - 1);
    y1 = (int16_t)(Y + (int16_t)Height - 1);

    if (x1 < 0 || y1 < 0 || x0 >= (int16_t)OLED_WIDTH || y0 >= (int16_t)OLED_HEIGHT)
    {
        return;
    }

    if (x0 < 0) { x0 = 0; }
    if (y0 < 0) { y0 = 0; }
    if (x1 >= (int16_t)OLED_WIDTH) { x1 = (int16_t)OLED_WIDTH - 1; }
    if (y1 >= (int16_t)OLED_HEIGHT) { y1 = (int16_t)OLED_HEIGHT - 1; }

    for (y = y0; y <= y1; y++)
    {
        for (x = x0; x <= x1; x++)
        {
            OLED_SetPointRaw(x, y, 0U);
        }
    }
}

void OLED_Reverse(void)
{
    uint8_t page;
    uint8_t x;

    for (page = 0U; page < OLED_PAGE_COUNT; page++)
    {
        for (x = 0U; x < OLED_WIDTH; x++)
        {
            g_oled_buffer[page][x] ^= 0xFFU;
        }
    }
}

void OLED_ReverseArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height)
{
    int16_t x;
    int16_t y;
    int16_t x0 = X;
    int16_t y0 = Y;
    int16_t x1;
    int16_t y1;

    if (Width == 0U || Height == 0U)
    {
        return;
    }

    x1 = (int16_t)(X + (int16_t)Width - 1);
    y1 = (int16_t)(Y + (int16_t)Height - 1);

    if (x1 < 0 || y1 < 0 || x0 >= (int16_t)OLED_WIDTH || y0 >= (int16_t)OLED_HEIGHT)
    {
        return;
    }

    if (x0 < 0) { x0 = 0; }
    if (y0 < 0) { y0 = 0; }
    if (x1 >= (int16_t)OLED_WIDTH) { x1 = (int16_t)OLED_WIDTH - 1; }
    if (y1 >= (int16_t)OLED_HEIGHT) { y1 = (int16_t)OLED_HEIGHT - 1; }

    for (y = y0; y <= y1; y++)
    {
        for (x = x0; x <= x1; x++)
        {
            uint8_t page = (uint8_t)(y / 8);
            uint8_t bit = (uint8_t)(y % 8);
            g_oled_buffer[page][x] ^= (uint8_t)(1U << bit);
        }
    }
}

static void OLED_SetPointRaw(int16_t x, int16_t y, uint8_t value)
{
    uint8_t page;
    uint8_t bit;

    if (x < 0 || x >= (int16_t)OLED_WIDTH || y < 0 || y >= (int16_t)OLED_HEIGHT)
    {
        return;
    }

    page = (uint8_t)(y / 8);
    bit = (uint8_t)(y % 8);

    if (value)
    {
        g_oled_buffer[page][x] |= (uint8_t)(1U << bit);
    }
    else
    {
        g_oled_buffer[page][x] &= (uint8_t)~(1U << bit);
    }
}

void OLED_DrawPoint(int16_t X, int16_t Y)
{
    OLED_SetPointRaw(X, Y, 1U);
}

uint8_t OLED_GetPoint(int16_t X, int16_t Y)
{
    uint8_t page;
    uint8_t bit;

    if (X < 0 || X >= (int16_t)OLED_WIDTH || Y < 0 || Y >= (int16_t)OLED_HEIGHT)
    {
        return 0U;
    }

    page = (uint8_t)(Y / 8);
    bit = (uint8_t)(Y % 8);

    return (g_oled_buffer[page][X] & (uint8_t)(1U << bit)) ? 1U : 0U;
}

void OLED_ShowImage(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, const uint8_t *Image)
{
    uint8_t row;
    uint8_t col;

    if (Image == NULL)
    {
        return;
    }

    OLED_ClearArea(X, Y, Width, Height);

    /* 图像数据按“列优先 + 每 8 行一页”组织。 */
    for (row = 0U; row < Height; row++)
    {
        uint8_t page = (uint8_t)(row / 8U);
        uint8_t bit = (uint8_t)(row % 8U);

        for (col = 0U; col < Width; col++)
        {
            uint16_t index = (uint16_t)page * Width + col;
            if ((Image[index] & (uint8_t)(1U << bit)) != 0U)
            {
                OLED_DrawPoint((int16_t)(X + col), (int16_t)(Y + row));
            }
        }
    }
}

void OLED_ShowChar(int16_t X, int16_t Y, char Char, uint8_t FontSize)
{
    uint8_t index = OLED_CharIndex(Char);
    uint8_t col;

    if (FontSize == OLED_8X16)
    {
        OLED_ClearArea(X, Y, 8U, 16U);

        for (col = 0U; col < 8U; col++)
        {
            uint8_t upper = OLED_F8x16[index][col];
            uint8_t lower = OLED_F8x16[index][col + 8U];
            uint8_t bit;

            for (bit = 0U; bit < 8U; bit++)
            {
                if ((upper & (uint8_t)(1U << bit)) != 0U)
                {
                    OLED_DrawPoint((int16_t)(X + col), (int16_t)(Y + bit));
                }
                if ((lower & (uint8_t)(1U << bit)) != 0U)
                {
                    OLED_DrawPoint((int16_t)(X + col), (int16_t)(Y + 8 + bit));
                }
            }
        }
    }
    else
    {
        OLED_ClearArea(X, Y, 6U, 8U);

        for (col = 0U; col < 6U; col++)
        {
            uint8_t line = OLED_F6x8[index][col];
            uint8_t bit;

            for (bit = 0U; bit < 8U; bit++)
            {
                if ((line & (uint8_t)(1U << bit)) != 0U)
                {
                    OLED_DrawPoint((int16_t)(X + col), (int16_t)(Y + bit));
                }
            }
        }
    }
}

void OLED_ShowString(int16_t X, int16_t Y, char *String, uint8_t FontSize)
{
    int16_t x = X;

    if (String == NULL)
    {
        return;
    }

    while (*String != '\0')
    {
        OLED_ShowChar(x, Y, *String, FontSize);
        x = (int16_t)(x + FontSize);
        String++;

        if (x >= (int16_t)OLED_WIDTH)
        {
            break;
        }
    }
}

void OLED_ShowNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    char buf[24];

    (void)snprintf(buf, sizeof(buf), "%0*lu", (int)Length, (unsigned long)Number);
    OLED_ShowString(X, Y, buf, FontSize);
}

void OLED_ShowSignedNum(int16_t X, int16_t Y, int32_t Number, uint8_t Length, uint8_t FontSize)
{
    char buf[24];

    (void)snprintf(buf, sizeof(buf), "%+0*ld", (int)Length + 1, (long)Number);
    OLED_ShowString(X, Y, buf, FontSize);
}

void OLED_ShowHexNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    char buf[24];

    (void)snprintf(buf, sizeof(buf), "%0*lX", (int)Length, (unsigned long)Number);
    OLED_ShowString(X, Y, buf, FontSize);
}

void OLED_ShowBinNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    char buf[40];
    uint8_t i;

    if (Length >= sizeof(buf))
    {
        Length = (uint8_t)(sizeof(buf) - 1U);
    }

    for (i = 0U; i < Length; i++)
    {
        uint8_t shift = (uint8_t)(Length - 1U - i);
        buf[i] = (Number & (1UL << shift)) ? '1' : '0';
    }
    buf[Length] = '\0';

    OLED_ShowString(X, Y, buf, FontSize);
}

void OLED_ShowFloatNum(int16_t X, int16_t Y, double Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    char buf[32];
    long int_part;
    double fraction;
    uint32_t scale = 1U;
    uint8_t i;
    uint32_t frac_part;

    for (i = 0U; i < FraLength; i++)
    {
        scale *= 10U;
    }

    int_part = (long)Number;
    fraction = Number - (double)int_part;
    if (fraction < 0.0)
    {
        fraction = -fraction;
    }

    frac_part = (uint32_t)(fraction * (double)scale + 0.5);
    if (frac_part >= scale)
    {
        frac_part = 0U;
        if (Number >= 0.0)
        {
            int_part++;
        }
        else
        {
            int_part--;
        }
    }

    if (FraLength == 0U)
    {
        (void)snprintf(buf, sizeof(buf), "%+0*ld", (int)IntLength + 1, int_part);
    }
    else
    {
        (void)snprintf(buf, sizeof(buf), "%+0*ld.%0*lu", (int)IntLength + 1, int_part, (int)FraLength, (unsigned long)frac_part);
    }

    OLED_ShowString(X, Y, buf, FontSize);
}

void OLED_Printf(int16_t X, int16_t Y, uint8_t FontSize, char *format, ...)
{
    char buffer[64];
    va_list ap;

    if (format == NULL)
    {
        return;
    }

    va_start(ap, format);
    (void)vsnprintf(buffer, sizeof(buffer), format, ap);
    va_end(ap);

    OLED_ShowString(X, Y, buffer, FontSize);
}

void OLED_DrawLine(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1)
{
    int16_t dx = (int16_t)abs((int)(X1 - X0));
    int16_t sx = (X0 < X1) ? 1 : -1;
    int16_t dy = (int16_t)-abs((int)(Y1 - Y0));
    int16_t sy = (Y0 < Y1) ? 1 : -1;
    int16_t err = (int16_t)(dx + dy);

    while (1)
    {
        OLED_DrawPoint(X0, Y0);

        if (X0 == X1 && Y0 == Y1)
        {
            break;
        }

        {
            int16_t e2 = (int16_t)(err * 2);
            if (e2 >= dy)
            {
                err = (int16_t)(err + dy);
                X0 = (int16_t)(X0 + sx);
            }
            if (e2 <= dx)
            {
                err = (int16_t)(err + dx);
                Y0 = (int16_t)(Y0 + sy);
            }
        }
    }
}

void OLED_DrawRectangle(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, uint8_t IsFilled)
{
    int16_t x_end;
    int16_t y_end;
    int16_t x;
    int16_t y;

    if (Width == 0U || Height == 0U)
    {
        return;
    }

    x_end = (int16_t)(X + (int16_t)Width - 1);
    y_end = (int16_t)(Y + (int16_t)Height - 1);

    if (IsFilled == OLED_FILLED)
    {
        for (y = Y; y <= y_end; y++)
        {
            for (x = X; x <= x_end; x++)
            {
                OLED_DrawPoint(x, y);
            }
        }
    }
    else
    {
        OLED_DrawLine(X, Y, x_end, Y);
        OLED_DrawLine(X, y_end, x_end, y_end);
        OLED_DrawLine(X, Y, X, y_end);
        OLED_DrawLine(x_end, Y, x_end, y_end);
    }
}

static int32_t OLED_Edge(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x, int16_t y)
{
    return (int32_t)(x - x0) * (int32_t)(y1 - y0) - (int32_t)(y - y0) * (int32_t)(x1 - x0);
}

static uint8_t OLED_PointInTriangle(int16_t px, int16_t py,
                                    int16_t x0, int16_t y0,
                                    int16_t x1, int16_t y1,
                                    int16_t x2, int16_t y2)
{
    int32_t e0 = OLED_Edge(x0, y0, x1, y1, px, py);
    int32_t e1 = OLED_Edge(x1, y1, x2, y2, px, py);
    int32_t e2 = OLED_Edge(x2, y2, x0, y0, px, py);
    uint8_t has_neg = (e0 < 0) || (e1 < 0) || (e2 < 0);
    uint8_t has_pos = (e0 > 0) || (e1 > 0) || (e2 > 0);

    return (uint8_t)(!(has_neg && has_pos));
}

void OLED_DrawTriangle(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint8_t IsFilled)
{
    if (IsFilled == OLED_FILLED)
    {
        int16_t min_x = X0;
        int16_t max_x = X0;
        int16_t min_y = Y0;
        int16_t max_y = Y0;
        int16_t x;
        int16_t y;

        if (X1 < min_x) { min_x = X1; }
        if (X2 < min_x) { min_x = X2; }
        if (X1 > max_x) { max_x = X1; }
        if (X2 > max_x) { max_x = X2; }
        if (Y1 < min_y) { min_y = Y1; }
        if (Y2 < min_y) { min_y = Y2; }
        if (Y1 > max_y) { max_y = Y1; }
        if (Y2 > max_y) { max_y = Y2; }

        for (y = min_y; y <= max_y; y++)
        {
            for (x = min_x; x <= max_x; x++)
            {
                if (OLED_PointInTriangle(x, y, X0, Y0, X1, Y1, X2, Y2))
                {
                    OLED_DrawPoint(x, y);
                }
            }
        }
    }
    else
    {
        OLED_DrawLine(X0, Y0, X1, Y1);
        OLED_DrawLine(X1, Y1, X2, Y2);
        OLED_DrawLine(X2, Y2, X0, Y0);
    }
}

static void OLED_DrawHLine(int16_t x0, int16_t x1, int16_t y)
{
    int16_t x;

    if (y < 0 || y >= (int16_t)OLED_HEIGHT)
    {
        return;
    }

    if (x0 > x1)
    {
        int16_t t = x0;
        x0 = x1;
        x1 = t;
    }

    if (x1 < 0 || x0 >= (int16_t)OLED_WIDTH)
    {
        return;
    }

    if (x0 < 0) { x0 = 0; }
    if (x1 >= (int16_t)OLED_WIDTH) { x1 = (int16_t)OLED_WIDTH - 1; }

    for (x = x0; x <= x1; x++)
    {
        OLED_DrawPoint(x, y);
    }
}

void OLED_DrawCircle(int16_t X, int16_t Y, uint8_t Radius, uint8_t IsFilled)
{
    int16_t x = (int16_t)Radius;
    int16_t y = 0;
    int16_t err = (int16_t)(1 - x);

    if (Radius == 0U)
    {
        OLED_DrawPoint(X, Y);
        return;
    }

    while (x >= y)
    {
        if (IsFilled == OLED_FILLED)
        {
            OLED_DrawHLine((int16_t)(X - x), (int16_t)(X + x), (int16_t)(Y + y));
            OLED_DrawHLine((int16_t)(X - x), (int16_t)(X + x), (int16_t)(Y - y));
            OLED_DrawHLine((int16_t)(X - y), (int16_t)(X + y), (int16_t)(Y + x));
            OLED_DrawHLine((int16_t)(X - y), (int16_t)(X + y), (int16_t)(Y - x));
        }
        else
        {
            OLED_DrawPoint((int16_t)(X + x), (int16_t)(Y + y));
            OLED_DrawPoint((int16_t)(X - x), (int16_t)(Y + y));
            OLED_DrawPoint((int16_t)(X + x), (int16_t)(Y - y));
            OLED_DrawPoint((int16_t)(X - x), (int16_t)(Y - y));
            OLED_DrawPoint((int16_t)(X + y), (int16_t)(Y + x));
            OLED_DrawPoint((int16_t)(X - y), (int16_t)(Y + x));
            OLED_DrawPoint((int16_t)(X + y), (int16_t)(Y - x));
            OLED_DrawPoint((int16_t)(X - y), (int16_t)(Y - x));
        }

        y++;
        if (err < 0)
        {
            err = (int16_t)(err + (2 * y) + 1);
        }
        else
        {
            x--;
            err = (int16_t)(err + 2 * (y - x) + 1);
        }
    }
}

void OLED_DrawEllipse(int16_t X, int16_t Y, uint8_t A, uint8_t B, uint8_t IsFilled)
{
    int16_t x;
    int16_t y;
    uint32_t aa;
    uint32_t bb;
    uint64_t rhs;
    uint64_t tol;

    if (A == 0U || B == 0U)
    {
        return;
    }

    aa = (uint32_t)A * (uint32_t)A;
    bb = (uint32_t)B * (uint32_t)B;
    rhs = (uint64_t)aa * (uint64_t)bb;
    tol = (uint64_t)(aa + bb) * 2ULL;

    for (y = (int16_t)(-B); y <= (int16_t)B; y++)
    {
        for (x = (int16_t)(-A); x <= (int16_t)A; x++)
        {
            uint64_t lhs = (uint64_t)bb * (uint64_t)(x * x) + (uint64_t)aa * (uint64_t)(y * y);
            if (IsFilled == OLED_FILLED)
            {
                if (lhs <= rhs)
                {
                    OLED_DrawPoint((int16_t)(X + x), (int16_t)(Y + y));
                }
            }
            else
            {
                if (lhs >= (rhs > tol ? rhs - tol : 0ULL) && lhs <= (rhs + tol))
                {
                    OLED_DrawPoint((int16_t)(X + x), (int16_t)(Y + y));
                }
            }
        }
    }
}

void OLED_DrawArc(int16_t X, int16_t Y, uint8_t Radius, int16_t StartAngle, int16_t EndAngle, uint8_t IsFilled)
{
    (void)StartAngle;
    (void)EndAngle;

    /* 兼容占位实现：当前退化为整圆绘制。 */
    OLED_DrawCircle(X, Y, Radius, IsFilled);
}
