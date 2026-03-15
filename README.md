# dlb-hal-inverted-pendulum

STM32F103 倒立摆控制项目（HAL 版，基于 STM32CubeMX + PlatformIO）。  
当前版本已完成标准库到 HAL 的迁移，并集成 OLED 实时显示与自动启摆控制逻辑。

## 1. 项目状态

- 已完成：控制核心迁移（状态机 + PID + 编码器 + ADC + 串口 + 按键）
- 已完成：OLED 驱动迁移（软件 I2C）
- 已完成：可编译、可下载、可启摆版本
- 用途：教学、调参、二次开发

## 2. 主要功能

- 自动启摆（多阶段驱动状态机）
- 平衡控制（角度环为主，位置环可开关）
- 角度采样滤波（去极值 + 限幅 + 低通）
- 串口遥测输出
- OLED 显示运行状态与关键变量
- 按键本地控制与中位校准

## 3. 硬件与外设

- MCU：STM32F103C8T6
- PWM：TIM2 CH1（PA0）
- 编码器：TIM3（PA6/PA7）
- 角度采样：ADC1 CH8
- 串口：USART1（PA9/PA10）
- OLED：软件 I2C（PB8/PB9）
- 按键：PB10、PB11、PA11、PA12（低电平有效）
- 电机方向引脚：支持两套映射（见 `Core/Src/app_core.c` 中 `MOTOR_PINMAP_LEGACY`）

## 4. 软件环境

- PlatformIO
- framework: `stm32cube`
- board: `genericSTM32F103C8`

## 5. 编译与下载

```bash
# 编译
platformio run

# 串口下载
platformio run -t upload
