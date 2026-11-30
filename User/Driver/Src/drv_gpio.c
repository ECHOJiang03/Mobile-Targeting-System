/**
 * @file    drv_gpio.c
 * @brief   GPIO 底层驱动封装（逻辑电平与 HAL 电平映射）
 */
#include "drv_gpio.h"

/* 写入引脚逻辑电平 */
void drv_gpio_write(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, gpio_level_e level)
{
    if (GPIOx != NULL)
        HAL_GPIO_WritePin(GPIOx, GPIO_Pin, (level == GPIO_LEVEL_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 读取引脚逻辑电平 */
gpio_level_e drv_gpio_read(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    gpio_level_e level = GPIO_LEVEL_LOW;

    if (GPIOx != NULL)
        level = (HAL_GPIO_ReadPin(GPIOx, GPIO_Pin) == GPIO_PIN_SET) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW;

    return level;
}

/* 翻转引脚输出电平 */
void drv_gpio_toggle(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    if (GPIOx != NULL)
        HAL_GPIO_TogglePin(GPIOx, GPIO_Pin);
}
