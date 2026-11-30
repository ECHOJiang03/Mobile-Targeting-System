/**
 * @file    drv_gpio.c
 * @author  姜凯中
 * @version v1.00
 * @date    2026-03-24
 * @brief   GPIO 驱动统一接口实现。
 * @details
 * 1. 本文件实现逻辑电平与 HAL 电平之间的双向映射。
 * 2. 本文件仅处理引脚原子访问，不参与任何业务状态决策。
 * 3. 上层模块通过本文件复用 GPIO 操作，避免直接散落 HAL 调用。
 */

#include "drv_gpio.h"

/**
 * @brief 向指定引脚写入逻辑电平。
 * @param GPIOx GPIO 端口句柄。
 * @param GPIO_Pin GPIO 引脚掩码。
 * @param level 目标逻辑电平。
 */
void drv_gpio_write(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, gpio_level_e level)
{
    GPIO_PinState pin_state = GPIO_PIN_RESET;

    if (GPIOx == NULL)
    {
        return;
    }

    pin_state = (level == GPIO_LEVEL_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, pin_state);
}

/**
 * @brief 读取指定引脚逻辑电平。
 * @param GPIOx GPIO 端口句柄。
 * @param GPIO_Pin GPIO 引脚掩码。
 * @return gpio_level_e 当前逻辑电平。
 */
gpio_level_e drv_gpio_read(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    GPIO_PinState pin_state = GPIO_PIN_RESET;

    if (GPIOx == NULL)
    {
        return GPIO_LEVEL_LOW;
    }

    pin_state = HAL_GPIO_ReadPin(GPIOx, GPIO_Pin);

    return (pin_state == GPIO_PIN_SET) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW;
}

/**
 * @brief 翻转指定引脚输出电平。
 * @param GPIOx GPIO 端口句柄。
 * @param GPIO_Pin GPIO 引脚掩码。
 */
void drv_gpio_toggle(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    if (GPIOx == NULL)
    {
        return;
    }

    HAL_GPIO_TogglePin(GPIOx, GPIO_Pin);
}
