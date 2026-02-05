/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief MPU6050 驱动程序
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "driver/i2c_master.h"
#include "driver/gpio.h"

#define MPU6050_I2C_ADDRESS         0x68u /*!< AD0引脚为低电平时的I2C地址 */
#define MPU6050_I2C_ADDRESS_1       0x69u /*!< AD0引脚为高电平时的I2C地址 */
#define MPU6050_WHO_AM_I_VAL        0x68u

typedef enum {
    ACCE_FS_2G  = 0,     /*!< 加速度计量程为 +/- 2g */
    ACCE_FS_4G  = 1,     /*!< 加速度计量程为 +/- 4g */
    ACCE_FS_8G  = 2,     /*!< 加速度计量程为 +/- 8g */
    ACCE_FS_16G = 3,     /*!< 加速度计量程为 +/- 16g */
} mpu6050_acce_fs_t;

typedef enum {
    GYRO_FS_250DPS  = 0,     /*!< 陀螺仪量程为 +/- 250 度/秒 */
    GYRO_FS_500DPS  = 1,     /*!< 陀螺仪量程为 +/- 500 度/秒 */
    GYRO_FS_1000DPS = 2,     /*!< 陀螺仪量程为 +/- 1000 度/秒 */
    GYRO_FS_2000DPS = 3,     /*!< 陀螺仪量程为 +/- 2000 度/秒 */
} mpu6050_gyro_fs_t;

typedef enum {
    INTERRUPT_PIN_ACTIVE_HIGH = 0,          /*!< MPU6050在中断时将INT引脚设置为高电平 */
    INTERRUPT_PIN_ACTIVE_LOW  = 1           /*!< MPU6050在中断时将INT引脚设置为低电平 */
} mpu6050_int_pin_active_level_t;

typedef enum {
    INTERRUPT_PIN_PUSH_PULL   = 0,          /*!< MPU6050将其INT引脚配置为推挽模式 */
    INTERRUPT_PIN_OPEN_DRAIN  = 1           /*!< MPU6050将其INT引脚配置为开漏模式 */
} mpu6050_int_pin_mode_t;

typedef enum {
    INTERRUPT_LATCH_50US            = 0,    /*!< MPU6050在中断时产生50微秒的脉冲 */
    INTERRUPT_LATCH_UNTIL_CLEARED   = 1     /*!< MPU6050将其INT引脚锁存到有效电平，直到中断被清除 */
} mpu6050_int_latch_t;

typedef enum {
    INTERRUPT_CLEAR_ON_ANY_READ     = 0,    /*!< INT_STATUS寄存器位在任何寄存器读取时被清除 */
    INTERRUPT_CLEAR_ON_STATUS_READ  = 1     /*!< INT_STATUS寄存器位仅在读取INT_STATUS值时被清除 */
} mpu6050_int_clear_t;

typedef struct {
    gpio_num_t interrupt_pin;                       /*!< 连接到MPU6050 INT引脚的GPIO */
    mpu6050_int_pin_active_level_t active_level;    /*!< MPU6050 INT引脚的有效电平 */
    mpu6050_int_pin_mode_t pin_mode;                /*!< INT引脚的推挽或开漏模式 */
    mpu6050_int_latch_t interrupt_latch;            /*!< INT引脚的中断脉冲行为 */
    mpu6050_int_clear_t interrupt_clear_behavior;   /*!< 中断状态清除行为 */
} mpu6050_int_config_t;

extern const uint8_t MPU6050_DATA_RDY_INT_BIT;      /*!< 数据就绪中断位 */
extern const uint8_t MPU6050_I2C_MASTER_INT_BIT;    /*!< I2C主设备中断位 */
extern const uint8_t MPU6050_FIFO_OVERFLOW_INT_BIT; /*!< FIFO溢出中断位 */
extern const uint8_t MPU6050_MOT_DETECT_INT_BIT;    /*!< 运动检测中断位 */
extern const uint8_t MPU6050_ALL_INTERRUPTS;        /*!< MPU6050支持的所有中断 */

typedef struct {
    int16_t raw_acce_x;
    int16_t raw_acce_y;
    int16_t raw_acce_z;
} mpu6050_raw_acce_value_t;

typedef struct {
    int16_t raw_gyro_x;
    int16_t raw_gyro_y;
    int16_t raw_gyro_z;
} mpu6050_raw_gyro_value_t;

typedef struct {
    float acce_x;
    float acce_y;
    float acce_z;
} mpu6050_acce_value_t;

typedef struct {
    float gyro_x;
    float gyro_y;
    float gyro_z;
} mpu6050_gyro_value_t;

typedef struct {
    float temp;
} mpu6050_temp_value_t;


typedef struct {
    float roll;
    float pitch;
} complimentary_angle_t;

typedef void *mpu6050_handle_t;

typedef gpio_isr_t mpu6050_isr_t;

/**
 * @brief 创建并初始化传感器对象，返回传感器句柄
 *
 * @param bus I2C总线句柄
 * @param dev_addr 传感器的I2C设备地址
 * @param speed_hz 传感器的I2C速率
 *
 * @return
 *     - NULL 失败
 *     - 其他值 成功
 */
mpu6050_handle_t mpu6050_create(i2c_master_bus_handle_t bus, const uint16_t dev_addr, uint32_t speed_hz);

/**
 * @brief 删除并释放传感器对象
 *
 * @param sensor MPU6050的对象句柄
 */
void mpu6050_delete(mpu6050_handle_t sensor);

/**
 * @brief 获取MPU6050的设备标识
 *
 * @param sensor MPU6050的对象句柄
 * @param deviceid 设备ID的指针
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_deviceid(mpu6050_handle_t sensor, uint8_t *const deviceid);

/**
 * @brief 唤醒MPU6050
 *
 * @param sensor MPU6050的对象句柄
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_wake_up(mpu6050_handle_t sensor);

/**
 * @brief 进入睡眠模式
 *
 * @param sensor MPU6050的对象句柄
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_sleep(mpu6050_handle_t sensor);

/**
 * @brief 设置加速度计和陀螺仪的量程
 *
 * @param sensor MPU6050的对象句柄
 * @param acce_fs 加速度计量程
 * @param gyro_fs 陀螺仪量程
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_config(mpu6050_handle_t sensor, const mpu6050_acce_fs_t acce_fs, const mpu6050_gyro_fs_t gyro_fs);

/**
 * @brief 获取加速度计灵敏度
 *
 * @param sensor MPU6050的对象句柄
 * @param acce_sensitivity 加速度计灵敏度
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_acce_sensitivity(mpu6050_handle_t sensor, float *const acce_sensitivity);

/**
 * @brief 获取陀螺仪灵敏度
 *
 * @param sensor MPU6050的对象句柄
 * @param gyro_sensitivity 陀螺仪灵敏度
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_gyro_sensitivity(mpu6050_handle_t sensor, float *const gyro_sensitivity);

/**
 * @brief 配置INT引脚行为并设置目标GPIO
 *
 * @param sensor MPU6050的对象句柄
 * @param interrupt_configuration MPU6050 INT引脚配置参数
 *
 * @return
 *      - ESP_OK 成功
 *      - ESP_ERR_INVALID_ARG 参数为NULL或不正确
 *      - ESP_FAIL 配置MPU6050的INT引脚失败
 */
esp_err_t mpu6050_config_interrupts(mpu6050_handle_t sensor, const mpu6050_int_config_t *const interrupt_configuration);

/**
 * @brief 注册中断服务程序以处理MPU6050中断
 *
 * @param sensor MPU6050的对象句柄
 * @param isr 处理MPU6050产生的中断的函数
 *
 * @return
 *      - ESP_OK 成功
 *      - ESP_ERR_INVALID_ARG 参数为NULL或无效
 *      - ESP_FAIL 注册ISR失败
 */
esp_err_t mpu6050_register_isr(mpu6050_handle_t sensor, const mpu6050_isr_t isr);

/**
 * @brief 启用MPU6050的特定中断
 *
 * @param sensor MPU6050的对象句柄
 * @param interrupt_sources 要启用的中断源的位掩码
 *
 * 此函数不会禁用未在interrupt_sources中设置的中断。要禁用
 * 特定的MPU6050中断，请使用mpu6050_disable_interrupts()。
 *
 * 要启用所有MPU6050中断，请将MPU6050_ALL_INTERRUPTS作为
 * interrupt_sources的参数传递。
 *
 * @return
 *      - ESP_OK 成功
 *      - ESP_ERR_INVALID_ARG 参数为NULL或无效
 *      - ESP_FAIL 启用MPU6050上的中断源失败
 */
esp_err_t mpu6050_enable_interrupts(mpu6050_handle_t sensor, uint8_t interrupt_sources);

/**
 * @brief 禁用MPU6050的特定中断
 *
 * @param sensor MPU6050的对象句柄
 * @param interrupt_sources 要禁用的中断源的位掩码
 *
 * 此函数不会启用未在interrupt_sources中设置的中断。要启用
 * 特定的MPU6050中断，请使用mpu6050_enable_interrupts()。
 *
 * 要禁用所有MPU6050中断，请将MPU6050_ALL_INTERRUPTS作为
 * interrupt_sources的参数传递。
 *
 * @return
 *      - ESP_OK 成功
 *      - ESP_ERR_INVALID_ARG 参数为NULL或无效
 *      - ESP_FAIL 启用MPU6050上的中断源失败
 */
esp_err_t mpu6050_disable_interrupts(mpu6050_handle_t sensor, uint8_t interrupt_sources);

/**
 * @brief 获取MPU6050的中断状态
 *
 * @param sensor MPU6050的对象句柄
 * @param out_intr_status[out] 表示MPU6050触发的中断的位掩码
 *
 * 此函数可由MPU6050 ISR使用，以确定其正在处理的
 * MPU6050中断的来源。
 *
 * 此函数返回后，out_intr_status中设置的位是
 * MPU6050触发的最近中断的来源。例如，
 * 如果out_intr_status中设置了MPU6050_DATA_RDY_INT_BIT，则来自
 * MPU6050的最后一个中断是数据就绪中断。
 *
 * MPU6050的INT_STATUS寄存器的行为可能会根据
 * 中断配置中使用的mpu6050_int_clear_t值而变化。
 *
 * @return
 *      - ESP_OK 成功
 *      - ESP_ERR_INVALID_ARG 参数为NULL或无效
 *      - ESP_FAIL 从MPU6050检索中断状态失败
 */
esp_err_t mpu6050_get_interrupt_status(mpu6050_handle_t sensor, uint8_t *const out_intr_status);

/**
 * @brief 确定最后一个MPU6050中断是否是由于数据就绪
 *
 * @param interrupt_status MPU6050中断状态，通过调用mpu6050_get_interrupt_status()获得
 *
 * @return
 *      - 0: 中断不是由于数据就绪产生的
 *      - 任何其他正整数: 中断是数据就绪中断
 */
extern uint8_t mpu6050_is_data_ready_interrupt(uint8_t interrupt_status);

/**
 * @brief 确定最后一个MPU6050中断是否是I2C主设备中断
 *
 * @param interrupt_status MPU6050中断状态，通过调用mpu6050_get_interrupt_status()获得
 *
 * @return
 *      - 0: 中断不是I2C主设备中断
 *      - 任何其他正整数: 中断是I2C主设备中断
 */
extern uint8_t mpu6050_is_i2c_master_interrupt(uint8_t interrupt_status);

/**
 * @brief 确定最后一个MPU6050中断是否由FIFO溢出触发
 *
 * @param interrupt_status MPU6050中断状态，通过调用mpu6050_get_interrupt_status()获得
 *
 * @return
 *      - 0: 中断不是FIFO溢出中断
 *      - 任何其他正整数: 中断由FIFO溢出触发
 */
extern uint8_t mpu6050_is_fifo_overflow_interrupt(uint8_t interrupt_status);

/**
 * @brief 读取原始加速度计测量值
 *
 * @param sensor MPU6050的对象句柄
 * @param raw_acce_value 原始加速度计测量值
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_raw_acce(mpu6050_handle_t sensor, mpu6050_raw_acce_value_t *const raw_acce_value);

/**
 * @brief 读取原始陀螺仪测量值
 *
 * @param sensor MPU6050的对象句柄
 * @param raw_gyro_value 原始陀螺仪测量值
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_raw_gyro(mpu6050_handle_t sensor, mpu6050_raw_gyro_value_t *const raw_gyro_value);

/**
 * @brief 读取加速度计测量值
 *
 * @param sensor MPU6050的对象句柄
 * @param acce_value 加速度计测量值
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_acce(mpu6050_handle_t sensor, mpu6050_acce_value_t *const acce_value);

/**
 * @brief 读取陀螺仪值
 *
 * @param sensor MPU6050的对象句柄
 * @param gyro_value 陀螺仪测量值
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_gyro(mpu6050_handle_t sensor, mpu6050_gyro_value_t *const gyro_value);

/**
 * @brief 读取温度值
 *
 * @param sensor MPU6050的对象句柄
 * @param temp_value 温度测量值
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_get_temp(mpu6050_handle_t sensor, mpu6050_temp_value_t *const temp_value);

/**
 * @brief 使用互补滤波器计算横滚角和俯仰角
 *
 * @param sensor MPU6050的对象句柄
 * @param acce_value 加速度计测量值
 * @param gyro_value 陀螺仪测量值
 * @param complimentary_angle 互补角度
 *
 * @return
 *     - ESP_OK 成功
 *     - ESP_FAIL 失败
 */
esp_err_t mpu6050_complimentory_filter(mpu6050_handle_t sensor, const mpu6050_acce_value_t *const acce_value,
                                       const mpu6050_gyro_value_t *const gyro_value, complimentary_angle_t *const complimentary_angle);

#ifdef __cplusplus
}
#endif
