/*
 * SPDX-FileCopyrightText: 2015-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file mpu6050.c
 * @brief MPU6050 6轴运动跟踪设备驱动程序实现
 * 
 * 本文件包含MPU6050驱动程序的ESP-IDF实现。
 * MPU6050是一个6轴运动跟踪设备，集成了3轴陀螺仪、3轴加速度计和数字运动处理器。
 * 基于Espressif官方储存库：https://components.espressif.com/components/espressif/mpu6050/versions/1.2.1/readme 修改。
 * 由：https://github.com/Dreams-Possible 汉化，并转向对最新驱动i2c_master的支持，已通过基本用例测试。
 */

#include <stdio.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include "esp_system.h"
#include "esp_mpu6050.h"

/**
 * @brief 互补滤波器陀螺仪数据权重
 * 
 * 此常量定义了互补滤波器中陀螺仪数据的权重。
 * 值0.99表示99%权重给陀螺仪，1%权重给加速度计。
 * 这有助于将陀螺仪的短期精度与加速度计的长期稳定性结合用于角度估计。
 */
#define ALPHA                       0.99f

/**
 * @brief 弧度到度数的转换因子
 * 
 * 用于将角度测量从弧度转换为度数。
 * 180/π ≈ 57.29577951，但这里使用值57.27272727。
 */
#define RAD_TO_DEG                  57.27272727f

/* MPU6050寄存器地址 */
#define MPU6050_GYRO_CONFIG         0x1Bu        /*!< 陀螺仪配置寄存器 */
#define MPU6050_ACCEL_CONFIG        0x1Cu        /*!< 加速度计配置寄存器 */
#define MPU6050_INTR_PIN_CFG        0x37u        /*!< 中断引脚配置寄存器 */
#define MPU6050_INTR_ENABLE         0x38u        /*!< 中断使能寄存器 */
#define MPU6050_INTR_STATUS         0x3Au        /*!< 中断状态寄存器 */
#define MPU6050_ACCEL_XOUT_H        0x3Bu        /*!< 加速度计X轴高字节 */
#define MPU6050_GYRO_XOUT_H         0x43u        /*!< 陀螺仪X轴高字节 */
#define MPU6050_TEMP_XOUT_H         0x41u        /*!< 温度传感器高字节 */
#define MPU6050_PWR_MGMT_1          0x6Bu        /*!< 电源管理1寄存器 */
#define MPU6050_WHO_AM_I            0x75u        /*!< 设备ID寄存器 */

/**
 * @brief MPU6050中断位定义
 * 
 * 这些常量定义了MPU6050中断状态寄存器中不同中断源的位位置。
 */
const uint8_t MPU6050_DATA_RDY_INT_BIT =      (uint8_t) BIT0;  /*!< 数据就绪中断位 */
const uint8_t MPU6050_I2C_MASTER_INT_BIT =    (uint8_t) BIT3;  /*!< I2C主中断位 */
const uint8_t MPU6050_FIFO_OVERFLOW_INT_BIT = (uint8_t) BIT4;  /*!< FIFO溢出中断位 */
const uint8_t MPU6050_MOT_DETECT_INT_BIT =    (uint8_t) BIT6;  /*!< 运动检测中断位 */

/**
 * @brief 所有可用中断的位掩码
 * 
 * 此常量将所有中断位组合成一个掩码，可用于一次启用或禁用所有中断。
 */
const uint8_t MPU6050_ALL_INTERRUPTS = (MPU6050_DATA_RDY_INT_BIT | MPU6050_I2C_MASTER_INT_BIT | MPU6050_FIFO_OVERFLOW_INT_BIT | MPU6050_MOT_DETECT_INT_BIT);

/**
 * @brief MPU6050设备结构体
 * 
 * 此结构体保存MPU6050设备的内部状态和配置。
 * 驱动程序内部使用它来管理设备实例。
 */
typedef struct {
    i2c_master_dev_handle_t dev; /*!< I2C设备句柄 */
    gpio_num_t int_pin;         /*!< 连接到MPU6050 INT引脚的GPIO引脚 */
    // uint16_t dev_addr;          /*!< I2C设备地址（左移1位） */
    uint32_t counter;           /*!< 互补滤波器的测量计数器 */
    float dt;                   /*!< 两次测量之间的时间差（秒） */
    struct timeval *timer;      /*!< 用于计算时间间隔的计时器 */
} mpu6050_dev_t;

/**
 * @brief 向MPU6050寄存器写入数据
 * 
 * @param sensor MPU6050设备句柄
 * @param reg_start_addr 起始寄存器地址
 * @param data_buf 要写入的数据缓冲区
 * @param data_len 数据长度
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数通过I2C总线向MPU6050的指定寄存器写入数据。
 * 使用ESP-IDF的I2C主模式API进行通信。
 */
static esp_err_t mpu6050_write(mpu6050_handle_t sensor, const uint8_t reg_start_addr, const uint8_t *const data_buf, const uint8_t data_len)
{
    mpu6050_dev_t *sens = (mpu6050_dev_t *) sensor;
    i2c_master_transmit_multi_buffer_info_t buf[2] =
    {
        {.write_buffer = &reg_start_addr, .buffer_size = 1},
        {.write_buffer = data_buf, .buffer_size = data_len},
    };
    esp_err_t ret = i2c_master_multi_buffer_transmit(sens->dev, buf, sizeof(buf) / sizeof(i2c_master_transmit_multi_buffer_info_t), -1);
    return ret;
}

/**
 * @brief 从MPU6050寄存器读取数据
 * 
 * @param sensor MPU6050设备句柄
 * @param reg_start_addr 起始寄存器地址
 * @param data_buf 存储读取数据的缓冲区
 * @param data_len 要读取的数据长度
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数通过I2C总线从MPU6050的指定寄存器读取数据。
 * 使用ESP-IDF的I2C主模式API进行通信，支持多字节读取。
 */
static esp_err_t mpu6050_read(mpu6050_handle_t sensor, const uint8_t reg_start_addr, uint8_t *const data_buf, const uint8_t data_len)
{
    mpu6050_dev_t *sens = (mpu6050_dev_t *) sensor;
    esp_err_t ret = i2c_master_transmit_receive(sens->dev, &reg_start_addr, 1, data_buf, data_len, -1);
    return ret;
}

/**
 * @brief 创建MPU6050设备实例
 * 
 * @param bus I2C总线句柄
 * @param dev_addr 传感器的I2C设备地址
 * @param speed_hz 传感器的I2C速率
 * @return mpu6050_handle_t MPU6050设备句柄，NULL表示失败
 * 
 * 此函数分配并初始化MPU6050设备结构体。
 * 设备地址需要左移1位以适应I2C协议。
 * 同时分配计时器用于互补滤波器的时间计算。
 */
mpu6050_handle_t mpu6050_create(i2c_master_bus_handle_t bus, const uint16_t dev_addr, uint32_t speed_hz)
{
    mpu6050_dev_t *sensor = (mpu6050_dev_t *) calloc(1, sizeof(mpu6050_dev_t));
    i2c_device_config_t dev_cfg={
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = speed_hz,
    };
    i2c_master_bus_add_device(bus, &dev_cfg, &sensor->dev);
    if(!sensor->dev)
    {
        free(sensor);
        return NULL;
    }
    sensor->counter = 0;
    sensor->dt = 0;
    sensor->timer = (struct timeval *) calloc(1, sizeof(struct timeval));
    return (mpu6050_handle_t) sensor;
}

/**
 * @brief 删除MPU6050设备实例
 * 
 * @param sensor MPU6050设备句柄
 * 
 * 此函数释放MPU6050设备结构体占用的内存。
 * 注意：此函数不会释放计时器内存，可能存在内存泄漏。
 */
void mpu6050_delete(mpu6050_handle_t sensor)
{
    mpu6050_dev_t *sens = (mpu6050_dev_t *) sensor;
    free(sens);
}

/**
 * @brief 获取MPU6050设备ID
 * 
 * @param sensor MPU6050设备句柄
 * @param deviceid 存储设备ID的指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取MPU6050的WHO_AM_I寄存器，返回设备ID。
 * MPU6050的设备ID应为0x68。
 */
esp_err_t mpu6050_get_deviceid(mpu6050_handle_t sensor, uint8_t *const deviceid)
{
    return mpu6050_read(sensor, MPU6050_WHO_AM_I, deviceid, 1);
}

/**
 * @brief 唤醒MPU6050设备
 * 
 * @param sensor MPU6050设备句柄
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数清除PWR_MGMT_1寄存器的SLEEP位（BIT6），
 * 将MPU6050从睡眠模式唤醒。
 */
esp_err_t mpu6050_wake_up(mpu6050_handle_t sensor)
{
    esp_err_t ret;
    uint8_t tmp;
    ret = mpu6050_read(sensor, MPU6050_PWR_MGMT_1, &tmp, 1);
    if (ESP_OK != ret) {
        return ret;
    }
    tmp &= (~BIT6);
    ret = mpu6050_write(sensor, MPU6050_PWR_MGMT_1, &tmp, 1);
    return ret;
}

/**
 * @brief 使MPU6050进入睡眠模式
 * 
 * @param sensor MPU6050设备句柄
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数设置PWR_MGMT_1寄存器的SLEEP位（BIT6），
 * 使MPU6050进入低功耗睡眠模式。
 */
esp_err_t mpu6050_sleep(mpu6050_handle_t sensor)
{
    esp_err_t ret;
    uint8_t tmp;
    ret = mpu6050_read(sensor, MPU6050_PWR_MGMT_1, &tmp, 1);
    if (ESP_OK != ret) {
        return ret;
    }
    tmp |= BIT6;
    ret = mpu6050_write(sensor, MPU6050_PWR_MGMT_1, &tmp, 1);
    return ret;
}

/**
 * @brief 配置MPU6050加速度计和陀螺仪量程
 * 
 * @param sensor MPU6050设备句柄
 * @param acce_fs 加速度计量程
 * @param gyro_fs 陀螺仪量程
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数配置MPU6050的加速度计和陀螺仪量程。
 * 量程设置值需要左移3位以匹配寄存器位位置。
 * 配置写入GYRO_CONFIG和ACCEL_CONFIG寄存器。
 */
esp_err_t mpu6050_config(mpu6050_handle_t sensor, const mpu6050_acce_fs_t acce_fs, const mpu6050_gyro_fs_t gyro_fs)
{
    uint8_t config_regs[2] = {gyro_fs << 3,  acce_fs << 3};
    return mpu6050_write(sensor, MPU6050_GYRO_CONFIG, config_regs, sizeof(config_regs));
}

/**
 * @brief 获取加速度计灵敏度
 * 
 * @param sensor MPU6050设备句柄
 * @param acce_sensitivity 存储加速度计灵敏度的指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取当前配置的加速度计量程，并返回对应的灵敏度值。
 * 灵敏度值用于将原始数据转换为实际加速度值（g单位）。
 * 不同量程对应的灵敏度：
 * - ±2g: 16384 LSB/g
 * - ±4g: 8192 LSB/g  
 * - ±8g: 4096 LSB/g
 * - ±16g: 2048 LSB/g
 */
esp_err_t mpu6050_get_acce_sensitivity(mpu6050_handle_t sensor, float *const acce_sensitivity)
{
    esp_err_t ret;
    uint8_t acce_fs;
    ret = mpu6050_read(sensor, MPU6050_ACCEL_CONFIG, &acce_fs, 1);
    acce_fs = (acce_fs >> 3) & 0x03;
    switch (acce_fs) {
    case ACCE_FS_2G:
        *acce_sensitivity = 16384;
        break;

    case ACCE_FS_4G:
        *acce_sensitivity = 8192;
        break;

    case ACCE_FS_8G:
        *acce_sensitivity = 4096;
        break;

    case ACCE_FS_16G:
        *acce_sensitivity = 2048;
        break;

    default:
        break;
    }
    return ret;
}

/**
 * @brief 获取陀螺仪灵敏度
 * 
 * @param sensor MPU6050设备句柄
 * @param gyro_sensitivity 存储陀螺仪灵敏度的指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取当前配置的陀螺仪量程，并返回对应的灵敏度值。
 * 灵敏度值用于将原始数据转换为实际角速度值（度/秒单位）。
 * 不同量程对应的灵敏度：
 * - ±250°/s: 131 LSB/°/s
 * - ±500°/s: 65.5 LSB/°/s
 * - ±1000°/s: 32.8 LSB/°/s
 * - ±2000°/s: 16.4 LSB/°/s
 */
esp_err_t mpu6050_get_gyro_sensitivity(mpu6050_handle_t sensor, float *const gyro_sensitivity)
{
    esp_err_t ret;
    uint8_t gyro_fs;
    ret = mpu6050_read(sensor, MPU6050_GYRO_CONFIG, &gyro_fs, 1);
    gyro_fs = (gyro_fs >> 3) & 0x03;
    switch (gyro_fs) {
    case GYRO_FS_250DPS:
        *gyro_sensitivity = 131;
        break;

    case GYRO_FS_500DPS:
        *gyro_sensitivity = 65.5;
        break;

    case GYRO_FS_1000DPS:
        *gyro_sensitivity = 32.8;
        break;

    case GYRO_FS_2000DPS:
        *gyro_sensitivity = 16.4;
        break;

    default:
        break;
    }
    return ret;
}

/**
 * @brief 配置MPU6050中断引脚
 * 
 * @param sensor MPU6050设备句柄
 * @param interrupt_configuration 中断配置参数
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数配置MPU6050的中断引脚行为，包括：
 * 1. 中断引脚有效电平（高电平或低电平）
 * 2. 引脚模式（推挽或开漏）
 * 3. 中断锁存行为（脉冲或保持直到清除）
 * 4. 中断清除行为（任意读清除或状态读清除）
 * 同时配置ESP32的GPIO中断类型。
 */
esp_err_t mpu6050_config_interrupts(mpu6050_handle_t sensor, const mpu6050_int_config_t *const interrupt_configuration)
{
    esp_err_t ret = ESP_OK;

    if (NULL == interrupt_configuration) {
        ret = ESP_ERR_INVALID_ARG;
        return ret;
    }

    if (GPIO_IS_VALID_GPIO(interrupt_configuration->interrupt_pin)) {
        // 仅在用户配置中断时设置连接到MPU6050 INT引脚的GPIO
        mpu6050_dev_t *sensor_device = (mpu6050_dev_t *) sensor;
        sensor_device->int_pin = interrupt_configuration->interrupt_pin;
    } else {
        ret = ESP_ERR_INVALID_ARG;
        return ret;
    }

    uint8_t int_pin_cfg = 0x00;

    ret = mpu6050_read(sensor, MPU6050_INTR_PIN_CFG, &int_pin_cfg, 1);

    if (ESP_OK != ret) {
        return ret;
    }

    if (INTERRUPT_PIN_ACTIVE_LOW == interrupt_configuration->active_level) {
        int_pin_cfg |= BIT7;
    }

    if (INTERRUPT_PIN_OPEN_DRAIN == interrupt_configuration->pin_mode) {
        int_pin_cfg |= BIT6;
    }

    if (INTERRUPT_LATCH_UNTIL_CLEARED == interrupt_configuration->interrupt_latch) {
        int_pin_cfg |= BIT5;
    }

    if (INTERRUPT_CLEAR_ON_ANY_READ == interrupt_configuration->interrupt_clear_behavior) {
        int_pin_cfg |= BIT4;
    }

    ret = mpu6050_write(sensor, MPU6050_INTR_PIN_CFG, &int_pin_cfg, 1);

    if (ESP_OK != ret) {
        return ret;
    }

    gpio_int_type_t gpio_intr_type;

    if (INTERRUPT_PIN_ACTIVE_LOW == interrupt_configuration->active_level) {
        gpio_intr_type = GPIO_INTR_NEGEDGE;
    } else {
        gpio_intr_type = GPIO_INTR_POSEDGE;
    }

    gpio_config_t int_gpio_config = {
        .mode = GPIO_MODE_INPUT,
        .intr_type = gpio_intr_type,
        .pin_bit_mask = (BIT0 << interrupt_configuration->interrupt_pin)
    };

    ret = gpio_config(&int_gpio_config);

    return ret;
}

/**
 * @brief 注册MPU6050中断服务例程
 * 
 * @param sensor MPU6050设备句柄
 * @param isr 中断服务函数
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数将用户提供的中断服务例程注册到ESP32的GPIO中断系统。
 * 中断服务函数将在MPU6050产生中断时被调用。
 */
esp_err_t mpu6050_register_isr(mpu6050_handle_t sensor, const mpu6050_isr_t isr)
{
    esp_err_t ret;
    mpu6050_dev_t *sensor_device = (mpu6050_dev_t *) sensor;

    if (NULL == sensor_device) {
        ret = ESP_ERR_INVALID_ARG;
        return ret;
    }

    ret = gpio_isr_handler_add(
              sensor_device->int_pin,
              ((gpio_isr_t) * (isr)),
              ((void *) sensor)
          );

    if (ESP_OK != ret) {
        return ret;
    }

    ret = gpio_intr_enable(sensor_device->int_pin);

    return ret;
}

/**
 * @brief 启用MPU6050中断源
 * 
 * @param sensor MPU6050设备句柄
 * @param interrupt_sources 要启用的中断源位掩码
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数启用指定的MPU6050中断源。
 * 不会禁用未在interrupt_sources中设置的中断。
 * 要启用所有中断，使用MPU6050_ALL_INTERRUPTS作为参数。
 */
esp_err_t mpu6050_enable_interrupts(mpu6050_handle_t sensor, uint8_t interrupt_sources)
{
    esp_err_t ret;
    uint8_t enabled_interrupts = 0x00;

    ret = mpu6050_read(sensor, MPU6050_INTR_ENABLE, &enabled_interrupts, 1);

    if (ESP_OK != ret) {
        return ret;
    }

    if (enabled_interrupts != interrupt_sources) {

        enabled_interrupts |= interrupt_sources;

        ret = mpu6050_write(sensor, MPU6050_INTR_ENABLE, &enabled_interrupts, 1);
    }

    return ret;
}

/**
 * @brief 禁用MPU6050中断源
 * 
 * @param sensor MPU6050设备句柄
 * @param interrupt_sources 要禁用的中断源位掩码
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数禁用指定的MPU6050中断源。
 * 不会启用未在interrupt_sources中设置的中断。
 * 要禁用所有中断，使用MPU6050_ALL_INTERRUPTS作为参数。
 */
esp_err_t mpu6050_disable_interrupts(mpu6050_handle_t sensor, uint8_t interrupt_sources)
{
    esp_err_t ret;
    uint8_t enabled_interrupts = 0x00;

    ret = mpu6050_read(sensor, MPU6050_INTR_ENABLE, &enabled_interrupts, 1);

    if (ESP_OK != ret) {
        return ret;
    }

    if (0 != (enabled_interrupts & interrupt_sources)) {
        enabled_interrupts &= (~interrupt_sources);

        ret = mpu6050_write(sensor, MPU6050_INTR_ENABLE, &enabled_interrupts, 1);
    }

    return ret;
}

/**
 * @brief 获取MPU6050中断状态
 * 
 * @param sensor MPU6050设备句柄
 * @param out_intr_status 存储中断状态的指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取MPU6050的中断状态寄存器。
 * 返回的位掩码表示哪些中断源触发了中断。
 * 中断服务例程可使用此函数确定中断来源。
 */
esp_err_t mpu6050_get_interrupt_status(mpu6050_handle_t sensor, uint8_t *const out_intr_status)
{
    esp_err_t ret;

    if (NULL == out_intr_status) {
        ret = ESP_ERR_INVALID_ARG;
        return ret;
    }

    ret = mpu6050_read(sensor, MPU6050_INTR_STATUS, out_intr_status, 1);

    return ret;
}

/**
 * @brief 检查中断是否为数据就绪中断
 * 
 * @param interrupt_status 中断状态位掩码
 * @return uint8_t 非零值表示是数据就绪中断
 * 
 * 此函数检查给定的中断状态是否包含数据就绪中断。
 * 用于在中断服务例程中确定中断类型。
 */
inline uint8_t mpu6050_is_data_ready_interrupt(uint8_t interrupt_status)
{
    return (MPU6050_DATA_RDY_INT_BIT == (MPU6050_DATA_RDY_INT_BIT & interrupt_status));
}

/**
 * @brief 检查中断是否为I2C主中断
 * 
 * @param interrupt_status 中断状态位掩码
 * @return uint8_t 非零值表示是I2C主中断
 * 
 * 此函数检查给定的中断状态是否包含I2C主中断。
 * 用于在中断服务例程中确定中断类型。
 */
inline uint8_t mpu6050_is_i2c_master_interrupt(uint8_t interrupt_status)
{
    return (uint8_t) (MPU6050_I2C_MASTER_INT_BIT == (MPU6050_I2C_MASTER_INT_BIT & interrupt_status));
}

/**
 * @brief 检查中断是否为FIFO溢出中断
 * 
 * @param interrupt_status 中断状态位掩码
 * @return uint8_t 非零值表示是FIFO溢出中断
 * 
 * 此函数检查给定的中断状态是否包含FIFO溢出中断。
 * 用于在中断服务例程中确定中断类型。
 */
inline uint8_t mpu6050_is_fifo_overflow_interrupt(uint8_t interrupt_status)
{
    return (uint8_t) (MPU6050_FIFO_OVERFLOW_INT_BIT == (MPU6050_FIFO_OVERFLOW_INT_BIT & interrupt_status));
}

/**
 * @brief 获取原始加速度计数据
 * 
 * @param sensor MPU6050设备句柄
 * @param raw_acce_value 存储原始加速度计数据的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取MPU6050的加速度计原始数据（X、Y、Z轴）。
 * 数据以16位有符号整数形式返回，需要根据灵敏度转换为实际加速度值。
 * 读取6个字节的数据（每个轴2个字节）。
 */
esp_err_t mpu6050_get_raw_acce(mpu6050_handle_t sensor, mpu6050_raw_acce_value_t *const raw_acce_value)
{
    uint8_t data_rd[6];
    esp_err_t ret = mpu6050_read(sensor, MPU6050_ACCEL_XOUT_H, data_rd, sizeof(data_rd));

    raw_acce_value->raw_acce_x = (int16_t)((data_rd[0] << 8) + (data_rd[1]));
    raw_acce_value->raw_acce_y = (int16_t)((data_rd[2] << 8) + (data_rd[3]));
    raw_acce_value->raw_acce_z = (int16_t)((data_rd[4] << 8) + (data_rd[5]));
    return ret;
}

/**
 * @brief 获取原始陀螺仪数据
 * 
 * @param sensor MPU6050设备句柄
 * @param raw_gyro_value 存储原始陀螺仪数据的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取MPU6050的陀螺仪原始数据（X、Y、Z轴）。
 * 数据以16位有符号整数形式返回，需要根据灵敏度转换为实际角速度值。
 * 读取6个字节的数据（每个轴2个字节）。
 */
esp_err_t mpu6050_get_raw_gyro(mpu6050_handle_t sensor, mpu6050_raw_gyro_value_t *const raw_gyro_value)
{
    uint8_t data_rd[6];
    esp_err_t ret = mpu6050_read(sensor, MPU6050_GYRO_XOUT_H, data_rd, sizeof(data_rd));

    raw_gyro_value->raw_gyro_x = (int16_t)((data_rd[0] << 8) + (data_rd[1]));
    raw_gyro_value->raw_gyro_y = (int16_t)((data_rd[2] << 8) + (data_rd[3]));
    raw_gyro_value->raw_gyro_z = (int16_t)((data_rd[4] << 8) + (data_rd[5]));

    return ret;
}

/**
 * @brief 获取处理后的加速度计数据
 * 
 * @param sensor MPU6050设备句柄
 * @param acce_value 存储加速度计数据的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数获取经过灵敏度校准的加速度计数据。
 * 首先获取当前灵敏度，然后将原始数据转换为实际加速度值（g单位）。
 * 返回的加速度值已根据当前量程进行缩放。
 */
esp_err_t mpu6050_get_acce(mpu6050_handle_t sensor, mpu6050_acce_value_t *const acce_value)
{
    esp_err_t ret;
    float acce_sensitivity;
    mpu6050_raw_acce_value_t raw_acce;

    ret = mpu6050_get_acce_sensitivity(sensor, &acce_sensitivity);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = mpu6050_get_raw_acce(sensor, &raw_acce);
    if (ret != ESP_OK) {
        return ret;
    }

    acce_value->acce_x = raw_acce.raw_acce_x / acce_sensitivity;
    acce_value->acce_y = raw_acce.raw_acce_y / acce_sensitivity;
    acce_value->acce_z = raw_acce.raw_acce_z / acce_sensitivity;
    return ESP_OK;
}

/**
 * @brief 获取处理后的陀螺仪数据
 * 
 * @param sensor MPU6050设备句柄
 * @param gyro_value 存储陀螺仪数据的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数获取经过灵敏度校准的陀螺仪数据。
 * 首先获取当前灵敏度，然后将原始数据转换为实际角速度值（度/秒单位）。
 * 返回的角速度值已根据当前量程进行缩放。
 */
esp_err_t mpu6050_get_gyro(mpu6050_handle_t sensor, mpu6050_gyro_value_t *const gyro_value)
{
    esp_err_t ret;
    float gyro_sensitivity;
    mpu6050_raw_gyro_value_t raw_gyro;

    ret = mpu6050_get_gyro_sensitivity(sensor, &gyro_sensitivity);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = mpu6050_get_raw_gyro(sensor, &raw_gyro);
    if (ret != ESP_OK) {
        return ret;
    }

    gyro_value->gyro_x = raw_gyro.raw_gyro_x / gyro_sensitivity;
    gyro_value->gyro_y = raw_gyro.raw_gyro_y / gyro_sensitivity;
    gyro_value->gyro_z = raw_gyro.raw_gyro_z / gyro_sensitivity;
    return ESP_OK;
}

/**
 * @brief 获取温度数据
 * 
 * @param sensor MPU6050设备句柄
 * @param temp_value 存储温度数据的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数读取MPU6050的内部温度传感器数据。
 * 温度计算公式：温度(℃) = 原始数据 / 340 + 36.53
 * 读取2个字节的温度数据。
 */
esp_err_t mpu6050_get_temp(mpu6050_handle_t sensor, mpu6050_temp_value_t *const temp_value)
{
    uint8_t data_rd[2];
    esp_err_t ret = mpu6050_read(sensor, MPU6050_TEMP_XOUT_H, data_rd, sizeof(data_rd));
    temp_value->temp = (int16_t)((data_rd[0] << 8) | (data_rd[1])) / 340.00 + 36.53;
    return ret;
}

/**
 * @brief 使用互补滤波器计算滚转和俯仰角
 * 
 * @param sensor MPU6050设备句柄
 * @param acce_value 加速度计数据
 * @param gyro_value 陀螺仪数据
 * @param complimentary_angle 存储计算出的角度的结构体指针
 * @return esp_err_t 操作结果，ESP_OK表示成功
 * 
 * 此函数使用互补滤波器结合加速度计和陀螺仪数据计算设备的滚转(roll)和俯仰(pitch)角。
 * 
 * 算法原理：
 * 1. 加速度计：通过atan2函数计算角度，提供长期稳定但受振动影响的角度估计
 * 2. 陀螺仪：通过积分角速度计算角度变化，提供短期精确但会漂移的角度估计
 * 3. 互补滤波器：使用权重ALPHA(0.99)结合两者优点
 *    - 陀螺仪权重：ALPHA (99%)
 *    - 加速度计权重：1-ALPHA (1%)
 * 
 * 第一次调用时，使用加速度计数据初始化角度，并启动计时器。
 * 后续调用计算时间差，更新角度估计。
 * 
 * 注意：此函数假设设备Z轴指向重力方向，X轴指向前进方向。
 */
esp_err_t mpu6050_complimentory_filter(mpu6050_handle_t sensor, const mpu6050_acce_value_t *const acce_value,
                                       const mpu6050_gyro_value_t *const gyro_value, complimentary_angle_t *const complimentary_angle)
{
    float acce_angle[2];
    float gyro_angle[2];
    float gyro_rate[2];
    mpu6050_dev_t *sens = (mpu6050_dev_t *) sensor;

    sens->counter++;
    if (sens->counter == 1) {
        // 第一次调用：使用加速度计数据初始化角度
        acce_angle[0] = (atan2(acce_value->acce_y, acce_value->acce_z) * RAD_TO_DEG);
        acce_angle[1] = (atan2(acce_value->acce_x, acce_value->acce_z) * RAD_TO_DEG);
        complimentary_angle->roll = acce_angle[0];
        complimentary_angle->pitch = acce_angle[1];
        gettimeofday(sens->timer, NULL);
        return ESP_OK;
    }

    struct timeval now, dt_t;
    gettimeofday(&now, NULL);
    timersub(&now, sens->timer, &dt_t);
    sens->dt = (float) (dt_t.tv_sec) + (float)dt_t.tv_usec / 1000000;
    gettimeofday(sens->timer, NULL);

    // 计算加速度计角度
    acce_angle[0] = (atan2(acce_value->acce_y, acce_value->acce_z) * RAD_TO_DEG);
    acce_angle[1] = (atan2(acce_value->acce_x, acce_value->acce_z) * RAD_TO_DEG);

    // 计算陀螺仪角度变化
    gyro_rate[0] = gyro_value->gyro_x;
    gyro_rate[1] = gyro_value->gyro_y;
    gyro_angle[0] = gyro_rate[0] * sens->dt;
    gyro_angle[1] = gyro_rate[1] * sens->dt;

    // 应用互补滤波器
    complimentary_angle->roll = (ALPHA * (complimentary_angle->roll + gyro_angle[0])) + ((1 - ALPHA) * acce_angle[0]);
    complimentary_angle->pitch = (ALPHA * (complimentary_angle->pitch + gyro_angle[1])) + ((1 - ALPHA) * acce_angle[1]);

    return ESP_OK;
}
