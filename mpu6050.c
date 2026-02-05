#include "mpu6050.h"

//依赖
#include "esp_mpu6050/esp_mpu6050.h"
#include "sp/sp_iic.h"
#include "mil/micro_imu_lib.h"
#include "esp_timer.h"
#include <math.h>
// #include "driver/i2c.h"

//参数定义
#define MPU6050_IIC_BUS I2C_NUM_0

//MPU6050数据
typedef struct mpu6050_data_t
{
    mpu6050_handle_t mpu6050_handle;
    MIL_Handle_t imu_handle;
}mpu6050_data_t;
static mpu6050_data_t mpu6050_data={0};

//MPU6050初始化
sp_t mpu6050_init();
//MPU6050读取ID
sp_t mpu6050_read_id(u8* id);
//MPU6050任务初始化
sp_t mpu6050_task_init();
//IMU解算任务
static void imu_task(void*arg);
//MPU6050获取姿态角
void mpu6050_get_attu(float*roll,float*pitch,float*yaw);

//MPU6050初始化
sp_t mpu6050_init()
{
    mpu6050_data.mpu6050_handle = mpu6050_create(sp_iic0_bus_get(), MPU6050_I2C_ADDRESS, 400*1000);
    if(!mpu6050_data.mpu6050_handle)
    {
        return SP_FAIL;
    }
    if(mpu6050_config(mpu6050_data.mpu6050_handle, ACCE_FS_4G, GYRO_FS_500DPS)!=ESP_OK)
    {
        return SP_FAIL;
    }
    if(mpu6050_wake_up(mpu6050_data.mpu6050_handle) != ESP_OK)
    {
        return SP_FAIL;
    }
    return SP_OK;
}

//MPU6050读取ID
sp_t mpu6050_read_id(u8* id)
{
    if(mpu6050_get_deviceid(mpu6050_data.mpu6050_handle, id)!=ESP_OK)
    {
        return SP_FAIL;
    }
    return SP_OK;
}

//MPU6050任务初始化
sp_t mpu6050_task_init()
{
    //初始化MPU6050
    if(mpu6050_init()!=SP_OK)
    {
        return SP_FAIL;
    }
    //初始化IMU解算句柄
    mil_handle_init(&mpu6050_data.imu_handle);
    //创建IMU解算任务
    if(xTaskCreate(imu_task,"imu_task",1024*8,NULL,6,NULL)!=pdPASS)
    {
        return SP_FAIL;
    }
    return SP_OK;
}

//IMU解算任务
static void imu_task(void*arg)
{
    mpu6050_acce_value_t acce={0};
    mpu6050_gyro_value_t gyro={0};
    while (1)
    {
        if(mpu6050_get_acce(mpu6050_data.mpu6050_handle, &acce)!=ESP_OK)
        {
            continue;
        }
        if(mpu6050_get_gyro(mpu6050_data.mpu6050_handle, &gyro)!=ESP_OK)
        {
            continue;
        }
        float time=esp_timer_get_time();
        //解算数据
        // mil_get_imu(&mpu6050_data.imu_handle,gyro.gyro_x*9.8,gyro.gyro_y*9.8,gyro.gyro_z*9.8,acce.acce_x*0.01745,acce.acce_y*0.01745,acce.acce_z*0.01745,time/1000000.0);
        mil_get_imu(&mpu6050_data.imu_handle,gyro.gyro_x*0.01745,gyro.gyro_y*0.01745,gyro.gyro_z*0.01745,acce.acce_x*9.8,acce.acce_y*9.8,acce.acce_z*9.8,time/1000000.0);
        mil_while_run(&mpu6050_data.imu_handle);
        SP_DELAY(1);
    }
}

//MPU6050获取姿态角
void mpu6050_get_attu(float*roll,float*pitch,float*yaw)
{
    mil_get_ang(&mpu6050_data.imu_handle,roll,pitch,yaw);
}
