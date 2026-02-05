#pragma once

//SP库支持
#include"sp/sp_sys.h"

//MPU6050初始化
sp_t mpu6050_init();
//MPU6050读取ID
sp_t mpu6050_read_id(u8* id);
//MPU6050任务初始化
sp_t mpu6050_task_init();
//MPU6050获取姿态角
void mpu6050_get_attu(float*roll,float*pitch,float*yaw);
