#pragma once

//SP库支持
#include"sp_sys.h"

//依赖
#include"driver/i2c_master.h"

//IIC总线初始化
i2c_master_bus_handle_t sp_iic_bus_init(i2c_port_num_t port_num, gpio_num_t scl_pin, gpio_num_t sda_pin);
//IIC总线反初始化
sp_t sp_iic_bus_deinit(i2c_master_bus_handle_t bus);
//IIC添加设备
i2c_master_dev_handle_t sp_iic_add_dev(i2c_master_bus_handle_t bus, u16 dev_addr, u16 dev_speed);
//IIC删除设备
sp_t sp_iic_remove_dev(i2c_master_dev_handle_t dev);
//IIC传输数据
sp_t sp_iic_trans(i2c_master_dev_handle_t dev, u8* tx_data, u32 tx_len, u8* rx_data, u32 rx_len);
//IIC0总线初始化
sp_t sp_iic0_bus_init();
//IIC0总线反初始化
sp_t sp_iic0_bus_deinit();
//IIC0总线获取
i2c_master_bus_handle_t sp_iic0_bus_get();
