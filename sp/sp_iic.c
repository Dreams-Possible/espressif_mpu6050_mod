#include"sp_iic.h"

// //依赖
// #include<string.h>

//配置
#define SP_IIC0_DEV I2C_NUM_0
#define SP_IIC0_SCL_PIN 2
#define SP_IIC0_SDA_PIN 3

//IIC0数据
typedef struct iic0_data_t
{
    i2c_master_bus_handle_t bus_handle;
}iic0_data_t;
static iic0_data_t*iic0_data=NULL;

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

//IIC总线初始化
i2c_master_bus_handle_t sp_iic_bus_init(i2c_port_num_t port_num, gpio_num_t scl_pin, gpio_num_t sda_pin)
{
    i2c_master_bus_config_t bus_config={
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = port_num,
        .scl_io_num = scl_pin,
        .sda_io_num = sda_pin,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle = NULL;
    i2c_new_master_bus(&bus_config, &bus_handle);
    return bus_handle;
}

//IIC总线反初始化
sp_t sp_iic_bus_deinit(i2c_master_bus_handle_t bus)
{
    if(i2c_del_master_bus(bus)!= ESP_OK)
    {
        return SP_FAIL;
    }
    return SP_OK;
}

//IIC添加设备
i2c_master_dev_handle_t sp_iic_add_dev(i2c_master_bus_handle_t bus, u16 dev_addr, u16 dev_speed)
{
    i2c_device_config_t dev_config={
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = dev_speed,
    };
    i2c_master_dev_handle_t dev_handle = NULL;
    i2c_master_bus_add_device(bus, &dev_config, &dev_handle);
    return dev_handle;
}

//IIC删除设备
sp_t sp_iic_remove_dev(i2c_master_dev_handle_t dev)
{
    if(i2c_master_bus_rm_device(dev)!= ESP_OK)
    {
        return SP_FAIL;
    }
    return SP_OK;
}

//IIC传输数据
sp_t sp_iic_trans(i2c_master_dev_handle_t dev, u8* tx_data, u32 tx_len, u8* rx_data, u32 rx_len)
{
    esp_err_t ret = ESP_OK;
    if(tx_len > 0 && rx_len > 0)
    {
        //先写后读模式
        ret = i2c_master_transmit_receive(dev, tx_data, tx_len, rx_data, rx_len, -1);
    }
    else if(tx_len > 0)
    {
        //只写模式
        ret = i2c_master_transmit(dev, tx_data, tx_len, -1);
    }
    else if(rx_len > 0)
    {
        //只读模式
        ret = i2c_master_receive(dev, rx_data, rx_len, -1);
    }
    else
    {
        //无效参数
        SP_LOG("invalid parameters");
        return SP_FAIL;
    }
    if(ret != ESP_OK)
    {
        SP_LOG("transmit fail");
        return SP_FAIL;
    }
    return SP_OK;
}

//IIC0总线初始化
sp_t sp_iic0_bus_init()
{
    //申请内存
    iic0_data = malloc(sizeof(iic0_data_t));
    if(!iic0_data)
    {
        SP_LOG("mem err");
        return SP_FAIL;
    }
    memset(iic0_data, 0, sizeof(iic0_data_t));
    //初始化总线
    iic0_data->bus_handle = sp_iic_bus_init(SP_IIC0_DEV,SP_IIC0_SCL_PIN,SP_IIC0_SDA_PIN);
    if(!iic0_data->bus_handle)
    {
        free(iic0_data);
        SP_LOG("bus err");
        return SP_FAIL;
    }
    return SP_OK;
}

//IIC0总线反初始化
sp_t sp_iic0_bus_deinit()
{
    //反初始化总线
    if(sp_iic_bus_deinit(iic0_data->bus_handle)!= SP_OK)
    {
        return SP_FAIL;
    }
    //释放内存
    free(iic0_data);
    return SP_OK;
}

//IIC0总线获取
i2c_master_bus_handle_t sp_iic0_bus_get()
{
    return iic0_data->bus_handle;
}
