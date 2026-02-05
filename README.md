# ESP32 MPU6050 驱动库 (Espressif MPU6050 Modified)

[English](#english-version) | [中文](#中文版本)

---

## 中文版本

### 项目概述

这是一个针对乐鑫官方 MPU6050 驱动组件的修改版本，主要进行了以下改进：
1. **汉化**：所有注释和文档已翻译为中文
2. **适配 IDF 5.x**：转向对最新 `i2c_master` 驱动库的支持
3. **模块化设计**：将项目拆分为多个独立组件，便于二次开发

### 项目结构

```
espressif_mpu6050_mod/
├── README.md                    # 项目说明文档
├── LICENSE                      # GPL v3 许可证
├── mpu6050.c                    # MPU6050 使用案例（主示例）
├── mpu6050.h                    # MPU6050 示例头文件
├── esp_mpu6050/                 # 修改后的官方驱动
│   ├── esp_mpu6050.c           # MPU6050 驱动实现
│   └── esp_mpu6050.h           # MPU6050 驱动头文件
├── mil/                         # 微惯性测量单元库（姿态解算）
│   ├── micro_imu_lib.c         # IMU 库实现
│   └── micro_imu_lib.h         # IMU 库头文件
└── sp/                          # 二次开发支持库
    ├── sp_iic.c                # I2C 封装库
    └── sp_iic.h                # I2C 封装头文件
```

### 组件说明

#### 1. `esp_mpu6050` - 官方驱动修改版
- **来源**：基于乐鑫官方组件 [espressif/mpu6050](https://components.espressif.com/components/espressif/mpu6050/versions/1.2.1/readme)
- **修改内容**：
  - 适配 ESP-IDF 5.x 的 `i2c_master` API
  - 完整的中文注释和文档
  - 支持所有 MPU6050 功能（加速度计、陀螺仪、温度、中断等）
- **主要功能**：
  - MPU6050 设备创建和初始化
  - 加速度计和陀螺仪数据读取
  - 中断配置和处理
  - 温度读取
  - 互补滤波器姿态解算

#### 2. `mil` - 微惯性测量单元库 (Micro IMU Library)
- **功能**：轻量级姿态解算库
- **特性**：
  - 四元数姿态表示
  - 欧拉角计算（横滚、俯仰、偏航）
  - 旋转矩阵转换
  - 绝对坐标系加速度计算
  - 实时姿态解算
- **数据结构**：
  ```c
  typedef struct {
      float ax, ay, az;    // 加速度 (m/s²)
      float gx, gy, gz;    // 角速度 (rad/s)
      float time;          // 时间戳 (s)
  } MIL_IMU_t;
  ```

#### 3. `sp` - 二次开发支持库 (Support Library)
- **目的**：简化二次开发，提供常用功能封装
- **当前功能**：
  - I2C 总线管理封装
  - 设备添加/删除简化接口
  - 数据传输封装
- **特点**：
  - 统一的错误处理（SP_OK/SP_FAIL）
  - 简化的 API 设计
  - 支持默认 I2C0 总线配置

#### 4. `mpu6050` - 使用案例
- **功能**：完整的 MPU6050 应用示例
- **特性**：
  - 自动初始化 MPU6050 和 I2C 总线
  - 创建独立任务进行实时姿态解算
  - 提供简单的 API 获取姿态角
- **使用方式**：
  ```c
  // 初始化 MPU6050 任务
  mpu6050_task_init();
  
  // 获取姿态角
  float roll, pitch, yaw;
  mpu6050_get_attu(&roll, &pitch, &yaw);
  ```

### 快速开始

#### 环境要求
- ESP-IDF 5.x 或更高版本
- ESP32 系列开发板
- MPU6050 传感器模块

#### 安装步骤

1. **克隆项目**：
   ```bash
   git clone https://github.com/Dreams-Possible/espressif_mpu6050_mod.git
   cd espressif_mpu6050_mod
   ```

2. **配置项目**：
   ```bash
   idf.py menuconfig
   ```
   - 在 `Component config` → `I2C` 中配置 I2C 参数
   - 根据实际硬件连接配置 GPIO 引脚

3. **编译和烧录**：
   ```bash
   idf.py build
   idf.py -p PORT flash monitor
   ```

#### 硬件连接
```
MPU6050    ESP32
VCC    →   3.3V
GND    →   GND
SCL    →   GPIO 22 (默认)
SDA    →   GPIO 21 (默认)
INT    →   可选中断引脚
```

### API 使用示例

#### 基本使用
```c
#include "mpu6050.h"

void app_main(void)
{
    // 初始化 MPU6050 任务
    if (mpu6050_task_init() != SP_OK) {
        printf("MPU6050 初始化失败\n");
        return;
    }
    
    // 主循环中获取姿态数据
    while (1) {
        float roll, pitch, yaw;
        mpu6050_get_attu(&roll, &pitch, &yaw);
        
        printf("姿态角: Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f°\n", 
               roll, pitch, yaw);
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
```

#### 高级使用（直接使用底层驱动）
```c
#include "esp_mpu6050/esp_mpu6050.h"
#include "sp/sp_iic.h"

void app_main(void)
{
    // 初始化 I2C 总线
    i2c_master_bus_handle_t bus = sp_iic0_bus_get();
    
    // 创建 MPU6050 设备
    mpu6050_handle_t mpu = mpu6050_create(bus, MPU6050_I2C_ADDRESS, 400000);
    
    // 配置量程
    mpu6050_config(mpu, ACCE_FS_4G, GYRO_FS_500DPS);
    
    // 唤醒设备
    mpu6050_wake_up(mpu);
    
    // 读取数据
    mpu6050_acce_value_t acce;
    mpu6050_gyro_value_t gyro;
    
    mpu6050_get_acce(mpu, &acce);
    mpu6050_get_gyro(mpu, &gyro);
    
    printf("加速度: X=%.2f, Y=%.2f, Z=%.2f m/s²\n", 
           acce.acce_x, acce.acce_y, acce.acce_z);
    printf("角速度: X=%.2f, Y=%.2f, Z=%.2f rad/s\n", 
           gyro.gyro_x, gyro.gyro_y, gyro.gyro_z);
    
    // 清理资源
    mpu6050_delete(mpu);
}
```

### 配置选项

#### MPU6050 量程配置
```c
// 加速度计量程
ACCE_FS_2G   // ±2g
ACCE_FS_4G   // ±4g
ACCE_FS_8G   // ±8g
ACCE_FS_16G  // ±16g

// 陀螺仪量程
GYRO_FS_250DPS   // ±250°/s
GYRO_FS_500DPS   // ±500°/s
GYRO_FS_1000DPS  // ±1000°/s
GYRO_FS_2000DPS  // ±2000°/s
```

#### I2C 配置
默认配置在 `sp_iic.c` 中：
- I2C 端口：`I2C_NUM_0`
- SCL 引脚：`GPIO_NUM_22`
- SDA 引脚：`GPIO_NUM_21`
- 时钟频率：`400kHz`

可通过修改源码或使用 `sp_iic_bus_init()` 自定义配置。

### 故障排除

#### 常见问题
1. **I2C 通信失败**
   - 检查硬件连接
   - 确认上拉电阻已连接
   - 验证 GPIO 配置正确

2. **姿态解算不准确**
   - 确保传感器水平放置进行校准
   - 检查量程配置是否合适
   - 验证采样频率是否足够

3. **编译错误**
   - 确认 ESP-IDF 版本为 5.x
   - 检查组件依赖关系
   - 清理并重新编译：`idf.py fullclean`

#### 调试建议
- 启用 I2C 调试日志：`idf.py menuconfig` → `Component config` → `Log output` → `I2C debug log level`
- 使用逻辑分析仪检查 I2C 波形
- 验证电源电压稳定（3.3V）

### 贡献指南

欢迎提交 Issue 和 Pull Request！

1. Fork 本仓库
2. 创建功能分支：`git checkout -b feature/your-feature`
3. 提交更改：`git commit -m 'Add some feature'`
4. 推送到分支：`git push origin feature/your-feature`
5. 提交 Pull Request

### 许可证

本项目采用 **GNU General Public License v3.0** 许可证。
详见 [LICENSE](LICENSE) 文件。

### 致谢

- 乐鑫官方 MPU6050 驱动组件
- 所有贡献者和用户
- 开源社区的支持

### 联系方式

- GitHub: [Dreams-Possible](https://github.com/Dreams-Possible)
- Issues: [项目 Issues](https://github.com/Dreams-Possible/espressif_mpu6050_mod/issues)

---

## English Version

### Project Overview

This is a modified version of the official Espressif MPU6050 driver component with the following improvements:
1. **Chinese Localization**: All comments and documentation translated to Chinese
2. **IDF 5.x Compatibility**: Adapted to support the latest `i2c_master` driver library
3. **Modular Design**: Project split into independent components for easier secondary development

### Project Structure

```
espressif_mpu6050_mod/
├── README.md                    # Project documentation
├── LICENSE                      # GPL v3 License
├── mpu6050.c                    # MPU6050 usage example (main demo)
├── mpu6050.h                    # MPU6050 example header
├── esp_mpu6050/                 # Modified official driver
│   ├── esp_mpu6050.c           # MPU6050 driver implementation
│   └── esp_mpu6050.h           # MPU6050 driver header
├── mil/                         # Micro IMU Library (attitude estimation)
│   ├── micro_imu_lib.c         # IMU library implementation
│   └── micro_imu_lib.h         # IMU library header
└── sp/                          # Support library for secondary development
    ├── sp_iic.c                # I2C wrapper library
    └── sp_iic.h                # I2C wrapper header
```

### Component Description

#### 1. `esp_mpu6050` - Modified Official Driver
- **Source**: Based on official Espressif component [espressif/mpu6050](https://components.espressif.com/components/espressif/mpu6050/versions/1.2.1/readme)
- **Modifications**:
  - Adapted for ESP-IDF 5.x `i2c_master` API
  - Complete Chinese comments and documentation
  - Support for all MPU6050 features (accelerometer, gyroscope, temperature, interrupts, etc.)
- **Main Features**:
  - MPU6050 device creation and initialization
  - Accelerometer and gyroscope data reading
  - Interrupt configuration and handling
  - Temperature reading
  - Complementary filter for attitude estimation

#### 2. `mil` - Micro IMU Library
- **Function**: Lightweight attitude estimation library
- **Features**:
  - Quaternion attitude representation
  - Euler angle calculation (roll, pitch, yaw)
  - Rotation matrix conversion
  - Absolute coordinate system acceleration calculation
  - Real-time attitude estimation
- **Data Structure**:
  ```c
  typedef struct {
      float ax, ay, az;    // Acceleration (m/s²)
      float gx, gy, gz;    // Angular velocity (rad/s)
      float time;          // Timestamp (s)
  } MIL_IMU_t;
  ```

#### 3. `sp` - Support Library for Secondary Development
- **Purpose**: Simplify secondary development with common function wrappers
- **Current Features**:
  - I2C bus management wrapper
  - Simplified device add/remove interface
  - Data transfer wrapper
- **Characteristics**:
  - Unified error handling (SP_OK/SP_FAIL)
  - Simplified API design
  - Support for default I2C0 bus configuration

#### 4. `mpu6050` - Usage Example
- **Function**: Complete MPU6050 application example
- **Features**:
  - Automatic MPU6050 and I2C bus initialization
  - Creates independent task for real-time attitude estimation
  - Provides simple API to get attitude angles
- **Usage**:
  ```c
  // Initialize MPU6050 task
  mpu6050_task_init();
  
  // Get attitude angles
  float roll, pitch, yaw;
  mpu6050_get_attu(&roll, &pitch, &yaw);
  ```

### Quick Start

#### Requirements
- ESP-IDF 5.x or later
- ESP32 series development board
- MPU6050 sensor module

#### Installation Steps

1. **Clone the project**:
   ```bash
   git clone https://github.com/Dreams-Possible/espressif_mpu6050_mod.git
   cd espressif_mpu6050_mod
   ```

2. **Configure the project**:
   ```bash
   idf.py menuconfig
   ```
   - Configure I2C parameters in `Component config` → `I2C`
   - Configure GPIO pins according to actual hardware connections

3. **Build and flash**:
   ```bash
   idf.py build
   idf.py -p PORT flash monitor
   ```

#### Hardware Connection
```
MPU6050    ESP32
VCC    →   3.3V
GND    →   GND
SCL    →   GPIO 22 (default)
SDA    →   GPIO 21 (default)
INT    →   Optional interrupt pin
```

### API Usage Examples

#### Basic Usage
```c
#include "mpu6050.h"

void app_main(void)
{
    // Initialize MPU6050 task
    if (mpu6050_task_init() != SP_OK) {
        printf("MPU6050 initialization failed\n");
        return;
    }
    
    // Get attitude data in main loop
    while (1) {
        float roll, pitch, yaw;
        mpu6050_get_attu(&roll, &pitch, &yaw);
        
        printf("Attitude: Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f°\n", 
               roll, pitch, yaw);
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
```

#### Advanced Usage (Using Low-level Driver)
```c
#include "esp_mpu6050/esp_mpu6050.h"
#include "sp/sp_iic.h"

void app_main(void)
{
    // Initialize I2C bus
    i2c_master_bus_handle_t bus = sp_iic0_bus_get();
    
    // Create MPU6050 device
    mpu6050_handle_t mpu = mpu6050_create(bus, MPU6050_I2C_ADDRESS, 400000);
    
    // Configure ranges
    mpu6050_config(mpu, ACCE_FS_4G, GYRO_FS_500DPS);
    
    // Wake up device
    mpu6050_wake_up(mpu);
    
    // Read data
    mpu6050_acce_value_t acce;
    mpu6050_gyro_value_t gyro;
    
    mpu6050_get_acce(mpu, &acce);
    mpu6050_get_gyro(mpu, &gyro);
    
    printf("Acceleration: X=%.2f, Y=%.2f, Z=%.2f m/s²\n", 
           acce.acce_x, acce.acce_y, acce.acce_z);
    printf("Angular velocity: X=%.2f, Y=%.2f, Z=%.2f rad/s\n", 
           gyro.gyro_x, gyro.gyro_y, gyro.gyro_z);
    
    // Clean up resources
    mpu6050_delete(mpu);
}
```

### Configuration Options

#### MPU6050 Range Configuration
```c
// Accelerometer ranges
ACCE_FS_2G   // ±2g
ACCE_FS_4G   // ±4g
ACCE_FS_8G   // ±8g
ACCE_FS_16G  // ±16g

// Gyroscope ranges
GYRO_FS_250DPS   // ±250°/s
GYRO_FS_500DPS   // ±500°/s
GYRO_FS_1000DPS  // ±1000°/s
GYRO_FS_2000DPS  // ±2000°/s
```

#### I2C Configuration
Default configuration in `sp_iic.c`:
- I2C port: `I2C_NUM_0`
- SCL pin: `GPIO_NUM_22`
- SDA pin: `GPIO_NUM_21`
- Clock frequency: `400kHz`

Can be customized by modifying source code or using `sp_iic_bus_init()`.

### Troubleshooting

#### Common Issues
1. **I2C Communication Failure**
   - Check hardware connections
   - Ensure pull-up resistors are connected
   - Verify GPIO configuration is correct

2. **Inaccurate Attitude Estimation**
   - Ensure sensor is placed horizontally for calibration
   - Check if range configuration is appropriate
   - Verify sampling frequency is sufficient

3. **Compilation Errors**
   - Confirm ESP-IDF version is 5.x
   - Check component dependencies
   - Clean and rebuild: `idf.py fullclean`

#### Debugging Suggestions
- Enable I2C debug logs: `idf.py menuconfig` → `Component config` → `Log output` → `I2C debug log level`
- Use logic analyzer to check I2C waveforms
- Verify power supply voltage is stable (3.3V)

### Contributing

Issues and Pull Requests are welcome!

1. Fork this repository
2. Create a feature branch: `git checkout -b feature/your-feature`
3. Commit your changes: `git commit -m 'Add some feature'`
4. Push to the branch: `git push origin feature/your-feature`
5. Submit a Pull Request

### License

This project is licensed under the **GNU General Public License v3.0**.
See the [LICENSE](LICENSE) file for details.

### Acknowledgments

- Official Espressif MPU6050 driver component
- All contributors and users
- Support from the open source community

### Contact

- GitHub: [Dreams-Possible](https://github.com/Dreams-Possible)
- Issues: [Project Issues](https://github.com/Dreams-Possible/espressif_mpu6050_mod/issues)
