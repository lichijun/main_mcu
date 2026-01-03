手头有一块OpenCTR运控板，搭载了STM32F103RCT6主控芯片以及imu、编码器等板载资源。本项目作为运控版的mcu软件，目前实现了imu原始数据的读取以及和esp32的数据通信。

本项目基于cubeMX+arm_gcc工具链，mcu架构参考了湖南大学跃鹿RM团队的basic_framework：

[basic_framework: Hey this is the basic frame work for robomaster standard infantry Robots! enjoy using it, have fun developing Robot with us](https://gitee.com/hnuyuelurm/basic_framework)