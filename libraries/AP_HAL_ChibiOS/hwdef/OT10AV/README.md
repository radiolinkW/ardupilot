# OT10AV1 — ArduCopter 4.6.3 定制固件

基于官方 Copter-4.6.3（92b0cd788e），不是官方已验证的板型发布版本。
源码：/home/chao/ardupilot-ot10av-copter4.6.3
分支：ot10av-copter-4.6.3。修改保留在工作区，source-changes.patch 含源码及引导程序。
原 /home/chao/ardupilot 项目未用于直接修改。

## 刷机文件
- arducopter_with_bl.hex：首次从 INAV 转入时使用，包含 OT10AV 专用引导程序与应用。
  使用 STM32CubeProgrammer 经 DFU 或 SWD 按 HEX 内置地址烧录；先备份原固件和参数。
- arducopter.apj：已有本包 OT10AV 引导程序后，用 Mission Planner“加载自定义固件”升级。
- arducopter.bin：仅应用，起始地址 0x08010000，不能按裸机地址 0x08000000 烧录。
- AP_Bootloader.bin/.hex：独立引导程序，起始地址 0x08000000，通常无需单独使用。
本板 board_id=65000 为本地开发编号，未获上游分配，不要作为其他板型强制刷写。
ROM DFU 不执行本固件喂狗代码。如果外部看门狗导致 DFU 周期性复位，应通过硬件禁用看门狗或使用适当的 SWD 烧录流程；仅刷应用不能解决旧引导程序不喂狗问题。

## 硬件配置
- STM32F405，8 MHz 晶振。
- LSM6DSK320X：SPI1，CS PA4，识别 WHO_AM_I=0x75；移植较新 ArduPilot LSM6DSV 驱动并适配 320X。
  驱动参考提交 9763a999eb；寄存器依据 ST lsm6dsk320x-pid 校对。
  ±16g、±2000°/s；方向暂沿用 ArduPilot SpeedyBee WING 的 ROTATION_ROLL_180_YAW_270。
  必须拆桨，用地面站确认实际向前俯仰、向右横滚、转向都与姿态显示一致，再做校准。
- PA8：STWD100NYWY3F 外部看门狗，100 ms 翻转。应用、引导等待、Flash 擦除期间均有喂狗路径。
  F405 单 bank 擦除阶段的喂狗代码在 SRAM 运行；实际复位/上传/保存参数仍需实测。
- PWM1..10：PB7、PB6、PB0、PB1、PC8、PC9、PB14、PA15、PB10、PB11。
- PB15：PON，启动默认 LOW，RELAY2 / GPIO82；LOW 是否代表关断需依据电路实测。
- PC13：电源控制，启动默认 LOW，RELAY1 / GPIO81。
- PC0：电池电压 ADC10；PC1：电流 ADC11。继承 11.05 电压倍率及 50 A/V 电流比例，未经本板校准。
- PC4：模拟 RSSI ADC14；PC5：模拟空速 ADC15。
- 气压计：DPS310（0x76/0x77）及 SPL06（0x76）探测；保留 SD 卡、模拟 OSD、外置 I2C 罗盘支持。
- USART1 默认 RCIN（CRSF/ELRS），USART3 默认 GPS，USART6 默认 MAVLink2/115200。
  以上是串口硬件编号；SERIAL4 默认禁用，USB 用于地面站。

## 首次配置和地面检查
不要直接导入 INAV 参数。根据实际机架设置 FRAME_CLASS / FRAME_TYPE，并检查每路 SERVOx_FUNCTION。
ArduPilot 的电机编号与 INAV 不应假定一致，必须拆桨逐路验证电机顺序和方向。
校准加速度计、罗盘、遥控器、电池电压/电流，设置失控保护及返航参数。
未将十路全部预设为 DShot；协议与定时器分组需结合实际电调测试。
可选模拟 RSSI：RSSI_TYPE=1，RSSI_ANA_PIN=14，RSSI_PIN_LOW=0，RSSI_PIN_HIGH=3.3；实际端点按接收机调整。
空速默认未启用。模拟传感器可选 ARSPD_TYPE=2、ARSPD_PIN=15，但 AIR 接口到 MCU 有 2 倍放大，必须按真实传感器传递函数校准零点和比例，不能直接认定显示值正确；MCU 输入不能超过 3.3 V。
PON 和 PC13 没有默认分配遥控开关；确认电平作用后再设置继电器开关。
检查冷启动、USB 重连、保存参数、重启、上传、IMU 健康、OSD 和所有使用的输出。
本包已完成编译和主机模拟驱动测试，尚未连接实板验证或试飞，不能视为可直接飞行版本。

## 构建与验证
工具链：GNU Arm Embedded 10-2020-q4-major。
./waf configure --board OT10AV --bootloader --no-submodule-update --Werror
./waf bootloader -j4
cp build/OT10AV/bin/AP_Bootloader.bin Tools/bootloaders/OT10AV_bl.bin
./waf configure --board OT10AV --no-submodule-update --Werror
./waf copter -j4
python3 Tools/scripts/test_ot10av_imu.py

两个构建通过；应用 Flash 使用 912768 B，剩余 70256 B。
驱动主机测试覆盖 ID、复位顺序和超时、量程/ODR、FIFO 解析/溢出/边界、SPI 失败、方向传递及温度。
已检查应用与引导程序擦除喂狗函数位于 SRAM，函数内部不调用 Flash 代码。
已校验 APJ 解压内容与 BIN 一致；合并 HEX 校验和与引导程序/应用地址内容一致。
SHA256SUMS 用于核对文件复制完整性。
