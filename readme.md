

# 简介
   本程序使用C++在Linux环境编写、运行，通过USB2FDCAN模块控制6个zsi电机


# 前期准备
本程序需要与MeowRobotics USB2FDCAN模块配合使用,注意不要买成USB2CAN，请准备好模块与模块说明书、模块SDK，`并按照说明书使用install.sh文件安装USB2FDCAN规则文件，或手动安装规则文件，安装方法：`
1. 进入项目目录下的can文件夹
```bash
cd USB2FDCAN-Demo-Zsibot/can
```
2. 复制规则文件usb_can.rules 到/etc/udev/rules.d/
```bash
sudo cp usb_can.rules /etc/udev/rules.d/
```
3. 运行下面的命令，使udev规则生效
```bash
sudo udevadm trigger
```


4. 电机注意事项：
>注意电机线序
>使用前请提前开启电机120欧电阻，否则无法正常工作。

```USB转2路FDCAN模块购买地址：```

https://e.tb.cn/h.RYk3qBV9viRttK8?tk=ZF8J5sK3VJOHU926

```说明书以及SDK下载地址：```

https://pan.baidu.com/s/1EwYDNQ0jMKyTSvJEEcj6aw?pwd=10ob




# 安装
1. 克隆仓库到本地 :
```bash
git clone https://github.com/SOULDE-Studio/USB2FDCAN-Demo-Zsibot.git
```
2. 进入项目目录 :
```bash
cd USB2FDCAN-Demo-Zsibot
```
3. 编译项目 :
```bash
mkdir build
cd build
cmake ..
make
```
4. 运行项目 :
```bash
./can_code
```


# 注意事项
1. 本程序使用的两个USB2FDCAN模块其设备名称分别为USB2CAN0、USB2CAN1
2. 若还需要拓展多个USB2FDCAN模块，可在本程序基础上进行修改，一个电脑最多拓展4个模块即8路CAN总线。
3. 在同一模块的同一条CAN总线发送的控制命令间隔不应小于160us，可以交错发送不同CAN总线上的控制

# 拓展
> 若想要以本项目开发四足机器人，可配合强化学习训练代码、强化学习部署代码使用，相关开源库地址如下：
> 
> ```isaaclab训练代码地址： ```https://github.com/fan-ziqi/robot_lab
> 
>  ```仿真、实物部署代码地址： ```https://github.com/fan-ziqi/rl_sar
> 
>  ```相关机器人展示视频链接：``` https://www.bilibili.com/video/BV17oPEeHEfM/?share_source=copy_web&vd_source=97170e52311d304767c925aed213e556


# 引用说明

Please cite the following if you use this code or parts of it:

```
@software{tangair2025USB2FDCAN-Demo-DM,
  author = {tangair},
  title = {{USB2FDCAN-Demo-DM: An  project based on USB2CAN and DM motor.}},
  url = {https://github.com/SOULDE-Studio/USB2FDCAN-Demo-DM.git},
  year = {2025}
}
```


