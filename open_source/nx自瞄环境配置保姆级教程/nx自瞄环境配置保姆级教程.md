# nx自瞄环境配置保姆级教程

Written by 丁紫函

简介：专为nx编写，从拿到全新nx到可以完整上场的全过程配置教程，也可作为ubuntu环境配置的教程参考，全世界最好的王檄同学帮我们书写了全自动环境配置脚本，整理后也会在后续开源，爱他。

> 建议搭配xx学长的自动配置环境脚本使用，特别鸣谢李志帆，袁思诚，王檄的资料，帮助本人整理完成了此较完善的环境配置文档。

**食用指南：**

**有一些链接不连外网会很慢或者连不上，为正常现象，科学上网可解决。**

**以下内容中多次使用make命令（改成 make -j$(nproc) 应该会更好），如果make失败，可能是因为多核编译导致的内存不足等一系列狗屎小问题，改成make -j2 或make -j4或make -j1减少编译核数即可解决**

最后编辑时间 2025.5.22分区赛结束后-1.10

2025.11.15更新opencv库编译安装命令-1.11

2026.2.8之前好像改了什么，忘记了，今日更新大恒驱动-1.1.2

2026.3.11更新常见问题解决方案

2026.3.28更新nx上火狐浏览器下载后无法使用解决方法

2026.5.4更新串口权限设置

2026.8.15开源前检查修改

***

### 1.刷机

~~详情见知识库，袁神写过刷机小妙招（达妙刷机教程，如果载板是其他需要官方资料）~~

我们有使用前刷一下更健康的习惯，并不是必要步骤，可跳过

### 2.环境配置

***

注意：nx自带cuda和opencv，无需自主安装，但是个人电脑使用需要配置

#### 浏览器

这里是火狐浏览器下载（下载火狐纯个人爱好，实际上edge会更好用一些，但我就要下火狐）

```Plaintext
sudo apt update
sudo apt install firefox
```

```Plain
sudo apt install selinux-utils
snap download snapd --revision=24724
sudo snap ack snapd_24724.assert
sudo snap install snapd_24724.snap
sudo sudo snap refresh --hold snapd
```

可以使用以下命令检查 Ubuntu 上安装的 Firefox 版本：

```Plaintext
firefox -version
```

***

#### install ceres

ceres库安装基本全抄的袁神的ubuntu2204环境配置，让我们谢谢袁神

###### # CMake

```Plaintext
sudo apt-get install cmake
```

###### # google-glog + gflags

```Plaintext
sudo apt-get install libgoogle-glog-dev libgflags-dev
```

###### # Use ATLAS for BLAS & LAPACK

```Plaintext
sudo apt-get install libatlas-base-dev
```

###### # Eigen3

```Plaintext
sudo apt-get install libeigen3-dev
```

###### # SuiteSparse (optional)

```Plaintext
sudo apt-get install libsuitesparse-dev
```

下载<http://www\\\\.ceres\\\\-solver\\\\.org/installation\\\\.html>
进连接直接点最新版本的下载链接
解压，进入解压后的文件夹

```Plaintext
mkdir build
cd build
cmake .. -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
make -j4
sudo make install
```

***


### ssh

安装ssh服务器、ssh客户端

```Bash
sudo apt install openssh-server                        # 安装ssh服务器
sudo apt install openssh-client                        # 安装ssh客户机
```

***

### ros2

##### 9.1 安装ros2

<https://blog\\\\.csdn\\\\.net/weixin\\\\_55944949/article/details/140373710?ops\\\\_request\\\\_misc=%257B%2522request%255Fid%2522%253A%25221998762770142f270f835b87ef03461f%2522%252C%2522scm%2522%253A%252220140713\\\\.130102334\\\\.pc%255Fblog\\\\.%2522%257D\\\\&request\\\\_id=1998762770142f270f835b87ef03461f\\\\&biz\\\\_id=0\\\\&utm\\\\_medium=distribute\\\\.pc\\\\_search\\\\_result\\\\.none\\\\-task\\\\-blog\\\\-2\\\\~blog\\\\~first\\\\_rank\\\\_ecpm\\\\_v1\\\\~rank\\\\_v31\\\\_ecpm\\\\-1\\\\-140373710\\\\-null\\\\-null\\\\.nonecase\\\\&utm\\\\_term=ros\\\\&spm=1018\\\\.2226\\\\.3001\\\\.4450>

我比较懒，所以直接选择小鱼一键安装（好处：快！坏处：会有未知脏东西，在自己电脑上建议还是命令行安装8）
快速安装命令
ros2-humble-换源并清理-桌面版

##### 安装ros2相关包

9.2.1 camera-info-manager包
ros2相机参数获取和解析相关包

```Plaintext
sudo apt install ros-humble-camera-info-manager
```

9.2.2 xacro包

```Plaintext
sudo apt-get install ros-humble-xacro
```

9.2.3 serial-driver包
ros2串口通信相关包

```Plaintext
sudo apt install ros-humble-serial-driver
```

9.2.4 asio-cmake-module包

```Plaintext
sudo apt install ros-humble-asio-cmake-module 
```

***

### 安装g2o

##### 1. 安装fmt库

```Plaintext
sudo apt install libfmt-dev
```

***

##### 先更新cmake版本

因为后面cmake需要高版本了TAT
查看 CMake 当前版本：

```Plaintext
cmake -version
```

进链接<https://cmake\\\\.org/download/下载最新版>
【可能会出现史一样的问题，下载很慢或者下不下来，可以使用科学上网下载就好了，当然暴力多试几次也许...也可以解决？】
（TODO：把安装包烤到盘里，直接复制进小电脑）
下载之后先解压，再

```Plaintext
sudo chmod -R 777 cmake-3.30.4
cd cmake-3.30.4
sudo apt-get install build-essential
./bootstrap
make
sudo make install
```

##### 2. Sophus库（G2O库依赖）

```Plaintext
git clone https://github.com/strasdat/Sophus
cd Sophus
mkdir build && cd build
cmake ..
make -j 
sudo make install
```

##### 3. G2O库 (优化装甲板Yaw角度)

```Plaintext
sudo apt install libeigen3-dev libspdlog-dev libsuitesparse-dev qtdeclarative5-dev qt5-qmake libqglviewer-dev-qt5
git clone https://github.com/RainerKuemmerle/g2o
cd g2o
mkdir build && cd build
cmake ..
make -j
sudo make install
```

可能编译时候报错，解决方案示例（为什么有时候并不会报错，谁知道为什么）
参考链接：<https://blog\\\\.csdn\\\\.net/yoga\\\\_wyj/article/details/108322390>

![image.png](图片和附件/image%202.png)

***

### 5.安装相机驱动

海康相机就装海康，大恒就装大恒，根据用的相机牌子去对应的官网找就可以
现在用的一般还都是海康，so官网如下
例:海康官网：海康机器人 <https://www\\\\.hikrobotics\\\\.com/cn/machinevision/service/download/?module=0>
下载并解压后 选arm64解压（因为nx是arm64，在自己电脑上安装选的并不是这个版本）

哨兵上还要安装大恒驱动，<https://www\\\\.daheng\\\\-imaging\\\\.com/downloads/这里不过多赘述（本次开源未涉及大恒驱动，无需安装）>

安装到这里，就可以把代码拉取下来跑了，顺利运行即环境一切正常

***

### 远程连接设置

法1：
进入右上角设置
找Network-有线
有线连接的设置，手动改下面三个地址

- 车IPv4设置：
  Address：`192.168.2.50` Netmask: `255.255.255.0` Gateway: `192.168.2.1`

注意--
第一次在电脑上远程连接ssh，可能会遇到报错：

![image.png](图片和附件/image%201.png)

只需要剪切remove with：下面的一行，输入到终端中，再重新连接即可，操作示例如下：

![image.png](图片和附件/image.png)

注：这个是配置小电脑的操作。如果是配置自己的电脑则Address改为：`192.168.2.5`（或者最后一位写别的，不要和小电脑的一样）

同时，在vscode点远程连接到主机后，一定要输入rps\@192.168.2.50，如果只输入IP地址则会连接到自己的电脑。

***

### 6.安装可视化foxglove

只需要安装
如果是nx，不用安装客户端，只安装这个就可以了

```Plaintext
sudo apt install ros-$ROS_DISTRO-foxglove-bridge

#sudo apt install ros-humble-foxglove-bridge
```

***

如果是自己的电脑安装，则

1.<https://foxglove\\\\.dev/download>

打开官网下载x64版本，会得到一个.deb的包

下载完成后命令行输入

sudo apt install ./foxglove-studio-\*.deb

注册

在注册成功进去后命令行输入

```Plain
# 确保环境变量生效
source ~/.bashrc

# 启动foxglove_bridge节点
ros2 run foxglove_bridge foxglove_bridge
```

之后在运行的时候在小电脑vscode终端上输入

```Plain
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

### 7.串口权限设置

配置之后每次重启电脑不再需要重新赋予串口权限

加入dialout组

```Bash
sudo usermod -aG dialout $USER
```

重启

```Bash
sudo reboot
```

后输入

```Bash
groups
#输出示例：nvidia adm dialout sudo audio video render gdm weston-launch
#有 **dialout** 就成功了
```

***

### 8.题外话

以下内容正常情况下不需要安装，仅特殊需要自取

##### 1.cp210x串口驱动(现弃用

如果使用不太一样的串口，例如：cp210x，去官网<https://www\\\\.silabs\\\\.com/developer\\\\-tools/usb\\\\-to\\\\-uart\\\\-bridge\\\\-vcp\\\\-drivers?tab=downloads>
下载串口驱动
如何让检验串口驱动是否安装成功？（其实我也有点不会，安装好解压也就成功了不太会失败），我把串口接上，然后命令行

```Plaintext
lsusb       
```

终端打印的设备中有这个串口说明成功

##### 2.opencv

```Plaintext
# Download and unpack sources(这一步如果失败，大概率是网络问题，多试几次or挂梯子,实在下不下来就用安装方式1)
wget -O opencv.zip https://github.com/opencv/opencv/archive/4.x.zip

unzip opencv.zip
mkdir -p build && cd build
cmake  ../opencv-4.x
cmake --build
```

验证安装是否成功

```Plain
pkg-config --modversion opencv4 #出现版本号即为安装成功
```

##### 3.开机自启/vim使用教程

1.配置环境变量

输入

```Bash
vim ~/.bashrc
```

按i（按了i才能进入编辑模式）

添加    source 文件绝对路径/setup.bash

加入这一句话！

按Esc  然后输入  :wq   然后按 enter（要输入冒号！）

2.打开开机自启

再在命令行输入sh robot\_upstart/install.sh
