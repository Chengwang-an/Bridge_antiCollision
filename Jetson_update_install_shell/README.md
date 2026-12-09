# Jetson Xavier NX 边缘计算主机 README

> 项目：桥梁防撞主动预警系统<br>
> 系统：船舶信息采集 —— 边缘 AI 计算节点<br>
> 维护人：wangcheng<br>
> 最后更新：2026-12-08<br>

## 1. 设备概览

| 项目 | 内容 |
| --- | --- |
| 设备名称 | <待填写，例如：闸口检测边缘节点-01> |
| 模组型号 | NVIDIA Jetson Xavier NX Developer Kit（8GB） |
| 载板 / 套件 | NVIDIA 官方 Xavier NX 开发者套件 |

## 2. 硬件配置:

| 部件 | 规格 |
| --- | --- |
| SoC | NVIDIA Xavier Tegra（T194），BOARD 标识 t186ref（JP4.6 通用标识） |
| GPU | 384 核 NVIDIA Volta + 48 Tensor Cores，最高约 1100 MHz |
| CPU | 6 核 NVIDIA Carmel ARMv8.2（6MB L2 + 4MB L3），最高 1.907 GHz |
| 内存 | 8GB 128-bit LPDDR4x（系统可见约 7.6 GiB），带宽约 51.2 GB/s |
| Swap | 3.8 GB（zram0~zram3，各约 970 MB） |
| 存储 | 14.7 GB eMMC 5.1（mmcblk0）+ 128 GB NVMe SSD（nvme0n1，根分区 / 位于 nvme0n1p1） |
| AI 算力 | 约 21 TOPS INT8（15W 模式） |
| 功耗模式 | 10W / 15W / 20W（sudo nvpmodel -q 查看当前模式） |
| 网络 | eth0 有线 192.168.1.100/24; docker0 172.17.0.1/16 |
| 摄像头 / 雷达 | <待填写：Livox 雷达型号、海康 NVR、相机路数与接口> |
| 外设 | <~> |

## 3. 软件环境

| 项目 | 版本 |
| --- | --- |
| 操作系统 | Ubuntu 18.04.6 LTS (bionic)，aarch64 |
| JetPack / L4T | R32.6.1（nvidia-l4t-core 32.6.1-20210726122859，2021-07-26 构建） |
| 内核 | linux 4.9.253-tegra |
| CUDA | 10.2（cuda_10.2_r440.TC440_70.29663091_0） |
| cuDNN | 8.2.1.32-1 |
| TensorRT | 8.0.1.6 |
| Python | 3.6.9（系统默认 python3） |
| GCC | 7.5.0 (C++ 17) |
| CMake | 3.10.2 |
| Docker | 已安装（docker0 网桥 172.17.0.1/16）,20.10.21 |
| ROS 2 | Foxy-base（docker,-it foxy_dev)|
| 其他 | <PCL、OpenCV、rosbridge、Three.js 等> |

## 4. 网络与账号

| 项目 | 内容 |
| --- | --- |
| 主机名 | nvidia |
| 有线 eth0 | 192.168.1.100/24（网关 192.168.1.1） |
| 无线 wlan0 | DHCP |
| SSH | 端口 22，用户名 nvidia，密钥/密码登录方式 nvidia |
| 5G / 外网 | <路由器型号、SIM 运营商、APN> |
| 时间同步 | <NTP 服务器 / 离线 RTC> |

## 5. 目录与部署

| 路径 | 说明 |
| --- | --- |
| /home/nvidia/ | 用户工作目录 |
| /opt/ros/<distro>/ | ROS 2 安装目录（如已安装） |
| /etc/apt/sources.list | Ubuntu 清华 ubuntu-ports 源（bionic） |
| /etc/apt/sources.list.d/nvidia-l4t-apt-source.list | NVIDIA L4T 源（勿改） |
| / (nvme0n1p1) | 系统根分区，位于 128GB NVMe SSD |
| /media/nvidia/9a32bf48-... | eMMC 分区挂载点（mmcblk0p1，约 14G） |

## 6. 运维命令速查

```bash
# 系统与版本
uname -r
cat /etc/nv_tegra_release
cat /etc/os-release
dpkg -l | grep nvidia-l4t-core

# 资源监控
sudo tegrastats          # Jetson 专用实时监控（CPU/GPU/内存/功耗）
free -h
df -h
ip -br addr

# 功耗模式
sudo nvpmodel -q         # 查看当前模式
sudo jetson_clocks       # 锁定最高频率（性能模式）

# 服务管理
systemctl status <服务名>
journalctl -u <服务名> -f

#docker

ROS_IMAGE="dustynv/ros:foxy-ros-base-l4t-r32.6.1"
CONTAINER_NAME="foxy_dev"
HOST_WS="/home/nvidia/project"
CONTAINER_WS="/workspace"

sudo docker run -d --name "$CONTAINER_NAME" \
      --net=host \
      --runtime nvidia \
      --privileged \
      --ipc=host \
      --shm-size=2g \
      -v "$HOST_WS:$CONTAINER_WS" \
      -w "$CONTAINER_WS" \
      "$ROS_IMAGE" \
      sleep infinity
  fi

  


sudo docker start $CONTAINER_NAME
sudo docker stop $CONTAINER_NAME

sudo docker exec -it $CONTAINER_NAME bash