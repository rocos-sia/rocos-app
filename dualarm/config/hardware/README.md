# 驱动器配置

设备标定、驱动器映射和 60B1 开关由现场配置包提供。使用
[部署脚本](../../../scripts/prepare_dualarm_site.py) 将已核对的左右臂配置放入
`dualarm/config/local/hardware/`，两侧分别保留自己的方向、零点、限位与传感器系数。
不要用仿真换算系数代替实机标定。详见[双臂部署](../../README.md)。
