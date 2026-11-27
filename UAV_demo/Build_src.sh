#!/bin/bash
# 注意：unzip 会用 28com_uav.zip 里的原始文件覆盖已解压目录中的同名文件，
# 把同学们改过的代码全部冲掉。所以第一次编译之后，这一行必须注释掉。
# 如果需要回到原始状态，把它取消注释再编译一次即可。
# unzip -o 28com_uav.zip
cd 28com_uav

chmod 777 -R *

catkin_make
