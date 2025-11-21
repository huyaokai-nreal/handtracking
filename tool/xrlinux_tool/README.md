# 说明：这个是针对aisdk系列代码，xrlinux相关工具的README文件

## 1.get_artosyn_model_param
- **Cmd**:
  ```bash
  ./get_artosyn_model_param model_path
- **Description**: 通过这个工具，能获取npu系列模型的属性信息，工具需要在gina眼镜上执行

## 2.socat
- **Description**: 数据转发工具。在电脑连接bp,bp连接眼镜的情况下，实现电脑和眼镜之间的ssh通信桥梁。
- **Usage**: 在眼镜连接bp，bp连接电脑的情况下，将此工具放在bp特定目录下，配合其他脚本和命令，可实现在电脑和眼镜之间互相发送文件等功能的实现。

## 3.xr_transfer.sh
- **Cmd**: 
  ```bash
  ./xr_transfer.sh send one.txt /usrdata/     // 将电脑上当前目录的one.txt文件拷贝到眼镜的/usrdata/目录下
  ./xr_transfer.sh send -r files /usrdata/    // 将电脑上当前目录的files目录拷贝到眼镜的/usrdata/目录下
  ./xr_transfer.sh recv /usrdata/one.txt .    // 将眼镜上的/usrdata/one.txt文件拷贝到电脑的当前目录下
  ./xr_transfer.sh recv -r /usrdata/files .   // 将眼镜上的/usrdata/files目录拷贝到电脑的当前目录下
  ./xr_transfer.sh rm /usrdata/one.txt        // 将眼镜上的/usrdata/one.txt文件删除
  ./xr_transfer.sh rm -r /usrdata/files       // 将眼镜上的/usrdata/files目录删除
  ./xr_transfer.sh read /usrdata/one.txt      // 读取眼镜上的/usrdata/one.txt中的内容，类似于cat命令
  ./xr_transfer.sh read /usrdata/files        // 读取眼镜上的/usrdata/files目录结构，类似于ls -l命令
- **Description**: 当电脑直接连接gina眼镜时，在电脑和眼镜之间直接进行文件传输的工具
- **Usage**: 目前支持就是send/recv/rm/read这几种命令。对于前三种命令，加上-r代表操作目录，不加代表操作文件。

## 4.xr_socat_transfer.sh
- **Cmd**: 
  ```bash
  ./xr_socat_transfer.sh send one.txt /usrdata/     // 将电脑上当前目录的one.txt文件拷贝到眼镜的/usrdata/目录下
  ./xr_socat_transfer.sh send -r files /usrdata/    // 将电脑上当前目录的files目录拷贝到眼镜的/usrdata/目录下
  ./xr_socat_transfer.sh recv /usrdata/one.txt .    // 将眼镜上的/usrdata/one.txt文件拷贝到电脑的当前目录下
  ./xr_socat_transfer.sh recv -r /usrdata/files .   // 将眼镜上的/usrdata/files目录拷贝到电脑的当前目录下
  ./xr_socat_transfer.sh rm /usrdata/one.txt        // 将眼镜上的/usrdata/one.txt文件删除
  ./xr_socat_transfer.sh rm -r /usrdata/files       // 将眼镜上的/usrdata/files目录删除
  ./xr_socat_transfer.sh read /usrdata/one.txt      // 读取眼镜上的/usrdata/one.txt中的内容，类似于cat命令
  ./xr_socat_transfer.sh read /usrdata/files        // 读取眼镜上的/usrdata/files目录结构，类似于ls -l命令
- **Description**: 当电脑连接bp，bp连接gina眼镜时，在电脑和眼镜之间直接进行文件传输的工具
- **Usage**: 目前支持就是send/recv/rm/read这几种命令。对于前三种命令，加上-r代表操作目录，不加代表操作文件。使用这个工具，需要确保bp的/data/local/tmp/目录下存在文件socat，这个文件是进行ssh通信的桥梁。
