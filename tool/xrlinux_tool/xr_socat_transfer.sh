#!/bin/bash
set -e

PORT_LOCAL=9000
PORT_PHONE=8889
SOCAT_PATH="/data/local/tmp/socat"
REMOTE_HOST="127.0.0.1"
REMOTE_USER="root"
REMOTE_PORT="$PORT_LOCAL"
GLASS_PASS="xreal2017"

function start_socat() {
    # echo "[*] 启动手机 socat 进行转发..."
    adb shell "nohup $SOCAT_PATH TCP-LISTEN:$PORT_PHONE,fork TCP:169.254.1.1:22 >/data/local/tmp/socat.log 2>&1 &"
    sleep 1
    # echo "[*] 设置 adb forward: 本地 $PORT_LOCAL → 手机 $PORT_PHONE"
    adb forward tcp:$PORT_LOCAL tcp:$PORT_PHONE
    sleep 1
}

function send_file() {
    local src_file="$1"
    local dest_dir="$2"
    local filename
    filename=$(basename "$src_file")
    local remote_file="$dest_dir/$filename"

    echo "[1/5] 计算本地文件 MD5..."
    local local_md5
    local_md5=$(md5sum "$src_file" | awk '{print $1}')
    echo "本地文件 MD5: $local_md5"

    start_socat

    echo "[2/5] 通过 ssh+cat 发送文件到眼镜: $src_file → $remote_file"
    cat "$src_file" | sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "mkdir -p \"$dest_dir\" && cat > \"$remote_file\""

    echo "[3/5] 眼镜端 sync 并校验 MD5..."
    local remote_md5
    remote_md5=$(sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "sync && md5sum \"$remote_file\" | awk '{print \$1}'")
    echo "眼镜文件 MD5: $remote_md5"

    if [ "$local_md5" == "$remote_md5" ]; then
        echo "文件发送成功且 MD5 校验一致"
    else
        echo "MD5 校验失败"
        exit 1
    fi
}

function recv_file() {
    local src_file="$1"
    local dest_dir="$2"
    local filename
    filename=$(basename "$src_file")
    local local_file="$dest_dir/$filename"

    start_socat

    mkdir -p "$dest_dir"

    echo "[1/2] 通过 ssh+cat 从眼镜拉取文件: $src_file → $local_file"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "cat \"$src_file\"" > "$local_file"

    echo "文件下载成功"
}

function send_dir() {
    local src_dir="$1"
    local dest_dir="$2"
    local tar_tmp="$src_dir/xr_send_temp.tar.gz"  # 临时文件放在源目录下
    local remote_tar="$dest_dir/$(basename "$tar_tmp")"

    echo "[1/5] 打包本地目录 $src_dir 为 tar.gz"
    tar -czf "$tar_tmp" -C "$(dirname "$src_dir")" "$(basename "$src_dir")"

    echo "[2/5] 计算本地文件 MD5..."
    local local_md5
    local_md5=$(md5sum "$tar_tmp" | awk '{print $1}')
    echo "本地文件 MD5: $local_md5"

    start_socat

    echo "[3/5] 通过 ssh+cat 发送 tar 包到眼镜: $tar_tmp → $remote_tar"
    cat "$tar_tmp" | sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "mkdir -p \"$dest_dir\" && cat > \"$remote_tar\""

    echo "[4/5] 在眼镜上解压并清理中间文件..."
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "cd \"$dest_dir\" && tar -xzf \"$remote_tar\" && rm \"$remote_tar\" && sync"

    echo "[5/5] 完成"
    rm -f "$tar_tmp"
}


function recv_dir() {
    local src_dir="$1"         # 远程目录
    local dest_dir="$2"        # 本地接收路径

    local remote_tar="$(dirname "$src_dir")/xr_recv_temp.tar.gz"
    local local_tar="$dest_dir/xr_recv_temp.tar.gz"

    start_socat

    echo "[1/4] 在眼镜上打包目录: $src_dir → $remote_tar"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "cd \"$(dirname "$src_dir")\" && tar -czf \"$remote_tar\" \"$(basename "$src_dir")\""

    echo "[2/4] 拉取压缩包到本地: $remote_tar → $local_tar"
    mkdir -p "$dest_dir"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "cat \"$remote_tar\"" > "$local_tar"

    echo "[3/4] 本地解压到: $dest_dir"
    tar -xzf "$local_tar" -C "$dest_dir"
    rm -f "$local_tar"

    echo "[4/4] 清理眼镜临时文件: $remote_tar"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "rm -f \"$remote_tar\" && sync"

    echo "目录拉取成功"
}


function read_path() {
    local path="$1"
    start_socat

    # echo "[*] 读取眼镜路径内容: $path"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
        "$REMOTE_USER@$REMOTE_HOST" "
            if [ -f \"$path\" ]; then
                cat \"$path\"
            elif [ -d \"$path\" ]; then
                ls -lh \"$path\"
            else
                echo '路径无效或不存在: $path'
                exit 1
            fi"
}

function delete_path() {
    local path="$1"
    local recursive="$2"
    start_socat

    if [[ "$recursive" == "true" ]]; then
        echo "[*] 递归删除眼镜目录: $path"
        sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
            -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
            "$REMOTE_USER@$REMOTE_HOST" "rm -rf \"$path\" && sync"
    else
        echo "[*] 删除眼镜文件: $path"
        sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
            -oHostKeyAlgorithms=+ssh-rsa -oStrictHostKeyChecking=no \
            "$REMOTE_USER@$REMOTE_HOST" "rm -f \"$path\" && sync"
    fi

    echo "删除完成"
}

function usage() {
    echo "用法:"
    echo "  $0 send [-r] <本地文件或目录> <眼镜目标目录>"
    echo "  $0 recv [-r] <眼镜文件或目录路径> <本地目标目录>"
    echo "  $0 read <眼镜文件或目录路径>"
    echo "  $0 rm <眼镜文件路径>"
    echo "  $0 rm -r <眼镜目录路径>"
    exit 1
}

# 参数解析
if [[ "$1" == "read" ]]; then
    [[ $# -ne 2 ]] && usage
    read_path "$2"
    exit 0
fi

if [[ "$1" == "rm" ]]; then
    if [[ "$2" == "-r" && $# -eq 3 ]]; then
        delete_path "$3" true
    elif [[ $# -eq 2 ]]; then
        delete_path "$2" false
    else
        usage
    fi
    exit 0
fi

if [[ $# -lt 3 || $# -gt 4 ]]; then
    usage
fi

cmd=$1
opt=""
if [[ "$2" == "-r" ]]; then
    opt="-r"
    src=$3
    dest=$4
else
    src=$2
    dest=$3
fi

case "$cmd-$opt" in
    send-)
        send_file "$src" "$dest"
        ;;
    send--r)
        send_dir "$src" "$dest"
        ;;
    recv-)
        recv_file "$src" "$dest"
        ;;
    recv--r)
        recv_dir "$src" "$dest"
        ;;
    *)
        usage
        ;;
esac
