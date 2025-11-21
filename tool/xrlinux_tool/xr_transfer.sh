#!/bin/bash
set -e

REMOTE_HOST="xrlinux"
REMOTE_USER="root"
REMOTE_PORT=22
GLASS_PASS="xreal2017"

function send_file() {
    local src_file="$1"
    local dest_dir="$2"
    local filename
    filename=$(basename "$src_file")
    local remote_file="$dest_dir/$filename"

    echo "[1/4] 计算本地文件 MD5..."
    local local_md5
    local_md5=$(md5sum "$src_file" | awk '{print $1}')
    echo "本地文件 MD5: $local_md5"

    echo "[2/4] 通过 ssh+cat 发送文件到眼镜: $src_file → $remote_file"
    cat "$src_file" | sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "mkdir -p \"$dest_dir\" && cat > \"$remote_file\""

    echo "[3/4] 眼镜端校验 MD5..."
    local remote_md5
    remote_md5=$(sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "md5sum \"$remote_file\" | awk '{print \$1}'")
    echo "眼镜文件 MD5: $remote_md5"

    if [ "$local_md5" == "$remote_md5" ]; then
        echo "文件发送成功且 MD5 校验一致"
    else
        echo "MD5 校验失败"
        exit 1
    fi
}

function send_dir() {
    local src_dir="$1"
    local dest_dir="$2"

    # 本地打包临时文件存放在 src_dir 所在目录
    local src_parent
    src_parent=$(dirname "$src_dir")

    # 构造 tar 文件名，带时间戳避免冲突
    local tar_tmp="${src_parent}/xr_send_$(date +%s%N).tar.gz"
    local remote_tar="$dest_dir/$(basename "$tar_tmp")"

    echo "[1/4] 打包本地目录 $src_dir → $tar_tmp"
    tar -czf "$tar_tmp" -C "$src_parent" "$(basename "$src_dir")"

    echo "[2/4] 发送 tar 包到眼镜"
    cat "$tar_tmp" | sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "mkdir -p \"$dest_dir\" && cat > \"$remote_tar\""

    echo "[3/4] 解压并清理"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "cd \"$dest_dir\" && tar -xzf \"$remote_tar\" && rm \"$remote_tar\" && sync"

    rm "$tar_tmp"
    echo "[4/4] 完成"
}

function recv_file() {
    local src_file="$1"
    local dest_dir="$2"
    local filename
    filename=$(basename "$src_file")
    local local_file="$dest_dir/$filename"

    mkdir -p "$dest_dir"
    echo "[*] 拉取文件 $src_file → $local_file"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "cat \"$src_file\"" > "$local_file"

    echo "文件下载成功"
}

function recv_dir() {
    local src_dir="$1"
    local dest_dir="$2"
    local remote_parent_dir
    remote_parent_dir="$(dirname "$src_dir")"
    local src_basename
    src_basename="$(basename "$src_dir")"
    local remote_tar="${remote_parent_dir}/xr_recv_${src_basename}.tar.gz"

    # 生成本地临时文件名，保存在目标目录中
    mkdir -p "$dest_dir"
    local local_tar="${dest_dir}/xr_recv_${src_basename}_$(date +%s).tar.gz"
    if [ -f "$local_tar" ]; then
        echo "[!] 本地临时文件已存在，删除：$local_tar"
        rm -f "$local_tar"
    fi

    echo "[1/4] 远程打包目录 $src_dir"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "cd \"$remote_parent_dir\" && tar -czf \"$remote_tar\" \"$src_basename\""

    echo "[2/4] 下载压缩包到本地: $local_tar"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "cat \"$remote_tar\"" > "$local_tar"

    echo "[3/4] 解压到本地 $dest_dir"
    tar -xzf "$local_tar" -C "$dest_dir"
    rm "$local_tar"

    echo "[4/4] 清理眼镜端 tar 包"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
        "rm -f \"$remote_tar\" && sync"

    echo "目录拉取完成"
}


function read_path() {
    local path="$1"
    # echo "[*] 读取路径内容: $path"
    sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
        -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" "
        if [ -f \"$path\" ]; then
            cat \"$path\"
        elif [ -d \"$path\" ]; then
            ls -lh \"$path\"
        else
            echo '路径不存在'
        fi"
}

function delete_path() {
    local path="$1"
    local recursive="$2"

    if [[ "$recursive" == "true" ]]; then
        echo "[*] 递归删除目录: $path"
        sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
            -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
            "rm -rf \"$path\" && sync"
    else
        echo "[*] 删除文件: $path"
        sshpass -p "$GLASS_PASS" ssh -p $REMOTE_PORT \
            -oStrictHostKeyChecking=no "$REMOTE_USER@$REMOTE_HOST" \
            "rm -f \"$path\" && sync"
    fi
    echo "删除完成"
}

function usage() {
    echo "用法:"
    echo "  $0 send [-r] <本地文件或目录> <眼镜目标目录>"
    echo "  $0 recv [-r] <眼镜文件或目录路径> <本地目标目录>"
    echo "  $0 read <眼镜路径>"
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

