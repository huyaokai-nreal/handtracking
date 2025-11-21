#!/bin/bash
# XOR 混淆脚本（固定 32 字节输入）
# 用法: ./encode_key.sh "0D EB 2A BC ... 65 A1 "

set -e

if [ $# -eq 0 ]; then
    echo "Usage: $0 \"hex_key_string\"" >&2
    exit 1
fi

INPUT_KEY="$1"

# 去除多余空格并统一大写
CLEAN_KEY=$(echo "$INPUT_KEY" | tr -s ' ' | tr '[:lower:]' '[:upper:]' | sed 's/^ *//;s/ *$//')

# 转换为字节数组
declare -a bytes
for p in $CLEAN_KEY; do
    if ! [[ "$p" =~ ^[0-9A-F]{2}$ ]]; then
        echo "Error: invalid hex byte '$p'" >&2
        exit 1
    fi
    bytes+=($((16#$p)))
done

if [ ${#bytes[@]} -ne 32 ]; then
    echo "Error: expected 32 bytes, got ${#bytes[@]}" >&2
    exit 1
fi

# 循环 XOR 混淆
declare -a encoded
encoded[0]=${bytes[0]}
for ((i=1; i<32; i++)); do
    encoded[$i]=$(( ${bytes[i]} ^ ${bytes[i-1]} ))
done

# 输出为十六进制字符串
ENCODED_HEX=""
for byte in "${encoded[@]}"; do
    ENCODED_HEX+=$(printf "%02X " $byte)
done

echo "output key: $ENCODED_HEX" >&2

# 输出最终的Base64字符串
echo "$ENCODED_HEX"