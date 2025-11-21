#include "model_resource.h"

#include <aibase/source/xengine/incbin.h>
#include <aibase/source/xengine/models_load.h>

#include <cstring>

#include "models.h"

// 将外部二进制文件嵌入到程序中
// INCBIN 宏会把 DEFAULT_PIPELINE_TAR_PATH 指定的文件（例如 pipeline.tar）
// 编译进程序的只读数据段 (.rodata)，生成对应的符号供程序访问。
// 宏通常会生成两个符号：
//   DEFAULT_PIPELINE_TAR_NAME_start -> 文件内容起始地址
//   DEFAULT_PIPELINE_TAR_NAME_end   -> 文件内容结束地址
// 这样程序在运行时无需 fopen/fread 就能直接访问文件内容。
INCBIN(DEFAULT_PIPELINE_TAR_NAME, DEFAULT_PIPELINE_TAR_PATH);

// 定义一个静态数组 g_incbininfo，用于管理所有内嵌二进制文件的信息
// 每个元素类型为 IncbinInfo，包含：
//   - start: 文件内容起始地址（指向 _start 符号）
//   - size: 文件大小（_end - _start）
//   - aeskey: 对应的 AES 解密 key
// INCBIN_EXTERN_MY 宏用于生成对应的 IncbinInfo 结构体，绑定文件内存和解密 key。
// 这样程序可以统一管理内嵌文件，并在需要时进行解密或直接访问。
static struct IncbinInfo g_incbininfo[] = {INCBIN_EXTERN_MY(DEFAULT_PIPELINE_TAR_NAME, PIPELINE_TAR_KEY_ENCODE)};

extern "C" {

// 函数名称: get_incbin
// 功能: 根据文件名在内嵌二进制文件数组 g_incbininfo 中查找对应的文件信息
// 参数:
//   - name: 需要查找的文件名称（如 "pipeline.tar"）
//   - info: 输出参数，用于存储找到的内嵌文件信息（类型为 IncbinInfo）
// 返回值:
//   - true  -> 找到对应的内嵌文件，并将信息写入 info
//   - false -> 没有找到对应文件
SYM_EXPORT bool get_incbin(std::string &name, struct IncbinInfo &info) {
    // 遍历全局内嵌文件数组 g_incbininfo，比较name和每个文件的名称，相同则认为找到了，不同则认为没有找到
    for (uint32_t i = 0; i < sizeof(g_incbininfo) / sizeof(struct IncbinInfo); i++) {
        if (0 == strcmp(g_incbininfo[i].name, (const char *)name.data())) {
            info = g_incbininfo[i];
            return true;
        }
    }

    return false;
}
}
