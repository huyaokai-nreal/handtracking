// c .h
#include <dirent.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

// c++ .h
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <thread>

// other libs .h
#include <framework/util/os_time.h>

// sort from a-z
#include <aibase/source/base/image_process.h>
#include "demo_deploy_monodepth.h"
#include "json/json.h"

std::vector<uint8_t> yuv_buffer;

/// @brief 读取文件内容到字符串中（二进制读取，适用于文本和二进制文件）
/// @param file_name 要读取的文件名
/// @param content 要读取到的字符串
/// @return 0/-1，0表示成功，-1表示失败
int ReadFromFile(std::string &file_name, std::string &content) {
    //以二进制格式打开文件
    std::ifstream in(file_name, std::ios::binary | std::ios::ate);

    if (in.is_open()) {
        auto size = in.tellg();
        content.resize(size);
        in.seekg(0);
        in.read((char *)content.data(), size);
        in.close();
        return 0;
    } else {
        std::cout << "ReadFromFile " << file_name << " is error !!!" << std::endl;
    }

    return -1;
}

// cv::Mat bgr2yuv420p(const cv::Mat &img_bgr) {
//     int H = img_bgr.rows;
//     int W = img_bgr.cols;
//     cv::Mat yuv444;
//     cv::cvtColor(img_bgr, yuv444, cv::COLOR_BGR2YUV);

//     std::vector<cv::Mat> ch;
//     split(yuv444, ch);
//     cv::Mat &Y = ch[0];
//     cv::Mat &U = ch[1];
//     cv::Mat &V = ch[2];

//     cv::Mat U420, V420;
//     resize(U, U420, cv::Size(W / 2, H / 2), 0, 0, cv::INTER_AREA);
//     resize(V, V420, cv::Size(W / 2, H / 2), 0, 0, cv::INTER_AREA);

//     cv::Mat yuv420p(H * 3 / 2, W, CV_8UC1);
//     int H4 = H / 4;
//     for (int i = 0; i < H; ++i) {
//         memcpy(yuv420p.ptr<uint8_t>(i), Y.ptr<uint8_t>(i), W);
//     }

//     for (int i = 0; i < H4; ++i) {
//         memcpy(yuv420p.ptr<uint8_t>(H + i),
//                U420.ptr<uint8_t>(i * 2),  // U420 有 H/2 行，这里按两行打包到一行
//                W / 2);
//         memcpy(yuv420p.ptr<uint8_t>(H + i) + W / 2, U420.ptr<uint8_t>(i * 2 + 1), W / 2);
//     }

//     for (int i = 0; i < H4; ++i) {
//         memcpy(yuv420p.ptr<uint8_t>(H + H4 + i), V420.ptr<uint8_t>(i * 2), W / 2);
//         memcpy(yuv420p.ptr<uint8_t>(H + H4 + i) + W / 2, V420.ptr<uint8_t>(i * 2 + 1), W / 2);
//     }

//     return yuv420p;
// }

void rgb2yuv420p_struct(const cv::Mat &img_rgb, NRYuvCameraFrameData &yuv_data) {
    int H = img_rgb.rows;
    int W = img_rgb.cols;

    // --- Step 1: 转 YUV444 ---
    cv::Mat yuv444;
    cv::cvtColor(img_rgb, yuv444, cv::COLOR_RGB2YUV);

    // --- Step 2: 拆分通道 ---
    std::vector<cv::Mat> ch;
    cv::split(yuv444, ch);
    cv::Mat &Y = ch[0];
    cv::Mat &U = ch[1];
    cv::Mat &V = ch[2];

    // --- Step 3: 下采样得到 U420 / V420 ---
    cv::Mat U420, V420;
    cv::resize(U, U420, cv::Size(W / 2, H / 2), 0, 0, cv::INTER_AREA);
    cv::resize(V, V420, cv::Size(W / 2, H / 2), 0, 0, cv::INTER_AREA);

    // --- Step 4: 为连续内存分配空间 (Y + U + V) ---
    size_t y_size = W * H;
    size_t u_size = (W / 2) * (H / 2);
    size_t v_size = u_size;
    size_t total_size = y_size + u_size + v_size;

    uint8_t *buffer = new uint8_t[total_size];

    uint8_t *y_ptr = buffer;
    uint8_t *u_ptr = buffer + y_size;
    uint8_t *v_ptr = buffer + y_size + u_size;

    // --- Step 5: 拷贝平面数据 ---
    // Y 平面
    for (int i = 0; i < H; ++i) memcpy(y_ptr + i * W, Y.ptr<uint8_t>(i), W);

    // U 平面
    for (int i = 0; i < H / 2; ++i) memcpy(u_ptr + i * (W / 2), U420.ptr<uint8_t>(i), W / 2);

    // V 平面
    for (int i = 0; i < H / 2; ++i) memcpy(v_ptr + i * (W / 2), V420.ptr<uint8_t>(i), W / 2);

    // --- Step 6: 填充结构体 ---
    yuv_data.data.src_y = reinterpret_cast<uint64_t>(y_ptr);
    yuv_data.data.src_u = reinterpret_cast<uint64_t>(u_ptr);
    yuv_data.data.src_v = reinterpret_cast<uint64_t>(v_ptr);

    yuv_data.strides.stride_y = W;
    yuv_data.strides.stride_u = W / 2;
    yuv_data.strides.stride_v = W / 2;

    yuv_data.width = W;
    yuv_data.height = H;
    yuv_data.exposure_start_time_system = 0;
}

/// @brief
/// 扫描特定目录下的所有文件，生成文件名到绝对路径的映射并返回(仅处理常规文件（DT_REG），忽略子目录/符号链接/设备文件等)
/// @param stream_path 要进行扫描的目录
/// @return 生成的文件名到绝对路径的映射map
std::map<std::string, std::string> ScanDirAddPicData(std::string &stream_path) {
    DIR *dir;
    struct dirent *entry;
    std::map<std::string, std::string> ret;

    //尝试打开目录
    dir = opendir(stream_path.c_str());
    if (!dir) {
        return ret;
    }

    //遍历目录进行条目
    while ((entry = readdir(dir)) != nullptr) {
        std::string tfile(entry->d_name);
        if (tfile == "." || tfile == ".." || tfile == ".DS_Store") {
            continue;  //跳过. 和.. 和.DS_Store
        }

        //获取文件绝对路径
        std::string tfile_path = std::string(stream_path) + tfile;

        //将可访问的，正常文件存入map中
        struct stat st;
        if ((0 == stat(tfile_path.c_str(), &st)) && (S_ISREG(st.st_mode))) {
            ret[tfile] = tfile_path;
        }
    }

    //关闭文件句柄
    closedir(dir);
    return ret;
}

// 处理数据流
int process_data(std::map<std::string, std::string> &file_map, int sum, int loopn) {
    int loop = 0;
    auto liter = file_map.begin();
    std::cout << "max_used_frame_num is " << sum << std::endl;
    std::cout << "file_map size is " << file_map.size() << std::endl;
    std::cout << "loopn is: " << loopn << std::endl;
    while (loop < loopn) {
        std::cout << "----------------------------" << loop << std::endl;
        std::cout << "frame_id=" << loop << std::endl;
        std::cout << "pic=" << liter->second << std::endl;

#if defined(AISDK_PLATFORM_XRLINUX)
        // 构造发送的数据结构
        StreamData testdata;
        testdata.frame_id = loop;
        testdata.time_stamp = framework::util::FMonotonicGetNs();
        memset(&(testdata.yuv_img), 0, sizeof(testdata.yuv_img));
        aisdk::base::readYuvToFrame(liter->second, 480, 272, yuv_buffer, testdata.yuv_img);
#else
        cv::Mat src_img = cv::imread(liter->second.c_str(), cv::IMREAD_COLOR);
        if (src_img.empty()) {
            std::cout << "cv::imread l_file error" << std::endl;
            return -1;
        }

        // 构造发送的数据结构
        StreamData testdata;
        testdata.frame_id = loop;
        testdata.time_stamp = framework::util::FMonotonicGetNs();
        testdata.rgb_img = src_img;
#endif

        // 送图片流进去处理
        MonoDepthSdk::GetMonoDepthInstance().SendStream(testdata);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));  // 这里模拟30帧，每间隔33ms送一张图

        loop++;
        liter++;
    }

    return 0;
}

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cout << "use example: ./monodepth_demo ./input_config.json" << std::endl;
        return -1;
    }

    // 1.读取输入配置文件
    std::string input_config_path(argv[1]);
    std::string input_config;
    ReadFromFile(input_config_path, input_config);

    Json::Value input_config_json;
    Json::Reader reader;
    if (!reader.parse(input_config, input_config_json)) {
        std::cout << "load input_config.json error" << std::endl;
        return -1;
    } else {
        std::cout << "load input_config.json ok: " << std::endl;
        std::cout << input_config << std::endl;
    }

    //从配置文件中解析内容
    std::string file_path = input_config_json["camera_datas"]["image_path"].asString();
    std::map<std::string, std::string> file_map = ScanDirAddPicData(file_path);
    std::cout << "file_map.size=" << file_map.size() << std::endl;

    std::string camera_param = input_config_json["camera_datas"]["camera_param"].asString();
    std::map<std::string, std::string> config_params;
    config_params["plugin_so"] = "libnr_mono_depth.so";
    config_params["camera_param"] = camera_param;

    // 这个值。0对应轻度模型；1对应中度模型；2对应重度模型。其他输入值，都默认使用轻度模型
    std::string mode = input_config_json["camera_datas"]["mode"].asString();
    config_params["mode"] = mode;

    // 2.启动引擎
    int ret = MonoDepthSdk::GetMonoDepthInstance().StartSdk(config_params);
    if (ret) {
        std::cout << "StartSdk error" << std::endl;
        return -1;
    }

    // 3. 读取图片数据信息，并进行处理
    int sum = input_config_json["camera_datas"]["max_used_frame_num"].asInt();
    int loopn = (sum > 0) ? std::min((int)sum, (int)file_map.size()) : file_map.size();
    process_data(file_map, sum, loopn);

    // 这里额外sleep 1s，为了debug. debug可能需要打印多处图像，所以时间比较长
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 4.关闭引擎
    MonoDepthSdk::GetMonoDepthInstance().StopSdk();
    return 0;
}