#pragma once

#include <opencv2/core.hpp>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <cstdio>
#include <string>

namespace va_diag {

struct Header {
    char magic[8];
    uint64_t seq;
    uint64_t timestamp_ns;
    uint32_t width;
    uint32_t height;
};

static_assert(sizeof(Header) == 32);

inline bool publish(
    const std::string& path,
    const cv::Mat& gray,
    uint64_t seq,
    uint64_t timestamp_ns)
{
    if (gray.type() != CV_8UC1 ||
        gray.cols != 640 ||
        gray.rows != 480)
        return false;

    Header h{};
    std::memcpy(h.magic, "VAFRAME1", 8);

    h.seq = seq;
    h.timestamp_ns = timestamp_ns;
    h.width = 640;
    h.height = 480;

    const std::string tmp = path + ".tmp";

    std::ofstream out(
        tmp,
        std::ios::binary | std::ios::trunc
    );

    if (!out)
        return false;

    out.write(
        reinterpret_cast<const char*>(&h),
        sizeof(h)
    );

    for (int y = 0; y < gray.rows; ++y)
        out.write(
            reinterpret_cast<const char*>(gray.ptr(y)),
            gray.cols
        );

    out.close();

    if (!out) {
        std::remove(tmp.c_str());
        return false;
    }

    return std::rename(
        tmp.c_str(), path.c_str()
    ) == 0;
}

}
