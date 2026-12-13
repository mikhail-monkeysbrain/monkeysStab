#pragma once

#include "va_frame_export.hpp"

#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <utility>

namespace va_diag {

class AsyncExporter {
public:
    explicit AsyncExporter(std::string path)
        : path_(std::move(path)),
          worker_([this]{ run(); }) {}

    ~AsyncExporter() {
        {
            std::lock_guard<std::mutex> lock(mu_);
            stop_ = true;
        }

        cv_.notify_one();

        if (worker_.joinable())
            worker_.join();
    }

    bool submit(
        const cv::Mat& gray,
        uint64_t seq,
        uint64_t timestamp_ns)
    {
        if (gray.type() != CV_8UC1 ||
            gray.cols != 640 ||
            gray.rows != 480)
            return false;

        std::unique_lock<std::mutex> lock(
            mu_, std::try_to_lock
        );

        if (!lock.owns_lock() || stop_) {
            ++dropped_;
            return false;
        }

        if (pending_)
            ++dropped_;

        gray.copyTo(image_);

        seq_ = seq;
        timestamp_ns_ = timestamp_ns;
        pending_ = true;

        lock.unlock();
        cv_.notify_one();

        return true;
    }

    uint64_t published() const {
        return published_.load();
    }

    uint64_t dropped() const {
        return dropped_.load();
    }

    uint64_t errors() const {
        return errors_.load();
    }

private:
    void run() {
        while (true) {
            cv::Mat local;
            uint64_t seq = 0;
            uint64_t ts = 0;

            {
                std::unique_lock<std::mutex> lock(mu_);

                cv_.wait(lock, [this] {
                    return stop_ || pending_;
                });

                if (stop_)
                    break;

                std::swap(local, image_);
                seq = seq_;
                ts = timestamp_ns_;
                pending_ = false;
            }

            try {
                if (publish(path_, local, seq, ts))
                    ++published_;
                else
                    ++errors_;
            } catch (...) {
                ++errors_;
            }
        }
    }

    std::string path_;

    std::mutex mu_;
    std::condition_variable cv_;

    cv::Mat image_;

    uint64_t seq_ = 0;
    uint64_t timestamp_ns_ = 0;

    bool pending_ = false;
    bool stop_ = false;

    std::atomic<uint64_t> published_{0};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<uint64_t> errors_{0};

    std::thread worker_;
};

}
