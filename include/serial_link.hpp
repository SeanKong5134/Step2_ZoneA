// =============================================================================
// Step2 内置的串口封装（从 Step8 拷贝）。
//
// - 内部使用 CSerialPort（已拷贝到 third_party/CSerialPort），异步回调收字节；
// - 收到的字节交给 proto::Parser 拼帧，完整帧放入队列；
// - 主线程用 waitFrame() 取帧，用 send() 发帧；
// - 协议、主流程等其它模块保持自由函数/结构体。
// =============================================================================
#pragma once

#include "protocol.hpp"

#include "CSerialPort/SerialPort.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

// 串口封装：只负责打开/发送/接收完整帧/关闭。
// 直接继承 CSerialPortListener，不再额外写一个 Listener 类。
class SerialLink : public itas109::CSerialPortListener
{
public:
    // 构造：不打开串口。
    SerialLink() = default;

    // 析构：关闭串口。
    ~SerialLink();

    // 禁止拷贝（CSerialPort 不可拷贝）。
    SerialLink(const SerialLink &) = delete;

    SerialLink &operator=(const SerialLink &) = delete;

    // 打开串口并启动异步接收。
    // device：串口路径，如 /dev/ttyUSB0 或 PTY 从端；
    // baud：9600/57600/115200；
    // err：失败原因（可为 nullptr）。
    // 返回：成功 true。
    bool open(const std::string &device, int baud = 115200, std::string *err = nullptr);

    // 关闭串口并停止接收线程。
    void close();

    // 串口是否已打开。
    // 返回：已打开 true。
    bool isOpen() const { return open_; }

    // 发送一帧（编码 + 写入）。
    // frame：待发送帧；返回：完整写入 true。
    bool send(const proto::Frame &frame);

    // 等待一帧完整数据（从接收队列取）。
    // frame：输出帧；timeout_ms：超时时间。
    // 返回：取到 true；超时/串口关闭 false。
    bool waitFrame(proto::Frame *frame, int timeout_ms);

    // CSerialPort 数据到达回调。
    // portName：端口名；readBufferSize：可读字节数。
    void onReadEvent(const char *portName, unsigned int readBufferSize) override;

private:
    // 回调里真正处理字节：读出来、喂解析器、完整帧入队。
    // readBufferSize：CSerialPort 通知的可读字节数。
    void onRead(unsigned int readBufferSize);

    itas109::CSerialPort sp_; // CSerialPort 对象
    proto::Parser parser_; // 流式帧解析器
    std::mutex mu_; // 保护队列
    std::condition_variable cv_; // 通知主线程
    std::deque<proto::Frame> frames_; // 已解析的完整帧
    bool open_ = false; // 是否打开
    bool closed_ = false; // 是否已关闭（唤醒等待者）
};
