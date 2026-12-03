#include "serial_link.hpp"

#include <chrono>
#include <vector>

// 把数字波特率转成 CSerialPort 的枚举。
// baud：9600/57600/115200；返回：对应枚举，默认 115200。
static itas109::BaudRate toBaud(int baud)
{
    switch (baud)
    {
        case 9600: return itas109::BaudRate9600;
        case 57600: return itas109::BaudRate57600;
        default: return itas109::BaudRate115200;
    }
}

// 析构：关闭串口。
SerialLink::~SerialLink() { close(); }

// 打开串口并启动异步接收。
bool SerialLink::open(const std::string &device, int baud, std::string *err)
{
    if (open_) close();

    {
        std::lock_guard<std::mutex> lk(mu_);
        frames_.clear();
        parser_.reset();
        closed_ = false;
    }
    sp_.connectReadEvent(this); // 必须在 open 之前
    sp_.init(device.c_str(), toBaud(baud), itas109::ParityNone, itas109::DataBits8,
             itas109::StopOne, itas109::FlowNone, 4096);
    sp_.setOperateMode(itas109::AsynchronousOperate);
    sp_.setReadIntervalTimeout(0);
    sp_.setMinByteReadNotify(1); // 来 1 字节就回调，Parser 负责拼帧

    const bool ok = sp_.open() && sp_.isOpen();
    if (!ok)
    {
        const char *msg = sp_.getLastErrorMsg();
        if (err) *err = msg ? msg : "打开串口失败";
        sp_.disconnectReadEvent();
        return false;
    }
    open_ = true;
    return true;
}

// 关闭串口并停止接收线程。
void SerialLink::close()
{
    if (!open_ && !sp_.isOpen()) return;
    {
        std::lock_guard<std::mutex> lk(mu_);
        closed_ = true;
        cv_.notify_all();
    }
    sp_.disconnectReadEvent();
    sp_.close();
    open_ = false;
}

// 发送一帧（编码 + 写入）。
bool SerialLink::send(const proto::Frame &frame)
{
    if (!open_) return false;
    const std::vector<uint8_t> bytes = proto::encodeFrame(frame);
    if (bytes.empty()) return false;
    const int n = sp_.writeData(bytes.data(), static_cast<int>(bytes.size()));
    return n == static_cast<int>(bytes.size());
}

// 等待一帧完整数据，并弹出帧队列的首位
bool SerialLink::waitFrame(proto::Frame *frame, int timeout_ms)
{
    if (!frame) return false;
    std::unique_lock<std::mutex> lk(mu_);
    const bool has = cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                                  [this] { return closed_ || !frames_.empty(); });
    if (!has || frames_.empty()) return false;
    *frame = frames_.front();
    frames_.pop_front();
    return true;
}

// CSerialPort 数据到达回调：转给 onRead。////重写库里的纯虚函数
void SerialLink::onReadEvent(const char *portName, unsigned int readBufferSize)
{
    (void) portName;
    onRead(readBufferSize);
}

// 回调里真正处理字节：读出来、喂解析器、完整帧入队。
void SerialLink::onRead(unsigned int readBufferSize)
{
    if (readBufferSize == 0) return;

    std::vector<uint8_t> buf(readBufferSize);
    const int n = sp_.readData(buf.data(), static_cast<int>(buf.size()));
    if (n <= 0) return;

    std::lock_guard<std::mutex> lk(mu_);
    parser_.feed(buf.data(), static_cast<size_t>(n));
    proto::Frame f;
    while (parser_.pop(&f)) frames_.push_back(f);
    cv_.notify_all();
}
