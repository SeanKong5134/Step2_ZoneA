// =============================================================================
// 主机 ↔ STM32 UART 协议（按新版 PROTOCOL.md 的 OBJECT/TYPE 模型）
//
// 帧：AA 55 | SEQ | OBJECT | TYPE | LEN | PAYLOAD[LEN] | CRC8
// - 小端；LEN 0~48；
// - CRC8：poly=0x07, init=0x00，覆盖 SEQ..PAYLOAD（偏移 2 到 5+LEN）。
//
// 本文件只放结构体和自由函数；不定义业务类。
// =============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace proto
{
    constexpr uint8_t kSof1 = 0xAA; // 帧头 1
    constexpr uint8_t kSof2 = 0x55; // 帧头 2
    constexpr uint8_t kMaxPayload = 48; // 最大负载

    // 接收对象：命令发给谁 / 状态来自谁。
    enum class Object : uint8_t
    {
        Wheel = 0x01, // 底盘
        Rod = 0x02, // 丝杆
        Jaw = 0x03, // 夹爪
        Rotation = 0x04, // 转盘
        RPi = 0x05, // 树莓派（STM32 上报结果/寻迹/心跳）
    };

    // 各 OBJECT 的 TYPE。
    // 同一个数值在不同 OBJECT 下含义不同，必须 (object,type) 一起看。
    namespace type
    {
        constexpr uint8_t kMove = 0x01; // WHEEL/ROD 的 MOVE
        constexpr uint8_t kRotate = 0x02; // WHEEL 的 ROTATE
        constexpr uint8_t kSwitch = 0x01; // JAW 的 SWITCH
        constexpr uint8_t kRotatePos = 0x01; // ROTATION 的 ROTATE
        constexpr uint8_t kResult = 0x01; // R_PI 的 RESULT
        constexpr uint8_t kTrace = 0x02; // R_PI 的 TRACE
        constexpr uint8_t kHeart = 0x0F; // 所有 OBJECT 的 HEART
    } // namespace type

    // 一帧。
    struct Frame
    {
        uint8_t seq = 0; // 发送方序号
        Object object = Object::RPi; // 接收对象
        uint8_t type = type::kHeart; // 消息类型
        std::vector<uint8_t> payload; // 负载 0~48 字节
    };

    // CRC8：poly 0x07，init 0x00。
    // data：字节；len：长度；返回：CRC8。
    uint8_t crc8(const uint8_t *data, size_t len);

    // 对象名。
    // o：对象；返回：静态字符串。
    const char *objectName(Object o);

    // 消息名（要结合 object 解释 type）。
    // o：对象；t：类型；返回：静态字符串。
    const char *typeName(Object o, uint8_t t);

    // 编码一帧。
    // f：帧；返回：完整字节流；负载超长返回空。
    std::vector<uint8_t> encodeFrame(const Frame &f);

    // 流式解析器：处理半帧/粘包/坏 CRC。
    struct Parser
    {
        std::vector<uint8_t> buf; // 未消费字节

        // 追加字节。
        // data/len：新数据。
        void feed(const uint8_t *data, size_t len);

        // 取一帧。
        // out：输出帧；err：错误说明（可为 nullptr）。
        // 返回：取到完整帧 true。
        bool pop(Frame *out, std::string *err = nullptr);

        // 清空缓冲。
        void reset() { buf.clear(); }
    };

    // 构造 WHEEL/MOVE。
    // seq：序号；speed：速度×10 mm/s；direction：0~255（0=前，64=左，128=后，192=右）；
    // distance：距离×10 mm。
    Frame makeWheelMove(uint8_t seq, uint8_t speed, uint8_t direction, uint8_t distance);

    // 构造 WHEEL/ROTATE（相对旋转）。
    // seq：序号；speed：速度×10 mm/s；angle：0~255（0~2π，64≈90°）。
    Frame makeWheelRotate(uint8_t seq, uint8_t speed, uint8_t angle);

    // 构造 ROD/MOVE（预设位置 1 抓取/2 放置/3 顶部）。
    // seq：序号；position：预设位置。
    Frame makeRodMove(uint8_t seq, uint8_t position);

    // 构造 JAW/SWITCH（0 打开/1 关闭）。
    // seq：序号；state：状态。
    Frame makeJawSwitch(uint8_t seq, uint8_t state);

    // 构造 ROTATION/ROTATE（1/2/3 三个托盘位）。
    // seq：序号；position：托盘位。
    Frame makeRotationMove(uint8_t seq, uint8_t position);

    // 构造 R_PI/RESULT（0 成功/1 失败）。
    // seq：序号；code：结果码。
    Frame makeResult(uint8_t seq, uint8_t code);

    // 构造 R_PI/TRACE（8 路寻迹位图）。
    // seq：序号；bits：bit0 最左，1=黑线。
    Frame makeTrace(uint8_t seq, uint8_t bits);

    // 构造 OBJECT/HEART。
    // seq：序号；object：对象；state：0 正常/1 故障。
    Frame makeHeart(uint8_t seq, Object object, uint8_t state);

    // 解析 R_PI/RESULT。
    // f：帧；code：输出结果码；返回：类型/长度正确 true。
    bool parseResult(const Frame &f, uint8_t *code);

    // 解析 R_PI/TRACE。
    // f：帧；bits：输出位图；返回：类型/长度正确 true。
    bool parseTrace(const Frame &f, uint8_t *bits);

    // 解析 OBJECT/HEART。
    // f：帧；state：输出状态；返回：类型/长度正确 true。
    bool parseHeart(const Frame &f, uint8_t *state);

    // 打印 HEX。
    // bytes：数据；label：前缀；max_bytes：最多打印几个。
    void printHex(const std::vector<uint8_t> &bytes, const char *label, size_t max_bytes = 1024);

    // 打印一帧的内容（不修改任何状态）。
    // f：帧。
    void printRx(const Frame &f);
} // namespace proto
