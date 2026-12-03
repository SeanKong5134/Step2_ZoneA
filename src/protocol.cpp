#include "protocol.hpp"

#include <algorithm>
#include <cstdio>

namespace proto
{
    // CRC8（poly 0x07，init 0x00）。
    uint8_t crc8(const uint8_t *data, size_t len)
    {
        uint8_t crc = 0x00;
        for (size_t i = 0; i < len; ++i)
        {
            crc ^= data[i];
            for (int b = 0; b < 8; ++b)
            {
                crc = (crc & 0x80)
                          ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                          : static_cast<uint8_t>(crc << 1);
            }
        }
        return crc;
    }

    // 对象名。
    const char *objectName(Object o)
    {
        switch (o)
        {
            case Object::Wheel: return "WHEEL";
            case Object::Rod: return "ROD";
            case Object::Jaw: return "JAW";
            case Object::Rotation: return "ROTATION";
            case Object::RPi: return "R_PI";
            default: return "?";
        }
    }

    // 消息名（结合 object 解释）。
    const char *typeName(Object o, uint8_t t)
    {
        switch (o)
        {
            case Object::Wheel:
                if (t == type::kMove) return "MOVE";
                if (t == type::kRotate) return "ROTATE";
                break;
            case Object::Rod:
                if (t == type::kMove) return "MOVE";
                break;
            case Object::Jaw:
                if (t == type::kSwitch) return "SWITCH";
                break;
            case Object::Rotation:
                if (t == type::kRotatePos) return "ROTATE";
                break;
            case Object::RPi:
                if (t == type::kResult) return "RESULT";
                if (t == type::kTrace) return "TRACE";
                break;
        }
        if (t == type::kHeart) return "HEART";
        return "?";
    }

    // 编码一帧。
    std::vector<uint8_t> encodeFrame(const Frame &f)
    {
        if (f.payload.size() > kMaxPayload) return {};
        std::vector<uint8_t> out;
        out.reserve(7 + f.payload.size());
        out.push_back(kSof1);
        out.push_back(kSof2);
        out.push_back(f.seq);
        out.push_back(static_cast<uint8_t>(f.object));
        out.push_back(f.type);
        out.push_back(static_cast<uint8_t>(f.payload.size()));
        out.insert(out.end(), f.payload.begin(), f.payload.end());
        out.push_back(crc8(out.data() + 2, 4 + f.payload.size()));
        return out;
    }

    // 追加字节。
    void Parser::feed(const uint8_t *data, size_t len)
    {
        if (data && len) buf.insert(buf.end(), data, data + len);
    }

    // 取一帧。
    bool Parser::pop(Frame *out, std::string *err)
    {
        if (!out) return false;
        while (true)
        {
            while (buf.size() >= 2 && !(buf[0] == kSof1 && buf[1] == kSof2)) buf.erase(buf.begin());
            if (buf.size() < 6) return false;
            const uint8_t len = buf[5];
            if (len > kMaxPayload)
            {
                if (err) *err = "LEN 超限";
                buf.erase(buf.begin());
                continue;
            }
            const size_t total = 7 + len;
            if (buf.size() < total) return false;
            const uint8_t crc = crc8(buf.data() + 2, 4 + len);
            if (crc != buf[6 + len])
            {
                if (err) *err = "CRC 错误";
                buf.erase(buf.begin());
                continue;
            }
            out->seq = buf[2];
            out->object = static_cast<Object>(buf[3]);
            out->type = buf[4];
            out->payload.assign(buf.begin() + 6, buf.begin() + 6 + len);
            buf.erase(buf.begin(), buf.begin() + total);
            return true;
        }
    }

    // 构造 WHEEL/MOVE。
    Frame makeWheelMove(uint8_t seq, uint8_t speed, uint8_t direction, uint8_t distance)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::Wheel;
        f.type = type::kMove;
        f.payload = {speed, direction, distance};
        return f;
    }

    // 构造 WHEEL/ROTATE。
    Frame makeWheelRotate(uint8_t seq, uint8_t speed, uint8_t angle)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::Wheel;
        f.type = type::kRotate;
        f.payload = {speed, angle};
        return f;
    }

    // 构造 ROD/MOVE。
    Frame makeRodMove(uint8_t seq, uint8_t position)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::Rod;
        f.type = type::kMove;
        f.payload = {position};
        return f;
    }

    // 构造 JAW/SWITCH。
    Frame makeJawSwitch(uint8_t seq, uint8_t state)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::Jaw;
        f.type = type::kSwitch;
        f.payload = {state};
        return f;
    }

    // 构造 ROTATION/ROTATE。
    Frame makeRotationMove(uint8_t seq, uint8_t position)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::Rotation;
        f.type = type::kRotatePos;
        f.payload = {position};
        return f;
    }

    // 构造 R_PI/RESULT。
    Frame makeResult(uint8_t seq, uint8_t code)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::RPi;
        f.type = type::kResult;
        f.payload = {code};
        return f;
    }

    // 构造 R_PI/TRACE。
    Frame makeTrace(uint8_t seq, uint8_t bits)
    {
        Frame f;
        f.seq = seq;
        f.object = Object::RPi;
        f.type = type::kTrace;
        f.payload = {bits};
        return f;
    }

    // 构造 OBJECT/HEART。
    Frame makeHeart(uint8_t seq, Object object, uint8_t state)
    {
        Frame f;
        f.seq = seq;
        f.object = object;
        f.type = type::kHeart;
        f.payload = {state};
        return f;
    }

    // 解析 RESULT。
    bool parseResult(const Frame &f, uint8_t *code)
    {
        if (!code || f.object != Object::RPi || f.type != type::kResult || f.payload.size() < 1)
        {
            return false;
        }
        *code = f.payload[0];
        return true;
    }

    // 解析 TRACE。
    bool parseTrace(const Frame &f, uint8_t *bits)
    {
        if (!bits || f.object != Object::RPi || f.type != type::kTrace || f.payload.size() < 1)
        {
            return false;
        }
        *bits = f.payload[0];
        return true;
    }

    // 解析 HEART。
    bool parseHeart(const Frame &f, uint8_t *state)
    {
        if (!state || f.type != type::kHeart || f.payload.size() < 1) return false;
        *state = f.payload[0];
        return true;
    }

    // 打印 HEX。
    // bytes：数据；label：前缀；max_bytes：最多打印几个。
    void printHex(const std::vector<uint8_t> &bytes, const char *label, size_t max_bytes)
    {
        std::printf("%s (%zu B):", label, bytes.size());
        const size_t n = std::min(bytes.size(), max_bytes);
        for (size_t i = 0; i < n; ++i) std::printf(" %02X", bytes[i]);
        if (bytes.size() > n) std::printf(" ...");
        std::printf("\n");
    }

    // 打印一帧的内容（不修改任何状态）。
    void printRx(const Frame &f)
    {
        std::printf("[HOST RX] %s/%s seq=%u len=%zu\n", objectName(f.object),
                    typeName(f.object, f.type), f.seq, f.payload.size());

        // HEART 与 OBJECT 无关，先单独处理
        if (f.type == type::kHeart)
        {
            uint8_t state = 0;
            if (parseHeart(f, &state)) std::printf("        HEART state=%u\n", state);
            return;
        }

        // 其余按 OBJECT + TYPE 二重 switch 输出
        switch (f.object)
        {
            case Object::RPi:
                switch (f.type)
                {
                    case type::kResult:
                    {
                        uint8_t code = 0;
                        if (parseResult(f, &code)) std::printf("        RESULT code=%u\n", code);
                        break;
                    }
                    case type::kTrace:
                    {
                        uint8_t bits = 0;
                        if (parseTrace(f, &bits)) std::printf("        TRACE bits=%u\n", bits);
                        break;
                    }
                    default:
                        break;
                }
                break;
            case Object::Wheel:
                switch (f.type)
                {
                    case type::kMove:
                        if (f.payload.size() == 3)
                            std::printf("        MOVE speed=%u dir=%u dist=%u\n", f.payload[0],
                                        f.payload[1], f.payload[2]);
                        break;
                    case type::kRotate:
                        if (f.payload.size() == 2)
                            std::printf("        ROTATE speed=%u angle=%u\n", f.payload[0],
                                        f.payload[1]);
                        break;
                    default:
                        break;
                }
                break;
            case Object::Rod:
                switch (f.type)
                {
                    case type::kMove:
                        if (f.payload.size() == 1) std::printf("        MOVE pos=%u\n", f.payload[0]);
                        break;
                    default:
                        break;
                }
                break;
            case Object::Jaw:
                switch (f.type)
                {
                    case type::kSwitch:
                        if (f.payload.size() == 1) std::printf("        SWITCH state=%u\n", f.payload[0]);
                        break;
                    default:
                        break;
                }
                break;
            case Object::Rotation:
                switch (f.type)
                {
                    case type::kRotatePos:
                        if (f.payload.size() == 1) std::printf("        ROTATE pos=%u\n", f.payload[0]);
                        break;
                    default:
                        break;
                }
                break;
            default:
                break;
        }
    }
} // namespace proto
