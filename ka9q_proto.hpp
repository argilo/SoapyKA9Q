// ka9q-radio command/status TLV codec and RTP header parsing.
// Authority: ka9q-radio docs/ka9q-api.md and src/status.h, rtp.h.
#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <netinet/in.h>

namespace ka9q {

// Type numbers from ka9q-radio src/status.h. Upstream that enum is positional:
// entries get renamed but never renumbered, so the numbers are pinned here.
enum Tag : uint8_t {
    EOL = 0,
    COMMAND_TAG = 1,
    GPS_TIME = 3,
    DESCRIPTION = 4,
    RTP_TIMESNAP = 8,
    INPUT_SAMPRATE = 10,
    OUTPUT_DATA_DEST_SOCKET = 17,
    OUTPUT_SSRC = 18,
    OUTPUT_SAMPRATE = 20,
    OUTPUT_DATA_PACKETS = 22,
    RADIO_FREQUENCY = 33,
    FIRST_LO_FREQUENCY = 34,
    LOW_EDGE = 39,
    HIGH_EDGE = 40,
    FILTER_BLOCKSIZE = 42,
    FILTER_FIR_LENGTH = 43,
    IF_POWER = 45,
    BASEBAND_POWER = 46,
    NOISE_DENSITY = 47,
    DEMOD_TYPE = 48,
    OUTPUT_CHANNELS = 49,
    AGC_ENABLE = 62,
    GAIN = 68,
    OUTPUT_LEVEL = 69,
    FILTER_DROPS = 77,
    PRESET = 85,
    RF_ATTEN = 97,
    RF_GAIN = 98,
    FE_LOW_EDGE = 100,
    FE_HIGH_EDGE = 101,
    FE_ISREAL = 102,
    AD_OVER = 104,
    RTP_PT = 105,
    OUTPUT_ENCODING = 107,
    RF_LEVEL_CAL = 110,
    LIFETIME = 117,   // blocks until radiod deletes the channel; every command restarts it
};

enum PacketType : uint8_t { STATUS = 0, COMMAND = 1 };

// rtp.h enum encoding
enum Encoding : int { S16LE = 1, S16BE = 2, F32LE = 4, F32BE = 8 };

constexpr uint32_t POLL_ALL_SSRC = 0xffffffffu;
constexpr uint16_t STATUS_PORT = 5006;

class Writer {
public:
    explicit Writer(PacketType type = COMMAND) { m_buf.push_back(type); }

    Writer &raw(Tag tag, const void *data, size_t len)
    {
        m_buf.push_back(tag);
        if (len < 128) {
            m_buf.push_back(uint8_t(len));
        } else {
            int n = 0;
            for (size_t l = len; l; l >>= 8)
                n++;
            m_buf.push_back(uint8_t(0x80 | n));
            for (int i = n - 1; i >= 0; i--)
                m_buf.push_back(uint8_t(len >> (8 * i)));
        }
        auto p = static_cast<const uint8_t *>(data);
        m_buf.insert(m_buf.end(), p, p + len);
        return *this;
    }

    // Big-endian with leading zero bytes removed; zero has length 0.
    Writer &integer(Tag tag, uint64_t v)
    {
        uint8_t b[8] = {};
        int n = 0;
        for (int i = 7; i >= 0; i--) {
            uint8_t byte = uint8_t(v >> (8 * i));
            if (n || byte)
                b[n++] = byte;
        }
        return raw(tag, b, n);
    }

    Writer &f32(Tag tag, float v)
    {
        uint32_t bits;
        std::memcpy(&bits, &v, 4);
        return integer(tag, bits);
    }

    Writer &f64(Tag tag, double v)
    {
        uint64_t bits;
        std::memcpy(&bits, &v, 8);
        return integer(tag, bits);
    }

    Writer &str(Tag tag, const std::string &s) { return raw(tag, s.data(), s.size()); }

    Writer &socket(Tag tag, const sockaddr_in &sin)
    {
        uint8_t b[6];
        std::memcpy(b, &sin.sin_addr.s_addr, 4);   // already network order
        std::memcpy(b + 4, &sin.sin_port, 2);
        return raw(tag, b, 6);
    }

    std::vector<uint8_t> finish() const
    {
        auto out = m_buf;
        out.push_back(EOL);
        return out;
    }

private:
    std::vector<uint8_t> m_buf;
};

class Packet {
public:
    // nullopt for an empty or truncated packet.
    static std::optional<Packet> parse(const uint8_t *data, size_t len)
    {
        if (len < 1)
            return std::nullopt;
        Packet p;
        p.type = PacketType(data[0]);
        size_t i = 1;
        while (i < len) {
            uint8_t tag = data[i++];
            if (tag == EOL)
                return p;
            if (i >= len)
                return std::nullopt;
            size_t optlen = data[i++];
            if (optlen & 0x80) {
                int n = optlen & 0x7f;
                optlen = 0;
                while (n-- > 0) {
                    if (i >= len)
                        return std::nullopt;
                    optlen = (optlen << 8) | data[i++];
                }
            }
            if (optlen > len - i)
                return std::nullopt;
            p.fields[tag].assign(reinterpret_cast<const char *>(data + i), optlen);
            i += optlen;
        }
        return p;   // no EOL; accept what was there
    }

    bool has(Tag tag) const { return fields.count(tag) != 0; }

    uint64_t integer(Tag tag, uint64_t fallback = 0) const
    {
        auto it = fields.find(tag);
        if (it == fields.end())
            return fallback;
        uint64_t v = 0;
        for (unsigned char c : it->second)
            v = (v << 8) | c;
        return v;
    }

    // float32 or float64, told apart by length as radiod's decode_float() does.
    double real(Tag tag, double fallback = 0.0) const
    {
        auto it = fields.find(tag);
        if (it == fields.end())
            return fallback;
        uint64_t bits = integer(tag);
        if (it->second.size() <= 4) {
            uint32_t b32 = uint32_t(bits);
            float f;
            std::memcpy(&f, &b32, 4);
            return f;
        }
        double d;
        std::memcpy(&d, &bits, 8);
        return d;
    }

    std::string string(Tag tag) const
    {
        auto it = fields.find(tag);
        return it == fields.end() ? std::string() : it->second;
    }

    // IPv4 only (6-byte form); nullopt otherwise.
    std::optional<sockaddr_in> socket(Tag tag) const
    {
        auto it = fields.find(tag);
        if (it == fields.end() || it->second.size() != 6)
            return std::nullopt;
        sockaddr_in sin{};
        sin.sin_family = AF_INET;
        std::memcpy(&sin.sin_addr.s_addr, it->second.data(), 4);
        std::memcpy(&sin.sin_port, it->second.data() + 4, 2);
        return sin;
    }

    PacketType type = STATUS;
    std::map<uint8_t, std::string> fields;
};

struct RtpHeader {
    uint8_t payloadType = 0;
    uint16_t sequence = 0;
    uint32_t timestamp = 0;
    uint32_t ssrc = 0;
    size_t payloadOffset = 0;
    size_t payloadLen = 0;
};

// RFC 3550 fixed header, CSRC list, extension and padding.
inline std::optional<RtpHeader> parseRtp(const uint8_t *d, size_t size)
{
    if (size < 12 || (d[0] >> 6) != 2)
        return std::nullopt;
    size_t offset = 12 + 4 * size_t(d[0] & 0x0f);
    if (d[0] & 0x10) {
        if (offset + 4 > size)
            return std::nullopt;
        offset += 4 + 4 * size_t(d[offset + 2] << 8 | d[offset + 3]);
    }
    size_t end = size;
    if (d[0] & 0x20)
        end = d[size - 1] <= size ? size - d[size - 1] : 0;
    if (offset > end)
        return std::nullopt;
    RtpHeader h;
    h.payloadType = d[1] & 0x7f;
    h.sequence = uint16_t(d[2] << 8 | d[3]);
    h.timestamp = uint32_t(d[4]) << 24 | uint32_t(d[5]) << 16 | uint32_t(d[6]) << 8 | d[7];
    h.ssrc = uint32_t(d[8]) << 24 | uint32_t(d[9]) << 16 | uint32_t(d[10]) << 8 | d[11];
    h.payloadOffset = offset;
    h.payloadLen = end - offset;
    return h;
}

}   // namespace ka9q
