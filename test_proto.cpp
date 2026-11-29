// Codec checks against the wire forms in ka9q-radio docs/ka9q-api.md.
#undef NDEBUG
#include "ka9q_proto.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace ka9q;

    // Integers are big-endian with leading zeros stripped; 0 has length 0.
    auto pkt = Writer().integer(OUTPUT_SSRC, 14074).integer(LIFETIME, 0).finish();
    const std::vector<uint8_t> want{COMMAND, OUTPUT_SSRC, 2, 0x36, 0xfa, LIFETIME, 0, EOL};
    assert(pkt == want);

    // Long form: 0x80 | count, then the length big-endian ("82 01 02" = 258).
    std::string big(258, 'x');
    auto longPkt = Writer().str(DESCRIPTION, big).finish();
    assert(longPkt[1] == DESCRIPTION && longPkt[2] == 0x82 && longPkt[3] == 0x01 && longPkt[4] == 0x02);

    sockaddr_in sin{};
    sin.sin_family = AF_INET;
    sin.sin_addr.s_addr = htonl(0xef728f97);   // 239.114.143.151
    sin.sin_port = htons(5004);

    auto rt = Writer(STATUS)
                  .f64(RADIO_FREQUENCY, 14.074e6)
                  .f32(LOW_EDGE, -5000.0f)
                  .f32(GAIN, 0.0f)
                  .str(PRESET, "iq")
                  .str(DESCRIPTION, big)
                  .socket(OUTPUT_DATA_DEST_SOCKET, sin)
                  .integer(COMMAND_TAG, 0xdeadbeef)
                  .finish();
    auto p = Packet::parse(rt.data(), rt.size());
    assert(p && p->type == STATUS);
    assert(p->real(RADIO_FREQUENCY) == 14.074e6);
    assert(p->real(LOW_EDGE) == -5000.0);
    assert(p->has(GAIN) && p->real(GAIN, 99) == 0.0);
    assert(p->string(PRESET) == "iq");
    assert(p->string(DESCRIPTION) == big);
    assert(p->integer(COMMAND_TAG) == 0xdeadbeef);
    auto s = p->socket(OUTPUT_DATA_DEST_SOCKET);
    assert(s && s->sin_addr.s_addr == sin.sin_addr.s_addr && s->sin_port == sin.sin_port);
    assert(!p->has(BASEBAND_POWER) && std::isnan(p->real(BASEBAND_POWER, NAN)));

    // Truncated packets are rejected, not over-read.
    assert(!Packet::parse(rt.data(), 5));

    // RTP: V=2, padding, one CSRC, PT 122, seq 0x1234, ts 0x01020304, ssrc 0xaabbccdd.
    std::vector<uint8_t> r{0xa1, 122, 0x12, 0x34, 1, 2, 3, 4, 0xaa, 0xbb, 0xcc, 0xdd,
                           0, 0, 0, 0,                // CSRC
                           9, 8, 7, 6, 0, 0, 0, 3};   // 5 payload bytes + 3 padding
    auto h = parseRtp(r.data(), r.size());
    assert(h && h->payloadType == 122 && h->sequence == 0x1234 && h->timestamp == 0x01020304);
    assert(h->ssrc == 0xaabbccdd && h->payloadOffset == 16 && h->payloadLen == 5);
    r[0] = 0x80 | 0x20;   // padding count larger than the packet
    r.back() = 200;
    assert(!parseRtp(r.data(), r.size()));

    std::puts("ok");
    return 0;
}
