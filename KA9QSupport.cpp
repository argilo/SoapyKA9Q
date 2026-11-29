// SoapySDR driver for ka9q-radio (radiod).
//
// Each opened device is one radiod channel in IQ mode on an SSRC this driver
// owns. radiod has no sessions or ownership, so the driver only ever commands
// its own SSRC, gives the channel a LIFETIME that its polls keep refreshing
// (a crashed client's channel then expires on its own), and deletes the
// channel on close. Protocol: ka9q-radio docs/ka9q-api.md.

#include "ka9q_proto.hpp"

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <mutex>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>

#include <arpa/inet.h>
#include <net/if.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace {

// About 30 s at radiod's usual 20 ms block. Polls refresh it.
constexpr uint64_t kLifetimeBlocks = 1500;
constexpr auto kPollInterval = 1000ms;
constexpr auto kCommandTimeout = 500ms;
constexpr size_t kRtpPayloadBytes = 1440;   // radiod audio.c BYTES_PER_PKT
// GPS epoch on the Unix time scale, less the GPS-UTC leap seconds (timing.h).
constexpr int64_t kGpsToUnixNs = (315964800LL - 18) * 1000000000LL;

constexpr bool kLittleEndian = std::endian::native == std::endian::little;
constexpr int kEncodingF32 = kLittleEndian ? ka9q::F32LE : ka9q::F32BE;
constexpr int kEncodingS16 = kLittleEndian ? ka9q::S16LE : ka9q::S16BE;

// "name[:port][,iface]", as ka9q-radio's resolve_mcast() takes it. A name with
// no dot gets ".local".
sockaddr_in resolveGroup(const std::string &spec, uint16_t defaultPort, std::string &iface)
{
    std::string host = spec;
    iface.clear();
    if (auto comma = host.rfind(','); comma != std::string::npos) {
        iface = host.substr(comma + 1);
        host.resize(comma);
    }
    std::string port = std::to_string(defaultPort);
    if (auto colon = host.rfind(':'); colon != std::string::npos) {
        port = host.substr(colon + 1);
        host.resize(colon);
    }
    if (host.find('.') == std::string::npos)
        host += ".local";

    addrinfo hints{};
    hints.ai_family = AF_INET;   // ponytail: IPv4 groups only, as every radiod config seen uses
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo *res = nullptr;
    if (int e = getaddrinfo(host.c_str(), port.c_str(), &hints, &res); e != 0)
        throw std::runtime_error("KA9Q: cannot resolve " + host + ": " + gai_strerror(e));
    sockaddr_in sin;
    std::memcpy(&sin, res->ai_addr, sizeof sin);
    freeaddrinfo(res);
    if (!IN_MULTICAST(ntohl(sin.sin_addr.s_addr)))
        throw std::runtime_error("KA9Q: " + host + " is not a multicast group");
    return sin;
}

std::string formatAddr(const sockaddr_in &sin)
{
    char buf[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &sin.sin_addr, buf, sizeof buf);
    return std::string(buf) + ":" + std::to_string(ntohs(sin.sin_port));
}

// A UDP socket bound to `group` and joined on `iface` (or the default) plus
// loopback, so a radiod on this host is heard whatever its interface.
int openGroupSocket(const sockaddr_in &group, const std::string &iface)
{
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
        throw std::runtime_error(std::string("KA9Q: socket: ") + strerror(errno));
    int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof on);
    if (bind(fd, reinterpret_cast<const sockaddr *>(&group), sizeof group) != 0) {
        int e = errno;
        close(fd);
        throw std::runtime_error("KA9Q: bind " + formatAddr(group) + ": " + strerror(e));
    }
    ip_mreqn mreq{};
    mreq.imr_multiaddr = group.sin_addr;
    mreq.imr_ifindex = iface.empty() ? 0 : int(if_nametoindex(iface.c_str()));
    if (!iface.empty() && mreq.imr_ifindex == 0) {
        close(fd);
        throw std::runtime_error("KA9Q: no interface " + iface);
    }
    if (setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof mreq) != 0) {
        int e = errno;
        close(fd);
        throw std::runtime_error("KA9Q: join " + formatAddr(group) + ": " + strerror(e));
    }
    mreq.imr_ifindex = int(if_nametoindex("lo"));
    if (mreq.imr_ifindex)
        setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof mreq);   // may already be joined
    return fd;
}

struct SensorDef {
    const char *key;
    ka9q::Tag tag;
    const char *units;
    const char *description;
    bool integer;
};

const SensorDef kSensors[] = {
    {"baseband_power", ka9q::BASEBAND_POWER, "dB", "Channel power in the passband", false},
    {"noise_density", ka9q::NOISE_DENSITY, "dB/Hz", "Channel noise spectral density", false},
    {"output_level", ka9q::OUTPUT_LEVEL, "dBFS", "Channel output level", false},
    {"if_power", ka9q::IF_POWER, "dBFS", "Front end A/D level", false},
    {"ad_overranges", ka9q::AD_OVER, "", "Front end A/D overrange count", true},
    {"rf_gain", ka9q::RF_GAIN, "dB", "Front end RF gain", false},
    {"rf_atten", ka9q::RF_ATTEN, "dB", "Front end RF attenuation", false},
    {"rf_level_cal", ka9q::RF_LEVEL_CAL, "dB", "Front end level calibration", false},
    {"filter_drops", ka9q::FILTER_DROPS, "", "Blocks the channel filter dropped", true},
};

}   // namespace

class KA9Q : public SoapySDR::Device
{
public:
    explicit KA9Q(const SoapySDR::Kwargs &args)
    {
        m_statusSpec = args.at("status");
        m_statusGroup = resolveGroup(m_statusSpec, ka9q::STATUS_PORT, m_iface);
        if (args.count("iface"))
            m_iface = args.at("iface");
        if (args.count("data") && !args.at("data").empty()) {
            std::string ignored;
            m_dataOverride = resolveGroup(args.at("data"), 5004, ignored);
        }
        if (args.count("ssrc") && !args.at("ssrc").empty()) {
            m_ssrc = uint32_t(std::stoul(args.at("ssrc"), nullptr, 0));
        } else {
            // Static channels conventionally use SSRC = frequency in kHz, far
            // below this range, so a random draw here won't land on one.
            // ponytail: no collision check against other dynamic clients;
            // the odds are 1 in 4e9. Poll 0xffffffff first if that ever bites.
            std::random_device rd;
            m_ssrc = std::uniform_int_distribution<uint32_t>(0x10000000u, 0xfffffffeu)(rd);
        }
        if (m_ssrc == 0 || m_ssrc == ka9q::POLL_ALL_SSRC)
            throw std::runtime_error("KA9Q: ssrc 0 and 0xffffffff are reserved");

        m_statusFd = openGroupSocket(m_statusGroup, m_iface);
        int ttl = 1, loop = 1;
        setsockopt(m_statusFd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof ttl);
        setsockopt(m_statusFd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof loop);
        if (!m_iface.empty()) {
            ip_mreqn mreq{};
            mreq.imr_ifindex = int(if_nametoindex(m_iface.c_str()));
            setsockopt(m_statusFd, IPPROTO_IP, IP_MULTICAST_IF, &mreq, sizeof mreq);
        }
        m_statusThread = std::thread(&KA9Q::statusLoop, this);

        bool created;
        {
            std::lock_guard<std::mutex> lock(m_cmdMutex);
            created = command([this](ka9q::Writer &w) { writeFullState(w); });
        }
        if (!created) {
            stopStatusThread();
            close(m_statusFd);
            throw std::runtime_error("KA9Q: no reply from radiod at " + m_statusSpec + " (" +
                                     formatAddr(m_statusGroup) +
                                     "). Check that radiod is running, its ttl is at least 1, "
                                     "and multicast reaches this host.");
        }
        // radiod's template leaves a new channel at 0 Hz, where it sends
        // nothing. Start mid-band so a stream flows before the first tune.
        if (auto s = status(); s.real(ka9q::RADIO_FREQUENCY) == 0) {
            double f = s.real(ka9q::FIRST_LO_FREQUENCY) + (s.real(ka9q::FE_LOW_EDGE) + s.real(ka9q::FE_HIGH_EDGE)) / 2;
            if (f > 0)
                setFrequency(SOAPY_SDR_RX, 0, "RF", f, {});
        }
        SoapySDR::logf(SOAPY_SDR_INFO, "KA9Q: channel ssrc %u on %s (%s)", m_ssrc,
                       m_statusSpec.c_str(), status().string(ka9q::DESCRIPTION).c_str());
    }

    ~KA9Q() override
    {
        stopStatusThread();
        // LIFETIME 1 deletes the channel on radiod's next block. 0 Hz retires
        // it on radiods older than LIFETIME, which ignore that tag.
        send(ka9q::Writer()
                 .integer(ka9q::OUTPUT_SSRC, m_ssrc)
                 .integer(ka9q::LIFETIME, 1)
                 .f64(ka9q::RADIO_FREQUENCY, 0.0)
                 .finish());
        if (m_dataFd >= 0)
            close(m_dataFd);
        close(m_statusFd);
    }

    /*******************************************************************
     * Identification
     ******************************************************************/

    std::string getDriverKey() const override { return "KA9Q"; }
    std::string getHardwareKey() const override { return "ka9q-radio"; }

    SoapySDR::Kwargs getHardwareInfo() const override
    {
        auto s = status();
        SoapySDR::Kwargs info;
        info["description"] = s.string(ka9q::DESCRIPTION);
        info["status"] = m_statusSpec;
        info["ssrc"] = std::to_string(m_ssrc);
        info["input_samprate"] = std::to_string(s.integer(ka9q::INPUT_SAMPRATE));
        if (auto d = s.socket(ka9q::OUTPUT_DATA_DEST_SOCKET))
            info["data"] = formatAddr(*d);
        return info;
    }

    size_t getNumChannels(const int direction) const override { return direction == SOAPY_SDR_RX ? 1 : 0; }

    /*******************************************************************
     * Stream
     ******************************************************************/

    std::vector<std::string> getStreamFormats(const int, const size_t) const override
    {
        return {SOAPY_SDR_CF32, SOAPY_SDR_CS16};
    }

    std::string getNativeStreamFormat(const int, const size_t, double &fullScale) const override
    {
        fullScale = 1.0;
        return SOAPY_SDR_CF32;
    }

    SoapySDR::Stream *setupStream(const int direction, const std::string &format,
                                  const std::vector<size_t> &channels, const SoapySDR::Kwargs &) override
    {
        if (direction != SOAPY_SDR_RX)
            throw std::runtime_error("KA9Q: receive only");
        if (channels.size() > 1 || (channels.size() == 1 && channels[0] != 0))
            throw std::runtime_error("KA9Q: only channel 0");
        if (m_dataFd >= 0)
            throw std::runtime_error("KA9Q: stream already open");

        int encoding;
        if (format == SOAPY_SDR_CF32) {
            encoding = kEncodingF32;
            m_frameBytes = 8;
        } else if (format == SOAPY_SDR_CS16) {
            encoding = kEncodingS16;
            m_frameBytes = 4;
        } else {
            throw std::runtime_error("KA9Q: unsupported format " + format);
        }
        {
            std::lock_guard<std::mutex> lock(m_cmdMutex);
            m_wantEncoding = encoding;
            command([&](ka9q::Writer &w) { w.integer(ka9q::OUTPUT_ENCODING, encoding); });
        }
        auto s = status();
        if (int(s.integer(ka9q::OUTPUT_ENCODING)) != encoding)
            throw std::runtime_error("KA9Q: radiod did not accept encoding for " + format);
        auto dest = s.socket(ka9q::OUTPUT_DATA_DEST_SOCKET);
        if (!dest)
            throw std::runtime_error("KA9Q: radiod reported no data destination");
        m_dataFd = openGroupSocket(*dest, m_iface);
        int rcvbuf = 8 << 20;   // a few hundred ms at multi-Msps rates
        setsockopt(m_dataFd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
        SoapySDR::logf(SOAPY_SDR_DEBUG, "KA9Q: data group %s", formatAddr(*dest).c_str());
        return reinterpret_cast<SoapySDR::Stream *>(this);
    }

    void closeStream(SoapySDR::Stream *) override
    {
        if (m_dataFd >= 0)
            close(m_dataFd);
        m_dataFd = -1;
    }

    size_t getStreamMTU(SoapySDR::Stream *) const override { return kRtpPayloadBytes / m_frameBytes; }

    int activateStream(SoapySDR::Stream *, const int flags, const long long, const size_t) override
    {
        if (flags != 0)
            return SOAPY_SDR_NOT_SUPPORTED;
        // Drop whatever queued while the stream was idle.
        uint8_t scratch[2048];
        while (recv(m_dataFd, scratch, sizeof scratch, MSG_DONTWAIT) >= 0) {
        }
        m_pktLen = m_pktPos = 0;
        m_haveSeq = false;
        m_overflowPending = false;
        return 0;
    }

    int deactivateStream(SoapySDR::Stream *, const int, const long long) override { return 0; }

    int readStream(SoapySDR::Stream *, void *const *buffs, const size_t numElems, int &flags,
                   long long &timeNs, const long timeoutUs) override
    {
        flags = 0;
        if (m_overflowPending) {
            m_overflowPending = false;
            return SOAPY_SDR_OVERFLOW;
        }
        auto *out = static_cast<uint8_t *>(buffs[0]);
        const auto deadline = Clock::now() + std::chrono::microseconds(timeoutUs);
        size_t n = 0;
        while (n < numElems) {
            if (m_pktPos == m_pktLen) {
                // Block only until the first samples; after that take only
                // what is already queued.
                if (!receivePacket(n == 0 ? deadline : Clock::now()))
                    break;
                if (m_gap) {
                    m_gap = false;
                    if (n == 0)
                        return SOAPY_SDR_OVERFLOW;
                    m_overflowPending = true;
                    break;
                }
                continue;
            }
            if (n == 0 && m_pktTimeNs) {
                flags |= SOAPY_SDR_HAS_TIME;
                timeNs = *m_pktTimeNs + (long long)((m_pktPos / m_frameBytes) * 1e9 / m_pktRate);
            }
            size_t frames = std::min((m_pktLen - m_pktPos) / m_frameBytes, numElems - n);
            std::memcpy(out + n * m_frameBytes, m_pkt + m_pktPos, frames * m_frameBytes);
            m_pktPos += frames * m_frameBytes;
            n += frames;
        }
        return n == 0 ? SOAPY_SDR_TIMEOUT : int(n);
    }

    /*******************************************************************
     * Frequency
     ******************************************************************/

    std::vector<std::string> listFrequencies(const int, const size_t) const override { return {"RF"}; }

    void setFrequency(const int, const size_t, const std::string &name, const double frequency,
                      const SoapySDR::Kwargs &) override
    {
        if (name != "RF")
            throw std::runtime_error("KA9Q: unknown frequency element " + name);
        if (!(frequency > 0) || !std::isfinite(frequency))
            throw std::runtime_error("KA9Q: frequency must be positive");
        std::lock_guard<std::mutex> lock(m_cmdMutex);
        m_wantFrequency = frequency;
        command([&](ka9q::Writer &w) { w.f64(ka9q::RADIO_FREQUENCY, frequency); });
    }

    double getFrequency(const int, const size_t, const std::string &) const override
    {
        return status().real(ka9q::RADIO_FREQUENCY);
    }

    // radiod can also retune the front end's first LO, when it has one, to
    // follow a channel outside this window; that range isn't reported.
    SoapySDR::RangeList getFrequencyRange(const int, const size_t, const std::string &) const override
    {
        auto s = status();
        double lo = s.real(ka9q::FIRST_LO_FREQUENCY);
        return {SoapySDR::Range(std::max(0.0, lo + s.real(ka9q::FE_LOW_EDGE)), lo + s.real(ka9q::FE_HIGH_EDGE))};
    }

    /*******************************************************************
     * Sample rate and bandwidth
     ******************************************************************/

    void setSampleRate(const int, const size_t, const double rate) override
    {
        if (!(rate > 0))
            throw std::runtime_error("KA9Q: sample rate must be positive");
        std::lock_guard<std::mutex> lock(m_cmdMutex);
        m_wantRate = int(std::lround(rate));
        command([&](ka9q::Writer &w) {
            // Samprate first: radiod clamps the edges to the rate in force.
            w.integer(ka9q::OUTPUT_SAMPRATE, uint64_t(*m_wantRate));
            writeEdges(w);
        });
        int got = int(status().integer(ka9q::OUTPUT_SAMPRATE));
        if (got != *m_wantRate)
            SoapySDR::logf(SOAPY_SDR_WARNING, "KA9Q: asked for %d samples/s, radiod is at %d", *m_wantRate, got);
    }

    double getSampleRate(const int, const size_t) const override
    {
        return double(status().integer(ka9q::OUTPUT_SAMPRATE));
    }

    SoapySDR::RangeList getSampleRateRange(const int, const size_t) const override
    {
        double step = rateStep();
        return {SoapySDR::Range(step, maxRate(), step)};
    }

    std::vector<double> listSampleRates(const int, const size_t) const override
    {
        double step = rateStep(), max = maxRate();
        std::vector<double> rates;
        for (double r : {12e3, 24e3, 48e3, 96e3, 192e3, 384e3, 768e3, 1e6, 2e6, 4e6, 5e6, 8e6, 10e6, 16e6, 20e6, 32e6, 40e6, 64e6}) {
            if (r <= max && std::fmod(r, step) == 0)
                rates.push_back(r);
        }
        return rates;
    }

    void setBandwidth(const int, const size_t, const double bw) override
    {
        std::lock_guard<std::mutex> lock(m_cmdMutex);
        m_wantBandwidth = bw > 0 ? std::optional<double>(bw) : std::nullopt;   // 0 = follow the rate
        command([&](ka9q::Writer &w) { writeEdges(w); });
    }

    double getBandwidth(const int, const size_t) const override
    {
        auto s = status();
        return s.real(ka9q::HIGH_EDGE) - s.real(ka9q::LOW_EDGE);
    }

    SoapySDR::RangeList getBandwidthRange(const int, const size_t) const override
    {
        return {SoapySDR::Range(0, double(status().integer(ka9q::OUTPUT_SAMPRATE)))};
    }

    /*******************************************************************
     * Gain: radiod's channel gain and AGC. The front end's RF gain and
     * attenuation are shared by every channel, so they are sensors here.
     ******************************************************************/

    std::vector<std::string> listGains(const int, const size_t) const override { return {"GAIN"}; }

    bool hasGainMode(const int, const size_t) const override { return true; }

    void setGainMode(const int, const size_t, const bool automatic) override
    {
        std::lock_guard<std::mutex> lock(m_cmdMutex);
        m_wantAgc = automatic;
        command([&](ka9q::Writer &w) { writeGain(w); });
    }

    bool getGainMode(const int, const size_t) const override { return status().integer(ka9q::AGC_ENABLE) != 0; }

    void setGain(const int, const size_t, const std::string &name, const double value) override
    {
        if (name != "GAIN")
            throw std::runtime_error("KA9Q: unknown gain element " + name);
        std::lock_guard<std::mutex> lock(m_cmdMutex);
        m_wantGain = value;
        m_wantAgc = false;   // radiod turns AGC off on any GAIN command
        command([&](ka9q::Writer &w) { writeGain(w); });
    }

    double getGain(const int, const size_t, const std::string &) const override
    {
        return status().real(ka9q::GAIN);
    }

    // One element, so the overall gain is that element (Soapy's default would
    // offset it to start at 0).
    void setGain(const int dir, const size_t ch, const double value) override { setGain(dir, ch, "GAIN", value); }
    double getGain(const int dir, const size_t ch) const override { return getGain(dir, ch, "GAIN"); }
    SoapySDR::Range getGainRange(const int dir, const size_t ch) const override { return getGainRange(dir, ch, "GAIN"); }

    SoapySDR::Range getGainRange(const int, const size_t, const std::string &) const override
    {
        return SoapySDR::Range(-100, 100, 0.5);   // radiod takes any dB value; this keeps sliders sane
    }

    /*******************************************************************
     * Sensors
     ******************************************************************/

    std::vector<std::string> listSensors() const override
    {
        std::vector<std::string> keys;
        for (const auto &d : kSensors)
            keys.push_back(d.key);
        return keys;
    }

    SoapySDR::ArgInfo getSensorInfo(const std::string &key) const override
    {
        SoapySDR::ArgInfo info;
        const SensorDef &d = sensor(key);
        info.key = d.key;
        info.name = d.key;
        info.units = d.units;
        info.description = d.description;
        info.type = d.integer ? SoapySDR::ArgInfo::INT : SoapySDR::ArgInfo::FLOAT;
        return info;
    }

    std::string readSensor(const std::string &key) const override
    {
        const SensorDef &d = sensor(key);
        auto s = status();
        return d.integer ? std::to_string(s.integer(d.tag)) : std::to_string(s.real(d.tag, NAN));
    }

    std::vector<std::string> listSensors(const int, const size_t) const override { return listSensors(); }
    SoapySDR::ArgInfo getSensorInfo(const int, const size_t, const std::string &key) const override
    {
        return getSensorInfo(key);
    }
    std::string readSensor(const int, const size_t, const std::string &key) const override { return readSensor(key); }

private:
    /*******************************************************************
     * Commands and status
     ******************************************************************/

    // Everything this driver controls, PRESET first. radiod applies PRESET
    // before the rest regardless of position, then the rest in packet order.
    // Called with m_cmdMutex held.
    void writeFullState(ka9q::Writer &w)
    {
        w.str(ka9q::PRESET, "iq");
        w.integer(ka9q::LIFETIME, kLifetimeBlocks);
        w.integer(ka9q::OUTPUT_CHANNELS, 2);
        w.integer(ka9q::OUTPUT_ENCODING, uint64_t(m_wantEncoding));
        if (m_dataOverride)
            w.socket(ka9q::OUTPUT_DATA_DEST_SOCKET, *m_dataOverride);
        if (m_wantRate)
            w.integer(ka9q::OUTPUT_SAMPRATE, uint64_t(*m_wantRate));
        writeEdges(w);
        if (m_wantFrequency)
            w.f64(ka9q::RADIO_FREQUENCY, *m_wantFrequency);
        writeGain(w);
    }

    // The iq preset's own edges stand until a rate or bandwidth is chosen.
    void writeEdges(ka9q::Writer &w)
    {
        double bw = m_wantBandwidth ? *m_wantBandwidth : m_wantRate ? 0.98 * *m_wantRate : 0;
        if (bw > 0) {
            w.f32(ka9q::LOW_EDGE, float(-bw / 2));
            w.f32(ka9q::HIGH_EDGE, float(bw / 2));
        }
    }

    void writeGain(ka9q::Writer &w)
    {
        if (m_wantAgc)
            w.integer(ka9q::AGC_ENABLE, 1);
        else
            w.f32(ka9q::GAIN, float(m_wantGain));   // also turns AGC off
    }

    void send(const std::vector<uint8_t> &pkt)
    {
        if (sendto(m_statusFd, pkt.data(), pkt.size(), 0, reinterpret_cast<const sockaddr *>(&m_statusGroup),
                   sizeof m_statusGroup) < 0)
            SoapySDR::logf(SOAPY_SDR_WARNING, "KA9Q: send: %s", strerror(errno));
    }

    // Sends a tagged command and waits for radiod to echo the tag. One
    // command in flight at a time: radiod queues only two per channel and
    // drops the rest silently. One retransmit, as ka9q-api.md permits.
    // Called with m_cmdMutex held.
    bool command(const std::function<void(ka9q::Writer &)> &fill)
    {
        for (int attempt = 0; attempt < 2; attempt++) {
            uint32_t tag = m_tagDist(m_rng);
            ka9q::Writer w;
            w.integer(ka9q::OUTPUT_SSRC, m_ssrc).integer(ka9q::COMMAND_TAG, tag);
            fill(w);
            send(w.finish());
            std::unique_lock<std::mutex> lock(m_stateMutex);
            if (m_stateCv.wait_for(lock, kCommandTimeout, [&] {
                    return m_haveStatus && m_status.integer(ka9q::COMMAND_TAG) == tag;
                }))
                return true;
        }
        SoapySDR::logf(SOAPY_SDR_WARNING, "KA9Q: radiod did not confirm a command to ssrc %u", m_ssrc);
        return false;
    }

    ka9q::Packet status() const
    {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        return m_status;
    }

    // radiod rounds output rates to a multiple of 2 * block rate * (overlap - 1)
    // (modes.c round_samprate), which is 2 * input rate / (FIR length - 1).
    double rateStep() const
    {
        auto s = status();
        double m = double(s.integer(ka9q::FILTER_FIR_LENGTH));
        double step = m > 1 ? 2.0 * double(s.integer(ka9q::INPUT_SAMPRATE)) / (m - 1) : 0;
        return step > 0 ? step : 400;
    }

    double maxRate() const
    {
        auto s = status();
        double in = double(s.integer(ka9q::INPUT_SAMPRATE));
        return s.integer(ka9q::FE_ISREAL) ? in / 2 : in;
    }

    static const SensorDef &sensor(const std::string &key)
    {
        for (const auto &d : kSensors) {
            if (key == d.key)
                return d;
        }
        throw std::runtime_error("KA9Q: unknown sensor " + key);
    }

    // Receives radiod's replies, and polls our channel when nothing has been
    // heard for a while. Polls keep the channel's LIFETIME from running out
    // and the sensors fresh. Per ka9q-api.md, the poll timer is randomised
    // and restarts whenever any status for our SSRC arrives.
    void statusLoop()
    {
        std::mt19937 rng{std::random_device{}()};
        std::uniform_int_distribution<int> jitter(900, 1100);
        auto nextPoll = Clock::now() + kPollInterval;
        std::vector<uint8_t> buf(65536);
        while (!m_stop) {
            auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(nextPoll - Clock::now());
            pollfd pfd{m_statusFd, POLLIN, 0};
            int timeout = int(std::clamp<long long>(wait.count(), 0, 100));
            if (poll(&pfd, 1, timeout) > 0) {
                ssize_t len = recv(m_statusFd, buf.data(), buf.size(), 0);
                auto p = len > 0 ? ka9q::Packet::parse(buf.data(), size_t(len)) : std::nullopt;
                if (p && p->type == ka9q::STATUS && p->integer(ka9q::OUTPUT_SSRC) == m_ssrc) {
                    // A radiod restart loses our channel; the next poll then
                    // re-creates it from radiod's template, which has no LIFETIME.
                    if (p->has(ka9q::LIFETIME) && p->integer(ka9q::LIFETIME) == 0)
                        m_recreate = true;
                    {
                        std::lock_guard<std::mutex> lock(m_stateMutex);
                        m_status = std::move(*p);
                        m_haveStatus = true;
                        m_timing.pt = m_status.has(ka9q::RTP_PT) ? int(m_status.integer(ka9q::RTP_PT)) : -1;
                        m_timing.rate = double(m_status.integer(ka9q::OUTPUT_SAMPRATE));
                        m_timing.valid = m_status.has(ka9q::RTP_TIMESNAP) && m_status.has(ka9q::GPS_TIME);
                        m_timing.snap = uint32_t(m_status.integer(ka9q::RTP_TIMESNAP));
                        m_timing.gpsNs = int64_t(m_status.integer(ka9q::GPS_TIME));
                    }
                    m_stateCv.notify_all();
                    nextPoll = m_recreate ? Clock::now() : Clock::now() + std::chrono::milliseconds(jitter(rng));
                }
                continue;
            }
            if (Clock::now() < nextPoll)
                continue;
            nextPoll = Clock::now() + std::chrono::milliseconds(jitter(rng));
            // Skip while a command is in flight; its reply refreshes us anyway.
            std::unique_lock<std::mutex> lock(m_cmdMutex, std::try_to_lock);
            if (!lock)
                continue;
            ka9q::Writer w;
            w.integer(ka9q::OUTPUT_SSRC, m_ssrc);
            if (m_recreate.exchange(false)) {
                SoapySDR::log(SOAPY_SDR_WARNING, "KA9Q: channel lost (radiod restart?); recreating");
                w.integer(ka9q::COMMAND_TAG, m_tagDist(rng));
                writeFullState(w);
            }
            send(w.finish());
        }
    }

    void stopStatusThread()
    {
        m_stop = true;
        if (m_statusThread.joinable())
            m_statusThread.join();
    }

    /*******************************************************************
     * RTP receive (stream thread only)
     ******************************************************************/

    // Loads the next RTP packet for our SSRC into m_pkt. False on timeout.
    bool receivePacket(Clock::time_point deadline)
    {
        for (;;) {
            auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
            pollfd pfd{m_dataFd, POLLIN, 0};
            if (poll(&pfd, 1, int(std::max<long long>(left.count(), 0))) <= 0)
                return false;
            ssize_t len = recv(m_dataFd, m_buf, sizeof m_buf, MSG_DONTWAIT);
            if (len <= 0)
                continue;
            auto h = ka9q::parseRtp(m_buf, size_t(len));
            if (!h || h->ssrc != m_ssrc)
                continue;   // other channels share the data group

            Timing t;
            {
                std::lock_guard<std::mutex> lock(m_stateMutex);
                t = m_timing;
            }
            // Packets from before an encoding or rate change carry the old
            // payload type; radiod reports the current one.
            if (t.pt >= 0 && h->payloadType != t.pt)
                continue;
            if (m_haveSeq) {
                int16_t delta = int16_t(h->sequence - m_lastSeq);
                if (delta <= 0 && delta > -64)
                    continue;   // duplicate or reordered late
                if (delta != 1)   // a loss, or a recreated channel's new sequence
                    m_gap = true;
            }
            m_haveSeq = true;
            m_lastSeq = h->sequence;

            m_pkt = m_buf + h->payloadOffset;
            m_pktLen = h->payloadLen - h->payloadLen % m_frameBytes;
            m_pktPos = 0;
            // RTP_TIMESNAP is the RTP timestamp at the status packet's GPS_TIME.
            m_pktRate = t.rate;
            if (t.valid && t.rate > 0) {
                int32_t frames = int32_t(h->timestamp - t.snap);
                m_pktTimeNs = t.gpsNs + kGpsToUnixNs + int64_t(frames * 1e9 / t.rate);
            } else {
                m_pktTimeNs.reset();
            }
            return true;
        }
    }

    // Configuration
    std::string m_statusSpec;
    std::string m_iface;
    sockaddr_in m_statusGroup{};
    std::optional<sockaddr_in> m_dataOverride;
    uint32_t m_ssrc = 0;
    int m_statusFd = -1;

    // What we asked radiod for (m_cmdMutex). Unset values are left to the preset.
    std::mutex m_cmdMutex;
    int m_wantEncoding = kEncodingF32;
    std::optional<int> m_wantRate;
    std::optional<double> m_wantFrequency;
    std::optional<double> m_wantBandwidth;
    bool m_wantAgc = false;
    double m_wantGain = 0;
    std::mt19937 m_rng{std::random_device{}()};
    std::uniform_int_distribution<uint32_t> m_tagDist{1, 0xffffffffu};

    // What radiod last reported for our channel (m_stateMutex)
    mutable std::mutex m_stateMutex;
    std::condition_variable m_stateCv;
    ka9q::Packet m_status;
    bool m_haveStatus = false;
    // The fields the RTP path needs, so it need not copy m_status per packet.
    struct Timing {
        int pt = -1;
        double rate = 0;
        bool valid = false;
        uint32_t snap = 0;     // RTP timestamp at...
        int64_t gpsNs = 0;     // ...this GPS time
    } m_timing;

    std::thread m_statusThread;
    std::atomic<bool> m_stop{false};
    std::atomic<bool> m_recreate{false};

    // Stream state
    int m_dataFd = -1;
    size_t m_frameBytes = 8;
    uint8_t m_buf[65536];
    const uint8_t *m_pkt = nullptr;
    size_t m_pktLen = 0;
    size_t m_pktPos = 0;
    double m_pktRate = 0;
    std::optional<int64_t> m_pktTimeNs;
    bool m_haveSeq = false;
    uint16_t m_lastSeq = 0;
    bool m_gap = false;
    bool m_overflowPending = false;
};

/***********************************************************************
 * Discovery: radiod advertises its status group as _ka9q-ctl._udp.
 * ka9q-radio itself browses by running avahi-browse, so this does too.
 **********************************************************************/

static SoapySDR::KwargsList findKA9Q(const SoapySDR::Kwargs &args)
{
    SoapySDR::KwargsList results;
    auto passThrough = [&](SoapySDR::Kwargs dev) {
        for (const char *k : {"ssrc", "data", "iface"}) {
            if (args.count(k))
                dev[k] = args.at(k);
        }
        results.push_back(dev);
    };

    if (args.count("status")) {
        passThrough({{"status", args.at("status")}, {"label", "ka9q-radio " + args.at("status")}});
        return results;
    }

    FILE *fp = popen("avahi-browse -tprk _ka9q-ctl._udp 2>/dev/null", "r");
    if (!fp)
        return results;
    std::set<std::string> seen;
    char line[1024];
    while (fgets(line, sizeof line, fp)) {
        // =;iface;IPv4;name;type;domain;host;address;port;txt
        std::vector<std::string> f;
        std::string cur;
        for (const char *c = line; *c && *c != '\n'; c++) {
            if (*c == ';') {
                f.push_back(cur);
                cur.clear();
            } else {
                cur += *c;
            }
        }
        f.push_back(cur);
        if (f.size() < 9 || f[0] != "=" || f[2] != "IPv4" || !seen.insert(f[6]).second)
            continue;
        std::string name;   // avahi escapes as \DDD decimal
        for (size_t i = 0; i < f[3].size(); i++) {
            if (f[3][i] == '\\' && i + 3 < f[3].size() && isdigit((unsigned char)f[3][i + 1])) {
                name += char(std::stoi(f[3].substr(i + 1, 3)));
                i += 3;
            } else {
                name += f[3][i];
            }
        }
        passThrough({{"status", f[6]}, {"label", name + " (" + f[6] + ")"}});
    }
    pclose(fp);
    return results;
}

static SoapySDR::Device *makeKA9Q(const SoapySDR::Kwargs &args)
{
    return new KA9Q(args);
}

static SoapySDR::Registry registerKA9Q("ka9q", &findKA9Q, &makeKA9Q, SOAPY_SDR_ABI_VERSION);
