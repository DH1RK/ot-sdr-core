// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 DH1RK
//
// ot_probe: receive several DVB-S2 channels out of one wide capture with the OnAir core and send
// each transport stream by UDP. Trial program for the OpenTuner SDR source (DH1RK/open_tuner #322).

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#endif

#include "dect2/common/ring.h"
#include "dect2/dvbs/dvbs_gen.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/engine/channelizer.h"
#include "dect2/source/source.h"
#include "dect2/tv/ts.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using Clock = std::chrono::steady_clock;
using Block = std::shared_ptr<const std::vector<cf32>>;

namespace {

constexpr size_t kBlockSize = 65536;
constexpr double kQueueSeconds = 0.5; // signal that may wait for a slow channel before it is thrown away

volatile std::sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }

struct ChannelSpec {
    double freqMhz = 10491.5; // satellite frequency
    double sr = 1500e3;       // symbol rate, Hz
};

struct Options {
    std::string uri = "ip:192.168.2.40";
    double rate = 12e6;         // capture sample rate, Hz
    double centerMhz = 10494.5; // centre of the capture, satellite frequency
    double lnbMhz = 9360.0;     // LNB oscillator
    double gainDb = -1;         // < 0: the radio's slow AGC
    bool cs8 = false;           // 8 bit samples (Tezuka firmware)
    bool cpuOnly = false;       // error correction without the graphics card
    std::string udpHost = "127.0.0.1";
    int udpPort = 19001;        // first channel; the next ones count up
    double seconds = 0;         // 0 = until Ctrl+C
    bool selftest = false;      // own test signal instead of the radio
    std::vector<ChannelSpec> channels;
};

void usage() {
    std::puts("ot_probe [options]\n"
              "  --uri ip:ADDRESS   radio (default ip:192.168.2.40)\n"
              "  --channel MHZ:KS   satellite frequency and symbol rate, may be given several times\n"
              "                     (default 10491.5:1500, the beacon)\n"
              "  --center MHZ       centre of the capture (default 10494.5)\n"
              "  --rate MSPS        capture sample rate (default 12)\n"
              "  --lnb MHZ          LNB oscillator (default 9360)\n"
              "  --gain DB          manual gain (default: the radio's slow AGC)\n"
              "  --cs8              8 bit samples (Tezuka)\n"
              "  --cpu              error correction on the processor only\n"
              "  --udp HOST:PORT    transport stream of the first channel (default 127.0.0.1:19001),\n"
              "                     the other channels use the next ports\n"
              "  --seconds N        stop after N seconds\n"
              "  --selftest         no radio: receive generated test signals");
}

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--cs8") { o.cs8 = true; continue; }
        if (a == "--cpu") { o.cpuOnly = true; continue; }
        if (a == "--selftest") { o.selftest = true; continue; }
        if (i + 1 >= argc) return false;
        const std::string v = argv[++i];
        if (a == "--uri") o.uri = v;
        else if (a == "--center") o.centerMhz = std::atof(v.c_str());
        else if (a == "--rate") o.rate = std::atof(v.c_str()) * 1e6;
        else if (a == "--lnb") o.lnbMhz = std::atof(v.c_str());
        else if (a == "--gain") o.gainDb = std::atof(v.c_str());
        else if (a == "--seconds") o.seconds = std::atof(v.c_str());
        else if (a == "--channel") {
            const size_t colon = v.find(':');
            if (colon == std::string::npos) return false;
            ChannelSpec spec;
            spec.freqMhz = std::atof(v.substr(0, colon).c_str());
            spec.sr = std::atof(v.c_str() + colon + 1) * 1e3;
            if (spec.freqMhz <= 0 || spec.sr <= 0) return false;
            o.channels.push_back(spec);
        } else if (a == "--udp") {
            const size_t colon = v.rfind(':');
            if (colon == std::string::npos) return false;
            o.udpHost = v.substr(0, colon);
            o.udpPort = std::atoi(v.c_str() + colon + 1);
        } else return false;
    }
    if (o.channels.empty()) o.channels.push_back({});
    return o.rate > 0;
}

// Sends the transport stream in datagrams of 7 packets and keeps the figures for the status line.
class TsOutput {
public:
    TsOutput(const std::string& host, int port) {
        WSADATA wsa;
        WSAStartup(MAKEWORD(2, 2), &wsa);
        sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(static_cast<u_short>(port));
        inet_pton(AF_INET, host.c_str(), &addr_.sin_addr);
    }
    ~TsOutput() {
        closesocket(sock_);
        WSACleanup();
    }
    void packets(const uint8_t* pk, size_t count, double secs) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < count; i++) demux_.feed(pk + i * 188);
        demux_.advance(secs);
        pending_.insert(pending_.end(), pk, pk + count * 188);
        constexpr size_t datagram = 7 * 188;
        size_t sent = 0;
        for (; pending_.size() - sent >= datagram; sent += datagram)
            sendto(sock_, reinterpret_cast<const char*>(pending_.data() + sent), static_cast<int>(datagram), 0,
                   reinterpret_cast<const sockaddr*>(&addr_), sizeof addr_);
        pending_.erase(pending_.begin(), pending_.begin() + sent);
    }
    TsSnapshot snapshot() {
        std::lock_guard<std::mutex> lock(mutex_);
        return demux_.snapshot();
    }

private:
    SOCKET sock_;
    sockaddr_in addr_{};
    std::mutex mutex_;
    std::vector<uint8_t> pending_;
    TsDemux demux_;
};

// One receiver: takes the blocks of the capture, filters its channel out of them on its own thread
// and decodes it.
class Channel {
public:
    Channel(const ChannelSpec& spec, const Options& o, int port)
        : spec_(spec), port_(port), out_(o.udpHost, port), maxQueue_(static_cast<size_t>(o.rate * kQueueSeconds / kBlockSize) + 1) {
        offsetHz_ = (spec.freqMhz - o.centerMhz) * 1e6;
        // the receiver gets a rate with room around the carrier, never more than the capture has
        channelRate_ = std::min(o.rate, std::max(2e6, 3.0 * spec.sr));
    }
    ~Channel() { stop(); }

    bool start(const Options& o) {
        if (std::abs(offsetHz_) + spec_.sr * 1.35 / 2 > o.rate / 2) {
            std::printf("%.3f MHz is outside the capture window (%.3f MHz +- %.3f MHz).\n", spec_.freqMhz, o.centerMhz, o.rate / 2e6);
            return false;
        }
        if (!filter_.configure(o.rate, offsetHz_, channelRate_)) {
            std::puts("The channel filter cannot be set up for these rates.");
            return false;
        }
        receiver_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { out_.packets(pk, n, secs); });
        receiver_.configure(channelRate_);
        receiver_.setSymbolRate(spec_.sr);
        receiver_.setStandardHint(2);
        if (o.cpuOnly) receiver_.setComputeMode(0);
        if (!receiver_.ready()) {
            std::puts("The receiver does not accept this sample rate.");
            return false;
        }
        thread_ = std::thread([this] { run(); });
        return true;
    }

    void push(const Block& block) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.size() >= maxQueue_) {
                lost_ += queue_.front()->size();
                queue_.pop_front();
            }
            queue_.push_back(block);
        }
        cv_.notify_one();
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_ = true;
        }
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
        receiver_.resetNow(); // the decoder threads stop before the output goes away
        receiver_.setPacketCallback({});
    }

    // One status line; also collects the figures for the summary.
    void report(int number) {
        if (receiver_.telemetry(tel_, seq_)) seq_ = tel_.seq;
        const TsSnapshot ts = out_.snapshot();
        const std::string service = ts.services.empty() ? "-" : ts.services.front().name;
        reports_++;
        if (tel_.state == 2) { locked_++; merSum_ += tel_.merDb; }
        std::printf("   #%d %9.3f MHz %5.0f kS  %s  MER %4.1f dB  %-6s %-5s %5.0f kbit/s  CC %llu  lost %llu  '%s'\n", number,
                    spec_.freqMhz, spec_.sr / 1e3, tel_.state == 2 ? "LOCK  " : tel_.state == 1 ? "partly" : "search", tel_.merDb,
                    tel_.modulationName.empty() ? "-" : tel_.modulationName.c_str(), tel_.codeRate.empty() ? "-" : tel_.codeRate.c_str(),
                    tel_.netBitrate / 1e3, static_cast<unsigned long long>(ts.ccErrors),
                    static_cast<unsigned long long>(lost_.load()), service.c_str());
    }

    void summary(int number) {
        const TsSnapshot ts = out_.snapshot();
        std::printf("   #%d %9.3f MHz %5.0f kS  udp %d  locked %d/%d  MER %.1f dB  packets %llu  CC %llu  lost samples %llu\n", number,
                    spec_.freqMhz, spec_.sr / 1e3, port_, locked_, reports_, locked_ ? merSum_ / locked_ : 0.0,
                    static_cast<unsigned long long>(ts.totalPackets), static_cast<unsigned long long>(ts.ccErrors),
                    static_cast<unsigned long long>(lost_.load()));
    }

private:
    void run() {
        std::vector<cf32> output;
        for (;;) {
            Block block;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return quit_ || !queue_.empty(); });
                if (quit_) return;
                block = std::move(queue_.front());
                queue_.pop_front();
            }
            output.clear();
            filter_.process(block->data(), block->size(), output);
            if (!output.empty()) receiver_.feed(output.data(), output.size());
        }
    }

    ChannelSpec spec_;
    int port_;
    double offsetHz_ = 0, channelRate_ = 0;
    TsOutput out_;
    ChannelFilter filter_;
    DvbsReceiver receiver_;
    DvbsTelemetry tel_;
    uint64_t seq_ = 0;
    int reports_ = 0, locked_ = 0;
    double merSum_ = 0;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Block> queue_;
    size_t maxQueue_;
    std::atomic<uint64_t> lost_{0};
    bool quit_ = false;
    std::thread thread_;
};

// Test signals of all channels, made before the run starts so that making them does not count as
// receiver load. Kept as 16 bit pairs to save memory.
std::vector<int16_t> makeTestSignal(const Options& o, double seconds) {
    const size_t blocks = static_cast<size_t>(seconds * o.rate / kBlockSize) + 1;
    std::vector<std::vector<cf32>> parts(o.channels.size());
    std::vector<std::unique_ptr<dvbs::DvbsSignal>> generators;
    for (const ChannelSpec& spec : o.channels) {
        dvbs::DvbsSignalConfig cfg;
        cfg.tx.symbolRate = spec.sr;
        cfg.sampleRate = o.rate;
        cfg.cfoHz = (spec.freqMhz - o.centerMhz) * 1e6;
        cfg.snrDb = 15;
        cfg.seed = static_cast<uint32_t>(generators.size() + 1);
        generators.push_back(std::make_unique<dvbs::DvbsSignal>(cfg));
    }
    std::vector<int16_t> signal(blocks * kBlockSize * 2);
    const float scale = 32767.0f / static_cast<float>(o.channels.size());
    for (size_t b = 0; b < blocks && !gStop; b++) {
        std::vector<std::thread> workers;
        for (size_t c = 0; c < generators.size(); c++) {
            parts[c].resize(kBlockSize);
            workers.emplace_back([&, c] { generators[c]->generate(parts[c].data(), kBlockSize); });
        }
        for (std::thread& worker : workers) worker.join();
        int16_t* to = signal.data() + b * kBlockSize * 2;
        for (size_t i = 0; i < kBlockSize; i++) {
            float re = 0, im = 0;
            for (const auto& part : parts) { re += part[i].real(); im += part[i].imag(); }
            to[2 * i] = static_cast<int16_t>(std::clamp(re * scale, -32767.0f, 32767.0f));
            to[2 * i + 1] = static_cast<int16_t>(std::clamp(im * scale, -32767.0f, 32767.0f));
        }
    }
    return signal;
}

// Processor time of this process in seconds (all threads).
double cpuSeconds() {
    FILETIME created, exited, kernel, user;
    if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user)) return 0;
    auto seconds = [](const FILETIME& f) { return ((static_cast<uint64_t>(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; };
    return seconds(kernel) + seconds(user);
}

// A coarse picture of the whole capture, to see where the carriers really are.
void printSpectrum(const SpanScanner& scanner, double rate, double centerMhz) {
    const std::vector<float> db = scanner.spectrumDb();
    if (db.empty()) return;
    const double floor = scanner.floorDb();
    constexpr double stepHz = 250e3;
    std::puts("Capture spectrum (strongest value per 250 kHz, dB above the quietest part):");
    for (double lo = -rate / 2; lo < rate / 2 - 1; lo += stepHz) {
        const size_t from = static_cast<size_t>((lo + rate / 2) / rate * db.size());
        const size_t to = std::min(db.size(), static_cast<size_t>((lo + stepHz + rate / 2) / rate * db.size()));
        if (from >= to) continue;
        const double above = *std::max_element(db.begin() + from, db.begin() + to) - floor;
        std::printf("  %10.3f MHz %5.1f %s\n", centerMhz + (lo + stepHz / 2) / 1e6, above,
                    std::string(static_cast<size_t>(std::max(0.0, std::min(60.0, above))), '#').c_str());
    }
}

} // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parse(argc, argv, o)) { usage(); return 2; }
    std::signal(SIGINT, onSignal);
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    std::vector<std::unique_ptr<Channel>> channels;
    for (size_t i = 0; i < o.channels.size(); i++) {
        const int port = o.udpPort + static_cast<int>(i);
        auto channel = std::make_unique<Channel>(o.channels[i], o, port);
        if (!channel->start(o)) return 2;
        std::printf("Channel #%zu: %.3f MHz, %.0f kS, TS to udp://%s:%d\n", i + 1, o.channels[i].freqMhz, o.channels[i].sr / 1e3,
                    o.udpHost.c_str(), port);
        channels.push_back(std::move(channel));
    }

    IqRing ring(1u << 24);
    std::unique_ptr<IqSource> source;
    std::vector<int16_t> test;
    if (o.selftest) {
        if (o.seconds <= 0) o.seconds = 20;
        std::printf("Making %.0f s of test signal ...\n", o.seconds);
        test = makeTestSignal(o, o.seconds);
    } else {
        DeviceInfo device;
        device.kind = DeviceInfo::Native;
        device.board = "pluto";
        device.name = "pluto";
        device.nativeArgs = o.uri;

        TuneSettings tune;
        tune.centerHz = (o.centerMhz - o.lnbMhz) * 1e6;
        tune.sampleRate = o.rate;
        tune.rateChosen = true;
        tune.bandwidthMhz = o.rate / 1e6;
        if (o.gainDb >= 0) { tune.gainDb = o.gainDb; tune.radio["gainmode"] = "manual"; }
        else tune.radio["gainmode"] = "slow_attack";
        if (o.cs8) tune.radio["iqformat"] = "cs8";

        source = makeSource(device);
        std::string error;
        if (!source || !source->start(tune, ring, error)) {
            std::printf("Cannot start the radio: %s\n", error.empty() ? "no driver" : error.c_str());
            return 1;
        }
        std::printf("Radio %s at %.3f MHz IF, %.3f Msps%s\n", o.uri.c_str(), tune.centerHz / 1e6, source->sampleRate() / 1e6,
                    o.cs8 ? ", 8 bit" : "");
        if (std::abs(source->sampleRate() - o.rate) > 1.0) {
            std::puts("The radio runs at another rate than asked for, stopping.");
            source->stop();
            return 1;
        }
    }

    SpanScanner scanner;
    scanner.configure(o.rate);
    uint64_t samples = 0, lastSamples = 0;
    const auto begin = Clock::now();
    auto lastPrint = begin;
    const double firstCpu = cpuSeconds();
    double lastCpu = firstCpu;

    while (!gStop) {
        std::shared_ptr<std::vector<cf32>> block;
        if (o.selftest) {
            // played at the real rate, so the load figures mean the same as with a radio
            if (samples + kBlockSize > test.size() / 2) break;
            if (static_cast<double>(samples) < std::chrono::duration<double>(Clock::now() - begin).count() * o.rate) {
                block = std::make_shared<std::vector<cf32>>(kBlockSize);
                const int16_t* from = test.data() + samples * 2;
                for (size_t i = 0; i < kBlockSize; i++)
                    (*block)[i] = cf32(from[2 * i] / 32768.0f, from[2 * i + 1] / 32768.0f);
            } else std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } else if (ring.waitData(kBlockSize, std::chrono::microseconds(100000))) {
            block = std::make_shared<std::vector<cf32>>(kBlockSize);
            block->resize(ring.read(block->data(), kBlockSize));
        }
        if (block && !block->empty()) {
            samples += block->size();
            scanner.feed(block->data(), block->size());
            const Block shared = block;
            for (auto& channel : channels) channel->push(shared);
        }

        const auto now = Clock::now();
        const double since = std::chrono::duration<double>(now - lastPrint).count();
        if (since >= 2.0) {
            const double cpu = cpuSeconds();
            std::printf("%5.0f s  in %6.3f Msps  lost %llu  cpu %3.0f%%\n", std::chrono::duration<double>(now - begin).count(),
                        (samples - lastSamples) / since / 1e6, static_cast<unsigned long long>(ring.dropped()),
                        (cpu - lastCpu) / since * 100.0);
            for (size_t i = 0; i < channels.size(); i++) channels[i]->report(static_cast<int>(i) + 1);
            if (source && !source->statusNote().empty()) std::printf("         radio: %s\n", source->statusNote().c_str());
            lastPrint = now;
            lastSamples = samples;
            lastCpu = cpu;
        }
        if (o.seconds > 0 && std::chrono::duration<double>(now - begin).count() >= o.seconds) break;
    }

    const double ran = std::chrono::duration<double>(Clock::now() - begin).count();
    const double load = (cpuSeconds() - firstCpu) / ran * 100.0;
    if (source) source->stop();
    printSpectrum(scanner, o.rate, o.centerMhz);
    std::printf("Summary: %.0f s, input %.3f Msps, lost at the input %llu, cpu %.0f%% (100%% = one core)\n", ran, samples / ran / 1e6,
                static_cast<unsigned long long>(ring.dropped()), load);
    for (size_t i = 0; i < channels.size(); i++) {
        channels[i]->summary(static_cast<int>(i) + 1);
        channels[i]->stop();
    }
    return 0;
}
