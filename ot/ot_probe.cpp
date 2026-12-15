// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 DH1RK
// Additional attribution term under section 7(b) of the GNU GPL v3: see ot/ADDITIONAL-TERMS.md.
//
// ot_probe: receive several DVB-S2 channels out of one wide capture with ot_sdr.dll and send each
// transport stream by UDP. Trial and test program of the library (DH1RK/open_tuner #322).

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#endif

#include "ot_sdr.h"
#include "dect2/dvbs/dvbs_gen.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using Clock = std::chrono::steady_clock;

namespace {

constexpr size_t kBlockSize = 65536;

volatile std::sig_atomic_t gStop = 0;
void onSignal(int) { gStop = 1; }

struct ChannelSpec {
    double freqMhz = 10491.5; // satellite frequency
    double sr = 1500e3;       // symbol rate, Hz
};

struct Options {
    std::string uri = "ip:192.168.2.40";
    std::string radio;          // the kind of radio: pluto (default), rtlsdr, rtltcp, sdrplay, airspy
    double moveMhz = 0;         // moves the centre of the capture by this much (ots_set_center) ...
    double moveAfter = 0;       // ... after this many seconds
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
              "  --uri ip:ADDRESS   radio (default ip:192.168.2.40; RTL-SDR: the number, rtl_tcp: host:port)\n"
              "  --radio KIND       pluto (default), rtlsdr, rtltcp, sdrplay or airspy\n"
              "  --move MHZ:SEC     after SEC seconds move the centre of the capture by MHZ (ots_set_center)\n"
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
        else if (a == "--radio") o.radio = v;
        else if (a == "--move") {
            const size_t colon = v.find(':');
            if (colon == std::string::npos) return false;
            o.moveMhz = std::atof(v.substr(0, colon).c_str());
            o.moveAfter = std::atof(v.c_str() + colon + 1);
        }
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

// Reads the transport stream of one channel from the library and sends it in datagrams of 7 packets.
class UdpOutput {
public:
    UdpOutput(ots_receiver* receiver, int channel, const std::string& host, int port) : receiver_(receiver), channel_(channel) {
        sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(static_cast<u_short>(port));
        inet_pton(AF_INET, host.c_str(), &addr_.sin_addr);
        thread_ = std::thread([this] { run(); });
    }
    ~UdpOutput() {
        quit_ = true;
        thread_.join();
        closesocket(sock_);
    }

private:
    void run() {
        constexpr size_t datagram = 7 * 188;
        std::vector<uint8_t> buffer(256 * 188), pending;
        while (!quit_) {
            const int n = ots_read_ts(receiver_, channel_, buffer.data(), static_cast<int>(buffer.size()), 100);
            if (n < 0) break;
            pending.insert(pending.end(), buffer.begin(), buffer.begin() + n);
            size_t sent = 0;
            for (; pending.size() - sent >= datagram; sent += datagram)
                sendto(sock_, reinterpret_cast<const char*>(pending.data() + sent), static_cast<int>(datagram), 0,
                       reinterpret_cast<const sockaddr*>(&addr_), sizeof addr_);
            pending.erase(pending.begin(), pending.begin() + sent);
        }
    }

    ots_receiver* receiver_;
    int channel_;
    SOCKET sock_;
    sockaddr_in addr_{};
    std::atomic<bool> quit_{false};
    std::thread thread_;
};

// Figures of one channel collected for the summary.
struct Tally {
    int reports = 0, locked = 0;
    double merSum = 0;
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
void printSpectrum(ots_receiver* receiver, double rate, double centerMhz) {
    std::vector<float> db(OTS_SPECTRUM_BINS);
    float floor = 0;
    if (!ots_get_spectrum(receiver, db.data(), static_cast<int>(db.size()), &floor)) return;
    constexpr double stepHz = 250e3;
    std::puts("Capture spectrum (strongest value per 250 kHz, dB above the noise floor):");
    for (double lo = -rate / 2; lo < rate / 2 - 1; lo += stepHz) {
        const size_t from = static_cast<size_t>((lo + rate / 2) / rate * db.size());
        const size_t to = std::min(db.size(), static_cast<size_t>((lo + stepHz + rate / 2) / rate * db.size()));
        if (from >= to) continue;
        const double above = *std::max_element(db.begin() + from, db.begin() + to) - floor;
        std::printf("  %10.3f MHz %5.1f %s\n", centerMhz + (lo + stepHz / 2) / 1e6, above,
                    std::string(static_cast<size_t>(std::max(0.0, std::min(60.0, above))), '#').c_str());
    }
}

void report(ots_receiver* receiver, int channel, Tally& tally) {
    ots_channel_status s;
    ots_get_channel_status(receiver, channel, &s);
    tally.reports++;
    if (s.state == 2) { tally.locked++; tally.merSum += s.mer_db; }
    std::printf("   #%d %9.3f MHz %5.0f kS  %s  MER %4.1f dB  %-6s %-5s %5.0f kbit/s  CC %llu  lost %llu  '%s'\n", channel + 1,
                s.freq / 1e6, s.symbol_rate / 1e3, s.state == 2 ? "LOCK  " : s.state == 1 ? "partly" : "search", s.mer_db,
                s.modulation[0] ? s.modulation : "-", s.code_rate[0] ? s.code_rate : "-", s.bitrate / 1e3,
                static_cast<unsigned long long>(s.ts_cc_errors), static_cast<unsigned long long>(s.lost_samples),
                s.service[0] ? s.service : "-");
}

} // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parse(argc, argv, o)) { usage(); return 2; }
    std::signal(SIGINT, onSignal);
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    ots_config config{};
    config.sample_rate = o.rate;
    config.center_freq = o.centerMhz * 1e6;
    config.lnb_lo = o.lnbMhz * 1e6;
    config.gain_db = o.gainDb;
    config.sample_bits = o.cs8 ? 8 : 16;
    config.use_gpu = o.cpuOnly ? 0 : 1;
    if (!o.selftest) {
        std::snprintf(config.uri, sizeof config.uri, "%s", o.uri.c_str());
        std::snprintf(config.radio, sizeof config.radio, "%s", o.radio.c_str());
    }

    std::vector<float> test;
    std::vector<int16_t> signal;
    if (o.selftest) {
        if (o.seconds <= 0) o.seconds = 20;
        std::printf("Making %.0f s of test signal ...\n", o.seconds);
        signal = makeTestSignal(o, o.seconds);
        test.resize(2 * kBlockSize);
    }

    char error[256] = "";
    ots_receiver* receiver = ots_create(&config, error, sizeof error);
    if (!receiver) {
        std::printf("Cannot start: %s\n", error);
        return 1;
    }
    ots_radio_status radio;
    ots_get_radio_status(receiver, &radio);
    if (!o.selftest)
        std::printf("Radio %s at %.3f MHz IF, %.3f Msps, %d bit\n", o.uri.c_str(), o.centerMhz - o.lnbMhz, radio.sample_rate / 1e6,
                    radio.sample_bits);

    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
    std::vector<std::unique_ptr<UdpOutput>> outputs;
    for (size_t i = 0; i < o.channels.size(); i++) {
        const int number = static_cast<int>(i);
        const int result = ots_set_channel(receiver, number, o.channels[i].freqMhz * 1e6, o.channels[i].sr);
        if (result != OTS_OK) {
            std::printf("Channel #%zu: %s\n", i + 1,
                        result == OTS_ERROR_WINDOW ? "outside the capture window" : "cannot be set up");
            outputs.clear();
            ots_destroy(receiver);
            return 2;
        }
        const int port = o.udpPort + number;
        std::printf("Channel #%zu: %.3f MHz, %.0f kS, TS to udp://%s:%d\n", i + 1, o.channels[i].freqMhz, o.channels[i].sr / 1e3,
                    o.udpHost.c_str(), port);
        outputs.push_back(std::make_unique<UdpOutput>(receiver, number, o.udpHost, port));
    }

    std::vector<Tally> tallies(o.channels.size());
    uint64_t fed = 0, lastSamples = 0;
    const auto begin = Clock::now();
    auto lastPrint = begin;
    const double firstCpu = cpuSeconds();
    double lastCpu = firstCpu;

    bool moved = false;
    while (!gStop) {
        if (o.moveMhz != 0 && !moved && std::chrono::duration<double>(Clock::now() - begin).count() >= o.moveAfter) {
            moved = true;
            o.centerMhz += o.moveMhz;
            const int off = ots_set_center(receiver, o.centerMhz * 1e6);
            std::printf("Centre moved to %.3f MHz: %s %d\n", o.centerMhz, off >= 0 ? "channels switched off:" : "error", off);
        }
        if (o.selftest) {
            // played at the real rate, so the load figures mean the same as with a radio
            if (fed + kBlockSize > signal.size() / 2) break;
            if (static_cast<double>(fed) < std::chrono::duration<double>(Clock::now() - begin).count() * o.rate) {
                for (size_t i = 0; i < 2 * kBlockSize; i++) test[i] = signal[2 * fed + i] / 32768.0f;
                ots_feed(receiver, test.data(), static_cast<int>(kBlockSize));
                fed += kBlockSize;
            } else std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } else std::this_thread::sleep_for(std::chrono::milliseconds(50));

        const auto now = Clock::now();
        const double since = std::chrono::duration<double>(now - lastPrint).count();
        if (since >= 2.0) {
            const double cpu = cpuSeconds();
            ots_get_radio_status(receiver, &radio);
            std::printf("%5.0f s  in %6.3f Msps  lost %llu  cpu %3.0f%%%s\n", std::chrono::duration<double>(now - begin).count(),
                        (radio.samples - lastSamples) / since / 1e6, static_cast<unsigned long long>(radio.lost_samples),
                        (cpu - lastCpu) / since * 100.0, radio.receiving ? "" : "  NO SIGNAL FROM THE RADIO");
            for (size_t i = 0; i < tallies.size(); i++) report(receiver, static_cast<int>(i), tallies[i]);
            if (radio.note[0]) std::printf("         radio: %s\n", radio.note);
            lastPrint = now;
            lastSamples = radio.samples;
            lastCpu = cpu;
        }
        if (o.seconds > 0 && std::chrono::duration<double>(now - begin).count() >= o.seconds) break;
    }

    const double ran = std::chrono::duration<double>(Clock::now() - begin).count();
    const double load = (cpuSeconds() - firstCpu) / ran * 100.0;
    printSpectrum(receiver, o.rate, o.centerMhz);
    ots_get_radio_status(receiver, &radio);
    std::printf("Summary: %.0f s, input %.3f Msps, lost at the input %llu, cpu %.0f%% (100%% = one core)\n", ran,
                radio.samples / ran / 1e6, static_cast<unsigned long long>(radio.lost_samples), load);
    for (size_t i = 0; i < tallies.size(); i++) {
        ots_channel_status s;
        ots_get_channel_status(receiver, static_cast<int>(i), &s);
        std::printf("   #%zu %9.3f MHz %5.0f kS  udp %d  locked %d/%d  MER %.1f dB  packets %llu  CC %llu  lost samples %llu\n", i + 1,
                    s.freq / 1e6, s.symbol_rate / 1e3, o.udpPort + static_cast<int>(i), tallies[i].locked, tallies[i].reports,
                    tallies[i].locked ? tallies[i].merSum / tallies[i].locked : 0.0,
                    static_cast<unsigned long long>(s.ts_packets), static_cast<unsigned long long>(s.ts_cc_errors),
                    static_cast<unsigned long long>(s.lost_samples));
    }
    outputs.clear();
    ots_destroy(receiver);
    WSACleanup();
    return 0;
}
