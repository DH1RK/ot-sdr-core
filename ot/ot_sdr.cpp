// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 DH1RK
// Additional attribution term under section 7(b) of the GNU GPL v3: see ot/ADDITIONAL-TERMS.md.

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "ot_sdr.h"

#include "dect2/common/diag.h"
#include "dect2/common/ring.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/engine/channelizer.h"
#include "dect2/source/source.h"
#include "dect2/tv/ts.h"
#include "source/native_common.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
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
constexpr double kQueueSeconds = 0.5;       // signal that may wait for a slow channel before it is thrown away
constexpr size_t kTsBufferBytes = 188 * 22000; // about 4 MB of transport stream may wait for the reader
constexpr double kSearchMarginHz = 80e3;    // free spectrum beside the carrier, which the carrier search needs (15 and 30 kHz lost signals)
constexpr double kWideSymbolRate = 1000e3;     // from here the low pass passes +- the symbol rate

// Low pass in front of a receiver (windowed sinc): its carrier search takes what it finds, so the neighbours of the wanted
// signal inside the channel would lead it between two carriers.
class NeighbourFilter {
public:
    void configure(double rate, double symbolRate) {
        double pass = 0.675 * symbolRate + kSearchMarginHz;   // half the carrier at roll-off 0.35, and the margin
        // A wide carrier needs more beside it: with 80 kHz the 1500 kS beacon was not found, with 240 kHz and more it was
        // (DH1RK/OpenReceiver#500).
        if (symbolRate >= kWideSymbolRate) pass = std::max(pass, symbolRate);
        const double transition = std::max(100e3, 0.2 * symbolRate);
        const double cutoff = (pass + transition / 2) / rate;
        taps_.clear();
        if (pass + transition >= rate / 2) return;   // the channel is not wider than that
        const size_t n = static_cast<size_t>(std::ceil(3.3 * rate / transition)) | 1;
        const double pi = 3.14159265358979323846, mid = (n - 1) / 2.0;
        double sum = 0;
        for (size_t i = 0; i < n; i++) {
            const double t = i - mid;
            const double h = (t == 0 ? 2 * cutoff : std::sin(2 * pi * cutoff * t) / (pi * t)) * (0.54 - 0.46 * std::cos(2 * pi * i / (n - 1)));
            taps_.push_back(static_cast<float>(h));
            sum += h;
        }
        for (float& h : taps_) h = static_cast<float>(h / sum);
        history_.assign(n - 1, cf32(0, 0));
    }

    const std::vector<cf32>& process(const std::vector<cf32>& in) {
        if (taps_.empty()) return in;
        history_.insert(history_.end(), in.begin(), in.end());
        const size_t n = taps_.size();
        out_.resize(in.size());
        const float* x = reinterpret_cast<const float*>(history_.data());
        for (size_t k = 0; k < out_.size(); k++) {
            float re = 0, im = 0;
            for (size_t i = 0; i < n; i++) {
                re += taps_[i] * x[2 * (k + i)];
                im += taps_[i] * x[2 * (k + i) + 1];
            }
            out_[k] = cf32(re, im);
        }
        history_.erase(history_.begin(), history_.begin() + in.size());
        return out_;
    }

private:
    std::vector<float> taps_;
    std::vector<cf32> history_, out_;
};

void copyText(char* to, size_t size, const std::string& from) {
    const size_t n = std::min(size - 1, from.size());
    std::memcpy(to, from.data(), n);
    to[n] = 0;
}

// One receiver: takes the blocks of the capture, filters its channel out of them on its own thread
// and decodes it. The transport stream waits in a buffer until it is read.
class Channel {
public:
    Channel(double freq, double symbolRate, double captureRate, double centerFreq)
        : freq_(freq), symbolRate_(symbolRate), maxQueue_(static_cast<size_t>(captureRate * kQueueSeconds / kBlockSize) + 1),
          offsetHz_(freq - centerFreq),
          // the receiver gets a rate with room around the carrier, never more than the capture has
          channelRate_(std::min(captureRate, std::max(2e6, 3.0 * symbolRate))) {}
    ~Channel() { close(); }

    void setStandard(int standard) { receiver_.setStandardHint(standard); }

    double freq() const { return freq_; }
    double symbolRate() const { return symbolRate_; }

    // the recent symbols of the last telemetry (refreshed with every status poll), thinned to at most maxPoints
    int constellation(float* iq, int maxPoints) {
        std::lock_guard<std::mutex> lock(telemetryMutex_);
        const size_t n = telemetry_.cells.size();
        if (n == 0 || maxPoints <= 0) return 0;
        const size_t step = (n + static_cast<size_t>(maxPoints) - 1) / static_cast<size_t>(maxPoints);
        int out = 0;
        for (size_t i = 0; i < n && out < maxPoints; i += step) {
            iq[out * 2] = telemetry_.cells[i].real();
            iq[out * 2 + 1] = telemetry_.cells[i].imag();
            out++;
        }
        return out;
    }

    bool start(double captureRate, bool useGpu, int standard) {
        if (!filter_.configure(captureRate, offsetHz_, channelRate_)) return false;
        neighbours_.configure(channelRate_, symbolRate_);
        receiver_.setPacketCallback([this](const uint8_t* pk, size_t n, double secs) { packets(pk, n, secs); });
        receiver_.configure(channelRate_);
        receiver_.setSymbolRate(symbolRate_);
        receiver_.setStandardHint(standard);
        if (!useGpu) receiver_.setComputeMode(0);
        if (!receiver_.ready()) return false;
        thread_ = std::thread([this] { run(); });
        return true;
    }

    void push(const Block& block) {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (queue_.size() >= maxQueue_) {
                lost_ += queue_.front()->size();
                queue_.pop_front();
            }
            queue_.push_back(block);
        }
        queueReady_.notify_one();
    }

    // Stops the threads and wakes a waiting reader.
    void close() {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            quit_ = true;
        }
        queueReady_.notify_all();
        if (thread_.joinable()) thread_.join();
        receiver_.resetNow(); // the decoder threads stop before the buffer goes away
        receiver_.setPacketCallback({});
        {
            std::lock_guard<std::mutex> lock(tsMutex_);
            closed_ = true;
        }
        tsReady_.notify_all();
    }

    int read(uint8_t* buffer, int size, int timeoutMs) {
        std::unique_lock<std::mutex> lock(tsMutex_);
        tsReady_.wait_for(lock, std::chrono::milliseconds(std::max(0, timeoutMs)), [this] { return closed_ || !ts_.empty(); });
        if (closed_) return -1;
        const size_t n = std::min(ts_.size(), static_cast<size_t>(std::max(0, size))) / 188 * 188;
        if (n) {
            std::memcpy(buffer, ts_.data(), n);
            ts_.erase(ts_.begin(), ts_.begin() + n);
        }
        return static_cast<int>(n);
    }

    void status(ots_channel_status& out) {
        out.freq = freq_;
        out.symbol_rate = symbolRate_;
        out.active = 1;
        out.lost_samples = lost_.load();
        {
            std::lock_guard<std::mutex> lock(telemetryMutex_);
            DvbsTelemetry fresh;
            if (receiver_.telemetry(fresh, telemetry_.seq)) telemetry_ = std::move(fresh);
            out.state = telemetry_.state;
            out.standard = telemetry_.standard;
            out.mer_db = telemetry_.merDb;
            out.carrier_snr_db = telemetry_.spectrumSnrDb;
            out.pre_fec_ber = telemetry_.preFecBer;
            out.level_dbfs = levelDbfs_.load();
            out.ldpc_iter_avg = telemetry_.ldpcIterAvg;
            out.lock_seconds = static_cast<float>(telemetry_.secsSinceLock);
            out.blocks_ok = telemetry_.blocksOk;
            out.blocks_bad = telemetry_.blocksBad;
            out.bch_ok = telemetry_.bchOk;
            out.bch_bad = telemetry_.bchBad;
            out.rs_corrected = telemetry_.rsCorrected;
            out.rs_failed = telemetry_.rsFailed;
            out.ts_packets_bad = telemetry_.packetsBad;
            copyText(out.signal_note, sizeof out.signal_note, telemetry_.signalNote);
            out.frame_size = telemetry_.frameSize;
            out.pilots = telemetry_.pilots ? 1 : 0;
            out.roll_off = telemetry_.rollOff;
            out.roll_off_source = telemetry_.rollOffSource;
            out.inverted = telemetry_.inverted ? 1 : 0;
            out.vcm = telemetry_.vcm ? 1 : 0;
            out.isi = telemetry_.isi;
            out.on_gpu = telemetry_.onGpu ? 1 : 0;
            out.carrier_offset_hz = telemetry_.cfoHz;
            // what the timing loop settled on is exact, the width of the spectrum is an estimate
            out.measured_symbol_rate = telemetry_.symbolRateLoop > 0 ? telemetry_.symbolRateLoop : telemetry_.symbolRateSpectrum;
            out.bitrate = telemetry_.netBitrate;
            copyText(out.modulation, sizeof out.modulation, telemetry_.modulationName);
            copyText(out.code_rate, sizeof out.code_rate, telemetry_.codeRate);
        }
        std::lock_guard<std::mutex> lock(tsMutex_);
        const TsSnapshot snapshot = demux_.snapshot();
        out.ts_packets = snapshot.totalPackets;
        out.ts_cc_errors = snapshot.ccErrors;
        out.ts_dropped_bytes = tsDropped_;
        if (!snapshot.services.empty()) {
            copyText(out.service, sizeof out.service, snapshot.services.front().name);
            copyText(out.provider, sizeof out.provider, snapshot.services.front().provider);
        }
    }

private:
    void packets(const uint8_t* pk, size_t count, double secs) {
        {
            std::lock_guard<std::mutex> lock(tsMutex_);
            for (size_t i = 0; i < count; i++) demux_.feed(pk + i * 188);
            demux_.advance(secs);
            ts_.insert(ts_.end(), pk, pk + count * 188);
            if (ts_.size() > kTsBufferBytes) {
                const size_t excess = (ts_.size() - kTsBufferBytes + 187) / 188 * 188;
                ts_.erase(ts_.begin(), ts_.begin() + excess);
                tsDropped_ += excess;
            }
        }
        tsReady_.notify_all();
    }

    // The mean power of the filtered channel over about a quarter of a second (0 dBFS = a full scale carrier, |x| = 1)
    void measureLevel(const std::vector<cf32>& samples) {
        for (const cf32& s : samples) levelSum_ += static_cast<double>(s.real()) * s.real() + static_cast<double>(s.imag()) * s.imag();
        levelCount_ += samples.size();
        if (levelCount_ >= static_cast<uint64_t>(channelRate_ / 4)) {
            levelDbfs_ = static_cast<float>(10.0 * std::log10(levelSum_ / static_cast<double>(levelCount_) + 1e-20));
            levelSum_ = 0;
            levelCount_ = 0;
        }
    }

    void run() {
        std::vector<cf32> output;
        for (;;) {
            Block block;
            {
                std::unique_lock<std::mutex> lock(queueMutex_);
                queueReady_.wait(lock, [this] { return quit_ || !queue_.empty(); });
                if (quit_) return;
                block = std::move(queue_.front());
                queue_.pop_front();
            }
            output.clear();
            filter_.process(block->data(), block->size(), output);
            if (!output.empty()) {
                measureLevel(output);   // the level keeps its meaning: the whole channel
                const std::vector<cf32>& own = neighbours_.process(output);
                receiver_.feed(own.data(), own.size());
            }
        }
    }

    const double freq_, symbolRate_;
    const size_t maxQueue_;
    const double offsetHz_, channelRate_;

    ChannelFilter filter_;
    NeighbourFilter neighbours_;
    DvbsReceiver receiver_;

    std::mutex queueMutex_;
    std::condition_variable queueReady_;
    std::deque<Block> queue_;
    std::atomic<uint64_t> lost_{0};
    std::atomic<float> levelDbfs_{-200.f};      // the level of the channel (#336), written by the channel thread
    double levelSum_ = 0;
    uint64_t levelCount_ = 0;
    bool quit_ = false;
    std::thread thread_;

    std::mutex telemetryMutex_;
    DvbsTelemetry telemetry_;

    std::mutex tsMutex_;
    std::condition_variable tsReady_;
    std::vector<uint8_t> ts_;
    uint64_t tsDropped_ = 0;
    TsDemux demux_;
    bool closed_ = false;
};

// The driver loads libiio by its name. Loading it first with its full path takes it, and what it needs,
// from the folder of this library, wherever the program that uses the library is.
void loadRadioLibrary() {
#ifdef _WIN32
    HMODULE self = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(&loadRadioLibrary), &self))
        return;
    std::wstring path(32768, 0);
    path.resize(GetModuleFileNameW(self, &path[0], static_cast<DWORD>(path.size())));
    const size_t slash = path.find_last_of(L'\\');
    if (slash == std::wstring::npos) return;
    path.resize(slash + 1);
    LoadLibraryExW((path + L"libiio.dll").c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
#endif
}

} // namespace

// The radios ot_sdr offers. Only these drivers are linked in: makeNativeSource() would pull in every driver of OnAir, with FFmpeg and HackRF.
namespace dect2 { std::unique_ptr<IqSource> makeUsbHackrfSource(const std::string& serial); }

// A HackRF has two stages, not one gain: the LNA (0 to 40 dB in steps of 8) and the VGA (0 to 62 dB in steps of 2). One total gain of 0 to 102 dB is
// split so that the LNA, which costs the least noise, takes its share first (about 2/5 of the total), the VGA the rest. The amplifier stays off.
static constexpr double kHackrfMaxGainDb = 102;
static void splitHackrfGain(double totalDb, TuneSettings& tune) {
    const double total = std::min(kHackrfMaxGainDb, std::max(0.0, totalDb));
    const int lna = std::min(40, 8 * (int)std::lround(total * 0.4 / 8));
    tune.lnaDb = lna;
    tune.vgaDb = std::min(62, 2 * (int)std::lround((total - lna) / 2));
    tune.ampOn = false;
}

static std::unique_ptr<IqSource> makeSource(const std::string& board, const DeviceInfo& device) {
    if (board == "pluto") return native::makePluto(device);
    if (board == "rtlsdr") return native::makeRtl(device);
    if (board == "rtltcp") return native::makeRtlTcp(device);
    if (board == "sdrplay") return native::makeSdrplay(device);
    if (board == "airspy") return native::makeAirspy(device);
    if (board == "hackrf") return makeUsbHackrfSource(device.nativeArgs);   // our own USB driver, no libhackrf
    return nullptr;
}

struct ots_receiver {
    ots_config config{};
    std::atomic<int> standard[OTS_MAX_CHANNELS];     // the standard each channel searches (#336), DVB-S2 until set
    ots_receiver() { for (auto& s : standard) s = 2; }
    double sampleRate = 0;
    int sampleBits = 16;

    IqRing ring{1u << 24};
    std::unique_ptr<IqSource> source;
    std::thread input;
    std::atomic<bool> quit{false};

    std::atomic<uint64_t> samples{0};
    std::atomic<int64_t> lastBlockMs{0};

    // the level of the input (dispatch is called from one thread only): the peak of the last full second and the one that is running
    static constexpr float kClipLevel = 0.98f;   // at or above: the converter is at its limit
    std::atomic<float> peakLastSecond{0.f}, peakRunning{0.f};
    std::atomic<int64_t> peakWindowStartMs{0};
    std::atomic<uint64_t> clipped{0};
    TuneSettings tune_;                          // what the radio was started with (the gain is changed in it, #325)
    std::mutex tuneMutex;
    std::atomic<double> gainDb{-1000};           // the last reading of the radio, refreshed about once a second
    std::atomic<int64_t> gainReadMs{0};

    std::mutex spectrumMutex;
    SpanScanner scanner;

    std::mutex channelsMutex;
    std::shared_ptr<Channel> channels[OTS_MAX_CHANNELS];
    std::atomic<int> readers{0};

    static int64_t nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
    }

    std::shared_ptr<Channel> channel(int number) {
        std::lock_guard<std::mutex> lock(channelsMutex);
        return channels[number];
    }

    void measureLevel(const cf32* x, size_t n, int64_t now) {
        float peak = 0.f;
        uint64_t clips = 0;
        for (size_t i = 0; i < n; i++) {
            const float a = std::max(std::fabs(x[i].real()), std::fabs(x[i].imag()));
            if (a > peak) peak = a;
            if (a >= kClipLevel) clips++;
        }
        if (clips) clipped += clips;
        if (peak > peakRunning.load()) peakRunning = peak;
        if (now - peakWindowStartMs.load() >= 1000) {
            peakLastSecond = peakRunning.load();
            peakRunning = 0.f;
            peakWindowStartMs = now;
        }
    }

    void dispatch(const std::shared_ptr<std::vector<cf32>>& block) {
        samples += block->size();
        const int64_t now = nowMs();
        lastBlockMs = now;
        measureLevel(block->data(), block->size(), now);
        {
            std::lock_guard<std::mutex> lock(spectrumMutex);
            scanner.feed(block->data(), block->size());
        }
        const Block shared = block;
        std::lock_guard<std::mutex> lock(channelsMutex);
        for (auto& c : channels)
            if (c) c->push(shared);
    }

    void readRadio() {
        while (!quit) {
            if (!ring.waitData(kBlockSize, std::chrono::microseconds(100000))) continue;
            auto block = std::make_shared<std::vector<cf32>>(kBlockSize);
            block->resize(ring.read(block->data(), kBlockSize));
            if (!block->empty()) dispatch(block);
        }
    }

    bool open(std::string& error) {
        sampleRate = config.sample_rate;
        sampleBits = config.sample_bits == 8 ? 8 : 16;
        scanner.configure(sampleRate);
        if (!config.uri[0] && !config.radio[0]) return true;   // no radio: the samples come from ots_feed()
        loadRadioLibrary();

        // the kind of radio is the driver name of the OnAir core; empty means the PlutoSDR (before interface version 8 the only one)
        const std::string board = config.radio[0] ? config.radio : "pluto";
        const bool pluto = board == "pluto";

        DeviceInfo device;
        device.kind = DeviceInfo::Native;
        device.board = board;
        device.name = board;
        device.nativeArgs = config.uri;

        TuneSettings tune;
        tune.centerHz = config.center_freq - config.lnb_lo;
        tune.sampleRate = config.sample_rate;
        tune.rateChosen = true;
        tune.bandwidthMhz = config.sample_rate / 1e6;
        if (config.gain_db >= 0) { tune.gainDb = config.gain_db; if (board == "hackrf") splitHackrfGain(config.gain_db, tune); }
        if (pluto) {   // the settings of the PlutoSDR driver; the other drivers keep their own defaults for them
            tune.radio["gainmode"] = config.gain_db >= 0 ? "manual" : "slow_attack";
            if (sampleBits == 8) tune.radio["iqformat"] = "cs8";
        }

        tune_ = tune;
        source = makeSource(board, device);
        if (!source || !source->start(tune, ring, error)) {
            if (error.empty()) error = "the driver of this radio is not available (its library is missing, see the log): " + board;
            source.reset();
            return false;
        }
        sampleRate = source->sampleRate();
        if (std::abs(sampleRate - config.sample_rate) > 1.0) {
            error = "the radio does not run at the sample rate that was asked for";
            return false;
        }
        if (sampleBits == 8 && !pluto) {
            sampleBits = 16;   // 8 bit is a format of the PlutoSDR driver with the Tezuka firmware, the other drivers deliver floating point samples
        } else if (sampleBits == 8) {
            // the driver offers the format only for the Tezuka firmware and else sends 16 bit
            const DeviceInfo entry = native::plutoDevice(config.uri);
            const bool offered = std::any_of(entry.settings.begin(), entry.settings.end(),
                                             [](const RadioSetting& s) { return s.key == "iqformat"; });
            if (!offered) sampleBits = 16;
        }
        input = std::thread([this] { readRadio(); });
        return true;
    }

    ~ots_receiver() {
        quit = true;
        if (input.joinable()) input.join();
        if (source) source->stop();
        for (auto& c : channels)
            if (c) c->close();
        while (readers.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
};

extern "C" {

OTS_API int ots_api_version(void) { return OTS_API_VERSION; }

OTS_API ots_receiver* ots_create(const ots_config* config, char* error, int error_size) {
    std::string reason;
    try {
        if (!config || config->sample_rate <= 0) reason = "no configuration";
        else {
            auto receiver = std::make_unique<ots_receiver>();
            receiver->config = *config;
            receiver->config.uri[sizeof receiver->config.uri - 1] = 0;
            receiver->config.radio[sizeof receiver->config.radio - 1] = 0;
            if (receiver->open(reason)) return receiver.release();
        }
    } catch (const std::exception& e) {
        reason = e.what();
    } catch (...) {
        reason = "unknown error";
    }
    if (error && error_size > 0) copyText(error, static_cast<size_t>(error_size), reason);
    return nullptr;
}

OTS_API void ots_destroy(ots_receiver* receiver) { delete receiver; }

OTS_API int ots_set_channel(ots_receiver* receiver, int channel, double freq, double symbol_rate) {
    if (!receiver || channel < 0 || channel >= OTS_MAX_CHANNELS || symbol_rate < 0) return OTS_ERROR_ARGUMENT;
    try {
        std::lock_guard<std::mutex> window(receiver->tuneMutex);   // the window is not moved meanwhile (ots_set_center)
        std::shared_ptr<Channel> fresh;
        if (symbol_rate > 0) {
            if (std::abs(freq - receiver->config.center_freq) + symbol_rate * 1.35 / 2 > receiver->sampleRate / 2) return OTS_ERROR_WINDOW;
            fresh = std::make_shared<Channel>(freq, symbol_rate, receiver->sampleRate, receiver->config.center_freq);
            if (!fresh->start(receiver->sampleRate, receiver->config.use_gpu != 0, receiver->standard[channel])) return OTS_ERROR_RECEIVER;
        }
        std::shared_ptr<Channel> old;
        {
            std::lock_guard<std::mutex> lock(receiver->channelsMutex);
            old = std::move(receiver->channels[channel]);
            receiver->channels[channel] = std::move(fresh);
        }
        if (old) old->close();
        return OTS_OK;
    } catch (...) {
        return OTS_ERROR_RECEIVER;
    }
}

OTS_API int ots_set_center(ots_receiver* receiver, double center_freq) {
    if (!receiver || center_freq <= 0) return OTS_ERROR_ARGUMENT;
    try {
        std::lock_guard<std::mutex> window(receiver->tuneMutex);
        if (receiver->source) {
            TuneSettings tune = receiver->tune_;
            tune.centerHz = center_freq - receiver->config.lnb_lo;
            std::string error;
            if (!receiver->source->retune(tune, error)) return OTS_ERROR_RECEIVER;
            receiver->tune_ = tune;
        }
        receiver->config.center_freq = center_freq;
        int switched_off = 0;
        for (int number = 0; number < OTS_MAX_CHANNELS; number++) {
            const std::shared_ptr<Channel> old = receiver->channel(number);
            if (!old) continue;
            std::shared_ptr<Channel> fresh;
            if (std::abs(old->freq() - center_freq) + old->symbolRate() * 1.35 / 2 <= receiver->sampleRate / 2) {
                fresh = std::make_shared<Channel>(old->freq(), old->symbolRate(), receiver->sampleRate, center_freq);
                if (!fresh->start(receiver->sampleRate, receiver->config.use_gpu != 0, receiver->standard[number])) fresh.reset();
            }
            if (!fresh) switched_off++;
            {
                std::lock_guard<std::mutex> lock(receiver->channelsMutex);
                receiver->channels[number] = fresh;
            }
            old->close();
        }
        return switched_off;
    } catch (...) {
        return OTS_ERROR_RECEIVER;
    }
}

OTS_API int ots_set_standard(ots_receiver* receiver, int channel, int standard) {
    if (!receiver || channel < 0 || channel >= OTS_MAX_CHANNELS || standard < 0 || standard > 2) return OTS_ERROR_ARGUMENT;
    receiver->standard[channel] = standard;
    if (const std::shared_ptr<Channel> c = receiver->channel(channel)) c->setStandard(standard);
    return OTS_OK;
}

OTS_API int ots_read_ts(ots_receiver* receiver, int channel, uint8_t* buffer, int size, int timeout_ms) {
    if (!receiver || channel < 0 || channel >= OTS_MAX_CHANNELS || !buffer || size < 188) return -1;
    receiver->readers++;
    int result = -1;
    if (const std::shared_ptr<Channel> c = receiver->channel(channel)) result = c->read(buffer, size, timeout_ms);
    receiver->readers--;
    return result;
}

OTS_API int ots_get_channel_status(ots_receiver* receiver, int channel, ots_channel_status* status) {
    if (!receiver || channel < 0 || channel >= OTS_MAX_CHANNELS || !status) return OTS_ERROR_ARGUMENT;
    *status = ots_channel_status{};
    if (const std::shared_ptr<Channel> c = receiver->channel(channel)) c->status(*status);
    return OTS_OK;
}

OTS_API int ots_get_constellation(ots_receiver* receiver, int channel, float* iq, int max_points) {
    if (!receiver || channel < 0 || channel >= OTS_MAX_CHANNELS || !iq) return 0;
    if (const std::shared_ptr<Channel> c = receiver->channel(channel)) return c->constellation(iq, max_points);
    return 0;
}

static ots_log_callback gLogCallback = nullptr;
OTS_API void ots_set_log(ots_log_callback callback, int detail) {
    gLogCallback = callback;
    dect2::diag::setDebug(detail != 0);
    if (!callback) { dect2::setDiagSink(nullptr); return; }
    dect2::setDiagSink([](const std::string& line) { if (gLogCallback) gLogCallback(line.c_str()); });
}

OTS_API int ots_get_radio_status(ots_receiver* receiver, ots_radio_status* status) {
    if (!receiver || !status) return OTS_ERROR_ARGUMENT;
    *status = ots_radio_status{};
    status->sample_rate = receiver->sampleRate;
    status->sample_bits = receiver->sampleBits;
    status->samples = receiver->samples.load();
    status->lost_samples = receiver->ring.dropped();
    status->receiving = status->samples && ots_receiver::nowMs() - receiver->lastBlockMs.load() < 1000 ? 1 : 0;
    if (receiver->source) copyText(status->note, sizeof status->note, receiver->source->statusNote());
    {
        const float peak = std::max(receiver->peakLastSecond.load(), receiver->peakRunning.load());
        status->peak_dbfs = peak > 1e-6f ? 20.f * std::log10(peak) : -200.f;
        status->clipped_samples = receiver->clipped.load() + (receiver->source ? receiver->source->adcOverloadSamples() : 0);
        if (receiver->source) {
            copyText(status->device, sizeof status->device, receiver->source->deviceInfo());
            copyText(status->detail, sizeof status->detail, receiver->source->deviceDetail());
        }
        status->gain_db = -1000.f;
        if (receiver->source) {
            double lo = 0, hi = 0;
            if (receiver->source->gainRangeDb(lo, hi)) {
                status->gain_min_db = static_cast<float>(std::max(0.0, lo));
                status->gain_max_db = static_cast<float>(hi);
            } else if (std::string(receiver->config.radio) == "hackrf") {
                status->gain_min_db = 0;
                status->gain_max_db = static_cast<float>(kHackrfMaxGainDb);
            }
            // asking the radio costs a round trip over the network: about once a second
            const int64_t now = ots_receiver::nowMs();
            if (now - receiver->gainReadMs.load() >= 1000) {
                receiver->gainReadMs = now;
                receiver->gainDb = receiver->source->currentGainDb();
            }
            status->gain_db = static_cast<float>(receiver->gainDb.load());
            if (status->gain_db < -999 && std::string(receiver->config.radio) == "hackrf") status->gain_db = static_cast<float>(receiver->tune_.gainDb);   // it cannot be read back
        }
    }
    return OTS_OK;
}

OTS_API int ots_set_gain(ots_receiver* receiver, double gain_db) {
    if (!receiver || !receiver->source) return OTS_ERROR_ARGUMENT;
    std::lock_guard<std::mutex> lock(receiver->tuneMutex);
    TuneSettings tune = receiver->tune_;
    if (gain_db >= 0) {
        tune.gainDb = gain_db;
        if (receiver->config.radio[0] && std::string(receiver->config.radio) == "hackrf") splitHackrfGain(gain_db, tune);
        tune.radio["gainmode"] = "manual";
    } else {
        tune.radio["gainmode"] = "slow_attack";
    }
    std::string error;
    if (!receiver->source->retune(tune, error)) return OTS_ERROR_RECEIVER;
    receiver->tune_ = tune;
    receiver->gainReadMs = 0;   // read the gain from the radio again at the next status
    return OTS_OK;
}

OTS_API int ots_get_spectrum(ots_receiver* receiver, float* db, int count, float* floor_db) {
    if (!receiver || !db || count < OTS_SPECTRUM_BINS) return 0;
    std::lock_guard<std::mutex> lock(receiver->spectrumMutex);
    const std::vector<float> spectrum = receiver->scanner.spectrumDb();
    if (spectrum.empty()) return 0;
    std::copy(spectrum.begin(), spectrum.end(), db);
    if (floor_db) *floor_db = static_cast<float>(receiver->scanner.floorDb());
    return static_cast<int>(spectrum.size());
}

OTS_API int ots_feed(ots_receiver* receiver, const float* iq, int samples) {
    if (!receiver || !iq || samples < 0 || receiver->config.uri[0] || receiver->config.radio[0]) return OTS_ERROR_ARGUMENT;
    for (int done = 0; done < samples;) {
        const size_t n = std::min(kBlockSize, static_cast<size_t>(samples - done));
        auto block = std::make_shared<std::vector<cf32>>(n);
        for (size_t i = 0; i < n; i++) (*block)[i] = cf32(iq[2 * (done + i)], iq[2 * (done + i) + 1]);
        receiver->dispatch(block);
        done += static_cast<int>(n);
    }
    return OTS_OK;
}

} // extern "C"
