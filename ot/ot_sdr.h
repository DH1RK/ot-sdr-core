/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 DH1RK
 * Additional attribution term under section 7(b) of the GNU GPL v3: see ot/ADDITIONAL-TERMS.md.
 *
 * ot_sdr.dll: several DVB-S2 receivers on one wide capture of a radio (a PlutoSDR compatible one, an RTL-SDR, an SDRplay, an Airspy ...), built on
 * the OnAir core. The C interface that OpenTuner loads (DH1RK/open_tuner #322).
 *
 * Frequencies are in Hz and, where not said otherwise, satellite (downlink) frequencies.
 * All functions may be called from any thread. ots_destroy() must be the last call on a handle;
 * a ots_read_ts() that is waiting at that moment returns -1.
 * The structures use natural alignment, 8 byte members first.
 */
#ifndef OT_SDR_H
#define OT_SDR_H

#include <stdint.h>

#ifdef _WIN32
#ifdef OTS_BUILD
#define OTS_API __declspec(dllexport)
#else
#define OTS_API __declspec(dllimport)
#endif
#else
#define OTS_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define OTS_API_VERSION 9
#define OTS_MAX_CHANNELS 16
#define OTS_SPECTRUM_BINS 4096

#define OTS_OK 0
#define OTS_ERROR_ARGUMENT (-1) /* bad handle, channel number or value */
#define OTS_ERROR_WINDOW (-2)   /* the channel does not fit into the capture */
#define OTS_ERROR_RECEIVER (-3) /* the receiver refuses these rates */

typedef struct ots_receiver ots_receiver;

typedef struct ots_config {
    double sample_rate;  /* capture rate in samples per second, e.g. 12e6 */
    double center_freq;  /* centre of the capture */
    double lnb_lo;       /* LNB oscillator; the radio is tuned to center_freq - lnb_lo */
    double gain_db;      /* manual gain, below 0: the radio's slow AGC */
    int32_t sample_bits; /* 16, or 8 (Tezuka firmware only, else the radio runs with 16) */
    int32_t use_gpu;     /* 0: error correction on the processor */
    char uri[128];       /* where the radio is: "ip:192.168.2.40" for a Pluto, a device number for an RTL-SDR, "host:port" for rtl_tcp;
                          * empty: the samples come from ots_feed() (and for an RTL-SDR, SDRplay or Airspy the first radio found) */
    char radio[16];      /* the kind of radio, the driver names of the OnAir core: "pluto", "rtlsdr", "rtltcp", "sdrplay", "airspy" ...; empty: "pluto" */
} ots_config;

typedef struct ots_radio_status {
    double sample_rate;    /* what the radio runs at */
    uint64_t samples;      /* samples received since the start */
    uint64_t lost_samples; /* samples thrown away because the program was too slow */
    int32_t sample_bits;   /* what the radio really sends */
    int32_t receiving;     /* 1: samples arrived within the last second */
    char note[256];        /* trouble reported by the driver, else empty */
    float peak_dbfs;       /* the largest sample (I or Q) of the last second, dB relative to full scale, -200: none yet */
    float gain_db;         /* the gain the radio runs at now (its AGC changes it), -1000: not known */
    float gain_min_db;     /* the manual gain range of the radio, both 0 when it cannot say */
    float gain_max_db;
    uint64_t clipped_samples; /* samples at or near full scale since the start (the converter is overloaded) */
    char device[160];      /* what the radio is (name, USB strings), empty: not known */
    char detail[64];       /* more of it (the tuner chip), empty: not known */
} ots_radio_status;

typedef struct ots_channel_status {
    double freq;                 /* as set */
    double symbol_rate;          /* as set */
    double carrier_offset_hz;    /* where the carrier is relative to freq */
    double measured_symbol_rate; /* from the spectrum, 0: not measured */
    double bitrate;              /* transport stream, bits per second */
    uint64_t ts_packets;
    uint64_t ts_cc_errors;
    uint64_t lost_samples;       /* thrown away because this channel was too slow */
    uint64_t ts_dropped_bytes;   /* thrown away because ots_read_ts() was too slow */
    int32_t active;
    int32_t state;               /* 0 searching, 1 partly locked, 2 locked and decoding */
    int32_t standard;            /* 0 not known, 1 DVB-S, 2 DVB-S2, 3 DVB-S2X */
    float mer_db;
    float carrier_snr_db;        /* carrier above the noise floor in the spectrum */
    char modulation[16];         /* "QPSK", "8PSK", ... */
    char code_rate[16];          /* "2/3", ... */
    char service[64];            /* name of the first service, UTF-8 */
    char provider[64];
    float pre_fec_ber;           /* bit error rate before the error correction (estimate), -1: not known */
    float level_dbfs;            /* power in the channel filter (about 3 x the symbol rate, with the noise in it) in dB relative to full scale, -200: none yet */
    float ldpc_iter_avg;         /* DVB-S2: average LDPC iterations per frame (recent) */
    float lock_seconds;          /* seconds since the transport stream lock was gained, 0: no lock */
    uint64_t blocks_ok;          /* FEC frames (DVB-S2) or Reed-Solomon packets (DVB-S) decoded well and badly since the start */
    uint64_t blocks_bad;
    uint64_t bch_ok;             /* DVB-S2 BCH decoder: frames fixed or clean / not decodable */
    uint64_t bch_bad;
    uint64_t rs_corrected;       /* DVB-S Reed-Solomon packets that needed a correction / could not be corrected */
    uint64_t rs_failed;
    uint64_t ts_packets_bad;     /* transport stream packets that carry the transport error indicator */
    char signal_note[200];       /* plain text about the signal ("GSE stream: not converted", ...), empty: nothing to say */
    int32_t frame_size;          /* DVB-S2: 0 not known, 1 normal, 2 short, 3 medium */
    int32_t pilots;              /* DVB-S2: 1 with pilots */
    float roll_off;              /* of the matched filter, 0: not known */
    int32_t roll_off_source;     /* 0 assumed, 1 measured from the spectrum, 2 signalled in the stream */
    int32_t inverted;            /* 1: the spectrum is turned around */
    int32_t vcm;                 /* 1: the modcod changes from frame to frame (VCM or ACM) */
    int32_t isi;                 /* DVB-S2 multiple streams: the stream that is decoded, -1 single stream or not known */
    int32_t on_gpu;              /* 1: the last frames were error corrected on the graphics card */
} ots_channel_status;

OTS_API int ots_api_version(void);

/* Opens the radio and starts to receive. NULL on failure, with the reason in error. */
OTS_API ots_receiver* ots_create(const ots_config* config, char* error, int error_size);
OTS_API void ots_destroy(ots_receiver* receiver);

/* Sets up channel 0 .. OTS_MAX_CHANNELS - 1 and starts it from scratch; symbol_rate 0 switches it off. */
OTS_API int ots_set_channel(ots_receiver* receiver, int channel, double freq, double symbol_rate);

/* Which standard channel 0 .. OTS_MAX_CHANNELS - 1 searches: 0 automatic, 1 DVB-S only, 2 DVB-S2 only (the default). Takes effect at once on a
 * running channel and stays for the channels ots_set_channel starts later. */
OTS_API int ots_set_standard(ots_receiver* receiver, int channel, int standard);

/* Waits up to timeout_ms for transport stream data of a channel and copies whole 188 byte packets.
 * Returns the number of bytes, 0 when nothing came in time, -1 when the channel is off. */
OTS_API int ots_read_ts(ots_receiver* receiver, int channel, uint8_t* buffer, int size, int timeout_ms);

OTS_API int ots_get_channel_status(ots_receiver* receiver, int channel, ots_channel_status* status);
OTS_API int ots_get_radio_status(ots_receiver* receiver, ots_radio_status* status);

/* The log of the library (drivers, radio libraries): every line goes to the callback instead of stderr. A line of the detail level
   starts with "[v] ". detail != 0 switches those lines on. Call before ots_create; a NULL callback goes back to stderr. */
typedef void (*ots_log_callback)(const char* line);
OTS_API void ots_set_log(ots_log_callback callback, int detail);

/* The recent symbols of a channel after carrier recovery (unit mean power) as interleaved I, Q floats, at most max_points of them.
 * Returns the number of points, 0 when the channel is off or has none. */
OTS_API int ots_get_constellation(ots_receiver* receiver, int channel, float* iq, int max_points);

/* Changes the gain while the receiver runs: gain_db >= 0 sets it by hand (dB), below 0 gives the control to the radio's AGC. */
OTS_API int ots_set_gain(ots_receiver* receiver, double gain_db);

/* Moves the window of the capture while the receiver runs: the radio is tuned to center_freq - lnb_lo, every channel that still fits is
 * restarted with its new offset (it has to lock again), a channel that no longer fits is switched off.
 * Returns the number of channels that were switched off (0 or more), or a negative OTS_ERROR_* code. */
OTS_API int ots_set_center(ots_receiver* receiver, double center_freq);

/* The spectrum of the whole capture in dB relative to full scale, lowest frequency first.
 * count must be at least OTS_SPECTRUM_BINS. floor_db (may be NULL) gets the noise floor.
 * Returns the number of values, 0 while there is no spectrum yet. */
OTS_API int ots_get_spectrum(ots_receiver* receiver, float* db, int count, float* floor_db);

/* Only with an empty uri (tests, recordings): complex samples as I, Q pairs, to be fed in real time. */
OTS_API int ots_feed(ots_receiver* receiver, const float* iq, int samples);

#ifdef __cplusplus
}
#endif

#endif
