// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (C) 2026 DH1RK
// Additional attribution term under section 7(b) of the GNU GPL v3: see ot/ADDITIONAL-TERMS.md.
//
// The few functions that the receiver chain of ot_sdr.dll needs out of large OnAir source files
// (source.cpp, tx_control.cpp, dvbs_gen.cpp). Defining them here keeps the linker from pulling in
// those files, and with them FFmpeg, HackRF, the transmitter and the test pictures.
// The bodies of ppmSetting, boolSetting, choiceSetting and rrcAt are taken from OnAir.

#include "dect2/common/mathconst.h"
#include "dect2/dvbs/dvbs_gen.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/source/source.h"
#include "dect2/tx/tx_control.h"
#include "source/native_common.h"

#include <cmath>
#include <utility>

namespace dect2 {

// the Pluto driver describes its settings with these
RadioSetting ppmSetting(double step) {
    RadioSetting r;
    r.type = RadioSetting::Number;
    r.key = "ppm";
    r.label = "Frequency correction";
    r.help = "The radio's clock error in ppm.";
    r.minV = -200;
    r.maxV = 200;
    r.step = step > 0 ? step : 0.1;
    r.unit = "ppm";
    r.def = "0";
    return r;
}

RadioSetting boolSetting(const std::string& key, const std::string& label, const std::string& help, bool def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Bool;
    r.key = key;
    r.label = label;
    r.help = help;
    r.def = def ? "1" : "0";
    r.restart = restart;
    return r;
}

RadioSetting choiceSetting(const std::string& key, const std::string& label, const std::string& help, std::vector<std::string> values,
                           std::vector<std::string> names, const std::string& def, bool restart) {
    RadioSetting r;
    r.type = RadioSetting::Choice;
    r.key = key;
    r.label = label;
    r.help = help;
    r.values = std::move(values);
    r.names = std::move(names);
    if (r.names.size() != r.values.size()) r.names = r.values;
    r.def = def;
    r.restart = restart;
    return r;
}

// the radio is given by its address, nothing is searched for
bool networkDiscovery() { return false; }

// the RTL-SDR driver only asks for the name of a mode in its messages; the mode catalogue of OnAir is not part of this library
const ModeTuning* modeTuning(int) { return nullptr; }

// the library only receives
TxHwPlan plutoTxPlan(const TxTune&, double, TxHwRange, double) {
    TxHwPlan plan;
    plan.err = "transmitting is not part of this library";
    return plan;
}

bool txHwApply(const TxHwPlan&, TxHwOps&, bool, std::string& err) {
    err = "transmitting is not part of this library";
    return false;
}

TxHwPlan hackrfTxPlan(const TxTune&) {
    TxHwPlan plan;
    plan.err = "transmitting is not part of this library";
    return plan;
}

namespace dvbs {

// root raised cosine pulse at time t (in symbols) with roll-off a
double rrcAt(double t, double a) {
    constexpr double kPi = dect2::math::kPi;
    const double eps = 1e-9;
    if (std::fabs(t) < eps) return 1 - a + 4 * a / kPi;
    if (a > 0 && std::fabs(std::fabs(4 * a * t) - 1) < 1e-7) {
        return a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
    }
    const double num = std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a));
    const double den = kPi * t * (1 - (4 * a * t) * (4 * a * t));
    return num / den;
}

} // namespace dvbs

// The rtl_tcp driver names the capabilities of the network radios that are not part of this library. Without these definitions the linker
// takes their drivers along, and with them the audio and video code of OnAir and FFmpeg.
namespace native {
void spyServerCaps(DeviceInfo&) {}
void sdrppCaps(DeviceInfo&) {}
void tciCaps(DeviceInfo&) {}
void nrspStCaps(DeviceInfo&) {}
void kiwiSdrCaps(DeviceInfo&) {}
void openWebRxCaps(DeviceInfo&) {}
} // namespace native
} // namespace dect2
