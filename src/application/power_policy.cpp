#include "openosc/application/controller.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/platform/power.hpp"
#include "openosc/usb/instrument_usb.hpp"

namespace openosc {
// The one place the backlight follows the settings: the working brightness, or while idle the
// chosen idle level (never brighter than it). A confirmed power hold blanks it through shutdown.
// A host blank request takes priority: while it is active the backlight stays off no matter what
// the idle/measurement/settings paths ask for, so the screen cannot wake while the host is connected.
void ApplicationController::applyBrightness() {
    if (!uiReady_) return;
    if (hostDisplayOff_) { PowerControl::brightness(0); return; }
    const unsigned level = dimmed_ ? prefs_.idle.dimmedBrightness(prefs_.brightness) : prefs_.brightness;
    PowerControl::brightness(shutdownBacklightOff_ ? 0 : level);
}
// ---- Host-controlled display blanking (OpenScopeCN addition) ----
// SYST:DISP:HOST is the only command the host sends. The firmware owns the whole lifecycle:
// on attach it snapshots the user's working brightness into RAM; blanking drives the backlight
// straight to 0 without ever writing prefs_; on detach it writes the saved value back. Nothing is
// persisted, so a physical cable pull or a reboot can never leave the panel dark.
bool ApplicationController::setHostDisplay(bool blank, uint32_t now) {
    if (!uiReady_) return false;
    if (!blank) {
        // An explicit release restores the value the user had before the takeover.
        if (!hostDisplayOff_) return true;
        hostDisplayOff_ = false;
        applyBrightness();
        return true;
    }
    if (!hostDisplayOff_) savedBrightness_ = prefs_.brightness; // Capture once, on takeover.
    hostDisplayOff_ = true;
    idle_.activity(now);    // Keep the idle dim/power-off timers from fighting the blank.
    PowerControl::brightness(0);
    return true;
}
// Called once per main-loop pass, after usb.poll(): remembers the user's brightness on attach and
// restores it on the detach edge. Works for a physical cable pull, where no SCPI command can arrive.
void ApplicationController::serviceHostDisplay(uint32_t now) {
    if (!usb_) return;
    const bool up = usb_->connected();
    if (up && !hostLinkWasUp_) {
        if (uiReady_) savedBrightness_ = prefs_.brightness; // Read current setting on connect.
    } else if (!up && hostLinkWasUp_ && hostDisplayOff_) {
        hostDisplayOff_ = false;                            // Link gone: restore automatically.
        if (uiReady_) applyBrightness();
    }
    hostLinkWasUp_ = up;
}
// The DMM's settled reading (Session::live: no resistance settling packet) is usable while fresh,
// confirmed (no selection under way) and not held (the manual HOLD, the meter's own, a hold mode's
// capture); a thermocouple reads millivolts, never a range. A fresh OL or blank is usable too: the
// Ohm group's open probes read OL (GitHub #460), and dmm::ActivityDetector decides per function.
// Off or another instrument on show: nothing else is read, only the trigger serial is followed.
bool ApplicationController::measurementActivity() {
    MeasurementWake::Pass pass;
    pass.wake = prefs_.idle.wake;
    pass.mode = state_.mode;
    pass.triggers = data_.scopeTriggerEvents();
    const bool meterWakes = prefs_.idle.meterWakes() && state_.mode == MeasurementMode::Multimeter;
    const bool scopeWakes = prefs_.idle.scopeWakes() && state_.mode == MeasurementMode::Oscilloscope;
    if (meterWakes || scopeWakes)
        pass.instrument = shutdown_ == Shutdown::None && !autoBusy() && !bodeOwns() && !data_.zeroBusy();
    if (meterWakes && pass.instrument) {
        const auto &meter = data_.meter();
        const DataStatus status = meter.status(data_.nowUs(), 2000000);
        pass.reading = &meter.live();
        pass.usable = (status == DataStatus::Ok || status == DataStatus::Overload || status == DataStatus::NoReading) && !meter.awaitingFunction() &&
                      data_.dmmSelectionStatus() != DataStatus::Busy && !meter.held() && !meter.holding() && !meter.thermocouple();
    }
    return measurementWake_.poll(pass);
}
bool ApplicationController::servicePower(uint32_t keys,uint32_t now,bool measured) {
    battery_.poll(now);
    if (uiReady_) { view_.batteryDisplay(prefs_.batteryDisplay); view_.battery(battery_.state()); }
    // The idle level the key was pressed under, before its activity restores the working brightness.
    const bool wake=keys && prefs_.idle.wakeTakesKey(dimmed_,prefs_.brightness);
    if (keys) idle_.activity(now);
    if (shutdown_!=Shutdown::None) return wake;
    if (measured) idle_.measured(now); // The backlight and the idle power-off restart; no key is taken.
    const auto low=lowBattery_.poll(battery_.state(),now);
    if (low.warning && uiReady_) view_.notify(Tooltip::Critical, tr(TextId::MsgLowBatteryPowerOffIn20Seconds),now);
    if (low.powerOff) {
        confirmAction_=ShutdownAction::PowerOff; requestShutdown(now); return wake;
    }
    // Work in progress keeps the instrument on: a configured USB host, Remote, GEN output, Serial DMM,
    // recordings, AUTO, calibrations, screenshots and image files. External power (PC9,
    // BatteryState::external) does not keep it on. PC9 is not proven VBUS: on a ZT703S it stayed HIGH on
    // battery after the cable was pulled (GitHub #23), and it then held the idle timer forever (#104).
    const bool inhibited=remote_ || (usb_ && usb_->connected()) || data_.generator().enabled() ||
        autoBusy() || data_.zeroBusy() || shots_.busy() || imageReader_.busy() || images_.clearing() || data_.scopeRecording() || data_.meterLogger().active() || data_.meterSession().active() ||
        (captures_ && captures_->clearing()) || data_.meterSerial().enabled();
    const auto state=idle_.poll(now,inhibited);
    if (state.dimmed!=dimmed_) {
        dimmed_=state.dimmed;
        applyBrightness();
    }
    if (state.warning && uiReady_) view_.notify(Tooltip::Critical, tr(TextId::MsgIdlePowerOffIn20Seconds),now);
    if (state.powerOff) { confirmAction_=ShutdownAction::PowerOff; requestShutdown(now); }
    return wake;
}
} // namespace openosc
