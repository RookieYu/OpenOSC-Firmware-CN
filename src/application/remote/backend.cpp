#include "openosc/board/current.hpp"
#include "openosc/application/boot_timing.hpp"
#include "openosc/application/scpi_backend.hpp"
#include "openosc/screenshot/reader.hpp"
#include <cstring>
#include <strings.h>
#include "openosc/application/controller.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/ui/settings/calibration_rows.hpp"
#include "openosc/acquisition/ranges.hpp"
#include "openosc/calibration/gain_calibration.hpp"
#include <cmath>
#include "openosc/platform/board.hpp"
#include "openosc/platform/input_service.hpp"
#include "openosc/platform/clocks.hpp"
#include <cstdio>
#include <iterator>
#include <strings.h>
#include "openosc/storage/open_readers.hpp"
#include "openosc/platform/recovery_request.hpp"
#include "openosc/companion/link.hpp"

namespace openosc {
InstrumentBackend::InstrumentBackend(ApplicationController &application)
    : application_(application), host_(application.data_.frameHosts().attach()) {
    const auto *uid = reinterpret_cast<const uint32_t*>(UID_BASE); constexpr char hex[] = "0123456789ABCDEF";
    for (unsigned w = 0; w < 3; ++w) for (unsigned i = 0; i < 8; ++i) serial_[8*w+i] = hex[(uid[w] >> (28-4*i)) & 15];
}
bool InstrumentBackend::multimeter() const { return application_.data_.measurementMode() == MeasurementMode::Multimeter; }
bool InstrumentBackend::parallel() const { return application_.data_.parallel(); }
bool InstrumentBackend::parallel(bool enabled) { return application_.setParallel(enabled, Board::milliseconds()); }
const ScopeRequest &InstrumentBackend::scopeRequest() const { return application_.data_.scopeRequest(); }
const scope::FrameMetadata *InstrumentBackend::configuration() const {
    if (application_.data_.zeroBusy()) return nullptr;
    const auto &metadata = application_.data_.scopeMetadata();
    return metadata.valid() ? &metadata : nullptr;
}
// A Bode sweep's settings in force (bodeOwns, both boards): the generator, the capture and its records are the
// sweep's; the paths that would change them or hold its records refuse until they are restored.
bool InstrumentBackend::configure(const ScopeRequest &r, bool level) {
    if (application_.data_.zeroBusy() || application_.bodeOwns()) return false;
    auto &a = application_; if (!a.cancelAuto(Board::milliseconds())) return false;
    return a.applyFollowing(r,Board::milliseconds(),ApplicationController::ScopeApply::StageIfHeld,
                            level ? ApplicationController::LevelIntent::Set : ApplicationController::LevelIntent::Follow);
}
bool InstrumentBackend::configureScope(const ScopeRequest &r) { return configure(r, false); }
bool InstrumentBackend::setTrigger(const ScopeRequest &r) { return configure(r, true); }
void InstrumentBackend::demand() const {
    auto &data = application_.data_;
    const auto now = Board::milliseconds();
    data.noteFrameDemand(now); // Requested captures also run while an overlay hides the trace.
    data.frameHosts().demand(host_, now);
}
bool InstrumentBackend::run(bool single) {
    if (application_.data_.zeroBusy() || application_.bodeOwns()) return false;
    application_.data_.frameHosts().rearm(host_, application_.data_.scopeFrameSequence(), Board::milliseconds());
    // The decoded record kept for hosts is of before the new arm (and a share skips acquireScope's Single
    // stale guard): it goes; the new arm's records are shared again once decoded.
    application_.decoder_.dropHostRecord();
    auto &a = application_; if (!a.cancelAuto(Board::milliseconds())) return false;
    if (single) {
        auto r = scopeRequest(); r.trigger.mode = scope::TriggerMode::Single;
        if (!a.applyScope(r,Board::milliseconds(),ApplicationController::ScopeApply::Resume)) return false;
    } else if (!a.data_.runScope()) return false; // -221: HOLD and its record stay.
    a.dataRefresh_ = true; return true;
}
bool InstrumentBackend::autoScale() {
    auto &a=application_;
    if (!a.data_.scopeEnabled() || a.data_.zeroBusy() ||
        a.data_.scopeRecording() || a.autoBusy() || a.bodeOwns()) return false;
    a.startAuto(Board::milliseconds());
    return a.autoBusy();
}
// TFORce: the acquisition's forced record; AutoSetup trials are its own refusal, zero/HOLD/Single
// done are DataAccess's.
bool InstrumentBackend::forceTrigger() {
    auto &a = application_;
    if (!a.data_.scopeEnabled() || a.autoBusy() || a.bodeOwns()) return false;
    demand(); // The forced record is read next (Root HIL 2026-11-13: Normal TFOR lost it to the next capture).
    return a.data_.forceScope();
}
uint32_t InstrumentBackend::frameSequence() const {
    const auto &a = application_;
    const auto &d = a.data_;
    if (!d.scopeEnabled() || d.zeroBusy() || a.bodeOwns()) return 0;
    demand(); // ACQ:FRAME?: the host polls for the record it will read.
    if (!decodedRecords()) return d.scopeFrameSequence();
    // The decoder on (plan §5.3): the record record() serves: the decoded one kept for hosts, else the
    // newest only when it is the decoded one; 0 while none is (the host polls again).
    if (const auto *shared = a.decoder_.hostRecord()) return shared->metadata().sequence;
    const auto *published = a.decoder_.results().published();
    return published && published->key().sequence == d.scopeFrameSequence() ? published->key().sequence : 0;
}
// In RUN with the decoder on, a host reads only decoded records (UI and USB on the same record, all
// three views); in HOLD the held record and its result share their key: as before. Off: as before.
bool InstrumentBackend::decodedRecords() const {
    return application_.prefs_.scope.decoder.enabled && !application_.data_.scopeHeld();
}
bool InstrumentBackend::record(scope::FrameLease &out) {
    auto &a = application_;
    if (!decodedRecords()) return a.data_.acquireScope(out);
    if (a.decoder_.takeHostRecord(out)) return true; // The decoded record kept for hosts.
    scope::FrameLease raw;
    if (!a.data_.acquireScope(raw)) return false;
    if (!a.decoder_.shows(raw.view().metadata())) return false; // Not decoded (yet): nothing, not taken.
    out = std::move(raw);
    return true;
}
void InstrumentBackend::stop() {
    auto &a=application_;
    if (a.bodeOwns()) return;
    if (!a.cancelAuto(Board::milliseconds(),true)) return;
    a.data_.holdScope(true); a.dataRefresh_=true;
}
bool InstrumentBackend::held() const { return application_.data_.scopeHeld(); }
bool InstrumentBackend::waiting() const { return application_.data_.scopeWaiting(); }
bool InstrumentBackend::triggered() const { return application_.data_.scopeTriggered(); }
const scope::FrameView *InstrumentBackend::frame(bool refresh) {
    if (refresh) releaseFrame();
    if (application_.bodeOwns()) { releaseFrame(); return nullptr; } // Not a sweep's record: its lease would hold capture.
    demand();
    if (!lease_.valid() && !record(lease_)) return nullptr;
    const auto &m = lease_.view().metadata();
    // Taken also when refused below: that refusal means this host read exactly this record already, so
    // it is owed it no more (else FrameHosts would hold the next capture for it, HoldMs in one slot). A
    // record not served by record() (not decoded yet) is never marked taken.
    application_.data_.frameHosts().taken(host_, m.sequence);
    if (freshFrame_ && !application_.data_.scopeHeld() && m.sequence == previousFrameSequence_ && m.timestampUs == previousFrameTime_) {
        lease_.release(); return nullptr; // Leave the store writable until a newer DMA frame is published.
    }
    freshFrame_ = false;
    leaseKey_ = decoding::RecordKey::of(m, application_.decoder_.generation()); // Frozen with the lease.
    return &lease_.view();
}
void InstrumentBackend::releaseFrame() {
    if (lease_.valid()) {
        previousFrameSequence_ = lease_.view().metadata().sequence;
        previousFrameTime_ = lease_.view().metadata().timestampUs;
        freshFrame_ = true;
    }
    lease_.release();
}
void InstrumentBackend::endSession() {
    releaseFrame();
    application_.upload_.detach(this); // No file access: this runs inside USB background passes.
    application_.data_.frameHosts().end(host_);
}
const dmm::Result &InstrumentBackend::meter() const {
    const auto &session = application_.data_.meter(); reading_ = session.displayed();
    if (reading_.primary.valid() && session.relative().active()) reading_.primary = session.relative().apply(reading_);
    reading_.packetHold = session.holding(); // A HOLD's or a hold mode's reading: READ waits for none.
    reading_.peerRelative = reading_.peerRelative || session.relative().active();
    return reading_;
}
DataStatus InstrumentBackend::meterStatus() const { return application_.data_.meter().status(application_.data_.nowUs(),2000000); }
bool InstrumentBackend::selectFunction(dmm::Function f) {
    return !application_.data_.meter().functionLockedByHold() &&
           application_.meterCommand(application_.data_.selectDmmFunction(f));
}
dmm::TemperatureSettings InstrumentBackend::meterTemperature() const { return application_.prefs_.meter.temperature; }
bool InstrumentBackend::meterTemperature(dmm::TemperatureSettings settings) {
    return application_.meterTemperatureSettings(settings, Board::milliseconds());
}
bool InstrumentBackend::setAuto(bool value) { return application_.meterCommand(application_.data_.setDmmAuto(value)); }
bool InstrumentBackend::setRange(unsigned index) { return application_.meterCommand(application_.data_.setDmmRange(index)); }
bool InstrumentBackend::holdMeter(bool held) { return application_.data_.holdMeter(held); }
bool InstrumentBackend::relativeMeter(bool enabled) { return application_.data_.relativeMeter(enabled); }
scpi::MeterHold InstrumentBackend::meterHold() const {
    const auto &cycle = application_.data_.meter().holdCycle();
    return {application_.prefs_.meter.hold, cycle.phase(), cycle.captured() != nullptr, cycle.captures(),
            cycle.remainingMs(application_.data_.nowUs())};
}
bool InstrumentBackend::meterHold(const dmm::HoldSettings &settings) {
    return application_.meterHoldSettings(settings, Board::milliseconds());
}
bool InstrumentBackend::armMeterHold() { return application_.data_.armMeterHold(); }
dmm::StatisticsView InstrumentBackend::meterStatistics() const {
    const auto &session = application_.data_.meter();
    const auto &shown = session.displayed();
    return dmm::StatisticsView::of(session.statistics(), shown.primary.quantity, session.relative().offset(shown));
}
void InstrumentBackend::resetMeterStatistics() { application_.data_.meter().resetStatistics(); }
MeasurementMode InstrumentBackend::screen() const { return application_.state_.mode; }
bool InstrumentBackend::screen(MeasurementMode mode) {
    return application_.selectMode(mode, Board::milliseconds()) == ApplicationController::ModeChange::Selected;
}
// The DMM entry's restore counts while it is owed (meterRestorePending): *OPC? does not report
// complete between the function's confirmation and the range command it still triggers.
bool InstrumentBackend::pressKey(uint32_t key, uint32_t ms) { return InputService::inject(key, ms); }
bool InstrumentBackend::busy() const {
    const auto &data = application_.data_;
    return data.dmmBusy() || application_.meterRestorePending() || (data.zeroBusy() && !data.gainAwaitsUser()) ||
           data.interleaveMeasurement().active() || application_.autoBusy() || InputService::injecting();
}
uint32_t InstrumentBackend::operationTimeoutMs() const {
    if (application_.autoBusy()) return 602000;
    if (application_.data_.zeroBusy())
        // The procedure's own deadline, then the restore (12 s) and a new capture of the original sweep.
        return application_.data_.zeroOperation().calibration().durationMs()+14000+
               uint32_t(application_.data_.zeroOperation().calibration().original().timebaseNs/100000);
    if (application_.meterRestorePending()) return MeterRestore::ChainMs + 2000; // Selection + restore, and a packet.
    if (InputService::injecting()) return KeyMaxMs + 2000; // The longest SYSTem:KEY hold, and a packet.
    return 10000;
}
DataStatus InstrumentBackend::operationStatus() const { return application_.data_.dmmCommandStatus(); }
generator::Snapshot InstrumentBackend::generator() const { return application_.data_.generator().snapshot(); }
bool InstrumentBackend::configureGenerator(const generator::Settings &s) {
    return !application_.bodeOwns() && application_.applyGenerator(s,Board::milliseconds());
}
bool InstrumentBackend::output(bool value) { return !application_.bodeOwns() && application_.requestGeneratorOutput(value, Board::milliseconds()); }
scpi::Backend::InterleaveStatus InstrumentBackend::interleave() const {
    const auto &a = application_;
    const uint32_t blockers = a.data_.interleaveBlockers();
    const auto &features = board::Current::Features;
    const auto mode = scope::InterleaveMode(a.prefs_.scope.interleave);
    return {features.interleaveControl(), mode == scope::InterleaveMode::On, !blockers, blockers,
            features.interleaveControl(), mode == scope::InterleaveMode::Auto}; // Auto: both boards' own rule.
}
bool InstrumentBackend::interleave(bool on) {
    if (application_.bodeOwns()) return false;
    return application_.selectInterleave(on ? scope::InterleaveMode::On : scope::InterleaveMode::Off, Board::milliseconds());
}
bool InstrumentBackend::interleaveAuto() { return !application_.bodeOwns() && application_.selectInterleave(scope::InterleaveMode::Auto, Board::milliseconds()); }
bool InstrumentBackend::generatorStartup() const { return application_.prefs_.generatorStartup; }
bool InstrumentBackend::generatorStartup(bool restore) {
    auto &a = application_;
    if (a.prefs_.generatorStartup != unsigned(restore)) { a.prefs_.generatorStartup = restore; a.changed(Board::milliseconds()); }
    return true;
}
bool InstrumentBackend::remote() const { return application_.remote_; }
bool InstrumentBackend::remote(bool value) { return application_.setRemote(value); }
// Host-controlled display blanking (OpenScopeCN): the backend forwards to the controller, which
// owns capturing/restoring the brightness in RAM. The host only ever sends SYST:DISP:HOST.
bool InstrumentBackend::hostDisplay() const { return application_.hostDisplay(); }
bool InstrumentBackend::hostDisplay(bool blank) {
    return application_.setHostDisplay(blank, Board::milliseconds());
}
// SYST:REC and SYST:REC:INST: the controller leaves for Recovery in 250 ms (serviceRecovery), with the
// name of the image Recovery installs ("": its menu).
bool InstrumentBackend::leaveForRecovery(const char *install) {
    auto &a=application_;
    if (a.recoveryPending_ || a.shutdown_!=ShutdownAction::None || a.shots_.busy() || a.data_.zeroBusy()) return false;
    std::snprintf(a.recoveryInstall_, sizeof a.recoveryInstall_, "%s", install ? install : "");
    a.recoveryPending_=true; a.recoveryAt_=Board::milliseconds()+250;
    return true;
}
bool InstrumentBackend::recovery() { return leaveForRecovery(nullptr); }
bool InstrumentBackend::recoveryInstalls() const { return RecoveryRequest::installSupported(); }
int InstrumentBackend::recoveryInstall(const char *name) {
    auto &a = application_;
    if (a.recoveryPending_ || a.shutdown_ != ShutdownAction::None || a.shutdownSequence_.active()) return -221;
    // An older Recovery would stop in its menu: refused here, where the host still gets the answer.
    if (!RecoveryRequest::installSupported()) return -221;
    if (!a.fs_.mounted()) return -200;
    // The file is checked as END? checked it (it may have come another way, or changed since).
    if (const int code = a.upload_.staged(name)) return code;
    return leaveForRecovery(name) ? 0 : -221;
}
static_assert(FirmwareUpload::NameBytes == scpi::Backend::UploadNameBytes, "MMEM:UPL name buffer");
int InstrumentBackend::uploadData(const char *name, uint32_t offset, const uint8_t *data, size_t size) {
    auto &a = application_;
    if (a.recoveryPending_ || a.shutdown_ != ShutdownAction::None || a.shutdownSequence_.active()) return -221; // The volume is going.
    if (!a.fs_.mounted()) return -200;
    return a.upload_.write(this, name, offset, data, size);
}
int InstrumentBackend::uploadEnd(uint32_t &bytes, uint32_t &crc) {
    auto &a = application_;
    if (a.recoveryPending_ || a.shutdown_ != ShutdownAction::None || a.shutdownSequence_.active()) return -221;
    if (!a.fs_.mounted()) return -200;
    return a.upload_.end(this, bytes, crc);
}
uint32_t InstrumentBackend::coreMhz() const {
    const uint32_t mode = ClockControl::activeMode();
    return mode < RunModeCount ? RunModes[mode].coreHz / 1000000 : 0;
}
int InstrumentBackend::coreMhz(uint32_t mhz) {
    uint32_t mode = 0;
    while (mode < RunModeCount && RunModes[mode].coreHz != mhz * 1000000ULL) ++mode;
    if (mode == RunModeCount) return -224; // Only the profiles of the Settings menu.
    if (!RemoteClock::allowed(mode, application_.remote_)) return -221; // Remote keeps 200 MHz.
    if (application_.bodeOwns()) return -221; // The generator and the capture are the sweep's (the DAC's clock too).
    switch (application_.changeRunMode(mode, Board::milliseconds(), RemoteClock::persists(application_.remote_)).outcome) {
    case RunModeSwitch::Outcome::Applied:
    case RunModeSwitch::Outcome::Unchanged: return 0;
    case RunModeSwitch::Outcome::Refused: return -221;    // Busy: nothing changed.
    default: return -200;                                  // Not applied, or users not restarted: query says what runs.
    }
}
bool InstrumentBackend::idleSettings(IdleSettings &settings) const { settings = application_.prefs_.idle; return true; }
int InstrumentBackend::setIdle(const IdleSettings &settings) {
    auto &a = application_;
    if (!settings.valid()) return -222;
    const auto now = Board::milliseconds();
    a.dropEdit(now); // An unconfirmed edit is undone first, never saved with this.
    auto chosen = a.prefs_; chosen.idle = settings;
    a.applySettings(chosen, now);
    if (a.state_.settingsOpen) a.showSettings();
    return 0;
}
int InstrumentBackend::fileList(const char *folder, uint32_t start, char *out, size_t size, uint32_t &count, uint32_t &total) {
    count = total = 0; if (size) *out = 0;
    if (!application_.fs_.mounted()) return -250;
    DIR dir{}; FILINFO info{};
    if (const FRESULT opened = f_opendir(&dir, folder); opened != FR_OK) return opened == FR_NO_PATH ? 0 : -256; // Not made yet: empty.
    size_t used = 0; bool full = false;
    FRESULT result;
    while ((result = f_readdir(&dir, &info)) == FR_OK && info.fname[0]) {
        if (info.fattrib & (AM_DIR | AM_HID | AM_SYS)) continue;
        const char *dot = std::strrchr(info.fname, '.');
        if (dot && !strcasecmp(dot, ".TMP")) continue; // Still written.
        if (total++ < start || full) continue;
        const int n = std::snprintf(out + used, size - used, "%s\"%s\",%lu", used ? "," : "", info.fname, (unsigned long)info.fsize);
        if (n < 0 || size_t(n) >= size - used) { out[used] = 0; full = true; continue; }
        used += size_t(n); ++count;
    }
    f_closedir(&dir);
    return result == FR_OK ? 0 : -250;
}
int InstrumentBackend::fileOpen(const char *path, uint32_t &bytes) {
    fileClose();
    if (!application_.fs_.mounted()) return -250;
    const bool shots = !std::strncmp(path, storage::Layout::Screenshots, std::strlen(storage::Layout::Screenshots));
    FILINFO info{};
    if (const FRESULT found = f_stat(path, &info); found != FR_OK || (info.fattrib & (AM_DIR | AM_HID | AM_SYS)))
        return found == FR_OK || found == FR_NO_FILE || found == FR_NO_PATH ? -256 : found == FR_INVALID_NAME ? -257 : -250; // As MMEM:CAT? lists.
    const bool screenshot = shots && screenshot::ImageCatalog::supportedName(info.fname);
    if (screenshot && application_.images_.clearing()) return -221;
    // A waveform export (GitHub #186): none is opened while Clear waveforms runs.
    const bool capture = !std::strncmp(path, CaptureFiles::Directory, std::strlen(CaptureFiles::Directory)) &&
                         CaptureFiles::supportedName(info.fname);
    if (capture && application_.captures_ && application_.captures_->clearing()) return -221;
    const FRESULT result = f_open(&file_, path, FA_READ);
    if (result != FR_OK) return result == FR_NO_FILE || result == FR_NO_PATH ? -256 : result == FR_INVALID_NAME ? -257 : -250;
    fileOpen_ = true;
    fileShot_ = screenshot; fileCapture_ = capture;
    ++storage::openReaders; storage::screenshotReaders += fileShot_; storage::captureReaders += fileCapture_;
    bytes = uint32_t(f_size(&file_));
    return 0;
}
size_t InstrumentBackend::fileRead(uint32_t at, uint8_t *out, size_t size) {
    UINT n = 0;
    if (!fileOpen_ || (f_tell(&file_) != at && f_lseek(&file_, at) != FR_OK) || f_read(&file_, out, UINT(size), &n) != FR_OK) return 0;
    return n;
}
void InstrumentBackend::fileClose() {
    if (fileOpen_) { f_close(&file_); --storage::openReaders; storage::screenshotReaders -= fileShot_; storage::captureReaders -= fileCapture_; }
    fileOpen_ = fileShot_ = fileCapture_ = false;
}
int InstrumentBackend::fileDelete(const char *path) {
    if (!application_.fs_.mounted()) return -250;
    const auto &a = application_;
    const bool shots = !std::strncmp(path, storage::Layout::Screenshots, std::strlen(storage::Layout::Screenshots));
    FILINFO info{};
    if (const FRESULT found = f_stat(path, &info); found != FR_OK || (info.fattrib & (AM_DIR | AM_HID | AM_SYS)))
        return found == FR_OK || found == FR_NO_FILE || found == FR_NO_PATH ? -256 : found == FR_INVALID_NAME ? -257 : -250;
    // A DMM session's file: none while the saved sessions are browsed (one may be read), nor the .TMP being written.
    const char *recording = a.data_.meterSession().active() ? a.data_.meterSession().path() : nullptr;
    const size_t length = recording ? std::strlen(recording) : 0;
    const bool written = length > 3 && std::strlen(path) == length && !strncasecmp(path, recording, length - 3);
    if (written || (a.sessionsBrowsing() && !strncasecmp(path, storage::Layout::Logs, std::strlen(storage::Layout::Logs)))) return -221;
    if (storage::openReaders || (shots && (a.imageReader_.busy() || a.images_.clearing() || a.panel_ == ApplicationController::Panel::Images ||
        (a.panel_ == ApplicationController::Panel::Confirmation && a.confirmationImages_)))) return -221; // Being read or browsed.
    // Settings > Files & USB > Waveforms (GitHub #186): listed, confirmed or cleared there, deleted only there.
    if (a.capturesBrowsing() && !strncasecmp(path, CaptureFiles::Directory, std::strlen(CaptureFiles::Directory))) return -221;
    const FRESULT result = f_unlink(path);
    return result == FR_OK ? 0 : result == FR_NO_FILE || result == FR_NO_PATH ? -256 : result == FR_INVALID_NAME ? -257 : -250;
}
bool InstrumentBackend::counter(unsigned channel,scope::CounterReading &reading) const {
    if (channel>1 || application_.data_.zeroBusy()) return false;
    reading=application_.data_.scopeCounters().channels[channel];
    return reading.valid;
}
bool InstrumentBackend::shortWindowCounter() const { return application_.prefs_.scope.measurements.shortWindowCounter; }
scope::CaptureProgress InstrumentBackend::captureProgress() const {
    const auto &data=application_.data_;
    return data.scopeEnabled() && !data.zeroBusy() ? data.scopeProgress() : scope::CaptureProgress{};
}
bool InstrumentBackend::performance(PerformanceSnapshot &p) const {
    auto &a = application_;
    p = {Board::milliseconds(),SystemCoreClock,a.data_.scopeCaptures(),
        a.uiReady_ ? a.view_.waveform().model().statistics().projections : 0,
        a.display_.flushes(),a.performance_.elapsed(),a.performance_.ui()};
    return true;
}
bool InstrumentBackend::wirelessStatus(char *out, size_t size) const {
#if defined(__arm__)
    const auto &link = companion::link();
    const auto &s = link.statistics();
    const int count = std::snprintf(out, size, "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
        unsigned(link.active() ? link.baud() : 0), unsigned(s.transactions), unsigned(s.replies),
        unsigned(s.missed), unsigned(s.interrupted), unsigned(s.faults), unsigned(s.streams),
        unsigned(s.streamBytes), unsigned(s.exchangeBytes), unsigned(s.inputBytes), unsigned(s.fallbacks),
        unsigned(s.resent), unsigned(s.aborted), unsigned(s.notHeld), unsigned(s.parked), unsigned(s.verified));
    return count > 0 && size_t(count) < size;
#else
    (void)out;
    (void)size;
    return false;
#endif
}
companion::SignalLevels InstrumentBackend::wirelessSignals() const {
#if defined(__arm__)
    return companion::link().signals();
#else
    return {};
#endif
}
companion::BuzzerStatus InstrumentBackend::wirelessBuzzerStatus() const {
#if defined(__arm__)
    return companion::link().buzzerStatus();
#else
    return {};
#endif
}
bool InstrumentBackend::wirelessBuzzer(const companion::BuzzerNote *notes, size_t count) {
#if defined(__arm__)
    return companion::link().playBuzzer(notes, count);
#else
    (void)notes;
    (void)count;
    return false;
#endif
}
bool InstrumentBackend::memory(MemorySnapshot &m) const { return application_.uiReady_ && GuiHeap::read(m); }
size_t InstrumentBackend::stalls(char *out, size_t size) const { return application_.stalls_.text(out, size); }
static_assert(BootTiming::Count * 11 + 6 < scpi::Backend::BootTextBytes, "SYST:BOOT? buffer");
size_t InstrumentBackend::bootTimes(char *out, size_t size) const { return BootTiming::text(out, size); }
size_t InstrumentBackend::meterPacket(const uint8_t *&data) const { return application_.data_.meter().packet(data); }
uint32_t InstrumentBackend::screenCapture() {
    auto &a = application_;
    const uint32_t now = Board::milliseconds();
    if (!a.uiReady_ || a.shots_.busy() || a.imageShowing_ || a.imageReader_.busy()) return 0; // Owned.
    const uint32_t ticket = a.screenLease_.take(now);
    if (!ticket) return 0; // Another stream's.
    lv_refr_now(nullptr);
    a.display_.settle(); // The frame just drawn is on screen, as for a screenshot.
    std::memcpy(screenshot::previewMemory(), a.display_.frame(), BmpImage::PixelBytes);
    return ticket;
}
void InstrumentBackend::screenEnd(uint32_t ticket) { application_.screenLease_.end(ticket); }
size_t InstrumentBackend::screenRead(uint32_t ticket, uint32_t offset, uint8_t *out, size_t size) {
    if (!application_.screenLease_.read(ticket, Board::milliseconds())) return 0; // Gone: the engine pads (-230).
    return BmpImage(screenshot::previewMemory()).read(offset, out, size);
}
bool InstrumentBackend::factoryCalibration(FactoryCalibration &f) const {
    const auto &record = application_.data_.scopeCalibration().factory();
    f = FactoryCalibration{};
    f.valid = record.valid(); f.identity = record.crc();
    for (unsigned c = 0; c < 2; ++c) { f.gainWord[c] = record.gainWord(c); f.scale[c] = record.factoryScale(c); }
    return true;
}
bool InstrumentBackend::factoryRecordFormat(FactoryRecordReading &f) const {
    const auto &record = application_.data_.scopeCalibration().factory();
    f.policy = factoryRecordName(application_.data_.factoryRecordPolicy());
    f.format = record.valid() ? factoryRecordName(record.format()) : "INVALID";
    return true;
}
// SYST:CAL: the menu's starts without their confirmation, from the measurement view only.
int InstrumentBackend::calibrate(Calibration kind, unsigned channel, unsigned range, double referenceVolts) {
    auto &a = application_;
    using Panel = ApplicationController::Panel;
    const uint32_t now = Board::milliseconds();
    if (a.recoveryPending_ || a.shutdown_ != ShutdownAction::None || a.shutdownSequence_.active() ||
        !a.uiReady_ || a.state_.mode != MeasurementMode::Oscilloscope || !a.data_.scopeEnabled() ||
        a.remote_ || a.bodeOwns() || a.autoBusy() ||
        a.data_.zeroBusy() || a.data_.interleaveMeasurement().active() || a.confirmationHandler_ ||
        a.panel_ != Panel::None || a.state_.settingsOpen || InputService::injecting()) return -221; // A key in flight would cancel it.
    switch (kind) {
    case Calibration::HardwareZero: case Calibration::SoftwareZero:
        a.beginZero(now, kind == Calibration::HardwareZero);
        return a.data_.zeroBusy() ? 0 : -221;
    case Calibration::Gain: {
        double span = 0;
        constexpr double Limit = ui::CalibrationRows::ReferenceLimitMillivolts / 1000.0; // The menu's own bound.
        if (channel > 1 || range >= scope::VoltageRanges::Count || !(std::abs(referenceVolts) <= Limit)) return -222;
        const int32_t mv = int32_t(std::lround(referenceVolts * 1000)); // The draft's resolution, checked as beginGain will.
        if (!a.data_.gainSpan(channel, range, mv / 1000.0, span)) return -221; // No factory calibration.
        if (!calibration::GainCalibration::spanAllowed(span)) return -222;
        auto &d = a.calibrationDraft_;
        const auto draft = d; // The menu's own choice stays as the user left it.
        d.channel = channel; d.range = range; d.referenceMillivolts = mv;
        a.beginGain(now);
        d = draft;
        return a.data_.zeroBusy() ? 0 : -221;
    }
    case Calibration::Interleave: // The menu's start without its confirmation's return path.
        if (a.data_.beginInterleaveOffset(now) != DataStatus::Ok) return -221;
        a.interleaveWatched_ = true;
        a.view_.notify(Tooltip::Progress, tr(TextId::MsgMeasuringInterleaveOffset), now);
        return 0;
    default: return -221;
    }
}
bool InstrumentBackend::calibrationProceed() { // The reference on the tip, or a ground retried.
    using Step = calibration::GainCalibration::Step;
    auto &d = application_.data_;
    const auto step = d.gainCalibration().step();
    return d.gainAwaitsUser() && (step == Step::AwaitReference || step == Step::RetryGround) && d.proceedGain(Board::milliseconds());
}
bool InstrumentBackend::calibrationSave() {
    auto &d = application_.data_;
    return d.gainAwaitsUser() && d.gainCalibration().step() == calibration::GainCalibration::Step::Review && d.acceptGain();
}
void InstrumentBackend::calibrationAbort() {
    auto &d = application_.data_;
    if (d.interleaveMeasurement().active()) d.cancelInterleaveOffset();
    using Phase = calibration::ZeroOperation::Phase; // Not its restore: that keeps HOLD as it was.
    const auto phase = d.zeroOperation().phase();
    if (phase == Phase::Applying || phase == Phase::Collecting) d.cancelZero(Board::milliseconds());
}
bool InstrumentBackend::calibrationStatus(CalibrationStatus &s) {
    const auto &d = application_.data_;
    const auto &op = d.zeroOperation();
    const auto &gain = d.gainCalibration();
    s = CalibrationStatus{};
    s.run = d.calibrationRuns();
    if (d.lastCalibration() == DataAccess::LastCalibration::Interleave) {
        using R = calibration::InterleaveOffsetMeasurement::Result;
        const auto &m = d.interleaveMeasurement();
        static constexpr const char *results[] = {"NONE", "RUN", "MEASURED", "NOTQUIET", "RANGE", "TIMEOUT", "INTERRUPTED", "CANCELLED", "SAVE", "CLIPPED"};
        s.kind = "INT";
        s.state = m.active() ? "RUN" : "IDLE";
        s.result = results[unsigned(m.result())];
        if (m.result() == R::Measured || m.result() == R::NotQuiet) {
            s.value[0] = m.offset(); s.value[1] = m.spread(); s.value[2] = m.coreHz() / 1e6; s.values = 3;
        }
        return true;
    }
    const auto *procedure = d.zeroRequested();
    if (d.lastCalibration() == DataAccess::LastCalibration::None || !procedure) return true;
    using R = calibration::ZeroOperation::Result;
    using Step = calibration::GainCalibration::Step;
    static constexpr const char *results[] = {"NONE", "BUSY", "COMPLETE", "CANCELLED", "INPUT", "UNCALIBRATED", "TIMEOUT", "IO", "HARDWARE", "RESTORE", "SHADOWED"};
    const bool isGain = d.isGain(procedure), ran = op.hasRun() && &op.calibration() == procedure;
    s.kind = isGain ? "GAIN" : d.isHardwareZero(procedure) ? "HZERO" : "SZERO";
    s.result = op.busy() ? "RUN" : results[unsigned(op.result())];
    if (op.busy()) {
        const auto step = gain.step();
        s.state = !d.gainAwaitsUser() ? "RUN" : step == Step::AwaitReference ? "WAIT" : step == Step::Review ? "REVIEW" : "RETRY";
        s.percent = procedure->percent();
    }
    if (isGain && ran && ((d.gainAwaitsUser() && gain.step() == Step::Review) || (!op.busy() && op.result() == R::Complete))) {
        s.value[0] = gain.proposed(); s.value[1] = gain.inForce(); s.value[2] = gain.span(); s.values = 3;
    }
    return true;
}
const char *InstrumentBackend::version() const { return OPENOSC_VERSION; }
scpi::InstrumentFeatures InstrumentBackend::instrumentFeatures() const { return {board::Current::Name, board::Current::Features}; }
scpi::SpectrumReading InstrumentBackend::spectrumReading() const {
    const auto &a = application_;
    if (!a.uiReady_ || a.state_.mode != MeasurementMode::Oscilloscope || a.state_.settingsOpen ||
        a.panel_ == ApplicationController::Panel::Bode) return {};
    const auto &model = a.view_.waveform().model();
    if (!model.spectrumCurrent()) return {};
    const auto &result = model.spectrum();
    const auto &options = model.options().spectrum;
    const auto &channel = model.metadata().channels[options.channel];
    const double scale = channel.calibrated ? channel.voltsPerCode * channel.probeNumerator / channel.probeDenominator : 0;
    return {model.spectrumMagnitudes(), model.spectrumRevision(), unsigned(options.channel) + 1,
            result.bins, result.averaged, unsigned(options.window), result.binHz, result.peakHz, scale, result.hasPeak};
}
bool InstrumentBackend::frameKey(char *out, size_t capacity) const {
    if (!lease_.valid()) return false;
    const auto &k = leaseKey_;
    char time[24]; size_t n = 0; char digits[24]; uint64_t v = k.timestampUs; // nano printf: no %llu.
    do { digits[n++] = char('0' + v % 10); v /= 10; } while (v);
    for (size_t i = 0; i < n; ++i) time[i] = digits[n - 1 - i];
    time[n] = 0;
    std::snprintf(out, capacity, "%lu,%lu,%s,%lu,%lu,0x%08lX", (unsigned long)k.generation, (unsigned long)k.sequence, time,
                  (unsigned long)k.origin, (unsigned long)k.samples, (unsigned long)k.fingerprint); // Every field of RecordKey.
    return true;
}
// DECode: the decoder's state and published result (its full record key), and its CSV through the one
// export of the workspace: this session keeps only the ticket.
bool InstrumentBackend::decodeReport(scpi::DecodeReport &r) const {
    static constexpr const char *statuses[] = {"idle", "decoding", "done", "cancelled", "no_scale", "out_of_range", "channel_off",
                                               "unsupported", "timing", "ac_coupled"};
    static_assert(std::size(statuses) == unsigned(decoding::DecodeStatus::Coupling) + 1);
    const auto protocol = scpi::decodeProtocolName;
    const auto &d = application_.prefs_.scope.decoder;
    r.enabled = d.enabled;
    r.protocol = protocol(d.protocol);
    const auto &results = application_.decoder_.results();
    r.revision = results.revision();
    const auto *set = d.enabled ? results.published() : nullptr;
    r.result = set != nullptr;
    if (!set) return true;
    const auto &k = set->key();
    r.protocol = protocol(set->protocol());
    r.status = statuses[unsigned(set->status) < std::size(statuses) ? unsigned(set->status) : 0];
    r.events = set->count(); r.lost = set->lost(); r.dropped = set->dropped; r.overflows = set->overflows; r.clipped = set->clipped;
    r.processed = set->processed; r.samples = set->samples;
    r.generation = k.generation; r.sequence = k.sequence; r.timestampUs = k.timestampUs; r.origin = k.origin;
    r.fingerprint = k.fingerprint; r.settingsHash = set->settingsHash();
    r.fsNumerator = set->samplesPerSecond.numerator; r.fsDenominator = set->samplesPerSecond.denominator;
    return true;
}
bool InstrumentBackend::decodeSettings(decoding::Settings &settings) const { settings = application_.prefs_.scope.decoder; return true; }
int16_t InstrumentBackend::configureDecode(const decoding::Settings &settings) {
    return application_.remoteDecoder(settings, Board::milliseconds()) ? 0 : -222;
}
uint32_t InstrumentBackend::decodeExport(int16_t &error) {
    auto &csv = decoding::workspaceExport();
    const uint32_t ticket = application_.prefs_.scope.decoder.enabled
        ? csv.begin(decoding::CsvExport::Owner::Usb, application_.decoder_.results(), application_.decoder_.settings(), "OpenOSC " OPENOSC_VERSION) : 0;
    if (!ticket) error = csv.refusal() == decoding::CsvExport::Refusal::Busy ? -200 : -230;
    return ticket;
}
int InstrumentBackend::decodeMeasure(uint32_t ticket, uint32_t &total) { return decoding::workspaceExport().measure(ticket, total); }
size_t InstrumentBackend::decodeRead(uint32_t ticket, uint8_t *output, size_t capacity) {
    return decoding::workspaceExport().read(ticket, output, capacity);
}
void InstrumentBackend::decodeEnd(uint32_t ticket) { decoding::workspaceExport().end(ticket); }
int16_t InstrumentBackend::decodeSave() { return application_.saveDecoderCsv(Board::milliseconds()); }
const char *InstrumentBackend::decodeSaved() const { return application_.decoderCsvSaved(); }
} // namespace openosc
