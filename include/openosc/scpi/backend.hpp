#pragma once
#include "openosc/acquisition/request.hpp"
#include "openosc/acquisition/counter_window.hpp"
#include "openosc/acquisition/progress.hpp"
#include "openosc/generator/waveform.hpp"
#include "openosc/measurement/dmm/ranges.hpp"
#include "openosc/measurement/dmm/session.hpp"
#include "openosc/instrument/mode.hpp"
#include "openosc/data/memory.hpp"
#include "openosc/decode/settings.hpp"
#include "openosc/data/performance.hpp"
#include "openosc/platform/idle_policy.hpp"
#include "openosc/board/capabilities.hpp"
#include "openosc/companion/buzzer.hpp"
#include "openosc/companion/signal_levels.hpp"

namespace openosc::scope { struct BodePoint; }
namespace openosc::scpi {
struct SpectrumReading {
    const float *amplitudes = nullptr;
    uint32_t revision = 0;
    unsigned channel = 0, bins = 0, averaged = 0, window = 0;
    double binHz = 0, peakHz = 0, voltsPerCode = 0;
    bool hasPeak = false;
};
struct BodeReading {
    const scope::BodePoint *results = nullptr;
    const char *state = "IDLE";
    unsigned points = 0, measured = 0;
    uint32_t sweep = 0;
};
struct InstrumentFeatures {
    const char *model = "";
    board::Capabilities board{};
};
// The DMM hold modes as the PC sees them (docs/DMM_AUTO_HOLD.md): the saved settings and the cycle.
struct MeterHold {
    dmm::HoldSettings settings;
    dmm::HoldDetector::Phase phase = dmm::HoldDetector::Phase::Idle;
    bool captured = false; // A snapshot is what meter() reports now.
    uint32_t captures = 0, remainingMs = 0;
};
// The protocol decoder as DECode: reports it (docs/SCPI.md): its switch, protocol and the published
// result with its full record key, counters and Fs. Strings are static.
struct DecodeReport {
    bool enabled = false, result = false;
    const char *protocol = "OFF", *status = "";
    uint32_t events = 0, lost = 0, dropped = 0, overflows = 0, clipped = 0, processed = 0, samples = 0;
    uint32_t generation = 0, sequence = 0, origin = 0, fingerprint = 0, settingsHash = 0, fsNumerator = 0, fsDenominator = 0;
    uint32_t revision = 0;
    uint64_t timestampUs = 0;
};
// The menus a host reads and sets row by row (GitHub #333, <menu>:CONTrol and the layouts, colours and
// actions): Analyze and Bode also name their actions (ANALyze:ACTion, BODE:ACTion).
enum class Menu : uint8_t { Display, Channel1, Channel2, Acquisition, Measurements, Meter, ScopeLayout,
                            GeneratorLayout, MeterLayout, ScopeColors, Bode, Analyze };
// One menu row as its panel shows it now. Choice (a toggle too): `value` is the option in force (`options`
// or above: none of them, `text` says what is), `text` its name. Number: `value`. Info: `text`.
struct MenuRow {
    enum class Kind : uint8_t { Choice, Number, Action, Info };
    Kind kind = Kind::Info;
    int32_t value = 0;
    unsigned options = 0;
    char text[64] = "";
};
// The protocol's SCPI name (DECode:PROTocol, DECode:RESult?): OFF, UART, I2C, SPI, LIN, CAN, RS232,
// RS485, DMX512, ONEWIRE, MODBUS, WS2812, IR, MDIO, MAVLINK, SBUS, CRSF, DSHOT, DCF77, SDI12. CANFD is an alias of CAN.
const char *decodeProtocolName(decoding::Protocol protocol);
// Called only by the foreground dispatcher. A frame remains leased until releaseFrame().
class Backend {
public:
    virtual ~Backend() = default;
    virtual bool multimeter() const = 0;
    // SYSTem:PARallel: the scope, the DMM and the generator served together (off by default). While it
    // is on, SYST:MODE changes only the screen and the engine keeps the profile it had when it went on.
    // The setter answers false when it is not taken (no support, busy): -221, nothing changes.
    virtual bool parallel() const { return false; }
    virtual bool parallel(bool) { return false; }
    virtual const ScopeRequest &scopeRequest() const = 0;
    virtual const scope::FrameMetadata *configuration() const = 0;
    virtual bool configureScope(const ScopeRequest &) = 0;
    // The same, with its trigger level set on purpose (TRIG:EDGE:LEV): an instrument that keeps the
    // trigger's voltage across scales takes it as the new anchor, also as the same whole code.
    virtual bool setTrigger(const ScopeRequest &request) { return configureScope(request); }
    virtual bool run(bool single) = 0;
    virtual bool autoScale() { return false; }
    // A forced trigger (TFORce): a record without a trigger event (DataAccess::forceScope). False:
    // refused (not Scope, HOLD or a done Single, zero/AutoSetup busy, shutdown): -221.
    virtual bool forceTrigger() { return false; }
    // The sequence of the newest frame a reader is given (finite or Roll), 0 for none; takes no lease.
    virtual uint32_t frameSequence() const { return 0; }
    virtual void stop() = 0;
    virtual bool held() const = 0;
    virtual bool waiting() const = 0;
    virtual bool triggered() const { return false; } // The last frame held its trigger edge (TRIG:STAT? TD).
    virtual const scope::FrameView *frame(bool refresh) = 0;
    virtual void releaseFrame() = 0;
    virtual bool leased() const { return false; } // A frame is leased now.
    // The session ended (Engine::reset: a new session, a disconnect, a clear): its frame lease and
    // any claim on records it has not read yet go.
    virtual void endSession() { releaseFrame(); }
    virtual const dmm::Result &meter() const = 0;
    virtual DataStatus meterStatus() const = 0;
    virtual bool selectFunction(dmm::Function) = 0;
    virtual dmm::TemperatureSettings meterTemperature() const { return {}; }
    virtual bool meterTemperature(dmm::TemperatureSettings) { return false; }
    virtual bool setAuto(bool) = 0;
    virtual bool setRange(unsigned) = 0;
    // The panel's HOLD and REL, and the statistics of the DMM screen (Session: one owner, the same
    // period the screen shows). meter() already reports both states (packetHold, peerRelative).
    virtual bool holdMeter(bool) = 0;
    virtual bool relativeMeter(bool) = 0;
    virtual dmm::StatisticsView meterStatistics() const = 0; // As the DMM screen shows it.
    // The hold modes: their settings (saved and applied as Measurement > Hold does: a running cycle
    // ends, none starts; false: not taken), the cycle armed as the HOLD key arms it (false: Manual,
    // not the DMM, a manual HOLD in force), and the state. meter() reports a snapshot as held.
    virtual MeterHold meterHold() const { return {}; }
    virtual bool meterHold(const dmm::HoldSettings &) { return false; }
    virtual bool armMeterHold() { return false; }
    virtual void resetMeterStatistics() = 0;
    // The MODE screen, as the MODE key selects it. A different measurement (Scope <-> DMM) changes the
    // USB profile: the device reconnects, as after MODE on the panel. In parallel() only the screen changes.
    virtual MeasurementMode screen() const = 0;
    virtual bool screen(MeasurementMode) = 0;
    // SYSTem:KEY: the panel key `key` (Keypad::Key) held for `ms` as a person would hold it, through the
    // real input path. False: an earlier one is still held or its events not taken yet, or no keys. busy() holds while it is.
    static constexpr uint32_t KeyMinMs = 30, KeyMaxMs = 10000; // 30 ms clears the 25 ms debounce.
    virtual bool pressKey(uint32_t, uint32_t) { return false; }
    virtual bool busy() const = 0;
    virtual uint32_t operationTimeoutMs() const { return 10000; }
    virtual DataStatus operationStatus() const = 0;
    virtual generator::Snapshot generator() const = 0;
    virtual bool configureGenerator(const generator::Settings &) = 0;
    virtual bool output(bool enabled) = 0;
    // SOURce:ARBitrary (ZT703S AWG, docs/AWG.md): a session's definite block of int16 DAC codes, staged
    // as it comes (`owner`: the session; one stage at a time on the instrument). begin: 0, BlockSink::
    // Wait (this session's earlier block is not taken yet) or the error (-200 another session's or
    // the CSV loader's stage, -221 no free bank or another operation owns the output, -241 no AWG);
    // byte: each data byte; commit: 0 or the error, the stage ends either way; abort: it ends.
    // read: the loaded waveform's bytes (little-endian int16) from `offset`, 0 once `revision` (the
    // generator::Snapshot's) is no longer loaded.
    virtual int16_t arbitraryBegin(const void *, uint32_t) { return -241; }
    virtual void arbitraryByte(const void *, uint8_t) {}
    virtual int16_t arbitraryCommit(const void *) { return -241; }
    virtual void arbitraryAbort(const void *) {}
    virtual size_t arbitraryRead(uint32_t, uint32_t, uint8_t *, size_t) { return 0; }
    // Startup output (GeneratorStartup): true restores the last confirmed output at boot, false off.
    virtual bool generatorStartup() const = 0;
    virtual bool generatorStartup(bool restore) = 0;
    virtual bool remote() const = 0;
    virtual bool remote(bool enabled) = 0;
    // Host-controlled display blanking (OpenScopeCN): SYST:DISP:HOST. The backend owns capturing
    // and restoring the brightness; the host only sends the command. Default: unsupported.
    virtual bool hostDisplay() const { return false; }
    virtual bool hostDisplay(bool blank) { return false; }
    virtual bool performance(PerformanceSnapshot &) const { return false; }
    virtual bool wirelessStatus(char *, size_t) const { return false; }
    virtual companion::SignalLevels wirelessSignals() const { return {}; }
    virtual companion::BuzzerStatus wirelessBuzzerStatus() const { return {}; }
    virtual bool wirelessBuzzer(const companion::BuzzerNote *, size_t) { return false; }
    // Interleave CH1 (ZT703S, ACQ:INTerleave): whether the board has the choice, the choice (saved like
    // the menu's), whether the request in force interleaves now and what keeps it from it
    // (InterleaveConditions bits). Without a backend for it: unsupported, off accepted.
    struct InterleaveStatus {
        bool supported = false, requested = false, active = false;
        uint32_t blockers = 0;
        bool autoSupported = false, automatic = false;
    };
    virtual InterleaveStatus interleave() const { return {}; }
    virtual bool interleave(bool on) { return !on; }
    virtual bool interleaveAuto() { return false; }
    // The GUI heap, read now (a pool walk); false while there is none to read.
    virtual bool memory(MemorySnapshot &) const { return false; }
    // SYST:STALl?: long main-loop passes and Auto frame gaps (StallLog::text).
    virtual size_t stalls(char *out, size_t size) const { if (size) *out = 0; return 0; }
    static constexpr size_t BootTextBytes = 256; // SYST:BOOT?'s reply buffer.
    virtual size_t bootTimes(char *out, size_t size) const { if (size) *out = 0; return 0; } // SYST:BOOT? (BootTiming).
    virtual size_t meterPacket(const uint8_t *&data) const { data = nullptr; return 0; } // SYST:DMM:PACK?
    // DISP:DATA?: the screen copied now into the preview buffer, leased under a ticket (0: refused, no
    // display or the buffer in use). screenRead answers 0 for a ticket that is no longer the lease
    // (expired and taken by a screenshot, an image or another stream): the engine then pads with -230.
    virtual uint32_t screenCapture() { return 0; }
    virtual size_t screenRead(uint32_t, uint32_t, uint8_t *, size_t) { return 0; }
    virtual void screenEnd(uint32_t) {} // The stream finished or was dropped: that lease is free.
    // The factory calibration record as this boot decoded it (SYST:CAL:FACT?, docs/SCPI.md), from the
    // record alone: no plan, user gain, display gain, channel state or calibration in progress.
    // identity: the CRC calibration files are bound to; gainWord: as decoded (0: not written, also every
    // compact record); scale: whether the record gives the channel a scale.
    struct FactoryCalibration { bool valid = false; uint16_t identity = 0, gainWord[2] = {0, 0}; bool scale[2] = {false, false}; };
    virtual bool factoryCalibration(FactoryCalibration &) const { return false; }
    // SYST:CAL:FACT:FORM?: the policy this boot read the record with (AUTO, LONG, COMPACT; not a later
    // settings change) and the resolved format (LONG, COMPACT, AMBIGUOUS; INVALID without a record).
    struct FactoryRecordReading { const char *policy = "AUTO", *format = "INVALID"; };
    virtual bool factoryRecordFormat(FactoryRecordReading &) const { return false; }
    // SYST:CAL (fork, docs/SCPI_DESKTOP.md): the menu's scope calibrations without its confirmation.
    // calibrate: 0 or the SCPI error (-221 refused now, -222 a gain span outside 40..110 codes).
    enum class Calibration : uint8_t { None, HardwareZero, SoftwareZero, Gain, Interleave };
    virtual int calibrate(Calibration, unsigned = 0, unsigned = 0, double = 0) { return -221; }
    virtual bool calibrationProceed() { return false; } // Gain: the reference is on the tip.
    virtual bool calibrationSave() { return false; }    // Gain: keep the reviewed result.
    virtual void calibrationAbort() {}
    struct CalibrationStatus {
        const char *kind = "NONE", *state = "IDLE", *result = "NONE";
        unsigned percent = 0, values = 0;
        uint32_t run = 0; // Calibrations begun since power-on: a new one changes it.
        double value[3] = {};
    };
    virtual bool calibrationStatus(CalibrationStatus &) { return false; }
    // SYST:RECovery: Recovery's menu. False: refused (shutting down, busy).
    virtual bool recovery() { return false; }
    // SYST:RECovery:INSTall "<name>" (a USB session only, Engine::Transport): Recovery installs and starts
    // /openosc/UPDATE/<name>. 0 or the SCPI error: -221 refused (shutting down, busy, an upload open, a
    // Recovery that does not install on request), -256 no such file, -230 not a whole image of this board.
    virtual int recoveryInstall(const char * /*name*/) { return -241; }
    // The Recovery in flash acts on an install request (SYST:RECovery:INSTall?).
    virtual bool recoveryInstalls() const { return false; }
    // MMEMory:UPLoad (a USB session only): a firmware image written into /openosc/UPDATE in chunks (the
    // session that began it owns it; endSession() cancels it). uploadData: offset 0 starts <name>, any other
    // continues it where it ended; uploadEnd checks and publishes it and gives its size and CRC-32 (zlib's).
    // 0 or the SCPI error.
    static constexpr size_t UploadNameBytes = 48; // A file name in /openosc/UPDATE (MMEM:UPL, SYST:REC:INST), with the terminator.
    virtual int uploadData(const char * /*name*/, uint32_t /*offset*/, const uint8_t * /*data*/, size_t /*size*/) { return -241; }
    virtual int uploadEnd(uint32_t & /*bytes*/, uint32_t & /*crc*/) { return -241; }
    // Run mode as the core clock in MHz (0: no profile runs, the HSI fallback). The setter changes
    // it in place, as the Settings menu does, and returns 0 or the SCPI error to report.
    virtual uint32_t coreMhz() const { return 0; }
    virtual int coreMhz(uint32_t) { return -241; }
    virtual bool counter(unsigned,scope::CounterReading &) const { return false; }
    // Analyze > Measurements > Short window f/T (GitHub #171): WAV:MEAS? applies it as the readouts do.
    virtual bool shortWindowCounter() const { return false; }
    // SYST:POW:TIM, SYST:DISP:TIM/DIM: the Settings menu's idle choices, saved as it saves them (0 or the error).
    virtual bool idleSettings(IdleSettings &) const { return false; }
    virtual int setIdle(const IdleSettings &) { return -241; }
    // SYSTem:SET (GitHub #333): the Settings pages' values by their settings.json paths ("display.battery"),
    // as the file has them (65, true, "volts"; the engine checked the path's characters). settingRead: the
    // value in force. settingWrite: `value` (a number, true/false/ON/OFF/1/0, a quoted name) checked as the
    // file is at power-on and against the menu's choices, then applied as the menu applies it; `capture`:
    // the change restarts the capture and this session's frame lease went first. settingKeys: from `start`,
    // a setting's choices or the quoted paths under a path, as fileList pages. 0 or the SCPI error: -224
    // no such setting or name, -104 not its kind of value, -222 a number not taken, -221 not on this
    // board, refused now (Bode, calibration, AutoSetup, a file operation) or by the setter itself.
    virtual int16_t settingRead(const char *, char *out, size_t size) { if (size) *out = 0; return -113; }
    virtual int16_t settingWrite(const char *, const char *, bool &capture) { capture = false; return -113; }
    virtual int16_t settingKeys(const char *, uint32_t, char *out, size_t size, uint32_t &count, uint32_t &total) {
        if (size) *out = 0;
        count = total = 0;
        return -113;
    }
    // MMEMory (paths checked by the engine): 0 or the SCPI error; fileRead 0: gone.
    virtual int fileList(const char *, uint32_t, char *out, size_t size, uint32_t &count, uint32_t &total) { if (size) *out = 0; count = total = 0; return -241; }
    virtual int fileOpen(const char *, uint32_t &) { return -241; }
    virtual size_t fileRead(uint32_t, uint8_t *, size_t) { return 0; }
    virtual void fileClose() {}
    virtual int fileDelete(const char *) { return -241; }
    virtual scope::CaptureProgress captureProgress() const { return {}; }
    // Menus (GitHub #333): a row named by its token (DISP:CONT VIEW) read, one of its choices' names
    // (`total`: how many), or set through the menu's own list and apply path as its keys set it (value
    // null: an action row). menuAction: ANAL:ACT and BODE:ACT. 0 or the SCPI error: -224 no such row or
    // action, -221 not shown now or refused (a Bode sweep, a calibration, AutoSetup, a closed Bode
    // setup), -222 outside the row's values, -109 no value, -108 a value for an action. Without menus -113.
    virtual int16_t menuRead(Menu, const char *, MenuRow &) { return -113; }
    virtual int16_t menuOption(Menu, const char *, unsigned, char *text, size_t size, unsigned &total) {
        if (size) *text = 0;
        total = 0; return -113;
    }
    // capture is true when the writer returned its kept record before a capture change.
    virtual int16_t menuWrite(Menu, const char *, const int32_t *, bool &capture) { capture = false; return -113; }
    virtual int16_t menuAction(Menu, const char *, bool &capture) { capture = false; return -113; }
    // DECode: (decoder builds). report: false when the build has no decoder. One CSV export at a time
    // (DECode:DATA?): begin gives its ticket (0: `error` -200 busy, -230 no finished result), measure()
    // its size (1 known, 0 not yet, -1 cancelled), read() its bytes (0 before the end: cancelled), end()
    // lets it go; the engine keeps only the ticket. save(): DECode:SAVE (0 started, else the error);
    // saved(): the last file, "BUSY" while one is written, or why the last one failed.
    // WAV:KEY?: the full record key of the record frame() leased ("generation,sequence,timestamp_us,
    // origin,samples,0xFINGERPRINT": every field of RecordKey, as DECode:RESult? has them), frozen when
    // it was leased. False: none leased.
    virtual bool frameKey(char *, size_t) const { return false; }
    virtual bool decodeReport(DecodeReport &) const { return false; }
    // DECode: settings (GitHub #217): the decoder's settings in force (false: no decoder), and new ones,
    // valid as a whole, applied as a committed field of Analyze > Decoder is (saved, the job and an open
    // decoder panel follow, a held record decoded again). 0 or the SCPI error.
    virtual bool decodeSettings(decoding::Settings &) const { return false; }
    virtual int16_t configureDecode(const decoding::Settings &) { return -113; }
    virtual uint32_t decodeExport(int16_t &error) { error = -113; return 0; }
    virtual int decodeMeasure(uint32_t, uint32_t &) { return -1; }
    virtual size_t decodeRead(uint32_t, uint8_t *, size_t) { return 0; }
    virtual void decodeEnd(uint32_t) {}
    virtual int16_t decodeSave() { return -113; }
    virtual const char *decodeSaved() const { return ""; }
    // The results stay valid during foreground dispatch. The engine copies them before returning.
    virtual SpectrumReading spectrumReading() const { return {}; }
    virtual BodeReading bodeReading() const { return {}; }
    virtual InstrumentFeatures instrumentFeatures() const { return {}; }
    virtual const char *serial() const = 0;
    virtual const char *version() const = 0;
};
} // namespace openosc::scpi
