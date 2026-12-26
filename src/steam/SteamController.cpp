#include "SteamController.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cwctype>

// ---------------------------------------------------------------------------
// Internal helper: build a 64-byte feature report command buffer.
// ---------------------------------------------------------------------------

static void BuildCmd(uint8_t (&buf)[64], uint8_t cmd,
                     const uint8_t* payload = nullptr, uint8_t payloadSize = 0) {
    std::memset(buf, 0, 64);
    buf[0] = SteamController::FEATURE_REPORT_CMD;
    buf[1] = cmd;
    buf[2] = payloadSize;
    if (payload && payloadSize)
        std::memcpy(buf + 3, payload, payloadSize);
}

static void WriteU16LE(uint8_t* p, uint16_t v) {
    std::memcpy(p, &v, sizeof(v));
}

// ---------------------------------------------------------------------------
// Legacy 2015 command helpers.
//
// The original controller carries its firmware commands in a feature report
// whose report ID is 0 — the command byte sits directly at offset 0, unlike
// Ibex where the report ID 0x01 precedes it. A command has the shape
// [cmd][payloadLen][payload...], and the settings command (0x87) takes a
// (reg, valLo, valHi) triple per setting, terminated by a zero reg byte.
// ---------------------------------------------------------------------------

// Report ID the legacy controller's feature report uses. 0 means the command
// byte is offset 0 in the buffer; Windows still wants a report-id byte first.
static constexpr uint8_t LEGACY_FEATURE_REPORT_ID = 0x00;

static void BuildLegacyCmd(uint8_t (&buf)[64], uint8_t cmd,
                           const uint8_t* payload = nullptr, uint8_t payloadSize = 0) {
    std::memset(buf, 0, 64);
    buf[0] = LEGACY_FEATURE_REPORT_ID;
    buf[1] = cmd;
    buf[2] = payloadSize;
    if (payload && payloadSize)
        std::memcpy(buf + 3, payload, payloadSize);
}

// ---------------------------------------------------------------------------
// Haptic tuning helpers
// ---------------------------------------------------------------------------

static double ClampUnit(double v) { return std::clamp(v, 0.0, 1.0); }

static double MotorByteToUnit(uint8_t value) {
    static constexpr double kDeadzone = 6.0;
    if (value <= kDeadzone) return 0.0;
    return (static_cast<double>(value) - kDeadzone) / (255.0 - kDeadzone);
}

static uint16_t UnitToHapticSpeed(double value, uint16_t minimumSpeed) {
    value = ClampUnit(value);
    if (value <= 0.0) return 0;
    const double curved = std::pow(value, 0.68);
    const double speed  = static_cast<double>(minimumSpeed)
                        + curved * static_cast<double>(0xFFFFu - minimumSpeed);
    return static_cast<uint16_t>(std::clamp<int>(static_cast<int>(std::lround(speed)), 0, 0xFFFF));
}

static constexpr uint8_t HAPTIC_COMMAND_TICK  = 1;
static constexpr uint8_t HAPTIC_COMMAND_CLICK = 2;

// The grip half of a trigger click. 0x5000 for 60 ms is candidate 4 in
// TriggerProbe, rated among the most click-like and chosen together with the
// pad click (candidate 6). The minimum gap is just under the pad's own
// movement-tick spacing, which exists for the same reason: a waveform still
// playing when the next arrives turns into a burst.
static constexpr uint16_t kTriggerClickBuzzSpeed = 0x5000;
static constexpr auto kTriggerClickBuzzDuration  = std::chrono::milliseconds(60);
static constexpr auto kTriggerClickMinGap        = std::chrono::milliseconds(40);

// ---------------------------------------------------------------------------
// Open / Close
// ---------------------------------------------------------------------------

std::vector<std::wstring> SteamController::EnumerateAll() {
    std::vector<std::wstring> result;
    // 2026 (Ibex) family.
    for (uint16_t pid : { SC2026_PID, SC2026_BT_PID, SC2026_DONGLE_PID, SC2026_NEREID_PID })
        for (auto const& path : HidDevice::Enumerate(
                 VALVE_VID, pid, VENDOR_USAGE_PAGE, CONTROLLER_USAGE))
            result.push_back(path);
    // Original 2015 controller — its vendor HID collection uses the same
    // usage page and controller usage, so a single PID loop catches both.
    for (uint16_t pid : { SC2015_PID, SC2015_DONGLE_PID })
        for (auto const& path : HidDevice::Enumerate(
                 VALVE_VID, pid, VENDOR_USAGE_PAGE, CONTROLLER_USAGE))
            result.push_back(path);
    // The Steam Deck's built-in controller — same usage page and usage.
    for (auto const& path : HidDevice::Enumerate(
             VALVE_VID, SCDECK_PID, VENDOR_USAGE_PAGE, CONTROLLER_USAGE))
        result.push_back(path);
    return result;
}

std::vector<std::wstring> SteamController::EnumerateDocks() {
    std::vector<std::wstring> result;
    for (uint16_t pid : { SC2026_DONGLE_PID, SC2026_NEREID_PID })
        for (auto const& path : HidDevice::Enumerate(
                 VALVE_VID, pid, VENDOR_USAGE_PAGE, DOCK_USAGE))
            result.push_back(path);
    return result;
}

SteamController::Transport SteamController::TransportFromPath(const std::wstring& path) {
    std::wstring p = path;
    for (auto& c : p) c = static_cast<wchar_t>(towlower(c));

    // BLE (HID over GATT) paths carry the HOGP service GUID; classic
    // Bluetooth HID enumerates under bthenum. Check these before PID — the
    // BT path also embeds a PID token, and transport must win.
    if (p.find(L"{00001812-0000-1000-8000-00805f9b34fb}") != std::wstring::npos ||
        p.find(L"bthledevice") != std::wstring::npos ||
        p.find(L"bthenum") != std::wstring::npos)
        return Transport::Bluetooth;
    if (p.find(L"pid_1304") != std::wstring::npos ||
        p.find(L"pid_1305") != std::wstring::npos ||
        p.find(L"pid_1142") != std::wstring::npos)
        return Transport::Dongle;
    if (p.find(L"pid_1302") != std::wstring::npos ||
        p.find(L"pid_1303") != std::wstring::npos ||
        p.find(L"pid_1102") != std::wstring::npos ||
        p.find(L"pid_1209") != std::wstring::npos)
        return Transport::Wired;
    return Transport::Unknown;
}

SteamController::Generation SteamController::GenerationFromPid(uint16_t pid) {
    switch (pid) {
    case SC2015_PID:
    case SC2015_DONGLE_PID:
        return Generation::Legacy2015;
    case SCDECK_PID:
        return Generation::Deck;
    case SC2026_PID:
    case SC2026_BT_PID:
    case SC2026_DONGLE_PID:
    case SC2026_NEREID_PID:
        return Generation::Ibex2026;
    default:
        return Generation::Unknown;
    }
}

SteamController::Generation SteamController::GenerationFromPath(const std::wstring& path) {
    std::wstring p = path;
    for (auto& c : p) c = static_cast<wchar_t>(towlower(c));
    if (p.find(L"pid_1102") != std::wstring::npos ||
        p.find(L"pid_1142") != std::wstring::npos)
        return Generation::Legacy2015;
    if (p.find(L"pid_1209") != std::wstring::npos)
        return Generation::Deck;
    if (p.find(L"pid_1302") != std::wstring::npos ||
        p.find(L"pid_1303") != std::wstring::npos ||
        p.find(L"pid_1304") != std::wstring::npos ||
        p.find(L"pid_1305") != std::wstring::npos)
        return Generation::Ibex2026;
    return Generation::Unknown;
}

const char* SteamController::TransportName(Transport t) {
    switch (t) {
        case Transport::Wired:     return "wired";
        case Transport::Dongle:    return "dongle";
        case Transport::Bluetooth: return "bluetooth";
        default:                   return "unknown";
    }
}

const char* SteamController::GenerationName(Generation g) {
    switch (g) {
        case Generation::Legacy2015: return "2015";
        case Generation::Ibex2026:   return "2026";
        case Generation::Deck:       return "Deck";
        default:                     return "unknown";
    }
}

bool SteamController::Open() {
    auto paths = EnumerateAll();
    if (paths.empty()) {
        printf("No Steam Controller found (wired PID=%04X or dongle PID=%04X).\n",
               SC2026_PID, SC2026_DONGLE_PID);
        return false;
    }

    for (auto const& path : paths) {
        if (!Open(path)) continue;

        uint8_t report[64]{};
        const size_t n = ReadReport(report, sizeof(report), 500);
        if (n > 0 && IsStateReportId(report[0]))
            return true;

        Close();
    }

    printf("No active Steam Controller slot is producing state reports.\n");
    return false;
}

bool SteamController::Open(const std::wstring& path) {
    if (!m_device.Open(path)) return false;
    m_generation = GenerationFromPath(path);
    printf("[SC] Opened %s controller at path %ls\n", GenerationName(m_generation), path.c_str());
    return true;
}

bool SteamController::AdoptHandle(void* handle, const std::wstring& path) {
    if (!m_device.Adopt(static_cast<HANDLE>(handle), path)) return false;
    m_generation = GenerationFromPath(path);
    return true;
}

void SteamController::StopRumbleThread() {
    if (m_running.exchange(false) && m_rumbleThread.joinable()) {
        m_rumbleWake.notify_all();
        m_rumbleThread.join();
    }
    // A click queued but not yet played must not fire the next time the thread
    // starts, long after the pull that asked for it.
    std::lock_guard<std::mutex> lock(m_rumbleMutex);
    for (TriggerClick& c : m_triggerClick) c = TriggerClick{};
}

void SteamController::Close() {
    StopRumbleThread();
    ClearTrackpadHaptics();
    SetRumble(0, 0);
    m_device.Close();
}

bool SteamController::WaitForStateReport(uint32_t timeoutMs) {
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::milliseconds(timeoutMs);
    uint8_t report[64]{};

    while (std::chrono::steady_clock::now() < deadline) {
        const auto before = std::chrono::steady_clock::now();
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - before);
        const auto waitMs = static_cast<uint32_t>(std::max<int64_t>(1, remaining.count()));
        const size_t n = ReadReport(report, sizeof(report), waitMs);
        if (n > 0 && IsStateReportId(report[0]))
            return true;
        // A silent slot times out and consumes the wait; returning nothing
        // instantly means the read failed outright, so stop rather than spin
        // on a dead handle for the rest of the window.
        if (n == 0 && std::chrono::steady_clock::now() - before < std::chrono::milliseconds(2))
            return false;
    }

    return false;
}

// ---------------------------------------------------------------------------
// Exclusive access control
// ---------------------------------------------------------------------------

SteamController::AccessClaim SteamController::ClaimGameModeAccess() {
    // The read thread must already be stopped before calling Reopen — the
    // caller (EnableGameModeSlot) calls this before starting the read loop.
    if (m_device.Reopen(FILE_SHARE_READ))
        return AccessClaim::Exclusive;

    // Windows components and controller utilities may keep a compatible write
    // handle open even when Steam is not running. Shared access is sufficient
    // for feature reports and raw input, so retain the working pre-v1.8 behavior
    // instead of rejecting game mode solely because exclusivity is unavailable.
    if (m_device.Reopen(FILE_SHARE_READ | FILE_SHARE_WRITE))
        return AccessClaim::Shared;

    return AccessClaim::Failed;
}

void SteamController::ReleaseToShared() {
    // The read thread must already be stopped before calling Reopen — the
    // caller (DisableGameModeSlot) stops the read loop before calling this.
    m_device.Reopen(FILE_SHARE_READ | FILE_SHARE_WRITE);
}

// ---------------------------------------------------------------------------
// Lizard mode
// ---------------------------------------------------------------------------

bool SteamController::DisableLizardMode() {
    std::lock_guard<std::mutex> lock(m_writeMutex);
    uint8_t buf[64];

    if (IsDeck()) {
        // The Steam Deck's real gamepad is a separate interface from its
        // emulated mouse/keyboard, so its reports flow regardless of lizard
        // mode. There is nothing to disable; just start the (no-op) rumble
        // loop so the rest of the pipeline behaves the same.
        if (!m_running.exchange(true))
            m_rumbleThread = std::thread(&SteamController::RumbleLoop, this);
        return true;
    }

    if (IsLegacy2015()) {
        // 2015 controller: clear the digital mappings (kills the
        // keyboard/mouse emulation) and set both trackpads to NONE so the
        // firmware stops its own mouse emulation. No IMU to disable, and no
        // autonomous-haptic revival the way Ibex has.
        BuildLegacyCmd(buf, CMD_CLEAR_DIGITAL_MAPPINGS);
        if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
            printf("Failed to send CLEAR_DIGITAL_MAPPINGS (legacy).\n");
            return false;
        }

        // Settings payload: (reg, valLo, valHi) per setting. No terminator —
        // the length byte counts the settings that follow, exactly as the
        // hid-steam steam_write_settings builds it.
        const uint8_t settingsPayload[] = {
            LEGACY_SETTING_LEFT_TRACKPAD_MODE,  LEGACY_TRACKPAD_NONE, 0x00,
            LEGACY_SETTING_RIGHT_TRACKPAD_MODE, LEGACY_TRACKPAD_NONE, 0x00,
        };
        BuildLegacyCmd(buf, CMD_SET_SETTINGS, settingsPayload, sizeof(settingsPayload));
        if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
            printf("Failed to send SET_SETTINGS_VALUES (legacy).\n");
            return false;
        }

        if (!m_running.exchange(true))
            m_rumbleThread = std::thread(&SteamController::RumbleLoop, this);
        return true;
    }

    BuildCmd(buf, CMD_CLEAR_DIGITAL_MAPPINGS);
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        printf("Failed to send CLEAR_DIGITAL_MAPPINGS.\n");
        return false;
    }

    // Keep IMU disabled until a virtual output mode that needs it explicitly enables it.
    const uint8_t imuOff[] = { SETTING_IMU_MODE, 0x00, 0x00 };
    BuildCmd(buf, CMD_SET_SETTINGS, imuOff, sizeof(imuOff));
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        printf("Failed to disable IMU mode.\n");
        return false;
    }

    const uint8_t settingsPayload[] = {
        SETTING_LEFT_TRACKPAD_MODE,  0x00, 0x00,
        SETTING_RIGHT_TRACKPAD_MODE, 0x00, 0x00,
    };
    BuildCmd(buf, CMD_SET_SETTINGS, settingsPayload, sizeof(settingsPayload));
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        printf("Failed to send SET_SETTINGS_VALUES.\n");
        return false;
    }

    if (!m_running.exchange(true))
        m_rumbleThread = std::thread(&SteamController::RumbleLoop, this);

    return true;
}

bool SteamController::SendKeepalive(DWORD* error) {
    uint8_t buf[64];
    std::lock_guard<std::mutex> lock(m_writeMutex);
    if (error) *error = ERROR_SUCCESS;

    if (IsDeck()) {
        // The Deck needs no lizard keepalive — see DisableLizardMode.
        return true;
    }

    if (IsLegacy2015()) {
        // The 2015 firmware holds lizard-off until restored; there is no
        // autonomous revert, so the keepalive is just the same clear-mappings
        // command re-asserted for safety against a lost write.
        BuildLegacyCmd(buf, CMD_CLEAR_DIGITAL_MAPPINGS);
        if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
            if (error) *error = m_device.LastWriteError();
            return false;
        }
        return true;
    }

    BuildCmd(buf, CMD_CLEAR_DIGITAL_MAPPINGS);
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        if (error) *error = m_device.LastWriteError();
        return false;
    }

    const uint8_t settingsPayload[] = {
        SETTING_LEFT_TRACKPAD_MODE,  0x00, 0x00,
        SETTING_RIGHT_TRACKPAD_MODE, 0x00, 0x00,
    };
    BuildCmd(buf, CMD_SET_SETTINGS, settingsPayload, sizeof(settingsPayload));
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        if (error) *error = m_device.LastWriteError();
        return false;
    }
    return true;
}

bool SteamController::PowerOff() {
    // Rumble first: a motor left running when the pad drops off the link would
    // be latched on until it wakes again.
    SetRumble(0, 0);

    uint8_t buf[64];
    std::lock_guard<std::mutex> lock(m_writeMutex);
    if (IsDeck()) {
        // A Deck cannot be powered off by its own controller report; accept
        // the request as a no-op so the power-off flow completes cleanly.
        return true;
    }
    if (IsLegacy2015()) {
        // The 2015 firmware takes the turn-off command with no payload.
        BuildLegacyCmd(buf, CMD_TURN_OFF_CONTROLLER);
        return m_device.SendFeatureReport(buf, sizeof(buf));
    }

    static constexpr uint8_t kOff[] = { 'o', 'f', 'f', '!' };
    BuildCmd(buf, CMD_TURN_OFF_CONTROLLER, kOff, sizeof(kOff));
    return m_device.SendFeatureReport(buf, sizeof(buf));
}

void SteamController::EmergencyLizardRestore() noexcept {
    if (!m_device.IsOpen()) return;
    uint8_t buf[64];
    if (IsDeck()) {
        // The Deck has no lizard mode to restore.
        return;
    }
    if (IsLegacy2015()) {
        BuildLegacyCmd(buf, CMD_SET_DEFAULT_MAPPINGS);
        m_device.SendFeatureReport(buf, sizeof(buf));
        BuildLegacyCmd(buf, CMD_LOAD_DEFAULT_SETTINGS);
        m_device.SendFeatureReport(buf, sizeof(buf));
        return;
    }
    BuildCmd(buf, CMD_SET_DEFAULT_MAPPINGS);
    m_device.SendFeatureReport(buf, sizeof(buf));
    BuildCmd(buf, CMD_LOAD_DEFAULT_SETTINGS);
    m_device.SendFeatureReport(buf, sizeof(buf));
}

bool SteamController::EnableLizardMode() {
    StopRumbleThread();

    ClearTrackpadHaptics();
    SetRumble(0, 0);
    SetImuEnabled(false);

    // Restore both halves of lizard mode explicitly: default digital mappings
    // AND default settings. SET_DEFAULT_MAPPINGS alone leaves the trackpad
    // modes we overrode (raw mode) in place, so firmware mouse emulation
    // stayed dead until the firmware's own revert timeout reloaded defaults —
    // which is why the system took seconds to pick the controller back up.
    uint8_t buf[64];
    std::lock_guard<std::mutex> lock(m_writeMutex);

    if (IsDeck()) {
        // The Deck has no lizard mode to restore; there is nothing to do.
        return true;
    }

    if (IsLegacy2015()) {
        BuildLegacyCmd(buf, CMD_SET_DEFAULT_MAPPINGS);
        if (!m_device.SendFeatureReport(buf, sizeof(buf)))
            return false;
        BuildLegacyCmd(buf, CMD_LOAD_DEFAULT_SETTINGS);
        return m_device.SendFeatureReport(buf, sizeof(buf));
    }

    BuildCmd(buf, CMD_SET_DEFAULT_MAPPINGS);
    if (!m_device.SendFeatureReport(buf, sizeof(buf)))
        return false;

    BuildCmd(buf, CMD_LOAD_DEFAULT_SETTINGS);
    return m_device.SendFeatureReport(buf, sizeof(buf));
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

size_t SteamController::ReadReport(uint8_t* buffer, size_t size, uint32_t timeoutMs) {
    return m_device.ReadInputReport(buffer, size, timeoutMs);
}

// ---------------------------------------------------------------------------
// IMU
// ---------------------------------------------------------------------------

bool SteamController::SetImuEnabled(bool enabled) {
    if (IsDeck()) {
        // The Deck exposes its IMU through the sensors report and needs no
        // mode setting to produce raw gyro/accel; treat as a no-op success.
        return true;
    }
    if (IsLegacy2015()) {
        // The 2015 controller's IMU defaults off; only the DS4 gyro path asks
        // for it. Its mode is a bitmask (raw accel | raw gyro) in the same
        // settings channel, under setting key 0x30 (SETTING_IMU_MODE).
        const uint16_t value = enabled ? IMU_MODE_RAW_ACCEL_GYRO : IMU_MODE_OFF;
        const uint8_t payload[] = {
            SETTING_IMU_MODE,
            static_cast<uint8_t>(value & 0xFF),
            static_cast<uint8_t>((value >> 8) & 0xFF),
        };
        uint8_t buf[64];
        BuildLegacyCmd(buf, CMD_SET_SETTINGS, payload, sizeof(payload));
        std::lock_guard<std::mutex> lock(m_writeMutex);
        if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
            printf("Failed to %s IMU mode (legacy).\n", enabled ? "enable" : "disable");
            return false;
        }
        return true;
    }

    const uint16_t value = enabled ? IMU_MODE_RAW_ACCEL_GYRO : IMU_MODE_OFF;
    const uint8_t payload[] = {
        SETTING_IMU_MODE,
        static_cast<uint8_t>(value & 0xFF),
        static_cast<uint8_t>((value >> 8) & 0xFF),
    };
    uint8_t buf[64];
    BuildCmd(buf, CMD_SET_SETTINGS, payload, sizeof(payload));
    std::lock_guard<std::mutex> lock(m_writeMutex);
    if (!m_device.SendFeatureReport(buf, sizeof(buf))) {
        printf("Failed to %s IMU mode.\n", enabled ? "enable" : "disable");
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Rumble — enhanced haptic model
//
// Both XInput large/small motor channels map to the same physical layout on
// the Steam Controller as on real Xbox/DS4 hardware: large (low-freq) lives
// in the left grip, small (high-freq) in the right grip.  We cross-mix the
// two channels across both haptic actuators and add a short "attack boost" on
// rising edges to replicate the punch of ERM motors starting from rest.
// ---------------------------------------------------------------------------

void SteamController::SetRumble(uint8_t largeMotor, uint8_t smallMotor) {
    const double low  = MotorByteToUnit(largeMotor);
    const double high = MotorByteToUnit(smallMotor);

    const double leftDemand  = ClampUnit(low * 1.00 + high * 0.30);
    const double rightDemand = ClampUnit(low * 0.78 + high * 0.88);
    const uint16_t baseLeft  = UnitToHapticSpeed(leftDemand,  0x1200);
    const uint16_t baseRight = UnitToHapticSpeed(rightDemand, 0x1200);

    const auto now = std::chrono::steady_clock::now();
    RumbleFrame frame{};
    {
        std::lock_guard<std::mutex> lock(m_rumbleMutex);

        const int largeRise = m_hasRumbleState
            ? static_cast<int>(largeMotor) - static_cast<int>(m_lastLargeMotor) : largeMotor;
        const int smallRise = m_hasRumbleState
            ? static_cast<int>(smallMotor) - static_cast<int>(m_lastSmallMotor) : smallMotor;

        m_lastLargeMotor  = largeMotor;
        m_lastSmallMotor  = smallMotor;
        m_hasRumbleState  = true;
        m_rumbleBaseLeft  = baseLeft;
        m_rumbleBaseRight = baseRight;

        if (baseLeft == 0 && baseRight == 0) {
            m_rumbleBoostLeft  = 0;
            m_rumbleBoostRight = 0;
            m_rumbleBoostUntil = {};
        } else {
            const double largePunch = (largeRise > 0 ? largeRise : 0) / 255.0 * 0.55;
            const double smallPunch = (smallRise > 0 ? smallRise : 0) / 255.0 * 0.38;
            const double punch = largePunch > smallPunch ? largePunch : smallPunch;

            if (punch >= 0.08) {
                const double boostL = ClampUnit(leftDemand  + punch * 0.70 + low  * 0.08);
                const double boostR = ClampUnit(rightDemand + punch * 0.62 + high * 0.10);
                m_rumbleBoostLeft  = UnitToHapticSpeed(boostL, 0x2200);
                m_rumbleBoostRight = UnitToHapticSpeed(boostR, 0x2200);
                m_rumbleBoostUntil = now + std::chrono::milliseconds(55 + (largeMotor >= 180 ? 25 : 0));
            }
        }

        m_lastRumbleSent = now;
        frame = CurrentRumbleFrameLocked(now);
    }

    SendRumbleOutput(frame.left, frame.right);
}

SteamController::RumbleFrame SteamController::CurrentRumbleFrameLocked(
    std::chrono::steady_clock::time_point now) const
{
    RumbleFrame frame{m_rumbleBaseLeft, m_rumbleBaseRight};
    if (m_rumbleBoostUntil > now) {
        if (m_rumbleBoostLeft  > frame.left)  frame.left  = m_rumbleBoostLeft;
        if (m_rumbleBoostRight > frame.right) frame.right = m_rumbleBoostRight;
    }
    // A trigger click's buzz, merged the same way as the attack boost: the
    // higher of it and whatever the game is asking for wins, and the game's
    // level is what is left when the buzz ends.
    if (m_triggerClick[0].buzzUntil > now && kTriggerClickBuzzSpeed > frame.left)
        frame.left = kTriggerClickBuzzSpeed;
    if (m_triggerClick[1].buzzUntil > now && kTriggerClickBuzzSpeed > frame.right)
        frame.right = kTriggerClickBuzzSpeed;
    return frame;
}

void SteamController::QueueTriggerClick(bool left) {
    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(m_rumbleMutex);
        TriggerClick& c = m_triggerClick[left ? 0 : 1];
        if (now - c.lastAt < kTriggerClickMinGap)
            return;  // the last one is still playing — drop, don't queue
        c.lastAt    = now;
        c.pending   = true;
        c.buzzUntil = now + kTriggerClickBuzzDuration;
    }
    m_rumbleWake.notify_one();
}

// ---------------------------------------------------------------------------
// Trackpad haptics
// ---------------------------------------------------------------------------

// Minimum spacing between haptic sends to one trackpad LRA. The TICK/CLICK
// waveforms the firmware plays last tens of milliseconds and queue up if
// commands arrive faster — a drained backlog feels like a crunchy burst.
static constexpr auto kTrackpadHapticMinGap = std::chrono::milliseconds(50);

// Side byte on the haptic output reports. Each value fired on hardware with
// HapticTester and reported by where it was felt, rather than derived from the
// original controller's ordering:
//
//   0  left pad only
//   1  right pad only
//   2  BOTH pads
//   3  nothing at all
//
// The same for every command — a tick on side 2 buzzes both pads exactly as a
// click does — so this indexes the actuator and is not a per-command quirk or
// a bitmask.
//
// Left was 2 until this was measured, which asked for both actuators every
// time, so every left-pad haptic also buzzed the right one. The value came
// from reading this as "the 1-based form of the original controller's
// 0 = right / 1 = left". The reversal was real but it is not a shift: this
// firmware is 0 = left / 1 = right. That put right on 1 by luck and left on
// the both-pads value, and a two-thumb test confirming the right pad would
// never have isolated it.
static constexpr uint8_t HAPTIC_SIDE_LEFT  = 0x00;
static constexpr uint8_t HAPTIC_SIDE_RIGHT = 0x01;

void SteamController::PulseTrackpadHaptic(bool left, bool strongClick) {
    const uint8_t side    = left ? HAPTIC_SIDE_LEFT : HAPTIC_SIDE_RIGHT;
    const uint8_t command = strongClick ? HAPTIC_COMMAND_CLICK : HAPTIC_COMMAND_TICK;
    // Clicks always send — they're the priority event — but they still stamp
    // the send time so a movement tick can't pile on right after.
    auto& last = left ? m_lastTrackpadHapticLeft : m_lastTrackpadHapticRight;
    last = std::chrono::steady_clock::now();
    SendTrackpadCommandOutput(side, command, 0);
}

bool SteamController::TickTrackpadMovement(bool left) {
    const auto now  = std::chrono::steady_clock::now();
    auto&      last = left ? m_lastTrackpadHapticLeft : m_lastTrackpadHapticRight;
    if (now - last < kTrackpadHapticMinGap)
        return false;  // previous waveform likely still playing — drop, don't queue
    last = now;
    const uint8_t side = left ? HAPTIC_SIDE_LEFT : HAPTIC_SIDE_RIGHT;
    return SendTrackpadCommandOutput(side, HAPTIC_COMMAND_TICK, 0);
}

void SteamController::ClearTrackpadHaptics() {
    // Pulse/command reports are one-shots — no persistent state to cancel.
    // Kept as a lifecycle hook for clean teardown.
}

// ---------------------------------------------------------------------------
// Low-level output
// ---------------------------------------------------------------------------

bool SteamController::SendRumbleOutput(uint16_t leftSpeed, uint16_t rightSpeed) {
    if (!m_device.IsOpen()) return false;

    // The 2015 controller's haptics use a different command channel than the
    // 2026 model. ViGEm rumble is still delivered there, but through the legacy
    // haptic feature-report, which is not wired up yet — reported true so a
    // missing implementation does not read as a device fault in the log. The
    // Steam Deck's haptics are likewise left unmapped for now.
    if (IsLegacy2015() || IsDeck()) return true;

    uint8_t buf[10] = {};
    buf[0] = OUT_HAPTIC_RUMBLE;
    buf[1] = 0x00;
    WriteU16LE(buf + 2, 0x0000);   // intensity (unused field)
    WriteU16LE(buf + 4, leftSpeed);
    buf[6] = 0x00;                 // left gain
    WriteU16LE(buf + 7, rightSpeed);
    buf[9] = 0x00;                 // right gain

    std::lock_guard<std::mutex> lock(m_writeMutex);
    return m_device.WriteOutputReport(buf, sizeof(buf));
}

bool SteamController::SendTrackpadPulseOutput(uint8_t side, uint16_t onUs, uint16_t offUs,
                                               uint16_t repeatCount, int16_t gainDb) {
    if (!m_device.IsOpen()) return false;
    if (IsLegacy2015() || IsDeck()) return true;

    uint8_t buf[10] = {};
    buf[0] = OUT_HAPTIC_PULSE;
    buf[1] = side;
    WriteU16LE(buf + 2, onUs);
    WriteU16LE(buf + 4, offUs);
    WriteU16LE(buf + 6, repeatCount);
    WriteU16LE(buf + 8, static_cast<uint16_t>(gainDb));

    std::lock_guard<std::mutex> lock(m_writeMutex);
    return m_device.WriteOutputReport(buf, sizeof(buf));
}

bool SteamController::SendTrackpadCommandOutput(uint8_t side, uint8_t command, int8_t gainDb) {
    if (!m_device.IsOpen()) return false;
    if (IsLegacy2015() || IsDeck()) return true;

    uint8_t buf[4] = {};
    buf[0] = OUT_HAPTIC_COMMAND;
    buf[1] = side;
    buf[2] = command;
    buf[3] = static_cast<uint8_t>(gainDb);

    std::lock_guard<std::mutex> lock(m_writeMutex);
    return m_device.WriteOutputReport(buf, sizeof(buf));
}

// ---------------------------------------------------------------------------
// Rumble loop — re-drives the haptic actuators while rumble is active.
// The Steam Controller uses LRA actuators that need continuous output to
// sustain vibration, unlike traditional ERM motors that spin freely once set.
// ---------------------------------------------------------------------------

void SteamController::RumbleLoop() {
    constexpr auto kPeriod = std::chrono::milliseconds(40);
    // Whether the last thing sent was non-zero. The actuators play on until told
    // otherwise, and a trigger click's buzz can end with nothing else driving
    // them — so the loop has to be the one to send the zero, once, when the
    // frame goes quiet.
    bool driving = false;

    while (m_running.load()) {
        RumbleFrame frame{};
        bool clickLeft = false, clickRight = false;
        {
            std::unique_lock<std::mutex> lock(m_rumbleMutex);
            // Normally one period. Sooner for a click that has just been
            // queued, and sooner again for the moment a click's buzz is due to
            // stop — otherwise it would run on for up to a whole period past its
            // 60 ms and feel like a smear rather than a click.
            const auto now0 = std::chrono::steady_clock::now();
            auto wakeAt = now0 + kPeriod;
            for (const TriggerClick& c : m_triggerClick)
                if (c.buzzUntil > now0 && c.buzzUntil < wakeAt) wakeAt = c.buzzUntil;
            m_rumbleWake.wait_until(lock, wakeAt, [this] {
                return !m_running.load()
                    || m_triggerClick[0].pending || m_triggerClick[1].pending;
            });
            if (!m_running.load()) break;

            clickLeft  = m_triggerClick[0].pending;
            clickRight = m_triggerClick[1].pending;
            m_triggerClick[0].pending = false;
            m_triggerClick[1].pending = false;
            frame = CurrentRumbleFrameLocked(std::chrono::steady_clock::now());
        }

        // The pad half of a click goes out before the buzz so the sharper of
        // the two leads. Off the read loop, which is the point of queuing it.
        if (clickLeft)  SendTrackpadCommandOutput(HAPTIC_SIDE_LEFT,  HAPTIC_COMMAND_CLICK, 0);
        if (clickRight) SendTrackpadCommandOutput(HAPTIC_SIDE_RIGHT, HAPTIC_COMMAND_CLICK, 0);

        if (frame.left || frame.right) {
            SendRumbleOutput(frame.left, frame.right);
            driving = true;
        } else if (driving) {
            SendRumbleOutput(0, 0);
            driving = false;
        }
    }
}
