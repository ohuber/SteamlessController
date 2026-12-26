#include "VirtualController.h"
#include "StickConfig.h"
#include "ViGEmBusInfo.h"
#include "steam/SteamController.h"
#include <ViGEm/Client.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include <utility>

static_assert(sizeof(DS4_REPORT_EX) == 63, "DS4_REPORT_EX must be 63 bytes");

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static VOID CALLBACK X360Notification(
    PVIGEM_CLIENT,
    PVIGEM_TARGET,
    UCHAR largeMotor,
    UCHAR smallMotor,
    UCHAR /*ledNumber*/,
    LPVOID userData)
{
    if (userData)
        static_cast<VirtualController*>(userData)->OnRumble(largeMotor, smallMotor);
}

// Keys and mouse buttons are delivered by ControllerManager via SendInput, not
// through the virtual pad, so they fall through as "no gamepad input".
static void ApplyBackActionX360(const BackButtonBinding& binding, XUSB_REPORT& r) {
    switch (binding.AsAction()) {
    case BackButtonAction::A:         r.wButtons |= XUSB_GAMEPAD_A;              break;
    case BackButtonAction::B:         r.wButtons |= XUSB_GAMEPAD_B;              break;
    case BackButtonAction::X:         r.wButtons |= XUSB_GAMEPAD_X;              break;
    case BackButtonAction::Y:         r.wButtons |= XUSB_GAMEPAD_Y;              break;
    case BackButtonAction::LB:        r.wButtons |= XUSB_GAMEPAD_LEFT_SHOULDER;  break;
    case BackButtonAction::RB:        r.wButtons |= XUSB_GAMEPAD_RIGHT_SHOULDER; break;
    case BackButtonAction::LT:        r.bLeftTrigger  = 255;                     break;
    case BackButtonAction::RT:        r.bRightTrigger = 255;                     break;
    case BackButtonAction::DPadUp:    r.wButtons |= XUSB_GAMEPAD_DPAD_UP;        break;
    case BackButtonAction::DPadDown:  r.wButtons |= XUSB_GAMEPAD_DPAD_DOWN;      break;
    case BackButtonAction::DPadLeft:  r.wButtons |= XUSB_GAMEPAD_DPAD_LEFT;      break;
    case BackButtonAction::DPadRight: r.wButtons |= XUSB_GAMEPAD_DPAD_RIGHT;     break;
    case BackButtonAction::Menu:      r.wButtons |= XUSB_GAMEPAD_START;          break;
    case BackButtonAction::View:      r.wButtons |= XUSB_GAMEPAD_BACK;           break;
    case BackButtonAction::L3:        r.wButtons |= XUSB_GAMEPAD_LEFT_THUMB;     break;
    case BackButtonAction::R3:        r.wButtons |= XUSB_GAMEPAD_RIGHT_THUMB;    break;
    case BackButtonAction::Guide:     r.wButtons |= XUSB_GAMEPAD_GUIDE;          break;
    case BackButtonAction::None:
    case BackButtonAction::LeftMouseButton:
    case BackButtonAction::RightMouseButton:
    case BackButtonAction::TouchKeyboard:
    case BackButtonAction::TouchpadClick:  // an Xbox pad has no touchpad
    default: break;
    }
}

// The DS4 counterpart, used for the legacy controller's grip levers and the
// 2026 controller's back buttons alike.
static void ApplyBackActionDS4(const BackButtonBinding& binding, DS4_REPORT_EX& ex) {
    auto& r = ex.Report;
    switch (binding.AsAction()) {
    case BackButtonAction::A:         r.wButtons |= DS4_BUTTON_CROSS;          break;
    case BackButtonAction::B:         r.wButtons |= DS4_BUTTON_CIRCLE;         break;
    case BackButtonAction::X:         r.wButtons |= DS4_BUTTON_SQUARE;         break;
    case BackButtonAction::Y:         r.wButtons |= DS4_BUTTON_TRIANGLE;       break;
    case BackButtonAction::LB:        r.wButtons |= DS4_BUTTON_SHOULDER_LEFT;  break;
    case BackButtonAction::RB:        r.wButtons |= DS4_BUTTON_SHOULDER_RIGHT; break;
    case BackButtonAction::LT:        r.bTriggerL = 255;                       break;
    case BackButtonAction::RT:        r.bTriggerR = 255;                       break;
    case BackButtonAction::DPadUp:    r.wButtons |= DS4_BUTTON_DPAD_NORTH;     break;
    case BackButtonAction::DPadDown:  r.wButtons |= DS4_BUTTON_DPAD_SOUTH;     break;
    case BackButtonAction::DPadLeft:  r.wButtons |= DS4_BUTTON_DPAD_WEST;      break;
    case BackButtonAction::DPadRight: r.wButtons |= DS4_BUTTON_DPAD_EAST;      break;
    case BackButtonAction::Menu:      r.wButtons |= DS4_BUTTON_OPTIONS;        break;
    case BackButtonAction::View:      r.wButtons |= DS4_BUTTON_SHARE;          break;
    case BackButtonAction::L3:        r.wButtons |= DS4_BUTTON_THUMB_LEFT;     break;
    case BackButtonAction::R3:        r.wButtons |= DS4_BUTTON_THUMB_RIGHT;    break;
    case BackButtonAction::Guide:     r.bSpecial |= DS4_SPECIAL_BUTTON_PS;     break;
    case BackButtonAction::TouchpadClick: r.bSpecial |= DS4_SPECIAL_BUTTON_TOUCHPAD; break;
    case BackButtonAction::None:
    default: break;
    }
}

// ---------------------------------------------------------------------------
// Report translation — STATE → XUSB_REPORT
// ---------------------------------------------------------------------------

// One stick's X and Y from the state report, through the deadzone. Both
// platforms read their sticks here, so they cannot disagree about what rest is.
static StickPos ReadStick(const uint8_t* xy, const StickSettings& settings) {
    int16_t x, y;
    memcpy(&x, xy,     2);
    memcpy(&y, xy + 2, 2);
    return ApplyStick(x, y, settings);
}

static XUSB_REPORT TranslateX360(const uint8_t* buf, size_t n,
                                 const ControllerProfile& profile) {
    XUSB_REPORT r{};
    if (n < 18) return r;

    const uint8_t b0 = buf[2];
    const uint8_t b1 = buf[3];
    const uint8_t b2 = buf[4];

    // Face buttons, bumpers, d-pad, stick clicks and system buttons are
    // remappable now: each defaults to its own output, and ApplyBackActionX360
    // does nothing for a key/mouse binding (those go out through SendInput in
    // ControllerManager). So applying the binding instead of the hardwired bit
    // is a drop-in: the default reproduces the old behaviour, a gamepad
    // remap moves the output, and a key/mouse binding simply does not reach
    // the pad.
    if (b0 & SteamController::BTN_A) ApplyBackActionX360(profile.buttons.a, r);
    if (b0 & SteamController::BTN_B) ApplyBackActionX360(profile.buttons.b, r);
    if (b0 & SteamController::BTN_X) ApplyBackActionX360(profile.buttons.x, r);
    if (b0 & SteamController::BTN_Y) ApplyBackActionX360(profile.buttons.y, r);

    if (b2 & SteamController::BTN_LB) ApplyBackActionX360(profile.buttons.lb, r);
    if (b1 & SteamController::BTN_RB) ApplyBackActionX360(profile.buttons.rb, r);

    if (b0 & SteamController::BTN_MENU) ApplyBackActionX360(profile.buttons.menu, r);
    if (b1 & SteamController::BTN_VIEW) ApplyBackActionX360(profile.buttons.view, r);

    if (b1 & SteamController::BTN_LS) ApplyBackActionX360(profile.buttons.l3, r);
    if (b0 & SteamController::BTN_RS) ApplyBackActionX360(profile.buttons.r3, r);

    if (b2 & SteamController::BTN_STEAM) ApplyBackActionX360(profile.buttons.guide, r);

    if (b1 & SteamController::BTN_DPAD_UP) ApplyBackActionX360(profile.buttons.dup, r);
    if (b1 & SteamController::BTN_DPAD_DN) ApplyBackActionX360(profile.buttons.ddn, r);
    if (b1 & SteamController::BTN_DPAD_LT) ApplyBackActionX360(profile.buttons.dlt, r);
    if (b1 & SteamController::BTN_DPAD_RT) ApplyBackActionX360(profile.buttons.drt, r);

    int16_t ltRaw, rtRaw;
    memcpy(&ltRaw, buf + 6, 2);
    memcpy(&rtRaw, buf + 8, 2);
    r.bLeftTrigger  = static_cast<uint8_t>(std::clamp<int>(ltRaw >> 7, 0, 255));
    r.bRightTrigger = static_cast<uint8_t>(std::clamp<int>(rtRaw >> 7, 0, 255));

    const StickPos ls = ReadStick(buf + 10, profile.leftStick);
    const StickPos rs = ReadStick(buf + 14, profile.rightStick);
    r.sThumbLX = ls.x;
    r.sThumbLY = ls.y;
    r.sThumbRX = rs.x;
    r.sThumbRY = rs.y;

    return r;
}

// ---------------------------------------------------------------------------
// Report translation — legacy 2015 STATE → XUSB_REPORT
//
// The 2015 controller is a different animal: one analog stick, two trackpads
// (the left one doubles as the d-pad, the right one is a big pointer pad) and
// two grip levers. Its 64-byte report is translated here so it presents as an
// ordinary Xbox pad:
//   - face buttons / bumpers map straight across
//   - the small left pad's d-pad bits become the X360 d-pad
//   - the analog stick is the left stick; the right (large) pad becomes the
//     right stick so twin-stick games work out of the box (Steam's own default)
//   - triggers are 8-bit analog at offsets 11/12
//   - the two grip levers reach the back-button bindings (L4 / R4)
//   - stick click = L3, right pad click = R3
// ---------------------------------------------------------------------------

static XUSB_REPORT TranslateLegacyX360(const uint8_t* buf, size_t n,
                                       const ControllerProfile& profile) {
    XUSB_REPORT r{};
    if (n < 23) return r;

    const uint8_t b8  = buf[8];
    const uint8_t b9  = buf[9];
    const uint8_t b10 = buf[10];

    if (b8 & SteamController::L_A) ApplyBackActionX360(profile.buttons.a, r);
    if (b8 & SteamController::L_B) ApplyBackActionX360(profile.buttons.b, r);
    if (b8 & SteamController::L_X) ApplyBackActionX360(profile.buttons.x, r);
    if (b8 & SteamController::L_Y) ApplyBackActionX360(profile.buttons.y, r);

    if (b8 & SteamController::L_LB) ApplyBackActionX360(profile.buttons.lb, r);
    if (b8 & SteamController::L_RB) ApplyBackActionX360(profile.buttons.rb, r);

    if (b9 & SteamController::L_MENU)  ApplyBackActionX360(profile.buttons.menu, r);
    if (b9 & SteamController::L_VIEW)  ApplyBackActionX360(profile.buttons.view, r);
    if (b9 & SteamController::L_STEAM) ApplyBackActionX360(profile.buttons.guide, r);

    if (b9 & SteamController::L_DPAD_UP)  ApplyBackActionX360(profile.buttons.dup, r);
    if (b9 & SteamController::L_DPAD_DN)  ApplyBackActionX360(profile.buttons.ddn, r);
    if (b9 & SteamController::L_DPAD_LT)  ApplyBackActionX360(profile.buttons.dlt, r);
    if (b9 & SteamController::L_DPAD_RT)  ApplyBackActionX360(profile.buttons.drt, r);

    // 8-bit analog triggers.
    r.bLeftTrigger  = buf[SteamController::L_OFF_TRIG_L];
    r.bRightTrigger = buf[SteamController::L_OFF_TRIG_R];

    // The left pad and the analog stick share one axis pair. While the left pad
    // is touched, the pair is the pad; otherwise it is the stick.
    const bool lpadTouched = (b10 & SteamController::L_PAD_L_TOUCH) != 0;
    int16_t lx = 0, ly = 0;
    memcpy(&lx, buf + SteamController::L_OFF_PAD_X, 2);
    memcpy(&ly, buf + SteamController::L_OFF_PAD_Y, 2);

    const StickPos ls = lpadTouched
        ? StickPos{ 0, 0 }
        : ApplyStick(lx, ly, profile.leftStick);
    r.sThumbLX = ls.x;
    r.sThumbLY = ls.y;

    // The right (large) pad becomes the right stick. Its Y axis is inverted
    // relative to the X360 convention (up is negative in the report).
    int16_t rx = 0, ry = 0;
    memcpy(&rx, buf + SteamController::L_OFF_RPAD_X, 2);
    memcpy(&ry, buf + SteamController::L_OFF_RPAD_Y, 2);
    const StickPos rs = ApplyStick(rx, static_cast<int16_t>(-ry), profile.rightStick);
    r.sThumbRX = rs.x;
    r.sThumbRY = rs.y;

    // The analog stick click is L3 (there is no separate stick-click binding).
    if (b10 & SteamController::L_STICK_CLICK)
        ApplyBackActionX360(profile.buttons.l3, r);
    // Pressing a trackpad follows that pad's click binding — the right pad
    // defaults to a left mouse click — rather than a hardwired stick click.
    // Key/mouse bindings are ignored here (ApplyBackActionX360 only maps
    // gamepad actions) and are sent on the edge from the read loop instead.
    if (b10 & SteamController::L_PAD_R_CLICK)
        ApplyBackActionX360(profile.rightPad.EffectiveClick(), r);
    if (b10 & SteamController::L_PAD_L_CLICK)
        ApplyBackActionX360(profile.leftPad.EffectiveClick(), r);

    return r;
}

// ---------------------------------------------------------------------------
// Report translation — STATE → DS4_REPORT_EX (with gyro, touchpad, battery)
// ---------------------------------------------------------------------------

static uint8_t s16ToU8(int16_t v) {
    return static_cast<uint8_t>((static_cast<int32_t>(v) + 32768) >> 8);
}

static int16_t NegI16(int16_t v) {
    return static_cast<int16_t>((v == -32768) ? 32767 : -v);
}

// Pack two 12-bit XY values into the 3-byte DS4 touch data encoding.
static void PackDs4Touch(uint8_t data[3], int x, int y) {
    data[0] = static_cast<uint8_t>(x & 0xFF);
    data[1] = static_cast<uint8_t>(((x >> 8) & 0x0F) | ((y & 0x0F) << 4));
    data[2] = static_cast<uint8_t>((y >> 4) & 0xFF);
}

// Map a signed 16-bit SC pad axis to a DS4 touch coordinate (0..maxValue).
static int NormalizePadAxis(int16_t raw, int maxValue, bool invert) {
    int v = raw;
    if (invert) v = (v == -32768) ? 32767 : -v;
    const int normalized = static_cast<int>(
        (static_cast<int64_t>(v) + 32768) * maxValue / 65535);
    return std::clamp(normalized, 0, maxValue);
}

// Extract large/small motor from a DS4 output report buffer.
static bool ParseDs4OutputRumble(const DS4_OUTPUT_BUFFER& output,
                                  uint8_t& largeMotor, uint8_t& smallMotor) {
    const uint8_t* b = output.Buffer;
    if (b[0] == 0x05) { smallMotor = b[3]; largeMotor = b[4]; return true; }
    if (b[0] == 0x11) { smallMotor = b[6]; largeMotor = b[7]; return true; }
    return false;
}

// Set the D-pad HAT bits (lower 4 bits of wButtons) on the EX report.
// DS4_SET_DPAD macro is not usable here because it expects PDS4_REPORT (the simple struct).
static void SetDs4DPad(USHORT& wButtons, DS4_DPAD_DIRECTIONS dir) {
    wButtons = (wButtons & ~static_cast<USHORT>(0xF)) | static_cast<USHORT>(dir);
}

// The legacy report, into a DS4 report. Kept minimal: face buttons, bumpers,
// triggers, d-pad, sticks and stick clicks. The trackpads in DS4 mode
// are handled by the caller the same way the 2026 path handles its pads.
static void TranslateLegacyDS4(const uint8_t* buf, size_t n,
                               const ControllerProfile& profile, DS4_REPORT_EX& ex) {
    auto& r = ex.Report;
    if (n < 23) return;

    const uint8_t b8  = buf[8];
    const uint8_t b9  = buf[9];
    const uint8_t b10 = buf[10];

    if (b8 & SteamController::L_A) ApplyBackActionDS4(profile.buttons.a, ex);
    if (b8 & SteamController::L_B) ApplyBackActionDS4(profile.buttons.b, ex);
    if (b8 & SteamController::L_X) ApplyBackActionDS4(profile.buttons.x, ex);
    if (b8 & SteamController::L_Y) ApplyBackActionDS4(profile.buttons.y, ex);
    if (b8 & SteamController::L_LB) ApplyBackActionDS4(profile.buttons.lb, ex);
    if (b8 & SteamController::L_RB) ApplyBackActionDS4(profile.buttons.rb, ex);
    if (b9 & SteamController::L_MENU)  ApplyBackActionDS4(profile.buttons.menu, ex);
    if (b9 & SteamController::L_VIEW)  ApplyBackActionDS4(profile.buttons.view, ex);
    if (b9 & SteamController::L_STEAM) ApplyBackActionDS4(profile.buttons.guide, ex);

    r.bTriggerL = buf[SteamController::L_OFF_TRIG_L];
    r.bTriggerR = buf[SteamController::L_OFF_TRIG_R];
    if (r.bTriggerL > 0) r.wButtons |= DS4_BUTTON_TRIGGER_LEFT;
    if (r.bTriggerR > 0) r.wButtons |= DS4_BUTTON_TRIGGER_RIGHT;

    const bool lpadTouched = (b10 & SteamController::L_PAD_L_TOUCH) != 0;
    int16_t lx = 0, ly = 0;
    memcpy(&lx, buf + SteamController::L_OFF_PAD_X, 2);
    memcpy(&ly, buf + SteamController::L_OFF_PAD_Y, 2);
    const StickPos ls = lpadTouched
        ? StickPos{ 0, 0 }
        : ApplyStick(lx, ly, profile.leftStick);
    r.bThumbLX = s16ToU8(ls.x);
    r.bThumbLY = s16ToU8(NegI16(ls.y));

    int16_t rx = 0, ry = 0;
    memcpy(&rx, buf + SteamController::L_OFF_RPAD_X, 2);
    memcpy(&ry, buf + SteamController::L_OFF_RPAD_Y, 2);
    const StickPos rs = ApplyStick(rx, static_cast<int16_t>(-ry), profile.rightStick);
    r.bThumbRX = s16ToU8(rs.x);
    r.bThumbRY = s16ToU8(NegI16(rs.y));

    bool dUp = (b9 & SteamController::L_DPAD_UP) != 0;
    bool dDn = (b9 & SteamController::L_DPAD_DN) != 0;
    bool dLt = (b9 & SteamController::L_DPAD_LT) != 0;
    bool dRt = (b9 & SteamController::L_DPAD_RT) != 0;
    if (b10 & SteamController::L_STICK_CLICK) ApplyBackActionDS4(profile.buttons.l3, ex);
    // Pad presses follow the pads' click bindings, not a hardwired stick click.
    if (b10 & SteamController::L_PAD_R_CLICK) ApplyBackActionDS4(profile.rightPad.EffectiveClick(), ex);
    if (b10 & SteamController::L_PAD_L_CLICK) ApplyBackActionDS4(profile.leftPad.EffectiveClick(), ex);

    DS4_DPAD_DIRECTIONS hat = DS4_BUTTON_DPAD_NONE;
    if      (dUp && dRt) hat = DS4_BUTTON_DPAD_NORTHEAST;
    else if (dUp && dLt) hat = DS4_BUTTON_DPAD_NORTHWEST;
    else if (dDn && dRt) hat = DS4_BUTTON_DPAD_SOUTHEAST;
    else if (dDn && dLt) hat = DS4_BUTTON_DPAD_SOUTHWEST;
    else if (dUp)        hat = DS4_BUTTON_DPAD_NORTH;
    else if (dRt)        hat = DS4_BUTTON_DPAD_EAST;
    else if (dDn)        hat = DS4_BUTTON_DPAD_SOUTH;
    else if (dLt)        hat = DS4_BUTTON_DPAD_WEST;
    SetDs4DPad(r.wButtons, hat);
}

// ---------------------------------------------------------------------------
// Report translation — Steam Deck built-in controller → XUSB_REPORT
//
// The Deck reuses the 2015 button bytes (offsets 8/9/10) but reports message
// type 0x09 and puts its axes elsewhere: 16-bit triggers at 44/46, two 16-bit
// sticks at 48..55, and the two trackpads at 16..23 gated by the touch bits.
// It has a d-pad, four back buttons (L4/L5/R4/R5) and two stick clicks, so it
// maps across to X360 almost one-to-one. Pad presses follow the pads' click
// bindings (the right one defaults to a left mouse click) — the key/mouse side
// of those bindings is dispatched from the read loop like the other paths.
// ---------------------------------------------------------------------------

static XUSB_REPORT TranslateDeckX360(const uint8_t* buf, size_t n,
                                     const ControllerProfile& profile) {
    XUSB_REPORT r{};
    if (n < 56) return r;

    const uint8_t b8  = buf[8];
    const uint8_t b9  = buf[9];
    const uint8_t b10 = buf[10];
    const uint8_t b13 = n > 13 ? buf[13] : 0;

    if (b8 & SteamController::L_A) ApplyBackActionX360(profile.buttons.a, r);
    if (b8 & SteamController::L_B) ApplyBackActionX360(profile.buttons.b, r);
    if (b8 & SteamController::L_X) ApplyBackActionX360(profile.buttons.x, r);
    if (b8 & SteamController::L_Y) ApplyBackActionX360(profile.buttons.y, r);
    if (b8 & SteamController::L_LB) ApplyBackActionX360(profile.buttons.lb, r);
    if (b8 & SteamController::L_RB) ApplyBackActionX360(profile.buttons.rb, r);
    if (b9 & SteamController::L_MENU)  ApplyBackActionX360(profile.buttons.menu, r);
    if (b9 & SteamController::L_VIEW)  ApplyBackActionX360(profile.buttons.view, r);
    if (b9 & SteamController::L_STEAM) ApplyBackActionX360(profile.buttons.guide, r);

    if (b9 & SteamController::L_DPAD_UP)  ApplyBackActionX360(profile.buttons.dup, r);
    if (b9 & SteamController::L_DPAD_DN)  ApplyBackActionX360(profile.buttons.ddn, r);
    if (b9 & SteamController::L_DPAD_LT)  ApplyBackActionX360(profile.buttons.dlt, r);
    if (b9 & SteamController::L_DPAD_RT)  ApplyBackActionX360(profile.buttons.drt, r);

    // Stick clicks: L3 = buf[10] bit 6, R3 = buf[11] bit 2.
    if (b10 & SteamController::DECK_STICK_L_CLICK)
        ApplyBackActionX360(profile.buttons.l3, r);
    if (n > 11 && (buf[11] & SteamController::DECK_STICK_R_CLICK))
        ApplyBackActionX360(profile.buttons.r3, r);

    // Four back buttons: L5 = buf[9] bit 7, R5 = buf[10] bit 0, L4/R4 = buf[13].
    if (b9 & SteamController::DECK_GRIP_L5)  ApplyBackActionX360(profile.back.l5, r);
    if (b10 & SteamController::DECK_GRIP_R5) ApplyBackActionX360(profile.back.r5, r);
    if (b13 & SteamController::DECK_GRIP_L4) ApplyBackActionX360(profile.back.l4, r);
    if (b13 & SteamController::DECK_GRIP_R4) ApplyBackActionX360(profile.back.r4, r);

    // Trackpad presses follow the pads' click bindings.
    if (b10 & SteamController::DECK_PAD_L_CLICK) ApplyBackActionX360(profile.leftPad.EffectiveClick(), r);
    if (b10 & SteamController::DECK_PAD_R_CLICK) ApplyBackActionX360(profile.rightPad.EffectiveClick(), r);

    // 16-bit analog triggers, scaled into X360's 0..255.
    uint16_t lt = 0, rt = 0;
    memcpy(&lt, buf + SteamController::DECK_OFF_TRIG_L, 2);
    memcpy(&rt, buf + SteamController::DECK_OFF_TRIG_R, 2);
    r.bLeftTrigger  = static_cast<uint8_t>(lt >> 8);
    r.bRightTrigger = static_cast<uint8_t>(rt >> 8);

    const StickPos ls = ReadStick(buf + SteamController::DECK_OFF_LSTICK_X, profile.leftStick);
    const StickPos rs = ReadStick(buf + SteamController::DECK_OFF_RSTICK_X, profile.rightStick);
    r.sThumbLX = ls.x;
    r.sThumbLY = ls.y;
    r.sThumbRX = rs.x;
    r.sThumbRY = rs.y;

    return r;
}

// The Deck report, into a DS4 report. Mirrors TranslateLegacyDS4 but with the
// Deck's axis layout and the Deck's own trackpad/back-button bits.
static void TranslateDeckDS4(const uint8_t* buf, size_t n,
                             const ControllerProfile& profile, DS4_REPORT_EX& ex) {
    auto& r = ex.Report;
    if (n < 56) return;

    const uint8_t b8  = buf[8];
    const uint8_t b9  = buf[9];
    const uint8_t b10 = buf[10];
    const uint8_t b13 = n > 13 ? buf[13] : 0;

    if (b8 & SteamController::L_A) ApplyBackActionDS4(profile.buttons.a, ex);
    if (b8 & SteamController::L_B) ApplyBackActionDS4(profile.buttons.b, ex);
    if (b8 & SteamController::L_X) ApplyBackActionDS4(profile.buttons.x, ex);
    if (b8 & SteamController::L_Y) ApplyBackActionDS4(profile.buttons.y, ex);
    if (b8 & SteamController::L_LB) ApplyBackActionDS4(profile.buttons.lb, ex);
    if (b8 & SteamController::L_RB) ApplyBackActionDS4(profile.buttons.rb, ex);
    if (b9 & SteamController::L_MENU)  ApplyBackActionDS4(profile.buttons.menu, ex);
    if (b9 & SteamController::L_VIEW)  ApplyBackActionDS4(profile.buttons.view, ex);
    if (b9 & SteamController::L_STEAM) ApplyBackActionDS4(profile.buttons.guide, ex);

    uint16_t lt = 0, rt = 0;
    memcpy(&lt, buf + SteamController::DECK_OFF_TRIG_L, 2);
    memcpy(&rt, buf + SteamController::DECK_OFF_TRIG_R, 2);
    r.bTriggerL = static_cast<uint8_t>(lt >> 8);
    r.bTriggerR = static_cast<uint8_t>(rt >> 8);
    if (r.bTriggerL > 0) r.wButtons |= DS4_BUTTON_TRIGGER_LEFT;
    if (r.bTriggerR > 0) r.wButtons |= DS4_BUTTON_TRIGGER_RIGHT;

    const StickPos ls = ReadStick(buf + SteamController::DECK_OFF_LSTICK_X, profile.leftStick);
    const StickPos rs = ReadStick(buf + SteamController::DECK_OFF_RSTICK_X, profile.rightStick);
    r.bThumbLX = s16ToU8(ls.x);
    r.bThumbLY = s16ToU8(NegI16(ls.y));
    r.bThumbRX = s16ToU8(rs.x);
    r.bThumbRY = s16ToU8(NegI16(rs.y));

    bool dUp = (b9 & SteamController::L_DPAD_UP) != 0;
    bool dDn = (b9 & SteamController::L_DPAD_DN) != 0;
    bool dLt = (b9 & SteamController::L_DPAD_LT) != 0;
    bool dRt = (b9 & SteamController::L_DPAD_RT) != 0;
    if (b10 & SteamController::DECK_STICK_L_CLICK) ApplyBackActionDS4(profile.buttons.l3, ex);
    if (n > 11 && (buf[11] & SteamController::DECK_STICK_R_CLICK)) ApplyBackActionDS4(profile.buttons.r3, ex);
    if (b9 & SteamController::DECK_GRIP_L5)  ApplyBackActionDS4(profile.back.l5, ex);
    if (b10 & SteamController::DECK_GRIP_R5) ApplyBackActionDS4(profile.back.r5, ex);
    if (b13 & SteamController::DECK_GRIP_L4) ApplyBackActionDS4(profile.back.l4, ex);
    if (b13 & SteamController::DECK_GRIP_R4) ApplyBackActionDS4(profile.back.r4, ex);
    if (b10 & SteamController::DECK_PAD_L_CLICK) ApplyBackActionDS4(profile.leftPad.EffectiveClick(), ex);
    if (b10 & SteamController::DECK_PAD_R_CLICK) ApplyBackActionDS4(profile.rightPad.EffectiveClick(), ex);

    DS4_DPAD_DIRECTIONS hat = DS4_BUTTON_DPAD_NONE;
    if      (dUp && dRt) hat = DS4_BUTTON_DPAD_NORTHEAST;
    else if (dUp && dLt) hat = DS4_BUTTON_DPAD_NORTHWEST;
    else if (dDn && dRt) hat = DS4_BUTTON_DPAD_SOUTHEAST;
    else if (dDn && dLt) hat = DS4_BUTTON_DPAD_SOUTHWEST;
    else if (dUp)        hat = DS4_BUTTON_DPAD_NORTH;
    else if (dRt)        hat = DS4_BUTTON_DPAD_EAST;
    else if (dDn)        hat = DS4_BUTTON_DPAD_SOUTH;
    else if (dLt)        hat = DS4_BUTTON_DPAD_WEST;
    SetDs4DPad(r.wButtons, hat);
}

// ---------------------------------------------------------------------------
// VirtualController
// ---------------------------------------------------------------------------

VirtualController::VirtualController(ControllerPlatform platform, RumbleCallback rumbleCallback)
    : m_platform(platform), m_rumbleCallback(std::move(rumbleCallback))
{
    m_client = vigem_alloc();
    if (!m_client) {
        m_failStage = "vigem_alloc";
        printf("[ViGEm] alloc failed\n");
        return;
    }

    VIGEM_ERROR err = vigem_connect(static_cast<PVIGEM_CLIENT>(m_client));
    if (!VIGEM_SUCCESS(err)) {
        m_failStage = "vigem_connect";
        m_lastError = static_cast<uint32_t>(err);
        // The error code cannot tell these apart: the client returns
        // BUS_NOT_FOUND both when no bus is installed and when one is present
        // but did not answer, and it never says which product's bus it tried.
        // Ask the system what is actually there and report only that.
        const auto buses = ViGEmBusInfo::Enumerate();
        m_busReport     = ViGEmBusInfo::Describe(buses);
        m_driverMissing = buses.empty();
        vigem_free(static_cast<PVIGEM_CLIENT>(m_client));
        m_client = nullptr;
        return;
    }

    m_target = (platform == ControllerPlatform::PlayStation)
        ? vigem_target_ds4_alloc()
        : vigem_target_x360_alloc();
    if (!m_target) {
        m_failStage = "vigem_target_alloc";
        printf("[ViGEm] target alloc failed\n");
        return;
    }

    err = vigem_target_add(static_cast<PVIGEM_CLIENT>(m_client),
                           static_cast<PVIGEM_TARGET>(m_target));
    if (!VIGEM_SUCCESS(err)) {
        m_failStage = "vigem_target_add";
        m_lastError = static_cast<uint32_t>(err);
        printf("[ViGEm] target_add failed: 0x%08X\n", err);
        vigem_target_free(static_cast<PVIGEM_TARGET>(m_target));
        m_target = nullptr;
        return;
    }

    if (platform == ControllerPlatform::PlayStation) {
        printf("[ViGEm] Virtual DualShock 4 controller connected\n");
        StartDs4OutputThread();
    } else {
        printf("[ViGEm] Virtual Xbox 360 controller connected\n");
        err = vigem_target_x360_register_notification(
            static_cast<PVIGEM_CLIENT>(m_client),
            static_cast<PVIGEM_TARGET>(m_target),
            X360Notification,
            this);
        if (!VIGEM_SUCCESS(err)) {
            m_failStage = "vigem_target_x360_register_notification";
            m_lastError = static_cast<uint32_t>(err);
            printf("[ViGEm] notification registration failed: 0x%08X\n", err);
            vigem_target_remove(static_cast<PVIGEM_CLIENT>(m_client),
                                static_cast<PVIGEM_TARGET>(m_target));
            vigem_target_free(static_cast<PVIGEM_TARGET>(m_target));
            m_target = nullptr;
            return;
        }
    }

    m_valid = true;
}

VirtualController::~VirtualController() {
    StopDs4OutputThread();

    if (m_target && m_platform == ControllerPlatform::Xbox)
        vigem_target_x360_unregister_notification(static_cast<PVIGEM_TARGET>(m_target));

    if (m_client && m_target)
        vigem_target_remove(static_cast<PVIGEM_CLIENT>(m_client),
                            static_cast<PVIGEM_TARGET>(m_target));
    if (m_target) vigem_target_free(static_cast<PVIGEM_TARGET>(m_target));
    if (m_client) {
        vigem_disconnect(static_cast<PVIGEM_CLIENT>(m_client));
        vigem_free(static_cast<PVIGEM_CLIENT>(m_client));
    }
}

void VirtualController::StartDs4OutputThread() {
    if (m_ds4OutputRunning.exchange(true)) return;
    m_ds4OutputThread = std::thread(&VirtualController::Ds4OutputLoop, this);
}

void VirtualController::StopDs4OutputThread() {
    m_ds4OutputRunning = false;
    if (m_ds4OutputThread.joinable())
        m_ds4OutputThread.join();
}

void VirtualController::Ds4OutputLoop() {
    while (m_ds4OutputRunning && m_client && m_target) {
        DS4_OUTPUT_BUFFER output{};
        VIGEM_ERROR err = vigem_target_ds4_await_output_report_timeout(
            static_cast<PVIGEM_CLIENT>(m_client),
            static_cast<PVIGEM_TARGET>(m_target),
            100,
            &output);

        if (!m_ds4OutputRunning) break;
        if (err == VIGEM_ERROR_TIMED_OUT) continue;
        if (!VIGEM_SUCCESS(err)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        uint8_t largeMotor = 0, smallMotor = 0;
        if (ParseDs4OutputRumble(output, largeMotor, smallMotor))
            OnRumble(largeMotor, smallMotor);
    }
}

void VirtualController::SetBatteryState(uint8_t levelPercent, uint8_t chargeState) {
    if (chargeState == SteamController::CHARGE_STATE_CHARGING_DONE || levelPercent >= 95) {
        m_ds4BatteryLevel   = 0x0B;
        m_ds4BatterySpecial = 0x0B;
        return;
    }
    const int level = std::clamp((static_cast<int>(levelPercent) * 10 + 50) / 100, 0, 10);
    m_ds4BatteryLevel   = static_cast<uint8_t>(level);
    m_ds4BatterySpecial = static_cast<uint8_t>(0x10 | level);
}

void VirtualController::Update(const uint8_t* buf, size_t n,
                               const ControllerProfile& profile,
                               PadDigital resolved) {
    if (!m_valid) return;
    const BackButtonConfig& backCfg = profile.back;

    // Calls `apply` once for every trackpad binding the pads are currently
    // pressing — and every dual-stage trigger's full press — so the two report
    // paths below only have to say how one binding
    // reaches their own report format. Nothing here is read from the report:
    // the tap, the press and its zone, and the directions were all resolved by
    // ControllerManager and arrive in `resolved`, so both delivery paths and
    // the haptics all act on one answer rather than three derivations of it.
    auto forEachPadBinding = [&](const auto& apply) {
        struct PadState {
            const TrackpadSettings& pad;
            bool    tapped;       // a contact that ended without ever clicking
            bool    clicked;      // already narrowed to a centre press
            uint8_t dirs;
        };
        const PadState pads[] = {
            { profile.leftPad,  resolved.leftTap,
                                resolved.leftPressed && resolved.leftClickInCentre,
                                resolved.leftDirs },
            { profile.rightPad, resolved.rightTap,
                                resolved.rightPressed && resolved.rightClickInCentre,
                                resolved.rightDirs },
        };

        for (const PadState& p : pads) {
            if (p.tapped) apply(p.pad.EffectiveTouch());
            if (p.clicked)  apply(p.pad.EffectiveClick());
            for (uint8_t d : { DirUp, DirDown, DirLeft, DirRight })
                if (p.dirs & d) apply(p.pad.EffectiveDirection(static_cast<PadDir>(d)));
        }

        // A dual-stage trigger's full press rides the same path. It is added
        // on top of the trigger's own analog value, which still passes through
        // untouched, so a game sees the pull and the extra input together —
        // and a full press bound to a trigger just pins that trigger at its
        // maximum, which is where it already is.
        if (resolved.leftTriggerFull)  apply(profile.leftTrigger.EffectiveFull());
        if (resolved.rightTriggerFull) apply(profile.rightTrigger.EffectiveFull());
    };

    if (m_platform == ControllerPlatform::PlayStation) {
        // A pad reaches the DS4 touchpad only when that is what it was set
        // to. Decided per pad, so one pad can drive the desktop while the
        // other still reaches the game — and a pad set to None reaches
        // neither.
        const bool leftToTouchpad  = profile.leftPad.FeedsDs4Touchpad();
        const bool rightToTouchpad = profile.rightPad.FeedsDs4Touchpad();

        DS4_REPORT_EX ex{};
        auto& r = ex.Report;

        if (m_deck) {
            TranslateDeckDS4(buf, n, profile, ex);
            r.bBatteryLvl        = m_ds4BatteryLevel;
            r.bBatteryLvlSpecial = m_ds4BatterySpecial;
            r.wTimestamp         = ++m_ds4Timestamp;

            vigem_target_ds4_update_ex(
                static_cast<PVIGEM_CLIENT>(m_client),
                static_cast<PVIGEM_TARGET>(m_target),
                ex);
            return;
        }

        if (m_legacy) {
            TranslateLegacyDS4(buf, n, profile, ex);
            // The two grip levers carry the back-button bindings (L4/R4).
            if (n > 9 && (buf[9] & SteamController::L_GRIP_L))
                ApplyBackActionDS4(backCfg.l4, ex);
            if (n > 10 && (buf[10] & SteamController::L_GRIP_R))
                ApplyBackActionDS4(backCfg.r4, ex);

            r.bBatteryLvl        = m_ds4BatteryLevel;
            r.bBatteryLvlSpecial = m_ds4BatterySpecial;
            r.wTimestamp         = ++m_ds4Timestamp;

            vigem_target_ds4_update_ex(
                static_cast<PVIGEM_CLIENT>(m_client),
                static_cast<PVIGEM_TARGET>(m_target),
                ex);
            return;
        }

        if (n < 18) {
            r.bThumbLX = r.bThumbLY = r.bThumbRX = r.bThumbRY = 0x80;
            SetDs4DPad(r.wButtons, DS4_BUTTON_DPAD_NONE);
        } else {
            const uint8_t b0 = buf[2];
            const uint8_t b1 = buf[3];
            const uint8_t b2 = buf[4];
            const uint8_t b3 = n > 5 ? buf[5] : 0;

            if (b0 & SteamController::BTN_A) ApplyBackActionDS4(profile.buttons.a, ex);
            if (b0 & SteamController::BTN_B) ApplyBackActionDS4(profile.buttons.b, ex);
            if (b0 & SteamController::BTN_X) ApplyBackActionDS4(profile.buttons.x, ex);
            if (b0 & SteamController::BTN_Y) ApplyBackActionDS4(profile.buttons.y, ex);
            if (b2 & SteamController::BTN_LB) ApplyBackActionDS4(profile.buttons.lb, ex);
            if (b1 & SteamController::BTN_RB) ApplyBackActionDS4(profile.buttons.rb, ex);
            if (b0 & SteamController::BTN_MENU) ApplyBackActionDS4(profile.buttons.menu, ex);
            if (b1 & SteamController::BTN_VIEW) ApplyBackActionDS4(profile.buttons.view, ex);
            if (b1 & SteamController::BTN_LS) ApplyBackActionDS4(profile.buttons.l3, ex);
            if (b0 & SteamController::BTN_RS) ApplyBackActionDS4(profile.buttons.r3, ex);
            if (b2 & SteamController::BTN_STEAM) ApplyBackActionDS4(profile.buttons.guide, ex);

            // The d-pad is a HAT in the DS4 report. A direction remapped to
            // another cardinal folds into the hat below; a direction remapped
            // to a non-d-pad action is applied directly by ApplyBackActionDS4.
            bool dUp = (b1 & SteamController::BTN_DPAD_UP) != 0;
            bool dDn = (b1 & SteamController::BTN_DPAD_DN) != 0;
            bool dLt = (b1 & SteamController::BTN_DPAD_LT) != 0;
            bool dRt = (b1 & SteamController::BTN_DPAD_RT) != 0;

            int16_t ltRaw, rtRaw;
            memcpy(&ltRaw, buf + 6, 2);
            memcpy(&rtRaw, buf + 8, 2);
            r.bTriggerL = static_cast<uint8_t>(std::clamp<int>(ltRaw >> 7, 0, 255));
            r.bTriggerR = static_cast<uint8_t>(std::clamp<int>(rtRaw >> 7, 0, 255));
            if (r.bTriggerL > 0) r.wButtons |= DS4_BUTTON_TRIGGER_LEFT;
            if (r.bTriggerR > 0) r.wButtons |= DS4_BUTTON_TRIGGER_RIGHT;

            const StickPos ls = ReadStick(buf + 10, profile.leftStick);
            const StickPos rs = ReadStick(buf + 14, profile.rightStick);
            r.bThumbLX = s16ToU8(ls.x);
            // Y is inverted before it is quantised, not after: 255 - u8 turns
            // a centred 128 into 127, so a stick at rest sat one step off on Y
            // and nowhere near it on X.
            r.bThumbLY = s16ToU8(NegI16(ls.y));
            r.bThumbRX = s16ToU8(rs.x);
            r.bThumbRY = s16ToU8(NegI16(rs.y));

            // Back paddles. As above, non-gamepad bindings fall through.
            auto applyBack = [&](const BackButtonBinding& binding) {
                switch (binding.AsAction()) {
                case BackButtonAction::A:         r.wButtons |= DS4_BUTTON_CROSS;          break;
                case BackButtonAction::B:         r.wButtons |= DS4_BUTTON_CIRCLE;         break;
                case BackButtonAction::X:         r.wButtons |= DS4_BUTTON_SQUARE;         break;
                case BackButtonAction::Y:         r.wButtons |= DS4_BUTTON_TRIANGLE;       break;
                case BackButtonAction::LB:        r.wButtons |= DS4_BUTTON_SHOULDER_LEFT;  break;
                case BackButtonAction::RB:        r.wButtons |= DS4_BUTTON_SHOULDER_RIGHT; break;
                case BackButtonAction::LT:        r.bTriggerL = 255;                       break;
                case BackButtonAction::RT:        r.bTriggerR = 255;                       break;
                case BackButtonAction::DPadUp:    dUp = true;                              break;
                case BackButtonAction::DPadDown:  dDn = true;                              break;
                case BackButtonAction::DPadLeft:  dLt = true;                              break;
                case BackButtonAction::DPadRight: dRt = true;                              break;
                case BackButtonAction::Menu:      r.wButtons |= DS4_BUTTON_OPTIONS;        break;
                case BackButtonAction::View:      r.wButtons |= DS4_BUTTON_SHARE;          break;
                case BackButtonAction::L3:        r.wButtons |= DS4_BUTTON_THUMB_LEFT;     break;
                case BackButtonAction::R3:        r.wButtons |= DS4_BUTTON_THUMB_RIGHT;    break;
                case BackButtonAction::Guide:     r.bSpecial |= DS4_SPECIAL_BUTTON_PS;     break;
                case BackButtonAction::TouchpadClick: r.bSpecial |= DS4_SPECIAL_BUTTON_TOUCHPAD; break;
                default: break;
                }
            };
            if (n > 4) {
                if (buf[4] & SteamController::BTN_L4) applyBack(backCfg.l4);
                if (buf[4] & SteamController::BTN_L5) applyBack(backCfg.l5);
            }
            if (n > 2) {
                if (buf[2] & SteamController::BTN_R4) applyBack(backCfg.r4);
                if (buf[2] & SteamController::BTN_QAM) applyBack(backCfg.qam);
            }
            if (n > 3) {
                if (buf[3] & SteamController::BTN_R5) applyBack(backCfg.r5);
            }
            // Trackpad clicks, touches and directions bound to a gamepad
            // action reach the virtual pad the same way the paddles do. The
            // Effective* accessors yield nothing for a pad feeding the
            // touchpad, whose press is reported below instead.
            //
            // Applied before the hat is worked out below, so a direction bound
            // to the d-pad — which is the default — folds into it and its
            // diagonals come out as diagonals rather than as two cardinals.
            forEachPadBinding(applyBack);

            DS4_DPAD_DIRECTIONS hat = DS4_BUTTON_DPAD_NONE;
            if      (dUp && dRt) hat = DS4_BUTTON_DPAD_NORTHEAST;
            else if (dUp && dLt) hat = DS4_BUTTON_DPAD_NORTHWEST;
            else if (dDn && dRt) hat = DS4_BUTTON_DPAD_SOUTHEAST;
            else if (dDn && dLt) hat = DS4_BUTTON_DPAD_SOUTHWEST;
            else if (dUp)        hat = DS4_BUTTON_DPAD_NORTH;
            else if (dRt)        hat = DS4_BUTTON_DPAD_EAST;
            else if (dDn)        hat = DS4_BUTTON_DPAD_SOUTH;
            else if (dLt)        hat = DS4_BUTTON_DPAD_WEST;
            SetDs4DPad(r.wButtons, hat);

            // Touchpad — right SC pad → DS4 contact 1, left SC pad → DS4 contact 2
            const bool rawRightTouching = (b2 & SteamController::BTN_TP_RT) != 0;
            const bool rawLeftTouching  = (b3 & SteamController::BTN_TP_LT) != 0;

            const bool rightTouching = rawRightTouching && rightToTouchpad;
            const bool leftTouching  = rawLeftTouching  && leftToTouchpad;

            // The click travels with the pad: a pad feeding the touchpad
            // reports its press as the touchpad press, and a pad doing
            // anything else has already dispatched that press as a binding.
            //
            // From the same resolved press every other binding uses, not the
            // firmware's click bit. That bit reports fewer than half of a
            // thumb's presses, and how much force it wants varies with thumb
            // size and how heavily the pad is already being rested on — which
            // is why a touchpad that took a firm press to activate for one
            // person felt fine to another (#96).
            if ((resolved.rightPressed && rightToTouchpad)
                    || (resolved.leftPressed && leftToTouchpad))
                r.bSpecial |= DS4_SPECIAL_BUTTON_TOUCHPAD;

            if (rightTouching && !m_wasRightTouching)
                m_rightTracking = static_cast<uint8_t>((m_rightTracking + 1) & 0x7F);
            if (leftTouching && !m_wasLeftTouching)
                m_leftTracking  = static_cast<uint8_t>((m_leftTracking  + 1) & 0x7F);
            m_wasRightTouching = rightTouching;
            m_wasLeftTouching  = leftTouching;

            int16_t rPadX = 0, rPadY = 0, lPadX = 0, lPadY = 0;
            if (n >= 28) {
                memcpy(&lPadX, buf + 18, 2);
                memcpy(&lPadY, buf + 20, 2);
                memcpy(&rPadX, buf + 24, 2);
                memcpy(&rPadY, buf + 26, 2);
            }

            DS4_TOUCH& touch = r.sCurrentTouch;
            touch.bPacketCounter    = ++m_touchPacketCounter;
            touch.bIsUpTrackingNum1 = static_cast<uint8_t>(m_rightTracking | (rightTouching ? 0x00 : 0x80));
            touch.bIsUpTrackingNum2 = static_cast<uint8_t>(m_leftTracking  | (leftTouching  ? 0x00 : 0x80));
            PackDs4Touch(touch.bTouchData1,
                         rightTouching ? NormalizePadAxis(rPadX, 1919, false) : 0,
                         rightTouching ? NormalizePadAxis(rPadY, 942,  true)  : 0);
            PackDs4Touch(touch.bTouchData2,
                         leftTouching  ? NormalizePadAxis(lPadX, 1919, false) : 0,
                         leftTouching  ? NormalizePadAxis(lPadY, 942,  true)  : 0);
            r.bTouchPacketsN    = 1;
            r.sPreviousTouch[0] = touch;
            r.sPreviousTouch[1] = touch;

            // IMU — only present when SETTING_IMU_MODE = IMU_MODE_RAW_ACCEL_GYRO (report ≥ 46 bytes)
            if (n >= 46) {
                uint32_t imuTs = 0;
                int16_t accelX = 0, accelY = 0, accelZ = 0;
                int16_t gyroX  = 0, gyroY  = 0, gyroZ  = 0;
                memcpy(&imuTs,  buf + 30, 4);
                memcpy(&accelX, buf + 34, 2);
                memcpy(&accelY, buf + 36, 2);
                memcpy(&accelZ, buf + 38, 2);
                memcpy(&gyroX,  buf + 40, 2);
                memcpy(&gyroY,  buf + 42, 2);
                memcpy(&gyroZ,  buf + 44, 2);

                if (!m_hasLastImuTimestamp || imuTs != m_lastImuTimestamp) {
                    const uint32_t delta = m_hasLastImuTimestamp ? (imuTs - m_lastImuTimestamp) : 0;
                    m_ds4Timestamp = static_cast<uint16_t>(
                        m_ds4Timestamp + static_cast<uint16_t>(std::max<uint32_t>(1, delta / 16)));
                    m_lastImuTimestamp    = imuTs;
                    m_hasLastImuTimestamp = true;
                }

                // SC → DS4 axis remapping: SC Y↔Z swapped, Y negated.
                r.wGyroX  = gyroX;
                r.wGyroY  = gyroZ;
                r.wGyroZ  = NegI16(gyroY);
                r.wAccelX = accelX;
                r.wAccelY = accelZ;
                r.wAccelZ = NegI16(accelY);
            } else {
                ++m_ds4Timestamp;
            }
            r.wTimestamp = m_ds4Timestamp;

            r.bBatteryLvl        = m_ds4BatteryLevel;
            r.bBatteryLvlSpecial = m_ds4BatterySpecial;
        }

        VIGEM_ERROR exErr = vigem_target_ds4_update_ex(
            static_cast<PVIGEM_CLIENT>(m_client),
            static_cast<PVIGEM_TARGET>(m_target),
            ex);
        if (!VIGEM_SUCCESS(exErr))
            printf("[ViGEm] ds4_update_ex failed: 0x%08X (bus driver may need update)\n", exErr);
    } else {
        XUSB_REPORT report;
        if (m_deck) {
            report = TranslateDeckX360(buf, n, profile);
            vigem_target_x360_update(static_cast<PVIGEM_CLIENT>(m_client),
                                     static_cast<PVIGEM_TARGET>(m_target),
                                     report);
            return;
        }

        if (m_legacy) {
            report = TranslateLegacyX360(buf, n, profile);
            // The two grip levers carry the back-button bindings (L4/R4).
            if (n > 9  && (buf[9]  & SteamController::L_GRIP_L)) ApplyBackActionX360(backCfg.l4, report);
            if (n > 10 && (buf[10] & SteamController::L_GRIP_R)) ApplyBackActionX360(backCfg.r4, report);

            vigem_target_x360_update(static_cast<PVIGEM_CLIENT>(m_client),
                                     static_cast<PVIGEM_TARGET>(m_target),
                                     report);
            return;
        }

        report = TranslateX360(buf, n, profile);

        if (n > 4) {
            if (buf[4] & SteamController::BTN_L4) ApplyBackActionX360(backCfg.l4, report);
            if (buf[4] & SteamController::BTN_L5) ApplyBackActionX360(backCfg.l5, report);
        }
        if (n > 2) {
            if (buf[2] & SteamController::BTN_R4) ApplyBackActionX360(backCfg.r4, report);
            if (buf[2] & SteamController::BTN_QAM) ApplyBackActionX360(backCfg.qam, report);
        }
        if (n > 3) {
            if (buf[3] & SteamController::BTN_R5) ApplyBackActionX360(backCfg.r5, report);
        }
        // Trackpad clicks, touches and directions bound to a gamepad action.
        // The Effective* accessors still apply: a pad set to DS4 Touchpad has
        // no binding to deliver, and on this platform no touchpad to deliver
        // it to either.
        forEachPadBinding([&](const BackButtonBinding& b) {
            ApplyBackActionX360(b, report);
        });

        vigem_target_x360_update(static_cast<PVIGEM_CLIENT>(m_client),
                                 static_cast<PVIGEM_TARGET>(m_target),
                                 report);
    }
}

void VirtualController::OnRumble(uint8_t largeMotor, uint8_t smallMotor) {
    if (m_rumbleCallback)
        m_rumbleCallback(largeMotor, smallMotor);
}
