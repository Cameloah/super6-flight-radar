#pragma once

#include <stdint.h>

// Turns the raw state of one push button into gestures. Has no hardware dependency: the caller
// reads the pin and passes the level, which keeps the timing logic testable on the host.
//   Tap   - short press. Reported kBackWindowMs after the release, because a press that follows
//           quickly can turn it into a Back.
//   Long  - held for kLongPressMs; reported while still held, so it reacts without letting go.
//   Back  - a tap immediately followed by a long press.
class Button {
  public:
    enum class Gesture : uint8_t { None, Tap, Long, Back };

    static constexpr uint32_t kDebounceMs = 30;
    static constexpr uint32_t kLongPressMs = 600;
    static constexpr uint32_t kBackWindowMs = 350; // max gap between the tap and the long press

    // Call often (every loop) with the current button state. Returns at most one gesture per call.
    Gesture update(bool pressed, uint32_t nowMs);

  private:
    bool pressed_ = false;
    uint32_t changedAtMs_ = 0;
    uint32_t pressedAtMs_ = 0;
    bool longReported_ = false; // this press already gave a Long or Back
    bool afterTap_ = false;     // this press started right after a tap: a long press is a Back
    bool tapPending_ = false;   // released tap, waiting to see if a press follows
    uint32_t tapReleasedAtMs_ = 0;
};
