#include "Button.h"

#include <Arduino.h>

void Button::begin() {
    pinMode(pin_, INPUT_PULLUP);
}

Button::Gesture Button::poll(uint32_t nowMs) {
    // A waiting tap is due first; a press that came in meanwhile is handled on the next call.
    if (tapPending_ && nowMs - tapReleasedAtMs_ >= kBackWindowMs) {
        tapPending_ = false;
        return Gesture::Tap;
    }
    const bool pressed = digitalRead(pin_) == LOW;
    if (pressed != pressed_ && nowMs - changedAtMs_ > kDebounceMs) {
        pressed_ = pressed;
        changedAtMs_ = nowMs;
        if (pressed) {
            // A press soon after a tap may become a Back; the tap waits until we know.
            afterTap_ = tapPending_ && nowMs - tapReleasedAtMs_ < kBackWindowMs;
            tapPending_ = false;
            pressedAtMs_ = nowMs;
            longReported_ = false;
        } else if (!longReported_) {
            // Short release. After an earlier tap (tap, tap) the earlier one is due now, and
            // this one waits in turn.
            tapPending_ = true;
            tapReleasedAtMs_ = nowMs;
            if (afterTap_) {
                afterTap_ = false;
                return Gesture::Tap;
            }
        }
    }

    if (pressed_ && !longReported_ && nowMs - pressedAtMs_ >= kLongPressMs) {
        longReported_ = true;
        const bool back = afterTap_;
        afterTap_ = false;
        return back ? Gesture::Back : Gesture::Long;
    }
    return Gesture::None;
}
