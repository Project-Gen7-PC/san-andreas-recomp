// gtav - the PC keyboard/mouse -> Xbox 360 pad mapping, owned entirely by the shell.
// See pc_input_driver.h. This is the independent replacement for the SDK's mnk_pc_layout scheme:
// the raw key/mouse state, the one-to-one PC key tables, the context and the mouse -> right stick
// conversion all live here, in the shell, not in the SDK.
#include "pc_input_driver.h"

#include <rex/cvar.h>
#include <rex/input/input.h>
#include <rex/logging.h>
#include <rex/ui/keybinds.h>
#include <rex/ui/virtual_key.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string_view>
#include <utility>

namespace gtav::native::pc {

REXCVAR_DEFINE_BOOL(mnk_mode, false, "Input", "Enable keyboard/mouse controller emulation");
REXCVAR_DEFINE_BOOL(mnk_mouse, false, "Input",
                    "Use the mouse for the right stick. Off means the right stick comes "
                    "from the keybind_rstick_* keys only");
REXCVAR_DEFINE_DOUBLE(mnk_sensitivity, 1.0, "Input", "Mouse sensitivity for right stick")
    .range(0.01, 10.0);

namespace {

using rex::input::DeviceId;
using rex::input::DeviceInfo;
using rex::input::InputDriver;
using rex::input::X_INPUT_STATE;
using rex::input::X_INPUT_CAPABILITIES;
using rex::input::X_INPUT_VIBRATION;
using rex::input::X_INPUT_KEYSTROKE;
using rex::X_RESULT;
using rex::X_STATUS;

using namespace rex::input;  // X_INPUT_GAMEPAD_* and X_INPUT_KEYSTROKE_* flags

constexpr DeviceId kPcDevice = static_cast<DeviceId>(0x4D4E4B00);  // "MNKB", as the SDK's mnk driver

// Mouse movement to right stick deflection. GTA V turns the camera at a speed set by the stick,
// past a round deadzone. The deflection is the one that turns the camera by the mouse's angle until
// the next poll; what a poll cannot deliver at full stick is carried into the next ones.
class MouseStick {
 public:
  static constexpr double kDeadzone = 8000.0 / 32767.0;
  static constexpr double kYawRate = 157.0;    // deg/s at full deflection
  static constexpr double kPitchRate = 100.0;  // deg/s per unit
  static constexpr double kMaxPitch = 0.6;     // no faster above this
  static constexpr double kDegreesPerPixel = 0.08;  // at sensitivity 1
  static constexpr double kCarrySeconds = 0.1;      // longest catch-up after a flick
  static constexpr double kMinPoll = 0.004;  // a second poll in the same frame repeats the first

  void Reset() { yaw_ = pitch_ = 0.0; x_ = y_ = 0; }

  // dx, dy: pixels since the last call, sensitivity applied; positive = right, up.
  // seconds: time since the last call.
  void Update(double dx, double dy, double seconds) {
    yaw_ += dx * kDegreesPerPixel;
    pitch_ += dy * kDegreesPerPixel;
    since_ += seconds;
    if (since_ < kMinPoll) return;
    const double dt = std::min(since_, 0.05);
    since_ = 0.0;
    double ux = yaw_ / (kYawRate * dt);
    double uy = std::clamp(pitch_ / (kPitchRate * dt), -kMaxPitch, kMaxPitch);
    double length = std::hypot(ux, uy);
    if (length > 1.0) {
      ux /= length;
      uy /= length;
      length = 1.0;
    }
    if (length < 1e-4) {
      Reset();
      return;
    }
    yaw_ = Carry(yaw_ - ux * kYawRate * dt, kYawRate);
    pitch_ = Carry(pitch_ - uy * kPitchRate * dt, kPitchRate * kMaxPitch);
    const double k = (kDeadzone + length * (1.0 - kDeadzone)) / length * 32767.0;
    x_ = int32_t(std::lround(ux * k));
    y_ = int32_t(std::lround(uy * k));
  }
  int32_t x() const { return x_; }
  int32_t y() const { return y_; }

 private:
  static double Carry(double left, double rate) {
    return std::clamp(left, -rate * kCarrySeconds, rate * kCarrySeconds);
  }
  double yaw_ = 0.0, pitch_ = 0.0;  // degrees not turned yet
  double since_ = 0.0;
  int32_t x_ = 0, y_ = 0;
};

// Bind values are a comma-separated list of alternatives, each optionally carrying modifier
// prefixes: "Q,I" or "Shift+W". Modifier matching is exact, so "Up" stays silent while Shift is
// held and "Shift+Up" stays silent without it.
constexpr uint16_t kWheelUpKey = 0x0E;
constexpr uint16_t kWheelDownKey = 0x0F;
constexpr uint8_t kModShift = 1u << 0;
constexpr uint8_t kModCtrl = 1u << 1;
constexpr uint8_t kModAlt = 1u << 2;

uint8_t LiveModifiers(const bool (&key_down)[256]) {
  uint8_t mods = 0;
  if (key_down[static_cast<uint16_t>(rex::ui::VirtualKey::kShift)])
    mods |= kModShift;
  if (key_down[static_cast<uint16_t>(rex::ui::VirtualKey::kControl)])
    mods |= kModCtrl;
  if (key_down[static_cast<uint16_t>(rex::ui::VirtualKey::kMenu)])
    mods |= kModAlt;
  return mods;
}

uint8_t TakeModifiers(std::string_view& token) {
  uint8_t mods = 0;
  for (;;) {
    size_t plus = token.find('+');
    if (plus == std::string_view::npos || plus == 0) {
      break;
    }
    std::string_view head = token.substr(0, plus);
    uint8_t bit = 0;
    if (head == "Shift") {
      bit = kModShift;
    } else if (head == "Ctrl" || head == "Control") {
      bit = kModCtrl;
    } else if (head == "Alt") {
      bit = kModAlt;
    } else {
      break;
    }
    mods |= bit;
    token.remove_prefix(plus + 1);
  }
  return mods;
}

std::string_view TrimSpaces(std::string_view s) {
  while (!s.empty() && s.front() == ' ') {
    s.remove_prefix(1);
  }
  while (!s.empty() && s.back() == ' ') {
    s.remove_suffix(1);
  }
  return s;
}

bool TokenPressed(const bool (&key_down)[256], std::string_view token, uint8_t live_mods) {
  uint8_t want = TakeModifiers(token);
  if ((want & live_mods) != want) {
    return false;
  }
  if (token == "WheelUp") return key_down[kWheelUpKey];
  if (token == "WheelDown") return key_down[kWheelDownKey];
  rex::ui::VirtualKey vk = rex::ui::ParseVirtualKey(token);
  if (vk == rex::ui::VirtualKey::kNone) {
    return false;
  }
  uint16_t idx = static_cast<uint16_t>(vk);
  return idx < 256 && key_down[idx];
}

bool IsBindPressed(const bool (&key_down)[256], const std::string& cvar_val) {
  const uint8_t live_mods = LiveModifiers(key_down);
  std::string_view rest(cvar_val);
  while (!rest.empty()) {
    size_t comma = rest.find(',');
    std::string_view token = rest.substr(0, comma);
    if (comma == std::string_view::npos) {
      rest = std::string_view();
    } else {
      rest.remove_prefix(comma + 1);
    }
    token = TrimSpaces(token);
    if (!token.empty() && TokenPressed(key_down, token, live_mods)) {
      return true;
    }
  }
  return false;
}

std::atomic<bool> mouse_look_active{true};
std::atomic<int> input_context{0};
std::atomic<bool> frontend_active{false};
std::mutex request_mutex;
std::vector<int> weapon_requests;

constexpr int kOutCount = int(PadOutput::kCount);

struct Bind {
  const char* keys;
  PadOutput out;
};
using O = PadOutput;
// Fallback when the title sets no bindings: GTA V on PC's default keys per input action, as the
// pad button the action has (docs.fivem.net/docs/game-references/controls).
constexpr Bind kSharedDefault[] = {
    {"V", O::kBack}, {"P,Escape", O::kStart}, {"Up,MMB", O::kDUp}, {"Alt,Z,Down", O::kDDown}, {"C", O::kR3},
    {"Return", O::kA}, {"Backspace", O::kB}, {"Delete", O::kY}, {"Left", O::kDLeft}, {"Right", O::kDRight},
};
constexpr Bind kFootDefault[] = {
    {"W", O::kLSUp}, {"S", O::kLSDown}, {"A", O::kLSLeft}, {"D", O::kLSRight}, {"Shift", O::kA},
    {"Space", O::kX}, {"F", O::kY}, {"LMB", O::kRT}, {"RMB", O::kLT}, {"R", O::kB}, {"Q", O::kRB},
    {"E", O::kDRight}, {"G", O::kDLeft}, {"Tab", O::kLB}, {"Control", O::kL3}, {"CapsLock", O::kBothSticks},
    {"WheelDown", O::kWeaponNext}, {"WheelUp", O::kWeaponPrevious},
};

std::mutex binds_mutex;
struct RuntimeBind {
  std::string keys;
  int out;
};
// Index: InputContext, then kSharedTable.
constexpr int kSharedTable = int(InputContext::kFrontend) + 1;
std::vector<RuntimeBind> context_binds[kSharedTable + 1];
bool binds_set[kSharedTable + 1] = {};

std::atomic<float> mouse_scale[kSharedTable] = {};
std::atomic<bool> mouse_invert[kSharedTable] = {};
std::atomic<bool> mouse_options_set{false};

}  // namespace

void SetInputContext(InputContext context) {
  input_context.store(int(context), std::memory_order_relaxed);
}

InputContext GetInputContext() {
  if (frontend_active.load(std::memory_order_relaxed)) return InputContext::kFrontend;
  return InputContext(input_context.load(std::memory_order_relaxed));
}

InputContext GetGameplayContext() { return InputContext(input_context.load(std::memory_order_relaxed)); }

void SetFrontendActive(bool active) { frontend_active.store(active, std::memory_order_relaxed); }

void SetContextBindings(int table, std::vector<std::pair<std::string, PadOutput>> binds) {
  if (table < 0 || table > kSharedTable) return;
  std::lock_guard lock(binds_mutex);
  auto& dst = context_binds[table];
  dst.clear();
  for (auto& [keys, out] : binds) dst.push_back({std::move(keys), int(out)});
  binds_set[table] = true;
}

void SetMouseOptions(InputContext context, float scale, bool invert) {
  const int i = int(context);
  if (i < 0 || i >= kSharedTable) return;
  mouse_scale[i] = scale;
  mouse_invert[i] = invert;
  mouse_options_set = true;
}

int TakeWeaponRequest() {
  std::lock_guard lock(request_mutex);
  if (weapon_requests.empty()) return 0;
  int r = weapon_requests.front();
  weapon_requests.erase(weapon_requests.begin());
  return r;
}

namespace {
void PushWeaponRequest(int r) {
  std::lock_guard lock(request_mutex);
  if (weapon_requests.size() < 8) weapon_requests.push_back(r);
}
}  // namespace

class PcInputDriver;
std::atomic<PcInputDriver*> g_driver{nullptr};

class PcInputDriver final : public InputDriver,
                            public rex::ui::WindowInputListener,
                            public rex::ui::WindowListener {
 public:
  PcInputDriver() : InputDriver(nullptr, 0) { g_driver = this; }
  ~PcInputDriver() override {
    PcInputDriver* self = this;
    g_driver.compare_exchange_strong(self, nullptr);
    DetachFromWindow();
  }

  X_STATUS Setup() override { return X_STATUS_SUCCESS; }

  void EnumerateDevices(std::vector<DeviceInfo>& out) override {
    if (!IsEnabled()) {
      return;
    }
    DeviceInfo info;
    info.id = kPcDevice;
    info.name = "Keyboard and Mouse";
    info.synthetic = true;
    out.push_back(info);
  }

  X_RESULT GetDeviceState(DeviceId id, X_INPUT_STATE* out_state) override {
    if (!IsEnabled() || id != kPcDevice) {
      return X_ERROR_DEVICE_NOT_CONNECTED;
    }

    // Mouse look is opt in. Without this gate, keyboard input alone would hide
    // and lock the cursor, breaking the ImGui overlays.
    QueueMouseCaptureUpdate(IsEnabled() && REXCVAR_GET(mnk_mouse) && IsMouseLookActive() &&
                            has_focus_ && is_active());

    if (!is_active() || !has_focus_) {
      if (out_state) {
        std::memset(out_state, 0, sizeof(*out_state));
        out_state->packet_number = packet_number_;
      }
      return X_ERROR_SUCCESS;
    }

    std::lock_guard lock(state_mutex_);

    uint16_t buttons = 0;
    uint8_t lt = 0, rt = 0;
    int32_t lx = 0;
    int32_t ly = 0;
    MapPcLayout(&buttons, &lt, &rt, &lx, &ly);

    int32_t rx = 0;
    int32_t ry = 0;
    if (REXCVAR_GET(mnk_mouse) && IsMouseLookActive()) {
      double sensitivity = REXCVAR_GET(mnk_sensitivity);
      double invert = 1.0;
      if (mouse_options_set) {  // the title's per-context scale and invert (PC: on foot, driving, ...)
        const int c = int(GetInputContext());
        if (c >= 0 && c < kSharedTable) {
          const float scale = mouse_scale[c];
          if (scale > 0.0f) sensitivity *= scale;
          if (mouse_invert[c]) invert = -1.0;
        }
      }
      const auto now = std::chrono::steady_clock::now();
      const double seconds = std::chrono::duration<double>(now - mouse_polled_).count();
      mouse_polled_ = now;
      mouse_stick_.Update(double(mouse_dx_) * sensitivity, double(-mouse_dy_) * sensitivity * invert,
                          seconds);
      rx += mouse_stick_.x();
      ry += mouse_stick_.y();
    } else {
      mouse_stick_.Reset();
    }
    // Drained unconditionally: deltas keep accumulating in OnMouseMove while the
    // mouse is off, and toggling it on would otherwise dump the whole backlog
    // into one frame as a camera snap.
    mouse_dx_ = 0.0f;
    mouse_dy_ = 0.0f;

    auto clamp16 = [](int32_t v) -> int16_t {
      return static_cast<int16_t>(std::clamp(v, (int32_t)INT16_MIN, (int32_t)INT16_MAX));
    };

    packet_number_++;

    if (out_state) {
      out_state->packet_number = packet_number_;
      out_state->gamepad.buttons = buttons;
      out_state->gamepad.left_trigger = lt;
      out_state->gamepad.right_trigger = rt;
      out_state->gamepad.thumb_lx = clamp16(lx);
      out_state->gamepad.thumb_ly = clamp16(ly);
      out_state->gamepad.thumb_rx = clamp16(rx);
      out_state->gamepad.thumb_ry = clamp16(ry);
    }
    return X_ERROR_SUCCESS;
  }

  X_RESULT GetDeviceCapabilities(DeviceId id, uint32_t flags,
                                 X_INPUT_CAPABILITIES* out_caps) override {
    if (!IsEnabled() || id != kPcDevice) {
      return X_ERROR_DEVICE_NOT_CONNECTED;
    }
    if (out_caps) {
      std::memset(out_caps, 0, sizeof(*out_caps));
      out_caps->type = 0x01;
      out_caps->sub_type = 0x01;
      out_caps->flags = 0;
      out_caps->gamepad.buttons = 0xFFFF;
      out_caps->gamepad.left_trigger = 0xFF;
      out_caps->gamepad.right_trigger = 0xFF;
      out_caps->gamepad.thumb_lx = static_cast<int16_t>(0x7FFF);
      out_caps->gamepad.thumb_ly = static_cast<int16_t>(0x7FFF);
      out_caps->gamepad.thumb_rx = static_cast<int16_t>(0x7FFF);
      out_caps->gamepad.thumb_ry = static_cast<int16_t>(0x7FFF);
      out_caps->vibration.left_motor_speed = 0xFFFF;
      out_caps->vibration.right_motor_speed = 0xFFFF;
    }
    return X_ERROR_SUCCESS;
  }

  X_RESULT SetDeviceVibration(DeviceId id, X_INPUT_VIBRATION* vibration) override {
    if (!IsEnabled() || id != kPcDevice) {
      return X_ERROR_DEVICE_NOT_CONNECTED;
    }
    return X_ERROR_SUCCESS;
  }

  X_RESULT GetDeviceKeystroke(DeviceId id, uint32_t flags,
                              X_INPUT_KEYSTROKE* out_keystroke) override {
    if (!IsEnabled() || id != kPcDevice) {
      return X_ERROR_DEVICE_NOT_CONNECTED;
    }
    std::lock_guard lock(state_mutex_);
    if (keystroke_queue_.empty()) {
      return X_ERROR_EMPTY;
    }
    if (out_keystroke) {
      *out_keystroke = keystroke_queue_.front();
    }
    keystroke_queue_.pop();
    return X_ERROR_SUCCESS;
  }

  void OnWindowAvailable(rex::ui::Window* window) override {
    if (window) {
      {
        std::lock_guard lock(state_mutex_);
        attached_window_ = window;
      }
      window->AddInputListener(this, window_z_order());
      window->AddListener(this);
    }
  }

  // WindowInputListener
  void OnKeyDown(rex::ui::KeyEvent& e) override {
    if (!IsEnabled() || !has_focus_)
      return;
    std::lock_guard lock(state_mutex_);
    uint16_t vk = static_cast<uint16_t>(e.virtual_key());
    SetKeyState(vk, true);
  }
  void OnKeyUp(rex::ui::KeyEvent& e) override {
    if (!IsEnabled())
      return;
    std::lock_guard lock(state_mutex_);
    uint16_t vk = static_cast<uint16_t>(e.virtual_key());
    SetKeyState(vk, false);
  }
  void OnMouseDown(rex::ui::MouseEvent& e) override {
    if (!IsEnabled() || !has_focus_)
      return;
    std::lock_guard lock(state_mutex_);
    switch (e.button()) {
      case rex::ui::MouseEvent::Button::kLeft:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kLButton), true);
        break;
      case rex::ui::MouseEvent::Button::kRight:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kRButton), true);
        break;
      case rex::ui::MouseEvent::Button::kMiddle:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kMButton), true);
        break;
      default:
        break;
    }
  }
  void OnMouseUp(rex::ui::MouseEvent& e) override {
    if (!IsEnabled())
      return;
    std::lock_guard lock(state_mutex_);
    switch (e.button()) {
      case rex::ui::MouseEvent::Button::kLeft:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kLButton), false);
        break;
      case rex::ui::MouseEvent::Button::kRight:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kRButton), false);
        break;
      case rex::ui::MouseEvent::Button::kMiddle:
        SetKeyState(static_cast<uint16_t>(rex::ui::VirtualKey::kMButton), false);
        break;
      default:
        break;
    }
  }
  void OnMouseMove(rex::ui::MouseEvent& e) override {
    if (!IsEnabled() || !has_focus_)
      return;
    int32_t x = e.x();
    int32_t y = e.y();
    {
      std::lock_guard lock(state_mutex_);
      if (relative_mouse_mode_) {
        mouse_dx_ += e.dx();
        mouse_dy_ += e.dy();
      } else {
        mouse_dx_ += float(x - prev_mouse_x_);
        mouse_dy_ += float(y - prev_mouse_y_);
      }
    }
    prev_mouse_x_ = x;
    prev_mouse_y_ = y;
    if (mouse_captured_ && !relative_mouse_mode_) {
      RecenterCursorFromUIThread(x, y);
    }
  }
  void OnMouseWheel(rex::ui::MouseEvent& e) override {
    if (!IsEnabled() || !has_focus_)
      return;
    std::lock_guard lock(state_mutex_);
    wheel_accum_ += e.scroll_y();
  }

  // WindowListener
  void OnClosing(rex::ui::UIEvent&) override { DetachFromWindow(); }
  void OnLostFocus(rex::ui::UISetupEvent&) override {
    has_focus_ = false;
    mouse_capture_requested_.store(false, std::memory_order_relaxed);
    {
      std::lock_guard lock(state_mutex_);
      std::memset(key_down_, 0, sizeof(key_down_));
      mouse_dx_ = 0.0f;
      mouse_dy_ = 0.0f;
    }
    if (attached_window_) {
      ReleaseMouseCaptureFromUIThread(attached_window_);
    }
  }
  void OnGotFocus(rex::ui::UISetupEvent&) override { has_focus_ = true; }

  // InjectKey & co.
  void Inject(uint16_t vk, bool down) {
    if (!IsEnabled()) return;
    std::lock_guard lock(state_mutex_);
    SetKeyState(vk, down);
  }
  void InjectMotion(float dx, float dy) {
    if (!IsEnabled()) return;
    std::lock_guard lock(state_mutex_);
    mouse_dx_ += dx;
    mouse_dy_ += dy;
  }
  void InjectWheel(int32_t delta) {
    if (!IsEnabled()) return;
    std::lock_guard lock(state_mutex_);
    wheel_accum_ += delta;
  }
  void InjectFocusState(bool focused) {
    has_focus_ = focused;
    if (!focused) {
      std::lock_guard lock(state_mutex_);
      std::memset(key_down_, 0, sizeof(key_down_));
      mouse_dx_ = mouse_dy_ = 0.0f;
    }
  }

 private:
  bool IsEnabled() const { return REXCVAR_GET(mnk_mode); }
  bool IsMouseLookActive() const { return mouse_look_active.load(std::memory_order_relaxed); }
  void SetKeyState(uint16_t vk, bool down) {
    if (vk < 256) {
      key_down_[vk] = down;
    }
  }
  void EnqueueKeystroke(uint16_t vk_pad, bool down) {
    X_INPUT_KEYSTROKE ks = {};
    ks.virtual_key = vk_pad;
    ks.unicode = 0;
    ks.flags = down ? X_INPUT_KEYSTROKE_KEYDOWN : X_INPUT_KEYSTROKE_KEYUP;
    ks.user_index = 0;
    ks.hid_code = 0;
    keystroke_queue_.push(ks);
  }

  // state_mutex_ held (GetDeviceState). The PC game's key for each action in the current context,
  // as the pad button that action has on the console (tables above); the mouse wheel and the
  // number keys become what they do on PC (weapon selection by the title, zoom, scrolling).
  void MapPcLayout(uint16_t* buttons, uint8_t* lt, uint8_t* rt, int32_t* lx, int32_t* ly) {
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    const InputContext context = GetInputContext();

    // One wheel detent per poll, as the WheelUp / WheelDown pseudo keys.
    constexpr int32_t kDetent = int32_t(rex::ui::MouseEvent::kScrollPerDetent);
    key_down_[kWheelUpKey] = key_down_[kWheelDownKey] = false;
    if (wheel_accum_ >= kDetent) {
      wheel_accum_ -= kDetent;
      key_down_[kWheelUpKey] = true;
    } else if (wheel_accum_ <= -kDetent) {
      wheel_accum_ += kDetent;
      key_down_[kWheelDownKey] = true;
    }
    const bool wheel = key_down_[kWheelUpKey] || key_down_[kWheelDownKey];

    bool out[kOutCount] = {};
    int table_index = int(context);
    {
      std::lock_guard lock(binds_mutex);
      auto apply_runtime = [&](int t) {
        for (const auto& b : context_binds[t])
          if (IsBindPressed(key_down_, b.keys)) out[b.out] = true;
      };
      auto apply_default = [&](const Bind* table, size_t count) {
        for (size_t i = 0; i < count; ++i)
          if (IsBindPressed(key_down_, table[i].keys)) out[int(table[i].out)] = true;
      };
      if (binds_set[table_index]) apply_runtime(table_index);
      else if (context == InputContext::kOnFoot) apply_default(kFootDefault, std::size(kFootDefault));
      if (context != InputContext::kFrontend) {
        if (binds_set[kSharedTable]) apply_runtime(kSharedTable);
        else apply_default(kSharedDefault, std::size(kSharedDefault));
      }
    }

    // PC behaviour of the wheel beyond the plain bindings: in the open weapon wheel it steps through
    // the slot (pad: D-pad), while aiming it zooms the scope (pad: left stick).
    if (wheel && context == InputContext::kOnFoot) {
      const bool up = key_down_[kWheelUpKey];
      if (out[int(O::kLB)]) {
        out[int(O::kWeaponNext)] = out[int(O::kWeaponPrevious)] = false;
        pulse_until_[int(up ? O::kDLeft : O::kDRight)] = now + std::chrono::milliseconds(80);
      } else if (out[int(O::kLT)]) {
        out[int(O::kWeaponNext)] = out[int(O::kWeaponPrevious)] = false;
        pulse_until_[int(up ? O::kLSUp : O::kLSDown)] = now + std::chrono::milliseconds(80);
      }
    }

    // Edge-triggered outputs: on the press only.
    auto pressed_now = [&](O o) {
      const int i = int(o);
      const bool fire = out[i] && !special_down_[i];
      special_down_[i] = out[i];
      return fire;
    };
    if (pressed_now(O::kWeaponNext)) PushWeaponRequest(kWeaponNext);
    if (pressed_now(O::kWeaponPrevious)) PushWeaponRequest(kWeaponPrevious);
    for (int k = 0; k < 9; ++k)
      if (pressed_now(O(int(O::kWeaponUnarmed) + k))) PushWeaponRequest(k + 1);
    if (pressed_now(O::kVehicleWeaponNext)) pulse_until_[int(O::kX)] = now + std::chrono::milliseconds(80);
    if (pressed_now(O::kAircraftWeaponNext)) pulse_until_[int(O::kDLeft)] = now + std::chrono::milliseconds(80);
    if (pressed_now(O::kScrollUp)) rs_pulse_y_ += INT16_MAX;
    if (pressed_now(O::kScrollDown)) rs_pulse_y_ -= INT16_MAX;

    // Bicycle: the pad pedals with A (hold = steady, taps = sprint) and the PC game pedals with W,
    // toggling fast pedalling with CapsLock. A tap of CapsLock toggles the mode; while it is on and
    // W is held, A is pressed and released ~6 times a second (the pad's sprint taps); otherwise
    // W holds A down (steady). Leaving the bicycle clears the toggle.
    const bool sprint_toggle = pressed_now(O::kBicycleSprintToggle);
    if (context != InputContext::kBicycle) {
      bicycle_sprint_ = false;
    } else {
      if (sprint_toggle) bicycle_sprint_ = !bicycle_sprint_;
      const bool pedal = out[int(O::kBicyclePedal)];
      out[int(O::kBicyclePedal)] = false;  // the pad output is kA, not an action of its own
      if (pedal) {
        if (!bicycle_sprint_) {
          out[int(O::kA)] = true;
        } else {
          constexpr auto kTap = std::chrono::milliseconds(80);
          if (bicycle_tap_start_ == decltype(bicycle_tap_start_){}) bicycle_tap_start_ = now;
          // A square wave: down for kTap, up for kTap (a fresh press every 160 ms).
          const auto phase = (now - bicycle_tap_start_) % (kTap * 2);
          out[int(O::kA)] = phase < kTap;
        }
      } else {
        bicycle_tap_start_ = {};
      }
    }
    for (int k = 0; k < 3; ++k)
      if (pressed_now(O(int(O::kSwitchMichael) + k)) && switch_start_ == decltype(switch_start_){}) {
        switch_target_ = k;
        switch_start_ = now;
      }
    for (int i = 0; i < kOutCount; ++i)
      if (pulse_until_[i] > now) out[i] = true;

    // The console's switch: hold D-pad down (character wheel), push the right stick at the character
    // (Michael left, Franklin up, Trevor right), let go.
    if (switch_start_ != decltype(switch_start_){}) {
      const auto t = now - switch_start_;
      if (t < std::chrono::milliseconds(300)) {
        out[int(O::kDDown)] = true;
      } else if (t < std::chrono::milliseconds(600)) {
        out[int(O::kDDown)] = true;
        switch_stick_x_ = switch_target_ == 0 ? -INT16_MAX : switch_target_ == 2 ? INT16_MAX : 0;
        switch_stick_y_ = switch_target_ == 1 ? INT16_MAX : 0;
      } else if (t < std::chrono::milliseconds(700)) {
        switch_stick_x_ = switch_stick_y_ = 0;  // released
      } else {
        switch_start_ = {};
      }
    }

    const uint16_t bits[] = {X_INPUT_GAMEPAD_A, X_INPUT_GAMEPAD_B, X_INPUT_GAMEPAD_X, X_INPUT_GAMEPAD_Y,
                             X_INPUT_GAMEPAD_LEFT_SHOULDER, X_INPUT_GAMEPAD_RIGHT_SHOULDER,
                             X_INPUT_GAMEPAD_LEFT_THUMB, X_INPUT_GAMEPAD_RIGHT_THUMB, X_INPUT_GAMEPAD_BACK,
                             X_INPUT_GAMEPAD_START, X_INPUT_GAMEPAD_DPAD_UP, X_INPUT_GAMEPAD_DPAD_DOWN,
                             X_INPUT_GAMEPAD_DPAD_LEFT, X_INPUT_GAMEPAD_DPAD_RIGHT};
    for (int i = int(O::kA); i <= int(O::kDRight); ++i)
      if (out[i]) *buttons |= bits[i];
    if (out[int(O::kBothSticks)]) *buttons |= X_INPUT_GAMEPAD_LEFT_THUMB | X_INPUT_GAMEPAD_RIGHT_THUMB;
    *lt = out[int(O::kLT)] ? 0xFF : 0;
    *rt = out[int(O::kRT)] ? 0xFF : 0;
    if (out[int(O::kLSLeft)]) *lx -= INT16_MAX;
    if (out[int(O::kLSRight)]) *lx += INT16_MAX;
    if (out[int(O::kLSUp)]) *ly += INT16_MAX;
    if (out[int(O::kLSDown)]) *ly -= INT16_MAX;
    if (out[int(O::kRSUp)]) rs_pulse_y_ += INT16_MAX;
    if (out[int(O::kRSDown)]) rs_pulse_y_ -= INT16_MAX;
    if (out[int(O::kRSLeft)]) rs_pulse_x_ -= INT16_MAX;
    if (out[int(O::kRSRight)]) rs_pulse_x_ += INT16_MAX;
  }

  void QueueMouseCaptureUpdate(bool should_capture) {
    mouse_capture_requested_.store(should_capture, std::memory_order_relaxed);
    bool already_queued = false;
    if (!mouse_capture_update_queued_.compare_exchange_strong(already_queued, true)) {
      return;
    }
    std::lock_guard lock(state_mutex_);
    if (!attached_window_) {
      mouse_capture_update_queued_.store(false, std::memory_order_relaxed);
      return;
    }
    attached_window_->app_context().CallInUIThreadDeferred([this] {
      mouse_capture_update_queued_.store(false, std::memory_order_relaxed);
      ApplyMouseCaptureFromUIThread();
    });
  }

  void ApplyMouseCaptureFromUIThread() {
    rex::ui::Window* window = attached_window_;
    if (!window) {
      return;
    }
    bool should_capture = mouse_capture_requested_.load(std::memory_order_relaxed);
    if (should_capture == mouse_captured_) {
      return;
    }
    if (!should_capture) {
      ReleaseMouseCaptureFromUIThread(window);
      return;
    }
    mouse_captured_ = true;
    precapture_cursor_visibility_ = window->GetCursorVisibility();
    window->SetCursorVisibility(rex::ui::Window::CursorVisibility::kHidden);
    window->CaptureMouse();
    relative_mouse_mode_ = window->SetRelativeMouseMode(true);
    if (!relative_mouse_mode_) {
      REXLOG_WARN("Pointer lock unavailable, mouse look falls back to recentering the cursor");
    }
    std::lock_guard lock(state_mutex_);
    mouse_dx_ = 0.0f;
    mouse_dy_ = 0.0f;
  }

  void ReleaseMouseCaptureFromUIThread(rex::ui::Window* window) {
    if (!mouse_captured_) {
      return;
    }
    mouse_captured_ = false;
    window->SetCursorVisibility(precapture_cursor_visibility_);
    window->SetRelativeMouseMode(false);
    relative_mouse_mode_ = false;
    window->ReleaseMouse();
  }

  void RecenterCursorFromUIThread(int32_t x, int32_t y) {
    rex::ui::Window* window = attached_window_;
    if (!window) {
      return;
    }
    int32_t width = int32_t(window->GetActualPhysicalWidth());
    int32_t height = int32_t(window->GetActualPhysicalHeight());
    if (width <= 0 || height <= 0) {
      return;
    }
    if (std::abs(x - width / 2) < width / 4 && std::abs(y - height / 2) < height / 4) {
      return;
    }
    int32_t center_x = 0;
    int32_t center_y = 0;
    if (window->WarpMouseToCenter(center_x, center_y)) {
      prev_mouse_x_ = center_x;
      prev_mouse_y_ = center_y;
    }
  }

  void DetachFromWindow() {
    rex::ui::Window* window = attached_window_;
    if (!window) {
      return;
    }
    window->app_context().CallInUIThreadSynchronous([this, window] {
      {
        std::lock_guard lock(state_mutex_);
        attached_window_ = nullptr;
      }
      if (mouse_capture_update_queued_.load(std::memory_order_relaxed)) {
        window->app_context().ExecutePendingFunctionsFromUIThread();
      }
      ReleaseMouseCaptureFromUIThread(window);
      window->RemoveInputListener(this);
      window->RemoveListener(this);
    });
  }

  // Only the UI thread writes it, so only guest thread access needs the lock.
  rex::ui::Window* attached_window_ = nullptr;

  std::mutex state_mutex_;
  bool key_down_[256] = {};
  int32_t wheel_accum_ = 0;
  int32_t rs_pulse_y_ = 0;
  std::chrono::steady_clock::time_point pulse_until_[kOutCount] = {};
  bool special_down_[kOutCount] = {};
  int32_t rs_pulse_x_ = 0;
  std::chrono::steady_clock::time_point switch_start_{};
  int switch_target_ = 0;
  int32_t switch_stick_x_ = 0, switch_stick_y_ = 0;

  // Bicycle pedalling: CapsLock toggles fast pedalling (A taps while W is held); otherwise W holds
  // A down (steady). Cleared when leaving the bicycle.
  bool bicycle_sprint_ = false;
  std::chrono::steady_clock::time_point bicycle_tap_start_{};

  float mouse_dx_ = 0.0f;
  float mouse_dy_ = 0.0f;
  MouseStick mouse_stick_;
  std::chrono::steady_clock::time_point mouse_polled_{};

  int32_t prev_mouse_x_ = 0;
  int32_t prev_mouse_y_ = 0;
  bool mouse_captured_ = false;
  bool relative_mouse_mode_ = false;
  rex::ui::Window::CursorVisibility precapture_cursor_visibility_ =
      rex::ui::Window::CursorVisibility::kVisible;

  std::atomic<bool> mouse_capture_requested_{false};
  std::atomic<bool> mouse_capture_update_queued_{false};
  std::atomic<bool> has_focus_{true};

  std::queue<X_INPUT_KEYSTROKE> keystroke_queue_;
  uint32_t packet_number_ = 0;
};

std::unique_ptr<rex::input::InputDriver> CreateDriver() { return std::make_unique<PcInputDriver>(); }

void InjectKey(uint16_t virtual_key, bool down) {
  if (auto* d = g_driver.load()) d->Inject(virtual_key, down);
}
void InjectMouseMotion(float dx, float dy) {
  if (auto* d = g_driver.load()) d->InjectMotion(dx, dy);
}
void InjectMouseWheel(int32_t delta) {
  if (auto* d = g_driver.load()) d->InjectWheel(delta);
}
void InjectFocus(bool focused) {
  if (auto* d = g_driver.load()) d->InjectFocusState(focused);
}

}  // namespace gtav::native::pc
