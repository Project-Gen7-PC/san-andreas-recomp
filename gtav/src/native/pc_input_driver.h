// gtav - the PC keyboard/mouse -> Xbox 360 pad mapping, owned entirely by the shell.
//
// This replaces the SDK's mnk_pc_layout scheme (mnk_pc_layout / MapPcLayout / SetContextBindings /
// InputContext / PadOutput / MouseStick, which lived in the SDK patch). The shell now owns the whole
// mapping: the raw key/mouse state, the one-to-one PC key tables (see controls.cpp), the context
// (on foot / vehicles / aircraft / sub / parachute / pause menu) and the mouse -> right stick
// conversion. The SDK only supplies the InputDriver base class, the X_INPUT types and the window
// listener interfaces.
//
// The driver is a synthetic device (like the SDK's mnk driver was): it enumerates one device, the
// game polls GetDeviceState, and the shell's renderer.cpp / pc_controls.cpp feed it through the free
// Inject* / Set* functions below. On Windows the renderer's Win32 window injects the raw input; on
// the other platforms the driver attaches to the SDK window and listens to its SDL events.
#pragma once

#include <rex/input/input_driver.h>
#include <rex/input/input.h>
#include <rex/ui/window.h>
#include <rex/ui/window_listener.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

namespace gtav::native::pc {

// What the player is doing, as the title sees it: picks the PC layout's key table. Same order as the
// SDK's InputContext used to be, so the shell's controls.cpp tables keep their indices.
enum class InputContext : int {
  kOnFoot, kCar, kBike, kBicycle, kAircraft, kBoat, kSub, kParachute, kFrontend
};

// What a key binding drives: a pad control, or (past kRSRight) an action the driver or the title
// performs. Order is part of the API (the title's saved bindings use the names, not the values).
enum class PadOutput : int {
  kA, kB, kX, kY, kLB, kRB, kL3, kR3, kBack, kStart, kDUp, kDDown, kDLeft, kDRight,
  kLT, kRT, kLSLeft, kLSRight, kLSUp, kLSDown, kRSUp, kRSDown, kRSLeft, kRSRight, kBothSticks,
  kWeaponNext, kWeaponPrevious,
  kWeaponUnarmed, kWeaponMelee, kWeaponShotgun, kWeaponHeavy, kWeaponSpecial, kWeaponPistol,
  kWeaponSmg, kWeaponRifle, kWeaponSniper,
  kSwitchMichael, kSwitchFranklin, kSwitchTrevor,
  kVehicleWeaponNext, kAircraftWeaponNext, kScrollUp, kScrollDown,
  kBicyclePedal,        // hold: the pad's A (steady pedalling); the driver turns it into A taps for sprint
  kBicycleSprintToggle, // CapsLock: toggles fast pedalling (A taps)
  kCount
};

// PC actions the console pad has no button for, carried out by the title: the next request, or 0.
// 1-9 = weapon category key, kWeaponNext / kWeaponPrevious = mouse wheel, kSwitch* = F5-F7.
constexpr int kWeaponNext = 100, kWeaponPrevious = 101;

// What the player is doing, as the title sees it: picks the PC layout's key table. Any thread.
void SetInputContext(InputContext context);
InputContext GetInputContext();
// The same without the pause menu: what the player is doing in the world.
InputContext GetGameplayContext();
// Pause menu / frontend open (scripts stop while paused, so the title reports it separately).
void SetFrontendActive(bool active);

// Bindings of one InputContext (as int), or of everything but the pause menu (table 9). Keys: the
// keybind syntax ("Shift", "LMB", "WheelUp", "Ctrl+X", alternatives comma-separated). Replaces the
// built-in PC defaults for that table. Any thread.
void SetContextBindings(int table, std::vector<std::pair<std::string, PadOutput>> binds);
// Mouse look per context: sensitivity factor (0 = unchanged) and inverted vertical axis.
void SetMouseOptions(InputContext context, float scale, bool invert);

// Input from a window the driver is not attached to (the title's own game window, e.g. a Win32
// window on Windows): virtual-key codes (mouse buttons are VK_LBUTTON/RBUTTON/MBUTTON), relative
// mouse motion in pixels, wheel in WHEEL_DELTA units (120 a detent), focus. Any thread.
void InjectKey(uint16_t virtual_key, bool down);
void InjectMouseMotion(float dx, float dy);
void InjectMouseWheel(int32_t delta);
void InjectFocus(bool focused);

int TakeWeaponRequest();

// The driver as an InputDriver for the title's input factory.
std::unique_ptr<rex::input::InputDriver> CreateDriver();

}  // namespace gtav::native::pc
