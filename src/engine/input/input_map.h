#ifndef RAYTRACER_ENGINE_INPUT_MAP_H
#define RAYTRACER_ENGINE_INPUT_MAP_H

#include "../../rt_math.h"
#include "../../renderer/event.h"
#include "../../renderer/gamepad.h"

#include <array>
#include <string>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace engine {

// Named input actions decoupled from physical keys. Systems ask for
// "move_forward" or "pause" rather than KeyCode::W or KeyCode::Space, and the
// bindings live in a data-driven table (settable from Settings/config). This
// retires the hardcoded keybindings in DevControlSystem and is the layer the
// fly camera (ROADMAP 2.2) builds on.
//
// Two flavours of action:
//   - Buttons: digital. Query held() for continuous "is down", or the per-frame
//     edges pressed()/released() for discrete reactions.
//   - Axes: analog in [-1, 1], summed from held keys with per-key scales (e.g.
//     W = +1, S = -1 -> "move_forward").
//
// Backend-neutral: driven entirely by our own Event/KeyCode types, so it is
// testable without a window. Application feeds it: beginFrame() once per frame,
// then processEvent() for each event, before systems run.
// WHICH MODE AN ACTION BELONGS TO (Glenn, 2026-09-18: "There seems like a
// separation of concerns exist for in vehicle vs on foot"). Space is jump on
// foot and brake in a car; T is teleport on foot and flip in a car. Those are
// not collisions, they are one key meaning different things in different
// modes -- and until now nothing SAID that: both handlers fired and only their
// own guards kept them apart. With a context, only the active mode's action
// resolves, and a genuine clash (two actions, one key, SAME mode) is what gets
// reported.
//
// CAMERA is the view's own movement and look (the fly camera's axes, which also walk the player): like Always, except
// that a LAYER over the top (below) takes it away.
enum class InputContext : uint8_t { Always, OnFoot, InVehicle, Camera };
const char* inputContextName(InputContext c);

class InputMap {
public:
    // --- Binding configuration ---
    void bindButton(const std::string& action, KeyCode key);
    void bindButton(const std::string& action, MouseButton button);
    void bindButton(const std::string& action, GamepadButton button);
    void bindButton(const std::string& action, XrButton button);  // pinch etc.
    // A TRIGGER as a button (pressed past half way): fire on RT, the controller's convention.
    void bindButton(const std::string& action, GamepadAxis trigger);
    void bindAxis(const std::string& axis, KeyCode key, Real scale);
    // Bind an analog gamepad axis (stick/trigger) to a named axis. Bindings are
    // device-relative ("left stick X"); the player layer routes a hardware pad
    // to the owning slot (ADR-0010).
    void bindAxis(const std::string& axis, GamepadAxis gamepadAxis, Real scale);

    // Below which magnitude a stick axis reads as zero (rescaled beyond it).
    void setDeadzone(Real value);

    // Same, but from a string key name (e.g. "Space", "W") so bindings can come
    // from Settings or a config file. Returns false (and binds nothing) if the
    // name is unrecognized.
    bool bindButtonByName(const std::string& action, const std::string& keyName);
    bool bindAxisByName(const std::string& axis, const std::string& keyName,
                        Real scale);

    void clearBindings();

    // WHO ELSE HAS THIS KEY. Eight keys in this engine already carry two or
    // three actions (F is cam_detach AND editor_frame; Space is drive_brake AND
    // player_jump), and that works only because their owners are never active
    // at once -- an accident that holds, not a rule that is enforced. Nothing
    // warned when a NINTH was added: binding E to transit_board beside
    // elevator_call silently let a passing bus capture the player, which then
    // beat the fast-travel key (Glenn, 2026-09-18: "This is the fourth time
    // today. Why does it keep breaking??").
    //
    // So: every binding is reported, and a clash is logged at startup where it
    // can be seen, rather than discovered from the far end of a bug.
    std::vector<std::string> actionsFor(KeyCode key) const;

    // Tag an action with the mode it belongs to (untagged = Always).
    void setActionContext(const std::string& action, InputContext c);
    InputContext actionContext(const std::string& action) const;
    // The mode the player is in. Only actions of this context (or Always)
    // answer held/pressed/released.
    void setContext(InputContext c) { context_ = c; }
    InputContext context() const { return context_; }
    // INPUT LAYERS (ADR-0248): a screen that takes the controls -- the map -- pushes a layer, and while one is up the
    // body's actions (OnFoot, InVehicle) and the view's (Camera) go dead: the stick pans the map instead of walking
    // the player under it. An action tagged with a layer answers only while that layer is the top one. Always
    // actions (the tool slots, quit, the overlay) answer whatever is up.
    void pushLayer(const std::string& layer);
    void popLayer(const std::string& layer);   // (wherever it is in the stack)
    bool layerUp() const { return !layers_.empty(); }
    const std::string& topLayer() const;
    void setActionLayer(const std::string& action, const std::string& layer);
    // Keys whose actions can fire TOGETHER: same context, or one of them
    // Always. Shared keys split across OnFoot/InVehicle are deliberate and
    // are not listed (nor are a layer's against the body's: never live at once).
    std::vector<std::string> collisions() const;
    // Every (key, actions) pair, sorted, for `keys?` and for tests.
    std::vector<std::pair<std::string, std::vector<std::string>>> bindingReport() const;

    // --- Per-frame lifecycle (driven by Application) ---
    void beginFrame();                      // clears this frame's pressed/released
    void processEvent(const Event& event);  // keyboard/mouse held + edge state
    // While a UI text field owns the keyboard, key presses are TEXT, not
    // actions: a comma typed into the Teleport paste box halved the sim
    // speed (sim_slower) and the setting persisted — "the player and the
    // car move sluggish". Releases still clear held state.
    void setTextInputCaptured(bool captured);
    // THE INPUT LOCK's helpers (Application, `input lock`): let go of everything held (a key or button down as the lock
    // came on would stay down, its release never heard), and hold a source again without a press edge (a scripted
    // `hold` survives the window losing focus, which lets go of everything)
    // (the pad's last frame too: else the locked frames' empty pad reads as a release edge of what was held)
    void releaseAllHeld() {
        heldSources.clear();
        prevGamepadButtons.fill(false);
        prevTriggers.fill(false);
    }
    void keepHeldKey(KeyCode key) { heldSources.insert(encodeKey(key)); }
    void keepHeldMouse(MouseButton button) { heldSources.insert(encodeMouse(button)); }
    bool textInputCaptured() const { return textCaptured; }
    // Polled gamepad snapshot for this map's assigned device. Derives button
    // edges by diffing against the previous frame and stores deadzoned axis
    // values. Pass a disconnected state to clear (e.g. on unassign).
    void updateGamepad(const GamepadState& pad);

    // A press made by code (a tool cycle stepping to the next slot): `action` reads as pressed for the whole NEXT
    // frame, whatever order the systems run in.
    void injectPress(const std::string& action) { injectedNext_.insert(action); }
    // WHICH DEVICE the player is using: the last one that pressed something (or moved a stick past half way).
    // Prompts show its buttons -- "E" on the keyboard, "X" on a controller.
    bool gamepadInUse() const { return gamepadLast_; }

    // --- Queries ---
    bool held(const std::string& action) const;      // currently down
    bool pressed(const std::string& action) const;   // went down this frame
    bool released(const std::string& action) const;  // went up this frame
    Real axis(const std::string& name) const;        // summed, clamped [-1, 1]

    // One row per (action, physical input) pair — the whole live keymap, for
    // the debug overlay's Controls table. `input` is a display name ("Space",
    // "Pad B", "Mouse Left", "Pad LeftX"); axes carry their per-input scale so
    // the table can show W(+)/S(-). Sorted by input then action, so every
    // multi-action key sits on adjacent rows (that adjacency is how the
    // overlay spots binding collisions).
    struct BindingDesc {
        std::string action;
        std::string input;
        bool isAxis = false;
        Real scale = 0;    // axis contributions only; 0 for buttons
    };
    std::vector<BindingDesc> listBindings() const;

private:
    // An axis contribution is either a digital source (held → +scale) or an
    // analog gamepad axis (+scale * value).
    struct AxisContribution {
        enum class Kind { Digital, Gamepad } kind;
        int source;   // Digital: encoded source; Gamepad: GamepadAxis index
        Real scale;
    };

    static int encodeKey(KeyCode key);
    static int encodeMouse(MouseButton button);
    static int encodeGamepadButton(GamepadButton button);
    static int encodeXrButton(XrButton button);
    Real applyDeadzone(Real value) const;
    bool anyBoundSourceIn(const std::string& action,
                          const std::unordered_set<int>& sources) const;

    std::unordered_map<std::string, std::vector<int>> buttons;
    std::unordered_map<std::string, InputContext> actionContext_;
    InputContext context_ = InputContext::OnFoot;
    std::vector<std::string> layers_;                              // the stack, top last
    std::unordered_map<std::string, std::string> actionLayer_;     // action -> the layer it belongs to
    bool live(const std::string& action) const;
    std::unordered_map<std::string, std::vector<AxisContribution>> axes;

    std::unordered_set<int> heldSources;
    std::unordered_set<int> pressedSources;
    bool textCaptured = false;   // setTextInputCaptured: a UI text field owns the keys
    std::unordered_set<int> releasedSources;

    std::array<bool, GAMEPAD_BUTTON_COUNT> prevGamepadButtons{};
    std::array<bool, 2> prevTriggers{};
    std::unordered_set<std::string> injectedNext_, injectedNow_;
    bool gamepadLast_ = false;
    std::array<Real, GAMEPAD_AXIS_COUNT> gamepadAxisValues{};
    Real deadzone = 0.15;
};

// Canonical name <-> KeyCode mapping for data-driven bindings. Names match the
// KeyCode enumerator spelling ("A", "Space", "LeftShift", "Comma", ...).
// keyCodeFromName returns KeyCode::Unknown if the name is unrecognized.
KeyCode keyCodeFromName(const std::string& name);
const char* keyCodeName(KeyCode key);


}  // namespace engine

#endif
