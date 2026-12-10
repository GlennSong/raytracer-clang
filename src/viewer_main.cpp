#include "engine/asset_root.h"
#include "engine/application.h"
#include "engine/states/editor_state.h"
#include "game/arena_state.h"
#include "log.h"
#include <cstring>
#include <fstream>

using namespace engine;

int main(int argc, char** argv) {
    Application app;
    if (!app.initialize({1280, 720, "FPS Arena", "settings.json"},
                        createPlatformWindow())) {
        LOG_ERROR << "Failed to initialize application";
        return 1;
    }

    // Optional level path as the first arg. The viewer IS the game: it boots
    // straight into play (no editor or debug chrome — backtick opens the
    // debug overlay, Esc returns to edit mode). --edit starts in the editor;
    // --play is accepted for compatibility (it is the default now).
    std::string levelPath = "assets/levels/arena.json";
    bool startInPlay = true;
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--edit") == 0) startInPlay = false;
        else if (std::strcmp(argv[i], "--play") == 0) startInPlay = true;
        else levelPath = argv[i];
    }

    // Resolve the level the way the docs write it: a BARE NAME ("metropolis")
    // is looked up in assets/levels/ and its tests/ and labs/ folders; an existing path is taken as-is. A
    // level that resolves to nothing is a HARD ERROR — booting the empty
    // editor on a bad path used to SAVE an empty level to that literal path
    // on the play-toggle, silently creating a junk file that made every later
    // run "successfully" load an empty world ("there's nothing in that
    // scene"). Fail loud, up front, before any state exists to save.
    {
        auto exists = [](const std::string& p) { return std::ifstream(p).good(); };
        if (!exists(levelPath)) {
            // a bare name is looked up in the level folders: scenes, tests, labs (engine::levelFile, ADR-0671)
            const std::string byName = engine::levelFile(levelPath);
            if (!byName.empty()) levelPath = byName;
            else {
                LOG_ERROR << "Level not found: '" << levelPath << "' (looked in assets/levels/, tests/ and labs/)";
                return 1;
            }
        }
    }

    // The two modes construct each other through factories, so neither layer
    // hard-codes the other (the engine's editor never names game states).
    std::function<std::unique_ptr<AppState>(bool)> makePlay;
    std::function<std::unique_ptr<AppState>()> makeEditor;
    makeEditor = [&app, levelPath, &makePlay]() -> std::unique_ptr<AppState> {
        return std::make_unique<EditorState>(app.windowRef(), app.renderer(),
                                             levelPath, makePlay);
    };
    makePlay = [&app, levelPath, &makeEditor](bool fromHere) -> std::unique_ptr<AppState> {
        return std::make_unique<ArenaState>(app.windowRef(), app.renderer(),
                                            levelPath, makeEditor, nullptr, fromHere);
    };

    app.settings().setString("cameraMode", "fly");

    // Control channel (ADR-0078): the socket tools/viewer-mcp.py (or nc)
    // drives — on by default so an already-open viewer is always attachable;
    // RT_CONTROL=0 turns it off. `reload` rebuilds the mode we booted into.
    app.enableControlChannel([&app, startInPlay, &makePlay, &makeEditor]() {
        (void)app;
        return startInPlay ? makePlay(false) : makeEditor();
    });

    app.pushState(startInPlay ? makePlay(false) : makeEditor());

    app.run();
    return 0;
}
