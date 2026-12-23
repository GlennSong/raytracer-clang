#include "script_assets.h"

#include "asset_root.h"
#include "../log.h"

#include <string>
#include <set>
#include <mutex>
#include <fstream>
#include <sstream>

namespace engine {

namespace {

// The union of every candidate list this engine used to carry. Order matters:
// an explicit path wins, then the asset root, then the run-from-build/ variant,
// then level-relative.
//
// When an asset root is set (a sandboxed bundle — see asset_root.h) the
// root-prefixed forms are tried FIRST: inside a bundle the bare relative paths
// cannot resolve, and letting them lose silently is what turns a packaging
// mistake into a mystery. With no root set, assetPath is the identity and this
// list is exactly what it always was.
std::vector<std::string> candidates(const std::string& file,
                                    const std::string& levelDir) {
    std::vector<std::string> out;
    if (!assetRoot().empty()) {
        out.push_back(assetPath(file));
        out.push_back(assetPath("assets/scripts/" + file));
    }
    out.push_back(file);
    out.push_back("assets/scripts/" + file);
    out.push_back("../assets/scripts/" + file);
    if (!levelDir.empty()) out.push_back(levelDir + "/" + file);
    return out;
}

}  // namespace

std::string resolveScriptPath(const std::string& file, const std::string& levelDir) {
    if (file.empty()) return {};
    for (const std::string& path : candidates(file, levelDir)) {
        std::ifstream f(path);
        if (f) return path;
    }
    return {};
}

std::string loadScriptCode(const std::string& file, const std::string& levelDir) {
    const std::string path = resolveScriptPath(file, levelDir);
    if (path.empty()) return {};
    std::ifstream f(path);
    if (!f) return {};
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

#ifdef RT_ENABLE_SCRIPTING
std::function<std::string(const std::string&)> makeModelFileSource(const std::string& levelDir) {
    return [levelDir](const std::string& name) -> std::string {
        std::vector<std::string> tries;
        if (!assetRoot().empty()) tries.push_back(assetPath("assets/models/" + name));
        tries.push_back("assets/models/" + name);
        tries.push_back("../assets/models/" + name);
        if (!levelDir.empty()) tries.push_back(levelDir + "/" + name);
        for (const std::string& path : tries) {
            std::ifstream f(path);
            if (f) return path;
        }
        return std::string();
    };
}

ScriptModuleSource makeModuleSource(const std::string& levelDir,
                                    std::vector<std::string>* touched) {
    return [levelDir, touched](const std::string& name, std::string& code,
                               std::string& resolvedPath) {
        // `name` arrives already validated as an identifier by the module loader
        // (script_modules.cpp), so appending ".lua" cannot escape the roots.
        resolvedPath = resolveScriptPath(name + ".lua", levelDir);
        if (resolvedPath.empty()) return false;
        code = loadScriptCode(name + ".lua", levelDir);
        if (code.empty()) return false;
        // Which candidate won depends on the working directory, so say it once —
        // a module resolving differently under the test binary than under the app
        // is otherwise invisible.
        // (once: a facade kit's pieces require the same module thousands of times over one city)
        static std::mutex m;
        static std::set<std::string> told;
        const std::lock_guard<std::mutex> lock(m);
        if (told.insert(resolvedPath).second) LOG_INFO << "require '" << name << "' -> " << resolvedPath;
        if (touched != nullptr) touched->push_back(resolvedPath);
        return true;
    };
}
#endif

}  // namespace engine
