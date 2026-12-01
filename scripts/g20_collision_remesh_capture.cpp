// Capture the exact pre-MCTS mesh from the pinned Linux CoACD 1.0.7 wheel.
// Build with -shared -fPIC -D_GLIBCXX_USE_CXX11_ABI=0 and -ldl.
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <string>

extern "C" void capture(void*, void*, double, double)
    asm("_ZN5coacd11SDFManifoldERNS_5ModelES1_dd");

extern "C" void capture(void* input, void* output, double scale, double level_set) {
    const char* library = std::getenv("COACD_CAPTURE_LIBRARY");
    const char* destination = std::getenv("COACD_CAPTURE_OBJ");
    if (!library || !destination) {
        std::fputs("Missing remesh capture paths\n", stderr);
        std::exit(64);
    }
    void* handle = dlopen(library, RTLD_NOW | RTLD_NOLOAD);
    if (!handle) {
        std::fprintf(stderr, "CoACD capture dlopen: %s\n", dlerror());
        std::exit(65);
    }
    auto remesh = reinterpret_cast<void (*)(void*, void*, double, double)>(
        dlsym(handle, "_ZN5coacd11SDFManifoldERNS_5ModelES1_dd"));
    auto save = reinterpret_cast<void (*)(void*, const std::string&)>(
        dlsym(handle, "_ZN5coacd5Model7SaveOBJERKSs"));
    if (!remesh || !save || remesh == &capture) {
        std::fputs("Pinned CoACD remesh or OBJ symbol unavailable\n", stderr);
        std::exit(66);
    }
    remesh(input, output, scale, level_set);
    save(output, std::string(destination));
    std::fprintf(stderr, "Captured CoACD input before MCTS: scale=%.17g isovalue=%.17g\n",
                 scale, level_set);
    std::fflush(nullptr);
    std::_Exit(0);
}
