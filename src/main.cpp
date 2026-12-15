#include "ui/App.hpp"
#include "ui/Timing.hpp"

// Thin bootstrap. Everything real is in App / Shell / the core.
int main(int argc, char** argv) {
    mannequin::startup_mark("main");
    return mannequin::App::create()->run(argc, argv);
}
