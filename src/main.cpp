#include "ui/App.hpp"

// Thin bootstrap. Everything real is in App / Shell / the core.
int main(int argc, char** argv) {
    return mannequin::App::create()->run(argc, argv);
}
