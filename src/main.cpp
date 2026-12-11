#include "ui/AppWindow.hpp"

#include <filesystem>
#include <iostream>

int main(int argc, char** argv) {
    bto::AppWindow app;
    if (!app.init(1480, 900)) {
        std::cerr << "Failed to initialize Tunpo GUI window.\n";
        return 1;
    }

    std::filesystem::path initialFile;
    if (argc >= 2) {
        initialFile = argv[1];
    }
    return app.run(initialFile);
}
