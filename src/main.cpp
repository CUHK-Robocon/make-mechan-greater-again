#include "ui/AppWindow.hpp"

#include <filesystem>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
    bto::AppWindow app;
    if (!app.init(1480, 900)) {
        std::cerr << "Failed to initialize MechKit GUI window.\n";
        return 1;
    }

    std::vector<std::filesystem::path> initialFiles;
    for (int i = 1; i < argc; ++i) {
        if (argv[i] && argv[i][0] != '\0') {
            initialFiles.emplace_back(argv[i]);
        }
    }
    return app.run(initialFiles);
}
