# Soccer Simulator

A Qt5-based soccer simulation application with Eigen3 for mathematical computations.

## Dependencies

- **Qt5** (Core, Widgets, Gui)
- **Eigen3** (Linear algebra library)
- **CMake** (>= 3.10)
- **GCC** or **Clang** with C++17 support

## Build Instructions

### 1. Install Dependencies

```bash
# Ubuntu/Debian
sudo apt-get install qt5-default libeigen3-dev cmake build-essential

# Or for newer Ubuntu versions:
sudo apt-get install qtbase5-dev libeigen3-dev cmake build-essential
```

### 2. Build the Project

```bash
mkdir build
cd build
cmake ..
make -j4
```

### 3. Run the Application

```bash
./soccer_simulator
```

## VS Code Setup

The project includes complete VS Code configuration for:

- **IntelliSense** for Qt5 and Eigen3
- **Build tasks** (Ctrl+Shift+P → "Tasks: Run Build Task")
- **Debug configuration** (F5 to debug)

### Required VS Code Extensions

- C/C++ (Microsoft)
- CMake Tools (Microsoft)
- C/C++ Extension Pack (Microsoft)

### Optional but Recommended

- clangd (for better IntelliSense)

## Project Structure

```
SoccerSimulator/
├── CMakeLists.txt          # Build configuration
├── main.cpp                # Application entry point
├── config/
│   └── include/
│       └── config.h        # Configuration headers
├── graphics/
│   ├── include/
│   │   └── graphics.h      # Graphics headers
│   └── src/
│       └── graphics.cpp    # Graphics implementation
├── build/                  # Build directory (auto-generated)
└── .vscode/                # VS Code configuration
    ├── c_cpp_properties.json
    ├── settings.json
    ├── tasks.json
    └── launch.json
```

## Features

- **Qt5 GUI Framework**: Modern cross-platform GUI
- **Eigen3 Math Library**: High-performance linear algebra
- **CMake Build System**: Cross-platform build configuration
- **VS Code Integration**: Complete IDE setup with IntelliSense
- **Debug Support**: GDB integration for debugging

## Development

### Building from VS Code

1. Open the project folder in VS Code
2. Press `Ctrl+Shift+P` and run "CMake: Configure"
3. Press `Ctrl+Shift+B` to build
4. Press `F5` to debug

### IntelliSense Setup

The project includes comprehensive IntelliSense configuration for:
- Qt5 headers and classes
- Eigen3 mathematical types
- Standard C++ library
- Project-specific headers

If IntelliSense isn't working:
1. Restart the C++ extension: `Ctrl+Shift+P` → "C/C++: Restart IntelliSense Server"
2. Ensure the build directory exists and `compile_commands.json` is generated
3. Check that Qt5 and Eigen3 are installed system-wide

## Example Code

The main.cpp includes a basic example showing:
- Qt5 window creation
- Eigen3 vector operations
- Signal-slot connections
- Basic UI layout

```cpp
#include <QApplication>
#include <Eigen/Dense>

// Eigen example
Eigen::Vector3d vec(1.0, 2.0, 3.0);
std::cout << "Vector: " << vec.transpose() << std::endl;

// Qt example
QApplication app(argc, argv);
QMainWindow window;
window.show();
```

## Troubleshooting

### Qt5 Not Found
```bash
# Install Qt5 development packages
sudo apt-get install qtbase5-dev qt5-qmake

# Or set Qt5_DIR manually
export Qt5_DIR=/usr/lib/x86_64-linux-gnu/cmake/Qt5
```

### Eigen3 Not Found
```bash
# Install Eigen3
sudo apt-get install libeigen3-dev

# Or set EIGEN3_ROOT manually
export EIGEN3_ROOT=/usr/include/eigen3
```

### IntelliSense Issues
- Ensure `compile_commands.json` exists in build/
- Check include paths in `.vscode/c_cpp_properties.json`
- Try using clangd extension instead of C/C++ extension