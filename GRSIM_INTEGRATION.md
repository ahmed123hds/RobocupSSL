# grSim Integration Guide

## What's Been Done

✅ **Network layer created**: `UDPSocket` class for UDP communication
✅ **grSim bridge created**: `GrSimBridge` class to interface with grSim
✅ **Protobuf files**: Compiled SSL protocol messages
✅ **CMake updated**: Added network and protobuf dependencies

## How to Use

### 1. Build the project
```bash
cd /home/filliones/Downloads/Work/Robocup\ \(SSL\)/SoccerSimulator/build
cmake ..
make
```

### 2. Run grSim
In a separate terminal:
```bash
cd /home/filliones/Downloads/Work/grSim/bin
./grSim
```

### 3. Test Integration

Create a simple test in `main.cpp`:

```cpp
#include "GrSimBridge.h"
#include <iostream>
#include <thread>
#include <chrono>

int main() {
    GrSimBridge bridge;

    if (!bridge.init()) {
        std::cerr << "Failed to initialize grSim bridge" << std::endl;
        return 1;
    }

    std::cout << "Connected to grSim!" << std::endl;

    // Main loop
    while (true) {
        // Receive vision data
        if (bridge.receiveVision()) {
            // Get yellow robot 0 position
            Eigen::Vector3d pose;
            if (bridge.getRobotPose(0, true, pose)) {
                std::cout << "Robot 0: x=" << pose.x()
                          << " y=" << pose.y()
                          << " theta=" << pose.z() << std::endl;
            }
        }

        // Send command: move forward at 1 m/s
        bridge.sendCommand(0, true, 1.0, 0.0, 0.0);

        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }

    return 0;
}
```

### 4. Integration with Your Trajectory Planner

Modify `TrajactoryDemo` to use real robot positions from grSim:

```cpp
class TrajectoryDemo : public Graphics {
private:
    GrSimBridge grsim;

public:
    TrajectoryDemo() {
        grsim.init();
        // ... rest of initialization
    }

    void updateTrajectory() {
        // Get real robot position from grSim
        grsim.receiveVision();
        Eigen::Vector3d realPose;
        if (grsim.getRobotPose(0, true, realPose)) {
            // Update config with real position
            std::vector<Eigen::Vector3d> robPos = config_.getRobotPos();
            robPos[0] = realPose;
            config_.setRobotPos(robPos);
        }

        // Run your trajectory planner
        trap.trapazoidProfile(wayPoints, 0);

        // Get planned velocity
        std::vector<Eigen::Vector3d> robVel = config_.getRobotVel();
        Eigen::Vector2d vel = robVel[0].head<2>();

        // Send to grSim
        grsim.sendCommand(0, true, vel.x(), vel.y(), 0.0);

        update();
    }
};
```

## grSim Network Protocol

- **Command Port**: 20011 (UDP) - Send robot commands
- **Vision Port**: 10006 (UDP) - Receive SSL-Vision data

## Coordinates

- grSim uses **millimeters**, converted to meters in bridge
- Origin at field center
- X-axis: field length
- Y-axis: field width

## Next Steps

1. ✅ Build project with network support
2. ✅ Run grSim
3. ⏳ Test simple velocity command
4. ⏳ Integrate with your trajectory planner
5. ⏳ Watch robot follow spline path in grSim!

## Troubleshooting

**"Failed to bind vision socket"**:
- Another program is using port 10006
- Try: `sudo netstat -tulpn | grep 10006`

**"No vision data"**:
- Check grSim is running
- Enable vision in grSim menu

**Robot not moving**:
- Check robot ID matches (0-15)
- Check team color (yellow/blue)
- Commands are in m/s
