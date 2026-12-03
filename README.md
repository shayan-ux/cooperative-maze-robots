# Cooperative Maze Exploration with e-puck Robots

A 2025 digital control lab project in Webots. The assignment called for cooperative exploration across two maze zones. The supplied world demonstrates the first stage: one e-puck explores corridors using LiDAR, tracks candidate routes with GPS, and uses feedback from its compass and wheel encoders to move between junctions.

![Simulation recording at 08:30, showing an e-puck in the maze](docs/maze-demo.jpg)

*Frame from the original simulation recording at 08:30.*

## How the controller works

- **Route selection.** The controller samples forward, right, and left LiDAR sectors and considers passages with an average clearance above 0.20 m. It estimates the next position, tracks rounded GPS coordinates in a visited set, and records the route in a waypoint tree and a stack for depth-first backtracking.
- **Motion control.** The controller uses PID for heading changes and proportional heading correction for forward travel. Wheel encoders determine when a move reaches its target distance. A forward LiDAR clearance check can interrupt a move and trigger a new junction analysis.
- **Tile detection.** The controller averages three downward-facing ground sensors. The red-tile condition lights the LEDs and prints the robot position. The blue-boundary condition stops the robot.

## Run the simulation

1. Install [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a) and configure its Python interpreter. The controllers import the Webots-supplied Python API and the standard library.
2. Open [worlds/final_env.wbt](worlds/final_env.wbt) through **File → Open World**. On a first load, Webots may need internet access to fetch the Cyberbotics PROTOs and textures pinned to R2023b.
3. Press **Run** and watch the e-puck and the Webots console for passage, turn, obstacle, and tile diagnostics.

The assignment specified R2023b. The supplied world declares R2025a, while its external assets are pinned to R2023b.

## Project files

| Path | Role |
| --- | --- |
| [worlds/final_env.wbt](worlds/final_env.wbt) | Maze and the configured e-puck |
| [controllers/my_controller_zone_1](controllers/my_controller_zone_1) | Autonomous controller assigned by the world |
| [controllers/my_controller_zone_2](controllers/my_controller_zone_2) | Separate WASD teleoperation and LiDAR display prototype |
| [docs/maze-demo.jpg](docs/maze-demo.jpg) | Still from the 11-minute simulation recording |

## Demonstration scope

Sampled frames from the recording show one e-puck at different positions in the maze. The supplied world assigns only the Zone 1 controller. Zone 2 autonomy, inter-robot handoff, and combined map generation remain assignment goals. The recording provides a qualitative demonstration, with no measured coverage or collision rate. The included Python controllers were syntax-checked. A fresh Webots run remains unverified.

## Credits

2025 digital control lab team project by Shayan Dehestani and Mohammad Dehdehjani. The simulation world references Cyberbotics Webots assets, including the e-puck model textures and the Hokuyo LiDAR PROTO. The project archive does not include a team license.
