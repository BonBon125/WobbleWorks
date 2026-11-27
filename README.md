# Physics Sandbox (for kids 6–12)

A drag-and-drop 2D physics playground. C++20, CMake, SDL2 only.
The physics engine (rigid bodies, SAT collisions, sequential impulse solver,
springs, pulleys, hinges, mouse joint) is written from scratch in `src/physics`.

## Build (Ubuntu)
    sudo apt install -y build-essential cmake libsdl2-dev
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build -j$(nproc)
    ./build/sandbox

## Modes
* **BUILD** – gravity off. Place BOX / PLANK / BALL / TRI / HEX made of
  WOOD, RUBBER, ICE or LEAD (or FIXED to the world). Parts snap to a grid and
  onto each other. SPRING / PULLEY / PIN tools connect things. UNDO / REDO.
* **PLAY** – gravity on. Drag anything with the mouse (tractor beam) and fling it.
  Big impacts make stars, squash the shapes and play a pitched sound.

## Keys
SPACE play/build · Ctrl+Z / Ctrl+Y undo/redo · wheel size · Q/E rotate ·
right-click delete · R restart (play) · F faces · 1/2/3 example scenes ·
wheel over a spring: stiffness (Shift = damping)
