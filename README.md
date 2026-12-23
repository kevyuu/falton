# Falton

**A 2D rigid-body physics engine and interactive scene editor, written in C++.**

Falton lets you run the same scene with four different spatial indexes. In **Phyvis**, you can build a mechanism, change how the engine finds collisions, and inspect the contacts and joints as it moves.

**[Windows x64 download · GitHub Releases](https://github.com/kevyuu/falton/releases)** &nbsp; · &nbsp; [Run a demo](#run-a-demo) &nbsp; · &nbsp; [Inside the engine](#inside-the-engine) &nbsp; · &nbsp; [Build from source](#build-from-source)

![Phyvis editing the Theo Jansen walking linkage, with the tool palette on the left and physics settings on the right](docs/phyvis.png)

## Run a demo

1. Download **Falton-Windows-x64.zip** from [Releases](https://github.com/kevyuu/falton/releases). Extract the entire archive into a writable folder. You need Windows x64 and an OpenGL 3.3 graphics driver.
2. Double-click **Phyvis.exe**. Keep the DLLs beside it.
3. Choose **Crank demo** on the welcome panel.
4. Click **Play**. Watch the connecting rod turn the crank's rotation into straight-line motion.
5. Click **Pause** and drag a box around a body. Expand its entry in **Falton Info** to inspect velocity, contacts, and joints. Click **Resume** to continue.

**Restart** resets the simulation and keeps it playing or paused. **Stop** returns to the original scene for editing. To inspect frame zero, enable **Physics Config → Start Paused** before clicking **Play**.

Scroll over the canvas to zoom, middle-drag to pan, or press **Home** to fit the scene. Use **Inspector** to toggle the right panel.

Choose **Theme** in the toolbar to switch between **Midnight**, **Ember**, and **Daylight**. The palette, canvas, and guides change together. Phyvis saves your choice in `phyvis-theme.txt` in the working directory when it is writable.

### Build a mechanism

While editing, choose a tool on the left, middle-click the canvas for the quick menu, or use a shortcut. Short windows show the tools as icons. Hover for their names and keys.

| Key | Tool | How to use it |
| --- | --- | --- |
| **V** | Select | Click a body center or drag a box. Hold Shift to extend the selection. |
| **H** | Pan | Drag with the left mouse button. |
| **B** | Add body | Choose a shape and body type. Drag a circle or box. For a polygon, click the corners and right-click to finish. |
| **C** | Add collider | Select one body first or right-click a body to target it. Drawing without a target starts a new body. |
| **J** | Add joint | Choose the joint type, pick two different bodies, then follow the anchor prompts. |
| **E** | Edit joint | Click a joint marker to edit its properties in the Inspector. |

Try drawing a static box and a dynamic circle. Choose **Add joint → Hinge**, click each body, then click the pivot point. Press **Space** to play or pause. In edit mode, **Esc** discards unfinished placement and returns to Select.

### Try a different scene

While editing, click **New project** (**New** on narrow windows) or press **Ctrl+N** to browse the starters. **Esc** or **Cancel** keeps your current scene. Save any changes before choosing a starter or **Blank project**.

**Domino demo**, **Theo Jansen demo**, and **Crank demo** are built into the executable and work without a `demo` folder. Each opens an editable copy. **Project → Save** writes a separate `.pvs` file in `./demo`. Use **Project → Open** to load saved projects and the other sample scenes.

| Project | What to look for |
| --- | --- |
| [BoxStack](demo/BoxStack.pvs) | Watch contacts settle as the stack comes to rest. |
| [Friction](demo/Friction.pvs) and [Restitution](demo/Restitution.pvs) | Compare sliding and bounce across bodies with different material properties. |
| [Dominos](demo/Dominos.pvs) | Follow a chain of impacts through the scene. |
| [RigidLiquid](demo/RigidLiquid.pvs) | Explore a dense collection of 561 rigid bodies. [Watch the recording](demogif/LIquid.gif) |
| [TheoJansen](demo/TheoJansen.pvs) | Watch the wheel drive the legs through each stride. |

<p align="center">
  <img src="demogif/Piston.gif" width="46%" alt="A rotating crank drives a piston back and forth">
  <img src="demogif/TheoJansen.gif" width="46%" alt="A Theo Jansen walking linkage driven by a central wheel">
</p>
<p align="center"><em>Two ways to turn rotation into motion. A slider crank drives a piston, while the Theo Jansen linkage traces a walking gait.</em></p>

## Inside the engine

### Engineering philosophy

Falton was also a personal experiment in writing C++ in a deliberately C-like style. I wanted to step outside my comfort zone and explore whether using fewer language abstractions could make engine development simpler and easier to reason about compared with my usual modern C++ approach.

This influenced several design decisions, including explicit memory management, custom containers, and manual initialization and shutdown routines.

The goal was to gain firsthand experience with the trade-offs between simplicity, control, safety, and maintainability.

### How much of the world moved?

A stack of resting boxes and a container of moving particles ask different things of a collision detector. Falton counts how many shapes moved during a step. Below a configurable threshold it queries the neighborhood of each moved shape. Otherwise it generates candidate pairs for the whole scene. Both paths feed the same [contact update code](Falton/src/collision/ftCollisionSystem.cpp).

To explore the trade-off, open **RigidLiquid**, choose **Dynamic BVH** under **Physics Config → Broadphase**, then start playback. Watch the step-time graph in **Falton Info**. Stop, switch to **Toroidal Grid**, and run the same scene again. The graph measures the entire physics step, including constraint solving.

| Stage | Implementation |
| --- | --- |
| Find potential collisions | [Dynamic BVH](Falton/src/collision/broadphase/ftDynamicBVH.cpp), [toroidal grid](Falton/src/collision/broadphase/ftToroidalGrid.cpp), [hierarchical grid](Falton/src/collision/broadphase/ftHierarchicalGrid.cpp), [quadtree](Falton/src/collision/broadphase/ftQuadTree.cpp), or [brute force](Falton/src/collision/broadphase/ftNSquaredBroadphase.cpp) |
| Compute contacts | [Circle and convex polygon collision tests](Falton/src/collision/ftManifoldComputer.cpp) produce contact points, normals, and penetration depths. |
| Group connected bodies | The [island system](Falton/src/dynamic/ftIslandSystem.cpp) groups bodies connected by contacts and joints so resting groups can sleep. |
| Solve constraints | The [iterative impulse solver](Falton/src/dynamic/ftConstraintSolver.cpp) reuses impulses from the previous step and resolves friction, restitution, and [five joint types](Falton/src/dynamic/ftJointSolver.cpp). |

Start a code walkthrough at [ftPhysicsSystem::step](Falton/src/dynamic/ftPhysicsSystem.cpp#L379) or see how [Phyvis](phyvis/phyvis.cpp) turns editable scenes into running simulations.

## Build from source

Use CMake 3.21 or newer and a C++14 compiler. The Windows editor uses the bundled GLFW x64 library, Dear ImGui, and gl3w. Install Visual Studio 2022 or newer with **Desktop development with C++** and the Windows SDK.

### Windows x64 · editor and engine

From the repository root in PowerShell, using the Visual Studio generator:

```powershell
cmake -S . -B build -A x64
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
Set-Location build/phyvis/Release
.\Phyvis.exe
```

CMake embeds [Dominos](demo/Dominos.pvs), [TheoJansen](demo/TheoJansen.pvs), and [SliderCrank](demo/SliderCrank.pvs) during the build. Launch from the executable's directory to find the other scenes in `./demo`. Save custom projects outside the build tree before rebuilding.

### Engine and tests only

The `falton` static library has no graphics dependency. On Linux with GCC:

```sh
cmake -S . -B build -DFALTON_BUILD_EDITOR=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

The [smoke tests](tests/smoke.cpp) cover gravity, region queries, and circle contacts. See [Packaging and releases](docs/releases.md) for the Windows ZIP and GitHub Actions workflow.

## Credits

Built by Kevin Yudi Utama. Physics references include Box2D, Chipmunk, and Bullet. Falton's original code is available under the [MIT License](LICENSE). See [third-party notices](THIRD_PARTY.md) for the bundled components.
