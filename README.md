# Falton

**A 2D rigid-body physics engine and interactive scene editor, written in C++.**

I built Falton as my [final project in Informatics](docs/Falton-final-project-EN.pdf) at Institut Teknologi Bandung. I wanted to compare four ways to find potential collisions in the same scene.

In **Phyvis**, you can build a mechanism, switch between spatial indexes, and inspect contacts and joints as the mechanism moves.

**[Windows x64 download · GitHub Releases](https://github.com/kevyuu/falton/releases)** &nbsp; · &nbsp; [Run a demo](#run-a-demo) &nbsp; · &nbsp; [Inside the engine](#inside-the-engine) &nbsp; · &nbsp; [Performance analysis](#performance-analysis) &nbsp; · &nbsp; [Build from source](#build-from-source)

![Phyvis editing the Theo Jansen walking linkage, with the tool palette on the left and physics settings on the right](docs/phyvis.png)

## Run a demo

1. Download **Falton-Windows-x64.zip** from [Releases](https://github.com/kevyuu/falton/releases). Extract the entire archive into a writable folder. You need Windows x64 and an OpenGL 3.3 graphics driver.
2. Double-click **Phyvis.exe**. Keep the DLLs beside it.
3. Choose **Crank demo** on the welcome panel.
4. Click **Play**. Watch the [rotating crank drive the piston back and forth](demogif/Piston.gif).
5. Click **Pause** and drag a box around a body. Expand its entry in **Falton Info** to inspect velocity, contacts, and joints. Click **Resume** to continue.

**Restart** resets the simulation and keeps it playing or paused. **Stop** returns to the original scene for editing. To inspect frame zero, enable **Physics Config → Start Paused** before clicking **Play**.

Scroll over the canvas to zoom, middle-drag to pan, or press **Home** to fit the scene. Use **Inspector** to toggle the right panel.

Choose **Theme** in the toolbar to switch between **Midnight**, **Ember**, and **Daylight**. The palette, canvas, and guides change together. Phyvis saves your choice in `phyvis-theme.txt` in the working directory when it is writable.

### Build a mechanism

While editing, choose a tool on the left, middle-click the canvas for the quick menu, or use a shortcut. Click the double chevron at the top of the Tools panel to collapse it to a single column of icons. Hover over an icon for its name and shortcut, or click the chevron again to show tool options.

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

| Project | Preview | What to look for |
| --- | :---: | --- |
| [BoxStack](demo/BoxStack.pvs) | <img src="demogif/previews/BoxStack.gif" width="350" alt="Five boxes fall into a stack as orange dots mark their contacts"> | Turn on **Guides** and watch the contact points appear from the bottom up. |
| [Friction](demo/Friction.pvs) | <img src="demogif/previews/Friction.gif" width="350" alt="Four blocks slide down parallel ramps at different speeds"> | Friction increases from top to bottom. The lowest block stops on the ramp. |
| [Restitution](demo/Restitution.pvs) | <img src="demogif/previews/Restitution.gif" width="350" alt="Five balls drop together and rebound to different heights"> | Restitution increases from left to right. The rightmost ball bounces highest. |
| [Dominos](demo/Dominos.pvs) | <img src="demogif/previews/Dominos.gif" width="350" alt="A pendulum knocks over a row of dominoes and a bucket spills its contents"> | Follow the last domino down the ramp. It hits the lever that tips the bucket. |
| [RigidLiquid](demo/RigidLiquid.pvs) | <img src="demogif/previews/RigidLiquid.gif" width="350" alt="Hundreds of small disks fall into a tank and splash over the rim"> | Watch 558 rigid disks form a wave as they settle in the tank. |
| [TheoJansen](demo/TheoJansen.pvs) | <img src="demogif/previews/TheoJansen.gif" width="350" alt="A rotating crank drives the legs of a walking linkage"> | Follow one foot through a stride. It moves back along the ground, then lifts and swings forward. |

## Inside the engine

### Engineering philosophy

Falton was also a personal experiment in writing C++ in a deliberately C-like style. I wanted to step outside my comfort zone and explore whether using fewer language abstractions could make engine development simpler and easier to reason about compared with my usual modern C++ approach.

This influenced several design decisions, including explicit memory management, custom containers, and manual initialization and shutdown routines.

The goal was to gain firsthand experience with the trade-offs between simplicity, control, safety, and maintainability.

### Simulation pipeline

| Stage | Implementation |
| --- | --- |
| Find potential collisions | [Dynamic BVH](Falton/src/collision/broadphase/ftDynamicBVH.cpp), [toroidal grid](Falton/src/collision/broadphase/ftToroidalGrid.cpp), [hierarchical grid](Falton/src/collision/broadphase/ftHierarchicalGrid.cpp), [quadtree](Falton/src/collision/broadphase/ftQuadTree.cpp), or [brute force](Falton/src/collision/broadphase/ftNSquaredBroadphase.cpp) |
| Compute contacts | [Circle and convex polygon collision tests](Falton/src/collision/ftManifoldComputer.cpp) produce contact points, normals, and penetration depths. |
| Group connected bodies | The [island system](Falton/src/dynamic/ftIslandSystem.cpp) groups bodies connected by contacts and joints so resting groups can sleep. |
| Solve constraints | The [iterative impulse solver](Falton/src/dynamic/ftConstraintSolver.cpp) reuses impulses from the previous step and resolves friction, restitution, and [five joint types](Falton/src/dynamic/ftJointSolver.cpp). |

Start a code walkthrough at [ftPhysicsSystem::step](Falton/src/dynamic/ftPhysicsSystem.cpp#L423) or see how [Phyvis](phyvis/phyvis.cpp) turns editable scenes into running simulations.

## Performance analysis

**The hierarchical grid performed well in all four scenes and used relatively little memory.** The quadtree was also fast, but it used the most memory in the large world with widely separated clusters.

These results come from my [final project report (English PDF, translated by AI)](docs/Falton-final-project-EN.pdf), section IV.2, pages 31–40 of the translation. I tested the original Falton2d engine on a dual-core 2.70 GHz Intel Core i7 with 16 GB of RAM running OS X El Capitan 10.11.4. The current release may perform differently.

I measured the cost of moving objects in the spatial index (`moveShape`) separately from finding pairs and generating contacts (`updateContacts`). **Direct** updates search the full scene for candidate pairs. **Incremental** updates search around objects that moved.

In all four tests, the **bounding volume hierarchy (BVH)** took the longest to update when objects moved. Removing and reinserting nodes can require the tree to rebalance, which may explain the extra cost.

| Test scene | What the tests showed |
| --- | --- |
| **I.** 1,800 equal-sized balls falling into a container | While the balls were active, direct updates were faster than incremental updates for all four indexes. |
| **II.** Widely separated clusters in a large world | The toroidal grid used the least memory but took the longest to generate contacts in both modes. |
| **III.** Objects spanning a 50:1 size range | Index updates became cheaper as the objects settled. The hierarchical grid used less memory than the quadtree or BVH. |
| **IV.** A platform game with many static objects and few moving ones | Incremental updates were faster because only a small fraction of the scene needed checking. |

<details>
<summary>Memory use in Test II and how to read the measurements</summary>

![Original Test II memory plot showing the quadtree highest, followed by the BVH, hierarchical grid and toroidal grid](docs/thesis-test-ii-memory.jpg)

The quadtree used about **2.4 times** as much memory as the toroidal grid, estimated from Figure IV.19. The original plots omit vertical-axis units, so this comparison uses a ratio.

The report describes incremental updates overtaking direct updates around frame 500 as most objects came to rest. The draft gives conflicting test numbers for that crossover. It also mentions 10 frames in the procedure, while the plots extend to 1,000. The useful signal for choosing an update strategy is how many objects are still moving.

</details>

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

## AI Usage

I used AI to help redesign the Phyvis editor's user interface. AI also translated my final project report from Indonesian into English and summarized the original performance analysis for this README.

## Credits

Built by Kevin Yudi Utama. Physics references include Box2D, Chipmunk, and Bullet. Falton's original code is available under the [MIT License](LICENSE). See [third-party notices](THIRD_PARTY.md) for the bundled components.
