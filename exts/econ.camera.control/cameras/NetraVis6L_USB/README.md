# NetraVis6L_USB — camera files for e-con camera control

| File | What it is |
|---|---|
| `NetraVis6L_USB.camera.bin` | The NetraVis6L_USB sensor model, loaded automatically for every NetraVis6L_USB in the stage. |
| `scripts/wall_and_box.py` | Places a plain grey wall and a 0.3 m box in front of the camera, for checking the IR dot projector and pseudo depth. |

## Projector check

1. Add the camera: **Create → Sensors → Camera and Depth Sensors → e-con → NetraVis6L_USB**.
2. **Window → Script Editor → File → Open** `scripts/wall_and_box.py` → **Run**. Change
   `WALL_M` at the top (1.0, 1.5, 2.0, 3.0) and run again to move the wall.
3. In the e-con camera control window, tick **IR dot projector**. The emitters come on and
   every other light in the stage is held at intensity 0 (the simulation has no IR band, so
   scene light would wash the dots out). Untick it and every light is back as you had it.
4. Look through `IR_Right` (viewport camera menu → Cameras → IR_Right), viewport lighting
   **Stage Lights**: the dot lattice is on the wall and the box.
5. Tick **pseudo depth** and **IR rectified**, then **Preview** or **Start publishing**.

Keep the projector **on for stereo and pseudo depth**, **off for RGB** (the dots land in the RGB
image too, and the scene is lit only by the projector while it is on).
