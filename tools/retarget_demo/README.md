# Retargeting demo renderer

Recreate the two side-by-side videos in [One Motion, Two Skeletons](https://andrewchan2022.github.io/ikrigretarget/). The blue figure follows the source pose. The orange figure follows the result of `RunRetargeter`. The renderer scales each rig by its reference hip height for comparison.

## Run on Windows x64

Use Visual Studio with the C++ desktop workload, CMake with a matching Visual Studio generator, and Python 3.10 or later. From the repository root in PowerShell, run the following commands.

```powershell
Set-Location tools/retarget_demo
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe render.py
```

The script builds two Release executables, uses the repository's Windows Assimp library, and encodes the videos with FFmpeg from `imageio-ffmpeg`. The main project build and the FBX files stay unchanged. Generated files go into the ignored `build/` and `output/` directories.

| Input in `model/` | Output | Expected frames | Poster |
| --- | --- | --- | --- |
| `Flair.fbx` | `output/flair.mp4` | 24 at 24 fps | `poster.jpg` |
| `Robot Hip Hop Dance.fbx` | `output/hip.mp4` | 463 at 30 fps | `hip.jpg` |

For a lighting or geometry change, run `.\.venv\Scripts\python.exe render.py --reuse-poses` to skip FBX capture. After changing the retargeter, run without that flag so the results reflect the new code. Each run replaces the previous outputs. Save a baseline elsewhere before comparing revisions.

## How it works

1. `capture.cpp` reuses the test's `case_Flair()` configuration and animation interpolation. It writes both reference skeletons and the source and target model-space poses to `output/*.txt`. The capture uses the same zero time step and empty speed curves as the original FK test.
2. `pose.py` loads joint names, parent indices, reference positions and the per-frame position and quaternion values.
3. `scene.py` turns the joint transforms into ellipsoids. It uses the first hip-hop frame to align the helmets in both clips. The joint indices assume the supplied 65-joint and 112-joint skeletons. Update the indices before changing rigs or bone order.
4. `stage.cpp` renders both sides on the CPU with depth testing, shadows and 2× supersampling per axis. It streams ordered RGB frames directly to FFmpeg at 1280 × 550.
5. `render.py` checks the encoded frame count and creates the posters. The blog player applies the initial half-speed setting for Flair.

The demo uses stylized robots and a clip-specific floor for display. It applies no contact correction. For IK tests, measure the joint transforms and contact points as well as inspecting the videos.

## Rendering algorithm

[`stage.cpp`](./stage.cpp) uses **analytic ray casting on the CPU**. Each robot consists of 61 ellipsoids. For example, [`scene.py`](./scene.py#L114-L116) builds a forearm from three overlapping ellipsoids aligned from elbow to wrist. When the forearm swings across the chest, how does the renderer decide which surface to draw?

### Find the visible surface

The orthographic camera uses parallel rays. For each ellipsoid, the [intersection loop](./stage.cpp#L91-L121) tests only samples inside its screen-space bounding box.

The key is to **turn the ellipsoid into a unit sphere**. Move the ray into the ellipsoid’s coordinate system and divide each coordinate by the corresponding radius. In the code, `offset` and `d` are the transformed ray origin and direction. A point on the sphere satisfies

$$
\lVert \mathrm{offset} + t\,d \rVert^2 = 1.
$$

This is a quadratic in $t$. Here `view` points toward the camera, so the larger root gives the front surface. If the forearm and chest both cover a sample, the larger depth wins. The renderer stores that depth, the surface normal, and the winning ellipsoid’s ID.

### Shade the frame

- **Robot.** A [second pass](./stage.cpp#L157-L189) uses the visible surface’s normal and material to compute diffuse lighting, glossy highlights, and rim lighting. Nearby depth differences darken creases between parts.
- **Floor.** The renderer [intersects the rays with the floor plane](./stage.cpp#L59-L83) once per clip. Each ellipsoid contributes a [soft shadow](./stage.cpp#L122-L139) that spreads out and fades as the part rises. No secondary rays are needed.
- **Output.** The renderer averages a 2 × 2 grid of samples per pixel to smooth edges. [OpenMP renders frames in parallel](./stage.cpp#L225-L240) and sends them to FFmpeg in playback order.
