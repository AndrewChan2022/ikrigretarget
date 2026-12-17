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
