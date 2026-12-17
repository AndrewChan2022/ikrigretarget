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

## Benchmark

The renderer produced the 15.43-second Hip-hop clip in **8.60 seconds including H.264 encoding** on an Intel Core i7-14700. Each 1280 × 550 frame includes both robots, with 122 ellipsoids and 2 × 2 supersampling.

| Clip | Frames | Render only | Render + H.264 |
| --- | ---: | ---: | ---: |
| Hip-hop | 463 | 7.69 s · 60.25 fps | 8.60 s · 53.83 fps |
| Flair | 24 | 0.86 s · 27.98 fps | 1.17 s · 20.52 fps |

These are median wall times from three runs after one warm-up per clip and mode, using a Windows x64 Release build with eight OpenMP rendering threads. The threads process frames concurrently, so fps measures **offline throughput**. The longer Hip-hop clip spreads process startup and floor initialization over more frames.

Both tests started from the same precomputed `.bin` scenes. The render-only test discarded the RGB stream. The H.264 test piped it to FFmpeg and timed through the final MP4 write, using `libx264` with the `medium` preset and CRF 17. Timings exclude compilation, FBX capture, scene generation, frame-count verification and poster creation.

## How it works

1. `capture.cpp` reuses the test's `case_Flair()` configuration and animation interpolation. It writes both reference skeletons and the source and target model-space poses to `output/*.txt`. The capture uses the same zero time step and empty speed curves as the original FK test.
2. `pose.py` loads joint names, parent indices, reference positions and the per-frame position and quaternion values.
3. `scene.py` turns the joint transforms into ellipsoids. It uses the first hip-hop frame to align the helmets in both clips. The joint indices assume the supplied 65-joint and 112-joint skeletons. Update the indices before changing rigs or bone order.
4. `stage.cpp` renders both sides on the CPU with depth testing, shadows and 2× supersampling per axis. It streams ordered RGB frames directly to FFmpeg at 1280 × 550.
5. `render.py` checks the encoded frame count and creates the posters. The blog player applies the initial half-speed setting for Flair.

The demo uses stylized robots and a clip-specific floor for display. It applies no contact correction. For IK tests, measure the joint transforms and contact points as well as inspecting the videos.

## Rendering algorithm

[`Stage::draw`](./stage.cpp#L85-L192) uses **CPU ray casting with deferred shading**. Imagine the blue robot moving its hand in front of its chest. The first pass decides which surface the camera sees at each sample. Once all 61 ellipsoids have competed for visibility, the second pass lights the winning surfaces. It can also look at the surrounding samples to darken the crease where the hand meets the chest.

### Frame graph

Follow the arrows to see which data each operation reads. **Ambient occlusion (AO) reads depth and object IDs from the geometry buffer (G-buffer). Floor shadows come from a separate projection of the ellipsoids.** Neither effect casts secondary rays.

[![Frame graph for one robot. Pass one writes depth, normals, object IDs and a separate shadow field. Pass two uses the ID to select robot or floor shading before averaging four samples per pixel.](./frame-graph.svg)](./frame-graph.svg)

The renderer calls `draw` twice per frame, once per robot. Blue and orange in this graph distinguish **surface shading** from **floor shading**. Both robots use both paths.

### Before the first frame

- **Robot geometry.** [`scene.py`](./scene.py#L109-L119) builds each forearm from three overlapping ellipsoids aligned from elbow to wrist. Each [`Body`](./stage.cpp#L27-L36) stores its center, three local axes, three radii and a material index. The renderer receives a new set of bodies for each pose.
- **Camera and floor.** The [stage constructor](./stage.cpp#L59-L83) uses an orthographic camera. Each sample has a different origin and the same viewing direction. Intersecting each viewing line with the horizontal floor gives `world[p]`, the ground position at sample `p`. The renderer uses that position to draw grid lines every 0.4 scene units, fades them toward the top of the frame and caches the result in `floor[p]`. Both arrays stay valid for the whole clip.

### Pass 1 · Visibility and shadow accumulation

#### Ray–ellipsoid intersection

The [intersection loop](./stage.cpp#L91-L121) visits only the screen rectangle that bounds each ellipsoid. Its central trick is to **turn the ellipsoid into a unit sphere**. Subtract the body's center from the ray origin, project into the body's local axes, then divide by the three radii. Apply the same rotation and scaling to the direction. The transformed origin `offset` and direction `d` give a quadratic in $t$.

$$
\lVert \mathrm{offset} + t\,d \rVert^2 = 1
$$

Here `view` points **toward** the camera, so the larger root gives the front surface. A larger depth wins when two parts overlap. The local hit point is also the unit sphere's normal. Multiplying it by the transpose of the world-to-sphere linear transform and normalizing gives the ellipsoid's world-space normal.

#### What the G-buffer stores

![Hip-hop frame 76. The closer hand is brighter in the depth view. The normal view shows the curved surfaces, and the ID view separates overlapping parts.](./visibility.png)

These are three views of the same [`Pixel` array](./stage.cpp#L37-L42), captured from the blue robot in Hip-hop frame 76. The following illustrations use that same frame throughout.

| Field | How to read the image | How pass 2 uses it |
| --- | --- | --- |
| `depth` | Brighter surfaces are closer to the camera. | Compare nearby depths to estimate occlusion. |
| `normal` | RGB encodes the X, Y and Z components, remapped from [−1, 1] to [0, 1]. | Calculate lighting and highlights. |
| `id` | Each visible ellipsoid has a distinct display color. | Look up `body[id].mat`, skip same-object AO samples, or select the floor when `id < 0`. |

#### Projected floor shadows

![The accumulated shadow field and the corresponding final render around the feet. The right shoe casts the tighter, darker patch.](./floor.png)

For every ellipsoid, the [shadow loop](./stage.cpp#L122-L139) measures the center's height $h$ above the floor. It projects the center down to the floor and shifts the patch by $-0.17h$ along both X and Y. Height controls both the spread $s$ and the peak weight $w$.

$$
s = 0.098 + 0.36h, \qquad w = \min(0.29,\;0.0017 / s^2)
$$

At a floor sample a distance $r$ from that projected center, the loop adds `w × max(0, 1 − 0.2 r² / s²)⁴` to `shadow[p]`. A shoe close to the floor contributes a small, dark patch. A raised arm contributes a broad, faint one. Doubling the spread reduces the peak weight to a quarter. The left panel increases contrast so you can see the overlapping patches.

Even an ellipsoid hidden behind the torso can contribute to this field. Only its center and height matter. The method cannot cast the hand's shadow across the chest or establish that a palm actually touches the floor.

### Pass 2 · Deferred shading and resolve

The [color loop](./stage.cpp#L141-L190) reads the winning ID at each sample. For a **floor sample**, it subtracts `(121, 111, 91) × min(0.86, shadow[p])` from the cached grid color. The cap limits how dark overlapping shadows can get. For a **robot sample**, it looks up the material and evaluates the effects below.

![Eight views of the same pose showing base color, diffuse light, rim light, key and rim highlights, Fresnel, ambient occlusion and the final shaded robot.](./lighting.png)

Compare the two sides of the helmet. The main light catches the left side, while the rim light picks out the right. The panels isolate the individual terms and scale them for visibility. The renderer computes them together in one loop.

#### Base color, diffuse light and rim light

The [palette and lighting directions](./stage.cpp#L18-L26) are fixed. Let $N$ be the unit surface normal, $L$ the main light direction, $R$ the rim light direction and $V$ the direction toward the viewer. A dot product reaches 1 when the directions align.

- **Base color.** The material selects a palette entry. An ambient factor of 0.62 keeps surfaces visible even when they face away from the main light.
- **Diffuse light.** The Lambert term `D = max(0, N · L)` makes the upper left of the helmet bright and rolls off smoothly around the curved shell. The renderer adds `0.44 D` to the base multiplier.
- **Vertical fill.** The term `0.15 N.z` brightens upward-facing surfaces and darkens undersides. A small cool fill `(4, 7, 11) × (1 − D)` lifts the shaded side.
- **Rim light.** The term `0.24 × max(0, N · R)` lights the opposite side of the head and shoulder. This depends on a second light direction. The Fresnel effect below follows the viewing angle.

#### Glossy highlights and Fresnel

The [specular terms](./stage.cpp#L157-L163) use a half vector halfway between a light direction and the view direction. A highlight appears where the normal lines up with that vector.

| Effect | Calculation | What to look for |
| --- | --- | --- |
| Key highlight | `max(0, N · normalize(L + V))ᵏ` | A warm spot on the helmet. The visor uses exponent 43 and strength 104. Other materials use 28 and 49. A higher exponent narrows the highlight. |
| Rim highlight | `70 × max(0, N · normalize(R + V))²¹` | A second, cool reflection on the opposite shoulder and helmet. |
| Fresnel approximation | `38 × (1 − max(0, N · V))³` | A thin cool edge wherever the surface turns away from the camera, even on the side facing away from the rim light. |

#### Screen-space ambient occlusion

Look at the dark seams around the elbow and the underside of the visor. The [occlusion loop](./stage.cpp#L164-L181) samples a 3 × 3 pattern with a spacing of seven output pixels on each axis. It skips the same ellipsoid, leaving up to eight neighbors. For each remaining neighbor, it computes `f = neighbor.depth − current.depth`.

| Depth difference | Contribution to `occ` |
| --- | --- |
| $f \le 0$ | Zero. The neighbor is level with the sample or farther away. |
| 0 to 0.06 | Rises smoothly from zero to one. |
| 0.06 to 0.12 | One. A nearby part sits just in front of the surface. |
| 0.12 to 0.32 | Fades back to zero to avoid darkening the surface behind a distant foreground object. |
| $f \ge 0.32$ | Zero. |

The renderer multiplies the **entire shaded color** by `1 − 0.048 × occ`. Two full contributions darken a sample by 9.6%. This makes nearby parts easier to distinguish, but it can miss occluders outside the screen or behind a visible surface.

**Eyes.** After lighting and AO, [material 5](./stage.cpp#L182-L186) overrides the result with constant cyan. The eyes stay bright as the head turns. They do not illuminate nearby surfaces.

#### Supersampling and video output

A pixel on the silhouette can contain both helmet and floor samples. The renderer shades each of the four samples separately, then [averages their RGB values](./stage.cpp#L185-L190). If three samples hit the helmet and one hits the floor, the output pixel gets 75% helmet color and 25% floor color. This smooths the outline.

Each 1280 × 1100 sample grid resolves to a 640 × 550 image. The two halves form a 1280 × 550 frame. [Eight OpenMP threads](./stage.cpp#L223-L239) work on different frames, then write them to FFmpeg in playback order.
