"""Build the demo tools and recreate both retargeting videos on Windows."""

import argparse
import os
from pathlib import Path
import subprocess

import imageio_ffmpeg
import pose
import scene

HERE = Path(__file__).resolve().parent
BUILD = HERE / "build"
BIN = BUILD / "Release"
OUTPUT = HERE / "output"


def encode(name, frames, fps):
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    video = Path(name + ".mp4")
    temporary = Path(name + ".partial.mp4")
    with subprocess.Popen(
        [BIN / "stage.exe", name], stdout=subprocess.PIPE
    ) as renderer:
        try:
            subprocess.run(
                [
                    ffmpeg,
                    "-loglevel",
                    "error",
                    "-y",
                    "-f",
                    "rawvideo",
                    "-pixel_format",
                    "rgb24",
                    "-video_size",
                    "1280x550",
                    "-framerate",
                    str(fps),
                    "-i",
                    "pipe:0",
                    "-an",
                    "-c:v",
                    "libx264",
                    "-preset",
                    "medium",
                    "-crf",
                    "17",
                    "-g",
                    str(fps),
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    temporary,
                ],
                stdin=renderer.stdout,
                check=True,
            )
        finally:
            renderer.stdout.close()
        if renderer.wait():
            raise RuntimeError(f"Renderer failed for {name}")
    actual, _ = imageio_ffmpeg.count_frames_and_secs(str(temporary))
    if actual != frames:
        raise RuntimeError(f"Expected {frames} frames, got {actual}")
    temporary.replace(video)
    poster = "poster.jpg" if name == "flair" else "hip.jpg"
    index = 0 if name == "flair" else 76
    subprocess.run(
        [
            ffmpeg,
            "-loglevel",
            "error",
            "-y",
            "-i",
            video,
            "-vf",
            f"select=eq(n\\,{index})",
            "-frames:v",
            "1",
            "-q:v",
            "2",
            poster,
        ],
        check=True,
    )
    print(f"{OUTPUT / video} ({frames} frames at {fps} fps)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--reuse-poses",
        action="store_true",
        help="Skip FBX capture and reuse output/*.txt",
    )
    args = parser.parse_args()
    subprocess.run(["cmake", "-S", HERE, "-B", BUILD, "-A", "x64"], check=True)
    subprocess.run(["cmake", "--build", BUILD, "--config", "Release"], check=True)
    OUTPUT.mkdir(exist_ok=True)
    os.chdir(OUTPUT)
    if not args.reuse_poses:
        subprocess.run([BIN / "capture.exe", HERE.parents[1] / "model"], check=True)

    clips = {name: pose.load(name) for name in ("hip", "flair")}
    for name in ("flair", "hip"):
        frames, fps, rigs, poses = clips[name]
        scene.export(name, rigs, poses, clips["hip"][3])
        encode(name, frames, fps)


if __name__ == "__main__":
    main()
