from house import *
from PIL import Image, ImageDraw, ImageFont
import sys, subprocess

m = assemble()
d = mj.MjData(m)
trace = np.load("parallel.npz")
q, pos, quat, phases, counts, times = [
    trace[k] for k in ("q", "pos", "quat", "phase", "count", "time")
]
import json

finish = json.loads(Path("parallel.json").read_text())["seconds"]
W, H = 1152, 720
font = lambda s: ImageFont.truetype(
    "/System/Library/Fonts/Supplemental/Arial Bold.ttf"
    if Path("/System/Library/Fonts/Supplemental/Arial Bold.ttf").exists()
    else "DejaVuSans-Bold.ttf",
    s,
)
big, small = font(24), font(17)


def frame(k, cam):
    d.qpos[:] = q[k]
    d.mocap_pos[:] = pos[k]
    d.mocap_quat[:] = quat[k]
    mj.mj_forward(m, d)
    r.update_scene(d, camera=cam)
    return Image.fromarray(r.render())


with mj.Renderer(m, H, W) as r:
    if "test" in sys.argv:
        for name, cam, t in [
            ("start", "overview", 0),
            ("pair", "team", 6),
            ("garden", "yard", 6),
            ("inside", "overview", 66),
            ("quilt", "bed", 98),
            ("final", "overview", 98),
        ]:
            im = frame(int(t * 25), cam)
            im.save(name + ".png")
            im.resize((576, 360)).save("../../work/" + name + ".jpg")
    else:
        proc = subprocess.Popen(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                "1152x720",
                "-r",
                "25",
                "-i",
                "-",
                "-c:v",
                "libx264",
                "-crf",
                "17",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                "Moving-Day.mp4",
            ],
            stdin=subprocess.PIPE,
        )
        for k in range(0, len(times), 3):
            t = times[k]
            cam = (
                "team"
                if 3.2 < t < 6.5
                else "duo"
                if 58 < t < 61.3
                else "bed"
                if t > 92
                else "overview"
            )
            im = frame(k, cam)
            p = ImageDraw.Draw(im, "RGBA")
            p.rectangle((0, 0, W, 51), (12, 35, 44, 235))
            p.rectangle((0, H - 49, W, H), (12, 35, 44, 235))
            p.text((22, 11), "MOVING DAY   /   H1 + H1", font=big, fill="#ffdc94")
            p.text(
                (W - 20, 14),
                f"{counts[k]} / 5   TABLES      {min(t, finish):05.2f} s",
                font=small,
                fill="white",
                anchor="ra",
            )
            p.text(
                (24, H - 35),
                "01    COURTYARD                         02    LIVING ROOM                         03    BED",
                font=small,
                fill="#b0dfd2",
            )
            p.text((W - 22, H - 37), phases[k], font=big, fill="#ffdc94", anchor="ra")
            proc.stdin.write(im.tobytes())
        for _ in range(45):
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        assert proc.wait() == 0
