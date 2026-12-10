"""Generate the 240x320 C__ serial-display background and startup scripts."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parents[1] / "output" / "hmi-small"
OUT.mkdir(parents=True, exist_ok=True)
SCALE = 3


def rgb565(value):
    return ((value >> 11) * 255 // 31, ((value >> 5) & 63) * 255 // 63,
            (value & 31) * 255 // 31)


canvas = Image.new("RGB", (240 * SCALE, 320 * SCALE), rgb565(2212))
draw = ImageDraw.Draw(canvas)


def rect(bounds, fill, radius=0, outline=None):
    draw.rounded_rectangle(tuple(v * SCALE for v in bounds), radius * SCALE,
                           fill=fill, outline=outline, width=SCALE)


def text(x, y, value, size, color, bold=False, anchor="lt", mono=False):
    name = "consola.ttf" if mono else "msyhbd.ttc" if bold else "msyh.ttc"
    font = ImageFont.truetype(str(Path("C:/Windows/Fonts") / name), size * SCALE)
    draw.text((x * SCALE, y * SCALE), value, font=font, fill=color, anchor=anchor)


rect((0, 0, 239, 3), "#59DFBA")
text(12, 12, "陀螺仪", 22, "#ECF8FC", True)
text(228, 16, "H7 / UART8", 12, "#9DE2D4", anchor="rt", mono=True)
text(12, 39, "BMI088", 11, "#93AABD", mono=True)
text(228, 39, "deg/s", 11, "#93AABD", anchor="rt", mono=True)
for index, color in enumerate((24311, 26079, 62894)):
    y = 54 + 46 * index
    rect((8, y, 231, y + 42), rgb565(4390), 8, "#2B4357")
    text(30, y + 21, "XYZ"[index], 22, rgb565(color), True, "mm", True)
    text(221, y + 22, "°/s", 13, "#93AABD", anchor="rm")
text(12, 204, "采样序号", 13, "#A8BFD0")
text(12, 238, "路线状态", 13, "#A8BFD0")
rect((8, 262, 231, 262), "#263B4D")
for index, (label, fill, color) in enumerate((
        ("开始", "#1C514C", "#A6F3DD"),
        ("停止", "#62343C", "#FFE1E1"),
        ("初始化", "#203448", "#A8BFD0"))):
    x = 8 + 76 * index
    rect((x, 270, x + 71, 311), fill, 7, "#365268")
    text(x + 36, 291, label, 18, color, True, "mm")
canvas.resize((240, 320), Image.Resampling.LANCZOS).save(OUT / "C___240x320.png")
(OUT / "Program.s").write_text(
    "int sys0=732024,sys1=0,sys2=0\nbaud=115200\ndim=100\nrecmod=0\n"
    "bkcmd=2\nprinth 88 FF FF FF\npage 0\n", encoding="ascii")
commands = [f'xstr 60,{56 + 46 * i},136,38,0,{color},4390,1,1,1,"--"'
            for i, color in enumerate((24311, 26079, 62894))]
commands += ['xstr 78,196,150,28,0,44538,2212,1,1,1,"--"',
             'xstr 78,230,150,28,0,24311,2212,1,1,1,"H7 WAIT"']
(OUT / "page_init.txt").write_text("\n".join(commands) + "\n", encoding="ascii")
print(OUT)
