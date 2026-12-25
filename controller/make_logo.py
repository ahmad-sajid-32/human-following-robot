# controller/make_logo.py — generates the custom CarController logo (.ico/.png).
from PIL import Image, ImageDraw
S = 512
img = Image.new("RGBA", (S, S), (16, 20, 24, 255))
d = ImageDraw.Draw(img)
d.rounded_rectangle([36, 36, 476, 476], 90, fill=(26, 33, 41, 255),
                    outline=(64, 196, 255, 255), width=10)
d.ellipse([156, 110, 356, 310], outline=(64, 196, 255, 255), width=22)
d.ellipse([216, 170, 296, 250], fill=(64, 196, 255, 255))
d.rounded_rectangle([116, 330, 396, 410], 36, fill=(232, 238, 244, 255))
for x in (150, 322):
    d.ellipse([x, 392, x + 64, 456], fill=(64, 196, 255, 255))
img.save("logo.png")
img.save("logo.ico", sizes=[(16, 16), (32, 32), (48, 48), (64, 64),
                            (128, 128), (256, 256)])
print("logo.ico ready")
