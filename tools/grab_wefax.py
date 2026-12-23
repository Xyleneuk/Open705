"""Pull live WEFAX BMP from Open705 over Wi-Fi and save a social-media-ready JPG."""
import datetime
import io
import sys
import urllib.request
from PIL import Image

host = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.141"
url = f"http://{host}/wefax.bmp"
raw = urllib.request.urlopen(url, timeout=10).read()
im = Image.open(io.BytesIO(raw)).convert("RGB")
ts = datetime.datetime.utcnow().strftime("%Y%m%d_%H%MUTC")
out = f"WEFAX_{ts}.jpg"
im.save(out, "JPEG", quality=92)
print(f"Saved {out} ({im.size[0]}x{im.size[1]}) from {url}")
