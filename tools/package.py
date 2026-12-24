"""Make dist/kicad-pathfinder-router-VERSION.zip for KiCad's Plugin and Content Manager (Install from File)."""
import json, zipfile
from pathlib import Path
root = Path(__file__).resolve().parent.parent
meta = json.loads((root / "metadata.json").read_text(encoding="utf-8"))
out = root / "dist" / f"kicad-pathfinder-router-{meta['versions'][0]['version']}.zip"
out.parent.mkdir(exist_ok=True)
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    z.write(root / "metadata.json", "metadata.json")
    z.write(root / "resources" / "icon.png", "resources/icon.png")
    z.write(root / "LICENSE", "plugins/LICENSE")
    z.write(root / "src" / "router.cpp", "plugins/router.cpp")
    for f in sorted((root / "plugins").rglob("*")):
        if f.is_file() and "__pycache__" not in f.parts:
            z.write(f, "plugins/" + f.relative_to(root / "plugins").as_posix())
print(out, out.stat().st_size, "bytes")
