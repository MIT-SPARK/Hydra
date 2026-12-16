from pathlib import Path

import numpy as np
import trimesh

p = Path("/mnt/mirrors/hm3d/00843-DYehNKdT76V/DYehNKdT76V.semantic.glb")
s = trimesh.load(p, process=False)
print(type(s), s.bounds, flush=True)
for name, g in list(s.geometry.items())[:3]:
    print(
        name,
        len(g.vertices),
        g.visual.kind,
        type(g.visual),
        g.metadata.keys(),
        flush=True,
    )
    print("colors", np.asarray(g.visual.to_color().vertex_colors)[:8], flush=True)
