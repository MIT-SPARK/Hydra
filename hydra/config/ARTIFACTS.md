# Saved artifacts

The frontend and backend each configure `save_graph_mode` and `save_mesh_mode`:

| Graph mode | Saved files | Embedded mesh |
| --- | --- | --- |
| `NONE` | None | No |
| `JSON` | `dsg.json` | No |
| `BINARY` | `dsg.sparkdsg` | No |
| `JSON_WITH_MESH` | `dsg_with_mesh.json` | Yes |
| `BINARY_WITH_MESH` | `dsg_with_mesh.sparkdsg` | Yes |
| `JSON_BOTH` (default) | Both JSON files above | In `dsg_with_mesh.json` |

Mesh modes are `NONE`, `ASCII` (default), and `BINARY`. The latter two save a
separate `mesh.ply` when the module's mesh is nonempty, independently of the graph
mode. PLY preserves vertex ordering, colors, labels, and timestamps.

For a binary backend graph with a separate binary PLY mesh:

```yaml
frontend: {save_graph_mode: NONE, save_mesh_mode: NONE}
backend: {save_graph_mode: BINARY, save_mesh_mode: BINARY, save_deformation_graph: false}
save_raw_timing: false
```

`backend.save_deformation_graph` and the pipeline's `save_raw_timing` default to
`true`. Timing summaries, backend status, and loop-closure summaries remain
available. Streamed keyframe archives are configured by the keyframe selector.

To reattach a separately saved mesh in Python:

```python
import hydra_python as hydra
import spark_dsg

graph = spark_dsg.DynamicSceneGraph.load("backend/dsg.sparkdsg")
graph.mesh = hydra.load_mesh_ply("backend/mesh.ply")
```
