# Saved artifacts

To save a graph-only frontend and original geometry for offline fusion:

```yaml
frontend: {save_graph_mode: JSON, save_mesh_deltas: true}
```

Frontend `save_graph_mode` accepts `JSON` (default), `BINARY`, or `NONE`.
JSON writes `frontend/dsg.json`; binary writes `frontend/dsg.sparkdsg`.
The frontend graph has no background mesh, and frontend mesh export uses `mesh_deltas.bin` rather than embedded meshes or PLY.
Delta recording starts when the frontend is constructed and requires run logging, mesh compression, and `save_mesh_deltas` (default `true`).
Saving again includes later updates; saving to another directory copies the recording without interrupting it.
Starting another frontend with a reused run context starts a separate recording.

> [!IMPORTANT]
> A run started without delta recording cannot recover its original mesh by enabling export later.
> Offline fusion requires a graph and its complete delta stream, or a legacy graph containing its original mesh.

The backend configures `save_graph_mode` and `save_mesh_mode`:

| Graph mode | Saved files | Embedded mesh |
| --- | --- | --- |
| `NONE` | None | No |
| `JSON` | `dsg.json` | No |
| `BINARY` | `dsg.sparkdsg` | No |
| `JSON_WITH_MESH` | `dsg_with_mesh.json` | Yes |
| `BINARY_WITH_MESH` | `dsg_with_mesh.sparkdsg` | Yes |
| `JSON_BOTH` (default) | Both JSON files above | In `dsg_with_mesh.json` |

Backend mesh modes are `NONE`, `ASCII` (default), and `BINARY`.
The latter two save a separate `mesh.ply` when the mesh is nonempty, independently of the graph mode.
PLY preserves vertex ordering, colors, labels, and timestamps.

For a binary backend graph with a separate binary PLY mesh:

```yaml
frontend: {save_graph_mode: NONE, save_mesh_deltas: false}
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

graph = spark_dsg.SceneGraph.load("backend/dsg.sparkdsg")
graph.mesh = hydra.load_mesh_ply("backend/mesh.ply")
```

To reconstruct the original frontend mesh in Python:

```python
import hydra_python as hydra

mesh = hydra.load_mesh_delta_log("frontend/mesh_deltas.bin")
```
