# Saved artifacts

Configure saved graphs, meshes, and diagnostics under `artifacts` in the run
configuration. These settings apply to ROS and Python pipelines.

For a binary backend graph and a separate binary PLY mesh:

```yaml
artifacts: {frontend_graph: false, frontend_mesh: false, graph_with_mesh: false,
            binary_graph: true, separate_mesh: true, binary_mesh: true,
            deformation_graph: false, raw_timing: false}
```

`frontend_graph` controls the frontend JSON export, and `frontend_mesh` its PLY.
`graph_with_mesh` controls additional JSON graphs with embedded geometry.
`binary_graph` selects `backend/dsg.sparkdsg` instead of `backend/dsg.json`.
`separate_mesh` controls separate PLY output; `binary_mesh` selects its encoding
for both frontend and backend. PLY preserves vertex ordering, colors, labels,
and timestamps.

`deformation_graph` and `raw_timing` control large diagnostic exports. Timing
summaries, backend status, and loop-closure summaries remain available. Streamed
keyframe archives are controlled separately by the keyframe selector.

To reattach a separately saved mesh in Python:

```python
import hydra_python as hydra
import spark_dsg

graph = spark_dsg.DynamicSceneGraph.load("backend/dsg.sparkdsg")
graph.mesh = hydra.load_mesh_ply("backend/mesh.ply")
```
