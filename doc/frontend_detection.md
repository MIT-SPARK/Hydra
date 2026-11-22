# Frontend object detection

To limit objects by physical size, configure the maximum fitted bounding-box volume:

```yaml
frontend:
  enable_mesh_objects: true
  objects: {cluster_tolerance: 0.25, min_cluster_size: 40, max_object_volume: 2.0}
```

`cluster_tolerance` is in metres and `max_object_volume` is in cubic metres.
The volume limit is disabled when unset or `null`; there is no maximum vertex count.
The configured bounding-box type determines the fitted volume, and objects at the limit are accepted.
An oversized component can produce valid objects after a later split.

Objects use the run labelspace's object labels and are detected independently of mesh compression.
Changed mesh blocks replace their previous support, including empty replacements; omitted blocks remain unchanged.
Archived support contributes to an object's geometry until the object is finalized.
Object nodes store their centroid, bounding box, and a face-free mesh in the bounding-box frame, without background-mesh vertex indices.
The backend corrects these attributes from the odometric source graph with the default deformation corrector; no object-layer correction override is needed.
Configure `backend.update_functors.objects: {type: UpdateMeshObjectsFunctor}` to merge these index-free objects.
It combines unique geometry points and refits the centroid and bounding box from those points.
Backend merges fit an AABB by default; set their `bounding_box_type: RAABB` to fit a yaw-aligned box.
`UpdateObjectsFunctor` remains available for objects that reference background-mesh vertices.
Diagnostic sinks receive one complete snapshot of active object support per packet.

Packet collation retains the latest block replacement and does not preserve intermediate observations.
Set `frontend.no_packet_collation: true` to process each input packet separately.
