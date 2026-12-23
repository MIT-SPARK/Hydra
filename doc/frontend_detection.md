# Frontend object detection

To limit objects by physical size, configure the maximum fitted bounding-box volume:

```yaml
frontend:
  enable_mesh_objects: true
  objects: {cluster_tolerance: 0.25, min_cluster_size: 40, max_object_volume: 2.0}
```

`cluster_tolerance` is in meters and `max_object_volume` is in cubic meters.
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
Diagnostic sinks receive one complete snapshot of active object geometry per packet.

Packet collation retains the latest block replacement and does not preserve intermediate observations.
Set `frontend.no_packet_collation: true` to process each input packet separately.

To compact stored object geometry, enable fixed-resolution voxel sampling independently in the frontend and backend:

```yaml
frontend:
  objects:
    geometry_sampling: {resolution: 0.05}
backend:
  update_functors:
    objects:
      type: UpdateMeshObjectsFunctor
      geometry_sampling: {resolution: 0.05}
```

Sampling is disabled by default (`resolution: 0`).
A positive `resolution` enables sampling with that voxel side length in meters; negative or non-finite values are invalid.
The grid is anchored at the world origin, and each occupied voxel contributes its mean position while retaining the first vertex's color, label, and timestamps when present.
Frontend clustering, size filtering, centroids, and bounding boxes continue to use full support; stored geometry and diagnostic sinks use the sampled points.
Active block support and archived support remain at their original resolution for replacement and split handling.
Backend merges fit their centroid and bounding box from the unique input points before sampling the combined world-frame geometry.
If input meshes were already sampled, these fits use that available geometry; sampling does not preserve the original observation weights.
