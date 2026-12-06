"""Habitat-specific simulator."""

import pathlib
from typing import Union

import numpy as np
from scipy.spatial.transform import Rotation as R


def _make_sensor(sensor_type, width=640, height=480, hfov=90.0, z_offset=0.0):
    import habitat_sim

    spec = habitat_sim.CameraSensorSpec()
    spec.uuid = str(sensor_type)
    spec.sensor_type = sensor_type
    spec.resolution = [height, width]
    spec.position = [0.0, z_offset, 0.0]
    spec.orientation = [0.0, 0.0, 0.0]
    spec.hfov = hfov
    spec.sensor_subtype = habitat_sim.SensorSubType.PINHOLE
    return spec


def _make_habitat_config(
    scene,
    z_offset=0.0,
    agent_radius=0.1,
    *,
    dataset_config=None,
    width=640,
    height=480,
    hfov=90.0,
    gpu_device_id=0,
    enable_physics=True,
):
    import habitat_sim

    if min(width, height) <= 0 or not 0 < hfov < 180:
        raise ValueError("Expected positive dimensions and 0 < HFOV < 180")

    sim_cfg = habitat_sim.SimulatorConfiguration()
    path = scene.parent.parent
    json_path = path / "mp3d.scene_dataset_config.json"
    sim_cfg.scene_dataset_config_file = str(dataset_config or json_path)
    sim_cfg.create_renderer = False
    sim_cfg.gpu_device_id = gpu_device_id
    sim_cfg.scene_id = str(scene)
    sim_cfg.enable_physics = enable_physics
    sim_cfg.allow_sliding = False

    sensor_specs = [
        _make_sensor(x, width, height, hfov, z_offset)
        for x in [
            habitat_sim.SensorType.COLOR,
            habitat_sim.SensorType.DEPTH,
            habitat_sim.SensorType.SEMANTIC,
        ]
    ]

    camera_spec = sensor_specs[0]
    height, width = camera_spec.resolution
    focal_length = width / (2.0 * np.tan(float(camera_spec.hfov) * np.pi / 360.0))
    camera_info = {
        "fx": float(focal_length),
        "fy": float(focal_length),
        "cx": float(width / 2.0),
        "cy": float(height / 2.0),
        "width": int(width),
        "height": int(height),
    }

    agent_cfg = habitat_sim.agent.AgentConfiguration(
        height=z_offset,
        radius=agent_radius,
        sensor_specifications=sensor_specs,
        action_space={},
        body_type="cylinder",
    )

    return habitat_sim.Configuration(sim_cfg, [agent_cfg]), camera_info


def _transform_from_habitat(h_q_c, p_h):
    w_R_h = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    p_w = np.squeeze(w_R_h @ p_h.reshape((3, 1)))

    h_R_c = R.from_quat(h_q_c).as_matrix()
    w_R_c = w_R_h @ h_R_c @ w_R_h.T
    w_q_c = R.from_matrix(w_R_c).as_quat()
    return w_q_c, p_w


def _transform_to_habitat(w_q_c, p_w):
    h_R_w = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]])
    p_h = np.squeeze(h_R_w @ p_w.reshape((3, 1)))

    w_R_c = R.from_quat(w_q_c).as_matrix()
    h_R_c = h_R_w @ w_R_c @ h_R_w.T
    h_q_c = R.from_matrix(h_R_c).as_quat()
    return h_q_c, p_h


def _transform_to_body(w_q_c, p_c):
    b_R_c = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    w_R_c = R.from_quat(w_q_c).as_matrix()
    w_R_b = w_R_c @ b_R_c.T
    w_q_b = R.from_matrix(w_R_b).as_quat()
    # note that b_T_c doesn't have translation...
    return w_q_b, p_c


def _camera_point_from_habitat(p_ah, z_offset=1.5):
    p_bh = np.array(p_ah)
    # z offset is relative to ENU
    p_bh[1] += z_offset
    bw_R_bh = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    p_bw = np.squeeze(bw_R_bh @ p_bh.reshape((3, 1)))
    return p_bw


class LabelConverter:
    """Converter between one label space and another labels."""

    def __init__(self, index_array, names, unknown=0):
        """
        Construct a converter between one label space and another.

        Args:
            index_array (np.ndarray): Row vector containing the new categories
            names (List[str]): Name for each category
        """
        self._index_array = index_array
        self._names = names
        self._unknown = unknown

    def __call__(self, labels):
        """Convert original label image to new label image."""
        result = np.full(labels.shape, self._unknown, dtype=np.int32)
        valid = (labels >= 0) & (labels < len(self._index_array))
        result[valid] = self._index_array[labels[valid]]
        return result

    def reindex(self, remap):
        """Combine two converters."""
        remapped_array = []
        for _source_idx, target_idx in enumerate(self._index_array):
            new_target = remap.get(target_idx, target_idx)
            remapped_array.append(new_target)

        max_category = np.max(remapped_array)
        remapped_names = [self.name(remap.get(x, x)) for x in range(max_category)]
        remapped_array = np.array(remapped_array, dtype=self._index_array.dtype)
        return LabelConverter(remapped_array, remapped_names, self._unknown)

    def name(self, idx):
        """Get name for category."""
        return "unknown" if idx < 0 or idx >= len(self._names) else self._names[idx]

    @property
    def names(self):
        """Get category names."""
        return self._names

    @classmethod
    def from_mapping(cls, sublabel_to_label, name_mapping=None, unknown=0):
        """
        Construct conversion from map between original and new label.

        Args:
            sublabel_to_label (Dict[int, int]): Map from old to new labels
            name_mapping (Optional[Dict[int, str]]): Map from label to name
            unknown (int): Default label
        """
        N_sublabels = max(sublabel_to_label) + 1
        label_map = np.full(N_sublabels, unknown, dtype=np.int32)
        for sublabel, label in sublabel_to_label.items():
            label_map[sublabel] = label if label >= 0 else unknown

        names = []
        name_mapping = name_mapping if name_mapping is not None else {}
        max_category = np.max(label_map)
        names = [name_mapping.get(x, "unknown") for x in range(max_category)]
        return cls(label_map, names, unknown)


class HabitatInterface:
    """Class handling interfacing with habitat."""

    def __init__(
        self,
        scene: Union[str, pathlib.Path],
        reindex_labels=True,
        *,
        semantic_mapping=None,
        category_mapping=None,
        depth_source="rendered",
        **settings,
    ):
        """Initialize the simulator."""
        if depth_source not in ("rendered", "semantic"):
            raise ValueError("Habitat depth_source must be 'rendered' or 'semantic'")

        import habitat_sim

        self._depth_source = depth_source
        self._scene = pathlib.Path(scene).expanduser().resolve()
        config, camera_info = _make_habitat_config(self._scene, **settings)
        self._camera_info = camera_info
        self._sim = habitat_sim.Simulator(config)

        try:
            self._configure_labels(reindex_labels, semantic_mapping, category_mapping)
        except Exception:
            self._sim.close()
            raise

        self._obs = None
        self._labels = None
        self._semantic_depth = None
        self._color_name = str(habitat_sim.SensorType.COLOR)
        self._depth_name = str(habitat_sim.SensorType.DEPTH)
        self._label_name = str(habitat_sim.SensorType.SEMANTIC)

    def _configure_labels(self, reindex, mapping, categories):
        if mapping is not None or categories is not None:
            label_map = {int(k): int(v) for k, v in (mapping or {}).items()}
            if categories:
                for obj in self.sim.semantic_scene.objects:
                    if obj is not None:
                        index = int(obj.id.rsplit("_", 1)[-1])
                        label_map[index] = categories.get(obj.category.name(), 0)

            self._labelmap = (
                LabelConverter.from_mapping(label_map) if label_map else None
            )
            self._raw_labels = False
            return

        self._raw_labels = True
        try:
            scene = self.sim.semantic_scene
            label_map = {
                int(c.id.rsplit("_", 1)[-1]): c.category.index()
                for c in scene.objects
                if c is not None
            }
            name_map = {c.index(): c.name() for c in scene.categories}
            self._labelmap = LabelConverter.from_mapping(label_map, name_map)
            if reindex:
                self._labelmap = self._labelmap.reindex(self.mpcat_to_ade)
        except Exception as e:
            print(f"Loading label conversion failed: {e}")
            self._labelmap = None

    def close(self):
        self._sim.close()

    def set_sensor_pose(self, habitat_T_camera):
        """Render an absolute sensor pose in Habitat coordinates."""
        import habitat_sim
        import quaternion

        state = habitat_sim.AgentState()
        for name in (self._color_name, self._depth_name, self._label_name):
            sensor = habitat_sim.SixDOFPose()
            sensor.position = habitat_T_camera[:3, 3]
            sensor.rotation = quaternion.from_rotation_matrix(habitat_T_camera[:3, :3])
            state.sensor_states[name] = sensor

        self._sim.get_agent(0).set_state(
            state, reset_sensors=False, infer_sensor_states=False
        )
        self._obs = self._sim.get_sensor_observations()
        self._labels = None
        self._semantic_depth = None

    @property
    def sim(self):
        """Return the underlying simulator."""
        return self._sim

    @property
    def house_path(self):
        """Get path to corresponding house file."""
        return self._scene.parent / f"{self._scene.stem}.house"

    @property
    def mpcat_to_ade(self):
        """Get remapping from mpcat40 to ade20k."""
        # labels 29 and 33 don't show up in ade20k
        return {
            29: 0,
            30: 29,
            31: 30,
            32: 31,
            33: 0,
            34: 32,
            35: 33,
            36: 34,
            37: 35,
            38: 36,
            39: 37,
            40: 38,
        }

    def set_pose(self, timestamp, world_T_camera):
        """Set pose of the agent directly."""
        import habitat_sim
        import magnum

        w_q_c = R.from_matrix(world_T_camera[:3, :3]).as_quat()
        p_c = world_T_camera[:3, 3]
        w_q_b, p_b = _transform_to_body(w_q_c, p_c)
        h_q_c, p_h = _transform_to_habitat(w_q_b, p_b)

        new_state = habitat_sim.AgentState()
        new_state.position = magnum.Vector3(p_h[0], p_h[1], p_h[2])
        new_state.rotation = h_q_c
        self._sim.agents[0].set_state(new_state)
        self._obs = self._sim.get_sensor_observations()
        self._labels = None
        self._semantic_depth = None

    @property
    def sensor(self):
        """Get camera properties."""
        return self._camera_info

    @property
    def depth(self):
        """Get current depth observation if available."""
        if self._depth_source == "semantic":
            return self.semantic_depth

        return None if self._obs is None else self._obs[self._depth_name]

    @property
    def semantic_depth(self):
        """Get static semantic-mesh depth for geometry-oracle runs."""
        if self._obs is None:
            return None

        if self._semantic_depth is None:
            self._semantic_depth = self._render_semantic_depth()

        return self._semantic_depth

    def _render_semantic_depth(self):
        import magnum as mn

        camera = self._sim._sensors[self._depth_name]._sensor_object
        graph = self._sim.get_active_semantic_scene_graph()
        parent = camera.node.parent
        local = camera.node.transformation
        world = camera.node.absolute_transformation()
        try:
            camera.node.set_parent(graph.get_root_node())
            camera.node.transformation = world
            with camera.render_target:
                self._sim.renderer.draw(camera.render_camera, graph)

            size = camera.framebuffer_size
            buffer = np.empty((size.y, size.x), dtype=np.float32)
            view = mn.MutableImageView2D(mn.PixelFormat.R32F, size, buffer)
            camera.render_target.read_frame_depth(view)
        finally:
            camera.node.set_parent(parent)
            camera.node.transformation = local

        return np.flip(buffer, axis=0).copy()

    @property
    def instances(self):
        """Return unmodified semantic instance IDs from the renderer."""
        return None if self._obs is None else self._obs.get(self._label_name)

    @property
    def labels(self):
        """Get current semantics observation if available."""
        if self._obs is None:
            return None

        if self._labels is not None:
            return self._labels

        instances = self._obs.get(self._label_name)
        if instances is None or self._labelmap is None:
            return instances if self._raw_labels else None

        self._labels = self._labelmap(instances)
        return self._labels

    @property
    def rgb(self):
        """Get current RGB observation if available."""
        return None if self._obs is None else self._obs[self._color_name][:, :, :3]
