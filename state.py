from dataclasses import dataclass, field
from datetime import datetime, timezone
import uuid

from config import ViewpointParameters

MANUAL_VIEWPOINT = "manual"


@dataclass
class SensorConfig:
    width: float = 80.0
    height: float = 60.0
    depth: float = 80.0

    def to_dict(self):
        return {"width": self.width, "height": self.height, "depth": self.depth}


@dataclass
class ViewpointRecord:
    point: object
    pose: object
    face_index: int
    kind: str
    valid: bool = True
    collision: bool = False
    global_index: int = -1
    candidate_index: int = -1


@dataclass
class AppState:
    # Workstation/session metadata. Runtime display handles remain below and
    # are deliberately excluded by workstation_io.
    workstation_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    workstation_path: str = ""
    workstation_created_at: str = field(
        default_factory=lambda: datetime.now(timezone.utc).isoformat())
    workstation_saved_at: str = ""
    workstation_dirty: bool = False
    model_source_path: str = ""
    model_source_name: str = ""
    model_source_format: str = ""
    segmentation_parameters: dict = field(default_factory=dict)
    curvature_segmentation_parameters: dict = field(default_factory=dict)
    algorithm_parameters: dict = field(default_factory=dict)
    collision_results: list = field(default_factory=list)
    operation_history: list = field(default_factory=list)

    # Model state
    current_shape: object = None
    current_faces: list = field(default_factory=list)
    # Non-BRep patch records used by trim-aware mesh-grid segmentation.  The
    # legacy current_faces list remains populated for downstream compatibility.
    surface_patches: list = field(default_factory=list)
    last_segmentation_diagnostics: dict = field(default_factory=dict)
    selected_face: object = None
    # Keep the pythonOCC AIS wrapper alive while it remains in the interactive
    # context. OCCT 7.4 can access-violate in EraseAll if only the C++ context
    # retains a highlight created from a short-lived Python local.
    selected_face_highlight: object = None
    selected_face_source_index: int = -1
    original_face_normal: object = None

    # Geometry
    face_centers: list = field(default_factory=list)
    face_normals: list = field(default_factory=list)
    face_viewpoint_samples: list = field(default_factory=list)
    center_view_points: list = field(default_factory=list)
    view_points: list = field(default_factory=list)

    # Viewpoints with pose
    center_view_points_with_pose: list = field(default_factory=list)
    view_points_with_pose: list = field(default_factory=list)
    viewpoint_records: list = field(default_factory=list)
    center_viewpoint_records: list = field(default_factory=list)
    viewpoint_parameters: ViewpointParameters = field(default_factory=ViewpointParameters)
    viewpoint_batch_parameters: ViewpointParameters = None

    # Optimal
    optimal_viewpoints: list = field(default_factory=list)
    optimal_viewpoints_with_pose: list = field(default_factory=list)
    optimal_viewpoint_records: list = field(default_factory=list)
    viewpoint_generation: int = 0  # Runtime identity of the current optimal set.
    hidden_path_points: set = field(default_factory=set)

    # Path
    optimal_path: list = field(default_factory=list)
    last_path_length: float = 0.0
    last_path_algorithm: str = ""
    path_algorithm_diagnostics: dict = field(default_factory=dict)

    # Speed planning (created only after an ordered path exists)
    speed_plan_result: object = None
    last_speed_csv_path: str = ""
    last_robodk_import: dict = field(default_factory=dict)
    last_reachability_report: dict = field(default_factory=dict)

    # Scanner mounting calibration. The object is an ExtrinsicConfig instance.
    extrinsic_config: object = None
    extrinsic_config_path: str = ""
    extrinsic_config_sha256: str = ""

    # Collision / sensor
    sensor_size_config: dict = field(default_factory=lambda: {"width": 80, "height": 60, "depth": 80})
    sensor_volumes_list: list = field(default_factory=list)
    face_obbs: list = field(default_factory=list)

    # Visual objects (display handles)
    workpiece_coordinate_system_size: float = 0.0
    workpiece_coordinate_system_objects: list = field(default_factory=list)
    coordinate_systems: list = field(default_factory=list)
    normal_line_objects: list = field(default_factory=list)
    optimal_path_objects: list = field(default_factory=list)
    sensor_volume_objects: list = field(default_factory=list)
    obb_visualizations: list = field(default_factory=list)

    # Reference normal for consistent face orientation
    reference_normal: object = None

    # Visibility flags
    show_model: bool = True
    show_workpiece_coordinate_system: bool = True
    show_face_centers: bool = True
    show_normal_lines: bool = True
    show_all_viewpoints: bool = True
    show_optimal_viewpoints: bool = True
    show_planned_path: bool = True
    show_sensor_volumes: bool = True
    show_obb_boxes: bool = True

    # Process flags
    collision_process_started: bool = False
    collision_process_finished: bool = False
    collision_process_cancelled: bool = False
    collision_detection_executed: bool = False
    sensor_volumes_created: bool = False
    obb_boxes_generated: bool = False

    # Workflow
    workflow_steps: list = field(default_factory=list)

    def record_operation(self, operation, parameters=None, status="completed",
                         summary="", mark_dirty=True):
        self.operation_history.append({
            "time": datetime.now(timezone.utc).isoformat(),
            "operation": str(operation),
            "parameters": dict(parameters or {}),
            "status": str(status),
            "summary": str(summary),
        })
        if mark_dirty:
            self.workstation_dirty = True

    def mark_modified(self):
        self.workstation_dirty = True

    def begin_new_workstation(self):
        self.workstation_id = str(uuid.uuid4())
        self.workstation_path = ""
        self.workstation_created_at = datetime.now(timezone.utc).isoformat()
        self.workstation_saved_at = ""
        self.workstation_dirty = False
        self.model_source_path = ""
        self.model_source_name = ""
        self.model_source_format = ""
        self.segmentation_parameters.clear()
        self.curvature_segmentation_parameters.clear()
        self.algorithm_parameters.clear()
        self.collision_results.clear()
        self.operation_history.clear()
        self.viewpoint_parameters = ViewpointParameters()

    def reset_all(self):
        self.begin_optimal_viewpoint_set()
        self.model_source_path = ""
        self.model_source_name = ""
        self.model_source_format = ""
        self.segmentation_parameters.clear()
        self.curvature_segmentation_parameters.clear()
        self.algorithm_parameters.clear()
        self.current_shape = None
        self.current_faces.clear()
        self.surface_patches.clear()
        self.last_segmentation_diagnostics.clear()
        self.selected_face = None
        self.selected_face_highlight = None
        self.selected_face_source_index = -1
        self.original_face_normal = None
        self.face_centers.clear()
        self.face_normals.clear()
        self.face_viewpoint_samples.clear()
        self.viewpoint_batch_parameters = None
        self.center_view_points.clear()
        self.view_points.clear()
        self.center_view_points_with_pose.clear()
        self.view_points_with_pose.clear()
        self.viewpoint_records.clear()
        self.center_viewpoint_records.clear()
        self.optimal_viewpoints.clear()
        self.optimal_viewpoints_with_pose.clear()
        self.optimal_viewpoint_records.clear()
        self.optimal_path.clear()
        self.last_path_length = 0.0
        self.last_path_algorithm = ""
        self.path_algorithm_diagnostics.clear()
        self.speed_plan_result = None
        self.last_speed_csv_path = ""
        self.last_robodk_import.clear()
        self.last_reachability_report.clear()
        self.sensor_volumes_list.clear()
        self.face_obbs.clear()
        self.collision_results.clear()
        self.workpiece_coordinate_system_size = 0.0
        self.workpiece_coordinate_system_objects.clear()
        self.coordinate_systems.clear()
        self.normal_line_objects.clear()
        self.optimal_path_objects.clear()
        self.sensor_volume_objects.clear()
        self.obb_visualizations.clear()
        self.reference_normal = None
        self.collision_process_started = False
        self.collision_process_finished = False
        self.collision_process_cancelled = False
        self.collision_detection_executed = False
        self.sensor_volumes_created = False
        self.obb_boxes_generated = False

    def invalidate_after_segmentation(self):
        self.begin_optimal_viewpoint_set()
        self.collision_results.clear()
        self.face_centers.clear()
        self.face_normals.clear()
        self.face_viewpoint_samples.clear()
        self.viewpoint_batch_parameters = None
        self.center_view_points.clear()
        self.view_points.clear()
        self.center_view_points_with_pose.clear()
        self.view_points_with_pose.clear()
        self.viewpoint_records.clear()
        self.center_viewpoint_records.clear()
        self.optimal_viewpoints.clear()
        self.optimal_viewpoints_with_pose.clear()
        self.optimal_viewpoint_records.clear()
        self.sensor_volumes_list.clear()
        self.face_obbs.clear()
        self.optimal_path.clear()
        self.last_path_length = 0.0
        self.last_path_algorithm = ""
        self.path_algorithm_diagnostics.clear()
        self.speed_plan_result = None
        self.last_speed_csv_path = ""
        self.last_robodk_import.clear()
        self.last_reachability_report.clear()
        self.reference_normal = None
        self.collision_process_started = False
        self.collision_process_finished = False
        self.collision_process_cancelled = False
        self.collision_detection_executed = False
        self.sensor_volumes_created = False
        self.obb_boxes_generated = False

    def invalidate_after_centers(self):
        """Invalidate viewpoint and later results after center recalculation."""
        self.center_view_points.clear()
        self.view_points.clear()
        self.center_view_points_with_pose.clear()
        self.view_points_with_pose.clear()
        self.viewpoint_records.clear()
        self.center_viewpoint_records.clear()
        self.viewpoint_batch_parameters = None
        self.invalidate_after_viewpoints()

    def invalidate_after_viewpoints(self):
        """Invalidate selections, collision/path and speed derived from viewpoints."""
        self.begin_optimal_viewpoint_set()
        self.optimal_viewpoints.clear()
        self.optimal_viewpoints_with_pose.clear()
        self.optimal_viewpoint_records.clear()
        self.optimal_path.clear()
        self.last_path_length = 0.0
        self.last_path_algorithm = ""
        self.path_algorithm_diagnostics.clear()
        self.speed_plan_result = None
        self.last_speed_csv_path = ""
        self.last_robodk_import.clear()
        self.last_reachability_report.clear()
        self.sensor_volumes_list.clear()
        self.face_obbs.clear()
        self.collision_results.clear()
        self.collision_detection_executed = False
        self.sensor_volumes_created = False
        self.obb_boxes_generated = False

    def invalidate_after_optimal_viewpoints(self):
        """Invalidate ordered-path and sensor results after optimal selection."""
        self.begin_optimal_viewpoint_set()
        self.optimal_path.clear()
        self.last_path_length = 0.0
        self.last_path_algorithm = ""
        self.path_algorithm_diagnostics.clear()
        self.speed_plan_result = None
        self.last_speed_csv_path = ""
        self.last_robodk_import.clear()
        self.last_reachability_report.clear()
        self.sensor_volumes_list.clear()
        self.collision_results.clear()
        self.collision_detection_executed = False
        self.sensor_volumes_created = False

    def begin_optimal_viewpoint_set(self):
        self.viewpoint_generation += 1
        self.hidden_path_points.clear()

    def invalidate_after_path_order(self):
        self.speed_plan_result = None
        self.last_speed_csv_path = ""
        self.last_robodk_import.clear()
        self.last_reachability_report.clear()

    def invalidate_after_path_edit(self):
        """Drop derived results after a selected scanner pose changes."""
        self.invalidate_after_path_order()
        self.sensor_volumes_list.clear()
        self.collision_results.clear()
        self.sensor_volumes_created = False
        self.collision_detection_executed = False
        self.collision_process_started = False
        self.collision_process_finished = False
        self.collision_process_cancelled = False
