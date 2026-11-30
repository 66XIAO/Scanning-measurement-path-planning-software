from dataclasses import dataclass


# MetraSCAN nominal stand-off distance (mm).
VIEWPOINT_DISTANCE = 300.0
NUM_CANDIDATES_PER_FACE = 6
ZENITH_ANGLE_DEG = 10.0
MAX_TILTED_VIEWPOINTS = 36


@dataclass(frozen=True)
class ViewpointParameters:
    num_candidates: int = NUM_CANDIDATES_PER_FACE
    zenith_deg: float = ZENITH_ANGLE_DEG
    azimuth_start_deg: float = 0.0

    def __post_init__(self):
        if type(self.num_candidates) is not int or not 0 <= self.num_candidates <= MAX_TILTED_VIEWPOINTS:
            raise ValueError("Invalid tilted viewpoint count")
        minimum = 0.1 if self.num_candidates else 0.0
        if not minimum <= self.zenith_deg <= 89.9 or not 0 <= self.azimuth_start_deg < 360:
            raise ValueError("Invalid viewpoint angles")

# Nominal scanner data. Associating this section with the stand-off distance,
# symmetric depth and proportional section growth are modeling assumptions.
SCANNER_REFERENCE_WIDTH_MM = 310.0
SCANNER_REFERENCE_HEIGHT_MM = 350.0
SCANNER_DEPTH_OF_FIELD_MM = 250.0
SCANNER_NEAR_DISTANCE_MM = VIEWPOINT_DISTANCE - SCANNER_DEPTH_OF_FIELD_MM / 2
SCANNER_FAR_DISTANCE_MM = VIEWPOINT_DISTANCE + SCANNER_DEPTH_OF_FIELD_MM / 2
# Car-door example: ceil(837 / 310), ceil(970 / 350), no added margin.
# UV segmentation does not guarantee these physical cell dimensions.
DEFAULT_SEGMENT_U = 3
DEFAULT_SEGMENT_V = 3


@dataclass
class ABCConfig:
    food_number: int = 60
    limit: int = 150
    maximum_evaluation: int = 35000
    show_progress: bool = True
    random_seed: bool = False
    seed: int = 2025
    closed_tour: bool = False
    angle_threshold_deg: float = 30.0
    distance_weight_scale: float = 150.0
    corner_weight: float = 0.0
    visualize: bool = True
    vis_save_dir: str = "viz_frames"
    vis_interval_evals: int = 3000
    plot_history: bool = True

    @property
    def weights(self):
        return (1 / self.distance_weight_scale, self.corner_weight)


DEFAULT_ABC_CONFIG = ABCConfig()


@dataclass
class MSCGAConfig:
    pop_size: int = 200
    generations: int = 1500
    crossover_rate: float = 0.9
    mutation_rate: float = 0.08
    show_progress: bool = True

    # 2-opt local search probability per phase
    two_opt_early: float = 0.02
    two_opt_mid: float = 0.10
    two_opt_late: float = 0.08


DEFAULT_MSCGA_CONFIG = MSCGAConfig()
