"""Reusable geometric point-set structures with parameterized selection and transformations."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Any, Dict, Tuple
import numpy as np

from simulator.core.geometry import compute_distance

if TYPE_CHECKING:
    from simulator.core.setup import StructureSpec


class StructureKind(Enum):
    """High-level structure generation kind."""

    PREDEFINED = "predefined"
    REGULAR_POLYGON = "regular_polygon"
    LINE = "line"
    TWO_LAYER = "two_layer"


MAX_STRUCTURE_POINTS = 256


def _validate_parameterized_point_count(
    n_points: int,
    *,
    structure_label: str,
    minimum: int,
) -> int:
    if not isinstance(n_points, int) or isinstance(n_points, bool):
        raise TypeError(f"{structure_label} n_points must be an integer")
    if n_points < minimum:
        raise ValueError(f"{structure_label} n_points must be >= {minimum}")
    if n_points > MAX_STRUCTURE_POINTS:
        raise ValueError(
            f"{structure_label} n_points must be <= {MAX_STRUCTURE_POINTS}"
        )
    return int(n_points)


@dataclass(frozen=True)
class StructureType:
    """Structure specification for predefined and parameterized layouts."""

    kind: StructureKind
    name: str | None = None
    n_points: int | None = None

    def __post_init__(self) -> None:
        if self.kind == StructureKind.REGULAR_POLYGON:
            _validate_parameterized_point_count(
                self.n_points,
                structure_label="regular polygon",
                minimum=3,
            )
        elif self.kind == StructureKind.LINE:
            _validate_parameterized_point_count(
                self.n_points,
                structure_label="line",
                minimum=2,
            )
        elif self.kind == StructureKind.TWO_LAYER:
            _validate_parameterized_point_count(
                self.n_points,
                structure_label="two-layer",
                minimum=4,
            )

    @staticmethod
    def Predefined(name: str) -> "StructureType":
        if not isinstance(name, str):
            raise TypeError("predefined structure name must be a string")
        normalized = name.strip().lower()
        if not normalized:
            raise ValueError("predefined structure name must be a non-empty string")
        return StructureType(kind=StructureKind.PREDEFINED, name=normalized)

    @staticmethod
    def RegularPolygon(n_points: int) -> "StructureType":
        return StructureType(kind=StructureKind.REGULAR_POLYGON, n_points=n_points)

    @staticmethod
    def Line(n_points: int) -> "StructureType":
        return StructureType(kind=StructureKind.LINE, n_points=n_points)

    @staticmethod
    def TwoLayer(n_points: int) -> "StructureType":
        """3-D formation for any N >= 4: two staggered horizontal rings."""
        return StructureType(kind=StructureKind.TWO_LAYER, n_points=n_points)

    @staticmethod
    def predefined_options() -> tuple["StructureType", ...]:
        return tuple(StructureType.Predefined(name) for name in _PREDEFINED_NAMES)

    def __str__(self) -> str:
        if self.kind == StructureKind.PREDEFINED:
            return f"predefined:{self.name}"
        if self.kind == StructureKind.REGULAR_POLYGON:
            return f"regular_polygon:{self.n_points}"
        if self.kind == StructureKind.LINE:
            return f"line:{self.n_points}"
        if self.kind == StructureKind.TWO_LAYER:
            return f"two_layer:{self.n_points}"
        return f"{self.kind.value}:{self.name or self.n_points}"


_LINE: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=float,
)

_COLLINEAR_TRIPLE: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ],
    dtype=float,
)

_TRIANGLE: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.5, 0.866, 0.0],
    ],
    dtype=float,
)

_SQUARE: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.707107, 0.0, 0.0],
        [0.707107, 0.707107, 0.0],
        [0.0, 0.707107, 0.0],
    ],
    dtype=float,
)

_PENTAGON: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.618034, 0.0, 0.0],
        [0.809017, 0.587785, 0.0],
        [0.309017, 0.951057, 0.0],
        [-0.190983, 0.587785, 0.0],
    ],
    dtype=float,
)

_HEXAGON: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.5, 0.0, 0.0],
        [0.75, 0.433013, 0.0],
        [0.5, 0.866025, 0.0],
        [0.0, 0.866025, 0.0],
        [-0.25, 0.433013, 0.0],
    ],
    dtype=float,
)

_HEXAGRAM: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.288677, 0.0, 0.0],
        [0.433016, 0.249994, 0.0],
        [0.288677, 0.499989, 0.0],
        [0.0, 0.499989, 0.0],
        [-0.144339, 0.249994, 0.0],
        [0.144339, -0.249994, 0.0],
        [0.577355, 0.0, 0.0],
        [0.577355, 0.499989, 0.0],
        [0.144339, 0.749983, 0.0],
        [-0.288677, 0.499989, 0.0],
        [-0.288677, 0.0, 0.0],
    ],
    dtype=float,
)

_HEXAGRAM_WITH_LEADER: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [-0.144339, -1.749983, 0.0],
        [0.144338, -1.749983, 0.0],
        [0.288677, -1.499989, 0.0],
        [0.144338, -1.249994, 0.0],
        [-0.144339, -1.249994, 0.0],
        [-0.288678, -1.499989, 0.0],
        [0.0, -1.999977, 0.0],
        [0.433016, -1.749983, 0.0],
        [0.433016, -1.249994, 0.0],
        [0.0, -1.0, 0.0],
        [-0.433016, -1.249994, 0.0],
        [-0.433016, -1.749983, 0.0],
    ],
    dtype=float,
)

_DODECAGON = np.array(
    [
        [0.0, 0.0, 0.0],
        [-0.0669875, 0.25, 0.0],
        [-0.25, 0.4330125, 0.0],
        [-0.5, 0.5, 0.0],
        [-0.75, 0.4330125, 0.0],
        [-0.9330125, 0.25, 0.0],
        [-1.0, 0.0, 0.0],
        [-0.9330125, -0.25, 0.0],
        [-0.75, -0.4330125, 0.0],
        [-0.5, -0.5, 0.0],
        [-0.25, -0.4330125, 0.0],
        [-0.0669875, -0.25, 0.0],
    ],
    dtype=float,
)

_PYRAMID: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],
        [0.707107, 0.0, 0.0],
        [0.707107, 0.707107, 0.0],
        [0.0, 0.707107, 0.0],
        [0.353553, 0.353553, 0.707107],
    ],
    dtype=float,
)

_TRIANGULAR_PYRAMID_TWO_LAYERS: np.ndarray = np.array(
    [
        # Base triangle (z = 0)
        [0.0, 0.0, 0.0],
        [0.866025, 0.0, 0.0],
        [0.433013, 0.75, 0.0],

        # Apex
        [0.433013, 0.25, 0.866025],

        # Midpoints on edges (apex -> base vertices)
        [0.216506, 0.125, 0.433013],
        [0.649519, 0.125, 0.433013],
        [0.433013, 0.5, 0.433013],
    ],
    dtype=float,
)

_DODECAHEDRON: np.ndarray = np.array(
    [
        [0.0, 0.0, 0.0],

        [0.0, 0.0, 0.577350],
        [0.0, 0.577350, 0.0],
        [0.0, 0.577350, 0.577350],
        [0.577350, 0.0, 0.0],
        [0.577350, 0.0, 0.577350],
        [0.577350, 0.577350, 0.0],
        [0.577350, 0.577350, 0.577350],

        [0.288675, 0.110264, -0.178411],
        [0.110264, -0.178411, 0.288675],
        [-0.178411, 0.288675, 0.110264],

        [0.288675, 0.110264, 0.755761],
        [0.110264, 0.755761, 0.288675],
        [0.755761, 0.288675, 0.110264],

        [0.288675, 0.467086, -0.178411],
        [0.467086, -0.178411, 0.288675],
        [-0.178411, 0.288675, 0.467086],

        [0.288675, 0.467086, 0.755761],
        [0.467086, 0.755761, 0.288675],
        [0.755761, 0.288675, 0.467086],
    ],
    dtype=float,
)

_PREDEFINED_STRUCTURES: Dict[str, np.ndarray] = {
    "line": _LINE,
    "collinear_triple": _COLLINEAR_TRIPLE,
    "triangle": _TRIANGLE,
    "square": _SQUARE,
    "pentagon": _PENTAGON,
    "hexagon": _HEXAGON,
    "hexagram": _HEXAGRAM,
    "hexagram_with_leader": _HEXAGRAM_WITH_LEADER,
    "dodecagon": _DODECAGON,
    "pyramid": _PYRAMID,
    "dodecahedron": _DODECAHEDRON,
    "triangular_pyramid_two_layers": _TRIANGULAR_PYRAMID_TWO_LAYERS,
}

_PREDEFINED_NAMES: tuple[str, ...] = tuple(_PREDEFINED_STRUCTURES.keys())


def _coerce_structure(structure: Any) -> StructureType:
    """Normalize incoming structure references to a StructureType instance."""
    if isinstance(structure, StructureType):
        return structure
    if isinstance(structure, str):
        return StructureType.Predefined(structure)
    value = getattr(structure, "value", None)
    if isinstance(value, str):
        return StructureType.Predefined(value)
    raise TypeError("structure must be a StructureType or predefined structure name string")


def _validate_params(
    structure: StructureType,
    scale: float,
    translation_xyz: tuple[float, float, float],
    rotation_rpy_deg: tuple[float, float, float],
) -> None:
    """Validate structure transform parameters.

    Parameters
    ----------
    structure : StructureType
        Structure specification.
    scale : float
        Scale factor.
    translation_xyz : tuple[float, float, float]
        Translation offset.
    rotation_rpy_deg : tuple[float, float, float]
        Roll, pitch and yaw rotations in degrees.

    Raises
    ------
    TypeError
        If parameter types are invalid.
    ValueError
        If parameter values are invalid.
    """
    if not isinstance(structure, StructureType):
        raise TypeError("structure must be a StructureType value")
    if structure.kind == StructureKind.PREDEFINED and structure.name is None:
        raise ValueError("predefined structure requires a name")
    if structure.kind in {StructureKind.REGULAR_POLYGON, StructureKind.LINE} and structure.n_points is None:
        raise ValueError(f"{structure.kind.value} requires n_points")
    if not isinstance(scale, (int, float)):
        raise TypeError("scale must be a number")
    if scale <= 0:
        raise ValueError("scale must be > 0")
    if not isinstance(translation_xyz, tuple) or len(translation_xyz) != 3:
        raise TypeError("translation_xyz must be a tuple of three floats")
    for v in translation_xyz:
        if not isinstance(v, (int, float)):
            raise TypeError("translation_xyz components must be numbers")
        if not np.isfinite(float(v)):
            raise ValueError("translation_xyz components must be finite")
    if not isinstance(rotation_rpy_deg, tuple) or len(rotation_rpy_deg) != 3:
        raise TypeError("rotation_rpy_deg must be a tuple of three floats")
    for v in rotation_rpy_deg:
        if not isinstance(v, (int, float)):
            raise TypeError("rotation_rpy_deg components must be numbers")
        if not np.isfinite(float(v)):
            raise ValueError("rotation_rpy_deg components must be finite")


def _scale(points: np.ndarray, s: float) -> np.ndarray:
    """Scale points by a scalar.

    Parameters
    ----------
    points : numpy.ndarray
        Point coordinates with shape ``(n, 3)``.
    s : float
        Scale factor.

    Returns
    -------
    numpy.ndarray
        Scaled point coordinates.
    """
    return points * float(s)


def _rotate(points: np.ndarray, angle_deg: float) -> np.ndarray:
    """Rotate points in the XY plane.

    Parameters
    ----------
    points : numpy.ndarray
        Point coordinates with shape ``(n, 3)``.
    angle_deg : float
        Rotation angle in degrees.

    Returns
    -------
    numpy.ndarray
        Rotated point coordinates.
    """
    if angle_deg == 0.0:
        return points
    theta = np.deg2rad(float(angle_deg))
    c, s = np.cos(theta), np.sin(theta)
    rotated = np.asarray(points, dtype=float).copy()
    rotated[:, :2] = rotated[:, :2] @ np.array([[c, -s], [s, c]], dtype=float).T
    return rotated


def _rotate_rpy(
    points: np.ndarray,
    rotation_rpy_deg: tuple[float, float, float],
) -> np.ndarray:
    """Rotate row-vector points using intrinsic roll, pitch, then yaw."""
    roll, pitch, yaw = np.deg2rad(np.asarray(rotation_rpy_deg, dtype=float))
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.asarray([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.asarray([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.asarray([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return np.asarray(points, dtype=float) @ (rz @ ry @ rx).T


def _build_regular_polygon(n_points: int) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * np.pi, int(n_points), endpoint=False)
    points = np.zeros((int(n_points), 3), dtype=float)
    points[:, 0] = 0.5 * np.cos(angles)
    points[:, 1] = 0.5 * np.sin(angles)
    return points


def _build_line(n_points: int) -> np.ndarray:
    xs = np.arange(int(n_points), dtype=float) - ((float(n_points) - 1.0) / 2.0)
    points = np.zeros((int(n_points), 3), dtype=float)
    points[:, 0] = xs
    return points


def _build_two_layer(n_points: int) -> np.ndarray:
    """Lower ring of ceil(N/2) drones (radius 0.5, z = 0) and an upper ring of
    the rest (radius 0.25, z = 0.35), rotated by half the lower angular step.

    The smaller, rotated upper ring keeps every upper drone horizontally
    offset from the lower ones (downwash), and the two layers make the
    formation non-coplanar, hence infinitesimally rigid with all pairs.
    """
    n = int(n_points)
    n_low = (n + 1) // 2
    n_up = n - n_low
    low = np.linspace(0.0, 2.0 * np.pi, n_low, endpoint=False)
    up = np.linspace(0.0, 2.0 * np.pi, n_up, endpoint=False) + np.pi / n_low
    points = np.zeros((n, 3), dtype=float)
    points[:n_low, 0] = 0.5 * np.cos(low)
    points[:n_low, 1] = 0.5 * np.sin(low)
    points[n_low:, 0] = 0.25 * np.cos(up)
    points[n_low:, 1] = 0.25 * np.sin(up)
    points[n_low:, 2] = 0.35
    return points


def _resolve_structure_points(structure: StructureType) -> np.ndarray:
    if structure.kind == StructureKind.PREDEFINED:
        assert structure.name is not None
        base = _PREDEFINED_STRUCTURES.get(structure.name)
        if base is None:
            raise ValueError(f"Unknown predefined structure: {structure.name}")
        return np.asarray(base, dtype=float)

    if structure.kind == StructureKind.REGULAR_POLYGON:
        assert structure.n_points is not None
        n_points = _validate_parameterized_point_count(
            structure.n_points,
            structure_label="regular polygon",
            minimum=3,
        )
        return _build_regular_polygon(n_points)

    if structure.kind == StructureKind.LINE:
        assert structure.n_points is not None
        n_points = _validate_parameterized_point_count(
            structure.n_points,
            structure_label="line",
            minimum=2,
        )
        return _build_line(n_points)

    if structure.kind == StructureKind.TWO_LAYER:
        assert structure.n_points is not None
        n_points = _validate_parameterized_point_count(
            structure.n_points,
            structure_label="two-layer",
            minimum=4,
        )
        return _build_two_layer(n_points)

    raise ValueError(f"Unsupported structure kind: {structure.kind}")


def _translate(points: np.ndarray, t: Tuple[float, float]) -> np.ndarray:
    """Translate points in the XY plane.

    Parameters
    ----------
    points : numpy.ndarray
        Point coordinates with shape ``(n, 3)``.
    t : tuple[float, float]
        Translation offset.

    Returns
    -------
    numpy.ndarray
        Translated point coordinates.
    """
    dx, dy = float(t[0]), float(t[1])
    return points + np.array([dx, dy, 0.0], dtype=float)


def _translate_xyz(
    points: np.ndarray,
    translation_xyz: tuple[float, float, float],
) -> np.ndarray:
    return np.asarray(points, dtype=float) + np.asarray(translation_xyz, dtype=float)


def get_structure(
    structure: StructureType = StructureType.Predefined("line"),
    scale: float = 1.0,
    translation: Tuple[float, float] = (0.0, 0.0),
    rotation_deg: float = 0.0,
    *,
    translation_xyz: tuple[float, float, float] | None = None,
    rotation_rpy_deg: tuple[float, float, float] | None = None,
    spec: "StructureSpec | None" = None,
) -> np.ndarray:
    """Return a transformed copy of the selected structure.

    Parameters
    ----------
    structure : StructureType
        Structure selector to load. May also be a predefined structure name
        string, which is normalized internally to ``StructureType.Predefined``.
    scale : float, optional
        Uniform scale factor applied before rotation and translation.
    translation : tuple[float, float], optional
        XY translation offset applied after scaling and rotation.
    rotation_deg : float, optional
        Rotation angle in degrees in the XY plane.
    spec : StructureSpec | None, optional
        Optional structure bundle. When provided, its ``structure``, ``scale``,
        ``translation``, and ``rotation_deg`` fields override the explicit
        arguments above.

    Returns
    -------
    numpy.ndarray
        Transformed point coordinates with shape ``(n, 3)`` as a float array.

    Raises
    ------
    TypeError
        If the structure selector or transform parameter types are invalid.
    ValueError
        If the structure selection is unknown or the transform parameter values
        are invalid.

    Notes
    -----
    Transformations are applied in this order: scale, then XY rotation, then
    XY translation. The returned array is always a copy, so callers can mutate
    it without affecting the predefined structure templates.
    """
    if spec is not None:
        structure = spec.structure
        scale = spec.scale
        translation = spec.translation
        rotation_deg = spec.rotation_deg
        translation_xyz = spec.translation_xyz
        rotation_rpy_deg = spec.rotation_rpy_deg

    if translation_xyz is not None and translation != (0.0, 0.0):
        raise ValueError("translation and translation_xyz cannot both be configured")
    if rotation_rpy_deg is not None and float(rotation_deg) != 0.0:
        raise ValueError("rotation_deg and rotation_rpy_deg cannot both be configured")
    resolved_translation = (
        tuple(float(value) for value in translation_xyz)
        if translation_xyz is not None
        else (float(translation[0]), float(translation[1]), 0.0)
    )
    resolved_rotation = (
        tuple(float(value) for value in rotation_rpy_deg)
        if rotation_rpy_deg is not None
        else (0.0, 0.0, float(rotation_deg))
    )

    structure = _coerce_structure(structure)
    _validate_params(structure, scale, resolved_translation, resolved_rotation)

    base = _resolve_structure_points(structure)

    pts = np.asarray(base, dtype=float).copy()
    if scale != 1.0:
        pts = _scale(pts, scale)
    if resolved_rotation != (0.0, 0.0, 0.0):
        pts = _rotate_rpy(pts, resolved_rotation)
    if resolved_translation != (0.0, 0.0, 0.0):
        pts = _translate_xyz(pts, resolved_translation)
    return pts

def build_desired_distances(
    structure_type: StructureType,
    *,
    scale: float = 1.0,
    translation: Tuple[float, float] = (0.0, 0.0),
    rotation_deg: float = 0.0,
) -> np.ndarray:
    """
    Build the desired distance matrix for a given structure configuration.

    Parameters
    ----------
    structure_type : StructureType
        The structure specification defining which structure to generate.
    scale : float
        Structure scale factor.
    translation : tuple[float, float]
        XY translation.
    rotation_deg : float
        Rotation angle in degrees.

    Returns
    -------
    numpy.ndarray
        Symmetric matrix (n, n) containing the desired pairwise distances.
    """

    # Generate the transformed structure points
    desired_points = get_structure(
        structure_type,
        scale=scale,
        translation=translation,
        rotation_deg=rotation_deg,
    )

    n = len(desired_points)

    desired_distances = np.array(
        [
            [
                compute_distance(desired_points[i], desired_points[j])
                for j in range(n)
            ]
            for i in range(n)
        ],
        dtype=float,
    )

    return desired_distances

