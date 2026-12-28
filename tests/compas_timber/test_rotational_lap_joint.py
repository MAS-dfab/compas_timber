import pytest
from compas.data import json_dumps
from compas.data import json_loads
from compas.geometry import Line
from compas.geometry import Point
from compas.geometry import Rotation
from compas.geometry import Vector
from compas_brep import Brep

from compas_timber.connections import RotationalLapJoint
from compas_timber.elements import Beam
from compas_timber.model import TimberModel

RECTANGLE = [[0, 0], [1, 0], [1, 1], [0, 1]]
CHEVRON = [[1, 0], [0.87, 0.5], [1, 1], [0.13, 1], [0, 0.5], [0.13, 0]]
ARROW = [[0, 0], [0.87, 0], [1, 0.5], [0.87, 1], [0, 1]]
SWALLOWTAIL = [[0, 0], [1, 0], [1, 1], [0, 1], [0.13, 0.5]]
HEXAGON = [[0.13, 0], [0.87, 0], [1, 0.5], [0.87, 1], [0.13, 1], [0, 0.5]]
PARALLELOGRAM = [[0, 0], [0.74, 0], [1, 1], [0.26, 1]]


def build(direction=(0, 1, 0), z_vector=(0, 0, 1), **kwargs):
    model = TimberModel()
    along = Vector(*direction).unitized() * 200
    main = Beam.from_centerline(Line(Point(0, 0, 0) - along, Point(0, 0, 0) + along), width=80, height=80, z_vector=Vector(*z_vector))
    cross = Beam.from_centerline(Line(Point(-200, 0, 0), Point(200, 0, 0)), width=80, height=80, z_vector=Vector(0, 0, 1))
    model.add_element(main)
    model.add_element(cross)
    joint = RotationalLapJoint.create(model, main, cross, **kwargs)
    return model, joint, main, cross, [error.debug_info for error in model.process_joinery()]


def overlap(a, b):
    return sum(abs(piece.volume) for piece in Brep.from_boolean_intersection(a, b))


@pytest.mark.parametrize("section", [RECTANGLE, CHEVRON, ARROW, SWALLOWTAIL, HEXAGON, PARALLELOGRAM])
def test_main_beam_fits_into_cross_beam_and_turns_out(section):
    _, joint, main, cross, errors = build(section=section)

    assert not errors
    a, b = main.geometry, cross.geometry
    assert not main.debug_info and not cross.debug_info
    # what main_beam keeps inside of cross_beam is what cross_beam loses, to less than 0.1 mm along the walls
    lost = cross.blank.volume - b.volume
    assert overlap(a, Brep.from_box(cross.blank)) == pytest.approx(lost, abs=500)
    assert overlap(a, b) < 200
    axis = joint.rotation_axis
    turned = a.transformed(Rotation.from_axis_and_angle(axis.direction, 0.1, axis.start))
    assert overlap(turned, b) < 200
    assert overlap(a.translated([0, 0, 5]), b) > 1000  # the hook holds it


def test_features_and_their_names():
    _, _, main, cross, _ = build()
    assert [feature.name for feature in cross.features] == ["Way in"]
    assert [feature.name for feature in main.features] == ["Floor", "Hook wall", "Outer wall"]
    _, _, main, cross, _ = build(section=CHEVRON)
    assert [feature.name for feature in cross.features] == ["Way in 1", "Way in 2"]
    assert [feature.name for feature in main.features] == ["Floor", "Hook wall 1", "Hook wall 2", "Outer wall 1", "Outer wall 2"]


def test_defaults_and_flips():
    _, joint, _, _, _ = build()
    assert (joint.rotation_radius, joint.taper_angle, joint.floor_angle, joint.cut_plane_bias) == (80, 2, 15, 0.5)
    assert joint.release_angle == pytest.approx(36.0, abs=0.1)
    axis = joint.rotation_axis
    _, flipped, _, _, errors = build(flip_axis=True, flip_lap_side=True)
    assert not errors
    assert flipped.rotation_axis.midpoint.x == pytest.approx(-axis.midpoint.x)
    assert flipped.rotation_axis.midpoint.z == pytest.approx(-axis.midpoint.z)


@pytest.mark.parametrize(
    "kwargs, reason",
    [
        ({"direction": (1, 2, 0)}, "right angles"),
        ({"z_vector": (1, 0, 2)}, "right angles"),
        ({"taper_angle": 40}, "taper_angle smaller"),
        ({"rotation_radius": 40}, "no room to turn it out"),
        ({"floor_angle": 60}, "floor_angle smaller"),
        ({"section": [[0, 0], [0.4, 0], [3, 1], [2.6, 1]]}, "no wood left"),
    ],
)
def test_what_can_not_be_made_is_said(kwargs, reason):
    assert reason in build(**kwargs)[-1][0]


@pytest.mark.parametrize(
    "section",
    [
        [[0, 0], [1, 0], [0.9, 0.3], [1, 0.6], [1, 1], [0, 1]],  # two corners on one side
        [[0, 0], [1, 0], [0.9, 0.3], [1, 1], [0, 1], [0.1, 0.6]],  # corners at different places
        [[0, 0], [1, 0], [0.5, 1]],  # ends in a point
        [[0, 0], [1, 0]],
    ],
)
def test_sections_it_can_not_be_made_with(section):
    with pytest.raises(ValueError):
        build(section=section)


def test_serialization():
    model, joint, _, _, _ = build(section=CHEVRON, taper_angle=3, flip_axis=True)
    copy = list(json_loads(json_dumps(model)).joints)[0]
    assert isinstance(copy, RotationalLapJoint)
    for name in ("section", "rotation_radius", "taper_angle", "floor_angle", "flip_axis", "flip_lap_side", "cut_plane_bias"):
        assert getattr(copy, name) == getattr(joint, name)
