import math

from compas.geometry import Frame
from compas.geometry import Line
from compas.geometry import Plane
from compas.geometry import Point
from compas.geometry import Polyline
from compas.geometry import Transformation
from compas.geometry import Vector
from compas.geometry import intersection_line_line
from compas_brep import NurbsCurve
from compas_brep import NurbsSurface

from compas_timber.errors import BeamJoiningError
from compas_timber.fabrication import DualContour
from compas_timber.fabrication import FreeContour
from compas_timber.fabrication import FreeSurface
from compas_timber.fabrication import Pocket
from compas_timber.geometry import polyhedron_from_box_planes

from .lap_joint import LapJoint
from .solver import JointTopology
from .utilities import are_beams_aligned_with_cross_vector

# the sections of Anja's rotational laps, their slanted sides made for a 15 degree dovetail cutter
SECTIONS = {
    "rectangle": [[0, 0], [1, 0], [1, 1], [0, 1]],
    "chevron": [[1, 0], [0.866, 0.5], [1, 1], [0.134, 1], [0, 0.5], [0.134, 0]],
    "arrow": [[0, 0], [0.866, 0], [1, 0.5], [0.866, 1], [0, 1]],
    "swallowtail": [[0, 0], [1, 0], [1, 1], [0, 1], [0.134, 0.5]],
    "hexagon": [[0.134, 0], [0.866, 0], [1, 0.5], [0.866, 1], [0.134, 1], [0, 0.5]],
    "parallelogram": [[0, 0], [0.732, 0], [1, 1], [0.268, 1]],
}


class RotationalLapJoint(LapJoint):
    """Represents a lap which goes together by turning: `main_beam` turns into `cross_beam` about a line beside it, and a hook of
    `cross_beam` holds it there.

    It is a base for joints of this kind: a joint made from it gives a section and a few numbers. It works as it is as well, with a
    rectangle for its section.

    The beams cross at right angles. The line lies on the face of `cross_beam` which `main_beam` comes in through, along
    `main_beam`. `main_beam` rests on a sloping floor. The section is drawn on this floor. The way it takes when it turns about the line is
    cut out of `cross_beam`, and `main_beam` keeps what fits into that.

    After the `XRotationalLapJoint` by Anja, from which the section, the taper and the rotation axis are taken.

    This joint type is compatible with beams in X topology.

    Please use `RotationalLapJoint.create()` to properly create an instance of this class and associate it with a model.

    Parameters
    ----------
    main_beam : :class:`~compas_timber.elements.Beam`
        The beam which is turned into the joint.
    cross_beam : :class:`~compas_timber.elements.Beam`
        The beam with the hook.
    section : str or list of :class:`~compas.geometry.Point` or :class:`~compas.geometry.Polyline`, optional
        The shape of the lap: "rectangle", "chevron", "arrow", "swallowtail", "hexagon" or "parallelogram", or a closed polygon of your
        own, of which X and Y are used. X runs along the floor, from the outer wall to the hook, and
        Y across `cross_beam`. It is scaled to the width of `cross_beam` and keeps its angles; only the distance between its two long
        sides follows from the floor. Each long side can have one corner, both at the same Y. Default is "rectangle".
    rotation_radius : float, optional
        The distance from the middle of `main_beam` to the line it turns about. Default is the width of `main_beam`.
    taper_angle : float, optional
        How much the walls come closer together towards the floor, in degrees: how far each of them turns off its arc about the
        line, where it meets the floor. The joint goes in loosely and gets tight at the end. Default is 2.0.
    floor_angle : float, optional
        How much the floor slopes, down and away from the line, in degrees. Default is 15.0.
    flip_axis : bool, optional
        If True, the line lies on the other side of `main_beam`.
    flip_lap_side : bool, optional
        If True, `main_beam` comes in through the opposite face of `cross_beam`.
    cut_plane_bias : float, optional
        How deep the floor lies in the middle of `main_beam`: 0 is the face `main_beam` comes in through, 1 is as deep as the beams
        overlap. Default is 0.5.

    Attributes
    ----------
    main_beam : :class:`~compas_timber.elements.Beam`
        The beam which is turned into the joint.
    cross_beam : :class:`~compas_timber.elements.Beam`
        The beam with the hook.
    rotation_axis : :class:`~compas.geometry.Line`
        The line `main_beam` turns about. A positive angle, by the right-hand rule, turns it out of the joint.
    release_angle : float
        How far `main_beam` has to turn until it is free, in degrees.

    """

    SUPPORTED_TOPOLOGY = JointTopology.TOPO_X
    MARGIN = 0.05  # how far cuts reach past the wood, as a fraction of the width of cross_beam
    # how far walls reach past the sides of cross_beam and into each other, as a fraction of its width: the geometry kernel
    # loses walls which only meet, or which end at the same place
    OVERLAP = 1e-4
    LEAN = math.radians(2.0)
    ARC_STEP = 3.0  # degrees per straight piece of an arc, where the outline can't have exact arcs

    @property
    def __data__(self):
        data = super(RotationalLapJoint, self).__data__
        data["section"] = self.section
        data["rotation_radius"] = self.rotation_radius
        data["taper_angle"] = self.taper_angle
        data["floor_angle"] = self.floor_angle
        data["flip_axis"] = self.flip_axis
        return data

    def __init__(
        self,
        main_beam=None,
        cross_beam=None,
        section="rectangle",
        rotation_radius=None,
        taper_angle=2.0,
        floor_angle=15.0,
        flip_axis=False,
        flip_lap_side=False,
        cut_plane_bias=0.5,
        **kwargs,
    ):
        super(RotationalLapJoint, self).__init__(main_beam, cross_beam, flip_lap_side, cut_plane_bias, **kwargs)
        self.section = section
        self.rotation_radius = rotation_radius
        self.taper_angle = taper_angle
        self.floor_angle = floor_angle
        self.flip_axis = flip_axis

        if self.main_beam and self.cross_beam:
            self._set_unset_attributes()

    @property
    def main_beam(self):
        return self.beam_a

    @property
    def cross_beam(self):
        return self.beam_b

    @property
    def section(self):
        return self._section

    @section.setter
    def section(self, value):
        if isinstance(value, str):
            if value not in SECTIONS:
                raise ValueError("There is no section {!r}. There are {}, or give the points of your own.".format(value, ", ".join(SECTIONS)))
        else:
            value = [[float(point[0]), float(point[1])] for point in value]
            value = value[:-1] if value[0] == value[-1] else value
        self._section = value
        _long_sides(self._section_points)  # raises a ValueError for a section the joint can't be made with

    @property
    def _section_points(self):
        return SECTIONS[self.section] if isinstance(self.section, str) else self.section

    @property
    def rotation_axis(self):
        half = self._cross_width / 2.0
        return Line(Point(self.rotation_radius, -half, 0.0), Point(self.rotation_radius, half, 0.0)).transformed(self._to_model)

    @property
    def release_angle(self):
        _, hook, outer = self._geometry()
        return math.degrees(max(_turn_up(point, self.rotation_radius) for _, points in (hook, outer) for point in points))

    def _set_unset_attributes(self):
        if self.rotation_radius is None:
            self.rotation_radius = self._main_width

    @classmethod
    def check_elements_compatibility(cls, elements, raise_error=False):
        """Checks that the beams cross at right angles and lie flat on each other.

        Parameters
        ----------
        elements : list(:class:`~compas_timber.elements.Beam`)
            The main beam and the cross beam.
        raise_error : bool, optional
            If True, raises a :class:`~compas_timber.errors.BeamJoiningError` instead of returning False.

        Returns
        -------
        bool
            True if the beams are compatible.

        """
        main_beam, cross_beam = elements
        square = abs(main_beam.centerline.direction.dot(cross_beam.centerline.direction)) < 1e-3
        compatible = square and are_beams_aligned_with_cross_vector(main_beam, cross_beam)
        if raise_error and not compatible:
            raise BeamJoiningError(elements, cls, debug_info="The beams have to cross at right angles and lie flat on each other.")
        return compatible

    def add_features(self):
        """Cuts the way in out of `cross_beam`, and the floor and the walls of `main_beam`.

        This method is called during `TimberModel.process_joinery()`, not when the joint is created.

        Raises
        ------
        BeamJoiningError
            If the joint can't be made with these beams and parameters.

        """
        assert self.main_beam and self.cross_beam
        self.check_elements_compatibility(self.elements, raise_error=True)
        floor, hook, outer = self._geometry()

        count = len(hook[1]) - 1  # one piece from side to side, or two which meet at the corners
        pieces = [((hook[0], hook[1][i : i + 2]), (outer[0], outer[1][i : i + 2]), " {}".format(i + 1) if count > 1 else "") for i in range(count)]
        cross_features = [self._way_in(hook, outer, "Way in" + number) for hook, outer, number in pieces]
        main_features = [self._floor(floor)]
        main_features += [self._wall(hook, True, "Hook wall" + number) for hook, _, number in pieces]
        main_features += [self._wall(outer, False, "Outer wall" + number) for _, outer, number in pieces]

        self.cross_beam.add_features(cross_features)
        self.main_beam.add_features(main_features)
        self.features = cross_features + main_features

    # ==========================================================================
    # Where everything is: X along cross_beam towards the line, Y across it, along main_beam, and Z up out of the face main_beam
    # comes in through. The origin is on that face, in the middle of the crossing.
    # ==========================================================================

    @property
    def _main_width(self):
        return self.main_beam.get_dimensions_relative_to_side(self.ref_side_index_a)[0]

    @property
    def _cross_width(self):
        return self.cross_beam.get_dimensions_relative_to_side(self.ref_side_index_b)[0]

    @property
    def _to_model(self):
        face = self.cross_beam.ref_sides[self.ref_side_index_b]
        crossing, _ = intersection_line_line(self.cross_beam.centerline, self.main_beam.centerline)
        xaxis = face.xaxis * (-1.0 if self.flip_axis else 1.0)
        return Transformation.from_frame(Frame(Plane.from_frame(face).closest_point(crossing), xaxis, face.normal.cross(xaxis)))

    def _fail(self, reason):
        raise BeamJoiningError(self.elements, self, debug_info=reason)

    def _geometry(self):
        """The floor, as a line in the middle of `cross_beam`, the wall at the hook and the outer wall.

        A wall is the X of the centre its arcs are about, on the same face as the line, and the points where it starts on the
        floor: at one side of `cross_beam`, at its corner if it has one, and at the other side.
        """
        half, axis = self._main_width / 2.0, self.rotation_radius
        bottom = self.main_beam.ref_sides[self.ref_side_index_a].point.transformed(self._to_model.inverse()).z
        bottom = max(bottom, -self.cross_beam.get_dimensions_relative_to_side(self.ref_side_index_b)[1])
        if bottom >= 0.0:
            self._fail("The beams don't overlap. Move them into each other, or try flip_lap_side.")
        slope, depth = math.tan(math.radians(self.floor_angle)), self.cut_plane_bias * -bottom
        floor = Line(Point(0.0, 0.0, -depth), Point(1.0, 0.0, slope - depth))
        if not (bottom <= -depth - half * abs(slope) and half * abs(slope) - depth < 0.0):
            self._fail("The floor comes out of the beams. Make floor_angle smaller, or cut_plane_bias closer to 0.5.")
        # the floor has to get further away from the line all the way, or the hook is in the way
        no_room = "There is no room to turn it out. Make it less deep, or rotation_radius larger."
        near = Point(half, 0.0, half * slope - depth)
        if axis - half <= max(0.0, near.z * slope):
            self._fail(no_room)

        hook = self._centre_and_radius(floor, axis, _distance(near, axis), 1.0)
        outer = self._centre_and_radius(floor, axis, axis + half, -1.0)
        width = self._cross_width
        walls = ([], [])
        for y, from_outer, from_hook in _long_sides(self._section_points):
            near, far = _on_floor(floor, hook[0], hook[1] + from_hook * width), _on_floor(floor, outer[0], outer[1] - from_outer * width)
            if near is None or far is None or near.x - far.x < self.MARGIN * width:
                self._fail("There is no wood left between the hook and the outer wall. Draw the long sides of the section less deep, or make rotation_radius larger.")
            if far.x >= outer[0]:
                self._fail(no_room)
            for wall, point in zip(walls, (near, far)):
                wall.append(Point(point.x, (y - 0.5) * width, point.z))
        return floor, (hook[0], walls[0]), (outer[0], walls[1])

    def _centre_and_radius(self, floor, axis, radius, side):
        """Where the centre of a wall's arcs lies, and their radius: beside the line by as much as the wall needs to meet the floor
        with the taper, and as far from the wall's upper end as from its lower one."""
        top, taper = axis - radius, math.sin(math.radians(self.taper_angle))
        centre = axis
        for _ in range(50):
            foot = _on_floor(floor, centre, centre - top)
            # the taper is an angle of the triangle between the wall's foot, the centre and the line
            if foot is None or foot.x >= centre or -foot.z / _distance(foot, axis) <= taper:
                break
            down = -foot.z / _distance(foot, axis)
            last, centre = centre, axis + side * radius * taper / (down - side * taper)
            if abs(centre - last) < 1e-9 * radius:
                return centre, centre - top
        self._fail("The walls meet before they reach the floor. Make taper_angle smaller.")

    # ==========================================================================
    # The cuts
    # ==========================================================================

    def _way_in(self, hook, outer, name):
        """What the section passes through on its way out of `cross_beam`, milled from the side of `cross_beam` it is closer to."""
        margin = self.MARGIN * self._cross_width
        turn = max(_turn_up(point, centre, margin) for centre, points in (hook, outer) for point in points)
        ends = list(zip(hook[1], outer[1]))
        if ends[0][0].y + ends[1][0].y > 0.0:
            ends.reverse()
        depth = abs(ends[0][0].y - ends[1][0].y)
        across = Vector(0.0, ends[0][0].y, 0.0).transformed(self._to_model)
        side = max(range(4), key=lambda index: self.cross_beam.ref_sides[index].normal.dot(across))

        if all(abs(start.x - end.x) < 1e-9 for start, end in zip(*ends)):  # the same all the way: exact arcs
            near, far = ends[0]
            near_arc, far_arc = _arc(near, hook[0], turn), _arc(far, outer[0], turn)
            curves = [Line(far, near), _curve(near_arc), Line(near_arc[-1][0], far_arc[-1][0]), _curve(far_arc[::-1])]
            curves = [curve.transformed(self._to_model) for curve in curves]
            return FreeContour.from_nurbs_curves_and_element(curves, self.cross_beam, depth=depth, interior=True, ref_side_index=side, name=name)

        steps = max(2, int(math.ceil(math.degrees(turn) / self.ARC_STEP)))
        step = turn / steps
        height = 2.0 * max(_turned(point, centre, turn).z for centre, points in (hook, outer) for point in points)
        outlines = []
        for near, far in ends:
            points = [_turned(near, hook[0], step * i) for i in range(steps + 1)]
            last = _turned(far, outer[0], turn)
            points += [Point(points[-1].x, near.y, height), Point(last.x, near.y, height), last]
            # around the outer arc, not inside it: the section has to pass
            points += [_turned(far, outer[0], step * (i + 0.5), 1.0 / math.cos(step / 2.0)) for i in reversed(range(steps))]
            outlines.append(Polyline(points + [far, near]).transformed(self._to_model))
        ref_side = self.cross_beam.ref_sides[side]
        to_side = Transformation.from_frame(ref_side).inverse()
        contour = DualContour(*[outline.transformed(to_side) for outline in outlines], rounded=True)
        tool_position = FreeContour.parse_tool_position(outlines[0], ref_side, True)
        return FreeContour(contour, counter_sink=True, tool_position=tool_position, ref_side_index=side, name=name)

    def _floor(self, floor):
        """Everything of `main_beam` below the floor, inside of `cross_beam`."""
        half_x, half_y = self._main_width / 2.0, self._cross_width / 2.0
        planes = [Plane(floor.start, Vector(-floor.vector.z, 0.0, 1.0))]
        planes += [Plane([0.0, y, 0.0], [0.0, y, 0.0]) for y in (-half_y, half_y)] + [Plane([x, 0.0, 0.0], [x, 0.0, 0.0]) for x in (-half_x, half_x)]
        bottom = Plane.from_frame(self.main_beam.ref_sides[self.ref_side_index_a])
        volume = polyhedron_from_box_planes(bottom, *[plane.transformed(self._to_model) for plane in planes])
        pocket = Pocket.from_volume_and_element(volume, self.main_beam, ref_side_index=self.ref_side_index_a)
        pocket.name = "Floor"
        return pocket

    def _wall(self, wall, is_hook, name):
        """A wall of `main_beam`, with everything behind it. The wall at the hook is milled from the side of `main_beam` which faces away
        from the floor, the outer wall from the one the floor is milled from."""
        centre, (start, end) = wall
        width = self._cross_width
        # past the sides, and past the corner into the other half: the two walls not equally far
        past_corner = self.OVERLAP * width * (1.0 if is_hook else 2.0)
        reach = [self.OVERLAP * width if abs(abs(point.y) - width / 2.0) < 1e-6 * width else past_corner for point in (start, end)]
        along = (end - start) * (1.0 / (end.y - start.y))
        start, end = start - along * reach[0], end + along * reach[1]
        rows = [self._wall_row(point, centre, is_hook) for point in (start, (start + end) * 0.5, end)]
        surface = _surface_through(rows).transformed(self._to_model)
        side = (self.ref_side_index_a + 2) % 4 if is_hook else self.ref_side_index_a
        return FreeSurface.from_surface_and_element(surface, self.main_beam, side, name=name)

    def _wall_row(self, foot, centre, is_hook):
        """The arc from the wall's foot on the floor up to the face, carried on past the wood it takes away: the one at the hook goes on
        down until it is nearly under its centre, the outer one bends outwards above the face."""
        lowest = math.atan2(centre - foot.x, -foot.z)
        margin = self.MARGIN * self._cross_width
        if is_hook:  # past the side of main_beam
            back = lowest - min(0.1 * lowest, 0.5 * math.asin((centre - self._main_width / 2.0) / _distance(foot, centre)))
        else:  # to cross the floor, not only touch it
            back = min(margin / _distance(foot, centre), 0.5 * lowest)
        low = _turned(foot, centre, -back)
        if is_hook:
            return _arc(low, centre, _turn_up(low, centre))
        # just before the arc is upright it leaves for a wide bend outwards, without a kink, and crosses the face on its way: the
        # geometry kernel loses a wall which ends on the face, or which has a kink
        start, (shoulder, weight), (top, _) = _arc(low, centre, _turn_up(low, centre) - self.LEAN)
        out = top.x + self._main_width / 2.0 + margin  # just past the side of main_beam
        bend_weight = 3.0 - 2.0 * weight
        bend = (top * 3.0 - shoulder * (2.0 * weight)) * (1.0 / bend_weight)
        return [start, (shoulder, weight), (bend, bend_weight), (bend - Vector(out, 0.0, 0.0), 1.0)]


def _long_sides(section):
    """How deep the two long sides of the section are, as ``(y, from the outer end, from the hook)`` at each Y with a corner. Y is
    from 0 to 1, the depths are in the same scale."""
    ys = [point[1] for point in section]
    low, size = min(ys), max(ys) - min(ys)
    if len(section) < 3 or size <= 0.0:
        raise ValueError("The section has to be a polygon with an area.")
    points = [(x / size, (y - low) / size) for x, y in section]
    edges = [sorted(edge, key=lambda point: point[1]) for edge in zip(points, points[1:] + points[:1])]

    def between(y, low_y, high_y):
        """Where the edges which run from below `low_y` to above `high_y` are at `y`."""
        return sorted(a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) for a, b in edges if a[1] <= low_y + 1e-9 and b[1] >= high_y - 1e-9 and b[1] - a[1] > 1e-9)

    levels = []
    for y in sorted(y for _, y in points):
        if not levels or y - levels[-1] > 1e-9:
            levels.append(y)
    sides = []
    for start, end in zip(levels, levels[1:]):
        for y in (start, end):
            crossed = between(y, start, end)
            if len(crossed) != 2:
                raise ValueError("Every line across the section, along its X, can cross it only once.")
            if not sides or max(abs(a - b) for a, b in zip(sides[-1], (y, *crossed))) > 1e-9:
                sides.append((y, *crossed))
    # corners where both sides go straight on are none
    for index in range(len(sides) - 2, 0, -1):
        (y0, *before), (y, *here), (y1, *after) = sides[index - 1 : index + 2]
        if all(abs((b - a) * (y1 - y) - (c - b) * (y - y0)) < 1e-9 for a, b, c in zip(before, here, after)):
            del sides[index]
    if len(sides) > 3 or len({y for y, _, _ in sides}) < len(sides):
        raise ValueError("Each long side can have one corner, both at the same place.")
    if min(right - left for _, left, right in (sides[0], sides[-1])) < 1e-6:
        raise ValueError("The section can't end in a point at the sides of cross_beam: main_beam would come apart there.")
    first, last = min(left for _, left, _ in sides), max(right for _, _, right in sides)
    return [(y, left - first, last - right) for y, left, right in sides]


def _distance(point, centre):
    return math.hypot(point.x - centre, point.z)


def _on_floor(floor, centre, radius):
    """The point of the floor on the circle about `centre`, on the side away from the hook, or None."""
    slope, depth = floor.vector.z, -floor.start.z
    square = 1.0 + slope**2
    middle = (centre + depth * slope) / square
    rest = middle**2 - (centre**2 + depth**2 - radius**2) / square
    if rest < 0.0:
        return None
    x = middle - math.sqrt(rest)
    return Point(x, 0.0, x * slope - depth)


def _turn_up(point, centre, height=0.0):
    """How far a point turns about `centre` until it is at `height`, in radians."""
    return math.atan2(-point.z, centre - point.x) + math.asin(min(1.0, height / _distance(point, centre)))


def _turned(point, centre, turn, reach=1.0):
    """The point turned up about `centre`, and `reach` times as far from it."""
    x, z = (point.x - centre) * reach, point.z * reach
    return Point(centre + x * math.cos(turn) + z * math.sin(turn), point.y, z * math.cos(turn) - x * math.sin(turn))


def _arc(point, centre, turn):
    """The control points of the arc of a point about `centre`, with their weights."""
    weight = math.cos(turn / 2.0)
    return [(point, 1.0), (_turned(point, centre, turn / 2.0, 1.0 / weight), weight), (_turned(point, centre, turn), 1.0)]


def _curve(arc):
    points, weights = zip(*arc)
    return NurbsCurve.from_parameters(points, weights, [0.0, 1.0], [3, 3], 2)


def _surface_through(rows):
    """The surface through three rows of control points and weights: at one side, in the middle and at the other side."""
    start, middle, end = [[(*(point * weight), weight) for point, weight in row] for row in rows]
    middle = [[2.0 * m - (a + b) / 2.0 for a, m, b in zip(*three)] for three in zip(start, middle, end)]
    columns = list(zip(start, middle, end))
    points = [[Point(x / weight, y / weight, z / weight) for x, y, z, weight in column] for column in columns]
    weights = [[weight for _, _, _, weight in column] for column in columns]
    knots, multiplicities = ([0.0, 1.0], [3, 3]) if len(points) == 3 else ([0.0, 1.0, 3.0], [3, 1, 3])
    return NurbsSurface.from_parameters(points, weights, knots, [0.0, 1.0], multiplicities, [3, 3], 2, 2)
