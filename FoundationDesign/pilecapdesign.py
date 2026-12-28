"""Bending analysis and preliminary flexural design of pile caps.

Coordinates and dimensions are supplied in millimetres; forces are in kN.
The bending model treats each principal direction as a continuous beam on
vertical pile supports. Pile reactions use a rigid-cap elastic distribution.
Member checks are preliminary and do not replace geotechnical, strut-and-tie,
anchorage, or reinforcement detailing design.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from indeterminatebeam import Beam, PointLoad, PointTorque, Support, DistributedLoadV

from FoundationDesign.concretedesignfunc import (
    bending_reinforcement, minimum_steel,
    reinforcement_provision, shear_stress_check_1d,
)
from FoundationDesign.datavalidation import (
    assert_input_range, assert_nonnegative_finite_number, assert_number,
    assert_strictly_positive_number,
)


@dataclass(frozen=True)
class ColumnLoad:
    """Column centre, footprint (mm), and characteristic axial loads (kN).

    Horizontal forces are in kN and applied moments are in kNm. Load case
    components are stored separately as permanent, imposed, and wind values.
    """

    x: float
    y: float
    permanent: float = 0.0
    imposed: float = 0.0
    wind: float = 0.0
    length: float = 300.0
    width: float = 300.0
    permanent_horizontal_x: float = 0.0
    imposed_horizontal_x: float = 0.0
    wind_horizontal_x: float = 0.0
    permanent_horizontal_y: float = 0.0
    imposed_horizontal_y: float = 0.0
    wind_horizontal_y: float = 0.0
    permanent_moment_x: float = 0.0
    imposed_moment_x: float = 0.0
    wind_moment_x: float = 0.0
    permanent_moment_y: float = 0.0
    imposed_moment_y: float = 0.0
    wind_moment_y: float = 0.0


class PileCapAnalysis:
    """Analyse pile cap bending along its length and width using continuous beams.

    Create the cap with its plan dimensions, then configure it with
    ``set_pile_positions``, ``foundation_loads``, ``add_column_geometry``, and
    the separate load methods. ``surcharge_loads`` accepts permanent and
    imposed pressures in kN/m² and resolves them over cap area outside column
    footprints. Pile reaction positions are projected onto each beam axis;
    repeated projected positions are consolidated into one beam support.
    """

    uls_strength_factor_permanent = 1.35
    uls_strength_factor_imposed = 1.5
    uls_strength_factor_imposed_unfavourable = 0.0

    @classmethod
    def standard_layout(cls, pile_count: int, pile_diameter: float,
                        spacing_ratio: float = 2.5, edge_distance: float = 150):
        """Return a centered standard pile arrangement and the required cap plan.

        Parameters
        ----------
        pile_count : int
            Number of piles. Supported presets are 2, 4, 5, 6, 7, 8, 9, and 10.
        pile_diameter : float
            Circular pile diameter in mm.
        spacing_ratio : float, default 2.5
            Target minimum centre-to-centre distance divided by pile diameter.
            The ratio is a layout input; its suitability must be confirmed for
            the selected pile type, installation method, and governing standard.
        edge_distance : float, default 150
            Clear distance from the outer pile face to the cap edge, in mm.

        Returns
        -------
        dict
            ``pile_positions`` as lower-left-origin ``(x, y)`` coordinates in
            mm, the generated ``foundation_length`` and ``foundation_width``
            in mm, and the target ``pile_spacing`` and ``edge_distance`` in mm.

        Notes
        -----
        The 2-pile preset is a centered pair along x. Four piles form a square;
        five piles form four corner piles plus a central pile; six, eight, and
        ten piles form centered 2-row grids; seven piles form a regular
        six-pile ring plus a central pile; and nine piles form a 3-by-3 grid.
        For the five-pile preset, the square pitch is increased so the center
        to corner distance equals the requested target spacing. All generated
        points include the pile radius and clear edge distance in the cap plan.
        """
        if pile_count not in (2, 4, 5, 6, 7, 8, 9, 10):
            raise ValueError("Pile count must be one of 2, 4, 5, 6, 7, 8, 9, or 10.")
        assert_strictly_positive_number(pile_diameter, "pile_diameter")
        assert_strictly_positive_number(spacing_ratio, "spacing_ratio")
        assert_nonnegative_finite_number(edge_distance, "edge_distance")
        spacing = pile_diameter * spacing_ratio

        if pile_count == 2:
            local = [(-spacing / 2, 0), (spacing / 2, 0)]
        elif pile_count == 4:
            local = [(x * spacing / 2, y * spacing / 2)
                     for x, y in ((-1, -1), (1, -1), (-1, 1), (1, 1))]
        elif pile_count == 5:
            pitch = spacing * math.sqrt(2)
            local = [(0, 0)] + [(x * pitch / 2, y * pitch / 2)
                                for x, y in ((-1, -1), (1, -1), (-1, 1), (1, 1))]
        elif pile_count == 7:
            local = [(0, 0)] + [
                (spacing * math.cos(math.radians(60 * i)),
                 spacing * math.sin(math.radians(60 * i))) for i in range(6)
            ]
        else:
            rows, columns = {6: (2, 3), 8: (2, 4), 9: (3, 3), 10: (2, 5)}[pile_count]
            local = [((column - (columns - 1) / 2) * spacing,
                      (row - (rows - 1) / 2) * spacing)
                     for row in range(rows) for column in range(columns)]

        radius_plus_edge = pile_diameter / 2 + edge_distance
        length = max(x for x, _ in local) - min(x for x, _ in local) + 2 * radius_plus_edge
        width = max(y for _, y in local) - min(y for _, y in local) + 2 * radius_plus_edge
        positions = [(round(x - min(px for px, _ in local) + radius_plus_edge, 6),
                      round(y - min(py for _, py in local) + radius_plus_edge, 6))
                     for x, y in local]
        return {
            "pile_positions": positions,
            "foundation_length": round(length, 6),
            "foundation_width": round(width, 6),
            "pile_spacing": spacing,
            "edge_distance": edge_distance,
        }

    def __init__(self, foundation_length: float, foundation_width: float):
        """Create an empty pile cap model from its plan dimensions.

        Configure pile positions, cap depth, columns, actions, and surcharge
        with the corresponding methods after construction. Dimensions are in
        millimetres. This follows the input sequence used by ``PadFoundation``
        and keeps the constructor short for scripts and the FoundationCax UI.
        """
        assert_strictly_positive_number(foundation_length, "foundation_length")
        assert_strictly_positive_number(foundation_width, "foundation_width")
        self.foundation_length = foundation_length / 1000
        self.foundation_width = foundation_width / 1000
        self.pile_positions = ()
        self.columns = []
        self.foundation_thickness = 0.0
        self.concrete_unit_weight = 24.0
        self.consider_self_weight = True
        self.permanent_surcharge_pressure = 0.0
        self.imposed_surcharge_pressure = 0.0
        self.pile_diameter = 0.0
        self.pile_embedment = 0.0
        self.pile_allowable_compression = None
        self.pile_allowable_tension = None
        self.pile_allowable_shear = None
        self.beta = 0.0

    def area_of_foundation(self):
        """Return the cap plan area in m²."""
        return self.foundation_length * self.foundation_width

    def set_pile_positions(self, pile_positions: Sequence[Sequence[float]],
                           pile_diameter: float = 0, pile_embedment: float = 0):
        """Set pile centre coordinates and pile dimensions.

        Parameters
        ----------
        pile_positions : sequence of (x, y) pairs
            Pile centres in mm, measured from the lower-left cap corner.
            Supported pile counts are 2, 4, 5, 6, 7, 8, 9, and 10.
        pile_diameter, pile_embedment : float, default 0
            Pile diameter and embedment into the cap, in mm.

        Raises
        ------
        ValueError
            If the pile count is unsupported, or a pile centre or pile
            perimeter is outside the cap plan.
        """
        if len(pile_positions) not in (2, 4, 5, 6, 7, 8, 9, 10):
            raise ValueError("Pile count must be one of 2, 4, 5, 6, 7, 8, 9, or 10.")
        assert_nonnegative_finite_number(pile_diameter, "pile_diameter")
        assert_nonnegative_finite_number(pile_embedment, "pile_embedment")
        positions = tuple((self._number(p[0], "pile x") / 1000,
                           self._number(p[1], "pile y") / 1000) for p in pile_positions)
        for x, y in positions:
            if not (0 <= x <= self.foundation_length and 0 <= y <= self.foundation_width):
                raise ValueError("Each pile centre must lie within the pile cap plan.")
            radius = pile_diameter / 2000
            if radius and (x < radius or x > self.foundation_length - radius
                           or y < radius or y > self.foundation_width - radius):
                raise ValueError("Each pile perimeter must remain within the pile cap plan.")
        self._validate_axis("X", self.foundation_length, [p[0] for p in positions])
        self._validate_axis("Y", self.foundation_width, [p[1] for p in positions])
        self.pile_positions = positions
        self.pile_diameter = pile_diameter
        self.pile_embedment = pile_embedment

    def pile_capacities(self, allowable_compression=None, allowable_tension=None,
                        allowable_shear=None):
        """Set the allowable axial and horizontal capacities for each pile.

        Parameters
        ----------
        allowable_compression, allowable_tension, allowable_shear : float or None
            Pile resistance values in kN. Each value may be omitted as ``None``
            when that capacity check will not be run.

        Raises
        ------
        ValueError
            If a supplied capacity is not a finite positive number.

        Returns
        -------
        None
            The selected capacities are stored on this analysis object.
        """
        for label, value in (("allowable_compression", allowable_compression),
                             ("allowable_tension", allowable_tension),
                             ("allowable_shear", allowable_shear)):
            if value is not None:
                assert_strictly_positive_number(value, label)
        self.pile_allowable_compression = allowable_compression
        self.pile_allowable_tension = allowable_tension
        self.pile_allowable_shear = allowable_shear

    def foundation_loads(self, foundation_thickness: float = 0,
                         concrete_unit_weight: float = 24,
                         consider_self_weight: bool = True):
        """Set cap thickness and return the cap self-weight in kN.

        Parameters
        ----------
        foundation_thickness : float, default 0
            Overall concrete cap thickness in mm.
        concrete_unit_weight : float, default 24
            Concrete unit weight in kN/m³.
        consider_self_weight : bool, default True
            Include the concrete cap self-weight in analysis and pile reactions.

        Returns
        -------
        dict
            ``foundation_self_weight`` in kN and ``total_permanent_area_load``
            in kN, which also includes any permanent surcharge already entered.
        """
        assert_nonnegative_finite_number(foundation_thickness, "foundation_thickness")
        assert_nonnegative_finite_number(concrete_unit_weight, "concrete_unit_weight")
        self.foundation_thickness = foundation_thickness / 1000
        self.concrete_unit_weight = concrete_unit_weight
        self.consider_self_weight = bool(consider_self_weight)
        self_weight = (self.foundation_thickness * self.area_of_foundation()
                       * self.concrete_unit_weight if self.consider_self_weight else 0.0)
        return {"foundation_self_weight": round(self_weight, 3),
                "total_permanent_area_load": round(self_weight + self.permanent_surcharge_load(), 3)}

    def permanent_surcharge_load(self):
        """Return permanent surcharge resultant on the cap in kN."""
        return self.permanent_surcharge_pressure * self.loaded_surface_area()

    def imposed_surcharge_load(self):
        """Return imposed surcharge resultant on the cap in kN."""
        return self.imposed_surcharge_pressure * self.loaded_surface_area()

    def loaded_surface_area(self):
        """Return cap surface area outside column footprints, in m²."""
        column_area = sum(c.length * c.width for c in self.columns) / 1_000_000
        area = self.area_of_foundation() - column_area
        if area < -1e-9:
            raise ValueError("Column footprints cannot exceed the pile cap plan area.")
        return max(area, 0.0)

    def surcharge_loads(self, permanent_surcharge_load: float = 0,
                        imposed_surcharge_load: float = 0):
        """Set surcharge pressures and return their force resultants in kN.

        Parameters
        ----------
        permanent_surcharge_load, imposed_surcharge_load : float, default 0
            Permanent and imposed surface pressures in kN/m². The pressure is
            applied over cap plan area outside all column footprints.

        Returns
        -------
        dict
            ``loaded_surface_area`` in m², and permanent/imposed surcharge
            resultants in kN. These loads are modelled as distributed pressure
            in the directional beams and included in rigid-cap pile reactions.
        """
        assert_nonnegative_finite_number(permanent_surcharge_load, "permanent_surcharge_load")
        assert_nonnegative_finite_number(imposed_surcharge_load, "imposed_surcharge_load")
        self.permanent_surcharge_pressure = permanent_surcharge_load
        self.imposed_surcharge_pressure = imposed_surcharge_load
        return {"loaded_surface_area": round(self.loaded_surface_area(), 6),
                "permanent_surcharge_load": round(self.permanent_surcharge_load(), 3),
                "imposed_surcharge_load": round(self.imposed_surcharge_load(), 3)}

    def add_column_geometry(self, x: float, y: float, length: float = 300,
                            width: float = 300):
        """Add a column footprint to the cap and return its 1-based index.

        Coordinates and footprint dimensions are in mm, measured from the
        lower-left cap corner. Actions can be set afterwards with the
        ``column_*loads`` methods. The footprint must fit inside the cap.
        """
        for label, value in (("column x", x), ("column y", y),
                             ("column length", length), ("column width", width)):
            assert_nonnegative_finite_number(value, label)
        if length <= 0 or width <= 0:
            raise ValueError("Column length and width must be positive.")
        if (x < length / 2 or x > self.foundation_length * 1000 - length / 2
                or y < width / 2 or y > self.foundation_width * 1000 - width / 2):
            raise ValueError("Each column footprint must fit within the pile cap plan.")
        self.columns.append(ColumnLoad(x=x, y=y, length=length, width=width))
        return len(self.columns)

    def _update_column(self, column_index, **actions):
        """Replace one column's stored action values after validating its index."""
        if not isinstance(column_index, int) or not 1 <= column_index <= len(self.columns):
            raise ValueError("column_index must identify an existing column (starting at 1).")
        values = self.columns[column_index - 1].__dict__.copy()
        values.update(actions)
        self.columns[column_index - 1] = ColumnLoad(**values)

    def column_axial_loads(self, permanent_axial_load=0, imposed_axial_load=0,
                           wind_axial_load=0, column_index=1):
        """Set permanent, imposed, and wind axial loads on one column, in kN.

        Parameters
        ----------
        permanent_axial_load, imposed_axial_load, wind_axial_load : float
            Characteristic vertical actions in kN. Downward loads are positive;
            upward loads are negative.
        column_index : int, default 1
            1-based column index returned by ``add_column_geometry``.

        Returns
        -------
        None
            The loads are stored on the selected column for analysis.
        """
        for label, value in (("permanent axial load", permanent_axial_load),
                             ("imposed axial load", imposed_axial_load),
                             ("wind axial load", wind_axial_load)):
            assert_number(value, label)
        self._update_column(column_index, permanent=permanent_axial_load,
                            imposed=imposed_axial_load, wind=wind_axial_load)

    def column_horizontal_loads_xdir(self, permanent_horizontal_load_xdir=0,
                                     imposed_horizontal_load_xdir=0,
                                     wind_horizontal_load_xdir=0, column_index=1):
        """Set x-direction permanent, imposed, and wind column shears.

        Parameters
        ----------
        permanent_horizontal_load_xdir, imposed_horizontal_load_xdir, wind_horizontal_load_xdir : float
            Characteristic horizontal actions along global x, in kN.
        column_index : int, default 1
            1-based column index returned by ``add_column_geometry``.

        Returns
        -------
        None
            The loads are stored on the selected column for analysis.
        """
        values = (permanent_horizontal_load_xdir, imposed_horizontal_load_xdir,
                  wind_horizontal_load_xdir)
        for label, value in zip(("permanent horizontal x", "imposed horizontal x", "wind horizontal x"), values):
            assert_number(value, label)
        self._update_column(column_index, permanent_horizontal_x=values[0],
                            imposed_horizontal_x=values[1], wind_horizontal_x=values[2])

    def column_horizontal_loads_ydir(self, permanent_horizontal_load_ydir=0,
                                     imposed_horizontal_load_ydir=0,
                                     wind_horizontal_load_ydir=0, column_index=1):
        """Set y-direction permanent, imposed, and wind column shears.

        Parameters
        ----------
        permanent_horizontal_load_ydir, imposed_horizontal_load_ydir, wind_horizontal_load_ydir : float
            Characteristic horizontal actions along global y, in kN.
        column_index : int, default 1
            1-based column index returned by ``add_column_geometry``.

        Returns
        -------
        None
            The loads are stored on the selected column for analysis.
        """
        values = (permanent_horizontal_load_ydir, imposed_horizontal_load_ydir,
                  wind_horizontal_load_ydir)
        for label, value in zip(("permanent horizontal y", "imposed horizontal y", "wind horizontal y"), values):
            assert_number(value, label)
        self._update_column(column_index, permanent_horizontal_y=values[0],
                            imposed_horizontal_y=values[1], wind_horizontal_y=values[2])

    def column_moments_xdir(self, permanent_moment_xdir=0, imposed_moment_xdir=0,
                            wind_moments_xdir=0, column_index=1):
        """Set column moments about global x.

        Parameters
        ----------
        permanent_moment_xdir, imposed_moment_xdir, wind_moments_xdir : float
            Characteristic moments about global x, in kNm.
        column_index : int, default 1
            1-based column index returned by ``add_column_geometry``.

        Returns
        -------
        None
            The moments are stored on the selected column for analysis.
        """
        values = (permanent_moment_xdir, imposed_moment_xdir, wind_moments_xdir)
        for label, value in zip(("permanent moment x", "imposed moment x", "wind moment x"), values):
            assert_number(value, label)
        self._update_column(column_index, permanent_moment_x=values[0],
                            imposed_moment_x=values[1], wind_moment_x=values[2])

    def column_moments_ydir(self, permanent_moment_ydir=0, imposed_moment_ydir=0,
                            wind_moments_ydir=0, column_index=1):
        """Set column moments about global y.

        Parameters
        ----------
        permanent_moment_ydir, imposed_moment_ydir, wind_moments_ydir : float
            Characteristic moments about global y, in kNm.
        column_index : int, default 1
            1-based column index returned by ``add_column_geometry``.

        Returns
        -------
        None
            The moments are stored on the selected column for analysis.
        """
        values = (permanent_moment_ydir, imposed_moment_ydir, wind_moments_ydir)
        for label, value in zip(("permanent moment y", "imposed moment y", "wind moment y"), values):
            assert_number(value, label)
        self._update_column(column_index, permanent_moment_y=values[0],
                            imposed_moment_y=values[1], wind_moment_y=values[2])
        self._validate_axis("X", self.foundation_length, [p[0] for p in self.pile_positions])
        self._validate_axis("Y", self.foundation_width, [p[1] for p in self.pile_positions])

    @staticmethod
    def _number(value, label):
        """Validate one nonnegative finite dimension or coordinate in mm."""
        assert_nonnegative_finite_number(value, label)
        return value

    def _validate_analysis_setup(self):
        """Require pile coordinates and at least one column before analysis."""
        if not self.pile_positions:
            raise ValueError("Set pile positions before running pile cap analysis.")
        if not self.columns:
            raise ValueError("Add at least one column before running pile cap analysis.")

    @staticmethod
    def _validate_axis(axis, length, positions):
        """Check that at least one projected pile coordinate is within an axis span.

        Parameters are the axis label, beam span in metres, and projected pile
        coordinates in metres. Repeated projections are permitted because they
        represent piles at different transverse coordinates on one beam line.
        """
        unique = sorted(set(positions))
        if len(unique) < 1:
            raise ValueError(f"At least one pile coordinate is needed along {axis}.")
        if unique[0] < 0 or unique[-1] > length:
            raise ValueError(f"Pile positions along {axis} must lie within the pile cap.")

    def _uls(self, column):
        """Return the library ULS axial column load for one column, in kN."""
        return (self.uls_strength_factor_permanent * column.permanent
                + self.uls_strength_factor_imposed * column.imposed
                + self.uls_strength_factor_imposed * column.wind)

    def _uls_component(self, permanent, imposed, wind):
        """Apply the library ULS factors to one permanent/imposed/wind action set."""
        return (self.uls_strength_factor_permanent * permanent
                + self.uls_strength_factor_imposed * imposed
                + self.uls_strength_factor_imposed * wind)

    def surcharge_pressure_uls(self):
        """Return factored permanent and imposed surcharge pressure in kN/m²."""
        return (self.uls_strength_factor_permanent * self.permanent_surcharge_pressure
                + self.uls_strength_factor_imposed * self.imposed_surcharge_pressure)

    def self_weight_line_load_uls(self, axis):
        """Return factored concrete self-weight per metre of a directional strip.

        The transverse cap dimension converts thickness and unit weight to a
        line load. The result is in kN/m and is zero when self-weight is off.
        ``axis`` must be ``"X"`` or ``"Y"``.
        """
        if not self.consider_self_weight:
            return 0.0
        transverse_dimension = self.foundation_width if axis.upper() == "X" else self.foundation_length
        return (self.foundation_thickness * self.concrete_unit_weight * transverse_dimension
                * self.uls_strength_factor_permanent)

    def _beam(self, axis):
        """Build and analyse the continuous beam model for one cap direction.

        Piles become vertical supports at their projected coordinates; columns
        become factored point loads and point torques; concrete self-weight is
        a uniformly distributed load. Returns the analysed ``Beam`` object.
        ``axis`` must be ``"X"`` or ``"Y"``.
        """
        self._validate_analysis_setup()
        if axis.upper() == "X":
            length, supports = self.foundation_length, [p[0] for p in self.pile_positions]
            transverse_rows = len(set(p[1] for p in self.pile_positions))
            colpos = [(c.x / 1000, self._uls(c) / transverse_rows) for c in self.columns]
            transverse_dimension = self.foundation_width
            column_axis_geometry = [(c.x / 1000, c.length / 1000, c.width / 1000)
                                    for c in self.columns]
            moments = [(c.x / 1000, (self._uls_component(c.permanent_moment_y, c.imposed_moment_y, c.wind_moment_y)
                        + self.foundation_thickness * self._uls_component(c.permanent_horizontal_x, c.imposed_horizontal_x, c.wind_horizontal_x)) / transverse_rows)
                       for c in self.columns]
        elif axis.upper() == "Y":
            length, supports = self.foundation_width, [p[1] for p in self.pile_positions]
            transverse_rows = len(set(p[0] for p in self.pile_positions))
            colpos = [(c.y / 1000, self._uls(c) / transverse_rows) for c in self.columns]
            transverse_dimension = self.foundation_length
            column_axis_geometry = [(c.y / 1000, c.width / 1000, c.length / 1000)
                                    for c in self.columns]
            moments = [(c.y / 1000, (self._uls_component(c.permanent_moment_x, c.imposed_moment_x, c.wind_moment_x)
                        + self.foundation_thickness * self._uls_component(c.permanent_horizontal_y, c.imposed_horizontal_y, c.wind_horizontal_y)) / transverse_rows)
                       for c in self.columns]
        else:
            raise ValueError("axis must be 'X' or 'Y'.")
        beam = Beam(length)
        unique_supports = sorted(set(supports))
        # A single projected support occurs for a two-pile cap transverse to
        # the pile line. Restraining rotation gives a stable transverse strip.
        beam.add_supports(*(Support(position, (1, 1, 1) if len(unique_supports) == 1 else (1, 1, 0))
                            for position in unique_supports))
        # PointLoad defaults to a horizontal 0-degree force. Axial column
        # actions act vertically downward on the cap, matching -90 degrees.
        loads = [PointLoad(force * 1000, position, angle=-90)
                 for position, force in colpos if force]
        loads.extend(PointTorque(moment * 1000, position) for position, moment in moments if moment)
        intensity = self.self_weight_line_load_uls(axis) / transverse_rows
        if intensity:
            loads.append(DistributedLoadV(-intensity * 1000, span=(0, length)))
        surcharge_intensity = (self.surcharge_pressure_uls() * transverse_dimension
                               / transverse_rows)
        if surcharge_intensity:
            # Apply pressure over the cap, then remove the portions covered by
            # column footprints. This retains the actual distributed loading.
            loads.append(DistributedLoadV(-surcharge_intensity * 1000,
                                          span=(0, length)))
            for centre, axis_size, transverse_size in column_axis_geometry:
                loads.append(DistributedLoadV(
                    surcharge_intensity * transverse_size / transverse_dimension * 1000,
                    span=(centre - axis_size / 2, centre + axis_size / 2),
                ))
        if loads:
            beam.add_loads(*loads)
        beam.analyse()
        return beam

    def get_design_moment(self, axis: str):
        """Return absolute minimum and maximum bending moments in kNm.

        ``axis`` selects the x or y beam model. The two-value list is ordered
        as ``[abs(minimum moment), abs(maximum moment)]`` over the full span.
        """
        beam = self._beam(axis)
        return [round(abs(beam.get_bending_moment(return_min=True)) / 1000, 3),
                round(abs(beam.get_bending_moment(return_max=True)) / 1000, 3)]

    def get_design_moment_X(self):
        """Return the full-span x-direction moment extrema in kNm."""
        return self.get_design_moment("X")

    def get_design_moment_Y(self):
        """Return the full-span y-direction moment extrema in kNm."""
        return self.get_design_moment("Y")

    def get_design_shear_force(self, axis: str):
        """Return the absolute maximum beam shear for ``axis``, in kN."""
        return round(abs(self._beam(axis).get_shear_force(return_absmax=True)) / 1000, 3)

    def get_design_shear_force_X(self):
        """Return the absolute maximum x-direction beam shear in kN."""
        return self.get_design_shear_force("X")

    def get_design_shear_force_Y(self):
        """Return the absolute maximum y-direction beam shear in kN."""
        return self.get_design_shear_force("Y")

    def plot_bending_moment(self, axis: str, show_plot=True):
        """Plot the directional bending moment diagram and mark column faces.

        Parameters
        ----------
        axis : {"X", "Y"}
            Direction of the beam strip to plot.
        show_plot : bool, default True
            Display the Plotly figure when true; otherwise return it.

        Returns
        -------
        plotly.graph_objects.Figure or None
            Figure when ``show_plot`` is false, else ``None``.
        """
        beam = self._beam(axis)
        length = self.foundation_length if axis.upper() == "X" else self.foundation_width
        positions = []
        for column in self.columns:
            centre = (column.x if axis.upper() == "X" else column.y) / 1000
            size = (column.length if axis.upper() == "X" else column.width) / 1000
            positions.extend((max(0, centre - size / 2), min(length, centre + size / 2)))
        beam.add_query_points(*positions)
        fig = beam.plot_bending_moment(reverse_y=True)
        fig.layout.xaxis.title.text = f"Pile cap {axis.upper()} position (m)"
        fig.layout.title.text = f"Pile cap bending moment ({axis.upper()} direction)"
        if show_plot:
            fig.show()
        else:
            return fig

    def plot_shear_force(self, axis: str, show_plot=True):
        """Plot the directional shear diagram with column-region query points.

        ``axis`` is ``"X"`` or ``"Y"``. If ``show_plot`` is false, return the
        Plotly figure; otherwise display it and return ``None``.
        """
        beam = self._beam(axis)
        beam.add_query_points(*self._critical_shear_positions(axis))
        fig = beam.plot_shear_force()
        fig.layout.xaxis.title.text = f"Pile cap {axis.upper()} position (m)"
        fig.layout.title.text = f"Pile cap shear force ({axis.upper()} direction)"
        if show_plot:
            fig.show()
        else:
            return fig

    def _critical_shear_positions(self, axis):
        """Return clipped section coordinates one effective depth from column faces.

        The returned positions are in metres and are used to sample design
        shear on both sides of every column along ``axis``.
        """
        length = self.foundation_length if axis.upper() == "X" else self.foundation_width
        result = []
        for c in self.columns:
            centre = (c.x if axis.upper() == "X" else c.y) / 1000
            size = (c.length if axis.upper() == "X" else c.width) / 1000
            for x in (centre - size / 2 - self.foundation_thickness,
                      centre + size / 2 + self.foundation_thickness):
                result.append(min(max(x, 0), length))
        return sorted(set(result))

    def plot_pilecap_loading_X(self, show_plot=True):
        """Plot the x-direction pile cap beam loads; return a figure if hidden."""
        return self._plot_loading("X", show_plot)

    def plot_pilecap_loading_Y(self, show_plot=True):
        """Plot the y-direction pile cap beam loads; return a figure if hidden."""
        return self._plot_loading("Y", show_plot)

    def _plot_loading(self, axis, show_plot):
        """Create, label, and optionally display one directional load diagram."""
        fig = self._beam(axis).plot_beam_diagram()
        fig.layout.title.text = f"Pile cap loading ({axis} direction)"
        if show_plot:
            fig.show()
        else:
            return fig

    def plot_bending_moment_X(self, show_plot=True):
        """Plot the x-direction bending moment diagram, including column faces."""
        return self.plot_bending_moment("X", show_plot)

    def plot_bending_moment_Y(self, show_plot=True):
        """Plot the y-direction bending moment diagram, including column faces."""
        return self.plot_bending_moment("Y", show_plot)

    def plot_shear_force_X(self, show_plot=True):
        """Plot the x-direction shear diagram with design-section query points."""
        return self.plot_shear_force("X", show_plot)

    def plot_shear_force_Y(self, show_plot=True):
        """Plot the y-direction shear diagram with design-section query points."""
        return self.plot_shear_force("Y", show_plot)


class PileCapDesign(PileCapAnalysis):
    """Full pile cap member design API, following ``padFoundationDesign`` names."""

    def __init__(self, analysis: PileCapAnalysis, fck=25, fyk=460,
                 concrete_cover=30, bar_diameterX=16, bar_diameterY=16,
                 bar_diameter_x=None, bar_diameter_y=None):
        """Initialize the Eurocode 2 pile cap member design inputs.

        Parameters
        ----------
        analysis : PileCapAnalysis
            Validated geometry, pile coordinates, and applied actions.
        fck : float, default 25
            Characteristic concrete cylinder strength in N/mm². Accepted
            values are 16, 20, 25, 30, 32, 35, 37, 40, 45, and 55.
        fyk : float, default 460
            Characteristic reinforcement yield strength in N/mm².
        concrete_cover : float, default 30
            Nominal bottom reinforcement cover, in mm.
        bar_diameterX, bar_diameterY : float, default 16
            Assumed bar diameters for the x and y reinforcement layers, in mm.
            Accepted diameters are 8, 10, 12, 16, 20, 25, 32, and 40 mm.
            Lowercase aliases ``bar_diameter_x`` and ``bar_diameter_y`` are
            accepted for compatibility with the first pile cap API.

        Notes
        -----
        ``dx`` and ``dy`` are stored in metres. They account for cap thickness,
        pile embedment, cover, bar radius, and the crossing x-direction layer.
        """
        if not isinstance(analysis, PileCapAnalysis):
            raise TypeError("analysis must be a PileCapAnalysis instance.")
        analysis._validate_analysis_setup()
        self.__dict__ = analysis.__dict__.copy()
        self.PileCap = analysis
        self.fck, self.fyk = fck, fyk
        self.concrete_cover = concrete_cover
        if bar_diameter_x is not None:
            bar_diameterX = bar_diameter_x
        if bar_diameter_y is not None:
            bar_diameterY = bar_diameter_y
        self.bar_diameterX, self.bar_diameterY = bar_diameterX, bar_diameterY
        assert_input_range("Fck", fck, [16, 20, 25, 30, 32, 35, 37, 40, 45, 55])
        assert_strictly_positive_number(fyk, "fyk")
        assert_strictly_positive_number(concrete_cover, "concrete_cover")
        assert_input_range("bar_diameterX", bar_diameterX, [8, 10, 12, 16, 20, 25, 32, 40])
        assert_input_range("bar_diameterY", bar_diameterY, [8, 10, 12, 16, 20, 25, 32, 40])
        self.dx = (self.foundation_thickness * 1000 - self.pile_embedment
                   - concrete_cover - bar_diameterX / 2) / 1000
        self.dy = (self.foundation_thickness * 1000 - self.pile_embedment
                   - concrete_cover - bar_diameterY / 2 - bar_diameterX) / 1000
        if min(self.dx, self.dy) <= 0:
            raise ValueError("Cap thickness must exceed pile embedment, cover, and reinforcement depths.")

    def _column_face_positions(self, axis):
        """Return column face and centre coordinates along ``axis`` in metres.

        Including the column centre captures the peak sagging moment under a
        concentrated column load; face coordinates capture local extrema at
        the bearing footprint edges.
        """
        length = self.foundation_length if axis == "X" else self.foundation_width
        values = []
        for c in self.columns:
            centre = (c.x if axis == "X" else c.y) / 1000
            width = (c.length if axis == "X" else c.width) / 1000
            values.extend((max(0, centre - width / 2), centre,
                           min(length, centre + width / 2)))
        return sorted(set(values))

    def get_design_moment_X(self):
        """Return the largest absolute x-direction moment at any column face.

        Returns
        -------
        float
            Ultimate design moment in kNm, sampled at both faces of each
            column in the x-direction beam model.
        """
        beam = self._beam("X")
        return round(max(abs(x) for x in beam.get_bending_moment(*self._column_face_positions("X"))) / 1000, 3)

    def get_design_moment_Y(self):
        """Return the largest absolute y-direction moment at any column face.

        Returns
        -------
        float
            Ultimate design moment in kNm, sampled at both faces of each
            column in the y-direction beam model.
        """
        beam = self._beam("Y")
        return round(max(abs(x) for x in beam.get_bending_moment(*self._column_face_positions("Y"))) / 1000, 3)

    def _design_shear(self, axis):
        """Return peak absolute beam shear over the full directional span.

        The worked example locates shear sections relative to pile faces with
        a strut-and-tie/section method. This beam model does not implement that
        local calculation, so it reports the continuous-beam span maximum.
        """
        beam = self._beam(axis)
        return round(abs(beam.get_shear_force(return_absmax=True)) / 1000, 3)

    def get_design_shear_force_X(self):
        """Return x-direction design shear at the critical one-depth sections.

        Returns
        -------
        float
            Maximum absolute shear force in kN over all columns and both sides.
        """
        return self._design_shear("X")

    def get_design_shear_force_Y(self):
        """Return y-direction design shear at the critical one-depth sections.

        Returns
        -------
        float
            Maximum absolute shear force in kN over all columns and both sides.
        """
        return self._design_shear("Y")

    def _steel_data(self, axis):
        """Calculate flexural steel area and minimum steel for a 1 m strip.

        The design moment is resisted by a rectangular strip spanning the cap
        width transverse to ``axis``. Required area is the larger of the
        calculated flexural steel and EC2 minimum steel.
        """
        if axis == "X":
            moment, depth, width = self.get_design_moment_X(), self.dx, self.foundation_width * 1000
        else:
            moment, depth, width = self.get_design_moment_Y(), self.dy, self.foundation_length * 1000
        result = bending_reinforcement(moment, depth, self.fck, self.fyk, width)
        minimum = minimum_steel(self.fck, self.fyk, width, depth)
        required_total = max(result["area_of_steel"], minimum)
        return {"area_required_per_m": round(required_total / (width / 1000)),
                "area_required_total": required_total,
                "minimum_area": minimum, "compression_status": result["compression_status"]}

    def area_of_steel_reqd_X_dir(self):
        """Calculate x-direction bottom reinforcement required per metre.

        Returns
        -------
        dict
            ``area_required_per_m`` in mm²/m and ``compression_status`` from
            the bending resistance calculation. The required area includes
            the minimum reinforcement requirement.
        """
        return {k: v for k, v in self._steel_data("X").items() if k != "area_required_total" and k != "minimum_area"}

    def area_of_steel_reqd_Y_dir(self):
        """Calculate y-direction bottom reinforcement required per metre.

        Returns
        -------
        dict
            ``area_required_per_m`` in mm²/m and ``compression_status`` from
            the bending resistance calculation. The required area includes
            the minimum reinforcement requirement.
        """
        return {k: v for k, v in self._steel_data("Y").items() if k != "area_required_total" and k != "minimum_area"}

    def flexural_reinforcement_X(self):
        """Compatibility alias for :meth:`area_of_steel_reqd_X_dir`."""
        return self.area_of_steel_reqd_X_dir()

    def flexural_reinforcement_Y(self):
        """Compatibility alias for :meth:`area_of_steel_reqd_Y_dir`."""
        return self.area_of_steel_reqd_Y_dir()

    def __reinforcement_calculations_X_dir(self):
        """Choose x-direction bar size and spacing for the required steel area."""
        return reinforcement_provision(self.area_of_steel_reqd_X_dir()["area_required_per_m"], self.fyk)

    def __reinforcement_calculations_Y_dir(self):
        """Choose y-direction bar size and spacing for the required steel area."""
        return reinforcement_provision(self.area_of_steel_reqd_Y_dir()["area_required_per_m"], self.fyk)

    def _reinforcement_provision(self, axis, area_override=None):
        """Build the reinforcement provision dictionary for one direction.

        ``axis`` selects x or y bars. An optional ``area_override`` replaces
        the automatically calculated provided area in mm²/m in the returned
        summary; bar size and spacing remain the selected default provision.
        """
        bars = self.__reinforcement_calculations_X_dir() if axis == "X" else self.__reinforcement_calculations_Y_dir()
        provided = bars[3] if area_override is None else float(area_override)
        side = self.foundation_length if axis == "X" else self.foundation_width
        return {"steel_label": bars[0], "bar_diameter": bars[1], "bar_spacing": bars[2],
                "area_provided": provided,
                "status": f"Provide {bars[0]}{bars[1]} bars spaced at {bars[2]}mm c/c bottom. "
                          f"The area provided is {provided}mm²/m parallel to the {side}m side"}

    def reinforcement_provision_flexure_X_dir(self, area_of_steel_provided=None):
        """Return x-direction bar provision and its human-readable status.

        ``area_of_steel_provided`` optionally overrides the reported provided
        area in mm²/m. Returns a dictionary containing steel label, diameter,
        spacing in mm, area in mm²/m, and a bottom reinforcement status string.
        """
        return self._reinforcement_provision("X", area_of_steel_provided)

    def reinforcement_provision_flexure_Y_dir(self, area_of_steel_provided=None):
        """Return y-direction bar provision and its human-readable status.

        ``area_of_steel_provided`` optionally overrides the reported provided
        area in mm²/m. Returns a dictionary containing steel label, diameter,
        spacing in mm, area in mm²/m, and a bottom reinforcement status string.
        """
        return self._reinforcement_provision("Y", area_of_steel_provided)

    def _transverse_shear(self, axis):
        """Compare design shear with EC2 concrete shear resistance for an axis.

        Uses the selected direction's effective depth, strip width, and
        provided longitudinal reinforcement ratio. Returns resistance and
        demand in kN plus a PASS/FAIL status.
        """
        force = self.get_design_shear_force_X() if axis == "X" else self.get_design_shear_force_Y()
        d = self.dx if axis == "X" else self.dy
        width = self.foundation_width * 1000 if axis == "X" else self.foundation_length * 1000
        provided = self.__reinforcement_calculations_X_dir()[3] if axis == "X" else self.__reinforcement_calculations_Y_dir()[3]
        rho = min(provided / (width * d * 1000), 0.02)
        vrd = shear_stress_check_1d(d * 1000, rho, self.fck)
        resistance = round(vrd * width * d, 3)
        status = (f"The design shear resistance of {resistance}kN exceeds the design shear force of {force}kN - PASS!!!"
                  if resistance >= force else f"The design shear resistance of {resistance}kN is less than the design shear force of {force}kN - FAIL!!!, INCREASE DEPTH")
        return {"design_shear_resistance": resistance, "design_shear_force": force, "status": status}

    def tranverse_shear_check_Xdir(self):
        """Check x-direction one-way shear at sections one effective depth away.

        Returns a dictionary with ``design_shear_resistance`` and
        ``design_shear_force`` in kN and a PASS/FAIL ``status``. A failed check
        indicates that the assumed cap depth or reinforcement needs revision.
        """
        return self._transverse_shear("X")

    def tranverse_shear_check_Ydir(self):
        """Check y-direction one-way shear at sections one effective depth away.

        Returns a dictionary with ``design_shear_resistance`` and
        ``design_shear_force`` in kN and a PASS/FAIL ``status``. A failed check
        indicates that the assumed cap depth or reinforcement needs revision.
        """
        return self._transverse_shear("Y")

    def update_punching_shear_stress_factor(self, beta=0):
        """Set an optional EC2 punching shear stress factor override.

        Parameters
        ----------
        beta : float, default 0
            Accepted overrides are 1.15, 1.4, and 1.5. Any other value resets
            the stored factor to 0, which selects automatic interior, edge, or
            corner classification for the column position.

        Returns
        -------
        float
            The active factor, or 0 when automatic classification is enabled.
        """
        self.beta = beta if beta in (1.15, 1.4, 1.5) else 0
        return self.beta

    def __punching_shear(self):
        """Calculate maximum, basic, and 1d punching resistances in N/mm².

        The calculation uses mean effective depth, provided reinforcement
        ratios in both directions, the EC2 size factor, minimum resistance,
        and the maximum punching resistance. The returned list is ordered as
        ``[v_Rd,max, v_Rd,c, v_Rd,c,1d]``.
        """
        d = (self.dx + self.dy) / 2
        rho_x = min(self.__reinforcement_calculations_X_dir()[3] / (self.foundation_width * 1000 * self.dx * 1000), .02)
        rho_y = min(self.__reinforcement_calculations_Y_dir()[3] / (self.foundation_length * 1000 * self.dy * 1000), .02)
        rho = min(math.sqrt(rho_x * rho_y), .02)
        k = min(1 + math.sqrt(200 / (d * 1000)), 2)
        vmin = .035 * k ** 1.5 * math.sqrt(self.fck)
        vrdc = max(.12 * k * (100 * rho * self.fck) ** (1 / 3), vmin)
        vrdmax = .5 * .6 * (1 - self.fck / 250) * self.fck / 1.5
        return round(vrdmax, 3), round(vrdc, 3), round(min(vrdc * 2, vrdmax), 3)

    def _pile_reactions_uls(self):
        """Distribute factored vertical load to piles with a rigid-cap model.

        Axial loads, self-weight, column eccentricity, applied moments, and
        horizontal-load moments at cap depth contribute. Pile coordinates and
        group inertias are evaluated in mm. Returns signed pile compression
        reactions in kN in the same order as ``pile_positions``; negative
        values indicate tension.
        """
        self._validate_analysis_setup()
        count = len(self.pile_positions)
        cx = sum(p[0] * 1000 for p in self.pile_positions) / count
        cy = sum(p[1] * 1000 for p in self.pile_positions) / count
        ixx = sum((p[1] * 1000 - cy) ** 2 for p in self.pile_positions)
        iyy = sum((p[0] * 1000 - cx) ** 2 for p in self.pile_positions)
        total = sum(self._uls(c) for c in self.columns)
        mx = sum(self._uls(c) * (c.y - cy) for c in self.columns)
        my = sum(self._uls(c) * (c.x - cx) for c in self.columns)
        if self.consider_self_weight:
            self_weight = (self.foundation_thickness * self.area_of_foundation()
                           * self.concrete_unit_weight * self.uls_strength_factor_permanent)
            total += self_weight
            mx += self_weight * (self.foundation_width / 2 - cy / 1000) * 1000
            my += self_weight * (self.foundation_length / 2 - cx / 1000) * 1000
        surcharge_pressure = self.surcharge_pressure_uls()
        if surcharge_pressure:
            cap_area = self.area_of_foundation()
            column_areas = [(c.length * c.width / 1_000_000) for c in self.columns]
            total += surcharge_pressure * (cap_area - sum(column_areas))
            mx += surcharge_pressure * (
                cap_area * (self.foundation_width / 2 - cy / 1000)
                - sum(area * (c.y / 1000 - cy / 1000)
                      for c, area in zip(self.columns, column_areas))
            ) * 1000
            my += surcharge_pressure * (
                cap_area * (self.foundation_length / 2 - cx / 1000)
                - sum(area * (c.x / 1000 - cx / 1000)
                      for c, area in zip(self.columns, column_areas))
            ) * 1000
        for c in self.columns:
            mx += self._uls_component(c.permanent_moment_x, c.imposed_moment_x, c.wind_moment_x) * 1000
            my += self._uls_component(c.permanent_moment_y, c.imposed_moment_y, c.wind_moment_y) * 1000
            mx += self.foundation_thickness * self._uls_component(
                c.permanent_horizontal_y, c.imposed_horizontal_y, c.wind_horizontal_y
            ) * 1000
            my += self.foundation_thickness * self._uls_component(
                c.permanent_horizontal_x, c.imposed_horizontal_x, c.wind_horizontal_x
            ) * 1000
        tolerance = 1e-9
        if ixx <= tolerance and abs(mx) > tolerance:
            raise ValueError("The pile group has no y-direction spread to resist the applied x-axis moment.")
        if iyy <= tolerance and abs(my) > tolerance:
            raise ValueError("The pile group has no x-direction spread to resist the applied y-axis moment.")
        return [
            total / count
            + (0.0 if ixx <= tolerance else mx * (y * 1000 - cy) / ixx)
            + (0.0 if iyy <= tolerance else my * (x * 1000 - cx) / iyy)
            for x, y in self.pile_positions
        ]

    def _column_punching(self, depth_factor=0):
        """Evaluate the critical column punching stress for one control perimeter.

        The perimeter is located ``depth_factor * d`` from the column faces.
        Pile reactions enclosed by the perimeter are deducted from the local
        factored column load. Returns the maximum stress and corresponding
        resistance in N/mm² across all columns.
        """
        d = (self.dx + self.dy) / 2 * 1000
        vrdmax = self.__punching_shear()[0]
        results = []
        reactions = self._pile_reactions_uls()
        for col in self.columns:
            a, b = col.length / 2 + depth_factor * d, col.width / 2 + depth_factor * d
            inside = sum(r for (x, y), r in zip(self.pile_positions, reactions)
                         if abs(x - col.x) <= a and abs(y - col.y) <= b)
            load = self._uls(col) - inside
            perimeter = 2 * (col.length + col.width) + 4 * math.pi * depth_factor * d
            if depth_factor:
                perimeter = 2 * (col.length + col.width + 2 * depth_factor * d)
            stress = max(load * 1000 / (perimeter * d), 0)
            beta = self.beta
            if not beta:
                edge_x = min(col.x, self.foundation_length * 1000 - col.x) <= col.length / 2 + depth_factor * d
                edge_y = min(col.y, self.foundation_width * 1000 - col.y) <= col.width / 2 + depth_factor * d
                beta = 1.5 if edge_x and edge_y else (1.4 if edge_x or edge_y else 1.15)
            stress *= beta
            resistance = vrdmax if depth_factor == 0 else self.__punching_shear()[2]
            results.append((stress, resistance))
        stress, resistance = max(results, key=lambda x: x[0])
        return stress, resistance

    def punching_shear_column_face(self):
        """Check column punching at the column face against maximum resistance.

        Returns
        -------
        dict
            Design punching stress and maximum concrete resistance in N/mm²,
            together with a PASS/FAIL status message.
        """
        stress, resistance = self._column_punching(0)
        status = (f"The maximum punching shear resistance of {resistance}N/mm² exceeds the design punching shear stress of {round(stress, 3)}N/mm² - PASS!!!"
                  if stress <= resistance else f"The maximum punching shear resistance of {resistance}N/mm² is less than the design punching shear stress of {round(stress, 3)}N/mm² - FAIL!!!")
        return {"design_punching_shear_stress": stress, "maximum_punching_shear_resistance": resistance, "status": status}

    def punching_shear_check_1d(self):
        """Check column punching around the perimeter one effective depth out.

        Returns a dictionary containing ``ved_design`` and the applicable
        ``punching_shear_stress`` resistance, both in N/mm², plus a PASS/FAIL
        status. Enclosed pile reactions are deducted from the column demand.
        """
        stress, resistance = self._column_punching(1)
        return {"punching_shear_stress": round(resistance, 3), "ved_design": stress,
                "status": ("PASS - Punching shear resistance exceeds design stress" if stress <= resistance else "FAIL - Increase depth or reinforcement")}

    def punching_shear_check_2d(self):
        """Check column punching around the perimeter two effective depths out.

        Returns a dictionary containing ``ved_design`` and the applicable
        ``punching_shear_stress`` resistance, both in N/mm², plus a PASS/FAIL
        status. Enclosed pile reactions are deducted from the column demand.
        """
        stress, resistance = self._column_punching(2)
        return {"punching_shear_stress": round(resistance, 3), "ved_design": stress,
                "status": ("PASS - Punching shear resistance exceeds design stress" if stress <= resistance else "FAIL - Increase depth or reinforcement")}

    def pile_punching_shear_check(self, perimeter_distance=1.0):
        """Check pile punching at the pile face or an offset control perimeter.

        Parameters
        ----------
        perimeter_distance : float, default 1.0
            Distance from pile face as a multiple of mean effective depth.
            Use 0 for the pile face and 1 for the perimeter at 1d.

        Returns
        -------
        dict
            Maximum pile punching stress and resistance in N/mm², with a
            PASS/FAIL status. ``pile_diameter`` must have been supplied to the
            analysis object.
        """
        if self.pile_diameter <= 0:
            raise ValueError("pile_diameter is required for pile punching shear checks.")
        d = (self.dx + self.dy) / 2 * 1000
        u = math.pi * (self.pile_diameter + 2 * perimeter_distance * d)
        resistance = (self.__punching_shear()[0] if perimeter_distance == 0 else
                      min(self.__punching_shear()[1] * (2 / perimeter_distance), self.__punching_shear()[0]))
        stresses = [abs(r) * 1000 / (u * d) for r in self._pile_reactions_uls()]
        stress = max(stresses)
        return {"design_punching_shear_stress": stress, "punching_shear_resistance": resistance,
                "status": ("PASS - Pile punching shear resistance exceeds design stress" if stress <= resistance else "FAIL - Increase pile cap depth or reinforcement")}

    def pile_punching_shear_column_face(self):
        """Check pile punching at the pile perimeter at the concrete face."""
        return self.pile_punching_shear_check(0)

    def pile_punching_shear_check_1d(self):
        """Check pile punching at the perimeter one effective depth from the pile."""
        return self.pile_punching_shear_check(1)

    def pile_axial_loads_uls(self):
        """Return factored pile axial demands from the rigid-cap distribution.

        Returns
        -------
        list of float
            Signed pile forces in kN, ordered like ``pile_positions``. Positive
            values denote compression and negative values denote tension.
        """
        return [round(value, 3) for value in self._pile_reactions_uls()]

    def pile_axial_capacity_check(self):
        """Check each pile's compression or tension demand against its allowance.

        Returns
        -------
        list of dict
            One result per pile containing its index, absolute axial demand,
            applicable allowable capacity, utilization ratio, and PASS/FAIL
            status. Both allowable compression and tension capacities must be
            supplied to the analysis object.
        """
        if self.pile_allowable_compression is None or self.pile_allowable_tension is None:
            raise ValueError("Allowable pile compression and tension capacities are required for this check.")
        results = []
        for index, demand in enumerate(self._pile_reactions_uls(), start=1):
            allowable = self.pile_allowable_compression if demand >= 0 else self.pile_allowable_tension
            force = abs(demand)
            results.append({"pile_index": index, "design_axial_force": round(force, 3),
                            "allowable_capacity": allowable, "utilisation": round(force / allowable, 3),
                            "status": ("PASS - Allowable pile axial capacity exceeds design force"
                                       if force <= allowable else "FAIL - Pile axial capacity exceeded")})
        return results

    def pile_shear_capacity_check(self):
        """Compare equal-share factored pile shear with the allowable capacity.

        The resultant x/y horizontal load is divided equally between piles.
        Returns demand and allowance in kN per pile, utilization, and status.
        Requires ``pile_allowable_shear`` on the analysis object.
        """
        if self.pile_allowable_shear is None:
            raise ValueError("Allowable pile shear capacity is required for this check.")
        fx = sum(self._uls_component(c.permanent_horizontal_x, c.imposed_horizontal_x, c.wind_horizontal_x)
                 for c in self.columns)
        fy = sum(self._uls_component(c.permanent_horizontal_y, c.imposed_horizontal_y, c.wind_horizontal_y)
                 for c in self.columns)
        demand = math.hypot(fx, fy) / len(self.pile_positions)
        utilisation = demand / self.pile_allowable_shear
        return {"design_shear_force_per_pile": round(demand, 3),
                "allowable_shear_capacity": self.pile_allowable_shear,
                "utilisation": round(utilisation, 3),
                "status": ("PASS - Allowable pile shear capacity exceeds design force"
                           if utilisation <= 1 else "FAIL - Pile shear capacity exceeded")}

    def corner_pile_shear_check(self):
        """Check the diagonal one-way shear section through each pile location.

        Effective section width is based on the pile's distances to the two
        adjacent cap edges and the diagonal path around the pile. Returns one
        dictionary per pile with ULS axial demand in kN, concrete shear
        resistance in kN, and PASS/FAIL status. Requires pile diameter.
        """
        if self.pile_diameter <= 0:
            raise ValueError("pile_diameter is required for corner pile shear checks.")
        reactions = self._pile_reactions_uls()
        d = (self.dx + self.dy) * 500
        vrdc = self.__punching_shear()[1]
        results = []
        for (x, y), load in zip(self.pile_positions, reactions):
            x_mm, y_mm = x * 1000, y * 1000
            edge_x = min(x_mm, self.foundation_length * 1000 - x_mm)
            edge_y = min(y_mm, self.foundation_width * 1000 - y_mm)
            width = (edge_x + edge_y + (self.pile_diameter / 2 + d) / math.sin(math.pi / 4)) / math.sin(math.pi / 4)
            resistance = round(vrdc * width * d / 1000, 3)
            results.append({"pile_index": len(results) + 1, "design_shear_force": round(abs(load), 3),
                            "design_shear_resistance": resistance,
                            "status": ("PASS - Design shear resistance exceeds pile load" if abs(load) <= resistance
                                       else "FAIL - Increase depth or shear reinforcement")})
        return results

