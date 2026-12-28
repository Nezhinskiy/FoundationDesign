import unittest

from FoundationDesign import ColumnLoad, PileCapAnalysis, PileCapDesign


def configured_analysis(length, width, pile_positions, columns, **settings):
    """Build a pile cap through its separate public setup methods."""
    analysis = PileCapAnalysis(length, width)
    analysis.set_pile_positions(
        pile_positions,
        pile_diameter=settings.get("pile_diameter", 0),
        pile_embedment=settings.get("pile_embedment", 0),
    )
    analysis.foundation_loads(
        settings.get("foundation_thickness", 0),
        settings.get("concrete_unit_weight", 24),
        settings.get("consider_self_weight", True),
    )
    analysis.pile_capacities(
        settings.get("pile_allowable_compression"),
        settings.get("pile_allowable_tension"),
        settings.get("pile_allowable_shear"),
    )
    for column in columns:
        index = analysis.add_column_geometry(column.x, column.y, column.length, column.width)
        analysis.column_axial_loads(column.permanent, column.imposed, column.wind, index)
        analysis.column_horizontal_loads_xdir(
            column.permanent_horizontal_x, column.imposed_horizontal_x,
            column.wind_horizontal_x, index,
        )
        analysis.column_horizontal_loads_ydir(
            column.permanent_horizontal_y, column.imposed_horizontal_y,
            column.wind_horizontal_y, index,
        )
        analysis.column_moments_xdir(
            column.permanent_moment_x, column.imposed_moment_x,
            column.wind_moment_x, index,
        )
        analysis.column_moments_ydir(
            column.permanent_moment_y, column.imposed_moment_y,
            column.wind_moment_y, index,
        )
    if settings.get("permanent_surcharge_pressure", 0) or settings.get("imposed_surcharge_pressure", 0):
        analysis.surcharge_loads(
            settings.get("permanent_surcharge_pressure", 0),
            settings.get("imposed_surcharge_pressure", 0),
        )
    return analysis


class PileCapAnalysisTests(unittest.TestCase):
    def setUp(self):
        self.analysis = configured_analysis(
            3000, 1800,
            [(400, 400), (2600, 400), (400, 1400), (2600, 1400)],
            [ColumnLoad(1500, 900, permanent=700, imposed=200)],
            foundation_thickness=800,
        )

    def test_analysis_returns_finite_design_actions(self):
        for result in (self.analysis.get_design_moment_X(), self.analysis.get_design_moment_Y(),
                       self.analysis.get_design_shear_force_X(), self.analysis.get_design_shear_force_Y()):
            self.assertTrue(all(value >= 0 for value in (result if isinstance(result, list) else [result])))

    def test_supported_pile_counts_are_layout_driven(self):
        for count in (2, 4, 5, 6, 7, 8, 9, 10):
            positions = [(100 + 100 * i, 100 + 75 * i) for i in range(count)]
            model = configured_analysis(2000, 1500, positions,
                                        [ColumnLoad(1000, 750, permanent=100)])
            self.assertEqual(len(model.pile_positions), count)

    def test_standard_layouts_generate_centered_in_bounds_coordinates(self):
        for count in (2, 4, 5, 6, 7, 8, 9, 10):
            layout = PileCapAnalysis.standard_layout(count, 400, spacing_ratio=2.5)
            model = configured_analysis(
                layout["foundation_length"], layout["foundation_width"],
                layout["pile_positions"],
                [ColumnLoad(layout["foundation_length"] / 2,
                            layout["foundation_width"] / 2, permanent=100)],
                pile_diameter=400,
            )
            self.assertEqual(len(model.pile_positions), count)
            self.assertAlmostEqual(
                sum(x for x, _ in layout["pile_positions"]) / count,
                layout["foundation_length"] / 2,
            )
            self.assertAlmostEqual(
                sum(y for _, y in layout["pile_positions"]) / count,
                layout["foundation_width"] / 2,
            )
            for x, y in layout["pile_positions"]:
                self.assertGreaterEqual(x, 200 + layout["edge_distance"])
                self.assertGreaterEqual(y, 200 + layout["edge_distance"])
                self.assertLessEqual(x, layout["foundation_length"] - 200 - layout["edge_distance"])
                self.assertLessEqual(y, layout["foundation_width"] - 200 - layout["edge_distance"])

    def test_standard_layout_spacing_ratio_sets_minimum_pile_spacing(self):
        layout = PileCapAnalysis.standard_layout(5, 400, spacing_ratio=2.7)
        positions = layout["pile_positions"]
        distances = [
            ((positions[i][0] - positions[j][0]) ** 2
             + (positions[i][1] - positions[j][1]) ** 2) ** 0.5
            for i in range(len(positions)) for j in range(i + 1, len(positions))
        ]
        self.assertAlmostEqual(min(distances), 2.7 * 400, places=5)

    def test_rejects_bad_pile_count_and_outside_pile(self):
        with self.assertRaises(ValueError):
            PileCapAnalysis(2000, 1500).set_pile_positions(
                [(100, 100), (500, 300), (900, 600)])
        with self.assertRaises(ValueError):
            PileCapAnalysis(2000, 1500).set_pile_positions([(100, 100), (2100, 100)])
        with self.assertRaises(ValueError):
            PileCapAnalysis(2000, 1500).set_pile_positions(
                [(100, 400), (500, 400)], pile_diameter=400)

    def test_flexural_design_exposes_depth_and_steel(self):
        design = PileCapDesign(self.analysis, fck=30, fyk=500, concrete_cover=50,
                               bar_diameter_x=20, bar_diameter_y=20)
        result = design.flexural_reinforcement_X()
        self.assertGreater(result["area_required_per_m"], 0)
        self.assertIn("compression_status", result)
        self.assertGreater(design.get_design_shear_force_X(), 0)
        self.assertIn("status", design.tranverse_shear_check_Xdir())
        self.assertIn("status", design.punching_shear_column_face())
        self.assertIn("status", design.punching_shear_check_1d())
        self.assertIn("steel_label", design.reinforcement_provision_flexure_Y_dir())

    def test_pile_punching_requires_diameter(self):
        design = PileCapDesign(self.analysis)
        with self.assertRaises(ValueError):
            design.pile_punching_shear_column_face()

    def test_pile_checks_with_geometry(self):
        analysis = configured_analysis(
            3000, 1800,
            [(400, 400), (2600, 400), (400, 1400), (2600, 1400)],
            [ColumnLoad(1500, 900, permanent=700, imposed=200)],
            foundation_thickness=800, pile_diameter=400,
            pile_allowable_compression=1000, pile_allowable_tension=200,
            pile_allowable_shear=100,
        )
        design = PileCapDesign(analysis, fck=30, fyk=500)
        self.assertEqual(len(design.pile_axial_loads_uls()), 4)
        self.assertIn("status", design.pile_punching_shear_column_face())
        self.assertIn("status", design.pile_punching_shear_check_1d())
        self.assertEqual(len(design.corner_pile_shear_check()), 4)
        self.assertEqual(len(design.pile_axial_capacity_check()), 4)
        self.assertIn("status", design.pile_shear_capacity_check())

    def test_horizontal_and_moment_loads_enter_analysis(self):
        analysis = configured_analysis(
            3000, 1800,
            [(400, 400), (2600, 400), (400, 1400), (2600, 1400)],
            [ColumnLoad(1500, 900, permanent=500, permanent_horizontal_x=25,
                        permanent_moment_x=20)],
            foundation_thickness=800,
        )
        self.assertGreater(analysis.get_design_moment_X()[0], 0)
        self.assertNotEqual(analysis.pile_positions, ())

    def test_column_y_moment_and_x_horizontal_load_act_on_x_beam(self):
        piles = [(350, 350), (1550, 350), (350, 1550), (1550, 1550)]
        base = configured_analysis(
            1900, 1900,
            piles, [ColumnLoad(950, 950, permanent=600)],
            foundation_thickness=900,
        )
        loaded = configured_analysis(
            1900, 1900, piles,
            [ColumnLoad(950, 950, permanent=600, permanent_horizontal_x=250,
                        permanent_moment_y=23)],
            foundation_thickness=900,
        )
        self.assertNotAlmostEqual(base.get_design_moment_X()[1], loaded.get_design_moment_X()[1])
        self.assertAlmostEqual(base.get_design_moment_Y()[1], loaded.get_design_moment_Y()[1], places=3)
        reactions = PileCapDesign(loaded).pile_axial_loads_uls()
        self.assertAlmostEqual(reactions[0], reactions[2], places=3)
        self.assertAlmostEqual(reactions[1], reactions[3], places=3)

    def test_vertical_column_load_is_carried_by_pile_supports(self):
        analysis = configured_analysis(
            1900, 700, [(350, 350), (1550, 350)],
            [ColumnLoad(950, 350, permanent=904, imposed=465)],
            foundation_thickness=1000, concrete_unit_weight=25,
        )
        beam = analysis._beam("X")
        vertical_reaction = sum(beam.get_reaction(x, "y") for x in (0.35, 1.55))
        expected = (1.35 * 904 + 1.5 * 465 + 1.35 * 1.9 * 0.7 * 1.0 * 25) * 1000
        self.assertAlmostEqual(vertical_reaction, expected, places=5)
        self.assertGreater(analysis.get_design_shear_force_X(), 0)

    def test_surcharge_resolves_area_pressure_and_enters_analysis_as_distributed_load(self):
        analysis = configured_analysis(
            1900, 1900,
            [(350, 350), (1550, 350), (350, 1550), (1550, 1550)],
            [ColumnLoad(950, 950, permanent=600, length=450, width=450)],
            foundation_thickness=900, concrete_unit_weight=25,
            permanent_surcharge_pressure=5, imposed_surcharge_pressure=10,
        )
        surcharge = analysis.surcharge_loads(5, 10)
        area_loads = analysis.foundation_loads(900, 25)
        self.assertAlmostEqual(surcharge["loaded_surface_area"], 3.4075)
        self.assertAlmostEqual(surcharge["permanent_surcharge_load"], 17.037)
        self.assertAlmostEqual(surcharge["imposed_surcharge_load"], 34.075)
        self.assertAlmostEqual(area_loads["foundation_self_weight"], 81.225)
        self.assertAlmostEqual(area_loads["total_permanent_area_load"], 98.263)
        beam = analysis._beam("X")
        reaction = sum(beam.get_reaction(x, "y") for x in (0.35, 1.55)) / 1000
        expected = 1.35 * (600 + 81.225 + 17.0375) + 1.5 * 34.075
        self.assertAlmostEqual(2 * reaction, expected, places=5)

    def test_two_pile_line_allows_axial_reactions_without_unresisted_moment(self):
        analysis = configured_analysis(
            1900, 700, [(350, 350), (1550, 350)],
            [ColumnLoad(950, 350, permanent=904, imposed=465)],
            foundation_thickness=1000,
        )
        reactions = PileCapDesign(analysis).pile_axial_loads_uls()
        self.assertEqual(len(reactions), 2)
        self.assertAlmostEqual(reactions[0], reactions[1], places=3)


if __name__ == "__main__":
    unittest.main()
