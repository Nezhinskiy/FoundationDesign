# FoundationDesign

[![PyPi](https://img.shields.io/pypi/v/FoundationDesign.svg)](https://pypi.org/project/FoundationDesign/)
![PyPI - License](https://img.shields.io/pypi/l/FoundationDesign)
[![Downloads](https://static.pepy.tech/badge/foundationdesign)](https://pepy.tech/project/foundationdesign)
[![Downloads](https://static.pepy.tech/badge/foundationdesign/month)](https://pepy.tech/project/foundationdesign)
![PyPI - Python Version](https://img.shields.io/pypi/pyversions/FoundationDesign)
[![build & test](https://github.com/kunle009/FoundationDesign/actions/workflows/build-and-test.yml/badge.svg?branch=main)](https://github.com/kunle009/FoundationDesign/actions/workflows/build-and-test.yml)
[![Documentation Status](https://readthedocs.org/projects/foundationdesign/badge/?version=latest)](https://foundationdesign.readthedocs.io/en/latest/?badge=latest)
[![Webapp](https://img.shields.io/website?url=https%3A%2F%2Ffoundationcalcs.com)](https://foundationcalcs.com)

The [FoundationCalcs](https://foundationcalcs.com) web app is available in beta, with [pad foundation](https://foundationcalcs.com/pad_foundation_calculator) and [combined footing](https://foundationcalcs.com/combined_pad_foundation_calculator) calculators.

---

FoundationDesign is an open-source Python package for analysing and designing
foundations using Eurocode 2. It currently supports pad and combined footing
foundations.

The package uses NumPy, Plotly, and IndeterminateBeam. See the
[documentation](https://foundationdesign.readthedocs.io/) and the notebooks in
the `examples` folder for worked examples.

Worked examples include [concentric pad foundations](https://colab.research.google.com/github/kunle009/FoundationDesign/blob/main/examples/Concentric_Footing_Example.ipynb), [eccentric pad foundations](https://colab.research.google.com/github/kunle009/FoundationDesign/blob/main/examples/Eccentric_Footing_Example.ipynb), and [combined footings](https://colab.research.google.com/github/kunle009/FoundationDesign/blob/main/examples/Combined_Footing_Mosley_bungey.ipynb). More examples are in the [documentation](https://foundationdesign.readthedocs.io/en/latest/examples.html).

## Supported foundations and features

The package supports concentric and eccentric pad foundations and combined
footings. Typical tasks include assigning foundation and column loads, checking
bearing pressure and required area, plotting force diagrams, and checking
reinforcement, transverse shear, punching shear, and sliding.

Pile caps and raft foundations are not yet implemented in the Python package.

## Units

Foundation and column dimensions and positions are in mm. Applied forces are in
kN, moments in kNm, soil bearing capacity in kN/m², unit weights in kN/m³, and
concrete and reinforcement strengths in N/mm². Foundation self-weight and soil
surcharge are returned as load intensities in kN/m².

## Installation

Install the package with:

```bash
python -m pip install Foundationdesign
```

FoundationDesign 0.1.3 requires Python 3.10 or newer. CI tests Python 3.10
through 3.15. Pip installs the package's runtime dependencies automatically.

## Creating a Pad Foundation

```python
from FoundationDesign import PadFoundation, padFoundationDesign

footing = PadFoundation(
    foundation_length=2500,
    foundation_width=2500,
    column_length=400,
    column_width=400,
    col_pos_xdir=1250,
    col_pos_ydir=1250,
    soil_bearing_capacity=200,  # kN/m²
)
footing.foundation_loads(foundation_thickness=650, soil_depth_abv_foundation=0)
footing.column_axial_loads(permanent_axial_load=800, imposed_axial_load=300)

design = padFoundationDesign(
    footing, fck=30, fyk=500, concrete_cover=40,
    bar_diameterX=16, bar_diameterY=16,
)
print(design.reinforcement_provision_flexure_X_dir())
print(design.punching_shear_column_face()["status"])
```

## Assigning Foundation Loads

Soil surcharge and concrete self-weight are calculated from the foundation
thickness and soil depth in mm. Soil and concrete unit weights are in kN/m³;
their defaults are 18 and 24 kN/m³ respectively.

    footing.foundation_loads(foundation_thickness=650, soil_depth_abv_foundation=0, soil_unit_weight=18, concrete_unit_weight=24)

## Assigning Column Loads

Axial loads, horizontal loads in x and y direction, moments in x and y direction
can all be added to the pad foundation for permanent,imposed and wind load cases.

    footing.column_axial_loads(permanent_axial_load=800, imposed_axial_load=300)

## Designing a pad foundation

The quick-start example above creates a `padFoundationDesign` object from the
`PadFoundation` analysis object. Design inputs include concrete strength
(`fck`, N/mm²), reinforcement yield strength (`fyk`, N/mm²), concrete cover
(mm), and assumed bar diameters (`bar_diameterX` and `bar_diameterY`, mm).

## Plotting Foundation forces

Plotting methods such as `plot_bending_moment_X()` show foundation actions
along the relevant axis. Plot methods display the figure by default; pass
`show_plot=False` to return the Plotly figure instead.

    design.plot_bending_moment_X()
    design.plot_shear_force_X()

This shows the bending moment with the design value at the column face.
![Image](https://github.com/kunle009/FoundationDesign/blob/main/assets/bending_moment1.png?raw=true)
The shear force plot shows the critical shear force at a distance of 1d from the column face.
![Image](https://github.com/kunle009/FoundationDesign/blob/main/assets/shear_force.jpg?raw=true)

## Pile cap bending analysis and flexural design

`PileCapAnalysis` takes the cap plan dimensions at construction. Configure pile
positions, cap depth, column geometry and actions, and surcharge through
separate methods. It analyses bending in both principal directions with
continuous beam models and includes factored concrete self-weight. Supported
pile counts are 2, 4, 5, 6, 7, 8, 9, and 10.
For a centered preset, `PileCapAnalysis.standard_layout()` generates the pile
coordinates and the minimum cap plan dimensions from pile count, pile diameter,
spacing ratio, and clear edge distance. The default spacing ratio is 2.5D; the
result still needs to be checked against the project's geotechnical and
construction requirements.

```python
from FoundationDesign import PileCapAnalysis, PileCapDesign

layout = PileCapAnalysis.standard_layout(
    pile_count=4, pile_diameter=400, spacing_ratio=3.0, edge_distance=150,
)
analysis = PileCapAnalysis(layout["foundation_length"], layout["foundation_width"])
analysis.set_pile_positions(layout["pile_positions"], pile_diameter=400, pile_embedment=100)
analysis.foundation_loads(foundation_thickness=900, concrete_unit_weight=25)
analysis.add_column_geometry(layout["foundation_length"] / 2,
                             layout["foundation_width"] / 2,
                             length=450, width=450)
analysis.column_axial_loads(permanent_axial_load=700, imposed_axial_load=200)
analysis.surcharge_loads(permanent_surcharge_load=5, imposed_surcharge_load=10)
analysis.pile_capacities(allowable_compression=1350, allowable_tension=250,
                         allowable_shear=100)
design = PileCapDesign(analysis, fck=30, fyk=500, concrete_cover=50,
                       bar_diameter_x=20, bar_diameter_y=20)
print(design.get_design_moment_X())
print(design.flexural_reinforcement_X())
```

`PileCapDesign` follows the pad foundation design API for design moments,
one-way shear, required reinforcement, reinforcement provision, and column
punching checks at the column face and at 1d and 2d. It also exposes elastic
rigid-cap pile axial demands, pile punching checks, and corner-pile shear
checks. Supply column footprint dimensions through `add_column_geometry`; supply the pile
diameter through `set_pile_positions` to run pile punching checks. Configure
optional pile capacities with `pile_capacities` to run pile utilization checks.

The beam bending model and rigid-cap pile reaction model are separate design
idealizations. Pile geotechnical capacities, tension resistance, anchorage,
detailing, and strut-and-tie verification still require project-specific
checks.

## Future Works

Planned work for the Python package includes:
- Raft, strip, and strap footing design.
- PDF report generation from the Python package.

## Contributing

The guidelines for contributing are specified [here](https://github.com/kunle009/FoundationDesign/blob/main/CONTRIBUTING.md).

## Support

The guidelines for support are specified [here](https://github.com/kunle009/FoundationDesign/blob/main/SUPPORT.md).

## License

[![PyPI - License](https://img.shields.io/pypi/l/FoundationDesign)](https://github.com/kunle009/FoundationDesign/blob/main/LICENSE)

Copyright (c) 2022, Kunle Yusuf
