# Robot Joint Design

[中文](README.md) · [English](README.en.md)

[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab?logo=python&logoColor=white)](https://www.python.org/) [![License](https://img.shields.io/badge/License-AGPL--3.0--only-blue.svg)](LICENSE) [![Version](https://img.shields.io/badge/version-0.8.2-blue)](#version-history)

A Python design and analysis tool for robot joint actuators with a single-stage NGW spur planetary gearbox, a fixed ring, sun input and carrier output.

## Contents

- [Design capabilities](#design-capabilities)
- [Installation and use](#installation-and-use)
- [Related documentation](#related-documentation)
- [Engineering case studies and validation](#engineering-case-studies-and-validation)
- [Updates and plans](#updates-and-plans)
- [License](#license)

## Design capabilities

| Design task | Results |
| --- | --- |
| Size from requirements | Screen tooth counts, module, planet count and face width against ratio, duty loads and packaging limits. Export ranked candidates and reusable inputs. |
| Check gears and supports | Calculate load sharing, loaded tooth contact analysis (LTCA) for both meshes, transmission error, stiffness, contact pressure and tooth-root strength. Feed carrier, pin and bearing-seat compliance into misalignment and reaction calculations. |
| Check joint performance | Assess motor torque and speed, regenerative bus voltage, output accuracy, temperature and fatigue. Compare constraint margins and identify governing conditions for finite assembly scenarios. |
| Use bench data and export results | Fit stiffness from bidirectional torque–angle trials and check it against independent runs. Export reports, calculation data, figures, CAD dimensions and BOM parameters. |

> [!NOTE]
> The joint model assumes zero-shift spur gears, small deformation, linear elasticity and quasi-static loading. Product acceptance requires engineering checks and prototype tests for the specific assembly. [Engineering boundaries](docs/design_review.en.md)

## Installation and use

Python 3.10 or later is required. After cloning the repository, install from the project root.

```bash
python -m pip install -e .
```

**Check an existing design.** Run the 6:1 joint case based on the DFKI pendulum requirements. Open `report.md` and `summary.json` in `output/pendulum/`.

```bash
python -m robot_joint examples/dfki_pendulum_case.json --output output/pendulum
```

**Design from ratio, duty and packaging requirements.** Run the MN8014 sizing case. Check `candidates.csv`, `selection.json` and the selected design input, `selected_input.json`, in `output/mn8014_design/`.

```bash
robot-joint-design examples/mn8014_design_requirements.json --output output/mn8014_design
```

To generate performance plots for the pendulum case, install with `python -m pip install -e ".[plots]"` and append `--plots` to the pendulum command. See the [API and SI units](docs/api.en.md) for custom inputs and Python usage.

## Related documentation

| Purpose | Documentation |
| --- | --- |
| Getting started | [Documentation index](docs/index.en.md) · [Practical design workflow](docs/practical_workflow.en.md) · [API, data contract and SI units](docs/api.en.md) |
| Models and design criteria | [Models and equations](docs/model.en.md) · [Design criteria and scope](docs/design_review.en.md) · [Figures](docs/figures.en.md) |
| Worked designs | [DFKI pendulum redesign](docs/examples.en.md) · [MN8014 sizing](docs/requirements_design.en.md) · [Structural comparison](docs/mn8014_structure.en.md) · [Assembly and bearing seats](docs/mn8014_assembly.en.md) · [As-built inspection](docs/mn8014_as_built.en.md) |
| Engineering checks | [Gear contact](docs/contact_patterns.en.md) · [Planet pins and bearings](docs/planet_support.en.md) · [Regenerative DC bus](docs/dc_bus.en.md) · [Design margins and finite scenarios](docs/design_envelope.en.md) |
| Test data and benchmarks | [Torsion calibration](docs/torsion_calibration.en.md) · [Whole-trial verification](docs/torsion_trials.en.md) · [MASTA benchmark](docs/validation.en.md) · [COMPAct hardware benchmark](docs/compact_sspg.en.md) · [Public hardware case index](docs/reference_cases.md) |
| Maintenance and sources | [Full version history](docs/changelog.md#version-history) · [Roadmap](docs/roadmap.md#roadmap) · [License](LICENSE) · [Third-party sources and dependencies](THIRD_PARTY_NOTICES.md) |

## Engineering case studies and validation

| Module | [C01 DFKI pendulum redesign](#c01) | [C02 MN8014 design and inspection](#c02) | [C03 18/77 helical mesh (MASTA)](#c03) | [C04 COMPAct SSPG](#c04) |
| --- | :---: | :---: | :---: | :---: |
| Nominal geometry | ✅ | ✅ | ✅ | ✅ |
| Requirements-driven sizing | 🟡 | ✅ | — | — |
| Planet load sharing | ✅ | ✅ | — | ✅ |
| Loaded tooth contact (LTCA) | ✅ | ✅ | ✅ | ✅ |
| Gear strength | ✅ | 🟡 | ✅ | 🟡 |
| Supports and bearings | ✅ | ✅ | — | 🟡 |
| Structural compliance feedback | ✅ | ✅ | — | ✅ |
| Tolerance stack-up and dimensional inspection | 🟡 | ✅ | — | 🟡 |
| Motor and thermal calculations | ✅ | ✅ | — | 🟡 |
| Regenerative DC bus | ✅ | 🟡 | — | 🟡 |
| Fatigue damage | ✅ | 🟡 | — | 🟡 |
| Bench torsion and backlash replay | 🟡 | 🟡 | — | ✅ |
| Steady-state power replay | 🟡 | 🟡 | — | ✅ |

✅ A calculation, engineering check or bench data replay is documented. See each case for its criteria and outcomes. 🟡 The module is supported and needs additional inputs or reference data for this case. — Outside the case scope. ❌ The case requires a module beyond the solver's current capabilities.

<a name="c01"></a>
<a name="dfki-pendulum-based-redesign"></a>

### C01 DFKI pendulum redesign

The public bench dimensions give a moving mass of 0.676 kg and a pendulum length of 0.5 m. The simulated ±60° motion repeats every 1.8 s. The 20/40/100-tooth set uses three planets, a 0.5 mm module and a 5 mm effective face width. The 34 representative states reach 4.857 N·m peak output torque and drive the load sharing, contact, accuracy, motor and thermal calculations. [Requirements, layout and inputs](docs/examples.en.md)

| Check | Project result |
| --- | --- |
| Motion states and criteria | All 34 states converged and all 14 configured numerical checks passed. |
| Maximum load sharing factor and peak local pressure | 1.844 and 827.2 MPa. |

![Planetary gearbox layout for the 6:1 DFKI pendulum joint](examples/results/dfki_pendulum/en/01_design.png)

The pressure maps follow the peak local pressure seen by each point on the sun, planet and ring flanks across a tooth passage. Use them to locate hotspots before examining instantaneous contact bands at the governing conditions. [Pressure coordinates and conditions](docs/contact_patterns.en.md)

![DFKI tooth-passage peak pressures across both meshes](examples/results/contact_patterns/en/01_contact_overview.png)

| Check | Engineering comparison and results | Details |
| --- | --- | --- |
| Motor, thermal, fatigue and design trade-offs | Checks torque and speed, accuracy, periodic temperatures and damage under a supplied stress history. Compares candidates under the same duty. | [Motor and thermal results](docs/examples.en.md#6-motor-brake-and-periodic-temperature) · [Fatigue](docs/examples.en.md#7-fatigue-demonstrate-the-stress-to-damage-interface) · [Candidate comparison](docs/examples.en.md#8-compare-design-choices-under-the-same-duty) |
| Planet pins and bearings | Compares simply supported pin stress and deflection under the same loads, followed by planet-bearing static safety and basic life screens. | [Planet support case](docs/planet_support.en.md) |
| Pin-geometry feedback | Reducing all planet pins from 6 mm to 4 mm lowers minimum output stiffness from 23,413 to 17,644 N·m/rad, below this case's 20,000 N·m/rad limit. | [Pin-geometry comparison](examples/results/pin_stiffness_feedback/report.en.md) |
| Support compliance feedback | Moving the condensed stiffness reference from the output port to the bearing midpoint 12 mm away preserved output displacement, rotation and strain energy to floating-point precision across all 34 states. | [Results by state](benchmarks/results/case_coverage_supplement.json) |
| Regenerative DC bus | With a 36 V starting voltage and no external sink, 470 µF and 4700 µF yield peaks of 83.624 V and 43.194 V respectively. | [Capacitance and sink cases](docs/dc_bus.en.md#new-case-assumptions-and-results) |
| Integrated analysis | Adds planet pins, planet bearings and the DC bus to mesh and thermal checks. Peak local pressure is 827.188 MPa and maximum motor temperature is 28.94 °C. | [Integrated design report](examples/results/integrated_design/report.md) |
| Assembly changes and margins | A path-offset scenario raises the maximum load sharing factor to 2.775. The combined scenario drops minimum output stiffness to 11,146 N·m/rad. Both scenarios violate their respective design limits. | [Scenario checks and margins](examples/results/design_envelope/report.en.md) |

Sizing and inspection require motor and support envelopes, tolerances and as-built dimensions for the redesign. Bench comparisons require torsion, backlash and steady-state power records for that assembly.

<a name="c02"></a>
<a name="mn8014-from-requirements-to-assembly-inspection"></a>

### C02 MN8014 design and inspection

Sizing enumerates gearsets from ratio, duty and packaging requirements, then screens undercut, clearance between planets, gear bore wall thickness and the assembly envelope. Sizing selects a 16 mm face width. The carrier and bearing-seat layout supplies structural compliance for the next design check. [Candidate selection and engineering outputs](docs/requirements_design.en.md)

| Stage | Project result |
| --- | --- |
| Requirements and candidates | 7.2:1, peak torque of 18 N·m and a Ø112 × 73 mm envelope. Generated 288 candidates and fully evaluated seven. |
| Initial selection | 25/65/155 teeth, three planets, a 0.5 mm module and a 16 mm face width. |
| Refinement and inspection | Checked the axial stack for the 20 mm design. Synthetic records exercise pass, interference and remeasurement. The passing record completed the four duty segments. |
| Motor-side regeneration | The nominal 20 mm design returns a peak electrical power of 5.52 W during backdrive and 3.59 J over the four duty segments. [Results by duty segment](benchmarks/results/case_coverage_supplement.json) |

![MN8014 layout and margins from requirements-driven sizing](examples/results/mn8014_design/design_en.png)

Under the same duty and structural checks, peak contact pressure is 61.64 MPa at 16 mm and 56.29 MPa at 20 mm. The 20 mm design meets this stage's 60 MPa limit. The figure shows the layout, misalignment and pressure changes. [Structural comparison at both face widths](docs/mn8014_structure.en.md)

![MN8014 layouts, misalignment and pressure at two face widths](examples/results/mn8014_structure/comparison_en.png)

The 20 mm design proceeds to an axial tolerance and thermal check. Worst-case axial length is 72.549 mm and minimum motor-end clearance is 0.362 mm. Three synthetic inspection records test pass, fail and remeasure outcomes. The passing record reruns the four duty segments and yields 56.392 MPa peak contact pressure. [Assembly results](docs/mn8014_assembly.en.md) · [Inspection template and replay](docs/mn8014_as_built.en.md)

![MN8014 axial stack-up, bearing-seat compliance and peak pressure](examples/results/mn8014_assembly/assembly_en.png)

Bus voltage checks require supply limits, bus capacitance and energy absorption data. Gear strength and fatigue checks require material allowables, rating factors, hotspot stress history and S–N data. Torsion, backlash and steady-state power comparisons require prototype measurements.

<a name="c03"></a>
<a name="benchmark-results"></a>

### C03 18/77 helical mesh (MASTA)

| Metric | MASTA reference | Project result |
| --- | ---: | ---: |
| Mean normal transmission error / μm | 1.106704585 | 1.106704539 |
| Mean normal tangent stiffness / (N/μm) | 220.932698401 | 220.932698268 |
| Peak pressure on the tooth-passage display grid / MPa | 186.522329 | 186.524300 |

Compared against saved MASTA results. All 26 shared geometry and strength fields matched within their tolerances. The tooth-passage pressure mean absolute difference was 0.04064 MPa across 840 common valid grid points. [Case, errors and data inventory](docs/validation.en.md)

![Tooth-passage contact pressure and differences in the MASTA single-mesh benchmark](benchmarks/results/en/02_contact_pressure.png)

<details>
<summary>Reproduce the single-mesh benchmark</summary>

The pressure plot requires `.[plots]`.

```bash
python -m examples.run_benchmarks --output output/benchmarks
python -m examples.benchmark_contact --language en --output output/contact_benchmark
```

</details>

<a name="c04"></a>
<a name="public-hardware-cases"></a>
<a name="compact-sspg"></a>
<a name="bidirectional-torsion-calibration-and-whole-run-replay"></a>

### C04 COMPAct SSPG

| Check | Reference or condition | Project result |
| --- | --- | --- |
| Gearset and geometry | The CAD specifies 25/65/155 teeth, three planets, a 0.5 mm module and a 20° pressure angle. The planet STL is approximately 22.13 mm wide. | Matched the 7.2:1 ratio and 45.000 mm planet-pin pitch-circle diameter. |
| Load sharing and gear contact | 10 torque points matched to the bench | Computed nominal loaded contact with a maximum torque residual of 1.78×10⁻¹⁵ N·m and a maximum path residual of 1.63 nm. |
| Unloaded backlash | 6,492 samples from two encoders | Replayed 0.5906° on the output side and matched the source backlash column point by point. |
| Output torsional stiffness | Bench values of 251.2 / 276.6 N·m/rad for positive and negative loading | The nominal model gives 11,182.6 N·m/rad in both directions, substantially above the bench values. |
| Equivalent torsional compliance feedback | Fit at ±2, ±10 and ±20 N·m. Hold out ±5 and ±15 N·m from the same sweep. | Adding an equivalent spring of 207.8 N·m/rad in series reduces the angle RMSE across the four held-out points from 0.0623 to 0.0131 rad. [Held-out results](benchmarks/results/case_coverage_supplement.json) |
| Four torsion sweep branches | Positive and negative loading and unloading, fitted over 2–18 N·m | Positive loading / unloading stiffness was 166.2 / 489.5 N·m/rad. Negative stiffness was 187.4 / 460.8 N·m/rad. |
| Steady-state power | 90 conditions at 1–18 N·m and 10–50 r/min | Command-referenced power ratio was 51.2%–79.8%. Electrical-to-mechanical power ratio was 9.8%–48.4%. |
| Held-out power ratios | 40 held-out conditions | RMS error was 7.49 percentage points for a constant ratio and 5.02 points for interpolation between adjacent torques at the same speed. |

![COMPAct bench backlash, torsion comparison and steady-state power conditions](benchmarks/results/compact_sspg/benchmark_en.png)

![Four loading and unloading branches of the COMPAct torsion sweep](benchmarks/results/compact_torsion_trial/trial_en.png)

The bench comparison uses output-equivalent torque commands. The published data contain one torsion sweep. Checking the nominal model requires independent repeat runs and fixture compliance data. A separate synthetic benchmark exercises fixture correction and holdout checks. [Paper](https://arxiv.org/html/2510.07197v2) · [CAD and source data](benchmarks/reference/compact_sspg/source.json) · [Hardware replay and commands](docs/compact_sspg.en.md) · [Whole-trial verification](docs/torsion_trials.en.md) · [Calibration and synthetic verification](docs/torsion_calibration.en.md)

Support and inspection checks require bearing ratings, fit conditions, tolerances and as-built measurements. Gear strength and fatigue checks require printed-part allowables, rating factors, S–N data and service duty. Motor temperature and DC bus checks require loss, thermal and regenerative supply data.

<details>
<summary>Replay the COMPAct bench benchmark</summary>

```bash
python -m examples.compact_sspg_benchmark --fetch --source-dir output/compact_source --output output/compact_result
```

</details>

<details>
<summary>Reproduce the supplemental checks</summary>

```bash
python -m examples.check_case_coverage --output output/case_coverage_supplement.json
```

</details>

<a name="version-history"></a>
<a name="roadmap"></a>

## Updates and plans

| Status | Version or direction | Summary |
| --- | --- | --- |
| Update | **0.8.2** | Added as-built inspection for the 20 mm design, a measurement template and a four-segment replay. Synthetic records cover pass, interference and remeasurement. [Inspection and replay](docs/mn8014_as_built.en.md) |
| Update | **0.8.1** | Added axial tolerance and thermal stack-up, shared bearing-seat compliance and checks at governing dimensional corners. [Assembly and bearing seats](docs/mn8014_assembly.en.md) |
| Update | **0.8.0** | Added sizing from ratio, duty and packaging requirements. The MN8014 case covers two face widths, per-planet misalignment and refined contact checks. [Requirements-driven sizing](docs/requirements_design.en.md) · [Structural comparison](docs/mn8014_structure.en.md) |
| Update | **0.7.1** | Added raw trial mapping, bench boundary metadata, four loading/unloading branches and independent trial verification, with a replay of the public hardware trace. |
| Update | **0.7.0** | Added the 7.2:1 hardware benchmark, pinned data replay and bilingual figures. Bench residuals and held-out conditions guided structural compliance and efficiency development. |
| Update | **0.6.0** | Added bidirectional torsion calibration, held-out runs and same-load model comparison with editable CSV inputs and bilingual blue–red plots. |
| Update | **0.5.0** | Added signed margins, governing states/components and finite assembly/support scenario studies. Missing required checks block acceptance. Documented real-module inputs and workflow. |
| Update | **0.4.0** | Added an explicit pin geometry/material stiffness source, sharing and final mesh/pin/bearing checks, reproducible diameter comparisons and per-pin provenance. Preserved direct stiffness inputs. |
| Update | **0.3.3** | Unified contact-pressure colour scale and figure style. Added version badge, bilingual history and roadmap. |
| Update | **0.3.2** | Refined standalone documentation and focused public presentation on design capabilities and results. |
| Update | **0.3.1** | Completed tooth-passage and instantaneous contact maps and added a single-mesh pressure benchmark. |
| Update | **0.3.0** | Added planet-pin, planet-bearing and regenerative-bus checks to the integrated design workflow. |
| Update | **0.2.0** | Added design constraints, assessment coverage, strength benchmarks and bilingual publication-style figures. |
| Update | **0.1.2** | Corrected cross-platform floating-point tolerances for the DFKI replay and added regression checks. |
| Update | **0.1.1** | Added the DFKI pendulum-based design case and its figures, plus English README, model and API documentation. |
| Update | **0.1.0** | Established NGW transmission, support, motor, precision, fatigue, thermal and parameter-level engineering outputs. |
| Planned | Next stage | Collect independent torsion trials, calibrate structural compliance, efficiency and thermal models, and extend microgeometry, assembly and service checks. [Detailed roadmap](docs/roadmap.md#roadmap) |

[Full version history](docs/changelog.md#version-history)

## License

The project is released under **AGPL-3.0-only**. The third-party notices describe the sources and applicable licenses for dependencies and public benchmark data. [Full license text](LICENSE) · [Third-party sources and dependencies](THIRD_PARTY_NOTICES.md)
