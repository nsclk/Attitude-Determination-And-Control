## Summary

<!-- Describe what this PR changes, why it matters, and link any related issue (e.g., Closes #12). -->

## Contributor Track

- [ ] Track 1: Mission Scenario (`scenarios/*.json`) / Documentation
- [ ] Track 2: ADCS / Orbital GNC Algorithm or Physics Model (`src/`, `adcs/`, `advanced_adcs/`, `orbital_gnc/`, `live_physics.js`)
- [ ] Track 3: Embedded ANSI C99 / HIL (`embedded/`) or Three.js WebGL Cockpit (`visualization/web/`)
- [ ] Academic Manuscript / Slides (`docs/`)

## Verification Checklist

- [ ] `node scripts/ci_validate_scenarios.mjs` passes (if scenarios were added or edited)
- [ ] `node scripts/ci_test_physics.mjs` passes (6-DoF physics, propulsion, FDI, quaternion norm)
- [ ] `bash scripts/ci_test_c99_sil.sh` passes (`0-malloc` audit + native ANSI C99 SIL daemon test)
- [ ] `python3 scripts/ci_check_links.py` passes (all Markdown & media links valid)
- [ ] Preserves the **scalar-first passive quaternion** convention ($\mathbf{q} = [q_1, q_2, q_3, q_4]^T$) and baseline `n = 6` invariants
- [ ] (If MATLAB modified) `checkcode` reports `0` warnings on modified `.m` files and affected `main_*.m` verification passes
- [ ] (If LaTeX modified) `./docs/build_docs.sh` completes with `0` errors, `0` warnings, and `0` Overfull boxes

## Test Evidence / Screenshots

<!-- Paste verification metrics, console output, or WebGL/MATLAB screenshots if applicable. -->
