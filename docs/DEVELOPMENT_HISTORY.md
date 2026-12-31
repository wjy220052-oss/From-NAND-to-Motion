# Development history

Taken from the Git log of the private development repository: 80 commits from 2026-12-07 to 2026-12-31. Dates, identifiers and texts are the original ones. 22 entries are left out: they deal with the backup of the borrowed board, with film material or with internal documents. Results mentioned in a line are those known on that day.

| Date | Private commit | Text |
|---|---|---|
| 2026-12-07 | `c6e1de7` | Phase 1: Hack CPU in Verilog, xsim regression, first EGo1 bitstreams |
| 2026-12-08 | `3a47191` | Re-verify user's VM Translator snapshot: 11/11 official P7/P8 tests on FPGA RTL |
| 2026-12-08 | `530a43b` | HARDWARE: identify board, OLED module, VGA/PS2/SRAM from photos |
| 2026-12-08 | `e6fff1d` | Jack toolchain on Windows: official JackCompiler + user's VM translator -> FPGA CPU |
| 2026-12-16 | `8a2598d` | Phase 2: robot link (spec, RTL, firmware core), virtual Romeo, closed-loop sims |
| 2026-12-16 | `cf6dbe9` | Phase 2 docs, eval build, final regression (9/9 suites pass) |
| 2026-12-16 | `c8a5429` | ESP32-C3 firmware builds with existing ESP-IDF v6.1 (Windows): 0 warnings with -Werror |
| 2026-12-16 | `be4bb25` | Review fixes: frozen-sample stop, overflow-safe compare, Jack on RTL, pause test, J5 pins |
| 2026-12-16 | `f177cba` | Phase 3 prep: hardware-stage programs + bitstreams, tools, review, presentation data |
| 2026-12-16 | `1ab4366` | Phase 3 prep final regression: 9/9 suites pass |
| 2026-12-17 | `e41b45c` | Final demo programs (asm + Jack Motion lib), continuous-motion limit + arm session, wiring docs |
| 2026-12-18 | `a36c724` | V1.1: Motion Language compiler (lexer, parser, AST, symbols, semantics, VM codegen), std library, examples, tests |
| 2026-12-18 | `fcca052` | V1.1: Motion robot programs (angle observe, turn, demo), closed-loop + RTL closed-loop Motion cases, Motion examples on RTL CPU |
| 2026-12-18 | `d109f1d` | V1.1: FPGA OLED console (I2C master, SSD1312 init, font, MMIO snoop), OLED test top, V1.1 top + build flow, OLED/system/trace simulations, CLI viewer |
| 2026-12-18 | `f914424` | V1.1: unified manual, Motion language spec, trace format, architecture + resources, wiring diagram, decisions D39-D49, V1.1 bitstreams (timing met, DRC 0), traces, regression 19/19 |
| 2026-12-18 | `2b5db37` | V1.1: regenerate execution traces with per-instruction UART event latching |
| 2026-12-19 | `f2f9963` | Final wiring guide: verified pin table, annotated photos, Romeo schematic, system diagram, electrical review, step-by-step bring-up order |
| 2026-12-19 | `3aab385` | Wiring guide: direct-connection plan without resistors (power-order based), diagrams updated |
| 2026-12-19 | `923e712` | V1.1: OLED proven on hardware and frozen (I2C V2), H02 BMI160 on hardware, regression 20/20 |
| 2026-12-20 | `b05de68` | H05 on hardware + wheel-sign correction (D56), H05 start-up RTL test, safety-stop plan, 8 bitstreams rebuilt |
| 2026-12-20 | `2a45c40` | Delivery plan: streamlined hardware sessions, one-command deploy/session tools, shot list, licence audit, asset freeze |
| 2026-12-20 | `e9f5765` | Experiment E-20261220-01 (H05b, user run): log audit - corrected signs on wire, no fault-stop recorded |
| 2026-12-24 | `408f42d` | Regression 2026-12-24: 23 suites pass |
| 2026-12-24 | `a169863` | Return the hardware main line to the proven top: v11_motion_floor_main; loader diagnostics; session.py verdict bug fixed |
| 2026-12-24 | `564ae79` | Board-level simulation of v11_motion_floor_main: both directions, wheel signs, STOP; telemetry mirror RTL 0 errors |
| 2026-12-25 | `8d7e755` | Fix start-up deadlock after a rejected calibration; new floor bitstream v11_motion_floor_main2 |
| 2026-12-25 | `c3cefb4` | Regression after the start-up fix: 15 affected suites and board-level simulation pass |
| 2026-12-25 | `bf72c69` | Affected regression for the new demos: 13 suites pass |
| 2026-12-25 | `ca33bf0` | Pre-write safety audit: backups verified independently; three ways to a false "returnable: True" closed |
| 2026-12-25 | `e3c86a1` | Stop method: brake instead of coast, rate prediction; standalone baseline of 15 turns recorded |
| 2026-12-25 | `67f3beb` | Regression for the new stop method: 12 suites pass; timing measurements kept |
| 2026-12-25 | `d937d4e` | Release record for v11_motion_floor_cal2 (offline checks, not run on the board), regression log |
| 2026-12-25 | `10b304b` | cal3: timed predictive stop, kick-off plus constant cruise duty, on-board correction of the stopping time |
| 2026-12-25 | `8e37888` | Release record for v11_motion_floor_cal3 (offline checks, not run on the board), regression log |
| 2026-12-25 | `935fdeb` | cal4: coarse turn plus fine correction from standstill, pulse probe, peephole step for programs above ROM32K |
| 2026-12-25 | `0958720` | Release record for v11_motion_floor_cal4 (offline checks, not run on the board) |
| 2026-12-26 | `0c5e1d2` | Romeo Vision v0.2: independent rotation measurement from overhead video |
| 2026-12-26 | `dcbeb5b` | Romeo Vision v0.2: boxes at the picture edge, box and manual points per turn, calibration error in the uncertainty |
| 2026-12-26 | `5c2b5d7` | Final demo plan: capability audit, N path as main demo and square as comparison (design only, waiting for confirmation) |
| 2026-12-26 | `3f0ee7d` | Final demo: N path, square, straight leg and 135 deg test in one program; Drive.go with heading hold; common call routine for large programs; two-wheel plant |
| 2026-12-26 | `0fdb4d2` | Romeo Vision: path of the rotation centre for whole runs; operation card for the final demo; board simulation of a straight leg |
| 2026-12-26 | `6aef578` | Release record for v11_motion_final_demo (offline checks, not run on the board), regression log, status |
| 2026-12-26 | `24955ef` | Board-level RTL simulation of the final demo: pass |
| 2026-12-26 | `d5bdb1d` | Final demo on the floor: 12 videos measured without manual clicks, report, charts, source time line (videos stay local) |
| 2026-12-26 | `9f0db4c` | final_demo2 (offline only): switches read at the authorisation, OFF COURSE names the wheel; wheel failure and moved switches in the simulation; second floor batch in the video analysis |
| 2026-12-26 | `7bbcd04` | Second floor batch measured (4 runs, one safety stop), combined charts and tables, wheel speeds per leg |
| 2026-12-26 | `33aaf2a` | Contest material: combined report, audit, article draft, film plan, animation, return checklist; final_demo2 bitstream (offline verified only, not written) |
| 2026-12-26 | `1fa0c4d` | Board-level RTL simulation of final_demo2: pass; regression record and audit completed |
| 2026-12-27 | `3f9e04c` | final_demo2: clear target heading, step count and learned values at the start (S4 does not clear the RAM); second run without power-off in the tests; third video batch in the analysis |
| 2026-12-27 | `477d9df` | Three more floor videos measured (2 OFF COURSE, 1 ESP32 limit), stale values after S4 found and repaired in final_demo2 (offline verified only), report, audit, article and film texts updated |
| 2026-12-27 | `f367c75` | Board-level RTL simulation of the rebuilt final_demo2: pass; regression record 2026-12-27 |
| 2026-12-31 | `c6ffa34` | Final film with the author's voice: recording cut into 25 scenes, captions follow the pauses, room tone, version without burnt-in captions |
| 2026-12-31 | `3156855` | Contest package: English article, report, diagrams, covers, BOM, public tree generator, final audit |
| 2026-12-31 | `1262886` | Second review of the contest package: wording, drawings, BOM, reproduction steps, offline preview |
| 2026-12-31 | `f2053f3` | Release preparation v1.1: reduced public scope, licences, release generator, video and form texts |
| 2026-12-31 | `9d278f5` | Release generator: fixed source state, repeatable output; link check and notes completed |
| 2026-12-31 | `5d88b03` | Release v1.1: author name, PDF path leak fixed, PDF contents scanned, statement on incomplete source, follow-up commits |
| 2026-12-31 | `8fabf3f` | Public addresses of repository and video |
