# Project 3 brief summary — implementing a logistics/process automation scenario

> Source: TeamSparta Notion page "Project (3) Brief" (team-access page). Read and summarized on 2026-11-28.
> If the original changes, the original wins. This document is a summary for quick team reference; some wording is carried over from the original.

## At a glance

- **What to build**: a physical robot system that picks an item from camera images and instructions, then **chains** location → travel → pick and place → placement check. Features shouldn't be shown in isolation; each step's result must feed the next action.
- **Common to all teams**: in a logistics mission a single robot can perform, **use a VLM to decide the work target** and apply **VLA-generated actions to at least one process step**, then verify.
- **Schedule**: 12/2 – 12/14, 9 days (8 hours a day). Final demo on day 9.
- **Submission**: merge the final code into the GitHub main branch (`project3/` for an existing repo), with project name + GitHub link + team Notion link. Evaluators must be able to open the videos, logs and bags.
- **Security**: keep passwords, API keys, access tokens and unnecessary personal data out of code, videos, logs and screenshots.

## 1. Workflow (one run)

Work instruction and video → ① item selection → ② localization → ③ travel → ④ approach · pick · place → ⑤ result check → record results

| Step | What the robot does | Hands off to the next step |
|---|---|---|
| ① Item selection | Picks the item to work on with a **VLM** that sees the video and instruction together | The selected item or a **reason for holding** |
| ② Localization | Gets direction and distance from the camera and converts them to **robot-frame coordinates** | Item position and **length unit** |
| ③ Travel | Travels to the work site on a **map** built from sensors. Safe stop at obstacles; resume on another route if a detour is possible | Whether it arrived |
| ④ Approach · pick · place | **At least one of the three goes to a VLA**. The rest may use existing control | Actions executed, actual item state |
| ⑤ Result check | Confirms placement at the target with a **new observation**, records the target-vs-actual position difference | Success · failure · unconfirmed + video · execution record |

## 2. Required scope and optional extensions

| Category | Content | Notes |
|---|---|---|
| Common · map draw | One of 7 layout candidates (6 teams + tutor) is drawn; all teams use the same physical space | After the draw, demos on your own team's map or widening aisles don't count |
| Required · team problem design | Target · quantity · start position · workbench · destination zone · success condition | |
| Required · item judgment | Target selection with a VLM, tested on **normal · ambiguous · absent** | Ambiguous · absent → **hold and block follow-up actions** |
| Required · localization · navigation | 3D position + robot-frame coordinates, goal navigation on a SLAM map + obstacle avoidance | Check item position error and map-vs-measured difference separately. **Distinguish stopping from detour · resume** |
| Required · action · manipulation | VLA for at least one of approach · pick · place, real execution after safety checks | Also measure overall placement error |
| Required · integration · verification | Full chain starting from one item, metric calculation · failure analysis · reproducible records | Failures, unconfirmed results and manual interventions also stay in the raw records |
| Optional extension | Change one condition — lighting · occlusion · obstacle layout · pick approach — and compare | Only after reproducing the base process; cannot replace required items |
| Not evaluated | Swarms · formations of multiple robots | |

## 3. Mission design rules

**Required spec items**: one-sentence mission, problem/source, initial state, work instruction, process order · the VLA's action and its allowed range, normal/ambiguous/absent judgment · success/failure/unconfirmed conditions, measurement method/tolerance, retry/intervention criteria, version/changes.

**Valid mission checklist** (if any answer is no, shrink the scope and get a tutor review):
1. Does one sentence contain the item, start position and destination zone?
2. Do VLM selection → 3D position → Nav travel → manipulation → placement check chain **within one run**?
3. Can normal · ambiguous · absent scenes be built with real items?
4. Can success be judged by a **measured value** such as mm?
5. Are item size and weight, arm reach and camera measuring distance within the assigned equipment?
6. Can the full process for 1 item be finished first, within the schedule?

**Missions to avoid**: goals whose success can't be measured ("tidy up neatly"), items the arm can't reach or larger than the gripper, tasks needing multiple robots, demos that show only one feature.

**Change history**: don't alter past runs in your favor after seeing evaluation results. When criteria change, record the new version and the runs it applies to, and redo affected tests. Don't start evaluation tests while team-defined values (positions · units · tolerances · model action range · retry conditions) are still unfilled.

## 4. Testing and record rules

| Test | Purpose | Counting |
|---|---|---|
| Practice | Tuning during development | Not in evaluation metrics; not converted to evaluation afterwards |
| Evaluation unit test | One feature: item selection · action refusal · obstacle avoidance · picking · map measurement, etc. | Per feature; not counted in full-process success rate |
| Evaluation full process | From selection to final check | **Every run started** is in the denominator (including aborts · failures · unconfirmed · interventions) |

- **Before a run**: practice/evaluation, unit/full, run ID · mission version · initial state · expected result. For VLM unit tests, assign the normal · ambiguous · absent type beforehand.
- **Judgment · action**: confirm the VLM selects in normal cases and holds · blocks in ambiguous · absent cases. For the VLA, record the **raw output · converted values · position reference · units · allowed range · whether the command was sent**.
- **During a run**: distinguish physical/simulation/offline and input source (live model/recorded output/test input). Distinguish automatic re-observation · retries from human intervention, with time and reason.
- **After a run**: verdict, measured values · units, video · log locations.
- **When dangerous**: stop immediately, record the step and cause. Restarting from the initial state after manual recovery is a **new run**.

### Metrics

- **VLM accuracy per type** = (evaluation VLM unit-test runs whose first judgment was correct) ÷ (evaluation VLM unit-test runs of that type). Correctly holding + blocking in ambiguous · absent cases counts as correct. Re-observations within the same run count once.
- **Full-process autonomous success rate** = (runs confirmed complete without intervention) ÷ (full-process evaluation runs designated in advance). Holds · unconfirmed · failures · manual interventions stay in the denominator and never in the numerator.
- Success within the allowed automatic retries counts as one success (grasp attempts are recorded as 2 entries under the same run ID). Exceeding the allowance or intervention is not an autonomous success.
- **Cycle time**: predefined start to end. **Throughput**: completions per hour of observation.
- Example: of 4 full-process runs, 2 autonomous completions, 1 unconfirmed, 1 completed with manual intervention → autonomous success rate 2/4.

## 5. Criteria per item and what doesn't count

| # | Item | Criteria | Doesn't count |
|---|---|---|---|
| ① | Map | The same map drawn from the 7 candidates | Using your own map after the draw, widening aisles |
| ② | Mission design | A situation among receiving · inspection · sorting · transfer · loading, with target · quantity · start · workbench · destination | Judging the whole as complete from a single arm/driving video |
| ③ | 3D vision | RGB-D · stereo · pose estimation from marker size, etc. | 2D boxes/IDs only, **recording pre-written coordinates as detected 3D positions** |
| ④ | VLM · VLA | VLM: select the one item in normal cases, hold + block for ambiguous (2+ candidates) · absent, live or recorded video both fine (inference in that run). VLA: **raw output from the current video and instruction → adapter conversion → frame · unit · range checks → real execution of valid candidates** | VLM tests by replaying saved output only (allowed only as reproduction evidence) |
| ⑤ | Pick-and-Place | The VLA's part goes through an adapter; the rest may use geometry · existing controllers | A person inserting the item into the gripper, fixing the placed position by hand |
| ⑥ | SLAM map | Built and saved by real driving, reused for Nav, measured vs. map values compared (same units) | Just loading a floor-plan image |
| ⑦ | Nav · obstacles | In a passable aisle: **stop → replan → collision-free detour → resume**. Safe waiting where no detour exists is recorded separately | Teleoperation, replaying velocity commands in time order, recording only a stop as detour success |
| ⑧ | Integration | Observations become the next step's goal; state transitions on arrival · grasp · placement check results | Splicing per-feature success videos together |
| ⑨ | Intervention · safety | After start, any human re-instruction · target designation · position adjustment = intervention (time · reason, excluded from autonomous success). The robot's automatic re-observation is autonomous | Hiding manual recovery, **counting simulation success as physical success** |
| ⑩ | Metrics · retries | Formulas above | Dropping failed runs from the denominator, widening tolerances after seeing results |
| ⑪ | Bag reproduction | Video · instruction · VLM/VLA raw output · TF · execution state in the same run. Another team member replays it and **recomputes** and compares selection · hold, conversion · refusal and completion verdicts | Replaying only the final success message. Using recorded 3D coordinates is "3D result replay"; only re-running the detector is "3D detection re-run" |
| ⑫ | Shared environment changes | Notify the tutor; internal team changes get a version and the runs they apply to | Treating verbal answers as shared rules |

## 6. Schedule (STEP)

| STEP | Day | Tasks | Results to check |
|---|---|---|---|
| 1 | 1–2 | Shared map draw, mission and minimal process design, success · failure · unconfirmed and error measurement method | Candidate floor plans, map version, one-sentence mission, spec v1 |
| 2 | 3–4 | Test VLM normal · ambiguous · absent, 3D position · conversion, travel · obstacles, arm pick · place **separately** | Expected vs. actual per feature, raw videos |
| 3 | 5 | Record VLA raw output · converted values, reject out-of-range candidates, execute valid candidates physically | Values before/after conversion, accept · reject reasons, whether sent |
| 4 | 6 | Full chain with one item | Continuous video under one run ID, step transition records |
| 5 | 7–8 | Full-process evaluation · metrics · improvements · retests | Raw measurements per run, formulas, failure causes |
| 6 | 8–9 | Bag reproduction by another team member, submission, final demo | Bags · replay commands · reproduction results, contributions.md |

## 7. Collaboration

- The implementer and reviewer of an Issue must be different people. Rotate roles; everyone both implements and reviews.
- File problems as Issues in this order: reproduction conditions → expected result → actual result → videos · logs → what to fix.
- Tutor questions: include the failing step, reproduction input, error, what you tried, suspected cause and how you'll check next.
- Individual contributions: record evidence of your own implementation, hands-on tests, code reviews and system explanations in the team Notion and `contributions.md`.

## 8. Deliverables

| Bundle | Contents |
|---|---|
| Mission · map | Candidate floor plans, shared map version · physical layout, spec and change history |
| Design · execution | Code · config, position reference, map · navigation config, process order, how to run · stop · reset |
| Tests · measurements | Input videos · instructions, model version · raw output · command conversion, refusal · execution results, measurements · videos · logs |
| Record reproduction | Bags, record info · topics · time settings · replay commands, another team member's recomputed results |
| Individual contributions | contributions.md (links to Issues · PRs · reviews · hands-on tests) |
