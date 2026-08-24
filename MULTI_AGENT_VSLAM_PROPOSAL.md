# Distributed Multi-Agent Visual SLAM on RDK X5

**Working title:** SwarmVision, decentralised collaborative visual SLAM with shared semantic context

**Team:** Muhirwa Richard, Ngoga Alexis
**Platform:** 2 or 3 agents, each a D-Robotics RDK X5 (8× Cortex-A55 @ 1.5 GHz, 10 TOPS Bayes-e BPU, 8 GB LPDDR4, ROS 2 Humble / TROS)
**Predecessor:** [RDK-X5-Second-Stage-](https://github.com/MuhirwaRichard1/RDK-X5-Second-Stage-) (Tri-Cam NavBot)

---

## 1. Summary

Tri-Cam NavBot proved that a single RDK X5 can map and navigate an indoor space without wheel encoders. It did so by falling back on an RPLidar C1 for odometry after the visual pipeline could not hold real time. This proposal removes the lidar entirely and takes the system in the direction that failure pointed to: geometry runs classically on the CPU, and the BPU is reassigned from dense per-frame depth to sparse per-keyframe *context*.

Each agent runs stereo visual-inertial odometry on its own cores and publishes, at roughly 1 Hz, a compact context packet: a global place descriptor, a semantic object list, a floor label and a magnetic fingerprint. Agents exchange only these packets. When two agents recognise the same place, they negotiate a geometric verification, insert an inter-robot loop closure, and jointly optimise a shared pose graph. No central server, no raw image streaming, and a per-agent uplink budget under 100 kB/s.

**Three claims we intend to defend experimentally:**

1. A 10 TOPS edge SoC can run metric stereo VIO and collaborative SLAM concurrently, if and only if the perception workload is moved from frame rate to keyframe rate.
2. Four cameras beat two, not because of resolution but because of *angular coverage*. Two robots meeting head-on in a corridor share no visual overlap through forward cameras alone. Rear-facing coverage is what makes bidirectional inter-robot loop closure possible at all.
3. Non-visual context (UWB inter-agent range, barometric floor label, magnetic fingerprint) can cut place-recognition search space by an order of magnitude and suppress the perceptual-aliasing false positives that dominate failure in repetitive indoor buildings.

---

## 2. What changes from Stage 3, and why

| Stage 3 (Tri-Cam NavBot) | This proposal | Reason |
|---|---|---|
| RPLidar C1 icp_odometry as primary | Stereo VIO on CPU | No lidar by requirement; stereo gives metric scale without a range sensor |
| 3 USB cameras on one hub, sides at 320×240 YUYV | Stereo pair on 2× MIPI CSI, 2 aux cams on separate USB 3.0 root ports | Stage 3 saturated a single USB bus; CSI removes the stereo pair from USB entirely |
| Depth Anything V2 at 2.8 Hz as intended mapping primary | BPU runs place descriptors + YOLO11n at keyframe rate | Dense depth at 2.8 Hz cannot key odometry. Descriptors at 1 Hz are the right BPU workload |
| MPU6050 (I2C, consumer grade) | ICM-42688-P over SPI | MPU6050 bias instability and I2C jitter are the dominant error source in any VIO front-end |
| Single agent | 2 to 3 agents, decentralised | New objective |
| Kidnap recovery specified but not implemented | Relocalisation is a first-class deliverable with a measured success rate | Honest correction of a known gap in the Stage 3 documentation |

---

## 3. Sensor suite

### 3.1 Cameras (4 total)

**Layout:** front stereo pair at 0°, two auxiliary wide-angle cameras at approximately ±145° (rear quarters), each tilted down 10 to 15° so the floor plane enters the lower third of the frame.

This gives near-360° horizontal coverage with the stereo overlap concentrated where the robot is driving, and it is the specific geometry that makes head-on rendezvous detectable.

#### Front stereo pair (the odometry sensor)

Three non-negotiable properties: **global shutter**, **hardware-synchronised exposure**, and **rigid baseline**. Rolling shutter is the single most common cause of VIO divergence on wheeled robots, because every rotation skews the image and the skew is not modelled by a pinhole projection.

| | Path A (recommended) | Path B (de-risk fallback) |
|---|---|---|
| Sensor | 2× OV9281, 1280×800 **monochrome global shutter** | D-Robotics / DFRobot RDK X5 stereo module, 2× SC230AI |
| Example part | Arducam B0332 (USB UVC) or CSI equivalent | DFRobot SKU 2960 |
| Interface | 2× USB 3.0 (separate root ports) or 2× MIPI CSI | Dual 22-pin MIPI CSI, official |
| Baseline | 100 to 120 mm, custom rigid mount (printable, you already have `stl_files/`) | 70 mm, fixed |
| FOV | ~90 to 110° H with a 2.8 mm lens | 178° ultra-wide |
| Shutter | Global | Rolling |
| Risk | Driver and external-trigger support must be verified | Low, vendor supported with BPU stereo acceleration |

**Why monochrome:** a mono sensor has roughly 3× the effective photon efficiency of the same sensor behind a Bayer filter, and feature detectors discard colour anyway. In a dim corridor this is the difference between 300 tracked features and 40.

**Why 100 to 120 mm baseline:** depth uncertainty grows with the square of range and inversely with baseline. At 70 mm the stereo pair is usefully metric out to roughly 2.5 m; at 120 mm you get to roughly 4.5 m, which matters for corridor-scale mapping.

**Decision gate, week 1:** before purchase, confirm (a) the module exposes an external trigger or master/slave sync pin, and (b) a working driver exists for the X5 kernel. If either fails, take Path B and accept the fisheye model. Do not discover this in week 6.

If Path B is taken, the 178° lens must be calibrated with a **Kannala-Brandt or double-sphere model**, not pinhole plus radial. Standard OpenCV `calibrateCamera` will fail badly past about 120°, and the focal-length variance you hit during Stage 3 calibration will reappear worse.

#### Auxiliary cameras (the context sensors)

2× wide-angle USB, 120 to 160° FOV, 1 MP, rolling shutter acceptable. Your existing side cameras likely qualify. ELP or Arducam 1 MP 160° UVC modules are fine.

Run these at **MJPEG 640×480 at 5 fps**, one per dedicated USB 3.0 root port. They are never used for pose tracking, only for:
- place-recognition descriptors on keyframes,
- semantic object detection,
- rear obstacle awareness for the safety layer.

At 5 fps MJPEG the pair costs well under 5 MB/s, so the Stage 3 bus saturation cannot recur.

### 3.2 IMU: ICM-42688-P (replace the MPU6050)

The MPU6050 is the weakest link in any VIO stack built on it. It has no factory bias calibration, significant temperature-dependent bias drift, and on I2C you cannot reliably sustain jitter-free sampling above about 200 Hz.

**Primary choice: TDK InvenSense ICM-42688-P**, on **SPI**, sampled at 400 Hz.
- Gyro noise density around 0.0028 dps/√Hz, accel around 70 µg/√Hz, roughly an order of magnitude better in-run bias stability than the MPU6050.
- SPI at up to 24 MHz removes the I2C bus contention with the ToF sensors and magnetometer.
- Onboard FIFO with timestamping, so the ROS 2 node reads batched samples instead of polling.

**Stretch option if budget allows: Murata SCHA63T** (automotive, excellent bias stability, SPI) or **ADIS16470** (factory-calibrated, temperature-compensated, expensive). Neither is necessary to succeed; the ICM-42688-P is the value pick.

**Mandatory work item:** run `allan_variance_ros` over a 3-hour static log per unit and derive real noise and random-walk parameters. Publishing datasheet numbers into your VIO config is a common and costly shortcut. Also log the internal temperature channel and fit a bias-versus-temperature curve, since the X5 running two BPU workloads will warm the chassis by 15 to 20 °C over a mission.

### 3.3 Magnetometer: PNI RM3100

**Primary: PNI RM3100.** Magneto-inductive rather than Hall or AMR, which means:
- resolution around 15 nT, roughly 20 to 50× better than LIS3MDL or BMM150 class parts,
- no saturation-recovery or set/reset hysteresis behaviour,
- excellent temperature stability,
- SPI interface, keeps the I2C bus free.

**Budget alternative: MEMSIC MMC5983MA**, 0.4 mG resolution with an integrated set/reset degauss cycle that automatically cancels accumulated hard-iron offset. Good part, meaningfully cheaper, adequate if RM3100 sourcing into Kigali is slow.

**Mounting and honesty about indoor magnetics.** A magnetometer indoors is sitting inside a steel-reinforced concrete building next to two DC motors drawing switched current. Treat it accordingly:
- mount on a non-ferrous (nylon or PLA) mast, at least 150 mm above the motors and battery leads,
- twist all motor pairs and route them away from the mast,
- per-robot ellipsoid-fit calibration (hard-iron offset vector plus soft-iron 3×3 matrix), re-run whenever the chassis changes,
- feed a **current-compensation term**: log motor PWM duty against measured field during a bench sweep and subtract the fitted contribution.

Then use it **only as a gated yaw prior**, never as a hard constraint. The gate: accept a heading update only when the measured field magnitude and inclination angle both sit within a tolerance of the calibrated local values. Inside a doorframe or beside a lift shaft they will not, and the EKF should simply coast on gyro through that region.

**The interesting second use.** Indoor magnetic anomaly fields are spatially stable and highly distinctive, which is exactly what a place-recognition cue needs. We propose logging a magnetic fingerprint (3-axis field vector, disturbance-compensated) with every keyframe and shipping it inside the context packet as a cheap prefilter on visual loop-closure candidates. Twelve bytes that can reject a large fraction of perceptual-aliasing candidates before any descriptor comparison happens. This is a genuine contribution rather than a bolt-on.

### 3.4 Additional sensors

**a) PAA5100JE downward optical flow (strongly recommended).**
This is the highest-value addition on the list. A near-field optical flow sensor pointed at the floor, at a fixed known mounting height, yields body-frame translational velocity purely from perception. It directly fixes the two situations where stereo VIO degrades worst: standing still (where scale and bias are unobservable) and traversing a blank low-texture corridor. It honours your "no encoders, everything from perception" constraint while delivering most of what an encoder would.

Pair it with a small IR LED for dark floors. The PAA5100JE works from about 15 mm, which suits a ground robot better than the PMW3901 (which is tuned for drone altitudes).

**b) 3× VL53L5CX multizone ToF (front, front-left, front-right).**
Solid-state 8×8-zone ranging to about 4 m, I2C, no moving parts. This is not a lidar; it is a ranging array. Three roles:
- replaces the TF-Luna as the independent safety layer, with 64 zones instead of 1 (fixing the Stage 3 blind spot where a single-point ranger misses table legs and low obstacles),
- provides an absolute metric anchor to check stereo scale drift,
- detects blank walls, precisely the case where the visual front-end has no features and needs to know it is blind rather than guessing.

Keep the architectural principle from Stage 3 that made the safety story credible: the safety gate stays deliberately dumb and does not depend on the SLAM stack being correct.

**c) Qorvo DW3000 UWB (e.g. DWM3000EVB), one per agent.**
This is the piece that turns a multi-agent system from "two robots that might eventually recognise each other" into one that converges reliably. Two-way ranging gives inter-agent distance to roughly 10 cm at up to 40 m, through walls at reduced range. It provides:
- a **rendezvous trigger**: only exchange descriptor packets when agents are actually within plausible co-visibility range, cutting idle bandwidth to near zero,
- a **range factor** in the joint pose graph, which constrains the inter-agent relative transform before the first visual loop closure exists (classically the hardest part of collaborative SLAM initialisation),
- a **falsification test**: a visual loop closure claiming the agents are co-located while UWB reports 25 m apart gets rejected for free.

**d) Bosch BMP390 barometer.**
Roughly 0.5 Pa relative resolution, about 5 cm of altitude. Useless for absolute height, excellent for detecting that an agent changed floor. Attach a discrete floor label to every keyframe and forbid cross-floor loop closures. Stairwells and lift lobbies look nearly identical between floors, and this single cheap sensor eliminates that entire false-positive class.

### 3.5 Bill of materials (per agent, additions and changes)

| Item | Qty | Interface | Purpose | Priority |
|---|---|---|---|---|
| Global-shutter stereo pair (Path A or B) | 1 pair | CSI or USB 3.0 | Metric VIO | Critical |
| Wide-angle USB camera, 120 to 160° | 2 | USB 3.0, separate ports | Rear context, place recognition | Critical |
| ICM-42688-P IMU breakout | 1 | SPI0 | VIO inertial | Critical |
| PAA5100JE optical flow | 1 | SPI1 | Body velocity, scale aid | High |
| VL53L5CX ToF | 3 | I2C (XSHUT address remap) | Safety, scale anchor | High |
| PNI RM3100 magnetometer | 1 | SPI or I2C | Gated yaw prior, magnetic fingerprint | High |
| DWM3000EVB UWB | 1 | SPI | Inter-agent range, rendezvous | High |
| BMP390 barometer | 1 | I2C | Floor label | Medium |
| Printed stereo bar and sensor mast | 1 set | n/a | Rigid baseline, magnetometer standoff | Critical |

Reuse from Tri-Cam NavBot: chassis, L298N drive, power distribution, the `navbot_bringup` camera lanes, the operator console, the safety-gate pattern.

**Budget note.** Multi-agent means at least two complete platforms, and you currently have one. Mitigation: build agent 2 on a simpler chassis (it does not need to be identical, and heterogeneity actually strengthens the result), and in parallel develop against a **replay agent**, a recorded rosbag from agent 1 played back as a second ROS 2 participant on a second domain. That lets the entire C-SLAM layer be developed and debugged before the second robot physically exists.

---

## 4. System architecture

### 4.1 Per-agent stack

```
CSI stereo (20-30 Hz, GS, hw-synced)
  +  ICM-42688-P (400 Hz, SPI)          ──►  Stereo VIO front-end (CPU, 2-3 cores)
  +  PAA5100JE flow (100 Hz)                   OpenVINS (MSCKF) primary
                                               ──► /odom @ 20-30 Hz, metric
                                                        │
                                                        ▼
                                              Keyframe selector (~1 Hz)
                                                        │
                      ┌─────────────────────────────────┼──────────────────────┐
                      ▼                                 ▼                      ▼
              BPU lane (keyframe rate)         Local back-end            Context assembler
              - MixVPR/CosPlace descriptor     GTSAM iSAM2               - floor label (BMP390)
              - YOLO11n objects                local pose graph          - mag fingerprint (RM3100)
              - (optional) depth overlay                                 - UWB neighbour ranges
                      └─────────────────────────────────┴──────────────────────┘
                                                        │
                                                        ▼
                                        C-SLAM layer (Swarm-SLAM derived)
                                        descriptor exchange · candidate
                                        prioritisation · geometric verification
                                        · GNC robust pose graph optimisation
                                                        │
                                              rmw_zenoh over Wi-Fi 6 ad-hoc
                                                        │
                                                        ▼
                                              other agents / base station
```

Independent of all of the above, and deliberately so:

```
VL53L5CX ×3 ──► safety_gate ──► motor_controller (0.2 s dead-man)
```

### 4.2 Why this BPU allocation is the whole point

The Stage 2 plan asked the BPU for dense depth at frame rate and got 2.8 FPS. The arithmetic never worked. The fix is not a faster depth model, it is a different question.

| Workload | Rate | Input | Approx. cost | Fits? |
|---|---|---|---|---|
| Depth Anything ViT-S 518 | frame rate wanted | 518² | ION allocation failed | No |
| Depth Anything ViT-S 392 | 2.8 Hz achieved | 392² | ~350 ms | No, too slow to key odometry |
| **MixVPR / CosPlace descriptor** | **1 to 2 Hz** | 224² | ~15 to 25 ms | **Yes, with large margin** |
| **YOLO11n objects** | **2 to 5 Hz** | 640² | D-Robotics benchmark ~140 FPS single-thread for YOLOv8n 640 | **Yes** |
| SuperPoint-lite local features | 1 to 2 Hz | 240×320 | ~30 to 50 ms | Yes, optional upgrade over ORB |

Total BPU duty cycle lands near 10 to 15 percent instead of saturated. That headroom is what makes concurrent VIO possible, and it is a defensible engineering result in its own right.

**Carry forward the ION lesson.** Stage 3 failed to get a contiguous allocation from the stock 320 MB ION pool. Enlarge it in the bootargs during week 1 bring-up and verify contiguity under full load, not at idle.

### 4.3 Front-end selection

**Primary: OpenVINS.** Filter-based (MSCKF), which is markedly cheaper on CPU than sliding-window bundle adjustment, has first-class multi-camera and stereo-inertial support, mature online calibration of camera-IMU extrinsics and time offset, and a clean ROS 2 build.

**Fallbacks, in order:** VINS-Fusion (stereo-inertial, heavier), then `rtabmap_odom` stereo (already installed in your Stage 3 environment, lower accuracy but proven on this board).

Budget 2 to 3 of the 8 A55 cores for the front-end, 1 for the C-SLAM layer, 1 for drivers and the operator agent, leaving genuine headroom. Pin threads explicitly; the Cortex-A55 cluster will otherwise migrate the VIO thread and inject latency spikes into the IMU integration.

### 4.4 Collaborative back-end

Base it on **Swarm-SLAM** (MISTLab). It is the right starting point rather than a from-scratch build:
- ROS 2 native, decentralised with no master, explicitly designed for sparse communication,
- stereo and inertial sensing already supported,
- inter-robot loop closure prioritisation that reduces communication and speeds convergence,
- robust optimisation via Graduated Non-Convexity with a truncated least-squares loss,
- validated in a real three-robot experiment over an ad-hoc network.

**Our four modifications are the actual research contribution:**

1. **BPU-accelerated descriptor front-end.** Replace the CPU descriptor computation with a BPU-converted MixVPR or CosPlace model, freeing roughly a full core per agent.
2. **UWB range factors.** Add inter-agent range constraints to the pose graph so the relative transform is observable before the first visual loop closure, and use range as a rendezvous trigger to gate all descriptor traffic.
3. **Multi-modal candidate prefilter.** Prune loop-closure candidates by barometric floor label and magnetic fingerprint distance before any descriptor comparison. Hypothesis: an order-of-magnitude reduction in the candidate set and a measurable drop in false positives in repetitive corridors.
4. **Four-camera co-visibility.** Extend the descriptor exchange to all four views per keyframe (front-left, front-right, rear-left, rear-right) so head-on rendezvous produces a match. Two robots approaching each other share zero forward co-visibility; front-rear cross-matching is what closes that loop.

**Middleware.** Use `rmw_zenoh` for the inter-agent link. Default DDS discovery behaves poorly over lossy multi-hop Wi-Fi, which is exactly the network two mobile robots will have. Keep Cyclone or Fast DDS intra-robot. Configure the onboard Wi-Fi 6 radios in ad-hoc or mesh mode so agents can rendezvous without infrastructure.

---

## 5. The distributed context packet

The word "distributed" earns its place only if agents share understanding rather than data. Schema, per keyframe:

| Field | Type | Bytes |
|---|---|---|
| agent_id, keyframe_id, stamp | uint16, uint32, time | 16 |
| global descriptor ×4 views | 256-D, binarised to 256 bit | 128 |
| pose estimate + 6×6 covariance | float32 | 172 |
| floor label | uint8 | 1 |
| magnetic fingerprint | 3× float32 + validity flag | 13 |
| semantic objects (class, 3D centroid, extent, confidence) | ~12 objects × 20 B | 240 |
| UWB ranges to visible neighbours | 3× (id + float32 + var) | 30 |
| **Total** | | **~600 B** |

**Bandwidth budget:**

| Traffic | Rate | Throughput |
|---|---|---|
| Context broadcast | 1 Hz per agent | ~0.6 kB/s |
| Verification request (200 keypoints + ORB descriptors) | on candidate match only, bursty | ~7 kB per request |
| Pose graph edge sync | on optimisation | ~2 kB per rendezvous |
| **Sustained per agent** | | **under 10 kB/s** |
| *For contrast: raw stereo streaming* | *1280×800 mono ×2 @ 20 fps* | *~40 MB/s* |

That is a factor of roughly 4000. It is the difference between a system that works over ad-hoc Wi-Fi in a real building and one that only works in a paper.

---

## 6. Calibration plan

Stage 3 hit focal-length variance and high reprojection error, root-caused to insufficient board tilt and fronto-parallel captures. That lesson is expensive to relearn, so calibration is a scheduled deliverable, not a prerequisite someone rushes.

1. **Intrinsics**, per camera. 60 to 80 captures with deliberate tilt across all axes, board filling different image regions including corners. Target reprojection RMS under 0.3 px. Use Kannala-Brandt for anything past 120° FOV.
2. **Stereo extrinsics.** Verify baseline against a physical measurement of the printed bar; a 5 percent baseline error becomes a 5 percent map scale error, everywhere, permanently.
3. **Camera-IMU extrinsics and time offset:** Kalibr, with a proper excited motion sequence (all 6 DoF, not just yaw). Then let OpenVINS refine online.
4. **IMU noise:** `allan_variance_ros`, 3 hours static per unit, plus a temperature sweep.
5. **Magnetometer:** ellipsoid fit in figure-eight motion, then the motor-current compensation sweep.
6. **Optical flow height:** measure the mounting height precisely; the flow-to-velocity conversion scales linearly with it.
7. **Inter-agent UWB antenna delay:** two-point calibration at known separations.

Automate every one of these as a script under `scripts/` with a pass/fail threshold printed at the end. Recalibration will happen more often than anyone expects.

---

## 7. Evaluation

### Metrics

| Metric | Method | Target |
|---|---|---|
| Per-agent ATE | Against surveyed AprilTag ground control points on a closed loop | < 2 percent of trajectory length |
| Loop-closure return error | Drive a closed circuit, measure start-to-end gap | < 15 cm over a 50 m loop |
| Time to first inter-robot loop closure | From rendezvous entry | < 30 s |
| Inter-robot edge precision | Manual audit of accepted edges | > 95 percent |
| Merged map consistency | Compare shared-region occupancy against a surveyed floor plan | < 20 cm mean deviation |
| Sustained bandwidth per agent | `iftop` on the ad-hoc interface | < 10 kB/s |
| CPU and BPU utilisation | `htop`, `hrut_somstatus` | CPU < 70 percent, BPU < 40 percent |
| Relocalisation time after kidnap | Lift, move, replace | < 20 s, > 90 percent success |
| Thermal | SoC temperature over a 30 min mission | No throttling |

### Stress cases (run these, and report the failures)

- Low light, roughly 50 lux corridor
- Blank white wall, no texture, 10 m traverse
- Aggressive yaw, testing rolling-shutter versus global-shutter directly
- Head-on rendezvous, the case that justifies four cameras
- Cross-floor test, agents on different floors of the same stairwell
- Magnetic disturbance, driving past a steel door and a lift shaft
- Communication dropout, 30 s full radio blackout mid-mission

Stage 3's README described kidnap recovery as working when it had not been implemented. Whatever else this proposal achieves, the evaluation section should report what actually ran. A documented negative result on the blank-wall case is worth more than an unverified claim.

---

## 8. Schedule (14 weeks)

| Weeks | Milestone | Exit criteria |
|---|---|---|
| 1 | Hardware decision gate | Stereo sync and driver support confirmed; parts ordered; ION pool enlarged and verified |
| 2 to 3 | Sensor bring-up | All sensors publishing on correct buses; SPI IMU at 400 Hz with stable timestamps; safety layer on VL53L5CX |
| 4 | Calibration | All seven calibrations passing threshold, scripted and repeatable |
| 5 to 6 | Single-agent VIO | OpenVINS stereo-inertial running real time; ATE measured on a closed loop |
| 7 | BPU context lane | MixVPR and YOLO11n converted and running at keyframe rate; BPU duty cycle measured |
| 8 to 9 | C-SLAM single agent plus replay | Swarm-SLAM integrated; loop closures against a recorded second agent |
| 10 | Agent 2 hardware | Second platform built and calibrated |
| 11 to 12 | Live multi-agent | Two live agents, inter-robot loop closure, merged map |
| 13 | Modifications and stress tests | UWB factors, multi-modal prefilter, four-camera cross-matching; full stress matrix |
| 14 | Documentation and demo | Repo, video, results write-up |

**Critical path:** the week 1 camera decision. Everything downstream depends on it, and it is the only item that cannot be recovered from late.

---

## 9. Risks

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| Global-shutter module has no X5 driver | High | High | Path B fallback decided in week 1, not week 6 |
| ION contiguous allocation fails again | Medium | High | Enlarge pool during bring-up; keep BPU models small by design |
| VIO cannot hold real time on A55 | Medium | High | OpenVINS filter-based rather than optimisation-based; explicit core pinning; RTAB-Map stereo fallback |
| Second platform slips | Medium | Medium | Replay agent lets the entire C-SLAM layer be developed without it |
| Wi-Fi ad-hoc unreliable in the test building | Medium | Medium | Zenoh handles intermittency; UWB provides a range channel independent of Wi-Fi |
| Magnetometer useless indoors | High | Low | Already gated and treated as optional; the design does not depend on it |
| Scale drift in long corridors | Medium | Medium | Optical flow velocity plus ToF range anchor plus stereo baseline |

The magnetometer row is worth reading carefully. Indoors, a magnetometer is a low-quality sensor and the design must survive it contributing nothing. It is included because the fingerprint idea is cheap and potentially valuable, not because heading depends on it.

---

## 10. Work split (suggested, swap freely)

**Richard:** hardware integration and mounts, sensor drivers and bus arbitration, calibration pipeline, VIO front-end bring-up and tuning, BPU model conversion (you already have the `hb_mapper` PTQ workflow from Stage 3), safety layer.

**Alexis:** C-SLAM back-end integration and the four Swarm-SLAM modifications, network layer and Zenoh configuration, distributed pose graph optimisation, UWB ranging stack, evaluation tooling and ground-truth survey, results analysis.

**Shared:** architecture decisions and ADRs, the second platform build, stress testing, documentation.

Keep the ADR practice from `docs/architecture.md`. The Stage 3 ADR recording why VIO was abandoned is the most useful document in that repository, and this project will generate several more of the same kind.

---

## 11. Open questions to resolve before writing the final version

1. How many agents, 2 or 3? Three is meaningfully more interesting for a decentralised claim (it exercises the election and gossip logic that two agents do not), but it triples hardware cost.
2. Is there ground-truth infrastructure available at CMU Africa or TRL Space (motion capture, total station)? Without it, surveyed AprilTag control points are the fallback and should be planned for.
3. What is the target environment? A single-floor office, a multi-floor building, or a large open space? This changes the loop-closure difficulty substantially and determines whether the barometer earns its place.
4. Is this for a specific competition or grant, with a page limit and required section headings? If so, tell me the constraints and I will restructure to fit.
