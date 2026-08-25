# AWS Compute Grant Proposal
## OpenCV AI Competition 2026, powered by AWS

---

## 1. Team name

**I3 Robotics**

---

## 2. Problem statement and intended real-world impact

### The problem

State-of-the-art SLAM systems achieve their accuracy by spending money on sensors. A production-grade mapping stack typically fuses 3D LiDAR, stereo depth, wheel encoders and a tactical-grade IMU, which puts the sensor bill of materials well above the cost of the robot chassis itself. That cost is tolerable for one robot. It does not survive multiplication.

The moment an operator wants a *fleet*, three things break at once:

1. **Sensor cost scales linearly with fleet size.** A LiDAR-first stack that is merely expensive on one robot becomes prohibitive across ten. This is the single largest barrier to multi-robot deployment in emerging markets, where the robot must compete on total cost of ownership against manual labour.

2. **Each robot maps alone.** In almost all deployed systems, every robot builds its own map from scratch. Robot B walking into a corridor that Robot A mapped two hours ago gains nothing from that work. The fleet has no shared memory, so mapping effort is duplicated N times.

3. **Naive map sharing is unsafe.** The obvious fix, streaming maps between robots, fails on two counts. Streaming video or dense point clouds saturates the Wi-Fi and cellular links available in real buildings. And accepting another robot's map data without verification is dangerous: in a building with repetitive architecture, two visually identical corridors will be matched as the same place, corrupting the shared map for every robot in the fleet. This is perceptual aliasing, and it is the dominant failure mode of appearance-based multi-agent SLAM.

Pure visual SLAM is the obvious answer to problem 1, since a camera costs a few dollars and an IMU costs less. It has not been adopted at scale precisely because of problems 2 and 3: monocular visual SLAM alone is fragile, and the mechanism that would make a fleet stronger than its individual robots is also the mechanism that lets one robot's mistake propagate to all of them.

### Our thesis

**The missing component is not a better sensor. It is a decision layer that judges whether a map update should be accepted.**

We propose a two-robot system in which each agent carries only cameras and an IMU, runs OpenCV 5 visual odometry on a low-cost edge board, and publishes compact keyframe descriptors, not video, to a shared cloud map. A cloud-side agent then evaluates every proposed merge using geometric evidence first, semantic evidence from a vision-language model second, and active re-observation third, escalating to a human operator when it cannot resolve the ambiguity on its own.

### Intended real-world impact

The direct beneficiary is any organisation that wants multiple autonomous robots indoors but cannot justify a LiDAR-per-robot budget. Concretely, this design targets a per-robot sensing cost roughly an order of magnitude below a LiDAR-equipped equivalent, while making each additional robot *increase* the fleet's map quality rather than merely add to it.

Beyond cost, the shared-map architecture changes what a small fleet can do. A robot entering an unfamiliar wing of a hospital or a warehouse inherits its colleague's map immediately, so time-to-productive-operation drops from a full manual mapping session to near zero. For operators in markets like Rwanda and the wider East African region, where robotics adoption is constrained far more by capital cost than by technical appetite, this is the difference between a pilot and a deployment.

We also intend the output to be reusable. The map-merge service, the descriptor packet format, and the decision policy will be documented as a reference design so other teams can put a low-cost multi-agent stack on their own hardware.

---

## 3. Planned OpenCV 5 image and video analysis

OpenCV 5 is the substantive analysis engine at both ends of this system, not a utility library. The 5.x release is unusually well matched to this problem, and we will use the new modules directly.

### 3.1 On-robot: multi-camera calibration and visual odometry

**Rig calibration (`calib` module).** Each robot carries four cameras (front, left, right, rear) giving near-omnidirectional coverage. We will use OpenCV 5's new multi-view calibration pipeline, `calibrateMultiview` for N-camera bundle adjustment and `registerCameras` for pairwise extrinsics, to recover intrinsics and inter-camera extrinsics in a single optimisation. In OpenCV 4 this required a hand-rolled pipeline. This is a direct, load-bearing use of a headline OpenCV 5 feature.

**Visual odometry front-end (`features`, `geometry` modules).** Per frame we detect and describe keypoints, track them across frames, and estimate incremental motion:

- Keypoint detection and description using both the classic path (`cv::ORB`, `cv::SIFT`, `goodFeaturesToTrack`) and OpenCV 5's learned path (`cv::ALIKED`, `cv::DISK`). Running both lets us report a direct accuracy-versus-latency comparison on constrained edge hardware, which is a result the OpenCV community does not yet have much data on.
- Frame-to-frame matching with `cv::LightGlueMatcher`, OpenCV 5's attention-based matcher, falling back to brute-force Hamming matching on the on-robot path if latency demands it.
- Robust relative pose via essential matrix decomposition and PnP, using the USAC framework with MAGSAC that is now the default backend for robust estimation in OpenCV 5. Repetitive indoor texture produces high outlier ratios, which is exactly the regime where MAGSAC beats classic RANSAC.
- Sparse optical flow (`calcOpticalFlowPyrLK`) for inter-keyframe tracking, which is cheaper than redetecting features every frame.
- Keyframe selection by parallax and match-inlier thresholds, plus `undistort` / `remap` on the wide-angle side cameras.

Scale and gravity come from IMU fusion (MPU6050) in an EKF outside OpenCV. OpenCV 5 owns the vision.

**Descriptor packetisation.** Each keyframe is reduced to a compact packet: quantised descriptors, keypoint geometry, the local pose estimate with covariance, and a small JPEG thumbnail retained only for the semantic and human-review paths. This is what crosses the network, and it is roughly two orders of magnitude smaller than the video it summarises.

### 3.2 In the cloud: cross-agent place recognition and map fusion

This is the heaviest workload and the one we intend to run on AWS Graviton via COOL.

- **Place retrieval** over the global keyframe database using OpenCV 5's new Annoy-based approximate nearest neighbour search in the `features` module, which replaces the older FLANN path. Given a candidate keyframe from Agent A, retrieve the top-K visually similar keyframes across the entire fleet history.
- **Geometric verification** of each candidate pair with `cv::LightGlueMatcher` followed by MAGSAC-filtered essential matrix and PnP estimation. The outputs we care about are inlier count, inlier ratio, and reprojection error, which together form the geometric evidence the decision agent consumes.
- **Pose graph optimisation and global bundle adjustment** across both agents' trajectories once a merge is accepted, producing a single consistent map frame.
- **Map maintenance** using the `3d` and `ptcloud` modules for ICP-based alignment refinement and point cloud and mesh export (`savePointCloud`, `saveMesh`) so the merged map is inspectable and downloadable by judges.

### 3.3 Why this is substantive

Every core algorithmic step, calibration, feature extraction, matching, robust estimation, retrieval, and geometric verification, is an OpenCV 5 call. The project would not be buildable on OpenCV 4 without significant custom code for multi-camera calibration, learned features, LightGlue matching, and Annoy retrieval. We are not wrapping OpenCV around a deep learning model; OpenCV 5 is the system.

---

## 4. Planned AWS architecture and services

### Edge tier
| Service | Role |
|---|---|
| **AWS IoT Greengrass v2** | Deploys the OpenCV 5 visual odometry stack, ROS 2 nodes, and model artifacts to both robots as versioned components. Gives us over-the-air updates and reproducible edge deployment, which is part of the "reproducibility" judging criterion. |
| **AWS IoT Core** | MQTT transport for keyframe descriptor packets, agent telemetry, and command topics. |
| **AWS IoT Device Shadow** | Holds each agent's current map version and any pending re-observation goal, so the cloud can command a robot without a persistent connection. |

### Ingest and storage
| Service | Role |
|---|---|
| **Amazon S3** | Keyframe descriptor bundles, thumbnails, merged map snapshots, evaluation artifacts, and recorded bag files for the replay demo. |
| **Amazon DynamoDB** | Global keyframe index, pose graph edges, map version registry, per-agent contribution and trust scores, and the full agent decision log. |
| **Amazon SQS** | Decouples keyframe ingest from merge computation and absorbs bursts when a robot reconnects after a network gap. |

### Compute (the COOL path)
| Service | Role |
|---|---|
| **Amazon EC2 Graviton4 (C8g)** | Primary map fusion service. Runs the Cloud-Optimized OpenCV Library from AWS Marketplace, executing the retrieval, LightGlue matching, MAGSAC verification, and bundle adjustment workload on the Arm path. This is the claimed core workload for Best Use of COOL. |
| **AWS Lambda on arm64** | Per-keyframe lightweight work: descriptor unpacking, index insertion, and cheap gate checks. Serverless Arm gives us the "serverless vision pipeline" variant the organisers called out. |
| **Amazon ECS on Fargate + Amazon ECR** | Containerised, reproducible deployment of the fusion service. We will build both an Arm image (COOL) and an x86 image (stock OpenCV 5) from the same source to make the benchmark comparison honest. |
| **Amazon EC2 C7i (x86)** | Baseline only, for the COOL comparison. Documented as the x86 side of a hybrid architecture. |

### Decision layer (the Agentic Vision path)
| Service | Role |
|---|---|
| **Amazon Bedrock** | Vision-language model for semantic scene description of ambiguous keyframes, and the reasoning model driving the curator agent. |
| **Amazon Bedrock AgentCore** | Hosts the Map Curator agent and its tool loop. OpenCV 5 operations are exposed to the agent as MCP tools (`match_places`, `verify_geometry`, `describe_scene`, `request_reobservation`, `commit_merge`, `escalate_to_human`). |

### Delivery and observability
| Service | Role |
|---|---|
| **Amazon CloudFront + AWS Amplify + Amazon API Gateway** | Public judge-accessible dashboard showing both agents' trajectories, merge events, and the agent's decision trace. |
| **Amazon Kinesis Video Streams (WebRTC)** | Live camera view from both robots during the judge demo. |
| **Amazon CloudWatch + AWS X-Ray** | Latency, throughput, cost, and end-to-end traces. Provides the reproducible measurements required for the COOL award and the observability evidence required for the Agentic Vision award. |

---

## 5. High-level technical description

### 5.1 Data flow

1. **Sense.** Each robot's four cameras and IMU feed an OpenCV 5 visual odometry front-end on the edge board. The robot maintains its own local map and pose estimate and can operate fully if the network drops.
2. **Summarise.** Selected keyframes are reduced to descriptor packets. Video never leaves the robot. Bandwidth is dominated by descriptors, so it scales with places visited, not with time.
3. **Ingest.** Packets travel over MQTT through AWS IoT Core, land in S3 and DynamoDB, and enqueue a merge job on SQS.
4. **Fuse.** The Graviton fusion service running COOL retrieves visually similar keyframes across the whole fleet history, runs LightGlue matching and MAGSAC-filtered geometric verification, and produces a candidate merge with quantitative evidence attached.
5. **Decide.** The Map Curator agent evaluates the candidate. Details below.
6. **Propagate.** Accepted merges trigger global bundle adjustment, a new map version, and a device shadow update. Both robots pull the improved map. Robot B now knows a corridor it has never driven.

### 5.2 The Map Curator agent loop

This is the perception-decision-action loop that qualifies the entry for the Agentic Vision path. Visual evidence changes what the system does next at every branch.

- **Perceive.** The agent calls the `verify_geometry` tool, which runs the OpenCV 5 matching and robust estimation pipeline and returns inlier count, inlier ratio, reprojection error, and relative pose.
- **Decide, case 1: strong evidence.** High inlier ratio and low reprojection error. The agent calls `commit_merge`, and global bundle adjustment runs.
- **Decide, case 2: clearly weak evidence.** The agent rejects and logs the rejection.
- **Decide, case 3: ambiguous, which is the interesting case.** Corridor A and Corridor B are architecturally identical, so geometry alone produces a plausible but wrong match. The agent calls `describe_scene`, a Bedrock VLM tool, on both keyframe thumbnails. The VLM returns semantic content: room numbers, signage, fire extinguisher placement, floor markings, door colours. If the semantics disagree, the agent rejects a merge that geometry would have accepted. **This is the core contribution: semantics as a veto over geometry in exactly the case where geometry is known to fail.**
- **Act, active perception.** When semantics are also inconclusive, the agent calls `request_reobservation`, writing a navigation goal to the other robot's device shadow. The robot drives to the disputed place and observes it from a different viewpoint. New keyframes arrive and the loop repeats with better evidence. The visual result has changed the robot's physical behaviour.
- **Act, human in the loop.** If re-observation still does not resolve the dispute, the agent escalates to the operator dashboard with both thumbnails, the geometric evidence, and its own reasoning, and waits for approval. No unresolved merge is committed silently.

Every step, every tool call, and every piece of evidence is written to DynamoDB, giving us the trace the Agentic Vision award requires.

### 5.3 Hardware

Two robots on the D-Robotics RDK X5 platform running ROS 2 Humble, each with four USB cameras (front, left, right, rear), an MPU6050 IMU, and differential drive. Sensing for the SLAM pipeline is cameras plus IMU only. An RPLidar C1 is mounted for **ground truth generation only** and is not an input to the visual pipeline. This gives us honest ATE and RPE numbers without the cost of a motion capture system, and we will state this separation explicitly in the report.

*(See accompanying architecture diagram.)*

---

## 6. Target users and beneficiaries

**Primary: operators of small indoor robot fleets in cost-constrained markets.**
Hospitals and clinics running delivery or disinfection robots, warehouses and logistics operators running inventory and inspection robots, universities and research labs, and facility security operators running patrol robots. These users need more than one robot to be useful but cannot fund a LiDAR-class sensor suite per unit. This is a live constraint across East Africa, South and Southeast Asia, and Latin America.

**Secondary: robotics developers and researchers.**
Anyone building on low-cost edge compute who needs a working reference for distributed visual SLAM. The descriptor packet format, the map merge service, and the decision policy will be documented for reuse. Multi-agent SLAM research is currently gated behind expensive hardware, and lowering that barrier widens participation.

**Tertiary: the OpenCV community.**
We will publish measured comparisons that do not yet exist publicly: ALIKED and DISK versus ORB and SIFT on constrained Arm edge hardware, LightGlue versus brute-force matching under latency budgets, and COOL on Graviton versus stock OpenCV 5 on x86 for a real SLAM back-end workload.

**Indirect beneficiaries.** Patients and staff in facilities where robots handle logistics, and the technicians whose maintenance burden drops when a fleet can be recovered by pulling a shared map rather than remapping a building by hand.

---

## 7. Evaluation method and judge demonstration

### 7.1 Datasets

- **Public benchmarks.** EuRoC MAV and TUM RGB-D for single-agent trajectory accuracy against established ground truth. OpenLORIS-Scene for indoor multi-session performance under lighting and layout change, which is the closest public proxy for our multi-agent scenario. Where a multi-agent split is needed, we partition sequences into two synthetic agents with a known overlap region.
- **Our own data.** Recorded runs in two architecturally similar corridors, captured with both robots. This is the perceptual aliasing scenario, and to our knowledge no public dataset targets it directly for multi-agent merging. We will publish these recordings alongside the submission.
- **Ground truth.** Fiducial markers (ArUco and ChArUco via the `objdetect` module) at surveyed checkpoints, plus a LiDAR-derived reference map from the RPLidar C1 that is deliberately excluded from the visual pipeline.

### 7.2 Metrics

**Mapping accuracy**
- Absolute Trajectory Error (RMSE) and Relative Pose Error per agent and on the merged map
- Map merge success rate: fraction of true overlaps correctly merged
- Loop closure precision and recall, reported separately for the aliased corridor case
- **False merge rate**, the metric that matters most, since one bad merge corrupts the map for the whole fleet

**System efficiency**
- Bandwidth in kB per keyframe and per merge, versus the naive video-streaming baseline
- On-robot CPU, memory, and front-end frame rate on the RDK X5
- End-to-end latency from keyframe capture to merged map availability on the other robot
- Cost per 1,000 keyframes merged

**COOL path evidence**
- COOL on Graviton4 versus stock OpenCV 5 on x86 for the identical fusion workload, built from the same source: latency, throughput, CPU utilisation, and cost per merge
- COOL version, instance types, and full deployment configuration published for reproducibility

**Agentic Vision path evidence**
- Merge decision accuracy with and without the VLM semantic gate (the headline ablation)
- Rate of correct rejections in the aliased corridor scenario
- Active re-observation success rate: fraction of ambiguous cases resolved by commanding a robot to look again
- Human escalation rate and escalation precision
- Tool call trace showing OpenCV 5 output changing a subsequent decision or action

### 7.3 Baselines and ablations

| Comparison | What it establishes |
|---|---|
| ORB-SLAM3 monocular-inertial, single agent | Our single-agent accuracy is competitive |
| Independent mapping, no sharing | The fleet benefit is real and measurable |
| Geometry-only gate vs geometry + VLM gate | The semantic layer earns its cost |
| VLM gate vs VLM gate + active re-observation | Active perception adds value over passive reasoning |
| Stock OpenCV 5 x86 vs COOL Graviton | The COOL claim is quantified |
| ORB/SIFT vs ALIKED/DISK on edge | Learned features on constrained hardware, characterised |

Limitations and failure cases will be reported as first-class results, including the conditions under which the semantic gate itself fails.

### 7.4 Judge demonstration

**Public web endpoint.** A CloudFront-hosted dashboard, live for the judging window, showing both agents' trajectories in a shared frame, merge events as they occur, the agent's decision trace with evidence and reasoning per decision, and the operator approval queue.

**Live demo, two modes.** A scheduled screen-share with both physical robots operating in the two corridors, showing a merge propagating from one robot to the other in real time, and the aliased corridor scenario where the agent rejects a geometrically plausible match. Because remote hardware demos fail, we will also ship a **replay mode** that drives the identical cloud pipeline from recorded S3 data. Judges can trigger a full merge cycle themselves, including the aliasing rejection, from a browser with no hardware.

**Video.** Under five minutes: the team, the two robots operating, the architecture, the aliasing rejection, and the headline results.

**Repository.** Pinned dependencies, Greengrass deployment manifests, CloudFormation or CDK templates for the AWS side, container images for both Arm and x86, and scripted reproduction of every number in the report.

---

## 8. Featured path

**We intend to pursue both paths.**

**Best Use of COOL.** The map fusion back-end is genuinely heavy compute: approximate nearest neighbour retrieval over a growing keyframe database, LightGlue matching, MAGSAC-filtered geometric verification, and bundle adjustment. That workload will execute under COOL on AWS Graviton4, satisfying the requirement that COOL runs the claimed core workload on the Arm path. We will publish a reproducible comparison against stock OpenCV 5 on x86 built from identical source, and document the hybrid architecture explicitly, since the x86 side exists solely as the measurement baseline. Cost per merge is the metric that matters to our target users, so this benchmark is not an add-on. It is central to the affordability argument.

**Agentic Vision.** The Map Curator loop qualifies without stretching the definition. Image and video results directly determine whether a merge is committed, rejected, escalated to a human, or resolved by commanding a robot to physically re-observe a place. It is not a chatbot narrating a fixed vision result: the geometric evidence selects the branch, the semantic evidence can override the geometry, and the action taken changes where a robot drives next. Active perception, embodied assistance, and human-in-the-loop operation are all present, and all three are on the organisers' list of qualifying examples.

The two paths reinforce each other. COOL makes the geometric verification cheap enough to run on every candidate, which is what makes the agent's decision loop affordable at fleet scale.

---

## 9. Team bio

### Muhirwa Richard, Team Lead
Drone and robotics engineer at TRL Space, Kigali, Rwanda, working on UAV development, embedded systems, and robotics software. MSc in Electrical and Computer Engineering from Carnegie Mellon University Africa (2023 to 2025), specialising in robotics and embedded systems, and BSc in Electrical Power Engineering from the University of Rwanda. Former Research Associate at CMU Africa.

Relevant delivered work:
- **Tri-Cam NavBot**, a three-camera RDK X5 indoor robot that maps and navigates to an operator-selected goal with no wheel encoders. Built the full ROS 2 Humble bringup package with zero-copy hardware-decoded camera pipelines, ran Depth Anything V2 and YOLO11 concurrently on the board's 10 TOPS NPU, and shipped a desktop operator console. **This is the same hardware platform and much of the same software stack the proposed system builds on, which materially de-risks the two-month build.**
- **D-Robotics Robotics Dream Keeper Challenge**, advanced to the Stage 3 (Launch) round with the NavBot entry.
- **CSSR4Africa**, a ROS-based text-to-speech module for the Pepper humanoid robot supporting English and Kinyarwanda.
- Wildlife conservation drone system for crop-damage monitoring and anti-poaching, and a QuadPlane VTOL platform taken through hardware integration and flight test.
- Runs a STEM education initiative teaching Arduino robotics to students in Kigali.
- GitHub: `MuhirwaRichard1` | LinkedIn: `linkedin.com/in/muhirwa-richard`

### Ngoga Alexis
> **[TO COMPLETE: role and employer, degree and institution, two or three most relevant technical projects, prior hackathons or competitions with placement, GitHub or LinkedIn.]**

### Why this team can execute

We are not starting from a blank repository. The edge platform, the ROS 2 bringup, the multi-camera hardware, the calibration workflow, and the on-board perception pipeline already exist and have been demonstrated in a prior competition. What is new in this proposal is the multi-agent layer, the OpenCV 5 migration, and the cloud decision architecture, which is a two-month scope rather than a from-scratch build.

We also know this hardware's limits from measurement rather than optimism. On the NavBot build we established that a ViT-S depth model saturates the board's NPU at roughly 2.8 Hz, which is why the proposed design puts the heavy matching and optimisation workload in the cloud on Graviton and keeps only the lightweight visual odometry front-end on the robot. That division of labour is the direct result of a benchmark we have already run.

---

*Contact: Muhirwa Richard, Team Lead, I3 Robotics, Kigali, Rwanda.*
