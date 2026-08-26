# VoK-SLAM: Value-of-Knowledge-Gated Multi-Agent Visual SLAM

**OpenCV AI Competition 2026 — AWS Compute Grant Proposal**

- **Team:** I3 Robotics
- **Primary Track:** Multi-Agent Visual SLAM with Distributed Context
- **Featured Path:** Agentic Vision
- **COOL Path:** Optional, if the core system is completed early

## 1. Problem

Multi-robot visual SLAM enables robots to collaboratively map an environment, but robots can repeatedly rediscover the same visual and spatial information. Unrestricted sharing can also create unnecessary communication and storage costs.

Our project asks:

> **Can robots selectively share knowledge that is valuable to another robot, allowing each robot to build on the experience of its peers rather than repeatedly learning the same environment from scratch?**

We propose **VoK-SLAM**, a two-robot monocular visual SLAM system with a **Value-of-Knowledge (VoK) gate** that decides what information should be shared, retained, or discarded.

The robots do not retrain the SLAM model during the demonstration. Instead, they adapt their **local visual-spatial knowledge** using experience received from peers.

## 2. Core Scenario

Both robots begin with the same base visual-SLAM capability but no knowledge of the target environment.

1. **Robot A enters Corridor 1** and observes landmarks, viewpoints, and spatial relationships.
2. A's observations are evaluated by the VoK gate.
3. High-value knowledge is transmitted to **Robot B**.
4. B enters Corridor 1 and uses the transferred knowledge to localize and recognize known structure more efficiently.
5. B then discovers **Corridor 2**, producing knowledge that A has not yet seen.
6. B selectively shares that knowledge.
7. When A reaches Corridor 2, it can use B's prior experience instead of learning the area entirely from scratch.

This creates a simple distributed adaptation loop:

**Robot A learns → shares useful knowledge → Robot B adapts → Robot B learns → shares useful knowledge → Robot A adapts.**

## 3. Proposed Contribution

The contribution is not a new SLAM backend. It is a **peer-relative knowledge-value layer** above visual SLAM.

For a candidate knowledge item `k` and receiving robot `r`, the system estimates:

`VoK(k,r) = novelty + peer_utility + confidence - redundancy - communication_cost`

The same observation can therefore have different value for different robots:

- High value if the peer has not seen it.
- Low value if the peer already has equivalent knowledge.
- High value if it resolves uncertainty or improves localization.
- Low value if transmission adds little useful information.

The initial implementation will use a practical heuristic score; its effectiveness will be evaluated experimentally.

## 4. High-Level Architecture

```text
                         SHARED KNOWLEDGE
                              SERVICE
                                  ▲
                                  │
                           Valuable Updates
                                  │
                     ┌────────────┴────────────┐
                     │  Value-of-Knowledge    │
                     │         Gate            │
                     │                         │
                     │ Novelty                 │
                     │ Peer Utility            │
                     │ Confidence              │
                     │ Redundancy              │
                     │ Communication Cost      │
                     └───────▲────────┬────────┘
                             │        │
                           SHARE    DISCARD
                             │
               ┌─────────────┴─────────────┐
               │                           │
        ┌──────▼──────┐             ┌──────▼──────┐
        │   ROBOT A   │             │   ROBOT B   │
        │             │             │             │
        │ RGB Camera  │             │ RGB Camera  │
        │ IMU         │             │ IMU         │
        │ OpenCV 5    │             │ OpenCV 5    │
        │ Visual SLAM │             │ Visual SLAM │
        │ Local Map   │             │ Local Map   │
        └─────────────┘             └─────────────┘
```

## 5. Robot-Side Pipeline

```text
Camera + IMU
    ↓
OpenCV 5 Visual Processing
    ↓
Visual SLAM
    ↓
Candidate Knowledge
    ↓
Value-of-Knowledge Gate
    ↓
Share / Retain / Discard
    ↓
Shared Knowledge Service
```

OpenCV 5 is substantive to the project and will provide the core image/video analysis, including feature extraction, tracking, matching, geometric verification, and keyframe selection.

The robots will primarily exchange compact visual/spatial knowledge rather than continuous raw video.

A knowledge item may contain:

- visual descriptor/evidence;
- landmark or keyframe identifier;
- estimated pose;
- confidence;
- timestamp;
- source robot;
- VoK-related metadata.

## 6. AWS Architecture

```text
                         AWS CLOUD
┌─────────────────────────────────────────────────────┐
│                                                     │
│                  AWS IoT Core                       │
│              MQTT Knowledge Exchange                │
│                       │                             │
│                       ▼                             │
│              EC2 Knowledge Service                  │
│              ┌────────────────────┐                 │
│              │ VoK calculation    │                 │
│              │ Peer comparison    │                 │
│              │ Knowledge merge    │                 │
│              │ Map synchronization│                 │
│              └─────────┬──────────┘                 │
│                        │                            │
│             ┌──────────┴──────────┐                 │
│             ▼                     ▼                 │
│         DynamoDB                 S3                  │
│    Knowledge metadata       Data / replay            │
│                                                     │
│                  CloudWatch                         │
│              Logs and metrics                       │
└─────────────────────────────────────────────────────┘
             ▲                         ▲
             │ MQTT                    │ MQTT
       ┌─────┴─────┐             ┌─────┴─────┐
       │  Robot A  │             │  Robot B  │
       │ OpenCV 5  │             │ OpenCV 5  │
       │ Visual    │             │ Visual    │
       │ SLAM      │             │ SLAM      │
       └───────────┘             └───────────┘
```

AWS is used for meaningful distributed coordination, persistent knowledge, experiment logging, and reproducible replay. Local visual perception and SLAM remain on the robots.

## 7. Agentic Vision

The project will include a focused perception-decision-action loop.

When OpenCV 5 produces an uncertain visual match:

```text
Visual Observation
      ↓
OpenCV 5
      ↓
Candidate Match
      ↓
Confidence Check
   ┌──┴──┐
High   Low
 │      │
Merge   Request additional observation
        ↓
     Robot changes viewpoint
        ↓
     New visual evidence
        ↓
     Re-evaluate
        ↓
     Merge / Reject
```

Thus, visual evidence directly changes the system's subsequent action, rather than merely being explained by a chatbot.

## 8. Evaluation

We will compare four conditions:

1. **Independent SLAM** — no knowledge sharing.
2. **Unrestricted Sharing** — share all eligible knowledge.
3. **Geometry-Based Sharing** — conventional selective geometric information exchange.
4. **VoK-SLAM** — peer-relative knowledge-value gating.

### Primary metrics

- Absolute Trajectory Error (ATE)
- Relative Pose Error (RPE)
- map merge success rate
- false merge rate
- communication volume
- bytes per useful knowledge transfer
- time-to-localization/adaptation
- number of observations required to reach a target localization quality

### Main hypothesis

VoK-SLAM should approach the mapping/adaptation performance of unrestricted sharing while substantially reducing unnecessary communication.

## 9. Adaptation Experiment

The key experiment is the **Corridor 1 → Corridor 2 transfer**.

### Phase A
Robot A explores Corridor 1 and shares useful knowledge.

### Phase B
Robot B uses A's knowledge while traversing Corridor 1.

### Phase C
Robot B discovers Corridor 2 and shares new knowledge.

### Phase D
Robot A enters Corridor 2.

We compare A's performance with and without B's transferred knowledge.

The key measurement is:

> **How much faster can a robot become locally useful in a previously explored area when it receives valuable experience from another robot?**

## 10. Hardware and Environment

The team will use two existing D-Robotics RDK X5 robot platforms with:

- monocular RGB cameras;
- IMUs;
- ROS 2;
- onboard compute.

A LiDAR, where available, will be used only for evaluation/ground truth and not as an input to the visual SLAM system.

Experiments will use a controlled indoor environment containing corridors and visually similar areas, with variations in viewpoint, lighting, and object placement.

Recorded runs will also be used for reproducible replay during judging.

## 11. COOL Path

COOL is **not a dependency of the core project**.

If the core VoK-SLAM system is completed early, we will benchmark an appropriate OpenCV workload on AWS Graviton using COOL and compare it against a suitable baseline.

This keeps the primary research contribution on schedule while leaving room for the Best Use of COOL Award.

## 12. Expected Impact

The project targets multi-robot systems operating under constrained communication and compute resources, including:

- warehouse and facility inspection;
- indoor monitoring;
- logistics robotics;
- safety and infrastructure inspection;
- research robot fleets.

The longer-term vision is a robotic system where experience can become a reusable resource: robots do not need to repeatedly rediscover everything themselves, while communication is focused on information that is actually useful to their peers.

## 13. Limitations

The project will explicitly recognize that:

- the initial evaluation uses two robots;
- the environment is primarily indoor;
- the first VoK function is heuristic;
- visual SLAM remains sensitive to difficult visual conditions;
- knowledge can become stale as environments change;
- adaptation refers to updating shared/local visual-spatial knowledge, not retraining the underlying SLAM model.

## 14. Team

### Muhirwa Richard — Team Lead

Drone and robotics engineer at TRL Space, Kigali, Rwanda, working on UAV development, embedded systems, and robotics software. MSc in Electrical and Computer Engineering from Carnegie Mellon University Africa (2023–2025), specialising in robotics and embedded systems, and BSc in Electrical Power Engineering from the University of Rwanda.

Richard developed the **Tri-Cam NavBot**, a three-camera RDK X5 indoor robot using ROS 2 Humble for mapping and navigation, including camera pipelines, onboard perception, and an operator console. The project advanced to Stage 3 of the D-Robotics Robotics Dream Keeper Challenge. He has also worked on ROS-based humanoid robotics, conservation UAVs, VTOL systems, and robotics education.

**Role:** robot hardware, ROS 2, camera/IMU integration, onboard visual processing, navigation, physical experiments, and deployment.

### Alexis Ngoga — AI & Distributed Intelligence Lead

AI Engineer and Data Engineer with an MSc in Engineering Artificial Intelligence from Carnegie Mellon University Africa and a background in software engineering, machine learning, distributed systems, and cloud infrastructure.

His work includes agentic AI, knowledge graphs, GraphRAG, AI-ready data infrastructure, AWS/GCP, Docker, Kubernetes, and distributed AI systems. He also developed an explainable Agentic Autoscaler for Kubernetes.

**Role:** Value-of-Knowledge formulation, distributed knowledge representation, AWS architecture, agentic decision pipeline, evaluation, and system integration.

## 15. One-Sentence Pitch

> **VoK-SLAM enables monocular robots to learn from each other's visual experience by selectively sharing high-value spatial knowledge, allowing robots entering previously explored areas to adapt faster while using less communication than unrestricted collaborative SLAM.**
