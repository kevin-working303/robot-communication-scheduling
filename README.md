# RobotLink V5

RobotLink tests when factory robots should communicate through a Wi-Fi access point (AP) and when a central controller should grant a direct link. The controller also schedules video and images that compete for the same channel. The simulator combines scripted robot tasks, a GATv2 graph encoder, a PPO policy and an ns-3 Wi-Fi 6 network.

**[Open the interactive replay](https://kevin-working303.github.io/robot-communication-scheduling/)** · [Simulation results](results/summary.csv) · [Controller interface](INTERFACE.md)

[![Eight robots on a factory floor with direct grants, AP routes and event outcomes](assets/preview.png)](https://kevin-working303.github.io/robot-communication-scheduling/)

To view the replay offline, open [docs/index.html](docs/index.html) from a local copy. Windows users can double-click Open-Results.cmd. The file contains the recorded data and needs no Python installation. Select **High demand**, press **Play**, then select a detection event to inspect the delivery outcome. Green lines show direct grants and dashed blue lines show AP paths.

## What the experiments show

Scheduling changed which messages arrived on time. Across all 45 scenario and seed pairs, the learned policy granted every eligible direct request. Replacing its routing decisions with the eligibility rule while keeping the learned scheduler produced identical recorded metrics. These experiments have yet to demonstrate a separate benefit from learned routing.

The table shows the eight-robot high-demand scenario across five matched seeds. Each policy saw the same 53 scripted pickups requiring communication.

| Policy | Tasks with all required messages | Images on time | Video fragments on time | AP transmit airtime |
|---|---:|---:|---:|---:|
| AP only, fixed schedule | 0/53 | 16.09% | 11.26% | 31.60% |
| Direct if eligible, fixed schedule | 21/53 | 60.92% | 60.22% | 14.86% |
| Joint policy, equal media priority | 29/53 | 62.07% | 51.66% | 15.06% |
| Same weights, images first | 49/53 | 96.55% | 46.39% | 14.43% |
| Same weights, video first | 8/53 | 19.54% | 72.96% | 14.76% |

A pickup counts only if its detection, claim and completion notices and any requested review image reach all required recipients by their deadlines. Video is scored separately. Solo pickups are excluded. Pickup motion is scripted independently of network delivery, so these results measure communication completeness. They cannot establish real pickup performance or field safety.

The [main evaluation](results/summary.csv) covers nine scenarios, seven policies and five seeds for 315 episodes. The [priority experiment](results/priority-summary.csv) uses another 15 episodes with the same weights. A separate [media-only experiment](results/media-only-summary.csv) limits direct requests to images and video. The ten-robot combined stress scenario remains challenging, with only 2 of 53 tasks receiving all required messages under the joint policy.

## Design

- **Fleet management.** A central allocator assigns pickups. Robots respond locally to people and obstacles. All robots exchange status and configuration messages over the AP. Position reports go only to the fleet manager.
- **Task-driven traffic.** Solo sweepers keep detections local. A guide shares with a designated partner. Group tasks can require delivery to several peers. Local alerts can target nearby participants and the manager during specified intervals.
- **Observation.** Every 50 ms, the policy sees one node per robot plus a manager node. Each node and directed edge has 21 features. These describe reported positions, information age, requested traffic, deadlines, link eligibility, priorities and task roles. The policy observes recent reports and current requests without access to future detections.
- **Action.** The controller selects AP or direct delivery per source, recipient and service. Two additional actions select a media budget of 10, 16 or 24 Mbps and an image reservation cap of 25%, 50% or 75% under equal-priority competition. Scheduling can be fixed for routing-only comparisons.
- **Reward.** [The reward function](robotlink/learning/reward.py) measures timely delivery, progress on incomplete images, information freshness and full task communication. It penalizes missed messages, queue pressure, disconnection, AP transmission time and channel occupancy. The [three priority levels](config/engine.yaml) and their traffic assignments are configurable assumptions.

The replay shows one recorded seed per scenario and aggregates all five seeds in the comparison tables. The simulator uses one shared channel. Direct forwarding uses a local ns-3.43 patch. Control requests and grants are currently metadata, so their extra signaling cost and round-trip delay are unmodeled. Video and images are synthetic payloads. The simulator has yet to be calibrated against hardware.

## Run on Linux or WSL

The tested environment was Ubuntu 22.04 with Python 3.10, CPU PyTorch and a C++20 compiler. Install the prerequisites once, then run the tests from the repository root. The first run downloads dependencies and builds ns-3 in a separate cache. Allow several minutes for the build.

    sudo apt-get update
    sudo apt-get install -y build-essential cmake python3 python3-venv curl tar
    bash run.sh test

To evaluate the supplied checkpoint, choose a new output directory. The verification step rebuilds the request traces, checks the summaries and replays the logged decisions.

    bash run.sh benchmark --only factory_busy --out runs/busy
    bash run.sh verify --out runs/busy
    bash run.sh priority_test --root runs/busy --out runs/priority
    bash run.sh report runs/busy --priorities runs/priority

Open the generated runs/busy/RobotLink-V5.html locally. Omit the --only argument to evaluate all scenarios. To retrain, evaluate and verify in one command, use the following.

    bash run.sh full

Training takes 100 PPO updates across five scenarios and 25,600 decision windows. The supplied [checkpoint](models/policy.pt) comes from one training seed. The evaluation seeds are separate. Full runs create timestamped directories under runs/. The cache defaults to ~/.cache/robotlink-v5 and can be relocated with ROBOTLINK_HOME.

## Repository guide

| Location | Contents |
|---|---|
| [scenarios](scenarios) and [config](config) | Factory workloads, deadlines, priorities and optional team overrides |
| [robotlink/tasks](robotlink/tasks) and [robotlink/communication](robotlink/communication) | Central assignments, local events, intended recipients and requests |
| [robotlink/learning](robotlink/learning) and [robotlink/scheduler](robotlink/scheduler) | Graph observations, PPO model, masked routing and per-recipient scheduling |
| [ns3](ns3) and [robotlink/network](robotlink/network) | Simulated radio and local adapter |
| [tests](tests) | Mission, controller, traffic and radio checks |
| [templates](templates) and [docs](docs) | Viewer template and self-contained English replay |
