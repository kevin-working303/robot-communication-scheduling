# Controller interface

## Request and response

A central mission roster defines who may exchange data. The controller receives requests and issues a route decision per recipient. In the wire format, robot IDs range from 0 to N minus one and the manager is N. The display labels robots from R1. All timestamps and offsets use microseconds.

This example asks to send a review image to one designated partner. The sender is R1 and the recipient is R2. Each fragment contains 1,200 bytes. A direct request is optional and the controller may select the AP.

    {
      "id": 31,
      "src": 0,
      "targets": [1],
      "kind": "image",
      "created_us": 50000,
      "deadline_us": 400000,
      "parts": 80,
      "size": 1200,
      "object_id": "C07",
      "trigger": "detected",
      "request_direct": true
    }

The [request schema](config/request.schema.json) defines the fields. The application supplies a unique request ID, all required recipients and an absolute deadline. The controller maps traffic to a priority. Acknowledgements track missing image fragments independently per recipient. Retransmission retains the original request ID and deadline.

Each entry in grants gives the request ID, sender, recipient, service, priority, request flag, eligibility, selected route and expiration time. Eligibility depends on assignment, service permissions, AP association, reported position age, distance and link status. A grant expires at the earlier of the window boundary and the request deadline. Commands specify fragments scheduled for release. Receipts determine delivery.

## Task settings

The [default scenario](scenarios/factory_default.yaml) mixes four roles. In solo mode, detections stay local. A guide has one designated partner. A group has multiple designated peers. Nearby notifications include the manager and participating neighbors within a configurable radius. Management and position traffic are always AP-only. Event notices use small AP unicasts under a standing policy so that dispatch does not have to wait for the next inference cycle.

The following is an example override for a study where routing is learned but the media budget is fixed. Share windows use half-open intervals measured in 50 ms ticks. An empty list enables sharing throughout the mission, subject to the role and event switches.

    permissions:
      learned_schedule: false
    priority:
      traffic: {image: P1, video: P2}
    mission:
      share: {can: true, person: true, obstacle: true}
      copy_manager: true
      windows: [[10, 55], [80, 110]]

Place your overrides in config/team.yaml and run an evaluation in an unused directory. The alternative ap-first configuration keeps sensor traffic on the AP.

    bash run.sh --answers config/team.yaml benchmark --only factory_default --out runs/team
    bash run.sh --answers config/ap-first.yaml benchmark --only factory_default factory_busy --out runs/media-only

## Generate and replay

    bash run.sh generate --config factory_guide --seed 15961 --out runs/guide
    bash run.sh generate --config factory_guide --validate runs/guide/requests.jsonl
    bash run.sh benchmark --only factory_guide --out runs/guide-evaluation
    bash run.sh infer --config runs/guide-evaluation/factory_guide/resolved.json --replay runs/guide-evaluation/factory_guide/trace.jsonl

The [inference adapter](robotlink/adapters/infer.py) also accepts JSON lines on standard input. Periodic input includes the timestamp, latest reported poses, association and link flags, age and network measurements, and a queue of requests with received fragment lists. For standalone interrupts, provide robots and interrupt. Neighborhood alerts additionally require event_xy to validate the intended recipients. With absolute timestamps and timed sharing, supply mission_start_us.

The adapter returns advice and does not operate a real radio. Missing or stale required telemetry can return fallback with an empty command list. A hardware integration must keep the AP control path running independently. The simulator assumes event detection and local yielding already work. It does not perform computer vision.
