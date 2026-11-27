# Paid pilot offer — recorded grasp regression

Draft for the founder to send. Nothing in this file has been sent. No customer has agreed to it. The price is an introductory founder offer, not evidence of demand.

## Offer

Offline shadow assessment of recorded robot grasps. Reality OS is not offered as a certified safety controller. The pilot does not command hardware, sign a safety case, or change a runtime gate.

**Price:** USD 12,000 fixed when the recordings match the published topic contract. If the first five business days show that the files are outside that contract, the engagement stops and the fee is USD 2,000 for a written gap note.

**Clock:** 15 business days after both recordings and the requirements sheet arrive.

## Inputs the customer supplies

1. Up to two ROS 2 MCAP recordings, each with `provenance.json` declaring `simulated_recording`, `synthetic_fixture`, or `physical_recording`.
2. Topics, when the bag follows the sample contract: `/grasp/post_close/<finger>/normal_force`, `actuator_effort`, and `contact_wrench`, encoded `cdr` with `ros2msg` schemas `std_msgs/msg/Float64` and `geometry_msgs/msg/WrenchStamped`.
3. A requirements sheet: object weight, the friction lower bound to screen, actuator cap if it differs from the sample 1.95 N, and one named discrepancy or regression question tied to those recordings.
4. The customer's current manual or script result for that same question, if they have one.

A declared `physical_recording` stays a declaration. The report does not certify that a physical measurement occurred.

## Outputs

1. `EVIDENCE_REPORT.md` and `EVIDENCE_REPORT.json` for each recording.
2. The scalar screen and the direction screen, and whether they disagree.
3. A short note of messages that were ignored or that failed the contract.
4. The gap note described above, if the files are outside the contract.

## Acceptance

The customer accepts or rejects in writing within 10 business days of delivery. Acceptance means the report reproduces the named recorded outcome, or it states a specific insufficiency in the recording that the customer agrees is accurate. Silence is not acceptance. Rejection for a reason outside the named question does not by itself create a rework obligation.

## Out of scope

On-robot deployment, controller changes, safety certification, ISO 10218 or ISO 13849 evidence, new robot bring-up, and more than two recordings.
