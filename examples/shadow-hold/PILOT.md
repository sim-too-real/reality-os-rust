# Engineering engagement — recorded-data regression

Draft for the founder. Nothing in this file has been sent. No customer has agreed, paid, or supplied a recording under this offer. The prices are experiments, not evidence of demand.

The work is an offline check of a recording the customer already has. It does not command a robot, certify a cell, or guarantee that a failure will be found.

Handling of a recording is agreed before any file is transferred. A confidentiality note, a statement of what will be retained, and a deletion date come first. The customer does not send a bag in order to start that conversation.

## Stage 1 — Limited diagnostic

One recording, one question, and a written report.

Scope is whatever the current `realityos-shadow inspect` and `check` path can read: native ROS 2 MCAP with the message types and the configuration rules in `examples/shadow-hold/USAGE.md`. Camera payloads are not decoded. A topic name is not treated as a unit, a force direction, or proof that a check applies.

The report can say that a configured limit was exceeded, that a check is inconclusive, or that the recording cannot support the question. It does not promise that the cause of a bad cycle will be found.

Price hypothesis: USD 500–1,500, fixed before the file is sent, for one recording and one question. If the file is outside what the tool can read, the deliverable is the inspection of channels and the list of unavailable checks, and the fee stays inside that range only when that limit was stated up front.

Clock hypothesis: ten business days after the handling agreement and the file are both in hand.

## Stage 2 — Paid implementation pilot

A fixed-scope integration of the regression check into a workflow the customer already runs.

Acceptance is agreed in writing before work starts. A usable acceptance set is:

- The customer's topics are read with a configuration they can re-run, without renaming those topics.
- Two recordings of the same named task and condition produce a compare report whose findings cite requirement ids.
- Exit status separates a requirement violation, an unsupported check, and a tool error.
- A missing unit does not make the check unavailable. The bound is not applied, and the report says so. A check that was not configured stays unavailable.

Price hypothesis: USD 2,000–5,000 for that bounded integration. A larger cell, a non-MCAP log, or a qualified contact model is a different scope and is not included at this price.

## Stage 3 — Recurring checks or a software license

Offered only after a customer has repeated the same check often enough that a one-off report is the wrong shape. That can be a maintained configuration, more rules, or a license for the local tool. It is not offered as a starting package.

Price hypothesis, only where the customer's value and the integration cost justify it: USD 8,000–15,000 for a broader engineering integration. This is not a list price and it is not evidence that anyone will pay it.

## What is not offered

- Industrial safety certification, ISO 10218, or ISO 13849 evidence.
- Live hardware authority, controller changes, or a claim that the tool witnessed the robot.
- Guaranteed detection of failures, or a performance number beyond a measured recording.
- A requirement that the customer rename topics or convert a bag into a private format before the first conversation.
