# Bounded machinery software-change evidence

**Purpose:** engineering evidence export example for regression work. This is
not a legal opinion, conformity assessment, CE certification, safety-rated
control system, or substitute for a notified body. No regulatory coverage claim
is made. A competent machinery-safety or conformity-assessment professional
has not reviewed this example.

## Regulatory basis reviewed

This scoping note uses the [current consolidated text of Regulation (EU)
2023/1230, version dated 27 July 2026](https://eur-lex.europa.eu/eli/reg/2023/1230/2026-07-27/eng).
The regulation generally applies from 20 January 2027 (Article 54).

- **Substantial modification:** Article 3(16) describes a modification made by
  physical or digital means after machinery or a related product has been
  placed on the market or put into service, not foreseen or planned by the
  manufacturer, that affects safety by creating a new hazard or increasing an
  existing risk and requires either additional guards/protective devices that
  necessitate modifying the safety control system, or additional protective
  measures for stability or mechanical strength. Article 18 then assigns the
  person carrying out such a substantial modification manufacturer obligations
  for the affected machinery or product, as demonstrated in the risk
  assessment. A software update alone does not establish those conditions.
- **Protection against corruption:** Annex III, section 1.1.9, addresses
  hardware, software, and data that are critical to compliance with relevant
  essential health and safety requirements. It includes protection against
  accidental or intentional corruption, identification of software needed for
  safe operation, and evidence of interventions or modifications to relevant
  software/configuration.
- **Control systems and records:** Annex III, section 1.2.1, sets safety and
  reliability requirements for control systems. Its specific one-year record
  provision is for data on safety-related decision-making by software-based
  safety systems ensuring a safety function, including safety components, and
  is limited to demonstrating conformity following a reasoned request from a
  competent national authority. It is not a general retention rule for robot
  recordings or all software changes.
- **Technical documentation:** Annex IV, Part A, describes manufacturer
  technical documentation, including the machinery and intended use, risk
  assessment and applicable requirements, protective measures and residual
  risks, drawings and circuit information, and evidence needed to show how
  relevant requirements are addressed. Article 10(3) sets a ten-year
  availability period for that technical documentation and the EU declaration
  for manufacturers after placing the machinery or related product on the
  market or putting it into service. Neither provision makes every dataset a
  technical-document retention item.

Whether a product, software change, or machine is in scope, safety-related, or
a substantial modification depends on its facts and the manufacturer's risk
assessment. The export below records unresolved applicability; it does not
decide it.

## Example export

[`examples/shadow-hold/external/lerobot-pusht-v3/MACHINERY_SOFTWARE_CHANGE_EXAMPLE.json`](../examples/shadow-hold/external/lerobot-pusht-v3/MACHINERY_SOFTWARE_CHANGE_EXAMPLE.json)
binds the Reality OS release and LeRobot v3 checker change to the executed
public-data regression reports. It records the dataset/config identities,
check results, file hashes, the absence of declared physical units, and the
unresolved machine and regulatory applicability fields. The PushT dataset is a
simulated robotics dataset, not a machine identity or physical validation
record.

This example supports engineering review of a software change. It does not
determine whether the recorded software is safety-related, establish that
software or data are adequately protected against corruption, assess control
system safety or functional safety, replace a manufacturer risk assessment, or
support a CE declaration on its own. Hashes identify the bytes used; they do
not establish truth, authenticity, signer authority, or chain of custody.
