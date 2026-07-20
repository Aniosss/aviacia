# Three-Group Pilot40 Completion Audit

Complete: `False`.

| Requirement | Status | Evidence |
| --- | --- | --- |
| Active scope is exactly gear, stabilizer, and engine | pass | scope=['gear', 'stabilizer', 'engine'] |
| Rollout faults and ILS invalidity are excluded | pass | excluded=['ILS validity failures', 'LOC/GS bias or invalidity', 'nose-gear steering', 'rollout thrust/reverse', 'sensor fault labels'] |
| Pilot split is 27/6/7 with 40 immutable scenarios | pass | count=40, splits={'train': 27, 'validation': 6, 'test': 7} |
| All measured outcomes remain inside the immutable three-group catalog | pass | pid_labels=18, safety=17, coverage=1 |
| Pilot40 has all required measured outcomes and no exhausted holdout | pending | measured=36/40, remaining=4, exhausted=1 |

Classical PID remains the live controller; future neural models may only propose bounded gain corrections.

