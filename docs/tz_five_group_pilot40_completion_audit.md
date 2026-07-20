# Five-Group Pilot40 Completion Audit

Complete: `False`.

| Requirement | Status | Evidence |
| --- | --- | --- |
| Durable goal agrees with Pilot40 five-group control contract | pass | groups=['gear', 'stabilizer', 'engine', 'nose_gear', 'reverse'], pid_labels=['nominal', 'stabilizer', 'engine'], shield_only=['gear'], rollout_safety_only=['nose_gear', 'reverse'], ils_excluded=True |
| Five TZ groups only; ILS failure excluded | pass | scope=['gear', 'stabilizer', 'engine', 'nose_gear', 'reverse'], ILS fault tokens=0 |
| Pilot split is 27/6/7 with 40 immutable scenarios | pass | count=40, splits={'train': 27, 'validation': 6, 'test': 7} |
| Weather envelope is within first-stage bounds | pass | violations=0 |
| Compact 3-5 PID configurations cover every scenario | pass | routing errors=0, unique_profiles=4 |
| No per-scenario PID routing | pass | unique_profiles=4, scenarios=40 |
| Candidate PID library is complete and shield/rollout routes are excluded | pass | candidate_ids=['baseline', 'engine_mild', 'engine_severe', 'stabilizer_all'] |
| Every selected airborne profile passed three strict 1x replicas | pending | pending_routes=['engine_mild', 'engine_severe', 'stabilizer_all'] |
| Pilot dataset contains 40 measured outcomes across five groups | pending | measured=9/40, by_group={'gear': 6, 'stabilizer': 0, 'engine': 0, 'nose_gear': 1, 'reverse': 1} |

Classical PID remains the live controller; future neural models may only propose bounded gain corrections.

