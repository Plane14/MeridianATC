# Worldwide no-sim chained-flight campaign

Snapshot: 2026-12-29T18:29:32+00:00

- Airport coverage: **9 / 72816**
- Reserved in active chains: 10
- Completed legs: 6
- Chains complete/failed: 0 / 55
- Airport attempts/failures: 119 / 52
- Active chains: 40, 57, 58, 59, 60

Real-time rule: no virtual-time acceleration; every child leg is flown by an independent wall-clock process.

## Fleet leaders

| Aircraft | Position | Legs | Airports | Chains done/failed | Last error |
|---|---:|---:|---:|---:|---|
| msfs-joby | FVIO | 2 | 4 | 0/8 | exit=3 result={'altitude_ft': 4770.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': -17.674238, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 30.742022, 'ok': False, 'phase': 'preflight', 'seconds': 1486.351, 'touchdown_fpm': None, 'writes': 7835} |
| msfs-midnight | QA-0004 | 2 | 3 | 0/9 | exit=3 result={'altitude_ft': 0.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 25.166077, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 51.589824, 'ok': False, 'phase': 'preflight', 'seconds': 1485.668, 'touchdown_fpm': None, 'writes': 7877} |
| msfs-volocity | NV86 | 2 | 3 | 0/17 | exit=3 result={'altitude_ft': 2037.0, 'checklists_done': ['after_start', 'before_start', 'before_takeoff', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in holding_short/', 'lat': 36.132624, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': -115.135511, 'ok': False, 'phase': 'holding_short', 'seconds': 1257.884, 'touchdown_fpm': None, 'writes': 79906} |
| msfs-do31 | UUBW | 0 | 0 | 0/17 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1501.223, 'touchdown_fpm': None, 'writes': 55229} |
| msfs-jetson | UUBW | 0 | 0 | 0/0 |  |
| xp12-alia | KDEN | 0 | 0 | 0/4 | exit=-15 result=missing |

## Recent chains

| Chain | Aircraft | Status | Created | Finished | Error |
|---:|---|---|---|---|---|
| 60 | msfs-midnight | running | 2026-12-29T18:26:52+00:00 |  |  |
| 59 | msfs-joby | running | 2026-12-29T18:16:41+00:00 |  |  |
| 58 | msfs-volocity | running | 2026-12-29T18:15:21+00:00 |  |  |
| 57 | msfs-do31 | running | 2026-12-29T18:07:06+00:00 |  |  |
| 56 | msfs-midnight | failed | 2026-12-29T18:01:51+00:00 | 2026-12-29T18:26:47+00:00 | exit=3 result={'altitude_ft': 0.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 25.166077, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 51.589824, 'ok': False, 'phase': 'preflight', 'seconds': 1485.668, 'touchdown_fpm': None, 'writes': 7877} |
| 55 | msfs-volocity | failed | 2026-12-29T17:54:16+00:00 | 2026-12-29T18:15:18+00:00 | exit=3 result={'altitude_ft': 2037.0, 'checklists_done': ['after_start', 'before_start', 'before_takeoff', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in holding_short/', 'lat': 36.132624, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': -115.135511, 'ok': False, 'phase': 'holding_short', 'seconds': 1257.884, 'touchdown_fpm': None, 'writes': 79906} |
| 54 | msfs-joby | failed | 2026-12-29T17:51:51+00:00 | 2026-12-29T18:16:41+00:00 | exit=3 result={'altitude_ft': 4770.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': -17.674238, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 30.742022, 'ok': False, 'phase': 'preflight', 'seconds': 1486.351, 'touchdown_fpm': None, 'writes': 7835} |
| 53 | msfs-do31 | failed | 2026-12-29T17:41:56+00:00 | 2026-12-29T18:07:02+00:00 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1501.223, 'touchdown_fpm': None, 'writes': 55229} |
| 52 | msfs-midnight | failed | 2026-12-29T17:36:56+00:00 | 2026-12-29T18:01:51+00:00 | exit=3 result={'altitude_ft': 0.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 25.166077, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 51.589824, 'ok': False, 'phase': 'preflight', 'seconds': 1486.716, 'touchdown_fpm': None, 'writes': 7847} |
| 51 | msfs-volocity | failed | 2026-12-29T17:33:01+00:00 | 2026-12-29T17:54:13+00:00 | exit=3 result={'altitude_ft': 2037.0, 'checklists_done': ['after_start', 'before_start', 'before_takeoff', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in holding_short/', 'lat': 36.132624, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': -115.135511, 'ok': False, 'phase': 'holding_short', 'seconds': 1258.037, 'touchdown_fpm': None, 'writes': 79665} |
| 50 | msfs-do31 | failed | 2026-12-29T17:16:50+00:00 | 2026-12-29T17:41:54+00:00 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1500.78, 'touchdown_fpm': None, 'writes': 55122} |
| 49 | msfs-volocity | failed | 2026-12-29T17:11:50+00:00 | 2026-12-29T17:33:00+00:00 | exit=3 result={'altitude_ft': 2037.0, 'checklists_done': ['after_start', 'before_start', 'before_takeoff', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in holding_short/', 'lat': 36.132624, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': -115.135511, 'ok': False, 'phase': 'holding_short', 'seconds': 1259.061, 'touchdown_fpm': None, 'writes': 79719} |
| 48 | msfs-midnight | failed | 2026-12-29T17:11:50+00:00 | 2026-12-29T17:36:53+00:00 | exit=3 result={'altitude_ft': 0.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 25.166077, 'leg_count': 1, 'leg_index': 0, 'legs': [], 'lon': 51.589824, 'ok': False, 'phase': 'preflight', 'seconds': 1485.993, 'touchdown_fpm': None, 'writes': 7862} |
| 47 | msfs-joby | failed | 2026-12-29T17:11:50+00:00 | 2026-12-29T17:51:49+00:00 | exit=3 result={'altitude_ft': 4770.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': -17.631047628673247, 'leg_count': 2, 'leg_index': 1, 'legs': [{'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': 'FVIO', 'index': 0, 'origin': 'FVCP', 'seconds': 1105.806, 'status': 'done', 'touchdown': {'fpm': -15.518534244851757, 'ias_kt': 46.54403039177137, 'lat': -17.631085034526194, 'lon': 30.625786944885476, 'seconds': 1091.491}, 'writes': 43049}], 'lon': 30.625686437177706, 'ok': False, 'phase': 'preflight', 'seconds': 2394.858, 'touchdown_fpm': -15.518534244851757, 'writes': 48152} |
| 46 | msfs-do31 | failed | 2026-12-29T16:51:45+00:00 | 2026-12-29T17:16:50+00:00 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1501.359, 'touchdown_fpm': None, 'writes': 55135} |
| 45 | msfs-do31 | failed | 2026-12-29T16:26:30+00:00 | 2026-12-29T16:51:44+00:00 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1500.041, 'touchdown_fpm': None, 'writes': 55279} |
| 44 | msfs-do31 | failed | 2026-12-29T16:01:24+00:00 | 2026-12-29T16:26:29+00:00 | exit=3 result={'altitude_ft': 377.0, 'checklists_done': ['before_start', 'preflight'], 'checklists_open': {}, 'complete': False, 'error': 'no meaningful no-sim progress for 1200s in preflight/', 'lat': 55.553299, 'leg_count': 2, 'leg_index': 0, 'legs': [], 'lon': 38.150002, 'ok': False, 'phase': 'preflight', 'seconds': 1500.725, 'touchdown_fpm': None, 'writes': 55274} |
| 43 | msfs-volocity | failed | 2026-12-29T16:01:24+00:00 | 2026-12-29T17:11:46+00:00 | exit=-15 result={'legs': [{'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': '3NV1', 'index': 0, 'origin': 'KLAS', 'seconds': 552.58, 'status': 'done', 'touchdown': {'fpm': -121.45843184569823, 'ias_kt': 28.11157369745642, 'lat': 36.08493637978254, 'lon': -115.13628697924065, 'seconds': 538.947}, 'writes': 29904}, {'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': 'NV86', 'index': 1, 'origin': '3NV1', 'seconds': 860.753, 'status': 'done', 'touchdown': {'fpm': -121.48874213158663, 'ias_kt': 28.111626144129794, 'lat': 36.16023058837623, 'lon': -115.13239922277671, 'seconds': 503.1}, 'writes': 26846}]} |
| 42 | msfs-joby | failed | 2026-12-29T16:01:24+00:00 | 2026-12-29T17:11:46+00:00 | exit=-15 result={'legs': [{'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': 'FVCP', 'index': 0, 'origin': 'FVHA', 'seconds': 2284.297, 'status': 'done', 'touchdown': {'fpm': -59.801068841550745, 'ias_kt': 9.966675671520697, 'lat': -17.75164935150222, 'lon': 30.924426707696966, 'seconds': 2270.693}, 'writes': 33854}]} |
| 41 | msfs-midnight | failed | 2026-12-29T16:01:24+00:00 | 2026-12-29T17:11:46+00:00 | exit=-15 result={'legs': [{'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': 'QA-0003', 'index': 0, 'origin': 'OTHH', 'seconds': 914.773, 'status': 'done', 'touchdown': {'fpm': -43.104214811712, 'ias_kt': 41.74513611967467, 'lat': 25.379630397077513, 'lon': 51.63248314946236, 'seconds': 900.731}, 'writes': 46583}, {'checklists_done': ['after_landing', 'after_start', 'after_takeoff', 'approach', 'before_landing', 'before_start', 'before_takeoff', 'cruise', 'descent', 'preflight', 'shutdown'], 'checklists_open': {}, 'destination': 'QA-0004', 'index': 1, 'origin': 'QA-0003', 'seconds': 1695.473, 'status': 'done', 'touchdown': {'fpm': -42.98253733969245, 'ias_kt': 41.740799874759595, 'lat': 25.134632425173596, 'lon': 51.5754030378863, 'seconds': 876.482}, 'writes': 43338}]} |

## Most repeated airport failures

| Airport | Failures | Attempts |
|---|---:|---:|
| 3NV1 | 13 | 14 |
| FVLA | 3 | 3 |
| FVCP | 2 | 8 |
| OTBD | 2 | 6 |
| FVCE | 2 | 3 |
| QA-0007 | 2 | 2 |
| NV34 | 1 | 2 |
| NV48 | 1 | 2 |
| QA-0005 | 1 | 2 |
| QA-0006 | 1 | 2 |
| RU-10118 | 1 | 2 |
| CD49 | 1 | 1 |
| K00V | 1 | 1 |
| NV38 | 1 | 1 |
| QA-0008 | 1 | 1 |
| QA-0009 | 1 | 1 |
| RU-0180 | 1 | 1 |
| RU-0181 | 1 | 1 |
| RU-0193 | 1 | 1 |
| RU-0223 | 1 | 1 |
