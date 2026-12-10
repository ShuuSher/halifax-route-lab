# HRM posted speed limits — data audit and non-destructive upgrade plan

**As of December 9, 2026.** This audit documents the authoritative data requirements. It does **not** imply that the road graph's OSM speed tags have already been replaced with verified municipal signs, or that posted limits measure actual average travel speed.

## Municipal layer

The Halifax Regional Municipality **Neighbourhood Speed Limit** layer is available at:
https://services2.arcgis.com/11XBiaBYA9Ep0yNJ/ArcGIS/rest/services/Neighbourhood_Speed_Limit/FeatureServer/0

According to the layer metadata, it is a line feature layer with `OBJECTID`, `STR_NAME`, `FULL_NAME`, `ST_CLASS`, `SPEED`, `REVIEW_STAT` and `DATE_EFFECTIVE`. Codes:

| REVIEW_STAT | Interpretation | Safe candidate treatment |
|---|---|---|
| R_40 | 40 km/h approved and installed | Require SPEED=40 and DATE_EFFECTIVE not in future |
| D_50 | 50 km/h default and in review | Candidate only if SPEED=50; not necessarily a signed segment |
| NON | 50 km/h assessed and not reduced | Candidate only if SPEED=50 |
| NA | Not applicable to neighbourhood reductions | Do not infer any posted speed |
| LSNUR | Local street not under review | Do not infer any posted speed |

The dataset is **not** guaranteed to cover every limit, regulatory sign, conditional restriction, special zone, ramp or highway. HRM traffic-study speed percentiles are not ordinary mean journey speeds, and the NSRN authoritative road-centreline geometry is not a speed-probe dataset.

## Proposed conservative matching

1. Download the complete FeatureServer layer in GeoJSON pages; retain retrieved timestamp, status, dates, geometry, unique IDs and source URL.
2. Use the existing frozen `data/halifax_region_graph.json` snapshot without overwriting it.
3. Group directed OSM edges by physical segment ID. Match municipal polylines to OSM geometry in metres, using street-name agreement, high spatial overlap, angle compatibility, and unambiguous speed status.
4. Require installed status for a 40 km/h reduction and check the effective date against the chosen comparison date. Keep conflicting old OSM maxspeed values for review rather than silently changing them.
5. Produce a candidate CSV and manual exception report first. Never auto-apply low-confidence matches, municipal statuses NA/LSNUR, or ambiguous multi-speed edges.
6. Independently test Dijkstra versus A*, selected routes, old-vs-new time predictions, and the impact of any officially confirmed limit corrections on the IA calibration-validation partition.

A **standalone Python audit toolkit** has been prepared alongside the project work for these comparisons. In the current environment, the code runtime could not retrieve the full municipal GeoJSON layer; therefore **no actual municipal-to-OSM coverage statistics or speed changes have been verified**.

## Experimental speed-and-signal model is different

The optional `Experimental fit · speeds + signals` option in this PR uses **road-time factor 0.90719196 and a 14.63408534 s tagged-signal correction**, derived from a provisional dataset. It is an **effective travel-time calibration**, not official legal speed data and not a measured speed for each road segment. The original Basic model is unchanged.

## QA status

- Speed-profile helper tests: **4 passed** locally.
- Municipal layer candidate-matching synthetic tests: **10 passed** locally.
- Frozen graph synthetic smoke test: all **27,481 physical segments / 49,467 directed edges** processed, without graph mutation.
- Real full municipal speed-match coverage: **not yet computed** (feature download inaccessible in this runtime).
- Served-browser integration test: **not yet performed**.
- The frozen OSM snapshot predates later municipal layer edits; apply effective-date checks before retrospective comparisons.

**Do not merge as 'officially calibrated road speeds' without reviewed source matches, a functioning browser smoke test, and independent prediction validation.**
