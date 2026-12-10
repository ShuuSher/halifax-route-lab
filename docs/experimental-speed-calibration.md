# Experimental travel-time profile

The published simulator's original model remains the default. An optional **Experimental fit: speeds + signals** profile is based on Stage 3 calibration of 69 provisionally matched Halifax route-direction observations.

- Road driving-time factor **a = 0.90719196**. Effective modelled cruising speeds are v/a, **not** revised posted legal limits or measured individual road speeds.
- Tagged traffic-signal correction **ell = 14.63408534 s** per eligible signal arrival, excluding the destination.
- Fixed-route equation: T(P) = a sum[3.6d_e/v_e] + ell N_signal(P). Disruptions scale the driving portion. Selecting a fastest route recomputes the chosen route under these new costs.
- Calibration-only leave-one-route-pair-out MAE for fixed reconstructed paths: **51.26 s** speed+signals, **55.04 s** signal-only, **115.36 s** uncorrected. These comparisons do **not** independently validate dynamically reoptimized website routes.

**Research status:** Source PDF durations have not been authenticated against original timestamped GPS logs; route matching is largely driver-reported visual comparison. Never describe these model coefficients as verified legal speeds, live traffic, or fully validated road-segment travel times.

The following government sources can support a future segment-by-segment speed-limit audit:

- [HRM Neighbourhood Speed Limit](https://services2.arcgis.com/11XBiaBYA9Ep0yNJ/ArcGIS/rest/services/Neighbourhood_Speed_Limit/FeatureServer/0). Status R_40 means 40 km/h *approved and installed*; other statuses must not be treated as a 40 km/h limit. A spatial road match and effective date are essential.
- [HRM Traffic Studies](https://services2.arcgis.com/11XBiaBYA9Ep0yNJ/ArcGIS/rest/services/HRM_Traffic_Studies/FeatureServer/0). Includes dated studies and 85th-percentile speed data, which are **not** typical journey speed averages.
- [Nova Scotia Road Network](https://data.novascotia.ca/Roads-Driving-and-Transport/Nova-Scotia-Road-Network-NSRN-/484g-adjn). Geometry/classifications, not time-dependent observed driving speeds.

This change deliberately **does not** overwrite the frozen OSM graph's speed tags, infer legal speed-limit changes from area-wide assumptions, or claim to have ingested the complete municipal layer. That requires a separate spatial matching and audit step.

Run pure model checks with `node --test speed-profiles.test.mjs`. Keep the original model available to reproduce prior IA results.
