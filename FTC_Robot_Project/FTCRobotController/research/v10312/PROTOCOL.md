# Frozen V10.3.12 protocol

Before examining new scores, fix the following comparisons. Original recorded sessions are diagnostic replay only. New random seeds cannot create independent hardware evidence.

* Use 120 new scenario seeds 12000–12119, six load families crossed with two latency regimes. Compare PI, original split damping, undamped split, quantization-aware damped split and a persistence gate. Only compare on paired complete cases, report any stops separately. Bootstrap whole scenarios. Primary outcome is tracking RMSE after 7 s. Secondary outcomes are total voltage variation, innovation coverage and post-load error. A joint improvement requires lower mean RMSE and variation with both 95% paired upper limits below zero. Do not tune on these outputs.
* Gate only when estimated fast offset exceeds 65 RPM in magnitude and agrees with speed error for at least 0.20 s. Apply both trim and damping only while gated. No threshold search.
* Evaluate geometry on complete coupled sessions. Use synthetic candidate designs for information gain only.
* Compare four arc families at time scales 1, 1.15 and 1.30. Choose objective-specific plans using development draws 13100–13111. Evaluate frozen plans and all baselines once on draws 14100–14123, each crossed with both coupling hypotheses. Ranking is conditional on specified weights.
* Compare hypothetical finite-horizon policies using common random draws. No field, ball, electrical, actuator or scoring parameter is a competition recommendation. Treat shadow logging as an offline schema only.
