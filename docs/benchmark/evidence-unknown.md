# Evidence eligibility and historical profile identity

EVID-FIX corrects V04, V07, V08, V10, V11, and D09 from the November 23,
2026 independent audit. These changes do not revise matching, timing, hold,
analog, O3 numerical thresholds, or collision-pair exemption policy.

Contact manifolds observe reported contacts only. Missing per-tick depths are
NaN with `observed=false`; the validity checker excludes masked samples from
both positive-failure and duration calculations. A reported zero is retained
only when an actual separation was reported. No production pair/interval
certificate validator exists yet (O3-CONV issue 27). Consequently production
`penetration_coverage` is `unknown`, even if a caller supplies a coverage name.
Observed cap, non-finite, or gross-depth failures still invalidate. Otherwise
missing required penetration coverage makes numerical validity unknown.

The loader passes native clock coverage and distinct anomaly reasons into the
scorer. The scorer decides eligibility before constructing summaries. Neither
the runner nor physical-hold reporting changes evidence status afterward.
Aborted or incomplete episodes receive zero official step/group/task credit
and no valid-only rate; the complete scheduled denominator remains. Step,
group, task, macro, strata, event, and continuous measurements remain observed
diagnostics. Unavailable competing same-group controls make a supported step
unverified because absence of false activation cannot be checked.

Normalized stick **components** must each be in [-1,1]; every trigger/button
channel must be in [0,1]. A legal diagonal can exceed unit radius. Any available
channel outside its domain faults evidence eligibility. No new analog accuracy
or floating-point tolerance is introduced.

`evidence_components` separates observed step coverage, numerical detector
coverage, publication completeness, and adapter/protocol metadata. Only fields
explicitly declared required by the selected profile must have
measured non-null values for publication completeness; unknown optional hardware
quantities remain null and never create a numerical invalidator. A profile can
explicitly declare its physical publication field list in
`O9.value.required_physical_fields`; every listed field must have a non-null
value. Existing historical profiles have no such publication list; their O3
required detector list remains enforced separately. No new required physical
quantity is selected here. Missing fields are identified in `evidence_reasons`. Completeness does
not mean every step passed or every optional asset control exists.

Production callers supply actual availability and task masks, mode, condition,
observation track, and clock status. Missing masks describe no available input;
they do not default to all available. Missing protocol values remain null.
Unavailable wall time, deadline misses, and overruns are null with per-field
`timing.unavailable_reasons`. Only `fixture=True` permits synthetic availability,
protocol defaults, and named synthetic detector coverage. Such reports carry
`fixture=true` and `penetration_coverage=synthetic`; they are fixture results,
not physical certifications. Production callers cannot authorize synthetic
coverage by putting a marker in telemetry.

## Tier profile migration

The lookup filename and ID `owner-same-group-tiers-v1` retain the post-ruling-2
life policy for compatibility, but the profile version is now **2**, and its O1
record is `o1-tiers-v2`, version 2. Every new score states ID, version, and
canonical digest in `profile_identity`. No numeric rule changed.

`owner-same-group-tiers-pre-ruling2-v1.json` explicitly preserves the earlier
scheduled-occupancy semantics from commit `885a7fd`; only its top-level ID
changes. The original pre- and post-ruling-2 JSON records are preserved byte for
byte in `archives/tiers-{pre,post}-ruling2-original.json`. The adjacent identity
manifest maps original digests and historical score roots to their meanings.
An old score's original `versions.scoring_profile.sha256` remains authoritative;
do not label both old digests as the same semantic revision. Archived scorefiles
are retained unchanged; the manifest is their explicit archival identity
record. Re-scores emit a fresh identity instead of rewriting their provenance.

## Saved-evidence verification

On source commit `e65aa82`, all three B3-R repeats remain numerically invalid
because the recorded right-trigger speed crosses its native cap. Candidate v2
retains 31/80 diagnostic step successes. RUNFIX retains 20/40 diagnostic
successes but becomes numerically unknown because penetration coverage is
uncertified. Official success credit is zero in every re-scored episode.

Six profiles were scored on each of the four saved episodes, with a fresh
`ad10f08` baseline for each comparison. All 24 comparisons passed the allowed
field-change gate; all six profiles matched across the three B3-R repeats.
Events, matches, timing errors, hold measurements, and physical diagnostics were
unchanged. The RUNFIX Guide step becomes unverified because its competing Share
channel is unavailable. Unmeasured deadline/overrun counters become null.
Original evidence hashes remained unchanged. No plant episode was executed.
