# Hardware characterization | 2026-12-12

[Research index](CURRENT_STATE.md) · [Architecture](ARCHITECTURE.md) · [Test protocol](TESTING_PROTOCOL.md)

**Update: the team reports a transfer hardware change. No powered use approved.**
The installed replacement model, gear ratio, encoder and external transmission are unverified. The earlier HD Hex plan is a hypothesis. Block all historical feed commands, durations, current limits and distance targets on the replacement. Confirm the mechanical
configuration with the builder before implementing any powered replacement test.
The installed V10.3.9 lab assumes the historical transfer. It has no hardware-profile
interlock. Do not run its transfer commands on the replacement.

## Configuration register

| Identity | Evidence | Assembly | Open questions |
|---|---|---|---|
| `transfer-core-01` | Historical only, superseded per team report | REV Core Hex REV-41-1300, integrated 72:1 gearbox | External transmission, direction, actual loaded travel and stopping distance |
| `transfer-hd-direct-candidate` | Planned only | Likely REV HD Hex REV-41-1291 without gearbox, direct coupling provisionally 1:1 | Confirm exact motor, coupling, overall ratio, roller geometry, torque margin and encoder sign. Assign a new identity if gearing changes. |
| `flywheel-hd-01` | Team report | One REV-41-1291 drives two approximately 4-inch green wheels and metal discs on a common shaft | Assume 1:1 only for provisional interpretation. Verify shaft ratio, effective diameter, disc masses, radii and slip before estimating inertia or energy. |

The flywheel and prospective transfer have independent profiles even if their motor
part numbers match. [AdvancedSettings](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/AdvancedSettings.java) and
[HomeShotRoutine](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotRoutine.java) use 28 counts/rev for flywheel
speed. Interpreting motor RPM as wheel RPM depends on confirming the ratio.
No hardware map, SDK motor type, preference, gains or limits were changed.

### Manufacturer ratings and derived comparisons

Nominal 12 V values at the respective assembly outputs from REV's
[Core Hex specification](https://www.revrobotics.com/rev-41-1300/) and
[HD Hex without gearbox specification](https://www.revrobotics.com/rev-41-1291/).

| Quantity | Core Hex output | Bare HD Hex shaft |
|---|---:|---:|
| Free RPM | 125 | 6000 |
| Encoder counts/rev | 288 | 28 |
| Degrees/count | 1.25 | 12.86 |
| Stall torque, N·m | 3.2 | 0.105 |
| Stall current, A | 4.4 | 8.5 |

With direct coupling the candidate has 48× the nominal free speed, 3.28% of the
rated stall torque and 10.29× the angular step. Free speed and stall are different
endpoints. Neither gives an operating target, safe current, loaded torque or feed
distance. A faster bare motor can have less ability to start the loaded mechanism.
If torque margin or resolution is inadequate, reconsider mechanical reduction with
the builder before pursuing software tuning. Filtering cannot recover missing counts.

## Preserved data boundary

The local, separate pre-replacement archive is
`%USERPROFILE%\Documents\FTC-CoreHex-31552803.zip`. SHA-256 is
`31552803c9225b5401cce58d153337552df34309b9c8f5a28197f25f468cf27e`.
Verified ZIP CRC, all manifest hashes and equality with the canonical raw tree.
The 396 CSVs and 18 ZIPs include every entry in the original recovery and V10.3.8
snapshot, plus ten V10.3.9 files. The latter have sample suffixes 1919496321 and
1984161657. Inclusion does not establish performance or independently prove which
hardware was mounted in each historical run. Keep unrelated experiments and
uncertain configurations labeled separately. Do not combine nested exports as new trials.

Use file path and SHA-256 from this manifest for the pre-change cohort. Before
removal, preserve additional Core Hex sessions with a new dated manifest and
record the actual changeover time and builder confirmation. Never overwrite the
frozen copy. Future runs should record transfer and flywheel configuration IDs,
ratio, encoder basis, calibration revision and software commit alongside sample
names and checksums. The same Hub serial and controller version can span hardware
changes. Exclude unknown configurations from pooled motor fits.

## Independent transfer controller proposal | design only

1. **Configuration.** Require motor SKU, counts per reference revolution C, reference
   shaft, ratio G in reference revolutions per mechanism revolution, sign s = ±1,
   effective travel per mechanism revolution L (mm/rev), sensor validity, load
   characterization, calibrated limits and approval revision. Unknown required
   values inhibit actuation. With Core Hex output as reference, C = 288 already
   includes the gearbox. Never multiply by 72 again. For bare HD Hex, C = 28
   and G = 1 only if directly coupled.
2. **Measurements.** For signed count change Δn and measured interval Δt seconds,
   mechanism rotation q = s Δn/(C G) revolutions, angle = 360q degrees, RPM =
   60q/Δt and travel = Lq mm. Travel assumes verified geometry and no slip.
   Log raw position, timestamps and velocity separately from estimates. One count
   over 65 ms corresponds to about 33 RPM for Core Hex versus 330 RPM for bare
   HD Hex at G = 1. This example concerns finite differences, not SDK velocity
   quantization. Compare timestamped window-slope estimates with SDK velocity
   and a low-pass filter. Evaluate latency, bias, false zeros and reversal behavior.
3. **Control structure.** Keep the transfer actuator independent of flywheel PI.
   A bounded displacement request can supply a velocity reference to an inner
   speed loop. Compare with velocity-only control using independent travel error,
   settling, overshoot, slip and current. Use encoder position for displacement
   rather than integrating delayed filtered speed. If justified by measured data,
   convert a bounded voltage request to duty using fresh valid battery voltage,
   with saturation, anti-windup and rate constraints specific to the new assembly.
   No starting gains, speed, duty, distance or timing values are approved.
4. **Fault handling.** Separate invalid/stale sensors, low voltage, overcurrent
   and suspected mechanical obstruction. Consider sustained current plus inadequate
   signed progress relative to commanded motion, accounting for acceleration,
   count quantization and measurement age. A single zero-count interval cannot
   establish a jam. Keep hard electrical guards independent of filtered jam logic.
   Require stop and inspection on fault, with no automatic retry or reversal.
   Retain readiness, operator release, shutdown, standstill and cooldown requirements.
5. **Migration gate.** [HomeShotSequence](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotSequence.java) requests
   full power, the routine sends that command directly, and [HomeShotLab](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HomeShotLab.java)
   persists `approvedCapMs` without a hardware identity. None is transferable.
   Invalidate prior approval on a profile change. Never inherit full duty, duration,
   current thresholds, displacement targets, velocity limits, jam thresholds or
   thermal assumptions. Preserve existing system-wide constraints and require
   separate configuration-specific characterization and builder approval.
   Until the mechanics are confirmed, restrict research to offline feasibility,
   archived data review and configuration design. Defer extensive Core Hex tuning.
