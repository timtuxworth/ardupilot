# Mission storage prototype

## Acceptance criterion for internal storage

**Legacy-representable missions must incur zero additional persistent storage overhead.**

For every mission that the legacy format can represent exactly, the new
implementation must be able to store the same commands in the same order
using at most `4 + 15 × N` bytes, where N includes the home record. Count
all mandatory headers, indexes, checksums, alignment, reserved space and
allocation overhead. The bound applies per mission, including short missions
and the worst case, regardless of the average savings across a test corpus.
Measure firmware size and RAM separately.

An existing valid mission must survive a firmware upgrade without a rewrite
or re-upload. Preserve its stored values, including values already quantised
by older firmware. Precision discarded during an earlier upload cannot be
recovered. Keep the legacy writer available for new missions that fit the
legacy representation. An edit history must not leave persistent overhead
that reduces achievable legacy capacity.

## Compatibility across firmware changes

Legacy firmware locates record i at byte offset `4 + 15 × i`. Packing
consecutive records 14 bytes apart breaks that contract. Keeping one byte
of padding preserves the stride but saves no space, and the field layout
must still match. Never label an incompatible layout with the legacy
`0x65AE` header. A distinct version prevents old readers from interpreting
the wrong bytes, but existing firmware clears an unrecognised mission.

For two-way compatibility, keep the original header, home location, record
layout and stride for every legacy-representable mission, including after
editing it. Test by uploading on old firmware, booting and editing on new
firmware, then booting old firmware and downloading the edited mission.
Also test an upgrade and downgrade with no edits. Compare non-home records
and the count, allowing home to be refreshed normally.

Any future compact format or extension requiring different interpretation
needs a separate compatibility decision. A reader for legacy data only
solves the upgrade direction. Do not automatically convert a legacy mission
on boot or on an ordinary edit.

## LOITER_TURNS extension (SITL prototype)

The original header and all 15-byte records remain readable by old firmware.
The legacy turn count, scaled radius, direction and exit flags are written
as before. If the decoded turn count and radius match the uploaded floats
exactly, that item requires no extension. The prototype accepts finite
turn counts from 0 through 255 and signed radii up to 65,535 metres in
magnitude. Existing vehicle limits and default radius behaviour still apply.

When needed, the last 18 bytes hold a packed footer with four magic bytes
(`LTR1`), a 16-bit format version, 16-bit mission and entry counts, and
two CRC32 values. Each preceding 10-byte entry contains a 16-bit mission
index and the two original floats. Entry zero lies immediately before the
footer. Indices increase towards lower addresses. The first extended item
costs 28 bytes, each additional item costs 10. On Plane SITL the first
extension reduces capacity from 655 to 654 total records.

The first CRC covers active legacy records in mission order excluding home,
then the count including home. The second covers entries in index order
and the footer up to its last CRC. Both use ArduPilot crc_crc32 with seed
zero. Startup ignores malformed or corrupt extensions. An observed change
to the legacy mission invalidates all extensions, including those for
unchanged commands. A verified stale footer outside the active records
is retired so undoing the edit later cannot reactivate it.

An identical rewrite by legacy firmware is indistinguishable from no edit.
For example, uploading 1 turn at -370 m on old firmware can leave a prior
1.5 turns at -375.5 m active on upgrade. CRCs detect changed bytes, not
user intent. Keep the same storage backend and size across versions. An
extension is located relative to the end of that area. Changing its size
can orphan the extension. Writes are not atomic across power loss.

Run `Tools/autotest/mission_storage_compat.py OLD_PLANE NEW_PLANE` with
MAVLink 2 enabled. The test launches each executable on SITL instance 71
in the same temporary directory for each backend. It tests internal and
64 KiB SD storage, including the identical-rewrite limitation. The SD case
also flips a bit in an extension and verifies legacy recovery.

## Evaluating 14-byte waypoints

A two-byte slot header and a 12-byte packed location consume 14 bytes when
the packed parameter word (`p1`) is zero. Adding a two-byte word costs 16
bytes. Plane packs acceptance radius and pass-by distance into that word.
Copter uses it for waypoint delay. A waypoint with no delay on Plane can
therefore still require the larger encoding.

For a mixture of these two record sizes, each 14-byte item saves one byte
and each 16-byte item costs one extra byte. The savings must cover both
the larger records and any extra metadata. A separate two-byte offset per
14-byte item alone would bring its cost to 16 bytes.

A compact format can meet the criterion as an **optional** alternative.
Compute its complete footprint before committing to it. Retain the legacy
layout whenever the alternative exceeds the bound or the size is unknown.
Do not require a second complete copy in internal storage to keep using a
legacy mission. The prototype currently uses the 15-byte layout.

## Capacity example and verification

Plane SITL has 9,842 bytes of mission storage. A four-byte header and 655
records use 9,829 bytes, leaving 13 bytes. Record zero is home, leaving
654 mission commands. A hypothetical 16-byte layout for those 654 commands
would need 10,483 bytes including a 15-byte home and the same header.

For an illustrative eight-byte precision extension, replacing a compact
waypoint with a 15-byte loiter plus its extension costs nine bytes. At 655
total records, at most 74 such loiters fit alongside 580 compact waypoints
and home, assuming no extra metadata. This is a size estimate, not a
supported encoding or a measured result.

Verify the bound for each storage layout with empty, short, mixed and
maximum-length missions. Include all-zero and all-nonzero waypoint parameter
words, legacy loiters, 16-bit command IDs, and replacement followed by
reversion to legacy values. Check the stored footprint, mission count and
downloaded values after reboot. Verify that the first excess item is
refused without corrupting the stored mission. Plane's
`MissionInternalCapacity` test covers the basic waypoint capacity case.
