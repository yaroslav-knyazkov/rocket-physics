"""The single source of `CURRENT_SCHEMA_VERSION` (§5.1): every `Scenario` carries this value, and
a result's `provenance.schema_version` records which version produced it — a stale golden file
built against an older schema fails loudly instead of silently comparing apples to pears.

Version 2: the flight is the vector point mass; a stored trajectory has the columns
`(pos, vel, mass)` instead of `(x, y, h, V, theta, psi, mass)`."""

CURRENT_SCHEMA_VERSION = 2
