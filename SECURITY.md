# Security Policy

## Supported Versions

Security and safety-critical fixes are applied directly to the `main` branch.

| Version | Supported |
| :--- | :---: |
| `main` (`>= 1.0.0`) | Yes |

## Scope

While this repository is a research and engineering simulation suite, we take
security seriously across its local web server (`visualization/web/server.mjs`),
REST endpoints (`/api/scenarios`, `/api/fsw_step`), and C99 flight-software
bridge (`embedded/fsw_sil_daemon.c`):

- **Path Traversal Prevention:** Scenario IDs are strictly restricted to
  `^[a-zA-Z0-9_-]{1,64}$` and canonicalized within `scenarios/`.
- **Memory Safety:** Flight software under `embedded/codegen/` and
  `embedded/fsw_sil_daemon.c` prohibits dynamic heap allocation (`0 malloc/free`)
  and validates input vector lengths strictly (`136` doubles in / `103` out).
- **Local Binding:** `server.mjs` is intended for local workstation execution
  (`localhost:8765`), not public internet exposure.

## Reporting a Vulnerability

Please **do not** open a public GitHub issue for security vulnerabilities.
Instead, use GitHub's **Private Vulnerability Reporting** ("Security" tab ->
"Report a vulnerability") or contact the maintainer directly. Please include
reproduction steps and affected file paths; we will acknowledge reports within
72 hours.
