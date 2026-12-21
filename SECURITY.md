# Security policy

rii is a simulation-only experiment. It flies no aircraft, and nothing in it is meant to be deployed to a real fleet.
Its delivery path (mutual TLS, signed orders, health gates, rollback) is the part that is worth attacking and worth
reading: what it protects, what it does not and how it is tested is in [`docs/security.md`](docs/security.md), and the
wider list of what was not verified is in [`docs/limits.md`](docs/limits.md).

## Reporting a vulnerability

Please report it through GitHub's private vulnerability reporting for this repository (the Security tab, "Report a
vulnerability"), not in a public issue. Say which commit you looked at and how to reproduce the problem. This is a personal
project: there is no promised response time, but a report is read and answered.

Supported version: the `main` branch.
