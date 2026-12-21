# Security

What is protected and how, what is not, and how to rotate a key. Every claim names the test or the log that shows it; what was
not run is said to be not run. The wider list of what the repository does not do is [`limits.md`](limits.md).

Scope: this is a simulation-only experiment. The code is written as if the network were hostile, but it has had no outside
review and no penetration test, and nothing here is a statement that it is safe to fly a real aircraft with it.

## Who can do what

Assets: what runs on a drone (release, model, scenario, gate; in flight, its behaviour), the record of what a drone did
(reports, events), and the operator's authority to say what runs where.

| Who | Without the work below could | Now |
|---|---|---|
| Someone on the network | read and rewrite every request, read telemetry, take over a brain by publishing on its Zenoh keys | cannot connect to an agent or a Zenoh link without a certificate of the fleet's CA; what is on the wire is encrypted |
| A compromised hub | write any record for any drone, serve any bytes, push commands, speak for any device | holds a certificate that may only do what a hub's name may (below); its records are signed, so it cannot alter or invent one; a drone checks every release by its full SHA-256 |
| A compromised drone | all of the above, with the old shared token (before this work) | may fetch releases and records and write its own record and report; cannot call another device's routes; cannot publish under another brain's Zenoh keys |
| A stolen laptop | everything | everything: see "What is not protected" |

## Layers

1. **Transport: mutual TLS** (rustls, `ring` provider; crate `fleet/rii-tls`). Every agent listens on HTTPS and demands a
   client certificate chained to the fleet's CA. The CLI, the agents among themselves and `rii-ui` all use one client builder
   (`rii_tls::Tls::http` / `client_builder`), which speaks `https` only: there is no plain-HTTP client in the fleet any more.
2. **Authorization by certificate name.** The certificate's common name is the device name, and the agent decides on the name
   alone (`may` in `fleet/rii-agent/src/lib.rs`, unit test `a_certificate_name_decides_what_a_caller_may_do`):
   - `operator` (the CLI): every route;
   - `ui` (`rii-ui`, `brain --role watch`): `GET` and `HEAD` only;
   - a device `X`: `GET /cache/...`, `GET` and `PUT /desired/X`, `PUT /reports/X`; nothing else, in particular nothing on
     another device's routes.
3. **Signed commands, records and reports** (stage 1, unchanged; `fleet/rii/tests/trust.rs`, 12 tests, and the unit tests of
   `rii-proto::trust`). A command that changes a device carries an `x-rii-command` signature of the operator's ed25519 key over
   device, fleet, method, path, query, body hash, expiry and a nonce. A desired record is signed by the operator and carries the
   full SHA-256 of the release and the model; a report is signed by the device's own key. So a certificate alone does not let
   a hub, a drone or the UI change another drone: the second check is the key, not the transport.
   **A model** has two hashes in the chain, not two signatures. The signed record carries the whole SHA-256 of the model's
   manifest; the manifest carries the whole SHA-256 of the network (and of the golden frames). The drone checks each one before it
   uses the bytes, and the model's name in the id against the manifest's own name. Chosen over a second, operator signature on the
   manifest because the record already has the key, the device, the fleet, the expiry and the generation, so a manifest cannot be
   replayed on its own or aimed at another device, and a second signature would be a second path to keep right (a key, a format, a
   revocation). The cost: a manifest cannot be installed without a record that names it. Attacks that are tested and stopped, with
   the check taken out in each case showing the test fail (`fleet/rii/tests/trust.rs`): a record that is unsigned or signed by a
   stranger, an edited manifest, a swapped network under the right manifest, and a manifest whose hash matches but whose id names
   another model (`docs/detector.md`, "Delivering a model").
4. **Zenoh (the brains' plane): TLS, mutual authentication and access control** (`fleet/brain/src/net.rs`, config built in
   `rii_tls::zenoh::access_control`). Links to another machine are `tls/...` with a certificate on both sides; default is
   deny. A brain `dN` may publish only under `rii/swarm|telemetry|event/dN`, a hub `hub-X` only under its own site key, `rii/control/*` only the
   `operator` may publish, and `ui` may not publish at all. The default stays localhost, plain, no multicast; a plain
   endpoint that is not loopback is refused; `--zenoh-open` needs a certificate.
5. **Mission control's own page** is unchanged: `127.0.0.1`, `Host` check, `Origin` check on every POST, no login
   (`limits.md`). Behind it, `rii-ui` is a TLS client of the fleet with the `ui` certificate (read only on the HTTP side); the
   operator actions the page offers run the `rii` CLI, which uses the `operator` certificate of the same machine.

The shared bearer token is gone: `--token`, `RII_TOKEN`, `token_env`, `bearer_auth` and the constant-time comparison were
removed, and no payload is given a TLS key of its own (an agent gives its payload `RII_TLS_DIR`, the folder of the agent's own
certificate, so that a brain under an agent speaks Zenoh as that device; see "What is not protected").

## The tests

| What must be refused | Test |
|---|---|
| a client with no certificate; a certificate of another CA; an expired certificate; plain HTTP | `a_caller_without_the_certificate_of_the_fleet_does_not_get_in_and_one_with_it_may_do_only_what_its_name_allows`, `fleet/rii/tests/fleet.rs` |
| the `ui` name writing; a device calling another device's routes | the same test (403) and `a_certificate_name_decides_what_a_caller_may_do` |
| a Zenoh peer with no certificate, or a plain one, or `ui`, or a drone publishing another drone's key; and the same drone's own key being heard | `on_tls_links_a_device_can_put_only_under_its_own_keys_and_the_ui_and_a_stranger_cannot_put_at_all`, `fleet/brain/src/net.rs` |
| a Zenoh link off this machine that is not TLS | `a_zenoh_link_that_leaves_this_machine_is_tls_or_it_is_not_made` |
| the access control naming other keys than the brain publishes on | `the_keys_of_the_access_control_are_the_keys_the_brain_publishes_on` |
| certificate names that escape the folder; certificate carries the name; key mode 0600 | `a_certificate_carries_the_device_name_and_its_key_is_private`, `fleet/rii-tls` |
| unsigned, stranger-signed, other-device, expired, replayed, rewritten orders, wrong archive | `fleet/rii/tests/trust.rs` (stage 1) |

Each of the new tests was also run with its protection switched off, to see it fail; the results are in the notes of the work
and in the commit that added the test. A test that cannot fail proves nothing.

Not run: `scripts/fleet-box.sh` and `scripts/swarm-box.sh` need a Linux machine with Gazebo and PX4, which the development
machine does not have. Their TLS parts are written with the same commands that `scripts/local-fleet.sh` and
`scripts/swarm-local.sh` run, and are checked with `bash -n` only.

## How to set it up

`rii pki init <dir>` makes the CA (a key and a certificate, ECDSA P-256; refuses to replace an existing CA).
`rii pki issue <dir> --out <out> [--host H] [--days N] NAME...` makes one folder per name, `<out>/<NAME>/` with `ca.crt`,
`NAME.crt`, `NAME.key` (mode 0600). The certificate has the subject names `NAME`, `localhost`, `127.0.0.1` and each `--host`.
A name is a plain word (letters, digits, `-`, `_`, `.`); `ca` and names that escape the folder are refused. The names
`operator` and `ui` are roles, every other name is a device. An agent refuses to start with a role name. The scripts do all of
this under `out/`: `scripts/local-fleet.sh up` keeps the CA in `out/rii/ca`, and each device gets only its own folder.
`rii` and `rii-ui` read the folder in `RII_TLS` (`tls_dir_env` in `fleet.toml`); an agent or brain reads `--tls-dir` or
`RII_TLS_DIR`.

## What is not protected

- **Keys are files.** The CA key, the operator key and every device key are files (mode 0600; the agent refuses a key that is
  group- or world-readable). No TPM, no secure element, no HSM. Anyone who can read a device's folder is that device.
- **The laptop holds the operator key and the CA key.** A stolen or compromised laptop can sign any release and issue any
  certificate until the fleet is re-keyed. This is the largest single risk and nothing here lowers it.
- **No revocation list.** A certificate is good until it expires (90 days by default; `--days`). To drop one device, or after a
  leak, re-key (below). The agents' operator key list is a file too, changed by restarting the agents.
- **A payload shares its agent's identity.** The agent hands a brain the folder of its own certificate, so code that runs on
  a drone can talk to the fleet as that drone. That is the same trust that already lets it fly the drone; it cannot act as
  another drone. A payload that is not trusted that far would need a certificate of its own, which is not built.
- **Hosts.** The certificate carries `127.0.0.1` and `localhost` so that a fleet on one machine works; so on one machine
  one device's certificate is also accepted as the server of another device (client authorization is by name, the server check
  is by address). Across machines, `--host` pins the address.
- **Availability.** A flood of connections is limited by a 10-second handshake timeout and nothing else. A hub can still
  withhold records or serve an old one that has not expired (`limits.md`).
- **The page.** `rii-ui` has no login (`limits.md`), and whoever uses the `operator` certificate on that machine is the operator.
- **No outside review.** No one but the author has looked at this; the rustls, rcgen and Zenoh code it relies on has not been audited here.
- **A patched Zenoh TLS link.** `fleet/vendor/zenoh-link-tls` is zenoh-link-tls 1.10.2 with upstream's fix for a data race (eclipse-zenoh/zenoh#2557, fixed by #2910, not yet in a release) backported. Drop it when a zenoh release containing #2910 is out (`fleet/vendor/zenoh-link-tls/README.rii.md`).
- **Clocks.** Certificate and record expiry use the device's clock.

## How to rotate a key

- **One device key** (`device.key`, signs reports): remove `<root>/device.key`, start the agent (it makes a new one), then
  `rii enroll <device> --pubkey <hex>` with the key the device printed (`rii-agent identity <root>`).
- **One certificate** (leaked or expired): `rii pki issue <ca> --out <out> NAME`, copy the folder to the device, restart the
  device. The old certificate remains valid until it expires; if it must stop at once, re-key the CA.
- **The CA** (after any leak of a CA key or of a certificate that must stop working): `rm -r` the CA folder, `rii pki init`,
  issue every certificate again, replace every device folder and restart every agent and brain together. Everything signed by
  the old CA stops working at once; that is the revocation there is. `scripts/local-fleet.sh down` and `up` do it for the local fleet when the state is removed.
- **The operator key**: `rii keygen <new>`, start every agent with the new public key (`--operator-keys`; both keys may be listed
  during the change), write the records again, then drop the old key from the list and restart. A record signed by the old key
  is refused after that.
