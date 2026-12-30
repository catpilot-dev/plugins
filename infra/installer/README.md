# install.catpilot.dev

Serves the catpilot installer binary to comma devices, replacing
`installer.comma.ai/<user>/<branch>`. A user types one of these into
**Custom Software** during device setup:

| URL | Installs |
|-----|----------|
| `install.catpilot.dev` | latest stable release |
| `install.catpilot.dev/dev` | dev branch |
| `install.catpilot.dev/v1.0` | that specific release (`/v1.0.1`, `/v0.11.2`, ...) |

## How it works

The device setup app passes any dotted URL through unmodified and requires the
response to be an aarch64 ELF, which it saves to `/tmp/installer` and executes
(see catpilot `openpilot/system/ui/tici_setup.py`). The installer binary embeds a
`?`-terminated, space-padded git URL and branch — a format comma designed for
fork installers. The Worker bundles the padded template binaries as static
assets and rewrites those two fields per request; the branch comes from the URL
path (`/` resolves via the bundled `stable` pointer file).

Error responses use HTTP 409 because the setup screen of current AGNOS displays a
409 body verbatim. The one on AGNOS 12.x shows only "Download Failed".

A comma three must run AGNOS 12.8 (`c3_compat` targets exactly that version and
catpilot never flashes AGNOS there). On any other version the Worker refuses with
a 409 that says how to get it. AGNOS 12.x's setup sends no device type, so any
undeclared 12.x other than 12.8 is refused too. Tests:
`node --test infra/installer/worker.test.mjs`.

A release version is `vX.Y` or `vX.Y.Z`, as upstream names it (`v1.0`, then
`v1.0.1`). Release branches are named `release-<version>`; the bare version name
is reserved for the git tag, because a tag outranks a same-named branch in git's
ref resolution. Users still type the version (`/v1.0`) — the Worker adds the
prefix. `/v1.0` and `/v1.0.1` are different releases; nothing is matched by
prefix.

## Deploy

Templates and the stable pointer live in `assets/` and ship inside the Worker
(Workers Static Assets — no R2, no extra billing). The template binaries are
gitignored; fetch them before deploying:

```bash
cd infra/installer
wrangler login

# templates: comma's padded installers, fetched with device user-agents.
# One build covers tici/tizi/mici; the AGNOS generation picks the build
# (worker serves -legacy to AGNOSSetup major < 17, i.e. the comma three on 12.8).
curl -s -A "AGNOSSetup-19.4" -o assets/installer-template \
  "https://installer.comma.ai/commaai/release3"
curl -s -A "AGNOSSetup-12.8" -o assets/installer-template-legacy \
  "https://installer.comma.ai/commaai/release3"
file assets/installer-template*   # both: ELF 64-bit LSB, ARM aarch64

# stable pointer: assets/stable is in git and holds the BRANCH name
# (release-vX.Y[.Z], served verbatim). Check it; change it only in "Per release".
cat assets/stable

wrangler deploy          # creates the custom domain + DNS + cert automatically
```

Smoke test (any machine):

```bash
curl -s https://install.catpilot.dev/v1.0 -o /tmp/inst
file /tmp/inst                                  # aarch64 ELF
strings -a /tmp/inst | grep catpilot.git        # patched URL
strings -a /tmp/inst | grep '^release-v1\.0?'   # patched branch
curl -s -o /dev/null -w '%{http_code}\n' https://install.catpilot.dev/v9.9.9   # 409
```

## Per release

1. Publish the COD release, the plugins branch, then the generated catpilot branch
   `release-vX.Y[.Z]` ([RELEASE_PROCESS.md](../../docs/RELEASE_PROCESS.md)), and
   install once from `/vX.Y[.Z]`.
2. Move the stable pointer and redeploy:
   ```bash
   printf 'release-vX.Y[.Z]' > assets/stable
   wrangler deploy
   ```

## Template maintenance

The templates are comma's own builds, so they match the AGNOS libraries of the
devices that request them: `installer-template` is the current-AGNOS build
(3X / comma four), `installer-template-legacy` the old-AGNOS build that comma
still serves to AGNOS 12.8 (comma three). Refresh both (same `curl` as above)
whenever AGNOS majors bump. Empirical facts these choices rest on (2026-08-08):
tici/tizi/mici receive the same BuildID at a given AGNOS version — only the
baked branch differs — while AGNOS 12.8 receives a distinct older build.
