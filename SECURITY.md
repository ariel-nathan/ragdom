# Security policy

## Reporting a vulnerability

Please report security problems **privately**, not in a public issue, discussion or pull request.

Use GitHub's private vulnerability reporting: on the repository page open **Security**, then **Advisories**, then
**Report a vulnerability**. This opens a private advisory that only you and the maintainers can see. Include what you
found, how to reproduce it (a minimal input or file is ideal), which commit or version you tested, and what you think
the impact is.

If the Security tab shows no "Report a vulnerability" button, private reporting has not been enabled yet; open a public
issue that says only "I have a security report, please enable private reporting" and **do not include any details**.

You can expect an acknowledgement, and a follow-up on whether we consider it a vulnerability. This is a small
volunteer project: there is no guaranteed response time and no bug bounty. Please give us reasonable time to fix a
problem before you disclose it.

## What is in scope

ragdom is a client-side simulation library. It does not run a server, open network connections, store user data or handle
credentials. The realistic surface is:

- Code that parses data you may not control: the replay and recording decoder used by the playground
  (`src/harness/serialize.ts`, `sandbox/src/replay.ts`), the glTF reader of the clip bake (`scripts/anim-glb.ts`), and
  the model and skeleton fitting in `src/skeleton` and `src/three` when given an untrusted model.
- The playground's development server configuration (`sandbox/vite.config.ts`), which serves files from the
  git-ignored `reports/` folder in development only.
- Denial of service through crafted input (for example a recording or model that makes a parser loop or allocate
  without bound).
- Supply-chain problems in the published package or its build and release workflows.

Out of scope: behaviour that is merely wrong or unrealistic (file a normal issue), vulnerabilities in dependencies that
do not affect ragdom (report those upstream; tell us if a lockfile bump is needed), and anything that needs a
compromised development machine.

## Supported versions

ragdom is pre-1.0 and has no stable release line. Fixes land on the default branch; there are no backports.
