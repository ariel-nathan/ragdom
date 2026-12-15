# Licensing notes for the owner

Status: **MIT is the working default and is to be confirmed by the owner.** `LICENSE` says MIT, copyright
"sinew contributors" (no personal name), 2026. Nothing else in the repository depends on this choice, so changing it
before the first public release is a one-file edit (plus `THIRD_PARTY_NOTICES.md` and the `license` field in
`package.json`, which the npm packaging work owns).

## MIT, Apache-2.0 or MPL-2.0 for this project

| | MIT | Apache-2.0 | MPL-2.0 |
|---|---|---|---|
| Permission | Use, modify, sell, relink into closed games. | Same. | Same for use; modified MPL files stay MPL. |
| Patent grant | None stated. A contributor could in theory sue over a patent they hold in the code. | Explicit grant from every contributor, with termination if you sue over the code. | Explicit grant, similar to Apache. |
| Attribution | Keep the copyright and licence text in copies. | Keep the licence, state changes, keep a NOTICE file if one exists. Slightly more paperwork for users. | Keep notices; the licence text goes with the source files. |
| Copyleft | None. | None. | File-level: changes to MPL files must be published, new files in the same project may be proprietary. |
| Fit for this project | Matches Jolt Physics and three.js (both MIT), so the dependency stack is uniform. The smallest friction for game studios, which is the likely audience. Simplest for outside contributors. | Better if you worry about patents (physics and animation code is a patent-heavy area). Compatible with MIT dependencies. | Keeps improvements to the core open without forcing a game to be open. Adds friction for studios that bundle into a closed binary and for contributors; rarely chosen for small JS libraries. |

Honest summary: pick **MIT** if you want the least friction and match your dependencies; pick **Apache-2.0** if the
patent grant matters to you more than a slightly longer licence; pick **MPL-2.0** only if you want to force
improvements to core files back to the project. None of the three conflicts with the dependencies in
`THIRD_PARTY_NOTICES.md` (MIT, Apache-2.0, ISC, BSD-3-Clause; the dev-only `lightningcss` is MPL-2.0 and is not
redistributed).

## Things to decide or know before publishing

1. **Copyright holder line.** "sinew contributors" avoids naming anyone. Without a contributor agreement each
   contributor keeps their own copyright and licenses the work under the project licence (inbound = outbound, which
   `CONTRIBUTING.md` states). If you ever want to relicense, you would need every contributor's consent; a licence
   decision now is cheaper than one later. A CLA or DCO sign-off is not required by the current files; add one only if
   you want it.
2. **AI-assisted code.** The commit history carries `Co-Authored-By` trailers for AI models: much of the code was
   written with AI assistance. The copyright status of AI-assisted output differs by jurisdiction. This does not stop
   you licensing the repository, but you should be comfortable with that statement being public, and you may want to say
   in the README or `CONTRIBUTING.md` how you treat AI-assisted contributions. (`CONTRIBUTING.md` currently asks
   contributors to disclose substantial AI assistance and to take responsibility for what they submit.)
3. **The baked animation clips** are derived from a CC0 pack (see `THIRD_PARTY_NOTICES.md`). CC0 imposes nothing on an
   MIT or Apache-2.0 repository. The one open item is confirming, from the original download, that the pack tier you
   used is the CC0 one. That is recorded as "needs owner confirmation" there.
4. **Trademarks.** The licence grants no trademark rights. "sinew" is the project's name and the npm package is named
   `ragdom` in `package.json`; no trademark search was done for either name, so check before you publish to npm.
