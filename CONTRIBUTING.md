# Contributing

## Licence of contributions

libsonde is licensed under the Apache License 2.0. By submitting a
contribution (a pull request, a patch, a fixture) you agree that it is
licensed under the same terms, as section 5 of the licence provides: inbound
is outbound, and there is no separate contributor agreement. Only contribute
what you have the right to license this way.

## Where code and facts may come from

- Do not copy or adapt code from GPL- or LGPL-licensed radiosonde decoders,
  or from any source whose licence is not compatible with Apache-2.0.
- Protocol facts (sync words, frame layouts, constants) may come from
  published documentation, datasheets and your own measurements. Say where
  each new fact comes from, in the comment next to it or in `PROVENANCE.md`.
- If a source asks for attribution, add it to `PROVENANCE.md` and, when its
  licence requires it, to `NOTICE`.

## Tests and fixtures

- Every change needs to pass the test suite in both numeric profiles:

  <!-- verify: run -->
  ```sh
  cmake -S . -B build && cmake --build build -j 4 && ctest --test-dir build -j 4
  cmake -S . -B build-emb -DSONDE_NUMERIC_PROFILE=embedded && cmake --build build-emb -j 4 && ctest --test-dir build-emb -j 4
  ```

- A change to the library also needs the sanitizer build, in both profiles.
  Some of what the tests look for (a number converted to an integer it does
  not fit, an overflow) shows only there; `tests/test_hostile_input.cpp`
  passes a plain build with such a defect in the library. Clang's
  sanitizer build is the quick one. On a four-core arm64 Linux machine the
  reference profile's build and tests took 150 s under Clang 18 and 3 h 26
  min under GCC 13; one test, `amateur_leadin`, took 69 s and 3 h 6 min.
  The time limits the tests set are six times as long in a GCC sanitizer
  build (`cmake/sanitizer_limits.cmake`); `amateur_leadin` sets none.

  <!-- verify: skip (the CI's sanitizer jobs run it; under GCC 13 on Linux it takes hours) -->
  ```sh
  cmake -S . -B build-san -DCMAKE_BUILD_TYPE=RelWithDebInfo -DSONDE_SANITIZE=ON && cmake --build build-san -j 4 && ctest --test-dir build-san -j 4
  ```

- The reference profile's output is what the SondeFox apps decode with. A
  change that alters it needs to say so and why.
- Prefer synthetic test signals (`tests/*_frame_builder.h`, `tests/*_scene.h`).
  A recording of a real transmission may only be added with the permission of
  whoever made it. Say in `testdata/README.md` what it is and what it
  carries, and list every other value taken from a real transmission in
  `PROVENANCE.md`.

## Adding a decoder

- Append the type to `sonde_type` in `include/sonde.h` (never insert: the
  values are part of the interface) and note it in the header's version
  comment and in `CHANGELOG.md`.
- Put the decoder under `src/` and its files into `LIBSONDE_SOURCES` in
  `CMakeLists.txt`, behind a bit of `sonde_set_decoders` if it has a cost a
  small receiver must be able to decline.
- Add a frame or signal builder and a test under `tests/`, registered in
  `tests/CMakeLists.txt`, that runs in both numeric profiles.
- Add its row to the README table, to `docs/reference/telemetry.md` (which
  fields it fills) and to `docs/reference/api.md`, and say in
  `PROVENANCE.md` where its protocol facts and test data come from.

## Documents

- A change to behaviour changes the page that describes it, in the same pull
  request. A change to `include/sonde.h` changes `docs/reference/api.md`,
  the version notes at the top of the header and `CHANGELOG.md`.
- The documents are checked: `python3 tools/check_docs.py` compares the API
  reference with the header, the code blocks with the files under
  `examples/`, and follows the links. `python3 tools/check_docs.py --run`
  also runs the commands the documents show, after building into `build/`.
- A shell block needs a marker above it (`<!-- verify: run -->`, or
  `<!-- verify: skip (the reason) -->`); the top of `tools/check_docs.py`
  explains them. Write what you ran, and let the check run it again.
- Say what is true of the tree now. No history, no plans, and no number
  that was not measured.

## Style

C++17, no dependencies beyond the standard library and threads. Match the
code around your change. `include/sonde.h` is a C ABI: keep it C-compatible
and add to the end of structs. `.editorconfig` has the whitespace rules.

## Pull requests

- One subject per pull request, with a description of what changes for a
  user of the library.
- The CI must pass: both numeric profiles, GCC and Clang, Clang's sanitizer
  builds, warnings as errors, the ESP-IDF example, the document check.
  GCC's sanitizer build is not part of a pull request's run: it runs
  weekly and when the workflow is started by hand.
- By taking part you accept the [code of conduct](CODE_OF_CONDUCT.md).

## For maintainers

### Repository settings, once

These are settings of the repository on GitHub, not files, so nothing in the
tree can switch them on:

1. **Private vulnerability reporting** (Settings, Code security): enable it.
   `SECURITY.md` sends reporters to the button it adds. Until it is on, the
   "Private contact" issue form is the only route.
2. **Actions** (Settings, Actions, General): workflow permissions read-only;
   approval required for workflows from first-time contributors.
3. **Rules** for `main` and for tags `v*`: no force pushes, no deletion, and
   the `ci` checks required on `main`. The two `gcc / ... / sanitize` jobs
   of `ci` cannot be required checks: they run only in the weekly run and
   in a manual one (Actions, `ci`, "Run workflow"). Start one by hand
   before a release.
4. **API pages**, if wanted: Settings, Pages, source "GitHub Actions"; then
   the repository variable `PUBLISH_API_DOCS` = `true`. Without the variable
   the `docs` workflow only builds the pages and keeps them as an artifact.
5. The issue forms use only labels GitHub creates by default (`bug`,
   `question`, `enhancement`).
6. **Before libsonde_app.** That repository's workflows check this one out
   with their own token, which cannot read another private repository:
   this repository has to be public before the first push there.

### Releasing

1. Move the notes under `## Unreleased` in `CHANGELOG.md` to a new heading
   `## X.Y.Z`, and leave `## Unreleased` empty above it. (The `release`
   workflow looks for exactly that heading; a date after it, as in
   `## X.Y.Z - YYYY-MM-DD`, is accepted too.)
2. The version stands in three places that must agree: the three
   `SONDE_API_VERSION_*` macros and the change note at the top of
   `include/sonde.h`, `LIBSONDE_VERSION` in `CMakeLists.txt`, and the
   changelog heading. A change of a struct layout or of what a call does is
   a new minor version before 1.0.
3. Merge to `main`, then tag that commit `vX.Y.Z` and push the tag. The
   `release` workflow refuses a tag that disagrees with any of the three,
   builds and tests both numeric profiles, and publishes the source archives
   with their SHA-256 sums.
4. Release libsonde before the libsonde_app version that goes with it.
