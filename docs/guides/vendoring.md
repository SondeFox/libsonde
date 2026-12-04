# Vendor it into an application

How to carry libsonde inside another project's repository and keep that
copy current. For applications that ship the decoder and need every build
to use exactly the version they tested.

libsonde has no installed form ([CMake guide](cmake.md)), so a project that
uses it builds it from source. Vendoring means the source sits in your
repository at a version you chose.

## Take a copy

1. Pick a release tag (or a commit) of libsonde.
2. Put its tree into your repository under a directory of its own, for
   example `third_party/libsonde/`. Any of these works; choose by how your
   project already handles dependencies:
   - a plain copy of the release's source archive;
   - `git subtree add --prefix third_party/libsonde <url> <tag> --squash`;
   - a git submodule pinned to the commit.
3. Record which version it is where a reader will look: the commit hash in a
   file next to the copy, or the submodule pointer itself.
4. Keep `LICENSE` and `NOTICE` with the copy. Section 4 of the licence says
   what has to accompany the source and the binaries you pass on.
5. Build it with `add_subdirectory(third_party/libsonde)` and link
   `sonde::sonde`, in an optimised build type (`-DCMAKE_BUILD_TYPE=Release`):
   without one the decoder is compiled unoptimised and is many times slower.

You may leave out what you do not build: `tests/`, `testdata/`, `bench/`,
`cli/`, `examples/`, `cmake/` and `docs/` are not needed by the library
target. Keep `include/`, `src/`, `CMakeLists.txt`, `LICENSE` and `NOTICE`.
If you keep `tests/` or `cli/`, keep `cmake/` too: their build files
include `cmake/sanitizer_limits.cmake`.

## Do not edit the copy

A vendored tree that has local changes cannot be updated by replacing it,
and nobody can say which libsonde it is. If you need a change, make it in
libsonde (a pull request) and update the copy afterwards. If you must carry
a patch for a while, keep it as a patch file beside the copy and say so in
the file that records the version.

To see whether a copy still equals the version it claims to be, compare it
with a clean checkout of that commit:

<!-- verify: skip (needs your vendored copy and a checkout to compare with) -->
```sh
git -C /path/to/libsonde-checkout checkout <commit>
diff -r --exclude .git /path/to/libsonde-checkout third_party/libsonde
```

## Update the copy

1. Read [`CHANGELOG.md`](../../CHANGELOG.md) from your version to the new
   one. A change of `SONDE_API_VERSION_MINOR` can change a struct layout or
   what a call returns.
2. Replace the whole directory with the new version (or
   `git subtree pull`, or move the submodule pointer). Do not merge file by
   file.
3. Recompile everything that includes `sonde.h`. A program compiled against
   the old header and linked with the new library is wrong without any
   error message when a struct grew.
4. Run your own tests on recordings you trust. There is no call that
   reports the version of the linked library, so check at compile time
   (`#if SONDE_API_VERSION_MINOR != 4` / `#error`) and build the library and
   its users from one tree.

## Two libraries, one pair of versions

[`libsonde_app`](https://github.com/SondeFox/libsonde_app) includes one
header of libsonde (`src/amateur_packets.h`). If you vendor both, update
them together and keep them side by side under the names `libsonde` and
`libsonde_app`; that repository's documentation describes the layout.
