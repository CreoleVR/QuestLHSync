# Verifying a release

Running a SteamVR driver and a rooted-headset module from the internet is an
act of trust. To need less of it, every file in a release is built from the
tagged source by the public [Build workflow](../.github/workflows/build.yml)
on GitHub's own runners — no maintainer's machine touches the binaries — and
there are three independent ways to check what you downloaded.

## 1. Provenance attestations (strongest)

Each release file carries a signed [build provenance
attestation](https://docs.github.com/en/actions/security-for-github-actions/using-artifact-attestations):
a statement, signed via Sigstore and logged in a public transparency log, that
*this exact file* was produced by *this workflow* at *this commit*. With the
[GitHub CLI](https://cli.github.com):

```
gh attestation verify QuestLHSync-steamvr-installer.exe --repo <owner>/QuestLHSync
```

`<owner>` is the account the release page lives under (the first path segment
of its URL). The command prints the workflow and the commit the file was built
from; it fails for a file that was tampered with, rebuilt elsewhere, or not
published by that repository's workflow.

## 2. Checksums

Each release includes `SHA256SUMS`, written by the same workflow run (and
itself attested). After downloading it next to the files:

```
sha256sum -c SHA256SUMS                                      # Linux
certutil -hashfile QuestLHSync-steamvr-installer.exe SHA256  # Windows, compare by eye
```

This checks the download wasn't corrupted or swapped, but unlike an
attestation it doesn't prove where the files came from.

## 3. Rebuild it yourself

The packages are built to be reproducible: packing the same binaries twice
gives byte-identical files (fixed timestamps inside every zip and tar, no
machine paths), so you can build from the tag and compare hashes.

- **Quest module and Steam Frame package** are bit-for-bit reproducible with
  the pinned toolchains from the workflow (the NDK and Zig versions at the top
  of [build.yml](../.github/workflows/build.yml)):

  ```
  git checkout v<version>
  python magisk/build_module.py
  python frame/build.py
  ```

  The Frida binary inside the Quest module is downloaded from Frida's own
  GitHub release and checked against a SHA-256 pinned in
  `magisk/build_module.py`.

- **Windows driver, dashboard app and installer** are built with `/Brepro`,
  so the same MSVC toolset version produces identical binaries. MSVC drifts
  with Visual Studio updates, so a local rebuild may differ from the release
  by compiler version alone — rely on the attestation there, or diff with a
  matching toolset.

- **The flatpak** wraps a Python script; unpack it (`flatpak build-bundle` is
  an ostree bundle) or just read `frame/installer/questlhsync_installer.py` —
  the attestation ties the bundle to the source.

## What this does and doesn't prove

Verification ties a file to the source code of a public commit. It doesn't
review that source for you: the module still runs as root on your headset and
the driver inside SteamVR, built from whatever the tag contains. It does mean
nobody — including the maintainers — can slip you a binary that differs from
the published source without it failing verification.
