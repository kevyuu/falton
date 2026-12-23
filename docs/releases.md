# Packaging and releases

## Verify a local package

After a Windows Release build, run these commands from the repository root in PowerShell.

```powershell
cpack --config build/CPackConfig.cmake -C Release
./tests/verify-package.ps1
```

The distributable is `build/dist/Falton-Windows-x64.zip`. The check extracts a fresh copy, checks the runtime DLLs and notices, verifies that the three welcome projects are embedded in the executable, and compares the remaining packaged scenes with their sources. Open the extracted folder and follow [START-HERE.txt](START-HERE.txt) to check playback on a machine with OpenGL 3.3.

## Publish a version

The [workflow](../.github/workflows/build.yml) tests the engine on Linux and Windows and packages the Windows editor. Branch pushes, pull requests and manual runs produce a temporary workflow artifact. Only a pushed tag beginning with `v` publishes a public GitHub Release.

After committing the changes, push the tested commit and wait for [CI](https://github.com/kevyuu/falton/actions/workflows/build.yml) to pass. From that commit, use an unused version tag. For example, for the first release:

```sh
git push origin master
git tag -a v0.1.0 -m "Falton v0.1.0"
git push origin v0.1.0
```

The tag run builds again and publishes the verified ZIP after both jobs pass. It marks the release as latest. Use a separate tag for each release. Do not create a release manually before the workflow runs.

After the first release, the [latest Windows download](https://github.com/kevyuu/falton/releases/latest/download/Falton-Windows-x64.zip) points to the same asset name across versions. Check it from a signed-out browser before sharing the link.
