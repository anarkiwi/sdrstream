# Publishing images

`.github/workflows/publish.yml` builds the `sdrstream` and `sdrstreamctl`
targets natively on amd64 and arm64 runners, pushes each by digest, and joins
them into multi-platform manifest lists on Docker Hub.

| trigger | tags |
|---|---|
| push to `main` | `latest`, `sha-<short>` |
| tag `vX.Y.Z` | `X.Y.Z`, `X.Y`, `sha-<short>` |
| manual run | `sha-<short>` (plus `latest` when run on `main`) |

The jobs reuse the per-architecture build cache written by CI, so a publish
after a merge does not rebuild UHD or the Soapy modules.

## Configuration

In the repository's `release` environment (or repository settings):

| kind | name | value |
|---|---|---|
| secret | `DOCKER_USERNAME` | Docker Hub user with push access |
| secret | `DOCKER_TOKEN` | Docker Hub access token (read and write) |
| variable | `DOCKER_NAMESPACE` | optional, defaults to `anarkiwi` |

The workflow runs only in `anarkiwi/sdrstream`, not in forks. Each run's
summary lists the compressed size of every platform image.

## Releasing

```bash
git tag -s v0.1.0 -m v0.1.0
git push origin v0.1.0
```
