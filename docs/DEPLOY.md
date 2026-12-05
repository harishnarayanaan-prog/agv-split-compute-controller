# Deployment Guide (GitHub Pages, Google Cloud Run, Vercel & Raspberry Pi)

## Option A: GitHub Pages (Active Live Showcase)

Every push to `main` deploys `web/` automatically via `.github/workflows/pages.yml` to:
`https://harishnarayanaan-prog.github.io/agv-split-compute-controller/`

## Option B: Google Cloud Run (`web/Dockerfile`)

Deploy the static simulator and hardware gallery as a non-root container (`nginxinc/nginx-unprivileged`, `$PORT=8080`, gzip + strict CSP/security headers):

```bash
gcloud config set project YOUR_GCP_PROJECT_ID
gcloud run deploy agv-split-compute-controller \
  --source web \
  --platform managed \
  --region asia-south1 \
  --allow-unauthenticated \
  --port 8080
```

A manual GitHub Actions workflow is included at `.github/workflows/deploy-cloudrun.yml` (`GCP_PROJECT_ID` and `GCP_SA_KEY` secrets).

## Option C: Vercel (`vercel.json`)

Connect `harishnarayanaan-prog/agv-split-compute-controller` in Vercel (`outputDirectory: "web"`) to serve with the CSP and immutable asset cache headers configured in `vercel.json`.

---

## Raspberry Pi Install (ARM Hash-Pinned Wheels)

`pi/requirements.txt` contains `--hash=sha256:...` digests for the x86_64/AMD64 CI and development wheels listed in that file. Prebuilt wheels for Raspberry Pi **ARM** architectures (`aarch64` 64-bit or `armv7l` 32-bit, whether served from PyPI or `piwheels`) compile native C/C++ extensions (`numpy`, `opencv-python`) and therefore have **different filenames and SHA-256 hashes**.

Do **not** copy x86 hashes onto the robot. Generate and verify the target ARM hashes **on the Raspberry Pi itself** using [`scripts/gen_pi_hashes.sh`](../scripts/gen_pi_hashes.sh):

```bash
python3 -m venv .venv && source .venv/bin/activate
chmod +x scripts/gen_pi_hashes.sh
./scripts/gen_pi_hashes.sh
pip install --require-hashes -r pi/requirements.txt
```

Note: If Raspberry Pi OS requires distro APT packages (`python3-opencv`) because no prebuilt `opencv-python` wheel exists for your Python/OS ABI, remove `opencv-python` from `--only-binary` and pin the exact local source tarball/wheel digest resolved on the Pi.

---

## Reproducible CycloneDX SBOM

Generate and validate `sbom.cdx.json` from `pyproject.toml` and `pi/requirements.txt` (this exact command also runs in `.github/workflows/ci.yml`):

```bash
cyclonedx-py requirements --pyproject pyproject.toml --output-reproducible --of JSON -o sbom.cdx.json pi/requirements.txt
```

---

## Branch Protection (`main`)

Repository rules on `main` enforce green CI checks without locking out the solo maintainer:

- **Required Status Checks (`strict: true`)**: `firmware`, `python (3.11)`, `python (3.12)`, `web`
- **History Safeguards**: `allow_force_pushes: false`, `allow_deletions: false`
- **Maintainer Access**: `required_pull_request_reviews: null` and `enforce_admins: false` (so urgent single-maintainer fixes are never blocked while CI & security checks remain mandatory on PRs and branch merges)
