# Deployment Guide (GitHub Pages, Google Cloud Run & Vercel)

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
