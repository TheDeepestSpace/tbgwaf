# Deploy credentials (Fly.io, Jev)

Which workflow holds which credential, and why. Issue #469.

| Secret / variable | Stored as | Used by | What it is |
| --- | --- | --- | --- |
| `TBGWAF_FLYIO_SERVER_DEPLOY_TOKEN` | `production` Environment secret | `server-deploy.yml` `deploy-production` | `fly tokens create deploy -a tbgwaf-server` (one app) |
| `TBGWAF_FLYIO_JEV_ADAPTER_DEPLOY_TOKEN` | `production` Environment secret | `jev-adapter-deploy.yml` | `fly tokens create deploy -a tbgwaf-jev-adapter` (one app) |
| `TBGWAF_JEV_API_KEY` | `production` Environment secret | both jobs above | Production Jev key |
| `TBGWAF_FLYIO_PREVIEW_ORG_TOKEN` | repository secret | `server-deploy.yml` `deploy-preview` / `cleanup-preview`, `server-janitor.yml` | `fly tokens create org` for the previews-only Fly org |
| `TBGWAF_FLYIO_PREVIEW_ORG` | repository variable | same | Slug of that org |
| `TBGWAF_JEV_PREVIEW_API_KEY` | repository secret, optional | `deploy-preview`, `jev-live-smoke.yml` | Separate, disposable Jev key |

`TBGWAF_FLYIO_TBGWAF_ORG_TOKEN` (the old token for the whole `tbgwaf` org) is
still referenced as a fallback (`new || old`) so deploys keep working during
the migration. It should not exist as a secret; once deleted the fallback
resolves to empty. Likewise `TBGWAF_FLYIO_PREVIEW_ORG` falls back to `tbgwaf`.

## Rules

- **Production secrets live only in the `production` Environment**, whose
  deployment-branch rule allows `master` only. GitHub matches that rule
  against the run's `GITHUB_REF`, so `pull_request` runs (`refs/pull/N/merge`)
  and dispatches from other branches are refused before the job gets secrets.
  Do not add a `refs/pull/*/merge` rule.
- **Anything stored as a repository secret is readable by everyone who can
  push a branch**: they can add or edit a workflow that prints it. That is why
  only preview-grade credentials are repository secrets.
- **PR apps need an org token.** An app-scoped deploy token only manages an app
  that already exists; PR apps are created per PR. So previews get a token for
  a separate Fly org that contains nothing but `tbgwaf-server-pr-<N>` apps. It
  can create, deploy and destroy there, and cannot touch the `tbgwaf` org. The
  same token serves the cleanup job and the janitor: flyctl's token types (deploy, org, readonly, ssh, machine-exec) include no create-only
  org token, so a separate destroy token would add nothing.
- **Jobs that run PR-head code never receive the production Jev key.** PR apps
  and the live smoke use `TBGWAF_JEV_PREVIEW_API_KEY`; without it PR apps
  report "Jev is not configured on this server" and the smoke is skipped with
  a warning.
- Fork PRs and Dependabot PRs get no secrets; the preview jobs skip them.
- Actions are pinned to commit SHAs; `.github/dependabot.yml` bumps them.

## Residual risk

- Whoever can push to `master` (or bypass its protection) can read the
  production secrets. Protect `master`.
- A branch author can read the previews-org token and the preview Jev key, and
  so deploy arbitrary containers into the previews org or spend the preview
  key's quota. Billing for that org is the blast radius.
- Fly tokens default to a 20-year lifetime. Create them with `--expiry` and
  rotate.

## Rotating

```sh
fly tokens create deploy -a tbgwaf-server -n github-actions-server-deploy -x 8760h
# paste into: Settings > Environments > production > TBGWAF_FLYIO_SERVER_DEPLOY_TOKEN
fly tokens list -a tbgwaf-server          # find the old token's ID
fly tokens revoke <id>
```

Org tokens: `fly tokens create org -o <org>`, `fly tokens list --scope org -o <org>`.
The printed token starts with `FlyV1 `; that prefix and the space are part of
the secret value.
